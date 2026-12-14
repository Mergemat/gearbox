use anyhow::{Result, bail};

use super::collision::MeshCollision;
use super::{Crawler, EntModel, Item};
use crate::prefab::{Ctx, Model, NodeLink};

impl Crawler<'_> {
    pub(super) fn item(&mut self, path: &str) -> Result<Item> {
        let (buf, l) = self.read(path)?;
        let ctx = Ctx { buf: &buf, layout: &l, path };
        if let Some(n) = l.nodes.iter().find(|n| n.class_id == 0x2e01c000) {
            let (physics, visual) = crate::car_aux::selection_at(&ctx, n.start)?;
            return Ok(Item { models: vec![EntModel::Vehicle { physics, visual }], ..Default::default() });
        }
        let mut material_modifier = None;
        let mut modifiers = l.nodes.iter().filter(|node| node.class_id == 0x0915d000);
        if let Some(node) = modifiers.next() {
            anyhow::ensure!(modifiers.next().is_none(), "item has multiple material modifiers");
            let key = format!("{path}#modifier");
            let modifier = crate::material::modifier_at(&buf, &l, path, node.start)?;
            self.store_modifier(&key, modifier)?;
            material_modifier = Some(key);
        }
        let mut models = Vec::new();
        if let Some(n) = l.nodes.iter().find(|n| n.class_id == 0x2e026000) {
            let mut r = crate::crystal::cursor(&buf, n.start)?;
            anyhow::ensure!(r.u32()? == 0x2e026000, "item edition chunk");
            anyhow::ensure!(matches!(r.u32()?, 7 | 8), "item edition version");
            anyhow::ensure!(r.u32()? == 1, "non-ornament crystal item");
            let start = ctx.noderef(&mut r, |_, r, class| {
                anyhow::ensure!(class == 0x09003000, "edition crystal class {class:#x}");
                Ok(r.pos())
            })?;
            let NodeLink::Inline(start) = start else {
                bail!("non-inline edition crystal");
            };
            let crystal = crate::crystal::read_for_collision(&ctx, start, |p| self.crystal_material(p))?;
            let s = crate::crystal::collision(&crystal)?;
            let model = if s.surf.is_none() {
                EntModel::None
            } else {
                EntModel::Static {
                    shape: Some(self.add_surface(s, format!("{path}#crystal"), &l.head, path)),
                    mesh_collidable: true,
                    source: None,
                }
            };
            let mut models = vec![model];
            if !crystal.triggers.is_empty() {
                let s = crate::crystal::trigger(&crystal)?;
                if s.surf.is_some() {
                    let shape = self.add_surface(s, format!("{path}#trigger"), &l.head, path);
                    models.push(EntModel::Trigger {
                        waypoint: Some(crate::spawn::item_waypoint_type(&buf, &l)?),
                        shape: Some(shape),
                        mergeable: false,
                        loc: None,
                    });
                }
            }
            return Ok(Item { models, material_modifier, ..Default::default() });
        }
        if let Some(n) = l.nodes.iter().find(|n| n.class_id == 0x2f0bc000) {
            let mut variants = Vec::new();
            for m in ctx.item_variants(n.start)? {
                let model = match m {
                    NodeLink::Null => EntModel::None,
                    NodeLink::External(x) => self.external_model(&x),
                    NodeLink::Inline(Model::StaticObject(so)) => self.static_object(
                        so,
                        path,
                        &l.head,
                        format!("{path}#variant{}", variants.len()),
                        MeshCollision::Ignored,
                    ),
                    NodeLink::Inline(Model::Surface(s)) => EntModel::Surface(self.add_surface(
                        s,
                        format!("{path}#variant{}", variants.len()),
                        &l.head,
                        path,
                    )),
                    NodeLink::Inline(Model::Prefab(prefab)) => {
                        let name = format!("{path}#variant{}", variants.len());
                        self.store_prefab(&name, *prefab, path, &l.head)?
                    }
                    _ => bail!("unsupported inline item variant"),
                };
                variants.push(vec![model]);
            }
            return Ok(Item { variants, material_modifier, ..Default::default() });
        }
        for n in l.nodes.iter().filter(|n| n.class_id == 0x2e027000) {
            let w = 0x2e027000u32.to_le_bytes();
            if buf.get(n.start..n.start + 4) != Some(&w[..]) {
                continue;
            }
            let mut r = gearbox_gbx::reader::Reader::new(&buf);
            r.skip(n.start + 4)?;
            if r.u32()? < 4 {
                continue;
            }
            let so = ctx.noderef(&mut r, |c, r, class| {
                anyhow::ensure!(class == 0x09159000, "entity static object of class {class:#010x}");
                c.static_object(r)
            })?;
            match so {
                NodeLink::Inline(so) => {
                    let m = self.static_object(
                        so,
                        path,
                        &l.head,
                        format!("{path}#entity"),
                        MeshCollision::Generated,
                    );
                    models.push(m);
                }
                NodeLink::External(x) => models.push(self.static_file(&x, MeshCollision::Generated)),
                _ => {}
            }
            let trigger = ctx.noderef(&mut r, |c, r, class| {
                anyhow::ensure!(class == 0x0900c000, "entity trigger shape of class {class:#010x}");
                c.surface(r)
            })?;
            let shape = match trigger {
                NodeLink::Inline(s) => Some(self.add_surface(s, format!("{path}#trigger"), &l.head, path)),
                NodeLink::External(x) => self.shape_file(&x),
                _ => None,
            };
            if let Some(shape) = shape {
                let mut loc = [0f32; 12];
                for x in &mut loc {
                    *x = r.f32()?;
                }
                models.push(EntModel::Trigger {
                    waypoint: Some(crate::spawn::item_waypoint_type(&buf, &l)?),
                    shape: Some(shape),
                    mergeable: false,
                    loc: Some(loc),
                });
            }
        }
        let mut prefab_end = 0;
        for n in l.nodes.iter().filter(|n| n.class_id == 0x09145000 && n.index != 0) {
            if n.start < prefab_end {
                continue;
            }
            let mut r = gearbox_gbx::reader::Reader::new(&buf);
            r.skip(n.start)?;
            let p = ctx.prefab(&mut r)?;
            prefab_end = r.pos();
            let name = format!("{path}#prefab{}", n.index);
            models.push(self.store_prefab(&name, p, path, &l.head)?);
        }
        let mut refs: Vec<String> =
            l.head.ref_files.keys().filter_map(|&i| l.head.ref_path(path, i)).collect();
        refs.sort();
        for x in refs {
            let lx = x.to_lowercase();
            if lx.ends_with(".prefab.gbx") {
                self.enqueue(&x);
                models.push(EntModel::Prefab(x));
            } else if lx.ends_with(".staticobject.gbx") {
                models.push(self.static_file(&x, MeshCollision::Ignored));
            } else if lx.ends_with(".dynaobject.gbx") || self.is_dyna_file(&x) {
                models.push(self.dyna_file(&x));
            } else if lx.ends_with(".shape.gbx") {
                if let Some(id) = self.shape_file(&x) {
                    models.push(EntModel::Surface(id));
                }
            } else if self.set.class_of(&x) == Some(0x2f086000) {
                models.push(self.veget_file(&x));
            } else if lx.contains("\\modifier\\") && !lx.ends_with(".placeparam.gbx") {
                self.modifier(&x);
                material_modifier = Some(x);
            }
        }
        Ok(Item { models, material_modifier, variants: Vec::new() })
    }
}
