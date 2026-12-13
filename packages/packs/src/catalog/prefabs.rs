use anyhow::Result;

use super::collision::MeshCollision;
use super::{Crawler, Ent, EntModel, Prefab};
use crate::packs::path_key;
use crate::prefab::{Ctx, Model, NodeLink};

impl Crawler<'_> {
    pub(super) fn prefab(&mut self, path: &str) -> Result<()> {
        let (buf, l) = self.read(path)?;
        let p = crate::prefab::read_prefab(&buf, &l, path)?;
        self.store_prefab(path, p, path, &l.head)?;
        Ok(())
    }

    pub(super) fn store_prefab(
        &mut self,
        name: &str,
        p: crate::prefab::Prefab,
        owner: &str,
        head: &crate::unpack::GbxHead,
    ) -> Result<EntModel> {
        let mut empty = true;
        let mut ents = Vec::with_capacity(p.ents.len());
        for (k, e) in p.ents.into_iter().enumerate() {
            let model = self.store_model(e.model, &format!("{name}#ent{k}"), owner, head)?;
            if e.model_index != u32::MAX {
                self.shared_models.insert((path_key(owner), e.model_index), model.clone());
            }
            empty &= matches!(model, EntModel::None);
            ents.push(Ent {
                model,
                rotation: e.rotation,
                position: e.position,
                params_class: e.params.map(|p| p.0),
                name: e.name,
            });
        }
        self.cat.index.prefabs.insert(name.to_string(), Prefab { ents });
        Ok(if empty { EntModel::None } else { EntModel::Prefab(name.to_string()) })
    }

    fn shared_model(&mut self, owner: &str, index: u32) -> Result<EntModel> {
        let key = (path_key(owner), index);
        if let Some(model) = self.shared_models.get(&key) {
            return Ok(model.clone());
        }
        let (buf, layout) = self.read(owner)?;
        let node = layout
            .nodes
            .iter()
            .find(|node| node.index == index)
            .ok_or_else(|| anyhow::anyhow!("missing model node {index}"))?;
        let ctx = Ctx { buf: &buf, layout: &layout, path: owner };
        let mut reader = gearbox_gbx::reader::Reader::new(&buf);
        reader.skip(node.start)?;
        let model = ctx.model(&mut reader, node.class_id)?;
        anyhow::ensure!(self.reading_models.insert(key.clone()), "cyclic model node {index} in {owner}");
        let result =
            self.store_model(NodeLink::Inline(model), &format!("{owner}#node{index}"), owner, &layout.head);
        self.reading_models.remove(&key);
        let model = result?;
        self.shared_models.insert(key, model.clone());
        Ok(model)
    }

    fn store_model(
        &mut self,
        link: NodeLink<Model>,
        source: &str,
        owner: &str,
        head: &crate::unpack::GbxHead,
    ) -> Result<EntModel> {
        let path = owner;
        Ok(match link {
            NodeLink::Null => EntModel::None,
            NodeLink::Earlier(index) => self.shared_model(owner, index)?,
            NodeLink::External(x) => self.external_model(&x),
            NodeLink::Inline(Model::Prefab(p)) => {
                let nested = format!("{source}#prefab");
                self.store_prefab(&nested, *p, owner, head)?
            }
            NodeLink::Inline(Model::StaticObject(so)) => {
                self.static_object(so, path, head, source.to_string(), MeshCollision::Ignored)
            }
            NodeLink::Inline(Model::Surface(s)) => {
                EntModel::Surface(self.add_surface(s, source.to_string(), head, path))
            }
            NodeLink::Inline(Model::DynaObject(d)) => self.dyna(d, path, head, source.to_string(), None),
            NodeLink::Inline(Model::Trigger { waypoint, shape, mergeable }) => {
                let shape = match shape {
                    NodeLink::Inline(s) => Some(self.add_surface(s, format!("{source}#trigger"), head, path)),
                    NodeLink::External(p) => self.shape_file(&p),
                    _ => None,
                };
                EntModel::Trigger { waypoint, shape, mergeable, loc: None }
            }
            NodeLink::Inline(Model::Kinematic(_)) => {
                EntModel::Other { class_id: Some(0x2f0ca000), path: None }
            }
            NodeLink::Inline(Model::Other(0x0915c000 | 0x09160000)) => EntModel::None,
            NodeLink::Inline(Model::Other(c)) => EntModel::Other { class_id: Some(c), path: None },
        })
    }

    pub(super) fn external_model(&mut self, path: &str) -> EntModel {
        let lower = path.to_lowercase();
        if lower.ends_with(".prefab.gbx") {
            self.enqueue(path);
            EntModel::Prefab(path.to_string())
        } else if self.set.class_of(path) == Some(0x2f086000) {
            self.veget_file(path)
        } else if lower.ends_with(".staticobject.gbx") {
            self.static_file(path, MeshCollision::Ignored)
        } else if lower.ends_with(".dynaobject.gbx") || self.is_dyna_file(path) {
            self.dyna_file(path)
        } else if lower.ends_with(".shape.gbx") {
            self.shape_file(path)
                .map(EntModel::Surface)
                .unwrap_or_else(|| EntModel::Other { class_id: None, path: Some(path.to_string()) })
        } else {
            EntModel::Other { class_id: self.set.class_of(path), path: Some(path.to_string()) }
        }
    }

    pub(super) fn is_dyna_file(&self, path: &str) -> bool {
        self.set.class_of(path) == Some(0x09144000)
    }
}
