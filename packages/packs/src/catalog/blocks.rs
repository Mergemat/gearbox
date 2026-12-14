use anyhow::{Context, Result, bail};

use super::collision::MeshCollision;
use super::{Block, Crawler, Ent, EntModel, Index, Mobil, Prefab, Variant};
use crate::blockinfo::VariantKind;
use crate::packs::path_key;
use crate::prefab::{Ctx, NodeLink};

#[derive(Clone, Copy)]
enum Trigger {
    Inherit,
    Replace(Option<usize>),
}

pub fn custom_block_name(model: &str) -> String {
    format!("{model}_CustomBlock").to_ascii_lowercase()
}

pub fn names_custom_block(name: &str) -> bool {
    name.to_ascii_lowercase().ends_with("_customblock")
}

impl Crawler<'_> {
    pub(super) fn block(&mut self, path: &str) -> Result<Block> {
        let (buf, l) = self.read(path)?;
        let b = crate::blockinfo::read_block_info(&buf, &l, path)?;
        let mut block = Block {
            name: b.name,
            path: path.to_owned(),
            class_id: b.class_id,
            waypoint: b.waypoint,
            no_respawn: b.no_respawn,
            variants: b
                .variants
                .into_iter()
                .map(|v| Variant {
                    ground: v.kind == VariantKind::Ground,
                    index: v.index,
                    mobils: v
                        .mobils
                        .into_iter()
                        .map(|g| {
                            g.into_iter()
                                .map(|m| Mobil {
                                    prefab: m.prefab,
                                    geom_translation: m.geom_translation,
                                    geom_rotation: m.geom_rotation,
                                })
                                .collect()
                        })
                        .collect(),
                    units: v.units,
                    unit_clips: v
                        .unit_clips
                        .iter()
                        .map(|c| c.iter().map(|p| crate::packs::block_name(p).to_string()).collect())
                        .collect(),
                    waypoint_trigger: v.waypoint_trigger,
                    waypoint_trigger_surface: None,
                })
                .collect(),
            material_modifier: b.material_modifier,
            material_modifier2: b.material_modifier2,
            clip_type: b.clip_type,
            symmetrical_clip: b.symmetrical_clip,
        };
        for variant in &mut block.variants {
            if let Some(p) = &variant.waypoint_trigger {
                variant.waypoint_trigger_surface = self.shape_file(p);
            }
        }
        for variant in &block.variants {
            for mobil in variant.mobils.iter().flatten() {
                if let Some(p) = &mobil.prefab {
                    self.enqueue(p);
                }
            }
        }
        for m in [&block.material_modifier, &block.material_modifier2].into_iter().flatten() {
            self.modifier(m);
        }
        Ok(block)
    }

    pub(super) fn custom_block(
        &mut self,
        key: &str,
        path: &str,
        known: &Index,
        items: &[(String, String)],
    ) -> Result<bool> {
        let name = custom_block_name(key);
        if self.cat.index.custom_blocks.contains_key(&name) {
            return Ok(true);
        }
        let (buf, l) = self.read(path)?;
        let Some(n) = l.nodes.iter().find(|n| n.class_id == 0x2e025000) else { return Ok(false) };
        let guard = path_key(key);
        anyhow::ensure!(self.reading_blocks.insert(guard.clone()), "cyclic custom block {key}");
        let block = self.custom_block_model(path, &buf, &l, n.start, known, items);
        self.reading_blocks.remove(&guard);
        self.cat.index.custom_blocks.insert(name, block?);
        Ok(true)
    }

    fn custom_block_model(
        &mut self,
        path: &str,
        buf: &[u8],
        l: &crate::nodes::Layout,
        start: usize,
        known: &Index,
        items: &[(String, String)],
    ) -> Result<Option<Block>> {
        let ctx = Ctx { buf, layout: l, path };
        let item = crate::custom_block::read(&ctx, start)?;
        let collection = item.collection.to_string();
        let env = crate::packs::environment(Some(&collection))
            .with_context(|| format!("custom block collection {}", item.collection))?;
        let own = format!("{env}\\");
        let parent = item.archetype.to_ascii_lowercase();
        if let Some((key, path)) = items.iter().find(|(key, _)| custom_block_name(key) == parent) {
            self.custom_block(key, path, known, items)
                .with_context(|| format!("custom block archetype {}", item.archetype))?;
        }
        let archetype = known
            .blocks
            .iter()
            .filter(|(p, block)| {
                block
                    .name
                    .as_deref()
                    .unwrap_or_else(|| crate::packs::block_name(p))
                    .eq_ignore_ascii_case(&item.archetype)
                    && p.starts_with(&own)
            })
            .min_by_key(|(p, _)| (p.contains("\\Deprecated\\"), *p))
            .map(|(_, block)| Some(block))
            .or_else(|| {
                self.cat
                    .index
                    .custom_blocks
                    .get(&parent)
                    .or_else(|| known.custom_blocks.get(&parent))
                    .map(Option::as_ref)
            });
        let archetype = match archetype {
            Some(Some(archetype)) => archetype,
            Some(None) => return Ok(None),
            None if names_custom_block(&parent) => return Ok(None),
            None => bail!("custom block archetype {} not extracted", item.archetype),
        };
        let mut block = archetype.clone();
        let archetype_path = block.path.clone();
        let (archetype_buf, archetype_layout) = self.read(&archetype.path)?;
        let original = crate::blockinfo::read_block_info(&archetype_buf, &archetype_layout, &archetype.path)?;
        let archetype_ctx = Ctx { buf: &archetype_buf, layout: &archetype_layout, path: &archetype_path };
        for trigger in crate::block_triggers::legacy_triggers(&archetype_ctx, &original)? {
            let Some(variant) = block.variants.iter_mut().find(|v| {
                v.ground == trigger.ground
                    && v.index == trigger.index
                    && v.waypoint_trigger.is_none()
                    && v.waypoint_trigger_surface.is_none()
            }) else {
                continue;
            };
            variant.waypoint_trigger_surface = Some(self.add_surface(
                trigger.surface,
                format!("{path}#inherited-trigger-{:x}", trigger.start),
                &archetype_layout.head,
                &archetype_path,
            ));
        }
        let mut replaced_triggers = std::collections::HashSet::new();
        let customized: std::collections::HashSet<_> =
            item.mobils.iter().filter(|m| m.crystal.is_some()).map(|m| m.id).collect();
        for mobil in item.mobils {
            let (ground, index, group, sub) = crate::custom_block::mobil_key(mobil.id);
            let Some(v) = block.variants.iter_mut().find(|v| v.ground == ground && v.index == index) else {
                continue;
            };
            if v.mobils.get(group).and_then(|g| g.get(sub)).is_none() {
                continue;
            }
            let mut trigger = Trigger::Inherit;
            let model = if let Some(object) = mobil.object {
                Some(match object {
                    NodeLink::Null => EntModel::None,
                    NodeLink::Inline(so) => self.static_object(
                        so,
                        path,
                        &l.head,
                        format!("{path}#mobil{}", mobil.id),
                        MeshCollision::Generated,
                    ),
                    NodeLink::External(p) => self.static_file(&p, MeshCollision::Generated),
                    NodeLink::Earlier(index) => {
                        self.inline_static_object(path, index, format!("{path}#mobil{}", mobil.id))?
                    }
                })
            } else if let Some(start) = mobil.crystal.filter(|_| !item.compiled) {
                let crystal = crate::crystal::read_for_collision(&ctx, start, |p| self.crystal_material(p))?;
                if !crystal.triggers.is_empty() {
                    let s = crate::crystal::trigger(&crystal)?;
                    trigger =
                        Trigger::Replace(s.surf.is_some().then(|| {
                            self.add_surface(s, format!("{path}#trigger{}", mobil.id), &l.head, path)
                        }));
                }
                let s = crate::crystal::collision(&crystal)?;
                Some(if s.surf.is_none() {
                    EntModel::None
                } else {
                    EntModel::Static {
                        shape: Some(self.add_surface(s, format!("{path}#mobil{}", mobil.id), &l.head, path)),
                        mesh_collidable: true,
                        source: None,
                    }
                })
            } else {
                None
            };
            if let Some(t) = mobil.trigger {
                trigger = Trigger::Replace(match t {
                    NodeLink::Inline(s) => {
                        Some(self.add_surface(s, format!("{path}#trigger{}", mobil.id), &l.head, path))
                    }
                    NodeLink::External(p) => self.shape_file(&p),
                    NodeLink::Null => None,
                    NodeLink::Earlier(i) => Some(self.add_surface(
                        self.inline_surface(path, i)?,
                        format!("{path}#trigger{}", mobil.id),
                        &l.head,
                        path,
                    )),
                });
            }
            if let Some(model) = model {
                let prefab = format!("{path}#mobil{}", mobil.id);
                let mut ents = vec![Ent::identity(model)];
                if v.waypoint_trigger.is_none()
                    && v.waypoint_trigger_surface.is_none()
                    && let Trigger::Replace(Some(shape)) = trigger
                {
                    ents.push(Ent::identity(EntModel::BlockTrigger { waypoint: None, shape }));
                }
                self.cat.index.prefabs.insert(prefab.clone(), Prefab { ents });
                let m = &mut v.mobils[group][sub];
                m.prefab = Some(prefab);
                m.geom_translation = None;
                m.geom_rotation = None;
                let ov = original
                    .variants
                    .iter()
                    .find(|ov| (ov.kind == VariantKind::Ground) == ground && ov.index == index)
                    .context("custom archetype variant")?;
                let og = ov.mobils.get(group).context("custom archetype mobil group")?;
                if og.get(sub).context("custom archetype mobil")?.solid_frequency == 0
                    && let Some(companion) =
                        (1..og.len()).map(|i| (sub + i) % og.len()).find(|&i| og[i].solid_frequency != 0)
                {
                    let id = mobil.id - sub as u32 + companion as u32;
                    if !customized.contains(&id) {
                        let replacement = v.mobils[group][sub].clone();
                        *v.mobils[group].get_mut(companion).context("custom companion mobil")? = replacement;
                    }
                }
            }
            if (v.waypoint_trigger.is_some() || v.waypoint_trigger_surface.is_some())
                && let Trigger::Replace(shape) = trigger
                && replaced_triggers.insert((ground, index))
            {
                v.waypoint_trigger_surface = shape;
                v.waypoint_trigger = None;
            }
        }
        Ok(Some(block))
    }
}
