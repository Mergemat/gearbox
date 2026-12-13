use std::collections::HashMap;

use crate::statics::items::Kind;
use gearbox_packs::assets::{Assets, BlockLookup, ModifierRef, PlacedSurface, Role};
use gearbox_packs::catalog::Decoration;

mod embedded;
mod surfaces;
pub use embedded::add_map_items;
use surfaces::{ShapeKey, gameplay_effect};

use crate::statics::model::{BlockKey, BlockModel, Catalog, Part, PartLocation};
use crate::statics::place::Iso;
use crate::statics::veget::Orientation;

pub fn environment(map: &gearbox_gbx::Map) -> Result<&'static str, String> {
    collection_environment(map.collection.as_deref().or(map.decoration_collection.as_deref()))
}

pub fn decoration_environment(map: &gearbox_gbx::Map) -> Result<&'static str, String> {
    collection_environment(map.decoration_collection.as_deref().or(map.collection.as_deref()))
}

pub fn decoration<'a>(assets: &'a Assets, map: &gearbox_gbx::Map) -> Option<&'a Decoration> {
    assets.decoration(map.decoration.as_deref()?, decoration_environment(map).ok()?)
}

fn collection_environment(c: Option<&str>) -> Result<&'static str, String> {
    gearbox_packs::packs::environment(c)
        .ok_or_else(|| format!("collection {c:?} not mapped to an environment yet"))
}

pub fn map_cell(assets: &Assets, map: &gearbox_gbx::Map) -> [f32; 3] {
    let [x, h, y0] = crate::statics::place::CELL;
    let level0 = decoration(assets, map).and_then(|d| d.level0);
    [x, h, level0.map_or(y0, |n| -(n as f32) * h)]
}

#[derive(Clone)]
struct CachedBlock<'a> {
    model: BlockModel,
    trees: Vec<PlacedSurface<'a>>,
}

pub struct PackSource<'a> {
    pub assets: &'a Assets,
    pub catalog: Catalog,
    pub env: String,
    pub shapes: Vec<gearbox_engine::static_world::Shape>,
    pub gameplay: HashMap<u32, crate::gameplay::gates::Properties>,
    shape_cache: HashMap<ShapeKey, u32>,
    tree_scales: HashMap<(usize, i32), f32>,
    models: HashMap<(BlockKey, Mods), Result<CachedBlock<'a>, String>>,
    mods_cache: HashMap<ModsKey, Mods>,
}

fn iso_of(l: &gearbox_packs::assets::Loc) -> Iso {
    let [x, y, z, w] = l.rotation;
    Iso { q: [w, x, y, z], p: l.position }
}

pub fn chain_iso(chain: &[gearbox_packs::assets::Loc]) -> Iso {
    chain
        .iter()
        .rev()
        .map(iso_of)
        .reduce(|child, parent| crate::statics::place::compose(parent, child))
        .unwrap_or(crate::statics::place::IDENTITY)
}

impl<'a> PackSource<'a> {
    pub fn for_map(assets: &'a super::MapAssets<'_>, map: &gearbox_gbx::Map) -> anyhow::Result<Self> {
        Ok(Self {
            assets: &assets.assets,
            catalog: assets.geometry(map)?,
            env: environment(map).map_err(anyhow::Error::msg)?.to_string(),
            shapes: Vec::new(),
            gameplay: HashMap::new(),
            shape_cache: HashMap::new(),
            tree_scales: HashMap::new(),
            models: HashMap::new(),
            mods_cache: HashMap::new(),
        })
    }

    fn modifiers(
        &mut self,
        map: &gearbox_gbx::Map,
        grid: &crate::statics::instancing::Grid,
        block: &gearbox_gbx::map::Block,
        depth: usize,
    ) -> Result<Mods, String> {
        if depth > 256 {
            return Err("modifier parents nested too deep".into());
        }
        let memo = (
            block.name.clone(),
            block.skin.as_ref().and_then(|s| s.first()).cloned(),
            block.coord,
            block.dir,
            block.flags,
            block.free.map(|(position, angles)| (position.map(f32::to_bits), angles.map(f32::to_bits))),
        );
        if let Some(modifier) = self.mods_cache.get(&memo) {
            return Ok(modifier.clone());
        }
        let assets = self.assets;
        let Some(info) = assets.block_in(&block.name, &self.env).block() else { return Ok([None, None]) };
        let key = BlockKey::of(block);
        let is_clip = gearbox_packs::blockinfo::is_clip(info.class_id);
        let geometry = self.catalog.geometry(&key);
        let clip_parent = || match &geometry {
            Some(geometry) => crate::statics::instancing::clip_parent(map, grid, block, geometry)
                .map_err(|error| error.to_string()),
            None => Ok(None),
        };
        let inherited = if is_clip && info.clip_type != 0 && info.material_modifier.is_none() {
            clip_parent()?.map(|p| self.modifiers(map, grid, p, depth + 1)).transpose()?
        } else {
            None
        };
        let [i1, i2] = inherited.unwrap_or([None, None]);
        let own = |modifier: &Option<String>| modifier.clone().map(|modifier| (modifier, None, false));
        let mut slots = [own(&info.material_modifier).or(i1), own(&info.material_modifier2).or(i2)];
        let skin = block.skin.as_ref().and_then(|s| s.first()).filter(|s| !s.is_empty());
        let owned = [info.material_modifier.is_some(), info.material_modifier2.is_some()];
        for (slot, own) in slots.iter_mut().zip(owned) {
            let Some((path, folder @ None, _)) = slot else { continue };
            if own && let Some(s) = skin {
                let dir = &path[..path.rfind('\\').map_or(0, |i| i + 1)];
                *folder = Some(format!("{dir}{s}"));
            }
        }
        if let Some((_, _, keep)) = &mut slots[0] {
            *keep = map.flags.is_some_and(|f| f & 4 == 0);
        }
        self.mods_cache.insert(memo, slots.clone());
        Ok(slots)
    }

    fn surfaces(&self, key: &BlockKey, mods: &Mods) -> Result<Vec<PlacedSurface<'a>>, String> {
        let assets = self.assets;
        let block = assets.block_in(&key.name, &self.env).block().ok_or("unknown block")?;
        let (variant, prefab) = key.resolve(block)?;
        let mut mods: Vec<ModifierRef> = mods
            .iter()
            .flatten()
            .map(|(path, folder, keep)| ModifierRef {
                path,
                folder: folder.as_deref(),
                keep_track_wall: *keep,
            })
            .collect();
        if let Some(p) = assets.index.collection_modifiers.get(&self.env) {
            mods.push(ModifierRef { path: p, folder: None, keep_track_wall: false });
        }
        let mut out = match prefab {
            Some(prefab) => assets.prefab_surfaces_with(prefab, &mods).map_err(|e| e.to_string())?,
            None => Vec::new(),
        };
        if let Some(id) = variant.waypoint_trigger_surface {
            let role = if key.has_waypoint || block.waypoint.is_some() {
                Role::Waypoint(u32::MAX)
            } else {
                Role::BlockTrigger(None)
            };
            out.push(assets.place(id, role, &[], &mods));
        } else if variant.waypoint_trigger.is_some() {
            return Err("waypoint trigger shape not extracted".into());
        }
        Ok(out)
    }

    fn build(&mut self, key: &BlockKey, mods: &Mods) -> Result<CachedBlock<'a>, String> {
        let geometry = self.catalog.geometry(key).ok_or("no placement metadata")?;
        let mut parts = Vec::new();
        let mut trees = Vec::new();
        for mut placed in self.surfaces(key, mods)? {
            if placed.role == Role::BlockTrigger(None)
                && ((placed.surface.materials.is_empty() && placed.surface.material_ids.is_empty())
                    || gameplay_effect(&placed) == Some(0))
            {
                continue;
            }
            if placed.role == Role::SpecialTrigger {
                placed.role = Role::BlockSpecialTrigger;
            }
            if self.assets.index.surfaces[placed.id].tree.is_some() {
                trees.push(placed);
                continue;
            }
            let kind = match placed.role {
                Role::Collision | Role::DynaStaticShape => Kind::Solid,
                Role::Waypoint(_) | Role::BlockTrigger(Some(_)) => Kind::Waypoint(None),
                Role::SpecialTrigger | Role::BlockSpecialTrigger | Role::BlockTrigger(None) => Kind::Gate,
                Role::DynaShape => continue,
            };
            let shape = self.shape(&placed)?;
            let local = chain_iso(&placed.chain);
            parts.push(Part {
                shape,
                location: if matches!(placed.role, Role::BlockTrigger(_))
                    || (matches!(kind, Kind::Waypoint(_)) && local == crate::statics::place::IDENTITY)
                {
                    PartLocation::Block
                } else {
                    PartLocation::Local(local)
                },
                kind,
            });
        }
        crate::sort_by_key(&mut parts, |p| match p.kind {
            Kind::Solid => 0,
            Kind::Gate => 1,
            Kind::Waypoint(_) | Kind::DecorationWaypoint => 2,
        });
        Ok(CachedBlock { model: BlockModel { geometry, parts }, trees })
    }

    fn tree_instance(
        &mut self,
        placed: &PlacedSurface<'_>,
        pose: Iso,
        orientation: Orientation,
    ) -> Result<(Iso, u32), String> {
        let params = self.assets.index.surfaces[placed.id].tree.ok_or("tree parameters missing")?;
        let (pose, scale) = crate::statics::veget::placement(pose, params, orientation);
        let bin = gearbox_engine::numeric::lroundf(
            ((scale - params.scale_variation) / (1.0 - params.scale_variation)) * 7.0,
        );
        if !(0..8).contains(&bin) {
            return Err(format!("tree scale cache slot {bin}"));
        }
        let scale = if bin == 7 { 1.0 } else { *self.tree_scales.entry((placed.id, bin)).or_insert(scale) };
        Ok((pose, self.shape_scaled(placed, scale)?))
    }

    pub fn item_parts(
        &mut self,
        anchored: &gearbox_gbx::map::Item,
        iso: Iso,
        location: ([f32; 9], [f32; 3]),
    ) -> Result<Vec<(Role, u32, gearbox_engine::Iso)>, String> {
        let assets = self.assets;
        let name = anchored.model.as_deref().ok_or("item without a model")?;
        let path =
            assets.find_anchored_item(anchored, &self.env).ok_or_else(|| format!("unknown item {name}"))?;
        let variant = (anchored.flags >> 8) as usize;
        let item = &assets.index.items[path];
        let models = item.models(variant);
        if models.iter().any(|model| matches!(model, gearbox_packs::catalog::EntModel::Vehicle { .. })) {
            return Err(format!("{path}: parked vehicle body not simulated"));
        }
        if item.models.is_empty() && item.variants.is_empty() {
            let why = assets
                .index
                .errors
                .iter()
                .find(|error| error.starts_with(path))
                .cloned()
                .unwrap_or_else(|| "item physics model not extracted".into());
            return Err(format!("{path}: {why}"));
        }
        let mut out = Vec::new();
        let mut dynamic = false;
        for placed in assets.item_model_variant(path, variant).map_err(|e| e.to_string())? {
            match placed.role {
                Role::Collision | Role::SpecialTrigger | Role::Waypoint(_) | Role::DynaStaticShape => {}
                Role::BlockSpecialTrigger | Role::BlockTrigger(_) => {
                    return Err("block trigger used as an anchored item".into());
                }
                Role::DynaShape => {
                    dynamic = true;
                    continue;
                }
            }
            let local = (!placed.chain.is_empty()).then(|| chain_iso(&placed.chain));
            let pose = local.map_or(iso, |local| crate::statics::place::compose(iso, local));
            let (transform, shape) = match assets.index.surfaces[placed.id].tree {
                Some(_) => {
                    let orientation = if local.is_none() { Orientation::Random } else { Orientation::Kept };
                    let (pose, shape) = self.tree_instance(&placed, pose, orientation)?;
                    (crate::statics::place::transform(pose), shape)
                }
                None => (
                    local.map_or_else(
                        || crate::statics::place::transform_matrix(location),
                        |_| crate::statics::place::transform(pose),
                    ),
                    self.shape(&placed)?,
                ),
            };
            out.push((placed.role, shape, gearbox_engine::Iso::from_array(transform.map(f32::from_bits))));
        }
        crate::sort_by_key(&mut out, |p| match p.0 {
            Role::Waypoint(_) => 1,
            Role::SpecialTrigger => 2,
            _ => 0,
        });
        let empty = models.iter().all(|m| matches!(m, gearbox_packs::catalog::EntModel::None));
        if out.is_empty() && !dynamic && !empty {
            return Err(format!(
                "{path}: item has no decoded collision parts \
                 (mesh-collidable Solid2Model or unsupported item model)",
            ));
        }
        out.retain(|(role, ..)| !matches!(role, Role::Waypoint(0 | 3 | 5)));
        Ok(out)
    }

    fn model_with(&mut self, key: &BlockKey, mods: Mods) -> Result<CachedBlock<'a>, String> {
        let cache_key = (key.clone(), mods);
        if let Some(model) = self.models.get(&cache_key) {
            return model.clone();
        }
        let model = self.build(key, &cache_key.1);
        self.models.insert(cache_key, model.clone());
        model
    }

    pub fn null_block(&self, block: &gearbox_gbx::map::Block) -> bool {
        matches!(self.assets.block_in(&block.name, &self.env), BlockLookup::Null)
    }

    pub fn block_model(&mut self, key: &BlockKey) -> Result<BlockModel, String> {
        let info = self.assets.block_in(&key.name, &self.env).block();
        let mods = [
            info.and_then(|block| block.material_modifier.clone()).map(|path| (path, None, false)),
            info.and_then(|block| block.material_modifier2.clone()).map(|path| (path, None, false)),
        ];
        self.model_with(key, mods).map(|cached| cached.model)
    }

    pub fn block_model_at(
        &mut self,
        map: &gearbox_gbx::Map,
        grid: &crate::statics::instancing::Grid,
        b: &gearbox_gbx::map::Block,
    ) -> Result<BlockModel, String> {
        let key = BlockKey::of(b);
        let mods = self.modifiers(map, grid, b, 0)?;
        let cached = self.model_with(&key, mods)?;
        let mut model = cached.model;
        let parent = crate::statics::model::block_iso_with(b, &model.geometry);
        for placed in cached.trees {
            let pose = crate::statics::place::compose(parent, chain_iso(&placed.chain));
            let (pose, shape) = self.tree_instance(&placed, pose, Orientation::Kept)?;
            model.parts.push(Part { shape, location: PartLocation::World(pose), kind: Kind::Solid });
        }
        Ok(model)
    }
}

type Mods = [Option<(String, Option<String>, bool)>; 2];
type ModsKey = (String, Option<String>, [i32; 3], u8, u32, Option<([u32; 3], [u32; 3])>);
