use super::{Instance, archives::Archives, model};
use crate::statics::{self, items::ItemSpec, packs::PackSource, place};
use anyhow::{Context, Result, ensure};
use gearbox_engine::{
    Iso,
    dyna::{DynaModel, KinematicModel},
    ghost::PlaybackTarget,
};
use gearbox_packs::{
    assets::{BlockLookup, Loc, ModifierRef, Role},
    catalog::EntModel,
    prefab::NodeLink,
};
use std::{
    collections::{HashMap, HashSet},
    rc::Rc,
};

const KINEMATIC_PARAMS: u32 = 0x2f0b_6000;

pub(super) struct Decoder<'a> {
    target: PlaybackTarget,
    archives: Archives<'a>,
    animation_ids: HashMap<String, u32>,
    models: HashMap<(String, u32, bool), DynaModel>,
    skins: HashMap<String, Rc<Skin>>,
    assets: HashMap<String, gearbox_packs::prefab::DynaObject>,
    pub animations: Vec<KinematicModel>,
    pub bodies: Vec<Instance>,
    pub omitted: Vec<usize>,
    fallbacks: HashMap<(u32, [u32; 12]), Vec<usize>>,
}

#[derive(Default)]
struct Skin {
    materials: HashSet<String>,
    replacements: HashMap<String, String>,
}

struct Placement<'a> {
    parent: place::Iso,
    phase: f32,
    modifier: Option<&'a str>,
    chain: Vec<Loc>,
}

impl Placement<'_> {
    fn modifier_ref(&self) -> Option<ModifierRef<'_>> {
        self.modifier.map(|path| ModifierRef { path, folder: None, keep_track_wall: false })
    }
}

impl<'a> Decoder<'a> {
    pub fn new(
        map: &gearbox_gbx::Map,
        packs: &'a gearbox_packs::packs::PackSet,
        target: PlaybackTarget,
    ) -> Self {
        Self {
            target,
            archives: Archives::new(map, packs),
            animation_ids: HashMap::new(),
            models: HashMap::new(),
            skins: HashMap::new(),
            assets: HashMap::new(),
            animations: Vec::new(),
            bodies: Vec::new(),
            omitted: Vec::new(),
            fallbacks: HashMap::new(),
        }
    }

    fn prefab(
        &mut self,
        source: &mut PackSource<'_>,
        path: &str,
        placement: &Placement<'_>,
        depth: usize,
        dynamic_index: &mut u32,
    ) -> Result<()> {
        ensure!(depth < 32, "physics prefab nesting too deep: {path}");
        let prefab = source
            .assets
            .index
            .prefabs
            .get(path)
            .with_context(|| format!("physics prefab absent: {path}"))?
            .clone();
        let has_physics = prefab.ents.iter().any(|entity| {
            matches!(&entity.model, EntModel::Dyna { dyna_shape: Some(id), .. }
                if source.assets.place(*id, Role::DynaShape, &[], &[]).surface.surf.is_some())
        });
        let raw = has_physics.then(|| self.archives.prefab(path)).transpose()?;
        for (index, entity) in prefab.ents.iter().enumerate() {
            let mut chain = placement.chain.clone();
            chain.push(Loc { rotation: entity.rotation, position: entity.position });
            let nested = Placement { chain, ..*placement };
            if let EntModel::Prefab(child) = &entity.model {
                self.prefab(source, child, &nested, depth + 1, dynamic_index)?;
            } else if let EntModel::Dyna { dyna_shape: Some(id), static_shape, source: asset_path, .. } =
                &entity.model
            {
                let surface =
                    source.assets.place(*id, Role::DynaShape, &[], placement.modifier_ref().as_slice());
                if surface.surface.surf.is_none() {
                    continue;
                }
                let raw = raw.as_ref().context("dynamic prefab archive absent")?;
                let asset_path = asset_path.clone().unwrap_or_else(|| format!("{path}#ent{index}"));
                self.body(
                    source,
                    &asset_path,
                    index,
                    &prefab,
                    raw,
                    &nested,
                    *static_shape,
                    &surface,
                    dynamic_index,
                )?;
            }
        }
        Ok(())
    }

    fn active(
        &mut self,
        path: &str,
        model: &NodeLink<gearbox_packs::prefab::Model>,
        params: Option<&(u32, Vec<u8>)>,
    ) -> Result<bool> {
        if !self.assets.contains_key(path) {
            let object = match model {
                NodeLink::Inline(gearbox_packs::prefab::Model::DynaObject(object)) => object.clone(),
                _ => gearbox_packs::map_model::dyna(&self.archives.read(path)?, path)?,
            };
            self.assets.insert(path.to_owned(), object);
        }
        let object = &self.assets[path];
        let asset = &object.physics;
        let timing = match params {
            Some((KINEMATIC_PARAMS, data)) => {
                let mut reader = gearbox_gbx::reader::Reader::new(data);
                ensure!(reader.u32()? == 2, "dynamic instance version: {path}");
                let period = reader.f32()?;
                reader.u32()?;
                let kinematic = reader.u32()? != 0;
                let period_max = reader.f32()?;
                let phase = reader.f32()?;
                let phase_max = reader.f32()?;
                kinematic.then_some((period, period_max, phase, phase_max))
            }
            _ => None,
        };
        let Some((period, period_max, phase, phase_max)) = timing else {
            let dynamic = !object.is_static
                && asset.animation.is_none()
                && !matches!(object.dyna_shape, NodeLink::Null);
            ensure!(!(dynamic && asset.dynamize_on_spawn), "non-kinematic dynamic item: {path}");
            return Ok(false);
        };
        ensure!(
            default_timing(period, period_max, phase, phase_max),
            "random or overridden animation timing: {path}"
        );
        ensure!(
            asset.animation.is_none() || !asset.physical_animation,
            "legacy physical location animation: {path}"
        );
        Ok(true)
    }

    fn constraint(
        prefab: &gearbox_packs::catalog::Prefab,
        raw: &gearbox_packs::prefab::Prefab,
        ordinal: u32,
    ) -> Result<Option<(usize, String)>> {
        for (index, entity) in prefab.ents.iter().enumerate() {
            let Some(params) = raw.ents.get(index).and_then(|entity| entity.params.as_ref()) else {
                continue;
            };
            if params.0 != 0x2f0c_8000 || params.1.len() != 36 {
                continue;
            }
            let words: Vec<_> =
                params.1.as_chunks::<4>().0.iter().map(|bytes| u32::from_le_bytes(*bytes)).collect();
            if words[1] != u32::MAX || words[2] != ordinal {
                continue;
            }
            ensure!(words[3..].iter().all(|&word| word == 0), "offset kinematic constraint");
            let path = match &entity.model {
                EntModel::Other { path: Some(path), .. } => path.clone(),
                _ => String::new(),
            };
            return Ok(Some((index, path)));
        }
        Ok(None)
    }

    fn body(
        &mut self,
        source: &mut PackSource<'_>,
        path: &str,
        index: usize,
        prefab: &gearbox_packs::catalog::Prefab,
        raw: &gearbox_packs::prefab::Prefab,
        placement: &Placement<'_>,
        static_shape: Option<usize>,
        surface: &gearbox_packs::assets::PlacedSurface<'_>,
        dynamic_index: &mut u32,
    ) -> Result<()> {
        let entity = raw.ents.get(index).context("dynamic entity metadata absent")?;
        if !self.active(path, &entity.model, entity.params.as_ref())? {
            return Ok(());
        }
        let ordinal = *dynamic_index;
        *dynamic_index += 1;
        let shape = source.shape(surface).map_err(anyhow::Error::msg)?;
        let skin = placement.modifier.map(|path| self.skin(source, path)).transpose()?;
        let animation = Self::constraint(prefab, raw, ordinal)?
            .map(|(constraint, animation_path)| {
                let animation_path = if animation_path.is_empty() {
                    format!("{path}#constraint{constraint}")
                } else {
                    animation_path
                };
                self.animation(&animation_path, &raw.ents[constraint], skin.as_deref())
            })
            .transpose()?;
        // Only the client clones a body for a visual material override. The server
        // keeps the original mass and center even when the skin replaces the motion.
        let cloned = if let Some(skin) = skin.filter(|_| self.target == PlaybackTarget::Client) {
            let materials = self.archives.visual_materials(path, &self.assets[path].mesh)?;
            materials.iter().any(|path| skin.materials.contains(&normalize(path)))
        } else {
            false
        };
        let key = (path.to_owned(), shape, cloned);
        let model = if let Some(model) = self.models.get(&key) {
            model.clone()
        } else {
            let model = model::body(&mut source.shapes, shape, self.assets[path].physics.mass, cloned)?;
            self.models.insert(key, model.clone());
            model
        };
        let raw_base = Iso::from_array(
            place::transform(place::compose(placement.parent, statics::packs::chain_iso(&placement.chain)))
                .map(f32::from_bits),
        );
        if let Some(id) = static_shape {
            let surface =
                source.assets.place(id, Role::DynaStaticShape, &[], placement.modifier_ref().as_slice());
            if surface.surface.surf.is_some() {
                let shape = source.shape(&surface).map_err(anyhow::Error::msg)?;
                let index = self
                    .fallbacks
                    .get_mut(&(shape, raw_base.to_array().map(f32::to_bits)))
                    .and_then(Vec::pop)
                    .with_context(|| format!("dynamic static fallback absent: {path}"))?;
                self.omitted.push(index);
            }
        }
        self.bodies.push(Instance {
            model,
            shape,
            animation,
            phase: placement.phase,
            placement: if animation.is_some() { Iso::IDENTITY.inv_mul(&raw_base) } else { raw_base },
        });
        Ok(())
    }

    fn skin(&mut self, source: &PackSource<'_>, modifier: &str) -> Result<Rc<Skin>> {
        if let Some(skin) = self.skins.get(modifier) {
            return Ok(Rc::clone(skin));
        }
        let info = source.assets.index.modifiers.get(modifier).context("dynamic modifier absent")?;
        let path = info.skin.as_ref().context("inline animation modifier skin")?;
        let mut skin = Skin::default();
        for (class, name, path) in gearbox_packs::material::skin_files(&self.archives.read(path)?)? {
            match class {
                0x0907_9000 => {
                    skin.materials.insert(normalize(&path));
                }
                0x2f0c_a000 => {
                    skin.replacements
                        .insert(normalize(&path), format!("{}{name}.KinematicConstraint.Gbx", info.folder));
                }
                _ => {}
            }
        }
        let skin = Rc::new(skin);
        self.skins.insert(modifier.to_owned(), Rc::clone(&skin));
        Ok(skin)
    }

    fn animation(
        &mut self,
        path: &str,
        constraint: &gearbox_packs::prefab::Ent,
        skin: Option<&Skin>,
    ) -> Result<u32> {
        let path = skin
            .and_then(|skin| skin.replacements.get(&normalize(path)))
            .map_or(path, String::as_str)
            .to_owned();
        if let Some(&index) = self.animation_ids.get(&path) {
            return Ok(index);
        }
        let archive = match &constraint.model {
            gearbox_packs::prefab::NodeLink::Inline(gearbox_packs::prefab::Model::Kinematic(animation)) => {
                animation.clone()
            }
            _ => gearbox_packs::map_model::animation(&self.archives.read(&path)?)
                .with_context(|| format!("kinematic {path}"))?,
        };
        let index = self.animations.len() as u32;
        self.animations.push(model::animation(&archive)?);
        self.animation_ids.insert(path, index);
        Ok(index)
    }

    pub fn traverse(
        &mut self,
        map: &gearbox_gbx::Map,
        source: &mut PackSource<'_>,
        specs: &[ItemSpec],
    ) -> Result<()> {
        for (index, spec) in specs.iter().enumerate().rev() {
            self.fallbacks
                .entry((spec.shape, spec.transform.to_array().map(f32::to_bits)))
                .or_default()
                .push(index);
        }
        self.blocks(map, source)?;
        self.items(map, source)?;
        self.decoration(map, source)
    }

    fn block_prefab(source: &PackSource<'_>, key: &statics::BlockKey) -> Result<Option<String>> {
        let asset = match source.assets.block_in(&key.name, &source.env) {
            BlockLookup::Block(asset) => asset,
            BlockLookup::Null => return Ok(None),
            BlockLookup::Missing => anyhow::bail!("dynamic block asset absent"),
        };
        let (_, prefab) = key
            .resolve(asset)
            .map_err(anyhow::Error::msg)
            .with_context(|| format!("dynamic block {}", key.name))?;
        Ok(prefab.map(str::to_owned))
    }

    fn blocks(&mut self, map: &gearbox_gbx::Map, source: &mut PackSource<'_>) -> Result<()> {
        for block in map.blocks.iter().chain(&map.baked_blocks) {
            let key = statics::BlockKey::of(block);
            let Some(prefab) = Self::block_prefab(source, &key)? else { continue };
            let geometry = source.catalog.geometry(&key).context("dynamic block placement absent")?;
            let placement = Placement {
                parent: statics::model::block_iso_with(block, &geometry),
                phase: 0.0,
                modifier: None,
                chain: Vec::new(),
            };
            self.prefab(source, &prefab, &placement, 0, &mut 0)?;
        }
        Ok(())
    }

    fn items(&mut self, map: &gearbox_gbx::Map, source: &mut PackSource<'_>) -> Result<()> {
        for item in &map.items {
            let name = item.model.as_deref().context("dynamic item without model")?;
            let path =
                source.assets.find_anchored_item(item, &source.env).context("dynamic item asset absent")?;
            let models = source.assets.index.items[path].models((item.flags >> 8) as usize).to_vec();
            let modifier = source.assets.index.items[path].material_modifier.clone();
            for model in models {
                if let EntModel::Dyna { dyna_shape: Some(id), source: asset, .. } = &model
                    && source.assets.place(*id, Role::DynaShape, &[], &[]).surface.surf.is_some()
                {
                    let asset = asset.as_deref().context("direct dynamic item asset absent")?;
                    ensure!(
                        !self.active(asset, &NodeLink::Null, None)?,
                        "direct dynamic item animation: {name}"
                    );
                }
                if let EntModel::Prefab(prefab) = model {
                    let placement = Placement {
                        parent: statics::anchored::item_iso(item),
                        phase: item.anim_phase as f32 * 0.125,
                        modifier: modifier.as_deref(),
                        chain: Vec::new(),
                    };
                    self.prefab(source, &prefab, &placement, 0, &mut 0)?;
                }
            }
        }
        Ok(())
    }

    fn decoration(&mut self, map: &gearbox_gbx::Map, source: &mut PackSource<'_>) -> Result<()> {
        let decoration = statics::packs::decoration(source.assets, map).cloned();
        let Some(decoration) = decoration.filter(|deco| deco.map.is_some()) else { return Ok(()) };
        let size = decoration.map_size.context("decoration without map dimensions")?;
        let location = statics::decoration::deco_location(size, decoration.size);
        for (name, direction, coord, flags) in decoration.blocks {
            let key = statics::BlockKey {
                name,
                flags,
                variant: (flags & 0x3f) as u8,
                sub_variant: ((flags >> 6) & 0x3f) as u8,
                has_waypoint: false,
            };
            let Some(prefab) = Self::block_prefab(source, &key)? else { continue };
            let geometry = source.catalog.geometry(&key).context("decoration dynamic geometry absent")?;
            let placement = Placement {
                parent: place::grid_iso_in(
                    statics::decoration::DECO_CELL,
                    Some(location),
                    coord,
                    direction as u32,
                    geometry.size,
                    geometry.offset,
                ),
                phase: 0.0,
                modifier: None,
                chain: Vec::new(),
            };
            self.prefab(source, &prefab, &placement, 0, &mut 0)?;
        }
        Ok(())
    }
}

fn normalize(path: &str) -> String {
    path.replace('/', "\\").to_lowercase()
}

// A range with identical endpoints always samples the same period.
// Some embedded items encode the default this way instead of omitting the maximum.
fn default_timing(period: f32, period_max: f32, phase: f32, phase_max: f32) -> bool {
    period == 1.0 && (period_max < 0.0 || period_max == period) && phase < 0.0 && phase_max < 0.0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[cfg(all(target_os = "linux", target_env = "gnu"))]
    #[test]
    fn only_the_client_clones_a_body_whose_skin_changes_its_material() {
        use gearbox_engine::Vec3;
        use gearbox_gbx::map::{EmbeddedData, EmbeddedFile};
        use gearbox_packs::{
            assets::{Assets, PlacedSurface},
            packs::PackSet,
            prefab,
            surface::{MeshTri, Surf, SurfNode, Surface},
        };

        let words = |words: &[u32]| words.iter().flat_map(|word| word.to_le_bytes()).collect::<Vec<u8>>();
        let material = "Level.Material.Gbx";
        let mut mesh = b"GBX\x06\0BUUR".to_vec();
        mesh.extend(words(&[0x090bb000, 0, 2, 1, 0, 0, 0, material.len() as u32]));
        mesh.extend(material.as_bytes());
        mesh.extend(words(&[1, 0, 0]));
        mesh.extend(words(&[0x090bb000, 29, u32::MAX, 0, 10, 0, 0, 0, 10, 1, 1]));
        let map = gearbox_gbx::Map {
            collection: Some("Stadium".into()),
            embedded: EmbeddedData {
                files: vec![EmbeddedFile { path: "Obstacle.Mesh.Gbx".into(), data: mesh, item_model: None }],
                ..Default::default()
            },
            ..Default::default()
        };
        let packs = PackSet::open(&std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src")).unwrap();
        let assets = statics::MapAssets { assets: Assets::from_catalog(Default::default()), packs: &packs };

        let object = prefab::DynaObject {
            version: 0,
            mesh: NodeLink::External("Obstacle.Mesh.Gbx".into()),
            is_static: false,
            dyna_shape: NodeLink::Null,
            static_shape: NodeLink::Null,
            physics: gearbox_packs::map_model::Dyna {
                dynamize_on_spawn: false,
                mass: 6.0,
                animation: None,
                physical_animation: false,
            },
        };
        let [off, one] = [(-1.0f32).to_bits(), 1.0f32.to_bits()];
        let raw = prefab::Prefab {
            version: 0,
            url: String::new(),
            ents: vec![prefab::Ent {
                model_index: 0,
                model: NodeLink::Inline(prefab::Model::DynaObject(object)),
                rotation: Loc::IDENTITY.rotation,
                position: Loc::IDENTITY.position,
                params: Some((KINEMATIC_PARAMS, words(&[2, one, 0, 1, off, off, off]))),
                name: String::new(),
            }],
        };
        let surface = Surface {
            version: 0,
            surf_version: 0,
            surf: Some(SurfNode {
                kind: 0,
                surf: Surf::Mesh {
                    version: 0,
                    vertices: vec![[0.0; 3], [8.0, 4.0, 0.0], [0.0, 0.0, 2.0]],
                    triangles: vec![MeshTri { v: [0, 1, 2], flags: [0; 2], material: 0 }],
                },
                gameplay_main_dir: None,
            }),
            materials: vec![],
            material_ids: vec![],
        };
        let surface = PlacedSurface {
            id: 0,
            role: Role::DynaShape,
            surface: &surface,
            loc: Loc::IDENTITY,
            chain: vec![],
            materials: vec![],
            modified: false,
            mergeable: false,
            vertex_loc: None,
        };
        let placement =
            Placement { parent: place::IDENTITY, phase: 0.0, modifier: Some("Skin"), chain: vec![] };
        let model = |target, skinned: &str| {
            let mut source = PackSource::for_map(&assets, &map).unwrap();
            let mut decoder = Decoder::new(&map, &packs, target);
            let skin = Skin { materials: [normalize(skinned)].into(), ..Default::default() };
            decoder.skins.insert("Skin".into(), Rc::new(skin));
            let prefab = Default::default();
            decoder
                .body(&mut source, "Obstacle", 0, &prefab, &raw, &placement, None, &surface, &mut 0)
                .unwrap();
            decoder.bodies.remove(0).model
        };

        let original = model(PlaybackTarget::Client, "Other.Material.Gbx");
        assert_eq!((original.mass, original.center()), (6.0, Vec3::new(4.0, 2.0, 1.0)));
        assert_eq!(model(PlaybackTarget::DedicatedServer, material), original);
        let cloned = model(PlaybackTarget::Client, material);
        assert_eq!((cloned.mass, cloned.center()), (1.0, Vec3::ZERO));
    }

    #[test]
    fn only_default_animation_timing_is_supported() {
        assert!(default_timing(1.0, -1.0, -1.0, -1.0));
        assert!(default_timing(1.0, 1.0, -1.0, -1.0));
        assert!(!default_timing(1.0, 1.0001, -1.0, -1.0));
        assert!(!default_timing(1.0, 0.5, -1.0, -1.0));
        assert!(!default_timing(2.0, 2.0, -1.0, -1.0));
        assert!(!default_timing(1.0, 1.0, 0.0, -1.0));
        assert!(!default_timing(1.0, 1.0, -1.0, 0.0));
        assert!(!default_timing(1.0, f32::NAN, -1.0, -1.0));
    }
}
