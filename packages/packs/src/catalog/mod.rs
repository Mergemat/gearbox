mod blocks;
mod cache;
mod collision;
mod decorations;
mod items;
mod materials;
mod prefabs;

use std::collections::{BTreeMap, HashSet, VecDeque};

use anyhow::Result;
use serde::{Deserialize, Serialize};

use crate::packs::{PackSet, path_key};
use crate::surface::{SurfMaterial, Surface};
use collision::StaticFile;

pub use blocks::{custom_block_name, names_custom_block};
pub(crate) use cache::cache_key;
pub use cache::{PAKS, cached, crawl_cached};

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct Block {
    #[serde(default)]
    pub name: Option<String>,
    pub path: String,
    pub class_id: u32,
    #[serde(default)]
    pub waypoint: Option<String>,
    #[serde(default)]
    pub no_respawn: bool,
    pub variants: Vec<Variant>,
    pub material_modifier: Option<String>,
    pub material_modifier2: Option<String>,
    #[serde(default)]
    pub clip_type: u32,
    #[serde(default)]
    pub symmetrical_clip: Option<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct Variant {
    pub ground: bool,
    pub index: usize,
    pub mobils: Vec<Vec<Mobil>>,
    #[serde(default)]
    pub units: Vec<[i32; 3]>,
    #[serde(default)]
    pub unit_clips: Vec<Vec<String>>,
    #[serde(default)]
    pub waypoint_trigger: Option<String>,
    #[serde(default)]
    pub waypoint_trigger_surface: Option<usize>,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct Mobil {
    pub prefab: Option<String>,
    pub geom_translation: Option<[f32; 3]>,
    pub geom_rotation: Option<[f32; 3]>,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub enum EntModel {
    None,
    Prefab(String),
    Static {
        shape: Option<usize>,
        mesh_collidable: bool,
        source: Option<String>,
    },
    Surface(usize),
    Trigger {
        waypoint: Option<u32>,
        shape: Option<usize>,
        mergeable: bool,
        #[serde(default)]
        loc: Option<[f32; 12]>,
    },
    BlockTrigger {
        waypoint: Option<u32>,
        shape: usize,
    },
    Dyna {
        dyna_shape: Option<usize>,
        static_shape: Option<usize>,
        is_static: bool,
        source: Option<String>,
    },
    Other {
        class_id: Option<u32>,
        path: Option<String>,
    },
    Vehicle {
        physics: String,
        visual: String,
    },
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct Ent {
    pub model: EntModel,
    pub rotation: [f32; 4],
    pub position: [f32; 3],
    pub params_class: Option<u32>,
    pub name: String,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Default)]
pub struct Prefab {
    pub ents: Vec<Ent>,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct SurfaceInfo {
    pub source: String,
    pub materials: Vec<Option<String>>,
    #[serde(default)]
    pub extra_refs: u32,
    #[serde(default)]
    pub tree: Option<crate::veget::Params>,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct Modifier {
    pub skin: Option<String>,
    pub folder: String,
    pub skinned: Vec<(String, String)>,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Default)]
pub struct Index {
    pub blocks: BTreeMap<String, Block>,
    #[serde(skip)]
    pub custom_blocks: BTreeMap<String, Option<Block>>,
    pub prefabs: BTreeMap<String, Prefab>,
    pub surfaces: Vec<SurfaceInfo>,
    pub materials: BTreeMap<String, (u8, u8)>,
    pub modifiers: BTreeMap<String, Modifier>,
    #[serde(default)]
    pub items: BTreeMap<String, Item>,
    #[serde(default)]
    pub decorations: BTreeMap<String, Decoration>,
    #[serde(default)]
    pub collection_modifiers: BTreeMap<String, String>,
    pub errors: Vec<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Default)]
pub struct Decoration {
    pub name: String,
    pub map: Option<String>,
    pub collection: Option<String>,
    pub size: [i32; 3],
    pub map_size: Option<[i32; 3]>,
    pub blocks: Vec<(String, u8, [i32; 3], u32)>,
    #[serde(default)]
    pub level0: Option<u32>,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Default)]
pub struct Item {
    pub models: Vec<EntModel>,
    #[serde(default)]
    pub variants: Vec<Vec<EntModel>>,
    #[serde(default)]
    pub material_modifier: Option<String>,
}

impl Item {
    pub fn models(&self, variant: usize) -> &[EntModel] {
        if self.variants.is_empty() {
            &self.models
        } else {
            self.variants.get(variant).unwrap_or(&self.variants[0])
        }
    }
}

#[derive(Default, Serialize, Deserialize)]
pub struct Catalog {
    pub index: Index,
    pub surfaces: Vec<Surface>,
}

impl Ent {
    pub(crate) fn identity(model: EntModel) -> Self {
        Self {
            model,
            rotation: [0.0, 0.0, 0.0, 1.0],
            position: [0.0; 3],
            params_class: None,
            name: String::new(),
        }
    }
}

impl Catalog {
    pub(crate) fn push_surface(
        &mut self,
        surface: Surface,
        source: String,
        head: &crate::unpack::GbxHead,
        own: &str,
    ) -> usize {
        let materials = surface
            .materials
            .iter()
            .map(|m| match m {
                SurfMaterial::Material(i) => head.ref_path(own, *i),
                SurfMaterial::SurfaceId(_) => None,
            })
            .collect();
        let index = self.surfaces.len();
        self.surfaces.push(surface);
        self.index.surfaces.push(SurfaceInfo { source, materials, extra_refs: 0, tree: None });
        index
    }
}

pub trait Source {
    fn read_path(&self, path: &str) -> Result<Vec<u8>>;
    fn class_of(&self, path: &str) -> Option<u32>;
}

impl Source for PackSet {
    fn read_path(&self, path: &str) -> Result<Vec<u8>> {
        PackSet::read_path(self, path)
    }
    fn class_of(&self, path: &str) -> Option<u32> {
        self.find(path).map(|r| self.paks[r.pak].files[r.file].class_id)
    }
}

struct Crawler<'a> {
    set: &'a dyn Source,
    cat: Catalog,
    prefab_queue: VecDeque<String>,
    seen_prefabs: HashSet<String>,
    seen_modifiers: HashSet<String>,
    reading_blocks: HashSet<String>,
    reading_models: HashSet<(String, u32)>,
    shape_files: BTreeMap<String, Option<usize>>,
    static_files: BTreeMap<String, StaticFile>,
    shared_statics: BTreeMap<(String, u32), EntModel>,
    shared_models: BTreeMap<(String, u32), EntModel>,
    id_base: usize,
}

impl<'a> Crawler<'a> {
    fn new(set: &'a dyn Source, id_base: usize) -> Self {
        Self {
            set,
            cat: Catalog::default(),
            prefab_queue: VecDeque::new(),
            seen_prefabs: HashSet::new(),
            seen_modifiers: HashSet::new(),
            reading_blocks: HashSet::new(),
            reading_models: HashSet::new(),
            shape_files: BTreeMap::new(),
            static_files: BTreeMap::new(),
            shared_statics: BTreeMap::new(),
            shared_models: BTreeMap::new(),
            id_base,
        }
    }

    fn reuse(&mut self, known: &Index) {
        self.seen_prefabs.extend(known.prefabs.keys().map(|p| path_key(p)));
        self.shape_files.extend(
            known
                .surfaces
                .iter()
                .enumerate()
                .filter(|(_, s)| !s.source.contains('#'))
                .map(|(i, s)| (path_key(&s.source), Some(i))),
        );
        for p in known.prefabs.values() {
            for e in &p.ents {
                if let EntModel::Static { source: Some(s), .. } = &e.model {
                    self.static_files.insert(path_key(s), StaticFile::Model(e.model.clone()));
                }
            }
        }
        self.cat.index.modifiers = known.modifiers.clone();
        self.cat.index.materials = known.materials.clone();
    }

    fn read(&self, path: &str) -> Result<(Vec<u8>, crate::nodes::Layout)> {
        let buf = self.set.read_path(path)?;
        let l = crate::nodes::layout(&buf)?;
        Ok((buf, l))
    }

    fn add_surface(&mut self, s: Surface, source: String, head: &crate::unpack::GbxHead, own: &str) -> usize {
        self.id_base + self.cat.push_surface(s, source, head, own)
    }

    fn enqueue(&mut self, path: &str) {
        if self.seen_prefabs.insert(path_key(path)) {
            self.prefab_queue.push_back(path.to_string());
        }
    }

    fn finish(mut self, extra_materials: Vec<String>) -> Catalog {
        while let Some(p) = self.prefab_queue.pop_front() {
            if let Err(e) = self.prefab(&p) {
                self.cat.index.errors.push(format!("{p}: {e}"));
            }
        }
        let materials: Vec<_> =
            self.cat.index.surfaces.iter().flat_map(|s| s.materials.iter().flatten().cloned()).collect();
        for path in materials.into_iter().chain(extra_materials) {
            self.material(&path);
        }
        self.cat
    }
}

pub fn crawl(set: &PackSet, paks: &[&str]) -> Result<Catalog> {
    let mut c = Crawler::new(set, 0);
    let mut block_files = Vec::new();
    let mut item_files = Vec::new();
    let mut material_files = Vec::new();
    let mut decoration_files = Vec::new();
    let mut collection_files = Vec::new();
    for (r, f) in set.files() {
        let Some(name) = set.paks[r.pak].path.file_name() else { continue };
        let pname = name.to_string_lossy().to_lowercase();
        if !paks.iter().any(|p| pname.contains(p)) {
            continue;
        }
        let fp = set.paks[r.pak].file_path(r.file);
        if crate::blockinfo::is_block_info(f.class_id) {
            block_files.push(fp);
            continue;
        }
        let lower = fp.to_lowercase();
        if f.class_id == 0x2e002000 && lower.ends_with(".item.gbx") {
            item_files.push(fp);
        } else if f.class_id == 0x09079000 && lower.ends_with(".material.gbx") {
            material_files.push(fp);
        } else if f.class_id == 0x03038000 && lower.ends_with(".decoration.gbx") {
            decoration_files.push(fp);
        } else if f.class_id == 0x03033000 && lower.ends_with(".collection.gbx") {
            collection_files.push(fp);
        }
    }
    for path in collection_files {
        let Ok(buf) = set.read_path(&path) else { continue };
        let Some(Ok(head)) = crate::unpack::parse_head(&buf) else { continue };
        let modifier = head
            .ref_files
            .keys()
            .filter_map(|&i| head.ref_path(&path, i))
            .find(|p| p.to_lowercase().ends_with(".terrainmodifier.gbx"));
        if let Some(m) = modifier {
            c.modifier(&m);
            c.cat.index.collection_modifiers.insert(crate::packs::block_name(&path).to_string(), m);
        }
    }
    for path in decoration_files {
        match decorations::decoration(set, &path) {
            Ok(d) => {
                c.cat.index.decorations.insert(path, d);
            }
            Err(e) => c.cat.index.errors.push(format!("{path}: {e}")),
        }
    }
    for path in block_files {
        match c.block(&path) {
            Ok(block) => {
                c.cat.index.blocks.insert(path, block);
            }
            Err(e) => c.cat.index.errors.push(format!("{path}: {e}")),
        }
    }
    for path in item_files {
        match c.item(&path) {
            Ok(it) => {
                if let Some(modifier) = &it.material_modifier {
                    c.modifier(modifier);
                }
                c.cat.index.items.insert(path, it);
            }
            Err(e) => c.cat.index.errors.push(format!("{path}: {e}")),
        }
    }
    Ok(c.finish(material_files))
}

pub fn crawl_embedded(
    src: &dyn Source,
    items: &[(String, String)],
    known: &Index,
    id_base: usize,
) -> Catalog {
    let mut c = Crawler::new(src, id_base);
    c.reuse(known);
    for (key, path) in items {
        match c.custom_block(key, path, known, items) {
            Ok(true) => continue,
            Ok(false) => {}
            Err(e) => {
                c.cat.index.errors.push(format!("{path}: {e:#}"));
                continue;
            }
        }
        match c.item(path) {
            Ok(it) => {
                c.cat.index.items.insert(key.clone(), it);
            }
            Err(e) => c.cat.index.errors.push(format!("{path}: {e}")),
        }
    }
    let mut catalog = c.finish(Vec::new());
    for m in known.modifiers.keys() {
        catalog.index.modifiers.remove(m);
    }
    catalog
}
