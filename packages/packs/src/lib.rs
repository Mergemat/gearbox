//! Thin Rust FFI bridge to the Blood `packs` package (`libgearbox.a`).

use std::collections::HashMap;
use std::path::{Path, PathBuf};

use anyhow::Result;
use gearbox_ffi as ffi;

pub mod assets {
    use super::*;

    #[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
    pub enum Car {
        #[default]
        Sport = 0,
        Snow = 1,
        Rally = 2,
        Desert = 3,
    }

    impl Car {
        pub const ALL: [Self; 4] = [Self::Sport, Self::Snow, Self::Rally, Self::Desert];

        pub fn from_u8(v: u8) -> Self {
            match v {
                1 => Self::Snow,
                2 => Self::Rally,
                3 => Self::Desert,
                _ => Self::Sport,
            }
        }

        pub fn from_name(name: &str) -> Option<Self> {
            match name {
                "CarSport" | "Sport" => Some(Self::Sport),
                "CarSnow" | "Snow" => Some(Self::Snow),
                "CarRally" | "Rally" => Some(Self::Rally),
                "CarDesert" | "Desert" => Some(Self::Desert),
                _ => None,
            }
        }

        pub fn name(self) -> &'static str {
            match self {
                Self::Sport => "CarSport",
                Self::Snow => "CarSnow",
                Self::Rally => "CarRally",
                Self::Desert => "CarDesert",
            }
        }
    }

    pub struct Assets {
        handle: u64,
    }

    impl Drop for Assets {
        fn drop(&mut self) {
            if self.handle != 0 {
                ffi::ensure_thread();
                unsafe { ffi::gb_assets_drop(self.handle) };
            }
        }
    }

    impl Assets {
        pub fn from_catalog(cat: catalog::Catalog) -> Self {
            ffi::ensure_thread();
            let mut err = 0u64;
            let handle = unsafe { ffi::gb_assets_from_catalog(cat.handle(), &mut err) };
            assert!(handle != 0, "assets_from_catalog failed: {}", ffi::take_err(err, "assets"));
            Self { handle }
        }

        #[doc(hidden)]
        pub fn handle(&self) -> u64 {
            self.handle
        }
    }
}

pub mod packs {
    use super::*;

    pub struct PackSet {
        handle: u64,
    }

    impl Drop for PackSet {
        fn drop(&mut self) {
            if self.handle != 0 {
                ffi::ensure_thread();
                unsafe { ffi::gb_packset_drop(self.handle) };
            }
        }
    }

    impl PackSet {
        pub fn open(dir: &Path) -> Result<Self> {
            ffi::ensure_thread();
            let s = dir.to_string_lossy();
            let mut err = 0u64;
            let handle = unsafe { ffi::gb_packset_open(s.as_ptr(), s.len(), &mut err) };
            if handle == 0 {
                return Err(ffi::take_err(err, "opening pack set"));
            }
            Ok(Self { handle })
        }

        pub fn read_path(&self, path: &str) -> Result<Vec<u8>> {
            ffi::ensure_thread();
            let mut err = 0u64;
            let buf_h = unsafe { ffi::gb_packset_read_path(self.handle, path.as_ptr(), path.len(), &mut err) };
            if buf_h == 0 {
                return Err(ffi::take_err(err, "reading pack path"));
            }
            Ok(ffi::take_buf(buf_h))
        }

        #[doc(hidden)]
        pub fn handle(&self) -> u64 {
            self.handle
        }
    }
}

pub mod catalog {
    use super::*;

    pub struct Catalog {
        handle: u64,
    }

    impl Drop for Catalog {
        fn drop(&mut self) {
            if self.handle != 0 {
                ffi::ensure_thread();
                unsafe { ffi::gb_catalog_drop(self.handle) };
            }
        }
    }

    impl Catalog {
        #[doc(hidden)]
        pub fn handle(&self) -> u64 {
            self.handle
        }
    }

    pub fn cached(set: &packs::PackSet) -> Result<Catalog> {
        ffi::ensure_thread();
        let mut err = 0u64;
        let handle = unsafe { ffi::gb_catalog_cached(set.handle(), &mut err) };
        if handle == 0 {
            return Err(ffi::take_err(err, "building/loading catalog"));
        }
        Ok(Catalog { handle })
    }
}

pub mod install {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum Origin {
        Given,
        Saved,
        Detected,
    }

    impl Origin {
        fn to_u8(self) -> u8 {
            match self {
                Self::Given => 0,
                Self::Saved => 1,
                Self::Detected => 2,
            }
        }

        fn from_u8(v: u8) -> Self {
            match v {
                0 => Self::Given,
                1 => Self::Saved,
                _ => Self::Detected,
            }
        }
    }

    #[derive(Clone, Debug, PartialEq, Eq)]
    pub struct Game {
        pub packs: PathBuf,
        pub origin: Origin,
    }

    impl Game {
        pub fn locate(given: Option<&Path>) -> Result<Self> {
            ffi::ensure_thread();
            let s = given.map(|p| p.to_string_lossy().into_owned()).unwrap_or_default();
            let mut origin = 0u8;
            let mut err = 0u64;
            let buf_h = unsafe {
                ffi::gb_install_locate(s.as_ptr(), s.len(), given.is_some(), &mut origin, &mut err)
            };
            if buf_h == 0 {
                return Err(ffi::take_err(err, "locating Trackmania"));
            }
            Ok(Self { packs: PathBuf::from(ffi::take_string(buf_h)), origin: Origin::from_u8(origin) })
        }

        pub fn at(path: &Path, origin: Origin) -> Result<Self> {
            ffi::ensure_thread();
            let s = path.to_string_lossy();
            let mut origin_out = origin.to_u8();
            let mut err = 0u64;
            let buf_h = unsafe {
                ffi::gb_install_at(s.as_ptr(), s.len(), origin.to_u8(), &mut origin_out, &mut err)
            };
            if buf_h == 0 {
                return Err(ffi::take_err(err, "validating Trackmania path"));
            }
            Ok(Self {
                packs: PathBuf::from(ffi::take_string(buf_h)),
                origin: Origin::from_u8(origin_out),
            })
        }

        pub fn open(&self) -> Result<packs::PackSet> {
            packs::PackSet::open(&self.packs)
        }

        pub fn save(&self) -> Result<PathBuf> {
            ffi::ensure_thread();
            let s = self.packs.to_string_lossy();
            let mut err = 0u64;
            let buf_h = unsafe { ffi::gb_install_save(s.as_ptr(), s.len(), self.origin.to_u8(), &mut err) };
            if buf_h == 0 {
                return Err(ffi::take_err(err, "saving Trackmania config"));
            }
            Ok(PathBuf::from(ffi::take_string(buf_h)))
        }
    }

    pub fn detect() -> Option<Game> {
        ffi::ensure_thread();
        let mut found = false;
        let buf_h = unsafe { ffi::gb_install_detect(&mut found) };
        if !found || buf_h == 0 {
            return None;
        }
        Some(Game { packs: PathBuf::from(ffi::take_string(buf_h)), origin: Origin::Detected })
    }

    pub fn data_dir() -> PathBuf {
        ffi::ensure_thread();
        PathBuf::from(ffi::take_string(unsafe { ffi::gb_install_data_dir() }))
    }

    pub fn cache_dir() -> PathBuf {
        ffi::ensure_thread();
        PathBuf::from(ffi::take_string(unsafe { ffi::gb_install_cache_dir() }))
    }

    pub fn maps_dirs(game: Option<&Game>) -> Vec<PathBuf> {
        ffi::ensure_thread();
        let s = game.map(|g| g.packs.to_string_lossy().into_owned()).unwrap_or_default();
        let buf_h = unsafe { ffi::gb_install_maps_dirs(s.as_ptr(), s.len(), game.is_some()) };
        let raw = ffi::take_buf(buf_h);
        let mut r = ffi::BinReader::new(&raw);
        let Ok(n) = r.u32() else { return Vec::new() };
        let mut out = Vec::with_capacity(n as usize);
        for _ in 0..n {
            if let Ok(d) = r.string() {
                out.push(PathBuf::from(d));
            }
        }
        out
    }
}

pub mod unpack {
    use super::*;

    #[derive(Clone, Copy, Debug)]
    pub struct Head {
        pub class_id: u32,
        pub body_start: usize,
    }

    pub fn parse_head(bytes: &[u8]) -> Option<Result<Head>> {
        ffi::ensure_thread();
        let mut found = false;
        let mut class_id = 0u32;
        let mut body_start = 0u64;
        let mut err = 0u64;
        let ok = unsafe {
            ffi::gb_unpack_parse_head(
                bytes.as_ptr(),
                bytes.len(),
                &mut found,
                &mut class_id,
                &mut body_start,
                &mut err,
            )
        };
        if !ok {
            return Some(Err(ffi::take_err(err, "parsing GBX header")));
        }
        found.then_some(Ok(Head { class_id, body_start: body_start as usize }))
    }
}

pub mod visual {
    use super::*;

    pub type Transform = [f32; 12];

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum TextureRole {
        Albedo,
        Normal,
        Specular,
        Emissive,
        Other,
    }

    #[derive(Clone, Debug)]
    pub struct Submesh {
        pub first_index: u32,
        pub index_count: u32,
        pub material: usize,
        pub lod_mask: u32,
    }

    #[derive(Clone, Debug, Default)]
    pub struct Mesh {
        pub name: String,
        pub positions: Vec<[f32; 3]>,
        pub normals: Vec<[f32; 3]>,
        pub uvs: Vec<Vec<[f32; 2]>>,
        pub indices: Vec<u32>,
        pub submeshes: Vec<Submesh>,
    }

    #[derive(Clone, Debug)]
    pub struct TextureBinding {
        pub sampler: String,
        pub role: TextureRole,
        pub texture: usize,
        pub bitmap_usage: Option<u8>,
    }

    #[derive(Clone, Debug, Default)]
    pub struct Material {
        pub name: String,
        pub surface_id: Option<u8>,
        pub gameplay_id: Option<u8>,
        pub textures: Vec<TextureBinding>,
        pub base_color: Option<[f32; 4]>,
    }

    #[derive(Clone, Debug)]
    pub enum TextureData {
        Dds {
            format: image_dds::ImageFormat,
            mipmaps: u32,
            layers: u32,
            depth: u32,
            blocks: Vec<u8>,
        },
        Encoded {
            file: Vec<u8>,
        },
    }

    #[derive(Clone, Debug)]
    pub struct Texture {
        pub name: String,
        pub width: u32,
        pub height: u32,
        pub data: TextureData,
        cache_handle: u64,
        tex_id: u64,
    }

    impl Texture {
        pub fn rgba8(&self) -> Result<image::RgbaImage> {
            ffi::ensure_thread();
            let mut w = 0u32;
            let mut h = 0u32;
            let mut err = 0u64;
            let buf_h = unsafe {
                ffi::gb_visual_texture_rgba8(self.cache_handle, self.tex_id, &mut w, &mut h, &mut err)
            };
            if buf_h == 0 {
                return Err(ffi::take_err(err, "decoding texture to RGBA8"));
            }
            let px = ffi::take_buf(buf_h);
            image::RgbaImage::from_raw(w, h, px).ok_or_else(|| anyhow::anyhow!("invalid RGBA8 buffer size"))
        }
    }

    #[derive(Clone, Debug)]
    pub struct Instance {
        pub name: String,
        pub mesh_id: usize,
        pub transform: Transform,
        pub material_overrides: HashMap<usize, usize>,
    }

    #[derive(Clone, Debug)]
    pub struct Diagnostic {
        pub feature: String,
        pub asset: String,
        pub message: String,
    }

    #[derive(Clone, Debug, Default)]
    pub struct Scene {
        pub instances: Vec<Instance>,
        pub diagnostics: Vec<Diagnostic>,
        pub placements: usize,
        pub decoded_placements: usize,
    }

    #[derive(Clone, Debug)]
    pub struct WheelPivot {
        pub name: String,
        pub transform: Transform,
        pub steering: bool,
        pub driven: bool,
        pub instances: Vec<usize>,
        pub hubs: Vec<usize>,
    }

    #[derive(Clone, Debug)]
    pub struct CarVisual {
        pub car: String,
        pub instances: Vec<Instance>,
        pub wheels: Vec<WheelPivot>,
    }

    pub struct VisualCache {
        handle: u64,
        pub meshes: Vec<Mesh>,
        pub materials: Vec<Material>,
        pub textures: Vec<Texture>,
    }

    impl Drop for VisualCache {
        fn drop(&mut self) {
            if self.handle != 0 {
                ffi::ensure_thread();
                unsafe { ffi::gb_visual_cache_drop(self.handle) };
            }
        }
    }

    fn dds_format_from_u8(v: u8) -> image_dds::ImageFormat {
        use image_dds::ImageFormat as I;
        match v {
            1 => I::BC1RgbaUnorm,
            2 => I::BC1RgbaUnormSrgb,
            3 => I::BC2RgbaUnorm,
            4 => I::BC2RgbaUnormSrgb,
            5 => I::BC3RgbaUnorm,
            6 => I::BC3RgbaUnormSrgb,
            7 => I::BC4RUnorm,
            8 => I::BC4RSnorm,
            9 => I::BC5RgUnorm,
            10 => I::BC5RgSnorm,
            11 => I::BC7RgbaUnorm,
            12 => I::BC7RgbaUnormSrgb,
            13 => I::Bgra8Unorm,
            14 => I::Bgra8UnormSrgb,
            17 => I::Rgba8Unorm,
            18 => I::Rgba8UnormSrgb,
            20 => I::Rg8Unorm,
            21 => I::R8Unorm,
            _ => I::Rgba8Unorm,
        }
    }

    fn read_instance(r: &mut ffi::BinReader<'_>) -> Result<Instance> {
        let name = r.string()?;
        let mesh_id = r.u64()? as usize;
        let mut transform = [0.0f32; 12];
        for t in &mut transform {
            *t = r.f32()?;
        }
        let n_ov = r.u32()? as usize;
        let mut material_overrides = HashMap::with_capacity(n_ov);
        for _ in 0..n_ov {
            let k = r.u64()? as usize;
            let v = r.u64()? as usize;
            material_overrides.insert(k, v);
        }
        Ok(Instance { name, mesh_id, transform, material_overrides })
    }

    impl VisualCache {
        pub fn new(set: packs::PackSet) -> Self {
            ffi::ensure_thread();
            let mut err = 0u64;
            let handle = unsafe { ffi::gb_visual_cache_new(set.handle(), &mut err) };
            assert!(handle != 0, "visual_cache_new failed: {}", ffi::take_err(err, "visual cache"));
            Self { handle, meshes: Vec::new(), materials: Vec::new(), textures: Vec::new() }
        }

        fn sync_snapshot(&mut self) -> Result<()> {
            ffi::ensure_thread();
            let mut err = 0u64;
            let buf_h = unsafe { ffi::gb_visual_cache_snapshot_bin(self.handle, &mut err) };
            if buf_h == 0 {
                return Err(ffi::take_err(err, "reading visual cache snapshot"));
            }
            let raw = ffi::take_buf(buf_h);
            let mut r = ffi::BinReader::new(&raw);

            let n_meshes = r.u32()? as usize;
            let mut meshes = Vec::with_capacity(n_meshes);
            for _ in 0..n_meshes {
                let name = r.string()?;
                let np = r.u32()? as usize;
                let mut positions = Vec::with_capacity(np);
                for _ in 0..np {
                    positions.push([r.f32()?, r.f32()?, r.f32()?]);
                }
                let nn = r.u32()? as usize;
                let mut normals = Vec::with_capacity(nn);
                for _ in 0..nn {
                    normals.push([r.f32()?, r.f32()?, r.f32()?]);
                }
                let n_uvch = r.u32()? as usize;
                let mut uvs = Vec::with_capacity(n_uvch);
                for _ in 0..n_uvch {
                    let nu = r.u32()? as usize;
                    let mut ch = Vec::with_capacity(nu);
                    for _ in 0..nu {
                        ch.push([r.f32()?, r.f32()?]);
                    }
                    uvs.push(ch);
                }
                let ni = r.u32()? as usize;
                let mut indices = Vec::with_capacity(ni);
                for _ in 0..ni {
                    indices.push(r.u32()?);
                }
                let nsm = r.u32()? as usize;
                let mut submeshes = Vec::with_capacity(nsm);
                for _ in 0..nsm {
                    submeshes.push(Submesh {
                        first_index: r.u32()?,
                        index_count: r.u32()?,
                        material: r.u64()? as usize,
                        lod_mask: r.u32()?,
                    });
                }
                meshes.push(Mesh { name, positions, normals, uvs, indices, submeshes });
            }

            let n_mats = r.u32()? as usize;
            let mut materials = Vec::with_capacity(n_mats);
            for _ in 0..n_mats {
                let name = r.string()?;
                let surface_id = if r.bool()? { Some(r.u8()?) } else { None };
                let gameplay_id = if r.bool()? { Some(r.u8()?) } else { None };
                let base_color = if r.bool()? {
                    Some([r.f32()?, r.f32()?, r.f32()?, r.f32()?])
                } else {
                    None
                };
                let nt = r.u32()? as usize;
                let mut textures = Vec::with_capacity(nt);
                for _ in 0..nt {
                    let sampler = r.string()?;
                    let role = match r.u8()? {
                        0 => TextureRole::Albedo,
                        1 => TextureRole::Normal,
                        2 => TextureRole::Specular,
                        3 => TextureRole::Emissive,
                        _ => TextureRole::Other,
                    };
                    let texture = r.u64()? as usize;
                    let bitmap_usage = if r.bool()? { Some(r.u8()?) } else { None };
                    textures.push(TextureBinding { sampler, role, texture, bitmap_usage });
                }
                materials.push(Material { name, surface_id, gameplay_id, textures, base_color });
            }

            let n_tex = r.u32()? as usize;
            let mut textures = Vec::with_capacity(n_tex);
            for idx in 0..n_tex {
                let name = r.string()?;
                let width = r.u32()?;
                let height = r.u32()?;
                let data = if r.u8()? == 0 {
                    let format = dds_format_from_u8(r.u8()?);
                    let mipmaps = r.u32()?;
                    let layers = r.u32()?;
                    let depth = r.u32()?;
                    let blocks = r.bytes()?;
                    TextureData::Dds { format, mipmaps, layers, depth, blocks }
                } else {
                    let file = r.bytes()?;
                    TextureData::Encoded { file }
                };
                textures.push(Texture { name, width, height, data, cache_handle: self.handle, tex_id: idx as u64 });
            }

            self.meshes = meshes;
            self.materials = materials;
            self.textures = textures;
            Ok(())
        }

        pub fn car(&mut self, car: assets::Car) -> Result<CarVisual> {
            ffi::ensure_thread();
            let mut err = 0u64;
            let buf_h = unsafe { ffi::gb_visual_car_bin(self.handle, car as u8, &mut err) };
            if buf_h == 0 {
                return Err(ffi::take_err(err, "loading car visual"));
            }
            let raw = ffi::take_buf(buf_h);
            let mut r = ffi::BinReader::new(&raw);
            let name = r.string()?;
            let ni = r.u32()? as usize;
            let mut instances = Vec::with_capacity(ni);
            for _ in 0..ni {
                instances.push(read_instance(&mut r)?);
            }
            let nw = r.u32()? as usize;
            let mut wheels = Vec::with_capacity(nw);
            for _ in 0..nw {
                let wname = r.string()?;
                let mut transform = [0.0f32; 12];
                for t in &mut transform {
                    *t = r.f32()?;
                }
                let steering = r.bool()?;
                let driven = r.bool()?;
                let nwi = r.u32()? as usize;
                let mut w_insts = Vec::with_capacity(nwi);
                for _ in 0..nwi {
                    w_insts.push(r.u64()? as usize);
                }
                let nwh = r.u32()? as usize;
                let mut hubs = Vec::with_capacity(nwh);
                for _ in 0..nwh {
                    hubs.push(r.u64()? as usize);
                }
                wheels.push(WheelPivot { name: wname, transform, steering, driven, instances: w_insts, hubs });
            }
            self.sync_snapshot()?;
            Ok(CarVisual { car: name, instances, wheels })
        }
    }

    pub fn visual_scene(
        map: &gearbox_gbx::Map,
        assets: &assets::Assets,
        cache: &mut VisualCache,
    ) -> Result<Scene> {
        ffi::ensure_thread();
        let mut err = 0u64;
        let buf_h = unsafe { ffi::gb_visual_scene_bin(map.handle(), assets.handle(), cache.handle, &mut err) };
        if buf_h == 0 {
            return Err(ffi::take_err(err, "building visual scene"));
        }
        let raw = ffi::take_buf(buf_h);
        let mut r = ffi::BinReader::new(&raw);
        let placements = r.u64()? as usize;
        let decoded_placements = r.u64()? as usize;
        let ni = r.u32()? as usize;
        let mut instances = Vec::with_capacity(ni);
        for _ in 0..ni {
            instances.push(read_instance(&mut r)?);
        }
        let nd = r.u32()? as usize;
        let mut diagnostics = Vec::with_capacity(nd);
        for _ in 0..nd {
            diagnostics.push(Diagnostic {
                feature: r.string()?,
                asset: r.string()?,
                message: r.string()?,
            });
        }
        cache.sync_snapshot()?;
        Ok(Scene { instances, diagnostics, placements, decoded_placements })
    }
}
