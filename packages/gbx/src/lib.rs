//! Thin Rust FFI bridge to the Blood `gbx` package (`libgearbox.a`).

use anyhow::Result;
use gearbox_ffi as ffi;

pub mod record {
    pub const CLASS_VEHICLE_VIS: u32 = 0x0A01_8000;

    #[derive(Clone, Debug, Default)]
    pub struct VehicleSample {
        pub position: [f32; 3],
        pub rotation: [f32; 4],
        pub speed: f32,
    }

    #[derive(Clone, Debug, Default)]
    pub struct Sample {
        pub time_ms: i32,
        pub vehicle: Option<VehicleSample>,
    }

    #[derive(Clone, Debug, Default)]
    pub struct Entity {
        pub class_id: u32,
        pub samples: Vec<Sample>,
    }

    #[derive(Clone, Debug, Default)]
    pub struct RecordData {
        pub entities: Vec<Entity>,
    }
}

pub mod reader {
    use anyhow::Result;

    pub struct Reader<'a> {
        data: &'a [u8],
        pos: usize,
        lookback_version: Option<u32>,
        strings: Vec<String>,
    }

    impl<'a> Reader<'a> {
        pub fn new(data: &'a [u8]) -> Self {
            Self { data, pos: 0, lookback_version: None, strings: Vec::new() }
        }

        pub fn u32(&mut self) -> Result<u32> {
            let end = self.pos + 4;
            let s = self.data.get(self.pos..end).ok_or_else(|| anyhow::anyhow!("unexpected eof"))?;
            self.pos = end;
            Ok(u32::from_le_bytes(s.try_into().unwrap()))
        }

        pub fn f32(&mut self) -> Result<f32> {
            Ok(f32::from_bits(self.u32()?))
        }

        pub fn string(&mut self) -> Result<String> {
            let len = self.u32()? as usize;
            let end = self.pos + len;
            let s = self.data.get(self.pos..end).ok_or_else(|| anyhow::anyhow!("unexpected eof"))?;
            self.pos = end;
            Ok(String::from_utf8_lossy(s).into_owned())
        }

        pub fn id(&mut self) -> Result<Option<String>> {
            if self.lookback_version.is_none() {
                self.lookback_version = Some(self.u32()?);
            }
            let index = self.u32()?;
            if index == u32::MAX {
                return Ok(None);
            }
            if index == 0 || (index & 0xC000_0000) == 0 {
                return Ok(Some(format!("#{index}")));
            }
            let idx = (index & 0x3FFF_FFFF) as usize;
            if idx == 0 {
                let s = self.string()?;
                self.strings.push(s.clone());
                Ok(Some(s))
            } else if let Some(s) = self.strings.get(idx - 1) {
                Ok(Some(s.clone()))
            } else {
                anyhow::bail!("invalid lookback string index {idx}")
            }
        }
    }
}

pub mod map {
    use super::*;

    #[derive(Clone, Debug, Default)]
    pub struct MapHeader {
        pub uid: Option<String>,
        pub name: Option<String>,
        pub author_login: Option<String>,
        pub author_name: Option<String>,
        pub environment: Option<String>,
        pub mood: Option<String>,
        pub map_type: Option<String>,
        pub map_style: Option<String>,
        pub author_time_ms: Option<u32>,
        pub gold_ms: Option<u32>,
        pub silver_ms: Option<u32>,
        pub bronze_ms: Option<u32>,
        pub display_cost: Option<u32>,
        pub lap_race: bool,
        pub laps: Option<u32>,
        pub thumbnail: Option<Vec<u8>>,
    }

    impl MapHeader {
        pub fn read(bytes: &[u8]) -> Result<Self> {
            ffi::ensure_thread();
            let mut err = 0u64;
            let buf_h = unsafe { ffi::gb_map_header_read_bin(bytes.as_ptr(), bytes.len(), &mut err) };
            if buf_h == 0 {
                return Err(ffi::take_err(err, "reading map header"));
            }
            let raw = ffi::take_buf(buf_h);
            let mut r = ffi::BinReader::new(&raw);
            Ok(Self {
                uid: r.opt_string()?,
                name: r.opt_string()?,
                author_login: r.opt_string()?,
                author_name: r.opt_string()?,
                environment: r.opt_string()?,
                author_time_ms: if r.bool()? { Some(r.u32()?) } else { None },
                thumbnail: if r.bool()? { Some(r.bytes()?) } else { None },
                ..Default::default()
            })
        }
    }

    #[derive(Clone, Debug, Default)]
    pub struct Block {
        pub coord: [i32; 3],
        pub free: Option<([f32; 3], [f32; 3])>,
    }

    #[derive(Clone, Debug, Default)]
    pub struct Item {
        pub position: [f32; 3],
    }
}

#[derive(Clone, Debug, Default)]
pub struct Ghost {
    pub nickname: Option<String>,
    pub login: Option<String>,
    pub exe_version: Option<String>,
    pub race_time_ms: Option<i32>,
    pub inputs: Vec<()>,
    pub checkpoints_ms: Vec<Option<i32>>,
    pub record: Option<record::RecordData>,
    author_map_handle: Option<u64>,
}

impl Ghost {
    #[doc(hidden)]
    pub fn author_map_handle(&self) -> Option<u64> {
        self.author_map_handle
    }
}

#[derive(Debug)]
pub struct Map {
    handle: u64,
    pub uid: Option<String>,
    pub name: Option<String>,
    pub author: Option<String>,
    pub player_model: Option<String>,
    pub author_ghost: Option<Ghost>,
    pub blocks: Vec<map::Block>,
    pub items: Vec<map::Item>,
}

impl Drop for Map {
    fn drop(&mut self) {
        if self.handle != 0 {
            ffi::ensure_thread();
            unsafe { ffi::gb_map_drop(self.handle) };
        }
    }
}

impl Map {
    pub fn parse(bytes: &[u8]) -> Result<Self> {
        ffi::ensure_thread();
        let mut err = 0u64;
        let handle = unsafe { ffi::gb_map_parse(bytes.as_ptr(), bytes.len(), &mut err) };
        if handle == 0 {
            return Err(ffi::take_err(err, "parsing map"));
        }
        let info_h = unsafe { ffi::gb_map_info_bin(handle, &mut err) };
        if info_h == 0 {
            unsafe { ffi::gb_map_drop(handle) };
            return Err(ffi::take_err(err, "reading map info"));
        }
        let raw = ffi::take_buf(info_h);
        let mut r = ffi::BinReader::new(&raw);
        let uid = r.opt_string()?;
        let name = r.opt_string()?;
        let author = r.opt_string()?;
        let player_model = r.opt_string()?;
        let has_author_ghost = r.bool()?;
        let n_blocks = r.u32()? as usize;
        let mut blocks = Vec::with_capacity(n_blocks);
        for _ in 0..n_blocks {
            let coord = [r.i32()?, r.i32()?, r.i32()?];
            let free = if r.bool()? {
                Some(([r.f32()?, r.f32()?, r.f32()?], [r.f32()?, r.f32()?, r.f32()?]))
            } else {
                None
            };
            blocks.push(map::Block { coord, free });
        }
        let n_items = r.u32()? as usize;
        let mut items = Vec::with_capacity(n_items);
        for _ in 0..n_items {
            items.push(map::Item { position: [r.f32()?, r.f32()?, r.f32()?] });
        }
        let author_ghost = has_author_ghost.then(|| Ghost {
            author_map_handle: Some(handle),
            ..Default::default()
        });
        Ok(Self { handle, uid, name, author, player_model, author_ghost, blocks, items })
    }

    #[doc(hidden)]
    pub fn handle(&self) -> u64 {
        self.handle
    }
}

#[derive(Debug)]
pub struct Replay {
    handle: u64,
    pub map_uid: Option<String>,
    pub ghosts: Vec<Ghost>,
}

impl Drop for Replay {
    fn drop(&mut self) {
        if self.handle != 0 {
            ffi::ensure_thread();
            unsafe { ffi::gb_replay_drop(self.handle) };
        }
    }
}

impl Replay {
    pub fn parse(bytes: &[u8]) -> Result<Self> {
        ffi::ensure_thread();
        let mut err = 0u64;
        let handle = unsafe { ffi::gb_replay_parse(bytes.as_ptr(), bytes.len(), &mut err) };
        if handle == 0 {
            return Err(ffi::take_err(err, "parsing replay"));
        }
        let info_h = unsafe { ffi::gb_replay_info_bin(handle, &mut err) };
        if info_h == 0 {
            unsafe { ffi::gb_replay_drop(handle) };
            return Err(ffi::take_err(err, "reading replay info"));
        }
        let raw = ffi::take_buf(info_h);
        let mut r = ffi::BinReader::new(&raw);
        let map_uid = r.opt_string()?;
        let n_ghosts = r.u32()? as usize;
        let mut ghosts = Vec::with_capacity(n_ghosts);
        for _ in 0..n_ghosts {
            let nickname = r.opt_string()?;
            let login = r.opt_string()?;
            let exe_version = r.opt_string()?;
            let race_time_ms = if r.bool()? { Some(r.i32()?) } else { None };
            let has_inputs = r.bool()?;
            let n_cps = r.u32()? as usize;
            let mut checkpoints_ms = Vec::with_capacity(n_cps);
            for _ in 0..n_cps {
                checkpoints_ms.push(if r.bool()? { Some(r.i32()?) } else { None });
            }
            let record = if r.bool()? {
                let n_ents = r.u32()? as usize;
                let mut entities = Vec::with_capacity(n_ents);
                for _ in 0..n_ents {
                    let class_id = r.u32()?;
                    let n_smp = r.u32()? as usize;
                    let mut samples = Vec::with_capacity(n_smp);
                    for _ in 0..n_smp {
                        let time_ms = r.i32()?;
                        let vehicle = if r.bool()? {
                            Some(record::VehicleSample {
                                position: [r.f32()?, r.f32()?, r.f32()?],
                                rotation: [r.f32()?, r.f32()?, r.f32()?, r.f32()?],
                                speed: r.f32()?,
                            })
                        } else {
                            None
                        };
                        samples.push(record::Sample { time_ms, vehicle });
                    }
                    entities.push(record::Entity { class_id, samples });
                }
                Some(record::RecordData { entities })
            } else {
                None
            };
            ghosts.push(Ghost {
                nickname,
                login,
                exe_version,
                race_time_ms,
                inputs: if has_inputs { vec![()] } else { Vec::new() },
                checkpoints_ms,
                record,
                author_map_handle: None,
            });
        }
        Ok(Self { handle, map_uid, ghosts })
    }

    #[doc(hidden)]
    pub fn handle(&self) -> u64 {
        self.handle
    }
}
