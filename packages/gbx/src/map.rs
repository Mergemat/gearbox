use anyhow::{Result, bail, ensure};
use serde::Serialize;

use crate::container::Container;
use crate::reader::{NodeRef, Reader};

mod blocks;
mod embedded;
mod header;
mod items;
pub(crate) mod media;
mod metadata;

pub use blocks::{BLOCK_SIZE, Block, block_variant};
pub use embedded::{EmbeddedData, EmbeddedFile, EmbeddedItemModel};
pub use header::MapHeader;
pub use items::Item;

pub const CLASS_MAP: u32 = 0x0304_3000;
const CLASS_COLLECTOR_LIST: u32 = 0x0301_B000;
const CLASS_PARAMETERS: u32 = 0x0305_B000;
const CLASS_WAYPOINT: u32 = 0x2E00_9000;
#[derive(Debug, Default, Serialize)]
pub struct Map {
    pub uid: Option<String>,
    pub name: Option<String>,
    pub author: Option<String>,
    pub decoration: Option<String>,
    pub collection: Option<String>,
    pub decoration_collection: Option<String>,
    pub player_model: Option<String>,
    pub build_version: Option<String>,
    pub flags: Option<u32>,
    pub size: [i32; 3],
    pub author_time_ms: Option<i32>,
    #[serde(skip)]
    pub author_ghost: Option<crate::replay::Ghost>,
    pub author_clones: Vec<AuthorClone>,
    pub clones_enabled: bool,
    pub lap_race: bool,
    pub laps: u32,
    pub blocks: Vec<Block>,
    pub baked_blocks: Vec<Block>,
    pub items: Vec<Item>,
    pub embedded: EmbeddedData,
}

#[derive(Debug, Clone, Copy, Serialize)]
pub struct AuthorClone {
    pub offset_ms: i32,
    pub speed: f32,
}

#[derive(Debug, Clone, Serialize)]
pub struct Waypoint {
    pub tag: Option<String>,
    pub order: i32,
}

impl Map {
    pub(crate) fn read_parameters_node(&mut self, r: &mut Reader) -> Result<()> {
        node(r, CLASS_PARAMETERS, |r| parameters(r, self))
    }

    pub fn parse(file: &[u8]) -> Result<Self> {
        let c = Container::parse(file)?;
        ensure!(c.class_id == CLASS_MAP, "not a map (class 0x{:08X})", c.class_id);
        let header = MapHeader::identity(c.header_chunk(0x0304_3003))?;
        let mut map =
            Map { uid: header.uid, author: header.author_login, name: header.name, ..Default::default() };
        let mut r = Reader::new(&c.body);
        r.chunks("CGameCtnChallenge", |r, id, _| {
            match id {
                0x0304_300D => map.player_model = r.ident()?[0].clone(),
                0x0304_3011 => {
                    node(r, CLASS_COLLECTOR_LIST, |r| {
                        r.chunks("CGameCtnCollectorList", |r, id, _| {
                            ensure!(id == 0x0301_B000, "unexpected chunk");
                            for _ in 0..r.len()? {
                                r.ident()?;
                                r.i32()?;
                            }
                            Ok(true)
                        })
                    })?;
                    map.read_parameters_node(r)?;
                    r.i32()?;
                }
                0x0304_3018 => {
                    map.lap_race = r.bool32()?;
                    map.laps = r.u32()?;
                }
                0x0304_301F => {
                    let [uid, collection, author] = r.ident()?;
                    let name = r.string()?;
                    map.uid = map.uid.take().or(uid);
                    map.collection = collection;
                    map.author = map.author.take().or(author);
                    map.name = map.name.take().or(Some(name));
                    let [decoration, decoration_collection, _] = r.ident()?;
                    map.decoration = decoration;
                    map.decoration_collection = decoration_collection;
                    map.size = [r.i32()?, r.i32()?, r.i32()?];
                    r.bool32()?;
                    let version = r.u32()?;
                    ensure!(version == 6, "block data version {version}");
                    map.blocks = blocks::read(r)?;
                }
                0x0304_3022 => {
                    map.flags = Some(r.u32()?);
                }
                0x0304_3024 => {
                    r.pack_desc()?;
                }
                0x0304_3025 => r.skip(16)?,
                0x0304_3026 => media::node(r)?,
                0x0304_3028 => {
                    if r.bool32()? {
                        r.skip(1 + 36 + 12 + 12)?;
                    }
                    r.string()?;
                }
                0x0304_302A => {
                    r.bool32()?;
                }
                0x0304_3040 => map.items = items::read(r, map.blocks.len())?,
                0x0304_3044 => (map.clones_enabled, map.author_clones) = metadata::read(r)?,
                0x0304_3048 => {
                    ensure!(r.u32()? == 0, "baked blocks version");
                    ensure!(r.u32()? == 6, "baked blocks block version");
                    map.baked_blocks = blocks::read(r)?;
                }
                0x0304_3049 => {
                    let version = r.u32()?;
                    for _ in 0..4 {
                        media::node(r)?;
                    }
                    if version >= 2 {
                        media::node(r)?;
                    }
                    if version >= 1 {
                        r.skip(12)?;
                    }
                }
                0x0304_3051 => {
                    ensure!(r.u32()? == 0, "map build-version chunk version");
                    r.id()?;
                    map.build_version = Some(r.string()?);
                }
                0x0304_3054 => map.embedded = embedded::read(r)?,
                0x0304_305F => {
                    ensure!(r.u32()? == 0, "free blocks version");
                    for b in map.blocks.iter_mut().chain(map.baked_blocks.iter_mut()).filter(|b| b.is_free())
                    {
                        b.free = Some((r.vec3()?, r.vec3()?));
                    }
                }
                0x0304_3063 => {
                    ensure!(r.u32()? == 0, "item animation phase version");
                    for item in &mut map.items {
                        item.anim_phase = r.u8()?;
                    }
                }
                _ => return Ok(false),
            }
            Ok(true)
        })?;
        Ok(map)
    }
}

fn node(r: &mut Reader, class: u32, body: impl FnOnce(&mut Reader) -> Result<()>) -> Result<()> {
    match r.node_ref()? {
        NodeRef::Null | NodeRef::Shared(_) => Ok(()),
        NodeRef::New(got) => {
            ensure!(got == class, "expected node 0x{class:08X}, got 0x{got:08X}");
            body(r)
        }
    }
}

fn author_ghost(r: &mut Reader, ghost: &mut Option<crate::replay::Ghost>) -> Result<()> {
    if let NodeRef::New(class) = r.node_ref()? {
        ensure!(class == crate::replay::CLASS_GHOST, "unexpected author ghost class {class:#x}");
        *ghost = Some(crate::replay::ghost(r)?);
    }
    Ok(())
}

fn parameters(r: &mut Reader, map: &mut Map) -> Result<()> {
    r.chunks("CGameCtnChallengeParameters", |r, id, _| {
        match id {
            0x0305_B000 => r.skip(32)?,
            0x0305_B001 => {
                for _ in 0..4 {
                    r.string()?;
                }
            }
            0x0305_B002 => r.skip(64)?,
            0x0305_B003 => r.skip(24)?,
            0x0305_B004 => {
                r.skip(12)?;
                map.author_time_ms = r.opt_i32()?;
                r.u32()?;
            }
            0x0305_B005 => r.skip(12)?,
            0x0305_B006 => {
                let n = r.len()?;
                r.skip(n * 4)?;
            }
            0x0305_B007 => r.skip(4)?,
            0x0305_B008 => r.skip(8)?,
            0x0305_B00A => {
                r.string()?;
                r.skip(12)?;
                map.author_time_ms = r.opt_i32()?;
                r.skip(8)?;
            }
            0x0305_B00D => author_ghost(r, &mut map.author_ghost)?,
            0x0305_B00F => author_ghost(&mut r.encapsulated()?, &mut map.author_ghost)?,
            _ => return Ok(false),
        }
        Ok(true)
    })
}

fn waypoint_property(r: &mut Reader) -> Result<Waypoint> {
    let mut w = Waypoint { tag: None, order: 0 };
    r.chunks("CGameWaypointSpecialProperty", |r, id, _| {
        match id {
            0x2E00_9000 => match r.u32()? {
                1 => {
                    let spawn = r.i32()?;
                    w.tag = Some(if spawn != 0 { "Spawn" } else { "Checkpoint" }.into());
                    w.order = r.i32()?;
                }
                2 => {
                    w.tag = Some(r.string()?);
                    w.order = r.i32()?;
                }
                v => bail!("waypoint version {v}"),
            },
            _ => return Ok(false),
        }
        Ok(true)
    })?;
    Ok(w)
}
