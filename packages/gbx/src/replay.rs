use anyhow::{Context, Result, bail, ensure};
use serde::Serialize;

use crate::container::Container;
use crate::inputs::PlayerInputs;
use crate::reader::{NodeRef, Reader};
use crate::record::{self, RecordData};

pub const CLASS_REPLAY: u32 = 0x0309_3000;
pub const CLASS_GHOST: u32 = 0x0309_2000;
pub const CLASS_ENT_RECORD_DATA: u32 = 0x0911_F000;

#[derive(Debug, Serialize)]
pub struct Replay {
    pub map_uid: Option<String>,
    pub author_login: Option<String>,
    pub author_nickname: Option<String>,
    #[serde(skip)]
    pub map_gbx: Option<Vec<u8>>,
    #[serde(skip)]
    pub map_parameters: Option<Vec<u8>>,
    pub ghosts: Vec<Ghost>,
}

#[derive(Debug, Default, Serialize)]
pub struct Ghost {
    pub nickname: Option<String>,
    pub login: Option<String>,
    pub player_model: Option<String>,
    pub race_time_ms: Option<i32>,
    pub respawns: Option<i32>,
    pub checkpoints_ms: Vec<Option<i32>>,
    pub validate_map_uid: Option<String>,
    pub exe_version: Option<String>,
    pub exe_checksum: Option<u32>,
    pub validation_seed: Option<i32>,
    /// The landmark the run started from, in the game's order, or `None` for the map's default start.
    pub start_landmark: Option<u32>,
    pub validate_with_clones: bool,
    pub race_settings: Option<String>,
    pub inputs: Vec<PlayerInputs>,
    #[serde(skip)]
    pub record: Option<RecordData>,
    pub record_entity_indices: Vec<u32>,
    /// Each chunk's id and where its payload lies in the body the ghost was read from, in file order.
    #[serde(skip)]
    pub chunks: Vec<(u32, std::ops::Range<usize>)>,
}

impl Ghost {
    pub fn record_entities(&self) -> impl Iterator<Item = &crate::record::Entity> {
        self.record.iter().flat_map(move |record| {
            let count = if self.record_entity_indices.is_empty() {
                record.entities.len()
            } else {
                self.record_entity_indices.len()
            };
            (0..count).filter_map(move |index| {
                let index = self.record_entity_indices.get(index).map_or(index, |&index| index as usize);
                record.entities.get(index)
            })
        })
    }
}

impl Replay {
    /// Parse the embedded map and apply this replay's challenge parameters,
    /// including the author ghost used for clone interactions.
    pub fn embedded_map(&self) -> Result<crate::Map> {
        let mut map = crate::Map::parse(self.map_gbx.as_deref().context("replay has no embedded map")?)?;
        if let Some(bytes) = &self.map_parameters {
            map.read_parameters_node(&mut Reader::new(bytes)).context("replay map parameters")?;
        }
        Ok(map)
    }

    pub fn parse(file: &[u8]) -> Result<Self> {
        let c = Container::parse(file)?;
        let mut replay = Replay {
            map_uid: None,
            author_login: None,
            author_nickname: None,
            map_gbx: None,
            map_parameters: None,
            ghosts: vec![],
        };
        if c.class_id == CLASS_GHOST {
            let g = ghost(&mut Reader::new(&c.body)).context("ghost")?;
            replay.map_uid = g.validate_map_uid.clone();
            replay.ghosts.push(g);
            return Ok(replay);
        }
        ensure!(c.class_id == CLASS_REPLAY, "not a replay or ghost (class 0x{:08X})", c.class_id);
        if let Some(h) = c.header_chunk(0x0309_3000) {
            replay.map_uid = parse_header_basic(h).ok().flatten();
        }

        let mut r = Reader::new(&c.body);
        r.chunks("CGameCtnReplayRecord", |r, id, skippable| {
            match id {
                0x0309_3002 => replay.map_gbx = Some(r.data()?.to_vec()),
                0x0309_3014 => {
                    ensure!(r.u32()? == 10, "unexpected list version");
                    let n = r.len()?;
                    for _ in 0..n {
                        if let Some(Node::Ghost(g)) = read_node(r)? {
                            replay.ghosts.push(*g);
                        }
                    }
                    r.i32()?;
                    let extra = r.len()?;
                    r.skip(extra * 8)?;
                }
                0x0309_3015 => crate::map::media::node(r)?,
                0x0309_3018 => {
                    r.id()?;
                    r.i32()?;
                    replay.author_login = Some(r.string()?);
                    replay.author_nickname = Some(r.string()?);
                }
                0x0309_3024 => {
                    r.u32()?;
                    ensure!(read_node(r)?.is_none(), "unexpected data tape node");
                    read_node(r)?;
                }
                0x0309_3029 if skippable => replay.map_parameters = Some(r.bytes(r.remaining())?.to_vec()),
                _ => return Ok(false),
            }
            Ok(true)
        })?;
        Ok(replay)
    }
}

fn parse_header_basic(h: &[u8]) -> Result<Option<String>> {
    let mut r = Reader::new(h);
    let version = r.u32()?;
    ensure!(version >= 2);
    Ok(r.ident()?[0].clone())
}

enum Node {
    Ghost(Box<Ghost>),
    Record(RecordData),
}

fn read_node(r: &mut Reader) -> Result<Option<Node>> {
    let class = match r.node_ref()? {
        NodeRef::Null => return Ok(None),
        NodeRef::Shared(index) => bail!("shared node reference #{index} not supported"),
        NodeRef::New(class) => class,
    };
    Ok(Some(match class {
        CLASS_GHOST => Node::Ghost(Box::new(ghost(r).context("ghost")?)),
        CLASS_ENT_RECORD_DATA => Node::Record(record::parse_node_chunks(r)?),
        _ => bail!("unsupported node class 0x{class:08X}"),
    }))
}

pub(crate) fn ghost(r: &mut Reader) -> Result<Ghost> {
    let mut g = Ghost::default();
    r.chunks("CGameCtnGhost", |r, id, skippable| {
        let start = r.pos();
        let handled = ghost_chunk(r, id, &mut g)?;
        let end = if skippable { r.buf().len() } else { r.pos() };
        g.chunks.push((id, start..end));
        Ok(handled)
    })?;
    Ok(g)
}

fn ghost_chunk(r: &mut Reader, id: u32, g: &mut Ghost) -> Result<bool> {
    match id {
        0x0309_2000 => {
            let version = r.u32()?;
            let appearance = if version >= 9 { r.i32()? } else { 0 };
            g.player_model = r.ident()?[0].clone();
            r.vec3()?;
            let skins = r.len()?;
            for _ in 0..skins {
                r.pack_desc()?;
            }
            if r.bool32()? {
                skip_badge(r)?;
            }
            if appearance >= 1 {
                r.string()?;
            }
            g.nickname = Some(r.string()?);
            r.string()?;
            if version >= 2 {
                r.string()?;
            }
            if version >= 4 {
                r.i32()?;
            }
            if version >= 5 {
                if let Some(Node::Record(rec)) = read_node(r)? {
                    g.record = Some(rec);
                }
                let n = r.len()?;
                g.record_entity_indices = (0..n).map(|_| r.u32()).collect::<Result<_>>()?;
            }
            return Ok(true);
        }
        0x0309_2005 => g.race_time_ms = r.opt_i32()?,
        0x0309_2008 => g.respawns = r.opt_i32()?,
        0x0309_200A => {
            r.i32()?;
        }
        0x0309_200B => {
            let n = r.len()?;
            for _ in 0..n {
                g.checkpoints_ms.push(r.opt_i32()?);
                r.i32()?;
            }
        }
        0x0309_200C => {
            r.i32()?;
        }
        0x0309_200E => {
            r.id()?;
        }
        0x0309_200F => g.login = Some(r.string()?),
        0x0309_2010 => g.validate_map_uid = r.id()?,
        0x0309_201C => r.skip(32)?,
        0x0309_201D => {
            let version = r.u32()?;
            let n = r.len()?;
            for _ in 0..n {
                let input_version = r.i32()?;
                r.i32()?;
                let start_offset_ms = if version >= 4 { r.opt_i32()? } else { None };
                let ticks = r.len()?;
                let data = r.data()?.to_vec();
                g.inputs.push(PlayerInputs { version: input_version, start_offset_ms, ticks, data });
            }
        }
        0x0309_2025 => {
            if r.u32()? == 0 {
                return Ok(false);
            }
            let _events_duration = r.i32()?;
            r.i32()?;
            let names = r.len()?;
            for _ in 0..names {
                r.id()?;
            }
            let events = r.len()?;
            r.i32()?;
            r.skip(events * 9)?;
            g.exe_version = Some(r.string()?);
            g.exe_checksum = Some(r.u32()?);
            r.i32()?;
            r.i32()?;
            g.race_settings = Some(r.string()?);
            g.validation_seed = Some(r.i32()?);
            r.bool32()?;
        }
        0x0309_202A => {
            r.u32()?;
            g.start_landmark = u32::try_from(r.i32()?).ok();
        }
        0x0309_202D => {
            if r.u32()? != 0 {
                return Ok(false);
            }
            r.data()?;
            r.skip(5 * 4)?;
            r.data()?;
            r.skip(32 + 4)?;
            g.start_landmark = u32::try_from(r.i32()?).ok();
            r.skip(4)?;
            g.validate_with_clones = r.u32()? & 0x10 != 0;
            r.data()?;
        }
        0x0303_F006 => {
            r.bool32()?;
            r.len()?;
            r.data()?;
        }
        _ => return Ok(false),
    }
    Ok(true)
}

pub(crate) fn skip_badge(r: &mut Reader) -> Result<()> {
    let version = r.i32()?;
    r.vec3()?;
    if version == 0 {
        r.i32()?;
        r.string()?;
    }
    let stickers = r.len()?;
    for _ in 0..stickers {
        r.string()?;
        r.string()?;
    }
    let layers = r.len()?;
    for _ in 0..layers {
        r.string()?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::reader::{FACADE, SKIP};

    fn gbx(class: u32, body: &[u8]) -> Vec<u8> {
        let mut bytes = b"GBX\x06\0BUUR".to_vec();
        bytes.extend([class, 0, 4, 0].into_iter().flat_map(u32::to_le_bytes));
        bytes.extend(body);
        bytes.extend(FACADE.to_le_bytes());
        bytes
    }

    fn with_parameters(parameters: Option<&[u32]>) -> Replay {
        let map = gbx(crate::map::CLASS_MAP, &[]);
        let mut body: Vec<_> =
            [0x0309_3002, map.len() as u32].into_iter().flat_map(u32::to_le_bytes).collect();
        body.extend(map);
        if let Some(words) = parameters {
            body.extend([0x0309_3029, SKIP, words.len() as u32 * 4].into_iter().flat_map(u32::to_le_bytes));
            body.extend(words.iter().copied().flat_map(u32::to_le_bytes));
        }
        Replay::parse(&gbx(CLASS_REPLAY, &body)).unwrap()
    }

    #[test]
    fn embedded_map_uses_replay_parameters_for_the_author_clone() {
        let replay = with_parameters(Some(&[
            3,
            0x0305_B000,
            0x0305_B004,
            0,
            0,
            0,
            2593,
            0,
            0x0305_B00F,
            SKIP,
            24,
            0,
            16,
            CLASS_GHOST,
            0x0309_2005,
            2593,
            FACADE,
            FACADE,
        ]));
        let map = replay.embedded_map().unwrap();
        assert_eq!(map.author_time_ms, Some(2593));
        assert_eq!(map.author_ghost.unwrap().race_time_ms, Some(2593));
        assert!(replay.ghosts.is_empty());
    }

    #[test]
    fn absent_or_null_replay_parameters_leave_the_map_unchanged() {
        for replay in [with_parameters(None), with_parameters(Some(&[u32::MAX]))] {
            let map = replay.embedded_map().unwrap();
            assert!(map.author_ghost.is_none());
            assert!(map.author_time_ms.is_none());
        }
    }

    #[test]
    fn clone_validation_uses_the_driver_flags() {
        let absent = Replay::parse(&gbx(CLASS_GHOST, &[])).unwrap();
        assert!(!absent.ghosts[0].validate_with_clones);
        for (flags, expected) in [(0, false), (4, false), (16, true), (20, true)] {
            let mut payload: Vec<u8> = [0, 3].into_iter().flat_map(u32::to_le_bytes).collect();
            payload.extend(b"exe");
            payload.extend([0; 20]);
            payload.extend(5u32.to_le_bytes());
            payload.extend(b"title");
            payload.extend([0; 44]);
            payload.extend([flags, 0].into_iter().flat_map(u32::to_le_bytes));
            let mut body: Vec<u8> =
                [0x0309_202D, SKIP, payload.len() as u32].into_iter().flat_map(u32::to_le_bytes).collect();
            body.extend(payload);
            let replay = Replay::parse(&gbx(CLASS_GHOST, &body)).unwrap();
            assert_eq!(replay.ghosts[0].validate_with_clones, expected);
        }
    }

    #[test]
    fn validation_data_replaces_the_start_landmark_of_older_ghosts() {
        let older = |landmark: i32| [0x0309_202A, SKIP, 8, 0x00ff_0231, landmark as u32].to_vec();
        let newer = |landmark: i32| {
            let mut words = vec![0x0309_202D, SKIP, 84];
            words.extend([0; 16]);
            words.extend([0x00ff_0231, landmark as u32, 0, 0, 0]);
            words
        };
        for (chunks, expected) in [
            (vec![], None),
            (older(-1), None),
            (older(8), Some(8)),
            ([older(7), newer(8)].concat(), Some(8)),
            ([older(8), newer(-1)].concat(), None),
        ] {
            let body: Vec<_> = chunks.into_iter().flat_map(u32::to_le_bytes).collect();
            let replay = Replay::parse(&gbx(CLASS_GHOST, &body)).unwrap();
            assert_eq!(replay.ghosts[0].start_landmark, expected);
        }
    }

    #[test]
    fn ghost_ranges_include_skipped_bytes_and_keep_absolute_offsets() {
        let bytes: Vec<_> =
            [0, 0x0309_2005, SKIP, 8, 123, 7, 0x0309_201F, SKIP, 4, 42, 0x0309_2008, 3, FACADE]
                .into_iter()
                .flat_map(u32::to_le_bytes)
                .collect();
        let mut reader = Reader::new(&bytes);
        reader.skip(4).unwrap();
        let ghost = ghost(&mut reader).unwrap();
        assert_eq!(ghost.race_time_ms, Some(123));
        assert_eq!(ghost.respawns, Some(3));
        assert_eq!(ghost.chunks, [(0x0309_2005, 16..24), (0x0309_201F, 36..40), (0x0309_2008, 44..48)]);
    }
}
