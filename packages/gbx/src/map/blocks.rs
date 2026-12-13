use anyhow::{Result, ensure};
use serde::Serialize;

use super::{CLASS_WAYPOINT, Waypoint, node, waypoint_property};
use crate::reader::{NodeRef, Reader};

const CLASS_BLOCK_SKIN: u32 = 0x0305_9000;

pub const BLOCK_SIZE: [f32; 3] = [32.0, 8.0, 32.0];

#[derive(Debug, Clone, Serialize)]
pub struct Block {
    pub name: String,
    pub dir: u8,
    pub coord: [i32; 3],
    pub flags: u32,
    pub variant: u8,
    pub sub_variant: u8,
    pub waypoint: Option<Waypoint>,
    pub free: Option<([f32; 3], [f32; 3])>,
    pub skin: Option<Vec<String>>,
}

pub fn block_variant(flags: u32) -> u8 {
    ((flags >> 21) & 0x7f) as u8
}

impl Block {
    pub fn is_ground(&self) -> bool {
        self.flags & (1 << 12) != 0
    }
    pub fn is_ghost(&self) -> bool {
        self.flags & (1 << 28) != 0
    }
    pub fn is_free(&self) -> bool {
        self.flags & (1 << 29) != 0
    }
}

pub(super) fn read(r: &mut Reader) -> Result<Vec<Block>> {
    let n = r.count(12)?;
    let mut out = Vec::with_capacity(n);
    let mut skins: std::collections::HashMap<i32, Vec<String>> = std::collections::HashMap::new();
    while out.len() < n {
        let name = r.id()?.unwrap_or_default();
        let dir = r.u8()?;
        let c = [r.u8()?, r.u8()?, r.u8()?];
        let flags = r.u32()?;
        if flags == u32::MAX {
            continue;
        }
        let mut skin = None;
        if flags & (1 << 15) != 0 {
            r.id()?;
            let index = r.peek_u32().unwrap_or(u32::MAX) as i32;
            skin = match r.node_ref()? {
                NodeRef::Null => None,
                NodeRef::Shared(i) => skins.get(&i).cloned(),
                NodeRef::New(class) => {
                    ensure!(
                        class == CLASS_BLOCK_SKIN,
                        "expected node 0x{CLASS_BLOCK_SKIN:08X}, got 0x{class:08X}"
                    );
                    let mut strings = Vec::new();
                    block_skin(r, &mut strings)?;
                    skins.insert(index, strings.clone());
                    Some(strings)
                }
            };
        }
        let mut waypoint = None;
        ensure!(flags & (1 << 19) == 0, "block char-physics property not supported");
        if flags & (1 << 20) != 0 {
            node(r, CLASS_WAYPOINT, |r| {
                waypoint = Some(waypoint_property(r)?);
                Ok(())
            })?;
        }
        if flags & (1 << 18) != 0 {
            for _ in 0..r.len()? {
                r.i32()?;
                r.i32()?;
                for _ in 0..r.len()? {
                    r.ident()?;
                }
            }
        }
        if flags & (1 << 17) != 0 {
            r.id()?;
            r.i32()?;
            r.i32()?;
        }
        out.push(Block {
            name,
            dir,
            coord: [c[0] as i32 - 1, c[1] as i32, c[2] as i32 - 1],
            flags,
            variant: (flags & 0x3F) as u8,
            sub_variant: ((flags >> 6) & 0x3F) as u8,
            waypoint,
            free: None,
            skin,
        });
    }
    Ok(out)
}

fn block_skin(r: &mut Reader, out: &mut Vec<String>) -> Result<()> {
    r.chunks("CGameCtnBlockSkin", |r, id, _| {
        match id {
            0x0305_9000 => {
                out.push(r.string()?);
                out.push(r.string()?);
            }
            0x0305_9001 => {
                out.push(r.string()?);
                out.push(r.pack_desc()?);
            }
            0x0305_9002 => {
                out.push(r.string()?);
                out.push(r.pack_desc()?);
                out.push(r.pack_desc()?);
            }
            0x0305_9003 => {
                r.u32()?;
                out.push(r.pack_desc()?);
            }
            _ => return Ok(false),
        }
        Ok(true)
    })
}
