use anyhow::{Context, Result, bail};

use super::Decoration;
use crate::packs::PackSet;

pub(super) fn decoration(set: &PackSet, path: &str) -> Result<Decoration> {
    let buf = set.read_path(path)?;
    let head = match crate::unpack::parse_head(&buf) {
        Some(h) => h?,
        None => bail!("truncated header"),
    };
    let stem = crate::packs::block_name(path);
    let id = buf[..head.body_start].windows(8).position(|w| w == [3, 0, 0, 0, 0, 0, 0, 0x40]).and_then(|p| {
        let n = u32::from_le_bytes(buf.get(p + 8..p + 12)?.try_into().ok()?) as usize;
        buf.get(p + 12..p + 12 + n).map(|s| String::from_utf8_lossy(s).into_owned())
    });
    let name = id.unwrap_or_else(|| stem.strip_prefix("Base").unwrap_or(stem).to_string());
    let refs: Vec<String> = head.ref_files.keys().filter_map(|&i| head.ref_path(path, i)).collect();
    let map = refs.iter().find(|p| p.to_lowercase().ends_with(".map.gbx")).cloned();
    let dimensions = refs
        .iter()
        .find(|p| p.to_lowercase().ends_with(".decorationsize.gbx"))
        .map(|p| set.read_path(p))
        .transpose()?;
    let level0 = dimensions.as_deref().and_then(level0);
    let map_size = dimensions.as_deref().map(decoration_map_size).transpose()?;
    let mut d = Decoration { name, map: map.clone(), level0, map_size, ..Default::default() };
    if let Some(m) = map {
        let parsed = gearbox_gbx::Map::parse(&set.read_path(&m)?)?;
        d.collection = parsed.collection.clone();
        d.size = parsed.size;
        d.blocks = parsed.blocks.iter().map(|b| (b.name.clone(), b.dir, b.coord, b.flags)).collect();
    }
    Ok(d)
}

fn decoration_map_size(b: &[u8]) -> Result<[i32; 3]> {
    let p = b.windows(4).position(|w| w == 0x0303b002u32.to_le_bytes()).context("decoration size chunk")?;
    let mut r = gearbox_gbx::reader::Reader::new(&b[p + 4..]);
    r.u32()?;
    Ok([r.i32()?, r.i32()?, r.i32()?])
}

fn level0(b: &[u8]) -> Option<u32> {
    let at = |p: usize| b.get(p..p + 4).map(|x| u32::from_le_bytes(x.try_into().unwrap()));
    let find = |id: u32| b.windows(4).position(|w| w == id.to_le_bytes());
    let p = find(0x0303b002)?;
    let (a, flag) = (at(p + 4)?, at(p + 20)?);
    let base = match find(0x0303b003) {
        Some(q) if b.get(q + 4..q + 8) == Some(b"PIKS") => at(q + 16)?,
        _ => 0,
    };
    Some(if flag != 0 { a.checked_add(1)?.checked_add(base)? } else { base })
}
