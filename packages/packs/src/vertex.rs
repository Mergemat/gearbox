use anyhow::{Context, Result, bail, ensure};
use gearbox_gbx::reader::Reader;

pub(crate) const CLASS: u32 = 0x0905_6000;

// Stop before the stream reference. Visuals can follow shared streams.
pub(crate) fn header(r: &mut Reader) -> Result<usize> {
    ensure!(r.u32()? == CLASS, "vertex stream chunk");
    let version = r.u32()?;
    ensure!(matches!(version, 1 | 2), "vertex stream version {version}");
    let count = r.len()?;
    r.skip(4)?;
    Ok(count)
}

// Attributes are stored in separate arrays, in declaration order.
pub(crate) fn declarations(r: &mut Reader, count: usize) -> Result<Vec<(u32, u32, usize)>> {
    let mut fields = Vec::new();
    for _ in 0..r.len()? {
        let flags = r.u32()?;
        if r.u32()? & 0xffc != 0 {
            r.skip(4)?;
        }
        let (semantic, ty) = (flags & 511, flags >> 9 & 511);
        let size = match (semantic, ty) {
            (_, 1) => 8,
            (5 | 6, 2) | (_, 4 | 5 | 14) => 4,
            (_, 2) => 12,
            (_, 3) => 16,
            _ => bail!("vertex type {ty}, semantic {semantic}"),
        };
        fields.push((semantic, ty, count.checked_mul(size).context("vertex array too large")?));
    }
    r.bool32()?;
    Ok(fields)
}
