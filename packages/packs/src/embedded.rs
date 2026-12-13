use anyhow::{Context, Result, ensure};

pub fn plain_gbx(buf: &[u8]) -> Result<Vec<u8>> {
    ensure!(buf.starts_with(b"GBX"), "not a GBX file");
    let head = crate::unpack::parse_head(buf).context("truncated header")??;
    match buf[7] {
        b'U' => return Ok(buf.to_vec()),
        b'C' => {}
        c => anyhow::bail!("unknown embedded GBX compression {c:#x}"),
    }
    let mut reader = gearbox_gbx::reader::Reader::new(&buf[head.body_start..]);
    let ulen = reader.len()?;
    let data = reader.data()?;
    let body = lzokay_native::decompress_all(data, Some(ulen)).map_err(|e| anyhow::anyhow!("LZO: {e:?}"))?;
    ensure!(body.len() == ulen, "embedded GBX decoded size {} != {ulen}", body.len());
    let mut out = buf[..head.body_start].to_vec();
    out[7] = b'U';
    out.extend_from_slice(&body);
    Ok(out)
}

pub struct Files<'a> {
    by_path: std::collections::HashMap<String, Vec<u8>>,
    packs: &'a dyn crate::catalog::Source,
}

fn norm(p: &str) -> String {
    crate::packs::path_key(p.trim_start_matches('\u{feff}'))
}

impl<'a> Files<'a> {
    pub fn new<'b>(
        files: impl IntoIterator<Item = (&'b str, &'b [u8])>,
        packs: &'a dyn crate::catalog::Source,
    ) -> Self {
        Self { by_path: files.into_iter().map(|(p, b)| (norm(p), b.to_vec())).collect(), packs }
    }
}

impl crate::catalog::Source for Files<'_> {
    fn read_path(&self, path: &str) -> Result<Vec<u8>> {
        match self.by_path.get(&norm(path)) {
            Some(b) => plain_gbx(b),
            None => self.packs.read_path(path),
        }
    }
    fn class_of(&self, path: &str) -> Option<u32> {
        let Some(b) = self.by_path.get(&norm(path)) else { return self.packs.class_of(path) };
        crate::unpack::parse_head(b)?.ok().map(|h| h.class_id)
    }
}
