use std::hash::{Hash, Hasher};
use std::path::Path;

use anyhow::Result;

use super::{Catalog, crawl};
use crate::packs::PackSet;

const KEEP_CATALOGS: usize = 4;

pub const PAKS: [&str; 7] = [
    "stadium.pak",
    "stadium256.pak",
    "greencoast.pak",
    "redisland.pak",
    "bluebay.pak",
    "whiteshore.pak",
    "maniaplanet_modelssport.pak",
];

pub fn cached(set: &PackSet) -> Result<Catalog> {
    crawl_cached(set, &PAKS, &crate::install::cache_dir())
}

pub fn crawl_cached(set: &PackSet, paks: &[&str], cache: &Path) -> Result<Catalog> {
    let file = cache.join(format!("catalog-{:016x}.bin", cache_key(set, paks)));
    if let Ok(bytes) = std::fs::read(&file)
        && let Ok(catalog) = postcard::from_bytes::<Catalog>(&bytes)
        && catalog.surfaces.len() == catalog.index.surfaces.len()
    {
        let _ = std::fs::File::options()
            .append(true)
            .open(&file)
            .and_then(|f| f.set_modified(std::time::SystemTime::now()));
        return Ok(catalog);
    }
    let catalog = crawl(set, paks)?;
    if std::fs::create_dir_all(cache).is_ok()
        && let Ok(bytes) = postcard::to_stdvec(&catalog)
        && crate::install::publish(&file, &bytes).is_ok()
    {
        remove_stale(cache, &file);
    }
    Ok(catalog)
}

pub(crate) fn cache_key(set: &PackSet, paks: &[&str]) -> u64 {
    let mut hasher = std::collections::hash_map::DefaultHasher::new();
    paks.hash(&mut hasher);
    for pak in &set.paks {
        (&pak.path, pak.len, pak.checksum).hash(&mut hasher);
    }
    env!("GEARBOX_CATALOG_SOURCE").hash(&mut hasher);
    hasher.finish()
}

fn remove_stale(cache: &Path, current: &Path) {
    let mut kept: Vec<(std::time::SystemTime, std::path::PathBuf)> = std::fs::read_dir(cache)
        .into_iter()
        .flatten()
        .flatten()
        .map(|e| e.path())
        .filter(|p| {
            let name = p.file_name().and_then(|n| n.to_str()).unwrap_or_default();
            p != current && name.starts_with("catalog-") && name.ends_with(".bin")
        })
        .map(|p| (std::fs::metadata(&p).and_then(|m| m.modified()).unwrap_or(std::time::UNIX_EPOCH), p))
        .collect();
    kept.sort_by(|a, b| b.0.cmp(&a.0));
    for (_, path) in kept.into_iter().skip(KEEP_CATALOGS - 1) {
        let _ = std::fs::remove_file(&path);
    }
}
