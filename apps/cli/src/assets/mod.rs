use std::path::{Path, PathBuf};

mod extract;
mod visual;

use anyhow::{Context, Result, bail};
use clap::{Parser, Subcommand};
use gearbox_packs::pak::Pak;
use gearbox_packs::{assets::Car, install::Game};

pub const USAGE: &str = "usage: gearbox assets <command>   (on the packs of `gearbox setup` or --game)

  gltf <map> <out.glb>                     visual map + car export
  gltf-car <CarSport|CarSnow|CarRally|CarDesert> <out.glb>
  extract <out> [pak filter...]            crawl packs into an asset dir
  verify <extract/GameData>                decoding vs the game's extraction
  check [pak filter]                       decode every file, summarise
  find <game path>                         pack, key, index of a file
  paths [substring]                        game paths of all packed files
  cat <game path> <out>                    decode one file by game path
  unpack <pak> <key> <index> <out> [ref]   decode one file
  embedded <map> <path substring> <out>    a file embedded in a map
  list <pak> [key]                         file table
  info <pak>...                            pack headers";

#[derive(Parser)]
#[command(name = "gearbox assets")]
struct Args {
    #[command(subcommand)]
    command: Command,
}

#[derive(Subcommand)]
enum Command {
    Gltf {
        map: PathBuf,
        out: PathBuf,
    },
    GltfCar {
        #[arg(value_parser=parse_car)]
        car: Car,
        out: PathBuf,
    },
    Extract {
        out: PathBuf,
        filters: Vec<String>,
    },
    Verify {
        gamedata: PathBuf,
    },
    Check {
        filter: Option<String>,
    },
    Find {
        path: String,
    },
    Paths {
        substring: Option<String>,
    },
    Cat {
        path: String,
        out: PathBuf,
    },
    Unpack {
        pak: PathBuf,
        #[arg(value_parser=parse_key)]
        key: [u8; 16],
        index: usize,
        out: PathBuf,
        reference: Option<PathBuf>,
    },
    Embedded {
        map: PathBuf,
        substring: String,
        out: PathBuf,
    },
    List {
        pak: PathBuf,
        #[arg(value_parser=parse_key)]
        key: Option<[u8; 16]>,
    },
    Info {
        #[arg(required = true)]
        paths: Vec<String>,
    },
}

fn parse_car(name: &str) -> Result<Car> {
    Car::from_name(name).context("unknown car")
}

pub fn main(args: Vec<String>, game: Option<&Path>) -> Result<()> {
    if args.is_empty() || matches!(args[0].as_str(), "help" | "--help" | "-h") {
        println!("{USAGE}");
        return Ok(());
    }
    let args = Args::try_parse_from(std::iter::once("gearbox assets".to_string()).chain(args))?;
    let locate = || Game::locate(game);
    match args.command {
        Command::Gltf { map, out } => visual::export(locate()?.open()?, visual::Model::Map(&map), &out)?,
        Command::GltfCar { car, out } => visual::export(locate()?.open()?, visual::Model::Car(car), &out)?,
        Command::Info { paths } => {
            for p in &paths {
                let pak = Pak::open(Path::new(p), None)?;
                println!(
                    "{p}: v{} flags {:#x} header max {:#x} title {:?} subdir {:?} build {:?} checksum {}",
                    pak.version,
                    pak.header_flags,
                    pak.header_max_size,
                    pak.title_id,
                    pak.usage_sub_dir,
                    pak.creation_build_info,
                    hex(&pak.checksum)
                );
            }
        }
        Command::List { pak, key } => {
            let pak = Pak::open(&pak, Some(key.unwrap_or_default()))?;
            println!("{} folders, {} files, flags {:#x}", pak.folders.len(), pak.files.len(), pak.flags);
            for (i, f) in pak.files.iter().enumerate() {
                println!(
                    "{i} {} class {:08x} size {} comp {} off {:#x} flags {:#x} unk {:#x}",
                    pak.file_path(i),
                    f.class_id,
                    f.uncompressed_size,
                    f.compressed_size,
                    f.offset,
                    f.flags,
                    f.unknown
                );
            }
        }
        Command::Unpack { pak, key, index, out, reference } => {
            let pak = Pak::open(&pak, Some(key))?;
            let bytes = gearbox_packs::unpack::unpack(&pak, index)?;
            std::fs::write(out, &bytes)?;
            println!("{} bytes", bytes.len());
            if let Some(r) = reference {
                let r = std::fs::read(r)?;
                let m = bytes.iter().zip(&r).position(|(a, b)| a != b);
                println!("reference {} bytes, first mismatch {:?}", r.len(), m);
            }
        }
        Command::Find { path } => {
            let set = locate()?.open()?;
            let r = set.find(&path).context("not found")?;
            let pak = &set.paks[r.pak];
            println!(
                "{} {} {}",
                pak.path.file_name().unwrap().to_string_lossy(),
                hex(&pak.key().context("pack has no key")?),
                r.file
            );
        }
        Command::Check { filter } => {
            use std::collections::BTreeMap;
            let set = locate()?.open()?;
            let filter = filter.map(|s| s.to_lowercase());
            let mut stats: BTreeMap<(String, u32), [usize; 3]> = BTreeMap::new();
            for (r, f) in set.files() {
                let pak = set.paks[r.pak].path.file_name().unwrap().to_string_lossy().into_owned();
                if filter.as_ref().is_some_and(|x| !pak.to_lowercase().contains(x.as_str())) {
                    continue;
                }
                let st = stats.entry((pak.clone(), f.class_id)).or_default();
                match set.read(r) {
                    Ok(b) => {
                        let ok = !b.starts_with(b"GBX") || b.ends_with(&0xfacade01u32.to_le_bytes());
                        st[if ok { 0 } else { 1 }] += 1;
                    }
                    Err(e) => {
                        st[2] += 1;
                        println!(
                            "ERR {pak} {} class {:08x}: {e:#}",
                            set.paks[r.pak].file_path(r.file),
                            f.class_id
                        );
                    }
                }
            }
            for ((p, c), s) in &stats {
                println!("{p} {c:08x}: {} ok, {} no end marker, {} errors", s[0], s[1], s[2]);
            }
            let decoded: usize = stats.values().map(|s| s[0] + s[1]).sum();
            let failed: usize = stats.values().map(|s| s[2]).sum();
            println!("total: {decoded} decoded, {failed} failures");
            anyhow::ensure!(failed == 0, "{failed} pack files failed to decode");
        }
        Command::Paths { substring } => {
            let set = locate()?.open()?;
            let sub = substring.map(|s| s.to_lowercase());
            for (r, f) in set.files() {
                let p = set.paks[r.pak].file_path(r.file);
                if sub.as_ref().is_none_or(|s| p.to_lowercase().contains(s)) {
                    println!("{:08x} {p}", f.class_id);
                }
            }
        }
        Command::Cat { path, out } => {
            let set = locate()?.open()?;
            let r = set.find(&path).context("not found")?;
            let b = set.read(r)?;
            println!("{} bytes", write_asset(&out, &b)?);
        }
        Command::Embedded { map, substring, out } => {
            let map = gearbox_gbx::Map::parse(&std::fs::read(map)?)?;
            let f = map
                .embedded
                .files
                .iter()
                .find(|f| f.path.contains(substring.as_str()))
                .ok_or_else(|| anyhow::anyhow!("not found"))?;
            println!("{} {} bytes", f.path, write_asset(&out, &f.data)?);
        }
        Command::Extract { out, filters } => extract::extract(&locate()?.packs, &out, &filters)?,
        Command::Verify { gamedata } => verify(&locate()?.packs, &gamedata)?,
    }
    Ok(())
}

fn write_asset(path: &Path, bytes: &[u8]) -> Result<usize> {
    let plain;
    let bytes = if bytes.starts_with(b"GBX") {
        plain = gearbox_packs::embedded::plain_gbx(bytes)?;
        &plain[..]
    } else {
        bytes
    };
    std::fs::write(path, bytes)?;
    Ok(bytes.len())
}

fn parse_key(s: &str) -> Result<[u8; 16]> {
    if s.len() != 32 || !s.bytes().all(|b| b.is_ascii_hexdigit()) {
        bail!("key must be 32 hex digits");
    }
    let mut k = [0u8; 16];
    for i in 0..16 {
        k[i] = u8::from_str_radix(&s[2 * i..2 * i + 2], 16)?;
    }
    Ok(k)
}

fn hex(b: &[u8]) -> String {
    b.iter().map(|x| format!("{x:02x}")).collect()
}

fn walk(dir: &Path, out: &mut Vec<PathBuf>) -> Result<()> {
    for entry in std::fs::read_dir(dir).with_context(|| format!("reading {}", dir.display()))? {
        let entry = entry?;
        let kind = entry.file_type()?;
        if kind.is_dir() {
            walk(&entry.path(), out)?;
        } else if kind.is_file() {
            out.push(entry.path());
        }
    }
    Ok(())
}

fn verify(packs: &Path, gamedata: &Path) -> Result<()> {
    use std::collections::BTreeMap;
    let set = gearbox_packs::packs::PackSet::open(packs)?;
    let mut files = Vec::new();
    walk(gamedata, &mut files)?;
    files.sort();
    let mut stats: BTreeMap<String, [usize; 4]> = BTreeMap::new();
    let mut missing = 0;
    for f in &files {
        let rel = f.strip_prefix(gamedata).unwrap().to_string_lossy().replace('/', "\\");
        if rel.ends_with(".DS_Store") {
            continue;
        }
        let Some(r) = set.find(&rel) else {
            missing += 1;
            println!("MISSING {rel}");
            continue;
        };
        let pak = set.paks[r.pak].path.file_name().unwrap().to_string_lossy().into_owned();
        let st = stats.entry(pak).or_default();
        let reference = std::fs::read(f)?;
        match set.read(r) {
            Ok(out) if out == reference => st[0] += 1,
            Ok(out) if reference.len() < out.len() && out.starts_with(&reference) => st[1] += 1,
            Ok(out) => {
                st[2] += 1;
                let m = out.iter().zip(&reference).position(|(a, b)| a != b);
                let facade = |b: &[u8]| b.ends_with(&0xfacade01u32.to_le_bytes());
                println!(
                    "DIFF {rel} ({} vs {} bytes, first diff {m:?}, ends with FACADE01: ours {} reference {})",
                    out.len(),
                    reference.len(),
                    facade(&out),
                    facade(&reference)
                );
            }
            Err(e) => {
                st[3] += 1;
                println!("ERR {rel}: {e}");
            }
        }
    }
    for (p, s) in &stats {
        println!("{p}: {} identical, {} reference truncated, {} differ, {} errors", s[0], s[1], s[2], s[3]);
    }
    println!("{missing} reference files not found in packs");
    Ok(())
}
