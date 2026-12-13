use std::path::{Path, PathBuf};

use crate::engine::{Error, Factory, Outcome, Perturbed, Setup, check, find_map};
use crate::file::{Case, MapRef, Trace, fnv64};
use crate::inputs::{Timeline, random_controls, start_ms, step_count, steps};

#[derive(Clone, Debug, PartialEq)]
pub struct Entry {
    pub id: String,
    pub map: PathBuf,
    pub tmx: Option<u32>,
    pub source: Source,
    pub ticks: usize,
}

impl Entry {
    pub fn line(&self) -> String {
        let tmx = self.tmx.map_or("-".to_string(), |t| t.to_string());
        format!("{}\t{}\t{tmx}\t{}\t{}", self.id, self.map.display(), self.source, self.ticks)
    }

    pub fn parse(line: &str) -> Result<Self, String> {
        let f: Vec<&str> = line.split('\t').collect();
        let [id, map, tmx, source, ticks] = f[..] else {
            return Err(format!("corpus line needs 5 fields: {line}"));
        };
        if id.split('/').any(|part| matches!(part, "" | "." | "..")) || map.is_empty() {
            return Err(format!("invalid corpus case or map: {line}"));
        }
        let source = Source::parse(source)?;
        let ticks = ticks.parse().map_err(|e| format!("ticks {ticks}: {e}"))?;
        step_count(0, ticks).map_err(|e| e.to_string())?;
        Ok(Self {
            id: id.into(),
            map: map.into(),
            tmx: (tmx != "-").then(|| tmx.parse()).transpose().map_err(|e| format!("tmx id {tmx}: {e}"))?,
            source,
            ticks,
        })
    }
}

pub fn read_corpus(path: &Path) -> Result<Vec<Entry>, Error> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("corpus {}: {e}", path.display()))?;
    Ok(text
        .lines()
        .enumerate()
        .filter(|(_, l)| !l.trim().is_empty() && !l.starts_with('#'))
        .map(|(i, line)| Entry::parse(line).map_err(|e| format!("{}:{}: {e}", path.display(), i + 1)))
        .collect::<Result<_, _>>()?)
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Source {
    File(PathBuf),
    Random { seed: u64, replay: Option<u32> },
}

impl std::fmt::Display for Source {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::File(path) => write!(f, "file:{}", path.display()),
            Self::Random { seed, replay: None } => write!(f, "random:{seed}"),
            Self::Random { seed, replay: Some(replay) } => write!(f, "random:{seed}:{replay}"),
        }
    }
}

impl Source {
    pub fn parse(source: &str) -> Result<Self, String> {
        if let Some(path) = source.strip_prefix("file:").filter(|s| !s.is_empty()) {
            return Ok(Self::File(path.into()));
        }
        if let Some(value) = source.strip_prefix("random:") {
            let (seed, replay) =
                value.split_once(':').map_or((value, None), |(seed, replay)| (seed, Some(replay)));
            let seed = seed.parse().map_err(|e| format!("random seed: {e}"))?;
            let replay = replay.map(str::parse).transpose().map_err(|e| format!("replay seed: {e}"))?;
            return Ok(Self::Random { seed, replay });
        }
        Err(format!("inputs source {source}: expected file:PATH or random:SEED[:REPLAY_SEED]"))
    }

    pub fn timeline(&self, ticks: usize) -> Result<Timeline, Error> {
        match self {
            Source::File(path) => Ok(Timeline::read(path)?),
            Source::Random { seed, replay } => {
                let t0 = -1500;
                let n = step_count(t0, ticks)?;
                Ok(Timeline { t0, seed: *replay, controls: random_controls(*seed, n), actions: Vec::new() })
            }
        }
    }
}

pub fn trace_path(dir: &Path, id: &str) -> PathBuf {
    let safe: String =
        id.chars().map(|c| if c.is_ascii_alphanumeric() || "/_.-".contains(c) { c } else { '_' }).collect();
    dir.join(format!("{safe}.trace.zst"))
}

pub fn traces(dir: &Path) -> std::io::Result<Vec<PathBuf>> {
    fn walk(d: &Path, out: &mut Vec<PathBuf>) -> std::io::Result<()> {
        for e in std::fs::read_dir(d)? {
            let entry = e?;
            let p = entry.path();
            if entry.file_type()?.is_dir() {
                walk(&p, out)?;
            } else if p.to_string_lossy().ends_with(".trace.zst") {
                out.push(p);
            }
        }
        Ok(())
    }
    let mut out = Vec::new();
    walk(dir, &mut out)?;
    out.sort();
    Ok(out)
}

pub fn record_case(factory: &dyn Factory, e: &Entry, packs: Option<PathBuf>) -> Result<Trace, Error> {
    let bytes = std::fs::read(&e.map).map_err(|err| format!("map {}: {err}", e.map.display()))?;
    let t = e.source.timeline(e.ticks)?;
    let steps = steps(&t, e.ticks)?;
    let setup = Setup { map: e.map.clone(), t0: t.t0, seed: t.seed, packs };
    let mut engine = factory.open(&setup)?;
    let states = crate::record(&mut *engine, &steps);
    let start = start_ms(t.t0);
    if states[0].race_ms != start {
        return Err(format!("the engine starts at race {} ms, not {start}", states[0].race_ms).into());
    }
    let file = e.map.file_name().map_or(String::new(), |n| n.to_string_lossy().into_owned());
    let source = match &e.source {
        Source::File(path) => format!("file:{}", path.file_name().unwrap_or_default().to_string_lossy()),
        Source::Random { .. } => e.source.to_string(),
    };
    let map = MapRef {
        file,
        path: e.map.display().to_string(),
        hash: fnv64(&bytes),
        len: bytes.len() as u64,
        tmx: e.tmx,
    };
    let case = Case { id: e.id.clone(), map, source, t0: t.t0, seed: t.seed, start_ms: start, steps };
    Ok(Trace { case, engine: factory.name(), states })
}

pub fn check_case(
    factory: &dyn Factory,
    path: &Path,
    dir: &Path,
    maps: &[PathBuf],
    packs: Option<PathBuf>,
    perturb: Option<(usize, usize)>,
) -> Result<Outcome, Error> {
    let trace = Trace::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
    if let Some((at, word)) = perturb
        && (at >= trace.states.len() || word >= crate::state::WORDS)
    {
        return Err(format!("perturbation {at}:{word} outside trace").into());
    }
    let Some(map) = find_map(&trace, dir, maps) else {
        let m = &trace.case.map;
        let hint = m.tmx.map_or(String::new(), |id| {
            format!(" (fetch https://trackmania.exchange/mapgbx/{id} into {}/maps/{})", dir.display(), m.file)
        });
        return Err(format!("MISSING map {} {:016x}{hint}", m.file, m.hash).into());
    };
    let setup = Setup { map, t0: trace.case.t0, seed: trace.case.seed, packs };
    let mut engine = factory.open(&setup)?;
    if let Some((at, word)) = perturb {
        engine = Box::new(Perturbed { inner: engine, tick: 0, at, word });
    }
    check(&mut *engine, &trace)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn validate_manifest_before_dispatching_workers() {
        let valid = "group/run 1\tmap.Map.Gbx\t-\trandom:42:7\t100";
        assert_eq!(Entry::parse(valid).unwrap().line(), valid);
        for id in ["", "/root", "group/../outside", "group//case", ".."] {
            assert!(Entry::parse(&valid.replace("group/run 1", id)).is_err(), "{id}");
        }
        for source in ["file:", "random:1:2:3", "random:", "random:2:", "unknown"] {
            assert!(Entry::parse(&valid.replace("random:42:7", source)).is_err(), "{source}");
        }
        assert!(Source::parse("random:42").unwrap().timeline(usize::MAX).is_err());
    }
}
