use crate::engine::session::InputSel;
use crate::gfx::renderer::Composite;
use anyhow::{Context as _, Result, bail, ensure};
use std::path::PathBuf;

#[derive(Clone, Debug, Default, PartialEq)]
pub enum Launch {
    #[default]
    Projects,
    Project(PathBuf),
    Map {
        path: PathBuf,
        inputs: Option<InputSel>,
    },
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Camera {
    #[default]
    Frame,
    Follow,
    LookAt {
        eye: [f32; 3],
        look: [f32; 3],
    },
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Scenario {
    Smoke(PathBuf),
    Full(PathBuf),
    Record { path: PathBuf, script_dir: Option<PathBuf> },
}

impl Scenario {
    pub fn script_dir(&self) -> Option<&std::path::Path> {
        match self {
            Self::Full(dir) | Self::Smoke(dir) => Some(dir),
            Self::Record { script_dir, .. } => script_dir.as_deref(),
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct Options {
    pub launch: Launch,
    pub camera: Camera,
    pub scenario: Option<Scenario>,
    pub ghost: Option<PathBuf>,
    pub composite: Option<Composite>,
    pub size: Option<[f32; 2]>,
    pub shot: Option<PathBuf>,
    pub exit: bool,
    pub physics: bool,
    pub stadium: bool,
    pub pick_map: bool,
    pub game: Option<PathBuf>,
    pub sync: bool,
    pub headless: bool,
}

impl Options {
    pub fn automated(&self) -> bool {
        self.scenario.is_some() || self.shot.is_some()
    }
}

pub fn parse(args: Vec<String>) -> Result<Options> {
    let mut o = Options::default();
    let (mut map, mut project, mut inputs) = (None, None, None);
    let (mut eye, mut look, mut follow) = (None, None, false);
    let (mut script, mut record, mut smoke) = (None, None, false);
    let mut it = args.into_iter();
    while let Some(a) = it.next() {
        let mut val = || {
            it.next()
                .filter(|s| !s.is_empty() && !s.starts_with("--"))
                .with_context(|| format!("{a} needs a value"))
        };
        match a.as_str() {
            "--inputs" | "--new" => {
                ensure!(inputs.is_none(), "select only one of --new and --inputs");
                inputs =
                    Some(if a == "--new" { InputSel::New } else { InputSel::File(PathBuf::from(val()?)) });
            }
            "--project" => {
                ensure!(project.is_none(), "only one --project is allowed");
                project = Some(PathBuf::from(val()?));
            }
            "--ghost" => o.ghost = Some(PathBuf::from(val()?)),
            "--composite" => {
                o.composite = Some(match val()?.as_str() {
                    "surface" => Composite::Surface,
                    "image" => Composite::Image,
                    v => bail!("--composite surface|image, not {v}"),
                })
            }
            "--shot" => o.shot = Some(PathBuf::from(val()?)),
            "--exit" => o.exit = true,
            "--size" => {
                let v = val()?;
                let (w, h) = v.split_once('x').context("--size WxH")?;
                let size =
                    [w.parse::<f32>().context("--size width")?, h.parse::<f32>().context("--size height")?];
                ensure!(
                    size.iter().all(|v| v.is_finite() && *v > 0.0),
                    "--size needs positive finite dimensions"
                );
                o.size = Some(size);
            }
            "--sync" => o.sync = true,
            "--eye" | "--look" => {
                let v = val()?;
                let p: Vec<f32> = v
                    .split(',')
                    .map(str::parse)
                    .collect::<Result<_, _>>()
                    .with_context(|| format!("{a} x,y,z"))?;
                let p: [f32; 3] = p.try_into().ok().with_context(|| format!("{a} x,y,z"))?;
                ensure!(p.iter().all(|x| x.is_finite()), "{a} needs finite coordinates");
                if a == "--eye" {
                    eye = Some(p);
                } else {
                    look = Some(p);
                }
            }
            "--follow" => follow = true,
            "--physics" => o.physics = true,
            "--stadium" => o.stadium = true,
            "--pick-map" => o.pick_map = true,
            "--script" => script = Some(PathBuf::from(val()?)),
            "--smoke" => smoke = true,
            "--game" => o.game = Some(PathBuf::from(val()?)),
            "--record" => record = Some(PathBuf::from(val()?)),
            "--headless" => o.headless = true,
            s if s.starts_with("--") => bail!("unknown option {s}"),
            _ => {
                ensure!(map.is_none(), "only one map is allowed");
                map = Some(PathBuf::from(a));
            }
        }
    }
    o.launch = match (project, map, inputs) {
        (Some(path), None, None) => Launch::Project(path),
        (Some(_), _, _) => bail!("--project cannot be combined with a map, --inputs or --new"),
        (None, Some(path), inputs) => {
            Launch::Map { path, inputs: inputs.or_else(|| script.as_ref().map(|_| InputSel::New)) }
        }
        (None, None, Some(_)) => bail!("--inputs and --new need a map"),
        (None, None, None) => Launch::Projects,
    };
    o.camera = match (eye, look, follow) {
        (None, None, false) => Camera::Frame,
        (None, None, true) => Camera::Follow,
        (Some(eye), Some(look), false) if eye != look => Camera::LookAt { eye, look },
        (Some(_), Some(_), false) => bail!("--eye and --look must be different"),
        (_, _, true) => bail!("--follow cannot be combined with --eye or --look"),
        _ => bail!("--eye and --look must be supplied together"),
    };
    if (script.is_some() || record.is_some()) && matches!(o.launch, Launch::Projects) {
        bail!("--script and --record need a map or --project");
    }
    if o.headless && (script.is_none() && o.shot.is_none() || record.is_some()) {
        bail!("--headless runs --script or --shot, without --record");
    }
    o.scenario = match (record, script, smoke) {
        (Some(path), script_dir, false) => Some(Scenario::Record { path, script_dir }),
        (None, Some(dir), true) => Some(Scenario::Smoke(dir)),
        (None, Some(dir), false) => Some(Scenario::Full(dir)),
        (None, None, false) => None,
        _ => bail!("--smoke requires --script without --record"),
    };
    if o.headless && cfg!(not(feature = "headless")) {
        bail!("--headless needs the editor built with --features headless");
    }
    Ok(o)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args(s: &str) -> Result<Options> {
        parse(s.split_whitespace().map(str::to_owned).collect())
    }

    #[test]
    fn rejects_ambiguous_sources_and_incomplete_views() {
        for s in [
            "a b",
            "--project p m",
            "--inputs x",
            "m --new --inputs f",
            "--eye 1,2,3",
            "--eye 1,2,NaN --look 0,0,0",
            "--size 0x10",
            "--size NaNx30",
            "--record video",
            "--script --smoke",
            "--smoke",
        ] {
            assert!(args(s).is_err(), "{s}");
        }
    }

    #[test]
    fn scripted_maps_start_blank_unless_inputs_are_explicit() {
        let opts = args("--script out --smoke m").unwrap();
        assert_eq!(opts.launch, Launch::Map { path: "m".into(), inputs: Some(InputSel::New) });
        assert_eq!(opts.scenario, Some(Scenario::Smoke("out".into())));
        let opts = args("m --inputs run --script out").unwrap();
        assert_eq!(opts.launch, Launch::Map { path: "m".into(), inputs: Some(InputSel::File("run".into())) });
        assert_eq!(args("m").unwrap().launch, Launch::Map { path: "m".into(), inputs: None });
    }
}
