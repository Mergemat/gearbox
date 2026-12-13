use anyhow::{Result, ensure};
use clap::{Parser, Subcommand};
use gearbox_search::{Body, Controls};
use gearbox_search::{
    input::Timeline,
    pose::{Placement, Pose},
};
use serde_json::json;
use std::path::PathBuf;

#[derive(Parser)]
struct Args {
    map: PathBuf,
    #[arg(long)]
    inputs: Option<PathBuf>,
    #[arg(long, default_value_t = 0, allow_hyphen_values = true)]
    at_ms: i32,
    #[arg(long)]
    placement: Option<PathBuf>,
    #[command(subcommand)]
    command: Command,
}
#[derive(Subcommand)]
enum Command {
    Inspect {
        #[arg(long, default_value_t = 0)]
        ticks: usize,
        #[arg(long)]
        output: Option<PathBuf>,
    },
    Pick {
        #[arg(long, value_parser = point, allow_hyphen_values = true)]
        origin: [f32; 3],
        #[arg(long, value_parser = point, allow_hyphen_values = true)]
        direction: [f32; 3],
    },
}
fn point(s: &str) -> Result<[f32; 3], String> {
    let point: [f32; 3] = s
        .split(',')
        .map(str::parse::<f32>)
        .collect::<Result<Vec<_>, _>>()
        .map_err(|e| e.to_string())?
        .try_into()
        .map_err(|_| "expected X,Y,Z")?;
    if !point.iter().all(|x| x.is_finite()) {
        return Err("expected finite X,Y,Z".into());
    }
    Ok(point)
}
pub fn main(args: Vec<String>, game: Option<&std::path::Path>) -> Result<()> {
    let args = Args::try_parse_from(std::iter::once("gearbox sandbox".to_string()).chain(args))?;
    let inputs = args.inputs.as_ref().map(|p| Timeline::read(p)).transpose()?;
    let packs = gearbox_packs::install::Game::locate(game)?.packs;
    let mut s = gearbox_search::session::open(&packs, &args.map, inputs.as_ref())?;
    ensure!(
        args.at_ms >= s.race_ms() && (i64::from(args.at_ms) - i64::from(s.race_ms())) % 10 == 0,
        "invalid --at-ms"
    );
    while s.race_ms() < args.at_ms {
        let c = inputs
            .as_ref()
            .map(|t| {
                t.tick(s.race_ms()).and_then(|i| {
                    t.controls.get(i).copied().ok_or_else(|| anyhow::anyhow!("prefix exceeds input coverage"))
                })
            })
            .transpose()?
            .unwrap_or_default();
        s.step(c);
    }
    if let Some(p) = args.placement {
        gearbox_search::pose::place(&mut s, &serde_json::from_slice::<Placement>(&std::fs::read(p)?)?)?;
    }
    match args.command {
        Command::Pick { origin, direction } => println!(
            "{}",
            serde_json::to_string_pretty(&gearbox_search::picking::pick(&mut s, origin, direction))?
        ),
        Command::Inspect { ticks, output } => {
            let mut trajectory = Vec::new();
            for tick in 0..=ticks {
                let pose = Pose::from_body(Body::from(s.body()));
                pose.validate()?;
                let mut ray = pose.position;
                ray[1] += 10.0;
                trajectory.push(json!({"tick":tick,"ms":s.race_ms(),"pose":pose,"ground":gearbox_search::picking::pick(&mut s, ray, [0.0,-1000.0,0.0])}));
                if tick < ticks {
                    s.step(Controls::default());
                }
            }
            let text = serde_json::to_string_pretty(&trajectory)?;
            if let Some(p) = output {
                std::fs::write(p, text)?;
            } else {
                println!("{text}");
            }
        }
    }
    Ok(())
}
