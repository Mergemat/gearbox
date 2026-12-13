mod args;
mod batch;
mod workers;

use anyhow::{Context, Result};
use args::Command;
use gearbox_packs::install::Game;
use gearbox_trace::{
    Outcome, Trace,
    driver::{check_case, record_case, trace_path},
    typed::TypedFactory,
};
use std::path::{Path, PathBuf};
use workers::RESULT;

pub fn golden_dir() -> PathBuf {
    let source = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../tests/golden");
    if source.join("maps").is_dir() {
        return source.canonicalize().unwrap_or(source);
    }
    let cwd = std::env::current_dir().unwrap_or_default();
    cwd.ancestors()
        .map(|d| d.join("tests/golden"))
        .find(|d| d.join("maps").is_dir())
        .unwrap_or_else(|| PathBuf::from("tests/golden"))
}

const HELP: &str = "
Defaults: --dir is gearbox's tests/golden, --corpus DIR/corpus.tsv.";

pub const USAGE: &str = "golden <command>

  record [--corpus FILE] [--dir DIR] [--case S]... [--jobs N] [--timeout S]
      run the engine over every case of the corpus manifest and write
      DIR/<case>.trace.zst, and DIR/record.tsv
  check [--dir DIR] [--case S]... [--jobs N] [--timeout S] [--packs DIR]
        [--maps DIR]... [--perturb TICK:WORD]
      run the engine over every trace in DIR: EXACT, or the first DIFF
      (tick, field, expected and actual); exits nonzero unless all are
      EXACT. --perturb flips a bit of the engine's state to show a
      difference is caught. Maps are found by their recorded path, in
      DIR/maps, or in --maps directories, by hash
  list [--dir DIR] [--case S]...
      the traces: case, map, ticks, engine
  show TRACE [TICK]...
      a trace's case, and its state at each TICK

--case keeps cases whose id contains S. --jobs defaults to cores - 2. Corpus lines: id, map path, TMX id or -, inputs
(file:PATH or random:SEED[:REPLAY_SEED]), ticks after race 20 ms;
tab-separated, # comments.";

pub fn main(args: Vec<String>, game: Option<&Path>) -> Result<()> {
    use clap::Parser;
    if args.is_empty() || args[0] == "help" || args.iter().any(|a| matches!(a.as_str(), "--help" | "-h")) {
        println!("{USAGE}\n{HELP}");
        return Ok(());
    }
    let command =
        args::Cli::try_parse_from(std::iter::once("gearbox golden".to_owned()).chain(args))?.command;
    let default_dir = golden_dir();
    match command {
        Command::List(selection) => {
            let dir = selection.dir.as_deref().unwrap_or(&default_dir);
            for (_, p) in selection.files(dir)? {
                let t = Trace::read(&p)?;
                let tmx = t.case.map.tmx.map_or(String::new(), |id| format!(" tmx {id}"));
                println!(
                    "{}\t{}{tmx}\t{}\t{} states\t{}",
                    t.case.id,
                    t.case.map.file,
                    t.case.source,
                    t.states.len(),
                    t.engine
                );
            }
        }
        Command::Show { path, ticks } => {
            let t = Trace::read(&path)?;
            let c = &t.case;
            println!(
                "{} on {} ({:016x}), {}: T0 {} seed {:?}, from race {} ms, {} steps, by {}",
                c.id,
                c.map.file,
                c.map.hash,
                c.source,
                c.t0,
                c.seed,
                c.start_ms,
                c.steps.len(),
                t.engine
            );
            for k in ticks {
                let s = t.states.get(k).context("tick out of range")?;
                let step = k.checked_sub(1).and_then(|i| c.steps.get(i));
                println!("tick {k} (after {step:?}): {s:#?}");
            }
        }
        Command::Record { selection, workers, corpus } => {
            let dir = selection.dir.as_deref().unwrap_or(&default_dir);
            let corpus = corpus.unwrap_or_else(|| dir.join("corpus.tsv"));
            batch::record(&selection, dir, &corpus, workers, game)?;
        }
        Command::Check { selection, workers, options } => {
            let dir = selection.dir.as_deref().unwrap_or(&default_dir);
            batch::check(&selection, dir, &options, workers, game)?;
        }
        Command::OneRecord { dir, entry, packs } => {
            let factory = factory(packs, game)?;
            let began = std::time::Instant::now();
            let trace = record_case(&factory, &entry, None).map_err(anyhow::Error::from_boxed)?;
            let bytes = trace.write(&trace_path(&dir, &entry.id))?;
            println!(
                "{RESULT}OK {} states, {bytes} bytes, {:.1} s",
                trace.states.len(),
                began.elapsed().as_secs_f64()
            );
        }
        Command::OneCheck { path, dir, options, packs } => {
            let factory = factory(packs, game)?;
            match check_case(&factory, &path, &dir, &options.maps, None, options.perturb)
                .map_err(anyhow::Error::from_boxed)?
            {
                Outcome::Exact { states } => println!("{RESULT}EXACT {states} states"),
                Outcome::Diff { tick, race_ms, diff } => {
                    println!("{RESULT}DIFF tick {tick} (race {race_ms} ms) {diff}");
                    anyhow::bail!("trace differs");
                }
            }
        }
    }
    Ok(())
}

fn factory(packs: Option<PathBuf>, game: Option<&Path>) -> Result<TypedFactory> {
    let packs = match packs {
        Some(packs) => packs,
        None => Game::locate(game)?.packs,
    };
    Ok(TypedFactory::new(packs))
}
