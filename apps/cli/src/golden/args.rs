use std::num::{NonZeroU64, NonZeroUsize};
use std::path::{Path, PathBuf};

use anyhow::{Context, Result, ensure};
use clap::{Args, Parser, Subcommand};
use gearbox_trace::driver::{Entry, traces};

#[derive(Parser)]
#[command(name = "gearbox golden")]
pub(super) struct Cli {
    #[command(subcommand)]
    pub command: Command,
}

#[derive(Subcommand)]
pub(super) enum Command {
    List(Selection),
    Show {
        path: PathBuf,
        ticks: Vec<usize>,
    },
    Record {
        #[command(flatten)]
        selection: Selection,
        #[command(flatten)]
        workers: Workers,
        #[arg(long)]
        corpus: Option<PathBuf>,
    },
    Check {
        #[command(flatten)]
        selection: Selection,
        #[command(flatten)]
        workers: Workers,
        #[command(flatten)]
        options: Check,
    },
    #[command(hide = true)]
    OneRecord {
        dir: PathBuf,
        #[arg(long, value_parser=Entry::parse)]
        entry: Entry,
        #[arg(long)]
        packs: Option<PathBuf>,
    },
    #[command(hide = true)]
    OneCheck {
        path: PathBuf,
        #[arg(long)]
        dir: PathBuf,
        #[arg(long)]
        packs: Option<PathBuf>,
        #[command(flatten)]
        options: Check,
    },
}

#[derive(Args)]
pub(super) struct Selection {
    #[arg(long)]
    pub dir: Option<PathBuf>,
    #[arg(long = "case")]
    cases: Vec<String>,
}

impl Selection {
    pub fn matches(&self, id: &str) -> bool {
        self.cases.is_empty() || self.cases.iter().any(|c| id.contains(c.as_str()))
    }

    pub fn files(&self, dir: &Path) -> Result<Vec<(String, PathBuf)>> {
        let files = traces(dir).with_context(|| format!("reading traces under {}", dir.display()))?;
        Ok(files
            .into_iter()
            .filter_map(|path| {
                let relative = path.strip_prefix(dir).ok()?.to_string_lossy();
                let id = relative.strip_suffix(".trace.zst")?.replace(std::path::MAIN_SEPARATOR, "/");
                self.matches(&id).then_some((id, path))
            })
            .collect())
    }
}

fn default_jobs() -> NonZeroUsize {
    let cores = std::thread::available_parallelism().map_or(4, NonZeroUsize::get);
    NonZeroUsize::new(cores.saturating_sub(2)).unwrap_or(NonZeroUsize::MIN)
}

#[derive(Args)]
pub(super) struct Workers {
    #[arg(long, default_value_t=default_jobs())]
    pub jobs: NonZeroUsize,
    #[arg(long, default_value = "900")]
    pub timeout: NonZeroU64,
    #[arg(long)]
    pub packs: Option<PathBuf>,
}

#[derive(Args)]
pub(super) struct Check {
    #[arg(long)]
    pub maps: Vec<PathBuf>,
    #[arg(long, value_parser=perturb)]
    pub perturb: Option<(usize, usize)>,
}

fn perturb(value: &str) -> Result<(usize, usize)> {
    let (tick, word) = value.split_once(':').context("expected TICK:WORD")?;
    let word = word.parse()?;
    ensure!(word < gearbox_trace::state::WORDS, "state word out of range");
    Ok((tick.parse()?, word))
}
