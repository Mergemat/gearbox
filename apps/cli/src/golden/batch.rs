use std::collections::{BTreeMap, HashSet};
use std::path::Path;
use std::time::Instant;

use anyhow::{Result, ensure};
use gearbox_trace::{
    Factory,
    driver::{read_corpus, trace_path},
};

use super::{
    args::{Check, Selection, Workers},
    workers::{Report, fan_out},
};

fn launch(
    mut workers: Workers,
    game: Option<&Path>,
    jobs: Vec<(String, Vec<String>)>,
) -> Result<(String, Vec<Report>)> {
    let factory = super::factory(workers.packs.take(), game)?;
    let name = factory.name();
    workers.packs = Some(factory.packs);
    let results = fan_out(&["golden"], jobs, &workers)?;
    for report in &results {
        println!("{}\t{}", report.id, report.line);
    }
    Ok((name, results))
}

pub(super) fn record(
    selection: &Selection,
    dir: &Path,
    corpus: &Path,
    workers: Workers,
    game: Option<&Path>,
) -> Result<()> {
    let entries = read_corpus(corpus).map_err(anyhow::Error::from_boxed)?;
    let mut paths = HashSet::new();
    let mut jobs = Vec::new();
    for entry in entries.into_iter().filter(|e| selection.matches(&e.id)) {
        ensure!(paths.insert(trace_path(dir, &entry.id)), "duplicate output for case {}", entry.id);
        jobs.push((
            entry.id.clone(),
            vec!["one-record".into(), dir.display().to_string(), format!("--entry={}", entry.line())],
        ));
    }
    ensure!(!jobs.is_empty(), "no matching corpus cases");
    let began = Instant::now();
    let (_, results) = launch(workers, game, jobs)?;
    std::fs::create_dir_all(dir)?;
    let log = dir.join("record.tsv");
    let prior = match std::fs::read_to_string(&log) {
        Ok(text) => text,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => String::new(),
        Err(e) => return Err(e.into()),
    };
    let mut lines: BTreeMap<_, _> = prior.lines().filter_map(|l| l.split_once('\t')).collect();
    for report in &results {
        lines.insert(&report.id, &report.line);
    }
    std::fs::write(log, lines.iter().map(|(a, b)| format!("{a}\t{b}\n")).collect::<String>())?;
    let ok = results.iter().filter(|r| r.success).count();
    println!(
        "recorded {ok} of {} in {:.0} s ({})",
        results.len(),
        began.elapsed().as_secs_f64(),
        dir.display()
    );
    ensure!(ok == results.len(), "{} recordings failed", results.len() - ok);
    Ok(())
}

pub(super) fn check(
    selection: &Selection,
    dir: &Path,
    options: &Check,
    workers: Workers,
    game: Option<&Path>,
) -> Result<()> {
    let files = selection.files(dir)?;
    ensure!(!files.is_empty(), "no traces under {}", dir.display());
    let began = Instant::now();
    let jobs = files
        .into_iter()
        .map(|(id, p)| {
            let mut args =
                vec!["one-check".into(), p.display().to_string(), "--dir".into(), dir.display().to_string()];
            for m in &options.maps {
                args.extend(["--maps".to_string(), m.display().to_string()]);
            }
            if let Some((t, w)) = options.perturb {
                args.extend(["--perturb".to_string(), format!("{t}:{w}")]);
            }
            (id, args)
        })
        .collect();
    let (name, results) = launch(workers, game, jobs)?;
    let exact = results.iter().filter(|r| r.success).count();
    println!("exact {exact} of {} in {:.0} s ({name})", results.len(), began.elapsed().as_secs_f64());
    ensure!(exact == results.len(), "{} cases not exact", results.len() - exact);
    Ok(())
}
