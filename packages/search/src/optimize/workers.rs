use super::schedule::Schedule;
use super::{Constraints, Line, Problem, Progress, Search, Tried, attempt};
use crate::target::Target;
use anyhow::{Result, anyhow};
use rand::{SeedableRng, rngs::StdRng};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, mpsc};
use std::time::{Duration, Instant};

pub const MAX_THREADS: usize = 64;

pub fn default_threads() -> usize {
    std::thread::available_parallelism().map_or(4, |n| n.get().saturating_sub(1)).clamp(1, MAX_THREADS)
}

const REPORT: Duration = Duration::from_millis(50);

struct Snapshot {
    pool: Vec<Line>,
    schedule: Schedule,
}

pub fn optimize(
    p: &Problem,
    threads: usize,
    seed: u64,
    report: impl FnMut(&Progress) -> bool,
) -> Result<Vec<Line>> {
    optimize_with_limit(p, threads, seed, None, report)
}

pub fn optimize_with_limit(
    p: &Problem,
    threads: usize,
    seed: u64,
    limit: Option<usize>,
    mut report: impl FnMut(&Progress) -> bool,
) -> Result<Vec<Line>> {
    let mut search = Search::new(p)?;
    if limit == Some(0) {
        return Ok(search.pool);
    }
    let initial = search.pool[0].score.clone();
    let issued = AtomicUsize::new(0);
    let looks = AtomicUsize::new(0);
    let fresh = (matches!(p.target, Target::Route(_))
        && p.placement.is_none()
        && p.constraints == Constraints::default())
    .then_some(&looks);
    let snapshot = Mutex::new(Arc::new(Snapshot {
        pool: search.pool.clone(),
        schedule: search.scheduler.schedule(fresh),
    }));
    let stop = AtomicBool::new(false);
    let threads = threads.clamp(1, MAX_THREADS).min(limit.unwrap_or(MAX_THREADS));
    let (tx, rx) = mpsc::sync_channel::<Tried>(threads * 2);
    std::thread::scope(|scope| -> Result<Vec<Line>> {
        let workers: Vec<_> = (0..threads)
            .map(|w| {
                let (tx, snapshot, stop, issued) = (tx.clone(), &snapshot, &stop, &issued);
                scope.spawn(move || {
                    let mut rng = StdRng::seed_from_u64(
                        seed.wrapping_add((w as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15)),
                    );
                    while !stop.load(Ordering::Relaxed) {
                        if limit.is_some_and(|max| issued.fetch_add(1, Ordering::Relaxed) >= max) {
                            break;
                        }
                        let snap = snapshot.lock().unwrap().clone();
                        let tried = attempt(p, &snap.pool, &snap.schedule, fresh, &mut rng, stop);
                        if tx.send(tried).is_err() {
                            break;
                        }
                    }
                })
            })
            .collect();
        drop(tx);
        let outcome = (|| -> Result<Vec<Line>> {
            let (mut latest, mut reported) = (Vec::new(), Instant::now());
            loop {
                let mut changed = false;
                let next = match rx.recv_timeout(REPORT.saturating_sub(reported.elapsed())) {
                    Ok(t) => Some(t),
                    Err(mpsc::RecvTimeoutError::Timeout) => None,
                    Err(mpsc::RecvTimeoutError::Disconnected) => {
                        return Err(anyhow!("the search workers stopped"));
                    }
                };
                for tried in next.into_iter().chain(rx.try_iter().take(threads * 2)) {
                    changed |= search.record(p, tried, Some(&mut latest))?;
                }
                let done = limit == Some(search.tries);
                let due = done || reported.elapsed() >= REPORT;
                if changed || due {
                    let schedule = search.scheduler.schedule(fresh);
                    let share = schedule.share;
                    if !done {
                        let updated = Arc::new(Snapshot { pool: search.pool.clone(), schedule });
                        *snapshot.lock().unwrap() = updated;
                    }
                    if due {
                        reported = Instant::now();
                        let moves = search.scheduler.report(share);
                        let go = report(&Progress {
                            initial: &initial,
                            tries: search.tries,
                            lines: &search.pool,
                            latest: &latest,
                            moves,
                        });
                        latest.clear();
                        if done || !go {
                            return Ok(search.pool);
                        }
                    }
                }
            }
        })();
        stop.store(true, Ordering::Relaxed);
        drop(rx);
        for w in workers {
            w.join().map_err(|p| {
                let why = p
                    .downcast_ref::<&str>()
                    .map(|s| s.to_string())
                    .or_else(|| p.downcast_ref::<String>().cloned());
                anyhow!("a search worker panicked: {}", why.unwrap_or_default())
            })?;
        }
        outcome
    })
}
