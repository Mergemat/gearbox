use super::schedule::Schedule;
use super::{Constraints, Line, Problem, Progress, Search, Tried, attempt};
use crate::target::Target;
use anyhow::{Result, anyhow};
use rand::{SeedableRng, rngs::StdRng};
use std::sync::atomic::{AtomicBool, AtomicU8, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, OnceLock, mpsc};
use std::time::{Duration, Instant};

pub const MAX_THREADS: usize = 64;

pub fn default_threads() -> usize {
    std::thread::available_parallelism().map_or(4, |n| n.get().saturating_sub(1)).clamp(1, MAX_THREADS)
}

const REPORT: Duration = Duration::from_millis(50);

// For a given parent, a re-drive at the same tick and look distance or
// removing the same press always produces the same proposal. Workers share
// these bits until that parent leaves the pool.
#[derive(Default)]
pub(super) struct TriedEdits(OnceLock<Vec<AtomicU8>>);

impl TriedEdits {
    pub fn claim(&self, len: usize, offset: usize, bit: usize) -> bool {
        let ticks = self.0.get_or_init(|| (0..len).map(|_| AtomicU8::new(0)).collect());
        let mask = 1 << bit;
        ticks[offset].fetch_or(mask, Ordering::Relaxed) & mask == 0
    }
}

struct Snapshot {
    tried: Vec<Arc<TriedEdits>>,
    pool: Vec<Line>,
    schedule: Schedule,
}

impl Snapshot {
    fn update(&self, pool: &[Line], schedule: Schedule) -> Self {
        let tried = pool
            .iter()
            .map(|line| {
                self.pool
                    .iter()
                    .position(|old| old.id == line.id)
                    .map(|i| self.tried[i].clone())
                    .unwrap_or_default()
            })
            .collect();
        Self { pool: pool.to_vec(), tried, schedule }
    }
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
        tried: vec![Arc::default()],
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
                        let tried =
                            attempt(p, &snap.pool, &snap.schedule, fresh, Some(&snap.tried), &mut rng, stop);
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
                        let old = snapshot.lock().unwrap().clone();
                        let updated = Arc::new(old.update(&search.pool, schedule));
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn concurrent_workers_claim_each_edit_once() {
        let edits = TriedEdits::default();
        std::thread::scope(|scope| {
            let workers: Vec<_> = (0..8).map(|_| scope.spawn(|| edits.claim(6, 3, 4))).collect();
            assert_eq!(workers.into_iter().map(|w| w.join().unwrap()).filter(|&won| won).count(), 1);
        });
        assert!(edits.claim(6, 3, 5));
        assert!(edits.claim(6, 4, 4));
        assert!(!edits.claim(6, 3, 4));
    }
}
