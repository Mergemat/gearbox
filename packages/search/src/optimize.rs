//! The optimizer. It keeps a few lines that differ (by `DIFFERENT_M` somewhere), and keeps trying moves on
//! them: each move is a different idea of how a line gets better, and the time each one gets follows what it
//! has been finding lately. Your line is where it starts, not a line it must stay near: fresh lines that
//! don't descend from it join the pool. Lines that tie go to the one with fewer presses, so useless brakes and
//! releases don't linger.

use std::ops::Range;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, mpsc};
use std::time::{Duration, Instant};

use anyhow::{Result, anyhow, ensure};
use gearbox_engine::{Controls, Savestate, Session};
use rand::rngs::StdRng;
use rand::{Rng, RngExt, SeedableRng};

use crate::Body;
use crate::drive::Driver;
use crate::input::Timeline;
use crate::pose::{Placement, place};
use crate::target::{Drive, Judged, Mark, Resume, Route, Score, Span, Target, Tracker, judge_ready};
use crate::tricks::Events;

pub const MAX_THREADS: usize = 64;

pub fn default_threads() -> usize {
    std::thread::available_parallelism().map_or(4, |n| n.get().saturating_sub(1)).clamp(1, MAX_THREADS)
}

pub trait Origin: Sync {
    fn native(&self) -> Result<Session>;
}

impl Origin for Session {
    fn native(&self) -> Result<Session> {
        Ok(self.clone())
    }
}

impl Origin for Savestate {
    fn native(&self) -> Result<Session> {
        Ok(self.fork())
    }
}

/// What the search may not change.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Constraints {
    pub fixed: [bool; 3],
    pub digital_steer: bool,
    pub steer_limit: Option<f32>,
    pub locked: Vec<Range<usize>>,
}

impl Constraints {
    pub fn validate(&self) -> Result<()> {
        ensure!(
            self.steer_limit.is_none_or(|l| l.is_finite() && (0.0..=1.0).contains(&l)),
            "steer limit must be in [0, 1]"
        );
        ensure!(self.fixed != [true; 3], "every channel is fixed: nothing can change");
        Ok(())
    }

    /// `proposed` at tick `k`, made to obey the constraints, `original` being what the tick held before.
    pub fn shape(&self, k: usize, proposed: Controls, original: Controls) -> Controls {
        if proposed == original {
            return proposed;
        }
        if self.locked.iter().any(|r| r.contains(&k)) {
            return original;
        }
        let mut c = proposed;
        if self.fixed[0] {
            c.gas = original.gas;
        }
        if self.fixed[1] {
            c.brake = original.brake;
        }
        if self.fixed[2] {
            c.steer = original.steer;
        } else {
            let limit = self.steer_limit.unwrap_or(1.0);
            if self.digital_steer {
                c.steer = if c.steer > 0.5 * limit {
                    limit
                } else if c.steer < -0.5 * limit {
                    -limit
                } else {
                    0.0
                };
            }
            c.steer = c.steer.clamp(-limit, limit);
        }
        c
    }

    pub fn apply(&self, parent: &[Controls], child: &mut [Controls], band: Range<usize>) {
        for k in band {
            let (Some(p), Some(c)) = (parent.get(k), child.get_mut(k)) else { break };
            *c = self.shape(k, *c, *p);
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Move {
    Polish,
    Redrive,
    Rebuild,
    Fresh,
    Clean,
    Car,
}

pub const MOVES: [Move; 6] =
    [Move::Polish, Move::Redrive, Move::Rebuild, Move::Fresh, Move::Clean, Move::Car];

impl Move {
    pub fn label(self) -> &'static str {
        match self {
            Self::Polish => "polish",
            Self::Redrive => "re-drive",
            Self::Rebuild => "rebuild",
            Self::Fresh => "fresh",
            Self::Clean => "clean",
            Self::Car => "car",
        }
    }

    pub fn about(self) -> &'static str {
        match self {
            Self::Polish => {
                "moves a press a few ticks, holds a pedal or steer for a moment, nudges the steer"
            }
            Self::Redrive => "from a tick, drives the rest of the range itself, looking near or far ahead",
            Self::Rebuild => {
                "from a tick, regrows the next seconds press by press, keeping the cars that would get there soonest"
            }
            Self::Fresh => "a whole new line over the range, not built from yours",
            Self::Clean => "takes out one brake press or gas release, which wins whenever it costs nothing",
            Self::Car => "turns the placed car a little and changes its speed",
        }
    }

    fn index(self) -> usize {
        MOVES.iter().position(|m| *m == self).unwrap_or(0)
    }
}

pub struct Problem<'a> {
    /// The state the search starts from: at or before the earliest tick it may change.
    pub origin: &'a dyn Origin,
    pub target: Target,
    pub start: Timeline,
    /// The ticks it may change.
    pub range: Range<usize>,
    /// Lines short of their goals are judged where they are at this tick.
    pub until: usize,
    pub constraints: Constraints,
    /// A placed car the Car move may turn; `None` keeps the car as the origin has it.
    pub placement: Option<Placement>,
}

impl Problem<'_> {
    fn span(&self) -> Span {
        Span { from: self.range.start, end: self.range.end, until: self.until }
    }

    fn allowed(&self, m: Move) -> bool {
        match m {
            Move::Rebuild => matches!(self.target, Target::Route(_)),
            Move::Car => self.placement.is_some(),
            _ => true,
        }
    }

    fn native(&self, placement: Option<&Placement>) -> Result<Session> {
        let mut n = self.origin.native()?;
        if let Some(p) = placement {
            place(&mut n, p)?;
        }
        n.seed = self.start.seed;
        Ok(n)
    }

    /// Judges a line, picking up from `resume` when it matches a judged parent up to there.
    pub fn judge(
        &self,
        controls: Vec<Controls>,
        placement: Option<&Placement>,
        resume: Option<Resume>,
    ) -> Result<Judged> {
        self.evaluate(controls, placement, resume, None)
    }

    fn evaluate<'a>(
        &self,
        controls: Vec<Controls>,
        placement: Option<&Placement>,
        resume: Option<Resume>,
        drive: Option<&'a mut Drive<'a>>,
    ) -> Result<Judged> {
        let mut n = match resume.and_then(|r| r.0.last()) {
            Some(m) => m.state().fork(),
            None => self.native(placement)?,
        };
        let line = Timeline { controls, ..Timeline::blank(self.start.t0) };
        let mut j = judge_ready(&mut n, line, &self.target, self.span(), EXIT_LOOK, resume, drive)?;
        j.score.set_presses(presses(&j.controls[self.range.clone()]));
        Ok(j)
    }
}

/// How far ahead the driver looks when it carries a line on past its last goal to see how soon it reaches
/// the exit.
const EXIT_LOOK: f32 = 15.0;

#[derive(Clone, Debug)]
pub struct Line {
    pub inputs: Timeline,
    pub score: Score,
    pub trail: Vec<[f32; 3]>,
    pub made_by: Option<Move>,
    pub id: usize,
    pub placement: Option<Placement>,
    pub events: Events,
    pub end: Body,
    pub marks: Vec<Arc<Mark>>,
}

impl Line {
    /// Where a child that first differs at tick `k` can pick up: this line's marks up to the last one at or
    /// before `k`, and its trail.
    fn resume(&self, k: usize) -> Option<Resume<'_>> {
        let i = self.marks.iter().rposition(|m| m.k <= k)?;
        Some((&self.marks[..=i], &self.trail))
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct MoveStats {
    pub tries: u32,
    /// Lines it made that joined the pool.
    pub kept: u32,
    /// Lines it made that were the best so far.
    pub best: u32,
    /// Its share of the tries now.
    pub share: f64,
    /// Worker seconds its tries took.
    pub secs: f64,
}

pub struct Progress<'a> {
    /// Score of the starting inputs before any edits.
    pub initial: &'a Score,
    pub tries: usize,
    /// Best first.
    pub lines: &'a [Line],
    /// The trails of the tries since the last report, and whether each joined the pool.
    pub latest: &'a [(Vec<[f32; 3]>, bool)],
    pub moves: [(Move, MoveStats); 6],
}

const POOL: usize = 6;
const DIFFERENT_M: f32 = 4.0;
const SHAPE_POINTS: usize = 16;
const MIN_SHARE: f64 = 0.06;
/// Each try fades the bandit's memory by this much, so a move that stopped paying off loses its time.
const FADE: f64 = 0.995;
const REPORT: Duration = Duration::from_millis(50);

const LOOKS: [f32; 5] = [5.0, 9.0, 15.0, 25.0, 40.0];

struct Schedule {
    share: [f64; 6],
    fresh_beam: f64,
}

struct Snapshot {
    pool: Vec<Line>,
    schedule: Schedule,
}

struct Tried {
    child: Result<Option<(Judged, Option<Placement>)>>,
    made_by: Move,
    secs: f64,
}

struct Search {
    pool: Vec<Line>,
    allowed: [bool; 6],
    gain: [f64; 6],
    spent: [f64; 6],
    stats: [MoveStats; 6],
    tries: usize,
    // Relative frequency of a full beam expansion versus a single rollout.
    beam_weight: f64,
}

impl Search {
    fn new(p: &Problem) -> Result<Self> {
        ensure!(
            p.range.start < p.range.end && p.range.end <= p.until,
            "the range must lie before Drive until"
        );
        ensure!(p.start.controls.len() >= p.range.end, "the line must cover the range");
        p.constraints.validate()?;
        if let Target::Route(r) = &p.target {
            r.validate()?;
        }
        let first = p.judge(p.start.controls.clone(), p.placement.as_ref(), None)?;
        // A rebuild expands every action for every surviving car, then replays the winners.
        // Charge this work up front. Waiting for timing feedback can tie up every worker
        // before even one rebuild has returned.
        let rollout = p.until - p.range.start;
        let ticks = p.range.len().min(REBUILD_TICKS);
        let beam = ticks * (BEAM_ACTIONS + 1) * BEAM_WIDTH;
        Ok(Self {
            pool: vec![line(p, first, None, 0, p.placement.clone())],
            allowed: MOVES.map(|m| p.allowed(m)),
            gain: [0.0; 6],
            spent: [0.0; 6],
            stats: [MoveStats::default(); 6],
            tries: 0,
            beam_weight: rollout as f64 / (rollout as f64 + beam as f64),
        })
    }

    fn schedule(&self, fresh: Option<&AtomicUsize>) -> Schedule {
        let rate: [f64; 6] = std::array::from_fn(|i| {
            if self.allowed[i] { (self.gain[i] + 1.0) / (self.spent[i] + 1.0) } else { 0.0 }
        });
        let total: f64 = rate.iter().sum();
        let n = self.allowed.iter().filter(|a| **a).count() as f64;
        let mut weights =
            rate.map(|r| if r > 0.0 { MIN_SHARE + (1.0 - MIN_SHARE * n) * r / total } else { 0.0 });
        let mut fresh_beam = 0.0;
        if self.allowed[Move::Rebuild.index()] {
            weights[Move::Rebuild.index()] *= self.beam_weight;
            // Fresh has two strategies, starting a beam or driving from the start.
            let exhausted = fresh.is_some_and(|n| n.load(Ordering::Relaxed) >= LOOKS.len());
            let weight = if exhausted { self.beam_weight } else { 1.0 + self.beam_weight };
            weights[Move::Fresh.index()] *= weight * 0.5;
            fresh_beam = self.beam_weight / weight;
        }
        let sum: f64 = weights.iter().sum();
        Schedule { share: weights.map(|w| w / sum), fresh_beam }
    }

    fn record(
        &mut self,
        p: &Problem,
        tried: Tried,
        latest: Option<&mut Vec<(Vec<[f32; 3]>, bool)>>,
    ) -> Result<bool> {
        self.tries += 1;
        let i = tried.made_by.index();
        let stats = &mut self.stats[i];
        stats.tries += 1;
        stats.secs += tried.secs;
        let mut won = 0.0;
        let mut kept = false;
        if let Some((judged, placement)) = tried.child? {
            let best = judged.score.quality_cmp(&self.pool[0].score).is_gt();
            let child = line(p, judged, Some(tried.made_by), self.tries, placement);
            let trail = latest.as_ref().map(|_| child.trail.clone());
            kept = keep(&mut self.pool, child);
            if kept {
                self.pool.sort_by(|a, b| b.score.quality_cmp(&a.score));
                stats.kept += 1;
                won += 1.0;
            }
            if best {
                stats.best += 1;
                won += 2.0;
            }
            if let (Some(latest), Some(trail)) = (latest, trail) {
                latest.push((trail, kept));
            }
        }
        for j in 0..6 {
            self.gain[j] *= FADE;
            self.spent[j] *= FADE;
        }
        self.gain[i] += won;
        self.spent[i] += tried.secs;
        Ok(kept)
    }
}

fn attempt(
    p: &Problem,
    pool: &[Line],
    schedule: &Schedule,
    fresh: Option<&AtomicUsize>,
    rng: &mut StdRng,
    stop: &AtomicBool,
) -> Tried {
    // The pool is sorted best first.
    let parent = rng.random_range(0..pool.len()).min(rng.random_range(0..pool.len()));
    let mut made_by = pick(&schedule.share, rng);
    let beam = made_by == Move::Fresh && schedule.fresh_beam > 0.0 && rng.random_bool(schedule.fresh_beam);
    let mut look = LOOKS[rng.random_range(0..LOOKS.len())];
    if made_by == Move::Fresh
        && !beam
        && let Some(next) = fresh
    {
        if let Some(&unused) = LOOKS.get(next.fetch_add(1, Ordering::Relaxed)) {
            look = unused;
        } else {
            // Another worker took the last full drive since this snapshot.
            made_by = Move::Redrive;
        }
    }
    let began = Instant::now();
    let child = try_move(p, &pool[parent], made_by, rng, look, beam, stop);
    Tried { child, made_by, secs: began.elapsed().as_secs_f64() }
}

/// A sweep already parallelizes over cells. Run each cell inline and stop at its exact
/// budget, without a second worker, a progress queue, or a minimum report interval.
pub(crate) fn search_cell(p: &Problem, seed: u64, tries: usize, stop: &AtomicBool) -> Result<Line> {
    let mut search = Search::new(p)?;
    let mut rng = StdRng::seed_from_u64(seed);
    while search.tries < tries && !stop.load(Ordering::Relaxed) {
        let tried = attempt(p, &search.pool, &search.schedule(None), None, &mut rng, stop);
        search.record(p, tried, None)?;
    }
    Ok(search.pool.swap_remove(0))
}

pub fn optimize(
    p: &Problem,
    threads: usize,
    seed: u64,
    report: impl FnMut(&Progress) -> bool,
) -> Result<Vec<Line>> {
    optimize_with_limit(p, threads, seed, None, report)
}

/// With a try limit, issue at most that many attempts across all workers and
/// report the last result immediately, even inside the normal report interval.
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
    // With a fixed starting car and free inputs, a whole drive ignores the parent.
    // Each look distance therefore produces exactly one such proposal per search.
    let looks = AtomicUsize::new(0);
    let fresh = (matches!(p.target, Target::Route(_))
        && p.placement.is_none()
        && p.constraints == Constraints::default())
    .then_some(&looks);
    let snapshot =
        Mutex::new(Arc::new(Snapshot { pool: search.pool.clone(), schedule: search.schedule(fresh) }));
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
                    let schedule = search.schedule(fresh);
                    let share = schedule.share;
                    if !done {
                        let updated = Arc::new(Snapshot { pool: search.pool.clone(), schedule });
                        *snapshot.lock().unwrap() = updated;
                    }
                    if due {
                        reported = Instant::now();
                        let moves = std::array::from_fn(|i| {
                            (MOVES[i], MoveStats { share: share[i], ..search.stats[i] })
                        });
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

fn line(p: &Problem, j: Judged, made_by: Option<Move>, id: usize, placement: Option<Placement>) -> Line {
    let mut controls = j.controls;
    controls.truncate(p.start.controls.len().max(p.until));
    Line {
        inputs: Timeline { controls, actions: p.start.actions.clone(), t0: p.start.t0, seed: p.start.seed },
        score: j.score,
        trail: j.trail,
        made_by,
        id,
        placement,
        events: j.events,
        end: j.end,
        marks: j.marks,
    }
}

fn pick(share: &[f64; 6], rng: &mut impl Rng) -> Move {
    let mut x = rng.random::<f64>() * share.iter().sum::<f64>();
    for (i, s) in share.iter().enumerate() {
        if x < *s {
            return MOVES[i];
        }
        x -= s;
    }
    MOVES[share.iter().rposition(|s| *s > 0.0).unwrap_or(0)]
}

/// The child of `parent` that move `m` makes, judged; `None` when the move changed nothing.
fn try_move(
    p: &Problem,
    parent: &Line,
    m: Move,
    rng: &mut StdRng,
    look: f32,
    beam: bool,
    stop: &AtomicBool,
) -> Result<Option<(Judged, Option<Placement>)>> {
    let mut c = parent.inputs.controls.clone();
    let mut placement = parent.placement.clone();
    let range = p.range.clone();
    match m {
        Move::Polish => {
            let k = rng.random_range(range.clone());
            polish(&mut c, range, k, rng);
        }
        Move::Redrive => {
            let k = rng.random_range(range);
            return redrive(p, parent, c, k, look);
        }
        Move::Rebuild => {
            let k = rng.random_range(range);
            rebuild(p, parent, &mut c, k, rng, stop)?;
        }
        Move::Fresh => match &p.target {
            Target::Route(_) if beam => rebuild(p, parent, &mut c, range.start, rng, stop)?,
            Target::Route(_) => return redrive(p, parent, c, range.start, look),
            Target::Moment { .. } => scribble(&mut c, range, rng),
        },
        Move::Clean => clean(&mut c, range, rng),
        Move::Car => placement = placement.map(|pl| turn_car(&pl, rng)),
    }
    let same_car = placement.as_ref().map(|x| x.pose) == parent.placement.as_ref().map(|x| x.pose);
    let resume = if same_car {
        let original = &parent.inputs.controls;
        p.constraints.apply(original, &mut c, p.range.clone());
        let Some(first) = p.range.clone().find(|&k| c[k] != original[k]) else { return Ok(None) };
        parent.resume(first)
    } else {
        // Only the car move changes placement, and it leaves all controls alone.
        None
    };
    let judged = p.judge(c, placement.as_ref(), resume)?;
    Ok(Some((judged, placement)))
}

/// A small edit at tick `k`, kept inside `range`.
fn polish(c: &mut [Controls], range: Range<usize>, k: usize, rng: &mut impl Rng) {
    match rng.random_range(0..3) {
        0 => {
            let end = (k + rng.random_range(1..=10)).min(range.end);
            let x = c[k];
            let held = match rng.random_range(0..4) {
                0 => Controls { gas: 1.0 - x.gas.round(), ..x },
                1 => Controls { brake: 1.0 - x.brake.round(), ..x },
                _ => Controls { steer: [-1.0, -0.5, 0.0, 0.5, 1.0][rng.random_range(0..5)], ..x },
            };
            c[k..end].fill(held);
        }
        1 => {
            let channel = rng.random_range(0..3);
            let get = |c: Controls| [c.gas, c.brake, c.steer][channel];
            let (mut chosen, mut seen) = (None, 0);
            for i in (k + 1).max(range.start + 1)..(k + 60).min(range.end) {
                if get(c[i - 1]) != get(c[i]) {
                    seen += 1;
                    if rng.random_range(0..seen) == 0 {
                        chosen = Some(i);
                    }
                }
            }
            let Some(i) = chosen else { return };
            let shift = rng.random_range(1..=10);
            let (span, value) = if rng.random::<bool>() {
                (i..(i + shift).min(range.end), get(c[i - 1]))
            } else {
                (i.saturating_sub(shift).max(range.start)..i, get(c[i]))
            };
            for x in &mut c[span] {
                *[&mut x.gas, &mut x.brake, &mut x.steer][channel] = value;
            }
        }
        _ => {
            let end = (k + rng.random_range(1..=40)).min(range.end);
            let delta = rng.random_range(-0.6..=0.6f32);
            for x in &mut c[k..end] {
                x.steer = (x.steer + delta).clamp(-1.0, 1.0);
            }
        }
    }
}

/// Brake presses and gas releases: ticks of either. Fewer wins a tie, so presses that change nothing go.
pub fn presses(c: &[Controls]) -> u32 {
    c.iter().map(|x| u32::from(x.brake >= 0.5) + u32::from(x.gas < 0.5)).sum()
}

/// Takes out one brake press or gas release in `range`, chosen at random.
fn clean(c: &mut [Controls], range: Range<usize>, rng: &mut impl Rng) {
    let on = |x: &Controls, brake: bool| if brake { x.brake >= 0.5 } else { x.gas < 0.5 };
    let mut spans = Vec::new();
    for brake in [false, true] {
        let mut k = range.start;
        while k < range.end {
            if on(&c[k], brake) {
                let start = k;
                while k < range.end && on(&c[k], brake) {
                    k += 1;
                }
                spans.push((start..k, brake));
            } else {
                k += 1;
            }
        }
    }
    if spans.is_empty() {
        return;
    }
    let (span, brake) = spans.swap_remove(rng.random_range(0..spans.len()));
    for x in &mut c[span] {
        if brake {
            x.brake = 0.0;
        } else {
            x.gas = 1.0;
        }
    }
}

/// A random line of held presses, for a moment that has no route to drive toward.
fn scribble(c: &mut [Controls], range: Range<usize>, rng: &mut impl Rng) {
    let mut k = range.start;
    while k < range.end {
        let end = (k + rng.random_range(5..=30)).min(range.end);
        let steer = if rng.random_bool(0.5) { rng.random_range(-1.0..=1.0) } else { 0.0 };
        let gas = if rng.random_bool(0.85) { 1.0 } else { 0.0 };
        let brake = if rng.random_bool(0.15) { 1.0 } else { 0.0 };
        c[k..end].fill(Controls { gas, brake, steer });
        k = end;
    }
}

/// Reach the fork tick on the unchanged parent, starting from its nearest mark.
fn reach(p: &Problem, route: &Route, parent: &Line, k: usize) -> Result<Option<(Session, Tracker)>> {
    let (mut n, mut t) = match parent.resume(k).and_then(|r| r.0.last()) {
        Some(m) => (m.state().fork(), m.tracker().cloned().unwrap_or_default()),
        None => {
            let n = p.native(parent.placement.as_ref())?;
            let mut t = Tracker::default();
            if let Some(b) = n.try_body() {
                t.observe(route, &n, Body::from(b));
            }
            (n, t)
        }
    };
    for j in p.start.tick(n.race_ms())?..k {
        if t.done(route) {
            return Ok(None);
        }
        n.step(parent.inputs.controls[j]);
        let Some(b) = n.try_body() else { return Ok(None) };
        t.observe(route, &n, Body::from(b));
    }
    Ok(Some((n, t)))
}

/// From tick `k` to the end of the range, the driver takes over.
fn redrive(
    p: &Problem,
    parent: &Line,
    c: Vec<Controls>,
    k: usize,
    look: f32,
) -> Result<Option<(Judged, Option<Placement>)>> {
    let mut driver = match &p.target {
        Target::Route(r) => Driver::toward(r, look),
        Target::Moment { .. } => {
            let mut d = Driver::along(&parent.trail, look);
            d.near = k.saturating_sub(p.range.start).min(parent.trail.len().saturating_sub(1));
            d
        }
    };
    let mut drive = |j: usize, body: Body, goal: usize, original: Controls| {
        if j < k { original } else { p.constraints.shape(j, driver.controls(body, goal), original) }
    };
    let judged = p.evaluate(c, parent.placement.as_ref(), parent.resume(k), Some(&mut drive))?;
    if judged.controls[k..p.range.end] == parent.inputs.controls[k..p.range.end] {
        return Ok(None);
    }
    Ok(Some((judged, parent.placement.clone())))
}

const BEAM_ACTIONS: usize = 11;
const BEAM_WIDTH: usize = 12;
const BEAM_CHUNK: usize = 10;
/// How far one rebuild regrows; past it the line keeps its old inputs.
const REBUILD_TICKS: usize = 400;

/// From tick `k`, regrows the line chunk by chunk: every kept car tries each press for a chunk, and the
/// `BEAM_WIDTH` cars that would get to the goals soonest, no two alike, go on.
fn rebuild(
    p: &Problem,
    parent: &Line,
    c: &mut [Controls],
    k: usize,
    rng: &mut impl Rng,
    stop: &AtomicBool,
) -> Result<()> {
    let Target::Route(route) = &p.target else { unreachable!("only routes allow rebuild") };
    let Some((mut n, t)) = reach(p, route, parent, k)? else { return Ok(()) };
    if t.done(route) {
        return Ok(());
    }
    let end = (k + REBUILD_TICKS).min(p.range.end);
    let jitter = rng.random_range(-0.25..=0.25f32);
    let steers = [-1.0, -0.5, 0.0, 0.5, 1.0].map(|s: f32| (s + jitter).clamp(-1.0, 1.0));
    let mut actions: Vec<Controls> =
        steers.iter().map(|&steer| Controls { gas: 1.0, brake: 0.0, steer }).collect();
    actions.extend(steers.iter().map(|&steer| Controls { gas: 0.0, brake: 1.0, steer }));
    actions.push(Controls::default());
    debug_assert_eq!(actions.len(), BEAM_ACTIONS);
    struct Node {
        state: Savestate,
        t: Tracker,
        line: Vec<Controls>,
    }
    let mut beam = vec![Node { state: n.save(), t, line: Vec::new() }];
    let mut j = k;
    let mut finished: Option<(Score, Vec<Controls>)> = None;
    while j < end && !beam.is_empty() && finished.is_none() {
        let len = BEAM_CHUNK.min(end - j);
        let mut kids: Vec<(Score, usize, usize, Key)> = Vec::new();
        for (si, node) in beam.iter().enumerate() {
            if stop.load(Ordering::Relaxed) {
                return Ok(());
            }
            for (ai, a) in actions.iter().enumerate() {
                n.restore(&node.state);
                let Some((t, body, steps)) = step_chunk(&mut n, route, &node.t, *a, len) else { continue };
                let score = route.rank(&t, &n, body);
                if t.done(route) {
                    if finished.as_ref().is_none_or(|f| score.quality_cmp(&f.0).is_gt()) {
                        let mut line = node.line.clone();
                        line.extend(std::iter::repeat_n(*a, steps));
                        finished = Some((score, line));
                    }
                    continue;
                }
                kids.push((score, si, ai, key(body)));
            }
        }
        if finished.is_some() {
            break;
        }
        kids.sort_by(|a, b| b.0.quality_cmp(&a.0).then((a.1, a.2).cmp(&(b.1, b.2))));
        let mut seen = std::collections::HashSet::new();
        let kept: Vec<_> = kids.into_iter().filter(|kid| seen.insert(kid.3)).take(BEAM_WIDTH).collect();
        let mut next = Vec::with_capacity(kept.len());
        for (_, si, ai, _) in kept {
            let node = &beam[si];
            n.restore(&node.state);
            let Some((t, _, _)) = step_chunk(&mut n, route, &node.t, actions[ai], len) else { continue };
            let mut line = node.line.clone();
            line.extend(std::iter::repeat_n(actions[ai], len));
            next.push(Node { state: n.save(), t, line });
        }
        beam = next;
        j += len;
    }
    let line = finished.map(|f| f.1).or_else(|| beam.into_iter().next().map(|b| b.line)).unwrap_or_default();
    c[k..k + line.len()].copy_from_slice(&line);
    Ok(())
}

fn step_chunk(
    n: &mut Session,
    route: &Route,
    t: &Tracker,
    a: Controls,
    len: usize,
) -> Option<(Tracker, Body, usize)> {
    let mut t = t.clone();
    for s in 0..len {
        n.step(a);
        let body = Body::from(n.try_body()?);
        if !body.0.iter().all(|v| v.is_finite()) {
            return None;
        }
        t.observe(route, n, body);
        if t.done(route) {
            return Some((t, body, s + 1));
        }
    }
    let body = Body::from(n.try_body()?);
    Some((t, body, len))
}

type Key = ([i32; 3], i32, i32);

/// Cars this alike are one car to the rebuild: 2 m, 15° of heading, 5 km/h.
fn key(b: Body) -> Key {
    let v = b.local_velocity();
    let speed = f64::from(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt() * 3.6;
    let r = b.rotation();
    let heading = f64::from(r[2]).atan2(f64::from(r[8])).to_degrees();
    (
        b.position().map(|x| (x / 2.0).floor() as i32),
        (heading / 15.0).floor() as i32,
        (speed / 5.0).floor() as i32,
    )
}

fn turn_car(p: &Placement, rng: &mut impl Rng) -> Placement {
    let mut angle =
        |max: f32| if rng.random_bool(0.5) { rng.random_range(-max..=max).to_radians() } else { 0.0 };
    let (yaw, pitch, roll) = (angle(25.0), angle(15.0), angle(15.0));
    let speed = rng.random_range(0.8..=1.2f32);
    crate::pose::turned(p, yaw, pitch, roll, speed)
}

/// Whether `child` joined the pool. A child near a pooled line (by `DIFFERENT_M`) only replaces it when
/// better; a different one takes a free place or the worst line's.
fn keep(pool: &mut Vec<Line>, child: Line) -> bool {
    if pool.len() == POOL && !child.score.quality_cmp(&pool[POOL - 1].score).is_gt() {
        return false;
    }
    let mut nearest = None;
    let mut limit = DIFFERENT_M;
    for (i, line) in pool.iter().enumerate() {
        let d = difference_below(&child.trail, &line.trail, limit);
        if d < limit {
            nearest = Some(i);
            limit = d;
            if d == 0.0 {
                break;
            }
        }
    }
    if let Some(near) = nearest {
        if child.score.quality_cmp(&pool[near].score).is_gt() {
            pool[near] = child;
            return true;
        }
        return false;
    }
    if pool.len() < POOL {
        pool.push(child);
        return true;
    }
    // Preserve the first-worst tie break. The initial check already ruled out a loss.
    let worst = (0..pool.len()).min_by(|&a, &b| pool[a].score.quality_cmp(&pool[b].score)).unwrap();
    pool[worst] = child;
    true
}

/// How far apart two trails get: the farthest any sampled point of one is from the other.
pub fn difference(a: &[[f32; 3]], b: &[[f32; 3]]) -> f32 {
    difference_below(a, b, f32::INFINITY)
}

/// Only distances strictly below the current nearest neighbour can change the pool.
/// Visit the ends first, since children usually share a prefix with their parents.
fn difference_below(a: &[[f32; 3]], b: &[[f32; 3]], limit: f32) -> f32 {
    if a.is_empty() || b.is_empty() {
        return f32::INFINITY;
    }
    let mut far = 0.0f32;
    for (from, to) in [(a, b), (b, a)] {
        for sample in (0..SHAPE_POINTS).rev() {
            let i = sample * (from.len() - 1) / (SHAPE_POINTS - 1);
            let p = from[i];
            let squared = |q: &[f32; 3]| (0..3).map(|k| (p[k] - q[k]).powi(2)).sum::<f32>();
            // A matching tick already within the current maximum cannot raise it.
            if to.get(i).is_some_and(|q| squared(q).sqrt() <= far) {
                continue;
            }
            let nearest = to.iter().map(squared).fold(f32::INFINITY, f32::min).sqrt();
            far = far.max(nearest);
            if far >= limit {
                return limit;
            }
        }
    }
    far
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bounded_trail_comparison_matches_exhaustive_sampling() {
        let mut rng = StdRng::seed_from_u64(73);
        for len in [1, 9, 16, 17, 154, 434] {
            let a: Vec<_> = (0..len).map(|i| [i as f32, 0.0, 0.0]).collect();
            let mut b = a.clone();
            for _ in 0..20 {
                let i = rng.random_range(0..len);
                b[i][1] = rng.random_range(-8.0..8.0);
                b.push([len as f32, 0.0, 0.0]);
                let mut expected = 0.0_f32;
                for (from, to) in [(&a, &b), (&b, &a)] {
                    for j in 0..SHAPE_POINTS {
                        let p = from[j * (from.len() - 1) / (SHAPE_POINTS - 1)];
                        let d = to
                            .iter()
                            .map(|q| (0..3).map(|k| (p[k] - q[k]).powi(2)).sum::<f32>())
                            .fold(f32::INFINITY, f32::min)
                            .sqrt();
                        expected = expected.max(d);
                    }
                }
                assert_eq!(difference(&a, &b), expected);
                for limit in [0.1, DIFFERENT_M, expected] {
                    assert_eq!(difference_below(&a, &b, limit), expected.min(limit));
                }
            }
        }
        assert!(difference(&[], &[]).is_infinite());
    }

    #[test]
    #[ignore = "local packs and TMX 54999; run under nice"]
    fn generated_inputs_replay_exactly_before_and_after_the_last_goal() {
        use crate::goal::Goal;
        let data = std::path::PathBuf::from(std::env::var_os("GBX_TEST_DATA").unwrap());
        let packs = gearbox_packs::install::Game::locate(None).unwrap().packs;
        let mut n =
            crate::session::open(&packs, &data.join("tmx/kacky/54999_uberbug.Map.Gbx"), None).unwrap();
        while n.race_ms() < 0 {
            n.step(Controls::default());
        }
        let origin = n.save();
        let c = Controls { gas: 1.0, steer: 0.12, brake: 0.0 };
        for _ in 0..110 {
            n.step(c);
        }
        let goal = Goal::Point { point: Body::from(n.body()).position(), radius: 0.2 };
        let exit = Goal::Point { point: [780.0, 30.0, 900.0], radius: 3.0 };
        let route = Route {
            goals: vec![goal],
            conditions: Vec::new(),
            judges: Vec::new(),
            exit: Some(exit),
            fields: None,
        };
        let mut start = Timeline::blank(0);
        start.seed = n.seed;
        start.controls = vec![c; 220];
        let mut p = Problem {
            origin: &origin,
            target: Target::Route(route),
            start,
            range: 0..220,
            until: 220,
            constraints: Constraints {
                fixed: [true, false, false],
                locked: vec![128..140],
                digital_steer: true,
                ..Default::default()
            },
            placement: None,
        };
        for moment in [false, true] {
            if moment {
                p.target = Target::Moment { aim: crate::aim::Aim::fastest(), at_ms: 2200 };
            }
            let parent = Search::new(&p).unwrap().pool.remove(0);
            if !moment {
                assert!(parent.score.reached());
                assert_eq!(parent.marks.last().unwrap().tracker().unwrap().times.len(), 1);
            }
            if moment {
                for (threads, limit) in [(1, 1), (4, 2), (3, 17)] {
                    let mut count = 0;
                    optimize_with_limit(&p, threads, 1, Some(limit), |progress| {
                        assert_eq!(progress.initial, &parent.score);
                        assert!(progress.tries <= limit);
                        count = progress.tries;
                        true
                    })
                    .unwrap();
                    assert_eq!(count, limit);
                }
            }
            for k in [0, 68, 122, 173] {
                let (generated, _) =
                    redrive(&p, &parent, parent.inputs.controls.clone(), k, 9.0).unwrap().unwrap();
                assert_eq!(&generated.controls[..k], &p.start.controls[..k]);
                assert_eq!(&generated.controls[128..140], &p.start.controls[128..140]);
                assert!(generated.controls[..220].iter().all(|v| v.gas == c.gas));
                let replay = p.judge(generated.controls[..220].to_vec(), None, None).unwrap();
                assert_eq!(generated.score, replay.score);
                assert_eq!(generated.controls, replay.controls);
                assert_eq!(generated.trail, replay.trail);
                assert_eq!(generated.events, replay.events);
                assert_eq!(generated.end.0.map(f32::to_bits), replay.end.0.map(f32::to_bits));
                if !moment && k > 110 {
                    assert!(Arc::ptr_eq(generated.marks.last().unwrap(), parent.marks.last().unwrap()));
                }
            }
        }
    }

    #[test]
    fn lines_differ_by_their_farthest_point_not_by_speed() {
        let straight: Vec<[f32; 3]> = (0..100).map(|i| [0.0, 0.0, i as f32]).collect();
        let faster: Vec<[f32; 3]> = (0..50).map(|i| [0.0, 0.0, 2.0 * i as f32]).collect();
        assert!(difference(&straight, &faster) <= 1.0);
        let bulge: Vec<[f32; 3]> =
            (0..100).map(|i| [if (40..60).contains(&i) { 6.0 } else { 0.0 }, 0.0, i as f32]).collect();
        assert!(difference(&straight, &bulge) >= DIFFERENT_M);
    }

    #[test]
    fn constraints_keep_locked_ticks_and_fixed_channels_and_round_keyboard_steer() {
        let c = |gas: f32, brake: f32, steer: f32| Controls { gas, brake, steer };
        let parent = vec![c(1.0, 0.0, 0.2); 6];
        let mut child = vec![c(0.0, 1.0, -0.3); 6];
        let k = Constraints {
            fixed: [true, false, false],
            digital_steer: true,
            steer_limit: Some(0.6),
            locked: vec![3..5],
        };
        k.apply(&parent, &mut child, 1..6);
        assert_eq!(child[0], c(0.0, 1.0, -0.3), "outside the band");
        assert_eq!(child[1], c(1.0, 1.0, 0.0), "gas kept, steer rounded to the nearest of -0.6, 0, 0.6");
        assert_eq!(child[3], parent[3]);
        assert_eq!(child[4], parent[4]);
    }

    #[test]
    fn cleaning_takes_out_one_whole_press_and_nothing_else() {
        let c = |gas: f32, brake: f32| Controls { gas, brake, steer: 0.3 };
        let line: Vec<Controls> = (0..30)
            .map(|k| {
                c(if (5..8).contains(&k) { 0.0 } else { 1.0 }, if (20..24).contains(&k) { 1.0 } else { 0.0 })
            })
            .collect();
        assert_eq!(presses(&line), 7);
        let mut rng = StdRng::seed_from_u64(3);
        let mut seen = [false; 2];
        for _ in 0..50 {
            let mut x = line.clone();
            clean(&mut x, 0..30, &mut rng);
            match presses(&x) {
                4 => seen[0] = true,
                3 => seen[1] = true,
                n => panic!("{n} presses left"),
            }
            assert!(x.iter().zip(&line).all(|(a, b)| a.steer == b.steer));
        }
        assert_eq!(seen, [true; 2], "both the release and the brake get taken out");
    }

    #[test]
    fn every_allowed_move_keeps_a_share() {
        let mut rng = StdRng::seed_from_u64(1);
        let share = [0.9, 0.02, 0.02, 0.06, 0.0, 0.0];
        let mut n = [0usize; 6];
        for _ in 0..10_000 {
            n[pick(&share, &mut rng).index()] += 1;
        }
        assert!(n[1] > 100 && n[3] > 400, "{n:?}");
        assert_eq!(n[4] + n[5], 0);
    }
}
