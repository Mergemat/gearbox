//! The optimizer. It keeps a few lines that differ (by `DIFFERENT_M` somewhere), and keeps trying moves on
//! them: each move is a different idea of how a line gets better, and the time each one gets follows what it
//! has been finding lately. Your line is where it starts, not a line it must stay near: fresh lines that
//! don't descend from it join the pool. Lines that tie go to the one with fewer presses, so useless brakes and
//! releases don't linger.

use std::ops::Range;
use std::sync::atomic::{AtomicBool, Ordering};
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
use crate::target::{Judged, Mark, Resume, Route, Score, Span, Target, Tracker, judge};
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
        let mut n = self.native(placement)?;
        let pressed = presses(&controls[self.range.clone()]);
        let line = Timeline { controls, ..self.start.clone() };
        let mut j = judge(&mut n, &line, &self.target, self.span(), EXIT_LOOK, resume)?;
        j.score.set_presses(pressed);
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

struct Snapshot {
    pool: Vec<Line>,
    share: [f64; 6],
}

struct Tried {
    child: Result<Option<(Judged, Option<Placement>)>>,
    made_by: Move,
    secs: f64,
}

pub fn optimize(
    p: &Problem,
    threads: usize,
    seed: u64,
    mut report: impl FnMut(&Progress) -> bool,
) -> Result<Vec<Line>> {
    ensure!(p.range.start < p.range.end && p.range.end <= p.until, "the range must lie before Drive until");
    ensure!(p.start.controls.len() >= p.range.end, "the line must cover the range");
    p.constraints.validate()?;
    if let Target::Route(r) = &p.target {
        r.validate()?;
    }
    let first = p.judge(p.start.controls.clone(), p.placement.as_ref(), None)?;
    let mut pool = vec![line(p, first, None, 0, p.placement.clone())];
    let allowed = MOVES.map(|m| p.allowed(m));
    let mut gain = [0.0f64; 6];
    let mut spent = [0.0f64; 6];
    let mut stats = [MoveStats::default(); 6];
    let shares = |gain: &[f64; 6], spent: &[f64; 6]| -> [f64; 6] {
        let rate: [f64; 6] =
            std::array::from_fn(|i| if allowed[i] { (gain[i] + 1.0) / (spent[i] + 1.0) } else { 0.0 });
        let total: f64 = rate.iter().sum();
        let n = allowed.iter().filter(|a| **a).count() as f64;
        std::array::from_fn(|i| {
            if allowed[i] { MIN_SHARE + (1.0 - MIN_SHARE * n) * rate[i] / total } else { 0.0 }
        })
    };
    let snapshot = Mutex::new(Arc::new(Snapshot { pool: pool.clone(), share: shares(&gain, &spent) }));
    let stop = AtomicBool::new(false);
    let (tx, rx) = mpsc::channel::<Tried>();
    let threads = threads.clamp(1, MAX_THREADS);
    std::thread::scope(|scope| -> Result<Vec<Line>> {
        let workers: Vec<_> = (0..threads)
            .map(|w| {
                let (tx, snapshot, stop) = (tx.clone(), &snapshot, &stop);
                scope.spawn(move || {
                    let mut rng = StdRng::seed_from_u64(
                        seed.wrapping_add((w as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15)),
                    );
                    while !stop.load(Ordering::Relaxed) {
                        let snap = snapshot.lock().unwrap().clone();
                        let (a, b) =
                            (rng.random_range(0..snap.pool.len()), rng.random_range(0..snap.pool.len()));
                        let parent =
                            if snap.pool[a].score.quality_cmp(&snap.pool[b].score).is_ge() { a } else { b };
                        let made_by = pick(&snap.share, &mut rng);
                        let began = Instant::now();
                        let child = try_move(p, &snap.pool[parent], made_by, &mut rng);
                        let tried = Tried { child, made_by, secs: began.elapsed().as_secs_f64() };
                        if tx.send(tried).is_err() {
                            break;
                        }
                    }
                })
            })
            .collect();
        drop(tx);
        let outcome = (|| -> Result<Vec<Line>> {
            let (mut tries, mut latest, mut reported) = (0usize, Vec::new(), Instant::now());
            loop {
                let mut changed = false;
                let next = match rx.recv_timeout(REPORT) {
                    Ok(t) => Some(t),
                    Err(mpsc::RecvTimeoutError::Timeout) => None,
                    Err(mpsc::RecvTimeoutError::Disconnected) => {
                        return Err(anyhow!("the search workers stopped"));
                    }
                };
                for tried in next.into_iter().chain(rx.try_iter()) {
                    tries += 1;
                    let i = tried.made_by.index();
                    stats[i].tries += 1;
                    stats[i].secs += tried.secs;
                    let mut won = 0.0;
                    if let Some((judged, placement)) = tried.child? {
                        let best = judged.score.quality_cmp(&pool[0].score).is_gt();
                        let child = line(p, judged, Some(tried.made_by), tries, placement);
                        let trail = child.trail.clone();
                        let kept = keep(&mut pool, child);
                        if kept {
                            stats[i].kept += 1;
                            won += 1.0;
                            changed = true;
                        }
                        if best {
                            stats[i].best += 1;
                            won += 2.0;
                        }
                        latest.push((trail, kept));
                    }
                    for j in 0..6 {
                        (gain[j], spent[j]) = (gain[j] * FADE, spent[j] * FADE);
                    }
                    (gain[i], spent[i]) = (gain[i] + won, spent[i] + tried.secs);
                }
                pool.sort_by(|a, b| b.score.quality_cmp(&a.score));
                let share = shares(&gain, &spent);
                if changed || reported.elapsed() >= REPORT {
                    *snapshot.lock().unwrap() = Arc::new(Snapshot { pool: pool.clone(), share });
                }
                if reported.elapsed() >= REPORT {
                    reported = Instant::now();
                    let moves =
                        std::array::from_fn(|i| (MOVES[i], MoveStats { share: share[i], ..stats[i] }));
                    let go = report(&Progress { tries, lines: &pool, latest: &latest, moves });
                    latest.clear();
                    if !go {
                        return Ok(pool.clone());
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
        inputs: Timeline { controls, ..p.start.clone() },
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
) -> Result<Option<(Judged, Option<Placement>)>> {
    let mut c = parent.inputs.controls.clone();
    let mut placement = parent.placement.clone();
    let look = [5.0, 9.0, 15.0, 25.0, 40.0][rng.random_range(0..5)];
    let range = p.range.clone();
    match m {
        Move::Polish => {
            let k = rng.random_range(range.clone());
            polish(&mut c, range, k, rng);
        }
        Move::Redrive => {
            let k = rng.random_range(range);
            redrive(p, parent, &mut c, k, look)?;
        }
        Move::Rebuild => {
            let k = rng.random_range(range);
            rebuild(p, parent, &mut c, k, rng)?;
        }
        Move::Fresh => match &p.target {
            Target::Route(_) if rng.random_bool(0.5) => rebuild(p, parent, &mut c, range.start, rng)?,
            Target::Route(_) => redrive(p, parent, &mut c, range.start, look)?,
            Target::Moment { .. } => scribble(&mut c, range, rng),
        },
        Move::Clean => clean(&mut c, range, rng),
        Move::Car => placement = placement.map(|pl| turn_car(&pl, rng)),
    }
    p.constraints.apply(&parent.inputs.controls, &mut c, p.range.clone());
    if c == parent.inputs.controls
        && placement.as_ref().map(|x| x.pose) == parent.placement.as_ref().map(|x| x.pose)
    {
        return Ok(None);
    }
    let same_car = placement.as_ref().map(|x| x.pose) == parent.placement.as_ref().map(|x| x.pose);
    let first = c.iter().zip(&parent.inputs.controls).position(|(a, b)| a != b).unwrap_or(c.len());
    let resume = same_car.then(|| parent.resume(first)).flatten();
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

/// Steps from the origin to tick `k` on `c`, tracking the route when there is one.
/// The parent's marks stand in for the ticks before `c` first differs from it.
fn reach(p: &Problem, parent: &Line, c: &[Controls], k: usize) -> Result<Option<(Session, Tracker)>> {
    let mut n = p.native(parent.placement.as_ref())?;
    let route = match &p.target {
        Target::Route(r) => Some(r),
        Target::Moment { .. } => None,
    };
    let first = c.iter().zip(&parent.inputs.controls).position(|(a, b)| a != b).unwrap_or(k);
    let mut t = match parent.resume(k.min(first)).and_then(|r| r.0.last()) {
        Some(m) => {
            n.restore(m.state());
            m.tracker().cloned().unwrap_or_default()
        }
        None => {
            let mut t = Tracker::default();
            if let (Some(r), Some(b)) = (route, n.try_body()) {
                t.observe(r, &n, Body::from(b));
            }
            t
        }
    };
    for j in p.start.tick(n.race_ms())?..k {
        n.step(c[j]);
        let Some(b) = n.try_body() else { return Ok(None) };
        if let Some(r) = route {
            t.observe(r, &n, Body::from(b));
        }
    }
    Ok(Some((n, t)))
}

/// From tick `k` to the end of the range, the driver takes over.
fn redrive(p: &Problem, parent: &Line, c: &mut [Controls], k: usize, look: f32) -> Result<()> {
    let Some((mut n, mut t)) = reach(p, parent, c, k)? else { return Ok(()) };
    let mut driver = match &p.target {
        Target::Route(r) => Driver::toward(r, look),
        Target::Moment { .. } => {
            let mut d = Driver::along(&parent.trail, look);
            d.near = k.saturating_sub(p.range.start).min(parent.trail.len().saturating_sub(1));
            d
        }
    };
    for j in k..p.range.end {
        let Some(b) = n.try_body() else { break };
        c[j] = driver.controls(Body::from(b), t.times.len());
        n.step(c[j]);
        if let (Target::Route(r), Some(b)) = (&p.target, n.try_body()) {
            t.observe(r, &n, Body::from(b));
        }
    }
    Ok(())
}

const BEAM_WIDTH: usize = 12;
const BEAM_CHUNK: usize = 10;
/// How far one rebuild regrows; past it the line keeps its old inputs.
const REBUILD_TICKS: usize = 400;

/// From tick `k`, regrows the line chunk by chunk: every kept car tries each press for a chunk, and the
/// `BEAM_WIDTH` cars that would get to the goals soonest, no two alike, go on.
fn rebuild(p: &Problem, parent: &Line, c: &mut [Controls], k: usize, rng: &mut impl Rng) -> Result<()> {
    let Target::Route(route) = &p.target else { return redrive(p, parent, c, k, 15.0) };
    let Some((mut n, t)) = reach(p, parent, c, k)? else { return Ok(()) };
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
    let (near, d) = pool
        .iter()
        .enumerate()
        .map(|(i, l)| (i, difference(&child.trail, &l.trail)))
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .unwrap_or((0, f32::INFINITY));
    if d < DIFFERENT_M {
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
    let worst = (0..pool.len()).min_by(|&a, &b| pool[a].score.quality_cmp(&pool[b].score)).unwrap_or(0);
    if child.score.quality_cmp(&pool[worst].score).is_gt() {
        pool[worst] = child;
        return true;
    }
    false
}

/// How far apart two trails get: the farthest any sampled point of one is from the other.
pub fn difference(a: &[[f32; 3]], b: &[[f32; 3]]) -> f32 {
    let one_way = |a: &[[f32; 3]], b: &[[f32; 3]]| -> f32 {
        if a.is_empty() || b.is_empty() {
            return f32::INFINITY;
        }
        (0..SHAPE_POINTS)
            .map(|i| {
                let p = a[i * (a.len() - 1) / (SHAPE_POINTS - 1)];
                b.iter()
                    .map(|q| (0..3).map(|k| (p[k] - q[k]).powi(2)).sum::<f32>())
                    .fold(f32::INFINITY, f32::min)
                    .sqrt()
            })
            .fold(0.0, f32::max)
    };
    one_way(a, b).max(one_way(b, a))
}

#[cfg(test)]
mod tests {
    use super::*;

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
