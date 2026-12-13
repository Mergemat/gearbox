//! What a line is worth. A route is judged in one unit, race time: when the car gets to its goals, or,
//! short of them, when it would get to the next one from where it ends up. Nothing is judged at a line's
//! best moment, and nothing a line does after its last goal is ignored when the route has an exit.

use std::cmp::Ordering;
use std::sync::Arc;

use anyhow::{Result, ensure};
use gearbox_engine::{Controls, Savestate, Session};

use crate::Body;
use crate::aim::{Aim, State, Verdict};
use crate::drive::Driver;
use crate::goal::{Conditions, Goal};
use crate::input::Timeline;
use crate::pose::{Pose, PoseGoal, rotation_distance};
use crate::track::{GoalField, TrackFields};
use crate::tricks::{Detector, Events, Observation};

/// A car slower than this, or moving away, is costed as if it could set off toward the goal at this speed,
/// so the estimate stays finite and still prefers cars already heading there.
const SET_OFF_MS: f64 = 15.0;
/// Speed assumed over the legs between later goals. Within one ranking class those legs are the same for
/// every line, so this only makes the shown estimate sensible; it never decides an order.
const LEG_MS: f64 = 60.0;
const TURN_RAD_S: f64 = 2.0;
const GAIN_MS2: f64 = 5.0;
/// How far past the last goal a line is driven to see how soon it reaches the exit.
pub const EXIT_TICKS: usize = 300;

pub fn distance(a: [f32; 3], b: [f32; 3]) -> f64 {
    (0..3).map(|k| (f64::from(a[k]) - f64::from(b[k])).powi(2)).sum::<f64>().sqrt()
}

fn kmh(body: Body) -> f64 {
    body.local_velocity().iter().map(|v| f64::from(*v).powi(2)).sum::<f64>().sqrt() * 3.6
}

/// What a goal adds to the ranking of lines that reach every goal. Those lines are ranked by the speeds at
/// their `Speed` goals in order, higher first, then by their arrival (at the last goal, or at the exit) less
/// each `Both` goal's km/h times its worth.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Judge {
    /// Nothing beyond the arrival, which its own time is part of.
    Time,
    /// The higher speed there comes before time.
    Speed,
    /// Each km/h there is worth this many ms off the arrival.
    Both { ms_per_kmh: f64 },
}

#[derive(Clone, Debug)]
pub struct Route {
    pub goals: Vec<Goal>,
    /// Per goal, in order; missing entries mean none.
    pub conditions: Vec<Conditions>,
    /// Per goal, in order; missing entries mean `Judge::Time`.
    pub judges: Vec<Judge>,
    /// Where the race goes after the last goal. With one, the arrival counted is the one here, so a fast
    /// crossing that wrecks the car loses to one that carries on.
    pub exit: Option<Goal>,
    pub fields: Option<Arc<TrackFields>>,
}

#[derive(Clone, Debug)]
pub enum Target {
    Route(Route),
    /// One moment: the aim's verdict at `at_ms`, or at its best tick up to then.
    Moment {
        aim: Aim,
        at_ms: i32,
    },
}

#[derive(Clone, Debug, PartialEq)]
pub enum Score {
    Route {
        /// Race ms each goal was reached at, in order.
        times: Vec<i32>,
        total: usize,
        /// Short of the last goal: when the car would reach the next one from where it ended, then the rest.
        /// Infinite when there's no way left (car lost, checkpoint missed).
        eta_ms: f64,
        /// At the last goal reached.
        kmh: f64,
        exit_ms: Option<f64>,
        /// Km/h at each `Judge::Speed` goal, in order: higher first, before `key`.
        faster: Vec<f64>,
        /// The arrival less what the `Judge::Both` goals' speeds are worth: lower is better.
        key: f64,
        /// Ticks of brake or released gas the search could change: fewer wins a tie.
        presses: u32,
    },
    Moment {
        held: bool,
        value: f64,
        tie: f64,
        presses: u32,
    },
}

impl Score {
    pub fn reached(&self) -> bool {
        match self {
            Self::Route { times, total, .. } => times.len() == *total,
            Self::Moment { held, .. } => *held,
        }
    }

    pub fn set_presses(&mut self, n: u32) {
        match self {
            Self::Route { presses, .. } | Self::Moment { presses, .. } => *presses = n,
        }
    }

    pub fn times(&self) -> Option<&[i32]> {
        match self {
            Self::Route { times, .. } => Some(times),
            Self::Moment { .. } => None,
        }
    }

    /// `Greater` when `self` is the better line.
    pub fn quality_cmp(&self, other: &Self) -> Ordering {
        match (self, other) {
            (
                Self::Route { times: a, total, eta_ms: ea, key: ka, faster: fa, presses: pa, .. },
                Self::Route { times: b, eta_ms: eb, key: kb, faster: fb, presses: pb, .. },
            ) => a
                .len()
                .cmp(&b.len())
                .then_with(|| {
                    if a.len() < *total {
                        eb.total_cmp(ea)
                    } else {
                        let speeds = fa.iter().zip(fb).map(|(x, y)| x.total_cmp(y)).find(|o| o.is_ne());
                        speeds
                            .unwrap_or(Ordering::Equal)
                            .then_with(|| kb.total_cmp(ka))
                            .then_with(|| b.last().cmp(&a.last()))
                            .then_with(|| b.cmp(a))
                    }
                })
                .then_with(|| pb.cmp(pa)),
            (
                Self::Moment { held: ha, value: va, tie: ta, presses: pa },
                Self::Moment { held: hb, value: vb, tie: tb, presses: pb },
            ) => ha.cmp(hb).then(va.total_cmp(vb)).then(ta.total_cmp(tb)).then(pb.cmp(pa)),
            _ => Ordering::Equal,
        }
    }
}

/// Which goals of a route a car has reached so far.
#[derive(Clone, Debug, Default)]
pub struct Tracker {
    pub times: Vec<i32>,
    previous: Option<[f32; 3]>,
    kmh: Vec<f64>,
}

impl Tracker {
    pub fn observe(&mut self, route: &Route, n: &Session, body: Body) {
        let previous = self.previous.replace(body.position());
        while let Some(goal) = route.goals.get(self.times.len()) {
            let Some(t) = goal.touched(n, body, previous) else { break };
            if self.times.last().is_some_and(|&last| t < last) {
                break;
            }
            let crossings = n.race().map_or(0, |r| r.checkpoints.len() as u32);
            if route.conditions.get(self.times.len()).is_some_and(|c| !c.met(body, crossings)) {
                break;
            }
            self.times.push(t);
            self.kmh.push(kmh(body));
        }
    }

    pub fn done(&self, route: &Route) -> bool {
        self.times.len() == route.goals.len()
    }
}

impl Route {
    pub fn validate(&self) -> Result<()> {
        ensure!(!self.goals.is_empty(), "add at least one goal");
        for g in self.goals.iter().chain(&self.exit) {
            g.validate()?;
        }
        Ok(())
    }

    /// Goal `i` of the route; one past the last is the exit.
    pub fn judge(&self, i: usize) -> Judge {
        self.judges.get(i).copied().unwrap_or(Judge::Time)
    }

    fn exit_counts(&self) -> bool {
        self.exit.is_some()
    }

    pub fn goal(&self, i: usize) -> Option<&Goal> {
        self.goals.get(i).or(if i == self.goals.len() { self.exit.as_ref() } else { None })
    }

    fn field(&self, i: usize) -> Option<(&GoalField, i32)> {
        let f = self.fields.as_ref()?;
        Some((f.goals.get(i)?.as_ref()?, f.reach))
    }

    pub(crate) fn aim_point(&self, i: usize, p: [f32; 3], look: f32) -> Option<[f32; 3]> {
        let goal = self.goal(i)?;
        Some(self.field(i).and_then(|(f, reach)| f.ahead(p, look, reach)).unwrap_or_else(|| goal.point()))
    }

    fn legs_ms(&self, from: usize) -> f64 {
        let last = self.goals.len() + usize::from(self.exit.is_some());
        (from..last.saturating_sub(1))
            .filter_map(|i| Some(distance(self.goal(i)?.point(), self.goal(i + 1)?.point())))
            .sum::<f64>()
            / LEG_MS
            * 1000.0
    }

    /// When the car, in this state, would reach goal `i` (one past the last: the exit), then the rest.
    pub fn eta(&self, i: usize, n: &Session, body: Body) -> f64 {
        let now = f64::from(n.race_ms());
        let Some(goal) = self.goal(i) else { return now };
        let (p, v) = (body.position(), body.local_velocity());
        let gap = goal.gap(body);
        let (way, closing) = match self.field(i) {
            // The way along the track is never shorter than the straight gap; the field's cells are coarse.
            Some((f, reach)) => {
                (f.distance_within(p, reach).map_or(gap, |d| d.max(gap)), f.closing(p, v, reach))
            }
            None => (gap, None),
        };
        let closing = closing.unwrap_or_else(|| {
            let to = goal.point();
            let d = distance(p, to).max(1e-6);
            (0..3).map(|k| f64::from(v[k]) * (f64::from(to[k]) - f64::from(p[k])) / d).sum()
        });
        let mut secs = way / closing.max(SET_OFF_MS);
        if let Goal::Pose { target } = goal {
            secs = secs.max(pose_seconds(target, body));
        }
        if let Some(c) = self.conditions.get(i) {
            secs = secs.max(c.seconds_off(body));
        }
        now + 1000.0 * secs + self.legs_ms(i)
    }

    /// The score of a car in this state, without looking past the last goal.
    pub fn rank(&self, t: &Tracker, n: &Session, body: Body) -> Score {
        let total = self.goals.len();
        if !t.done(self) {
            return Score::Route {
                times: t.times.clone(),
                total,
                eta_ms: self.eta(t.times.len(), n, body),
                kmh: kmh(body),
                exit_ms: None,
                faster: Vec::new(),
                key: 0.0,
                presses: 0,
            };
        }
        let last = f64::from(*t.times.last().unwrap_or(&0));
        let (mut faster, mut worth) = (Vec::new(), 0.0);
        for (i, v) in t.kmh.iter().enumerate() {
            match self.judge(i) {
                Judge::Time => {}
                Judge::Speed => faster.push(*v),
                Judge::Both { ms_per_kmh } => worth += ms_per_kmh * v,
            }
        }
        let kmh = t.kmh.last().copied().unwrap_or(0.0);
        Score::Route {
            times: t.times.clone(),
            total,
            eta_ms: last,
            kmh,
            exit_ms: None,
            faster,
            key: last - worth,
            presses: 0,
        }
    }

    fn lost(&self, t: &Tracker) -> Score {
        Score::Route {
            times: t.times.clone(),
            total: self.goals.len(),
            eta_ms: f64::INFINITY,
            kmh: 0.0,
            exit_ms: None,
            faster: Vec::new(),
            key: f64::INFINITY,
            presses: 0,
        }
    }
}

fn pose_seconds(target: &PoseGoal, body: Body) -> f64 {
    let at = Pose::from_body(body);
    let turn = (rotation_distance(target.pose.rotation, at.rotation) - f64::from(target.angle_tolerance))
        .max(0.0)
        / TURN_RAD_S;
    let speed = target.velocity_tolerance.map_or(0.0, |tol| {
        let norm = |x: [f32; 3]| x.iter().map(|c| f64::from(*c).powi(2)).sum::<f64>().sqrt();
        ((norm(at.velocity) - norm(target.pose.velocity)).abs() - norm(tol)).max(0.0) / GAIN_MS2
    });
    turn.max(speed)
}

/// Ticks of a line, as tick indices: where its trail starts, where its edits end, and how far it's judged.
#[derive(Clone, Copy, Debug)]
pub struct Span {
    pub from: usize,
    pub end: usize,
    pub until: usize,
}

/// How often a judged line saves where it is, so a line that only differs later picks up from there
/// instead of replaying everything before.
pub const MARK_EVERY: usize = 25;

/// What judging carries from tick to tick.
#[derive(Clone)]
enum Carry {
    Route(Tracker),
    Exit { tracker: Tracker, look: f32, driven: f64 },
    Moment { detector: Detector, best: Option<Verdict>, last: Option<(Verdict, Body)> },
}

/// A judged line's state before tick `k`.
pub struct Mark {
    pub k: usize,
    state: Savestate,
    carry: Carry,
    trail: usize,
}

impl Mark {
    pub fn state(&self) -> &Savestate {
        &self.state
    }

    pub fn tracker(&self) -> Option<&Tracker> {
        match &self.carry {
            Carry::Route(t) | Carry::Exit { tracker: t, .. } => Some(t),
            Carry::Moment { .. } => None,
        }
    }
}

impl std::fmt::Debug for Mark {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Mark({})", self.k)
    }
}

/// Where a line picks up from: a parent's marks up to the one to resume at, and the parent's trail.
pub type Resume<'a> = (&'a [Arc<Mark>], &'a [[f32; 3]]);

#[derive(Clone, Debug)]
pub struct Judged {
    pub score: Score,
    /// The line, padded to cover how far it was judged.
    pub controls: Vec<Controls>,
    /// One position per tick from `Span::from`.
    pub trail: Vec<[f32; 3]>,
    pub events: Events,
    pub end: Body,
    pub marks: Vec<Arc<Mark>>,
}

enum Stop {
    Ran,
    Reached(usize),
    Lost,
}

/// Steps `n` from tick `from` to `to` on what `next` presses, observing the route, until every goal is
/// reached or the car is lost. With `marks`, saves marks before ticks under `marks.1` (the edits' end).
fn walk(
    n: &mut Session,
    route: &Route,
    t: &mut Tracker,
    trail: &mut Vec<[f32; 3]>,
    trail_from: usize,
    (from, to): (usize, usize),
    next: &mut dyn FnMut(usize, Body, &Tracker) -> Controls,
    mut marks: Option<(&mut Vec<Arc<Mark>>, usize)>,
) -> Stop {
    for k in from..to {
        if let Some((m, end)) = marks.as_mut()
            && k < *end
        {
            mark(m, n, k, trail_from, || Carry::Route(t.clone()), trail.len());
        }
        let Some(state) = n.try_body() else { return Stop::Lost };
        n.step(next(k, Body::from(state), t));
        let Some(state) = n.try_body() else { return Stop::Lost };
        let body = Body::from(state);
        if !body.0.iter().all(|v| v.is_finite()) {
            return Stop::Lost;
        }
        if k + 1 > trail_from {
            trail.push(body.position());
        }
        t.observe(route, n, body);
        if t.done(route) {
            return Stop::Reached(k + 1);
        }
    }
    Stop::Ran
}

fn mark(
    marks: &mut Vec<Arc<Mark>>,
    n: &Session,
    k: usize,
    from: usize,
    carry: impl FnOnce() -> Carry,
    trail: usize,
) {
    if k >= from && (k - from).is_multiple_of(MARK_EVERY) && marks.last().is_none_or(|m| m.k < k) {
        marks.push(Arc::new(Mark { k, state: n.save(), carry: carry(), trail }));
    }
}

/// Judges `line` from the session's current state, or from the last of `resume`'s marks when given: the
/// line must match the parent they came from before that mark.
pub fn judge(
    n: &mut Session,
    line: &Timeline,
    target: &Target,
    span: Span,
    look: f32,
    resume: Option<Resume>,
) -> Result<Judged> {
    if let Some(m) = resume.and_then(|r| r.0.last()) {
        n.restore(&m.state);
    }
    judge_ready(n, line.clone(), target, span, look, resume, None)
}

/// An optional driver writes inputs as the judge consumes them. The original input
/// is available for enforcing fixed channels and locked ticks.
pub(crate) type Drive<'a> = dyn FnMut(usize, Body, usize, Controls) -> Controls + 'a;

struct Inputs<'a> {
    controls: Vec<Controls>,
    drive: Option<&'a mut Drive<'a>>,
    end: usize,
}

impl Inputs<'_> {
    fn next(&mut self, k: usize, body: Body, goal: usize) -> Controls {
        if k < self.end
            && let Some(drive) = &mut self.drive
        {
            self.controls[k] = drive(k, body, goal, self.controls[k]);
        }
        self.controls.get(k).copied().unwrap_or_else(|| self.controls.last().copied().unwrap_or_default())
    }

    // A whole-line move still writes the rest of its range after an early crossing.
    fn finish(&mut self, n: &mut Session, from: usize, goal: usize) {
        if self.drive.is_none() {
            return;
        }
        for k in from..self.end {
            let Some(b) = n.try_body() else { break };
            n.step(self.next(k, Body::from(b), goal));
        }
    }
}

/// The caller has already forked the session at the resume mark, if any.
pub(crate) fn judge_ready<'a>(
    n: &mut Session,
    line: Timeline,
    target: &Target,
    span: Span,
    look: f32,
    resume: Option<Resume>,
    drive: Option<&'a mut Drive<'a>>,
) -> Result<Judged> {
    let k0 = line.tick(n.race_ms())?;
    ensure!(k0 <= span.end && span.end <= span.until, "the span must lie ahead of the start state");
    let at = match target {
        Target::Moment { at_ms, .. } => line.tick(*at_ms)?,
        Target::Route(_) => span.until,
    };
    let inputs = Inputs { controls: line.controls, drive, end: span.end };
    let mut j = match target {
        Target::Moment { aim, .. } => moment(n, inputs, aim, k0, at, span, resume),
        Target::Route(route) => route_judge(n, inputs, route, span, k0, look, resume),
    }?;
    // Hold the last input, including any change the driver made on that tick.
    if j.controls.len() < span.until + EXIT_TICKS {
        let last = j.controls.last().copied().unwrap_or_default();
        j.controls.resize(span.until + EXIT_TICKS, last);
    }
    Ok(j)
}

fn moment(
    n: &mut Session,
    mut inputs: Inputs,
    aim: &Aim,
    k0: usize,
    at: usize,
    span: Span,
    resume: Option<Resume>,
) -> Result<Judged> {
    let (mut detector, mut best, mut last, mut trail, mut marks) = match resume {
        Some((ms, parent_trail)) => {
            let m = ms.last().expect("a resume names its mark");
            let Carry::Moment { detector, best, last } = m.carry.clone() else {
                unreachable!("a moment's mark")
            };
            (detector, best, last, parent_trail[..m.trail].to_vec(), ms.to_vec())
        }
        None => (Detector::default(), None, None, Vec::new(), Vec::new()),
    };
    let lost = Score::Moment { held: false, value: f64::NEG_INFINITY, tie: f64::NEG_INFINITY, presses: 0 };
    for k in k0..at {
        let carry = || Carry::Moment { detector: detector.clone(), best, last };
        mark(&mut marks, n, k, span.from, carry, trail.len());
        let control = if inputs.drive.is_some()
            && let Some(body) = n.try_body()
        {
            inputs.next(k, Body::from(body), 0)
        } else {
            inputs.controls[k]
        };
        n.step(control);
        let Some(state) = n.try_body() else {
            return Ok(Judged {
                score: lost,
                controls: inputs.controls,
                trail,
                events: detector.events,
                end: Body([0.0; 22]),
                marks,
            });
        };
        let body = Body::from(state);
        if k + 1 > span.from {
            trail.push(body.position());
        }
        let observation = Observation::read(n, body);
        detector.observe(observation);
        let v = aim.judge(&State { body, observation, events: &detector.events });
        if best.is_none_or(|b| v.cmp(&b).is_gt()) {
            best = Some(v);
        }
        last = Some((v, body));
    }
    let end = last.map_or_else(|| Body::from(n.body()), |l| l.1);
    let v = match aim.judged {
        crate::aim::Judged::Best => best,
        crate::aim::Judged::End => last.map(|l| l.0),
    };
    let score = v.map_or(lost, |v| Score::Moment { held: v.held, value: v.value, tie: v.tie, presses: 0 });
    inputs.finish(n, at, 0);
    Ok(Judged { score, controls: inputs.controls, trail, events: detector.events, end, marks })
}

fn route_judge(
    n: &mut Session,
    mut inputs: Inputs,
    route: &Route,
    span: Span,
    k0: usize,
    look: f32,
    resume: Option<Resume>,
) -> Result<Judged> {
    let (mut t, mut trail, mut marks) = match resume {
        Some((ms, parent_trail)) => {
            let m = ms.last().expect("a resume names its mark");
            let t = m.tracker().expect("a route's mark").clone();
            (t, parent_trail[..m.trail].to_vec(), ms.to_vec())
        }
        None => {
            let mut t = Tracker::default();
            t.observe(route, n, Body::from(n.body()));
            (t, Vec::new(), Vec::new())
        }
    };
    let mut own = |k: usize, body: Body, t: &Tracker| inputs.next(k, body, t.times.len());
    let stop = if t.done(route) {
        Stop::Reached(k0)
    } else {
        walk(
            n,
            route,
            &mut t,
            &mut trail,
            span.from,
            (k0, span.until),
            &mut own,
            Some((&mut marks, span.end)),
        )
    };
    let end = n.try_body().map_or(Body([0.0; 22]), Body::from);
    let mut score = after(route, &t, n, &stop);
    if let (Stop::Reached(k), true) = (&stop, route.exit_counts()) {
        let exit_ms = exit(n, route, &mut inputs, *k, look, &t, &mut marks, trail.len());
        if let Score::Route { exit_ms: e, key, eta_ms: last, .. } = &mut score {
            (*e, *key) = (Some(exit_ms), *key - *last + exit_ms);
        }
    } else if let Stop::Reached(k) = stop {
        inputs.finish(n, k, t.times.len());
    }
    Ok(Judged { score, controls: inputs.controls, trail, events: Events::default(), end, marks })
}

fn after(route: &Route, t: &Tracker, n: &Session, stop: &Stop) -> Score {
    match stop {
        Stop::Lost => route.lost(t),
        _ => route.rank(t, n, n.try_body().map_or(Body([0.0; 22]), Body::from)),
    }
}

/// On a late edit the crossing state still matches. The driver's continuation
/// depends only on that state, the route and the look distance. The line's own
/// continuation always uses its new inputs.
fn exit(
    n: &mut Session,
    route: &Route,
    inputs: &mut Inputs,
    k: usize,
    look: f32,
    t: &Tracker,
    marks: &mut Vec<Arc<Mark>>,
    trail: usize,
) -> f64 {
    let goal = route.exit.as_ref().expect("checked by the caller");
    let i = route.goals.len();
    let run = |n: &mut Session, next: &mut dyn FnMut(usize, Body) -> Controls| -> (f64, usize) {
        let mut previous = n.try_body().map(|b| Body::from(b).position());
        for j in k..k + EXIT_TICKS {
            let Some(state) = n.try_body() else { return (f64::INFINITY, j) };
            n.step(next(j, Body::from(state)));
            let Some(state) = n.try_body() else { return (f64::INFINITY, j + 1) };
            let body = Body::from(state);
            if let Some(t) = goal.touched(n, body, previous) {
                return (f64::from(t), j + 1);
            }
            previous = Some(body.position());
        }
        (n.try_body().map_or(f64::INFINITY, |b| route.eta(i, n, Body::from(b))), k + EXIT_TICKS)
    };
    let cached = marks.last().and_then(|m| match &m.carry {
        Carry::Exit { look: old, driven, .. } if m.k == k && *old == look => Some((m.clone(), *driven)),
        _ => None,
    });
    let (crossing, driven) = cached.unwrap_or_else(|| {
        let state = n.save();
        let mut driver = Driver::toward(route, look);
        let (driven, _) = run(n, &mut |_, body| driver.controls(body, i));
        n.restore(&state);
        let carry = Carry::Exit { tracker: t.clone(), look, driven };
        let crossing = Arc::new(Mark { k, state, carry, trail });
        if k < inputs.end {
            if marks.last().is_some_and(|m| m.k == k) {
                marks.pop();
            }
            marks.push(crossing.clone());
        }
        (crossing, driven)
    });
    let (own, end) = run(n, &mut |j, body| inputs.next(j, body, i));
    inputs.finish(n, end, i);
    n.restore(&crossing.state);
    own.min(driven)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn route(times: &[i32], total: usize, eta: f64, key: f64) -> Score {
        Score::Route {
            times: times.to_vec(),
            total,
            eta_ms: eta,
            kmh: 0.0,
            exit_ms: None,
            faster: Vec::new(),
            key,
            presses: 0,
        }
    }

    #[test]
    fn reaching_more_goals_wins_then_the_sooner_estimate_then_the_key() {
        let near_miss = route(&[1000], 2, 2100.0, 0.0);
        let far_miss = route(&[1000], 2, 2600.0, 0.0);
        let reached_slow = route(&[1000, 4000], 2, 4000.0, 4000.0);
        let reached_fast = route(&[1200, 3000], 2, 3000.0, 3000.0);
        assert!(near_miss.quality_cmp(&far_miss).is_gt());
        assert!(reached_slow.quality_cmp(&near_miss).is_gt());
        assert!(reached_fast.quality_cmp(&reached_slow).is_gt());
        let lost = route(&[1000], 2, f64::INFINITY, f64::INFINITY);
        assert!(far_miss.quality_cmp(&lost).is_gt());
    }

    #[test]
    fn a_tie_goes_to_the_line_with_fewer_presses_but_never_beats_time() {
        let with = |key: f64, presses: u32| {
            let mut s = route(&[1000, key as i32], 2, key, key);
            s.set_presses(presses);
            s
        };
        assert!(with(3000.0, 2).quality_cmp(&with(3000.0, 5)).is_gt());
        assert!(with(2990.0, 9).quality_cmp(&with(3000.0, 0)).is_gt());
    }

    #[test]
    fn a_faster_goal_anywhere_in_the_route_comes_before_the_arrival() {
        let with = |faster: Vec<f64>, key: f64| match route(&[1000, 3000], 2, 3000.0, key) {
            Score::Route { times, total, eta_ms, kmh, exit_ms, .. } => {
                Score::Route { times, total, eta_ms, kmh, exit_ms, faster, key, presses: 0 }
            }
            s => s,
        };
        let quick_but_slow_through_the_first = with(vec![180.0], 2900.0);
        let late_but_fast_through_it = with(vec![200.0], 3400.0);
        assert!(late_but_fast_through_it.quality_cmp(&quick_but_slow_through_the_first).is_gt());
        assert!(with(vec![200.0], 3300.0).quality_cmp(&late_but_fast_through_it).is_gt());
    }
}
