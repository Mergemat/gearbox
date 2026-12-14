mod moment;
mod replay;
mod route;
mod score;

use std::sync::Arc;

use anyhow::{Context, Result, ensure};
use gearbox_engine::{Controls, Savestate, Session};

use crate::Body;
use crate::aim::Aim;
use crate::input::Timeline;
use crate::tricks::Events;
use moment::Moment;

pub use crate::body::distance;
pub use route::{Judge, Route, Tracker};
pub use score::Score;

pub const EXIT_TICKS: usize = 300;

#[derive(Clone, Debug)]
pub enum Target {
    Route(Route),
    Moment { aim: Aim, at_ms: i32 },
}

impl Target {
    pub fn validate(&self) -> Result<()> {
        match self {
            Self::Route(r) => r.validate(),
            Self::Moment { aim, .. } => aim.validate(),
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Span {
    pub from: usize,
    pub end: usize,
    pub until: usize,
}

impl Span {
    pub(crate) fn validate(self, t0: i32) -> Result<()> {
        ensure!(
            self.from <= self.end && self.end <= self.until,
            "the edit range must end before Drive until"
        );
        let max_tick = (i64::from(i32::MAX) - i64::from(t0)) / 10;
        ensure!(
            self.until.checked_add(EXIT_TICKS).is_some_and(|ticks| ticks <= max_tick as usize),
            "the judging span exceeds race time"
        );
        Ok(())
    }
}

pub const MARK_EVERY: usize = 25;

#[derive(Clone)]
enum Carry {
    Route(Tracker),
    Exit { tracker: Tracker, look: f32, driven: f64 },
    Moment(Moment),
}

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
            Carry::Moment(_) => None,
        }
    }
}

impl std::fmt::Debug for Mark {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Mark({})", self.k)
    }
}

pub type Resume<'a> = (&'a [Arc<Mark>], &'a [[f32; 3]]);

#[derive(Clone, Debug)]
pub struct Judged {
    /// Exclusive end of the inputs needed for this result, including any exit run.
    pub scored_until: usize,
    pub score: Score,
    pub controls: Vec<Controls>,
    pub trail: Vec<[f32; 3]>,
    pub events: Events,
    pub end: Body,
    pub marks: Vec<Arc<Mark>>,
}

#[derive(Default)]
struct History {
    trail: Vec<[f32; 3]>,
    marks: Vec<Arc<Mark>>,
}

impl History {
    fn resume(resume: Option<Resume>, k: usize) -> Result<Self> {
        let Some((marks, trail)) = resume else { return Ok(Self::default()) };
        let mark = marks.last().context("cannot resume without a mark")?;
        ensure!(mark.k == k, "resume mark is on a different timeline");
        let trail = trail.get(..mark.trail).context("resume trail ends before the mark")?;
        Ok(Self { trail: trail.to_vec(), marks: marks.to_vec() })
    }

    fn mark(&mut self, n: &Session, k: usize, span: Span, carry: impl FnOnce() -> Carry) {
        if k >= span.from
            && (k - span.from).is_multiple_of(MARK_EVERY)
            && self.marks.last().is_none_or(|m| m.k < k)
        {
            self.marks.push(Arc::new(Mark { k, state: n.save(), carry: carry(), trail: self.trail.len() }));
        }
    }

    fn finish(self, inputs: Inputs, score: Score, events: Events, end: Body, scored_until: usize) -> Judged {
        Judged {
            scored_until,
            score,
            controls: inputs.controls,
            trail: self.trail,
            events,
            end,
            marks: self.marks,
        }
    }
}

pub fn judge(
    n: &mut Session,
    line: &Timeline,
    target: &Target,
    span: Span,
    look: f32,
    resume: Option<Resume>,
) -> Result<Judged> {
    target.validate()?;
    span.validate(line.t0)?;
    ensure!(look.is_finite() && look >= 0.0, "invalid look distance");
    if let Some(m) = resume.and_then(|r| r.0.last()) {
        n.restore(&m.state);
    }
    judge_ready(n, line.clone(), target, span, look, resume, None)
}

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

    ensure!(k0 <= span.end, "the span must lie ahead of the start state");
    ensure!(n.try_body().is_some(), "cannot judge a line without a car");
    ensure!(drive.is_none() || line.controls.len() >= span.end, "the line must cover the edit range");
    let history = History::resume(resume, k0)?;
    let mut j = match target {
        Target::Moment { aim, at_ms } => {
            let at = line.tick(*at_ms)?;
            ensure!(k0 <= at, "the moment precedes the start state");
            let inputs = Inputs { controls: line.controls, drive, end: span.end };
            moment::judge(n, inputs, aim, k0..at, span, history)?
        }
        Target::Route(route) => {
            let inputs = Inputs { controls: line.controls, drive, end: span.end };
            replay::judge(n, inputs, route, span, k0, look, history)?
        }
    };
    pad_controls(&mut j.controls, span.until);
    Ok(j)
}

pub(crate) fn pad_controls(controls: &mut Vec<Controls>, until: usize) {
    if controls.len() < until + EXIT_TICKS {
        let last = controls.last().copied().unwrap_or_default();
        controls.resize(until + EXIT_TICKS, last);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::aim::Condition;
    use crate::goal::{Conditions, Goal};

    #[test]
    fn invalid_targets_fail_before_driving() {
        let mut route = Route {
            goals: vec![Goal::Point { point: [0.0; 3], radius: 1.0 }],
            conditions: vec![],
            judges: vec![],
            exit: None,
            fields: None,
        };
        route.validate().unwrap();
        route.judges = vec![Judge::Time, Judge::Speed];
        assert!(route.validate().is_err());
        route.judges = vec![Judge::Both { ms_per_kmh: f64::NAN }];
        assert!(route.validate().is_err());
        route.judges.clear();
        route.conditions.push(Conditions { pitch: Some([30.0, 10.0]), ..Default::default() });
        assert!(route.validate().is_err());
        let mut aim = Aim::fastest();
        aim.conditions.push(Condition::Inside { min: [1.0; 3], max: [0.0; 3] });
        assert!(Target::Moment { aim, at_ms: 50 }.validate().is_err());
    }

    #[test]
    fn invalid_ranges_and_empty_resumes_are_errors() {
        let valid = Span { from: 1, end: 2, until: 3 };
        valid.validate(0).unwrap();
        for span in [Span { from: 3, ..valid }, Span { end: 4, ..valid }, Span { until: usize::MAX, ..valid }]
        {
            assert!(span.validate(0).is_err());
        }
        assert!(History::resume(Some((&[], &[])), 0).is_err());
    }
}
