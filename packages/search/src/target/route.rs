use std::sync::Arc;

use super::Score;
use crate::Body;
use crate::body::distance;
use crate::goal::{Conditions, Goal};
use crate::pose::{Pose, PoseGoal, rotation_distance};
use crate::track::{GoalField, TrackFields};
use anyhow::{Context, Result, ensure};
use gearbox_engine::Session;

const SET_OFF_MS: f64 = 15.0;
const LEG_MS: f64 = 60.0;
const TURN_RAD_S: f64 = 2.0;
const GAIN_MS2: f64 = 5.0;
fn kmh(body: Body) -> f64 {
    body.local_velocity().iter().map(|v| f64::from(*v).powi(2)).sum::<f64>().sqrt() * 3.6
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Judge {
    Time,
    Speed,
    Both { ms_per_kmh: f64 },
}

#[derive(Clone, Debug)]
pub struct Route {
    pub goals: Vec<Goal>,
    pub conditions: Vec<Conditions>,
    pub judges: Vec<Judge>,
    pub exit: Option<Goal>,
    pub fields: Option<Arc<TrackFields>>,
}

#[derive(Clone, Debug)]
struct Crossing {
    ms: i32,
    kmh: f64,
}

#[derive(Clone, Debug, Default)]
pub struct Tracker {
    crossings: Vec<Crossing>,
    previous: Option<[f32; 3]>,
}

impl Tracker {
    pub fn times(&self) -> impl ExactSizeIterator<Item = i32> + '_ {
        self.crossings.iter().map(|c| c.ms)
    }

    pub fn observe(&mut self, route: &Route, n: &Session, body: Body) {
        let previous = self.previous.replace(body.position());
        while let Some(goal) = route.goals.get(self.crossings.len()) {
            let Some(t) = goal.touched(n, body, previous) else { break };
            if self.crossings.last().is_some_and(|last| t < last.ms) {
                break;
            }
            let crossings = n.race().map_or(0, |r| r.checkpoints.len() as u32);
            if route.conditions.get(self.crossings.len()).is_some_and(|c| !c.met(body, crossings)) {
                break;
            }

            self.crossings.push(Crossing { ms: t, kmh: kmh(body) });
        }
    }

    pub fn done(&self, route: &Route) -> bool {
        self.crossings.len() == route.goals.len()
    }
}

impl Route {
    pub fn validate(&self) -> Result<()> {
        ensure!(!self.goals.is_empty(), "add at least one goal");

        ensure!(self.conditions.len() <= self.goals.len(), "more conditions than goals");
        ensure!(self.judges.len() <= self.goals.len(), "more judges than goals");
        for (i, g) in self.goals.iter().enumerate() {
            g.validate().with_context(|| format!("goal {}", i + 1))?;
            if let Some(c) = self.conditions.get(i) {
                c.validate().with_context(|| format!("conditions for goal {}", i + 1))?;
            }
            if let Judge::Both { ms_per_kmh } = self.judge(i) {
                ensure!(ms_per_kmh.is_finite(), "invalid speed weight for goal {}", i + 1);
            }
        }
        if let Some(exit) = &self.exit {
            exit.validate().context("exit goal")?;
        }
        Ok(())
    }

    pub fn judge(&self, i: usize) -> Judge {
        self.judges.get(i).copied().unwrap_or(Judge::Time)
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

    pub fn eta(&self, i: usize, n: &Session, body: Body) -> f64 {
        let now = f64::from(n.race_ms());
        let Some(goal) = self.goal(i) else { return now };
        let (p, v) = (body.position(), body.local_velocity());
        let gap = goal.gap(body);
        let (way, closing) = match self.field(i) {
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

    pub fn rank(&self, t: &Tracker, n: &Session, body: Body) -> Score {
        let total = self.goals.len();
        if !t.done(self) {
            return Score::Route {
                times: t.times().collect(),
                total,
                eta_ms: self.eta(t.crossings.len(), n, body),
                kmh: kmh(body),
                exit_ms: None,
                faster: Vec::new(),
                key: 0.0,
                presses: 0,
            };
        }

        let last = t.crossings.last().map_or(0.0, |c| f64::from(c.ms));
        let (mut faster, mut worth) = (Vec::new(), 0.0);
        for (i, crossing) in t.crossings.iter().enumerate() {
            match self.judge(i) {
                Judge::Time => {}
                Judge::Speed => faster.push(crossing.kmh),
                Judge::Both { ms_per_kmh } => worth += ms_per_kmh * crossing.kmh,
            }
        }
        let kmh = t.crossings.last().map_or(0.0, |c| c.kmh);
        Score::Route {
            times: t.times().collect(),
            total,
            eta_ms: last,
            kmh,
            exit_ms: None,
            faster,
            key: last - worth,
            presses: 0,
        }
    }

    pub(super) fn lost(&self, t: &Tracker) -> Score {
        Score::Route {
            times: t.times().collect(),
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
