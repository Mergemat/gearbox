use crate::Body;
use crate::{gate::Gate, pose::PoseGoal};
use anyhow::{Result, ensure};
use gearbox_engine::Session;
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "kebab-case")]
pub enum Goal {
    Point {
        point: [f32; 3],
        radius: f32,
    },
    Box {
        trigger: TriggerBox,
    },
    Pose {
        target: PoseGoal,
    },
    /// Crossing number `ordinal` of the race, through this gate or one of `also`.
    Gate {
        ordinal: usize,
        gate: Gate,
        #[serde(default)]
        also: Vec<u32>,
    },
}

pub const CAR_HALF: [f32; 3] = [1.0, 0.6, 2.15];

impl Goal {
    pub fn validate(&self) -> Result<()> {
        match self {
            Self::Point { point, radius } => ensure!(
                point.iter().all(|v| v.is_finite()) && radius.is_finite() && *radius >= 0.0,
                "invalid point goal"
            ),
            Self::Pose { target } => target.validate()?,
            Self::Box { trigger } => trigger.validate()?,
            Self::Gate { ordinal, gate, .. } => {
                ensure!(*ordinal > 0, "waypoint ordinals start at 1");
                gate.validate()?;
            }
        }
        Ok(())
    }

    pub fn point(&self) -> [f32; 3] {
        match self {
            Self::Point { point, .. } => *point,
            Self::Box { trigger } => trigger.center,
            Self::Pose { target } => target.pose.position,
            Self::Gate { gate, .. } => {
                gate.boxes.first().map_or([0.0; 3], |b| std::array::from_fn(|k| (b.min[k] + b.max[k]) * 0.5))
            }
        }
    }

    /// Straight-line metres from the car to the goal's region: a lower bound on the way there.
    pub fn gap(&self, body: Body) -> f64 {
        let p = body.position();
        match self {
            Self::Point { point, radius } => (crate::body::distance(p, *point) - f64::from(*radius)).max(0.0),
            Self::Box { trigger } => trigger.car_distance(body),
            Self::Pose { target } => (0..3)
                .map(|k| {
                    let off =
                        f64::from((p[k] - target.pose.position[k]).abs() - target.position_tolerance[k]);
                    off.max(0.0).powi(2)
                })
                .sum::<f64>()
                .sqrt(),
            Self::Gate { gate, .. } => gate.distance(p),
        }
    }

    /// The race time this goal counts at, if the car touches it on the tick that just ran.
    /// `previous` is the car's position a tick earlier, so a fast car can't skip a thin box.
    pub fn touched(&self, n: &Session, body: Body, previous: Option<[f32; 3]>) -> Option<i32> {
        let now = n.race_ms();
        match self {
            Self::Point { point, radius } => {
                (crate::body::distance(body.position(), *point) <= f64::from(*radius)).then_some(now)
            }
            Self::Pose { target } => target.contains(crate::pose::Pose::from_body(body)).then_some(now),
            Self::Box { trigger } => (trigger.touches_car(body)
                || previous.is_some_and(|a| trigger.segment_hits(a, body.position())))
            .then_some(now),
            Self::Gate { ordinal, gate, also } => {
                let t = n.race()?.checkpoints.get(ordinal.checked_sub(1)?).copied()? as i32;
                // Only the tick that crossed it: the car's state then is what conditions judge.
                let fresh = t > now - 10;
                let through =
                    n.crossing_waypoint(*ordinal).is_some_and(|w| w == gate.waypoint || also.contains(&w));
                (fresh && through).then_some(t)
            }
        }
    }
}

/// Requirements on the car at the tick it reaches a goal. A goal only counts when they all hold.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Conditions {
    #[serde(default)]
    pub min_speed: Option<f32>,
    #[serde(default)]
    pub pitch: Option<[f32; 2]>,
    #[serde(default)]
    pub slide: Option<[f32; 2]>,
    #[serde(default)]
    pub min_crossings: Option<u32>,
}

/// How fast a car can plausibly gain speed and turn, to put unmet conditions in seconds.
const GAIN_MS2: f64 = 5.0;
const TURN_DEG_S: f64 = 90.0;

impl Conditions {
    pub fn validate(&self) -> Result<()> {
        ensure!(self.min_speed.is_none_or(|v| v.is_finite() && v >= 0.0), "invalid minimum speed");
        for (name, range) in [("pitch", self.pitch), ("slide", self.slide)] {
            if let Some([lo, hi]) = range {
                ensure!(lo.is_finite() && hi.is_finite() && lo <= hi, "invalid {name} range");
            }
        }
        Ok(())
    }

    pub fn is_empty(&self) -> bool {
        *self == Self::default()
    }

    /// Whether they all hold on the tick the car reaches the goal, `crossings` being the race's count then.
    pub fn met(&self, body: Body, crossings: u32) -> bool {
        self.min_crossings.is_none_or(|c| crossings >= c) && self.seconds_off(body) == 0.0
    }

    /// Seconds the car would need to get the speed and angles they ask for. The crossing count isn't
    /// among them: it only says whether the goal counts when touched.
    pub fn seconds_off(&self, body: Body) -> f64 {
        let v = body.local_velocity().map(f64::from);
        let speed = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        let r = body.0.map(f64::from);
        let fwd = [r[2], r[5], r[8]];
        let outside = |x: f64, [lo, hi]: [f32; 2]| (f64::from(lo) - x).max(x - f64::from(hi)).max(0.0);
        let mut secs: f64 = 0.0;
        if let Some(m) = self.min_speed {
            secs = secs.max((f64::from(m) - speed).max(0.0) / GAIN_MS2);
        }
        if let Some(range) = self.pitch {
            secs = secs.max(outside(fwd[1].clamp(-1.0, 1.0).asin().to_degrees(), range) / TURN_DEG_S);
        }
        if let Some(range) = self.slide {
            let angle = if speed < 1e-3 {
                0.0
            } else {
                ((fwd[0] * v[0] + fwd[1] * v[1] + fwd[2] * v[2]) / speed).clamp(-1.0, 1.0).acos().to_degrees()
            };
            secs = secs.max(outside(angle, range) / TURN_DEG_S);
        }
        secs
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TriggerBox {
    pub center: [f32; 3],
    pub half: [f32; 3],
    pub rotation: [f32; 4],
}

impl TriggerBox {
    pub fn validate(&self) -> Result<()> {
        ensure!(
            self.center.iter().chain(&self.rotation).all(|v| v.is_finite())
                && self.half.iter().all(|h| h.is_finite() && *h > 0.0),
            "invalid box goal"
        );
        let n: f32 = self.rotation.iter().map(|v| v * v).sum();
        ensure!((n - 1.0).abs() < 1e-3, "box goal rotation must be a unit quaternion");
        Ok(())
    }

    fn local(&self, p: [f32; 3]) -> [f64; 3] {
        self.local_dir([0, 1, 2].map(|k| f64::from(p[k]) - f64::from(self.center[k])))
    }

    fn local_dir(&self, v: [f64; 3]) -> [f64; 3] {
        let [x, y, z, w] = self.rotation.map(f64::from);
        let u = [-x, -y, -z];
        let cross = |a: [f64; 3], b: [f64; 3]| {
            [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
        };
        let t = cross(u, v).map(|c| 2.0 * c);
        let ut = cross(u, t);
        [0, 1, 2].map(|k| v[k] + w * t[k] + ut[k])
    }

    fn car_box(&self, body: Body) -> ([f64; 3], [[f64; 3]; 3]) {
        let r = body.rotation().map(f64::from);
        let c = self.local(body.position());
        let axes =
            [0, 1, 2].map(|k| self.local_dir([r[k], r[3 + k], r[6 + k]]).map(|v| v * f64::from(CAR_HALF[k])));
        (c, axes)
    }

    pub fn touches_car(&self, body: Body) -> bool {
        let (c, a) = self.car_box(body);
        let h = self.half.map(f64::from);
        let dot = |x: [f64; 3], y: [f64; 3]| x[0] * y[0] + x[1] * y[1] + x[2] * y[2];
        let cross = |x: [f64; 3], y: [f64; 3]| {
            [x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0]]
        };
        let unit = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let separates = |n: [f64; 3]| {
            if dot(n, n) < 1e-12 {
                return false;
            }
            let rb: f64 = (0..3).map(|k| h[k] * n[k].abs()).sum();
            let rc: f64 = a.iter().map(|ax| dot(*ax, n).abs()).sum();
            dot(c, n).abs() > rb + rc
        };
        let mut axes: Vec<[f64; 3]> = unit.to_vec();
        axes.extend(a);
        for u in unit {
            for v in a {
                axes.push(cross(u, v));
            }
        }
        !axes.into_iter().any(separates)
    }

    pub fn car_distance(&self, body: Body) -> f64 {
        if self.touches_car(body) {
            return 0.0;
        }
        let (c, a) = self.car_box(body);
        let h = self.half.map(f64::from);
        let d = |p: [f64; 3]| (0..3).map(|k| (p[k].abs() - h[k]).max(0.0).powi(2)).sum::<f64>().sqrt();
        let mut best = d(c);
        for s in 0..8 {
            let sign = |k: usize| if s >> k & 1 == 0 { -1.0 } else { 1.0 };
            let p = [0, 1, 2].map(|i| c[i] + sign(0) * a[0][i] + sign(1) * a[1][i] + sign(2) * a[2][i]);
            best = best.min(d(p));
        }
        best
    }

    pub fn contains(&self, p: [f32; 3]) -> bool {
        let l = self.local(p);
        (0..3).all(|k| l[k].abs() <= f64::from(self.half[k]))
    }

    pub fn distance(&self, p: [f32; 3]) -> f64 {
        let l = self.local(p);
        (0..3).map(|k| (l[k].abs() - f64::from(self.half[k])).max(0.0).powi(2)).sum::<f64>().sqrt()
    }

    pub fn segment_hits(&self, a: [f32; 3], b: [f32; 3]) -> bool {
        let (la, lb) = (self.local(a), self.local(b));
        let (mut t0, mut t1) = (0.0f64, 1.0f64);
        for k in 0..3 {
            let h = f64::from(self.half[k]);
            let d = lb[k] - la[k];
            if d.abs() < 1e-12 {
                if la[k].abs() > h {
                    return false;
                }
                continue;
            }
            let (mut e0, mut e1) = ((-h - la[k]) / d, (h - la[k]) / d);
            if e0 > e1 {
                std::mem::swap(&mut e0, &mut e1);
            }
            t0 = t0.max(e0);
            t1 = t1.min(e1);
            if t0 > t1 {
                return false;
            }
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::{Conditions, TriggerBox};
    use crate::Body;

    fn car(fwd: [f32; 3], v: [f32; 3]) -> Body {
        let mut b = [0.0f32; 22];
        b[..9].copy_from_slice(&[1.0, 0.0, 0.0, 0.0, fwd[2], fwd[1], 0.0, -fwd[1], fwd[2]]);
        b[16..19].copy_from_slice(&v);
        Body(b)
    }

    #[test]
    fn a_box_counts_any_part_of_the_car_touching_it() {
        let slab =
            TriggerBox { center: [0.0, 0.0, 0.0], half: [15.0, 0.3, 15.0], rotation: [0.0, 0.0, 0.0, 1.0] };
        let mut b = car([0.0, -1.0, 0.0], [0.0; 3]);
        b.0[10] = 2.0;
        assert!(!slab.contains(b.position()));
        assert!(slab.touches_car(b));
        assert_eq!(slab.car_distance(b), 0.0);
        b.0[10] = 3.45;
        assert!(!slab.touches_car(b));
        assert!((slab.car_distance(b) - 1.0).abs() < 0.01);
    }

    #[test]
    fn conditions_say_how_long_the_car_needs_to_meet_them() {
        let h = std::f32::consts::FRAC_1_SQRT_2;
        let b = car([0.0, -h, h], [0.0, 0.0, 80.0]);
        assert_eq!(Conditions { min_speed: Some(70.0), ..Default::default() }.seconds_off(b), 0.0);
        let faster = Conditions { min_speed: Some(90.0), ..Default::default() };
        assert!((faster.seconds_off(b) - 2.0).abs() < 1e-3);
        let steeper = Conditions { pitch: Some([-90.0, -60.0]), ..Default::default() };
        assert!((steeper.seconds_off(b) - 15.0 / 90.0).abs() < 1e-3);
        // A gate goal needs the crossing count its own crossing brings, so before it the car is two short
        // of three: that says nothing about how long the way there takes, only whether it counts.
        let third = Conditions { min_crossings: Some(3), ..Default::default() };
        assert_eq!(third.seconds_off(b), 0.0);
        assert!(!third.met(b, 2) && third.met(b, 3));
        assert!(!faster.met(b, 3));
    }

    fn turned() -> TriggerBox {
        let h = std::f32::consts::FRAC_1_SQRT_2;
        TriggerBox { center: [10.0, 0.0, 0.0], half: [2.0, 1.0, 0.5], rotation: [0.0, h, 0.0, h] }
    }

    #[test]
    fn rotation_moves_the_long_side() {
        let b = turned();
        assert!(b.contains([10.0, 0.0, 1.9]));
        assert!(!b.contains([11.9, 0.0, 0.0]));
        assert!((b.distance([10.0, 0.0, 5.0]) - 3.0).abs() < 1e-5);
    }

    #[test]
    fn a_fast_car_cannot_skip_a_thin_box() {
        let b = turned();
        assert!(!b.contains([8.0, 0.0, 0.0]) && !b.contains([12.0, 0.0, 0.0]));
        assert!(b.segment_hits([8.0, 0.0, 0.0], [12.0, 0.0, 0.0]));
        assert!(!b.segment_hits([8.0, 3.0, 0.0], [12.0, 3.0, 0.0]));
    }
}
