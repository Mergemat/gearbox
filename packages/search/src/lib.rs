//! Thin Rust FFI bridge to the Blood `search` package (`libgearbox.a`).

use std::ops::Range;
use std::path::Path;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use anyhow::Result;
pub use gearbox_engine::Controls;
use gearbox_engine::{BodyState, Savestate, Session};
use gearbox_ffi as ffi;

pub mod input {
    pub use gearbox_run::Run as Timeline;
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Body(pub [f32; 22]);

impl From<BodyState> for Body {
    fn from(b: BodyState) -> Self {
        let r = b.rot.to_array();
        let p = b.pos.to_array();
        let q = b.quat.to_array();
        let v = b.vel.to_array();
        let a = b.ang_vel.to_array();
        Self([
            r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[8],
            p[0], p[1], p[2],
            q[0], q[1], q[2], q[3],
            v[0], v[1], v[2],
            a[0], a[1], a[2],
        ])
    }
}

impl Body {
    pub fn position(self) -> [f32; 3] {
        [self.0[9], self.0[10], self.0[11]]
    }

    pub fn rotation(self) -> [f32; 9] {
        self.0[..9].try_into().unwrap()
    }

    pub fn quat(self) -> [f32; 4] {
        [self.0[12], self.0[13], self.0[14], self.0[15]]
    }

    pub fn local_velocity(self) -> [f32; 3] {
        [self.0[16], self.0[17], self.0[18]]
    }

    pub fn local_angular_velocity(self) -> [f32; 3] {
        [self.0[19], self.0[20], self.0[21]]
    }
}

pub mod session {
    use super::*;
    use crate::input::Timeline;

    pub fn open(packs: &Path, map: &Path, inputs: Option<&Timeline>) -> Result<Session> {
        gearbox_world::open_file(
            map,
            packs,
            gearbox_world::OpenOptions {
                t0: inputs.map_or(-1500, |t| t.t0),
                seed: inputs.and_then(|t| t.seed),
                car: None,
            },
        )
    }

    pub trait Origin: Sync {
        fn native(&self) -> Result<Session>;
        #[doc(hidden)]
        fn ffi_handles(&self) -> (u64, u64);
    }

    impl Origin for Session {
        fn native(&self) -> Result<Session> {
            Ok(self.clone())
        }
        fn ffi_handles(&self) -> (u64, u64) {
            (self.handle(), 0)
        }
    }

    impl Origin for Savestate {
        fn native(&self) -> Result<Session> {
            Ok(self.fork())
        }
        fn ffi_handles(&self) -> (u64, u64) {
            (self.base_session_handle(), self.savestate_handle())
        }
    }

    impl<O: Origin + ?Sized> Origin for &O {
        fn native(&self) -> Result<Session> {
            (**self).native()
        }
        fn ffi_handles(&self) -> (u64, u64) {
            (**self).ffi_handles()
        }
    }
}

pub mod gate {
    use super::*;

    #[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
    pub struct Bounds {
        pub min: [f32; 3],
        pub max: [f32; 3],
    }

    #[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
    pub struct Gate {
        pub waypoint: u32,
        pub kind: u32,
        pub boxes: Vec<Bounds>,
    }

    impl Gate {
        pub fn distance(&self, point: [f32; 3]) -> f64 {
            let mut best = f64::INFINITY;
            for b in &self.boxes {
                let mut sum = 0.0f64;
                for k in 0..3 {
                    let p = f64::from(point[k]);
                    let d = p - p.clamp(f64::from(b.min[k]), f64::from(b.max[k]));
                    sum += d * d;
                }
                let dist = sum.sqrt();
                if dist < best {
                    best = dist;
                }
            }
            best
        }

        pub fn validate(&self) -> Result<()> {
            if self.boxes.is_empty() {
                anyhow::bail!("gate has no bounds");
            }
            for b in &self.boxes {
                for k in 0..3 {
                    if !b.min[k].is_finite() || !b.max[k].is_finite() || b.min[k] > b.max[k] {
                        anyhow::bail!("invalid gate bounds");
                    }
                }
            }
            Ok(())
        }
    }

    pub fn gates(native: &Session) -> Result<Vec<Gate>> {
        ffi::ensure_thread();
        let mut err = 0u64;
        let buf_h = unsafe { ffi::gb_search_gates_bin(native.handle(), &mut err) };
        if buf_h == 0 {
            return Err(ffi::take_err(err, "reading gates"));
        }
        let raw = ffi::take_buf(buf_h);
        let mut r = ffi::BinReader::new(&raw);
        let n = r.u32()? as usize;
        let mut out = Vec::with_capacity(n);
        for _ in 0..n {
            let waypoint = r.u32()?;
            let kind = r.u32()?;
            let nb = r.u32()? as usize;
            let mut boxes = Vec::with_capacity(nb);
            for _ in 0..nb {
                let min = [r.f32()?, r.f32()?, r.f32()?];
                let max = [r.f32()?, r.f32()?, r.f32()?];
                boxes.push(Bounds { min, max });
            }
            out.push(Gate { waypoint, kind, boxes });
        }
        Ok(out)
    }
}

pub mod picking {
    use super::*;

    #[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
    pub struct Hit {
        pub point: [f32; 3],
        pub normal: [f32; 3],
        pub surface: u8,
        pub material: u16,
        pub gameplay: u8,
        pub item: usize,
        pub triangle: u32,
        pub fraction: f32,
    }

    pub fn pick(session: &Session, origin: [f32; 3], direction: [f32; 3]) -> Option<Hit> {
        ffi::ensure_thread();
        let mut out = ffi::GbPickHit::default();
        let hit = unsafe {
            ffi::gb_session_pick_static(
                session.handle(),
                origin[0], origin[1], origin[2],
                direction[0], direction[1], direction[2],
                &mut out,
            )
        };
        hit.then_some(Hit {
            point: out.point,
            normal: out.normal,
            surface: out.surface,
            material: out.material,
            gameplay: out.gameplay,
            item: out.item as usize,
            triangle: out.triangle,
            fraction: out.fraction,
        })
    }
}

pub mod pose {
    use super::*;

    #[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
    pub struct Pose {
        pub position: [f32; 3],
        pub rotation: [f32; 4],
        pub velocity: [f32; 3],
    }

    impl Pose {
        pub fn from_body(body: Body) -> Self {
            Self {
                position: body.position(),
                rotation: body.quat(),
                velocity: body.local_velocity(),
            }
        }
    }

    fn quat_norm(q: [f32; 4]) -> f64 {
        q.iter().map(|&v| f64::from(v) * f64::from(v)).sum::<f64>().sqrt()
    }

    pub fn rotation_distance(a: [f32; 4], b: [f32; 4]) -> f64 {
        let n = quat_norm(a) * quat_norm(b);
        if !n.is_finite() || n <= 1.0e-24 {
            return f64::INFINITY;
        }
        let dot: f64 = (0..4).map(|k| f64::from(a[k]) * f64::from(b[k])).sum();
        2.0 * (dot.abs() / n).clamp(0.0, 1.0).acos()
    }

    #[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
    pub struct PoseGoal {
        pub pose: Pose,
        pub position_tolerance: [f32; 3],
        pub angle_tolerance: f32,
        pub velocity_tolerance: Option<[f32; 3]>,
        pub position_weights: [f32; 3],
        pub angle_weight: f32,
        pub velocity_weights: [f32; 3],
    }

    impl PoseGoal {
        pub fn error(&self, actual: Pose) -> f64 {
            let rd = rotation_distance(self.pose.rotation, actual.rotation);
            let mut err = f64::from(self.angle_weight) * rd * rd;
            for k in 0..3 {
                let dp = f64::from(actual.position[k]) - f64::from(self.pose.position[k]);
                err += f64::from(self.position_weights[k]) * dp * dp;
                if self.velocity_tolerance.is_some() {
                    let dv = f64::from(actual.velocity[k]) - f64::from(self.pose.velocity[k]);
                    err += f64::from(self.velocity_weights[k]) * dv * dv;
                }
            }
            if err.is_finite() { err } else { f64::INFINITY }
        }

        pub fn contains(&self, actual: Pose) -> bool {
            for k in 0..3 {
                if (actual.position[k] - self.pose.position[k]).abs() > self.position_tolerance[k] {
                    return false;
                }
            }
            if rotation_distance(self.pose.rotation, actual.rotation) > f64::from(self.angle_tolerance) {
                return false;
            }
            if let Some(t) = self.velocity_tolerance {
                for k in 0..3 {
                    if (actual.velocity[k] - self.pose.velocity[k]).abs() > t[k] {
                        return false;
                    }
                }
            }
            true
        }
    }

    #[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
    pub struct Placement {
        pub pose: Pose,
        pub angular_velocity: [f32; 3],
        pub reset_contacts: bool,
    }

    pub fn place(native: &mut Session, placement: &Placement) -> Result<()> {
        ffi::ensure_thread();
        let arg = ffi::GbPosePlace {
            pos: placement.pose.position,
            rot: placement.pose.rotation,
            vel: placement.pose.velocity,
            ang_vel: placement.angular_velocity,
        };
        let mut err = 0u64;
        let ok = unsafe { ffi::gb_search_pose_place(native.handle(), &arg, placement.reset_contacts, &mut err) };
        if !ok {
            return Err(ffi::take_err(err, "placing car"));
        }
        native.refresh_all();
        Ok(())
    }
}

pub mod tricks {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
    pub enum TrickKind {
        Nosebug,
        Bugslide,
        Uberbug,
        Any,
    }

    #[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
    pub struct Events {
        pub nosebug_ticks: u32,
        pub bugslide_ticks: u32,
        pub uberbug_ticks: u32,
    }

    #[derive(Clone, Copy, Debug, Default, PartialEq)]
    pub struct Observation {
        pub speed: f64,
        pub slip: f64,
        pub pitch: f32,
        pub wheels: [bool; 4],
        pub body_contact: bool,
        pub wall_contact: bool,
    }

    impl Observation {
        pub fn read(session: &Session, body: Body) -> Self {
            ffi::ensure_thread();
            let b = ffi::GbBody22 { values: body.0 };
            let mut out = ffi::GbObservation::default();
            unsafe { ffi::gb_search_trick_observe(session.handle(), &b, &mut out) };
            Self {
                speed: f64::from(out.speed),
                slip: f64::from(out.slip),
                pitch: out.pitch,
                wheels: [out.wheels[0] != 0, out.wheels[1] != 0, out.wheels[2] != 0, out.wheels[3] != 0],
                body_contact: out.body_contact != 0,
                wall_contact: out.wall_contact != 0,
            }
        }
    }

    #[derive(Clone, Copy, Debug, Default)]
    pub struct Detector {
        pub events: Events,
        nosebug_run: u32,
        bugslide_run: u32,
        uberbug_prev: bool,
    }

    impl Detector {
        pub fn observe(&mut self, o: Observation) {
            let deg = 180.0 / std::f64::consts::PI;
            let wheels_n = o.wheels.iter().filter(|&&w| w).count();
            let nosebug = o.speed > 5.0 && (f64::from(o.pitch) * deg).abs() > 45.0 && o.body_contact;
            if nosebug {
                self.nosebug_run += 1;
                if self.nosebug_run > self.events.nosebug_ticks {
                    self.events.nosebug_ticks = self.nosebug_run;
                }
            } else {
                self.nosebug_run = 0;
            }
            let bugslide = o.speed > 10.0 && (o.slip * deg).abs() > 35.0 && wheels_n >= 2;
            if bugslide {
                self.bugslide_run += 1;
                if self.bugslide_run > self.events.bugslide_ticks {
                    self.events.bugslide_ticks = self.bugslide_run;
                }
            } else {
                self.bugslide_run = 0;
            }
            let uber = o.speed > 15.0 && o.body_contact && wheels_n == 0;
            if uber && !self.uberbug_prev {
                self.events.uberbug_ticks += 1;
            }
            self.uberbug_prev = uber;
        }
    }
}

pub mod aim {
    use crate::tricks::TrickKind;

    #[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    pub enum Quantity {
        Speed,
        Height,
        Distance { to: [f32; 3] },
        Angle { yaw: Option<f32>, pitch: Option<f32>, roll: Option<f32> },
        Yaw,
        Pitch,
        Roll,
        Trick(TrickKind),
    }

    #[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
    pub enum Wheels {
        Front,
        Rear,
        All,
        Any,
    }

    #[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    pub enum Condition {
        Above(Quantity, f32),
        Below(Quantity, f32),
        Wheels { which: Wheels, touching: bool },
        Inside { min: [f32; 3], max: [f32; 3] },
    }

    #[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    pub struct Measure {
        pub quantity: Quantity,
        pub higher: bool,
    }

    #[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
    pub enum Judged {
        #[default]
        End,
        Best,
    }

    #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    pub struct Aim {
        pub judged: Judged,
        pub measure: Measure,
        #[serde(default)]
        pub conditions: Vec<Condition>,
        #[serde(default)]
        pub then: Option<Measure>,
    }

    impl Aim {
        pub fn fastest() -> Self {
            Self {
                judged: Judged::End,
                measure: Measure { quantity: Quantity::Speed, higher: true },
                conditions: Vec::new(),
                then: None,
            }
        }

        pub fn longest_trick(kind: TrickKind) -> Self {
            Self {
                judged: Judged::End,
                measure: Measure { quantity: Quantity::Trick(kind), higher: true },
                conditions: Vec::new(),
                then: Some(Measure { quantity: Quantity::Speed, higher: true }),
            }
        }

        pub fn nose_position() -> Self {
            Self {
                judged: Judged::End,
                measure: Measure {
                    quantity: Quantity::Angle { yaw: None, pitch: Some(-90.0), roll: None },
                    higher: false,
                },
                conditions: vec![
                    Condition::Above(Quantity::Speed, 390.0),
                    Condition::Wheels { which: Wheels::Front, touching: true },
                ],
                then: Some(Measure { quantity: Quantity::Speed, higher: true }),
            }
        }

        pub fn land_flat() -> Self {
            Self {
                judged: Judged::End,
                measure: Measure {
                    quantity: Quantity::Angle { yaw: None, pitch: Some(0.0), roll: Some(0.0) },
                    higher: false,
                },
                conditions: vec![Condition::Wheels { which: Wheels::All, touching: true }],
                then: Some(Measure { quantity: Quantity::Speed, higher: true }),
            }
        }
    }
}

pub mod goal {
    use crate::Body;
    use crate::gate::Gate;
    use crate::pose::PoseGoal;

    const CAR_HALF: [f64; 3] = [1.0, 0.6, 2.15];
    const GAIN_MS2: f64 = 5.0;
    const TURN_DEG_S: f64 = 90.0;

    fn cross64(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    }

    fn dot64(a: [f64; 3], b: [f64; 3]) -> f64 {
        a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
    }

    fn box_point_dist(p: [f64; 3], h: [f64; 3]) -> f64 {
        let d0 = (p[0].abs() - h[0]).max(0.0);
        let d1 = (p[1].abs() - h[1]).max(0.0);
        let d2 = (p[2].abs() - h[2]).max(0.0);
        (d0 * d0 + d1 * d1 + d2 * d2).sqrt()
    }

    fn separates_axis(c: [f64; 3], a: [[f64; 3]; 3], h: [f64; 3], n: [f64; 3]) -> bool {
        if dot64(n, n) < 1.0e-12 {
            return false;
        }
        let rb = h[0] * n[0].abs() + h[1] * n[1].abs() + h[2] * n[2].abs();
        let rc = dot64(a[0], n).abs() + dot64(a[1], n).abs() + dot64(a[2], n).abs();
        dot64(c, n).abs() > rb + rc
    }

    #[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
    pub struct TriggerBox {
        pub center: [f32; 3],
        pub half: [f32; 3],
        pub rotation: [f32; 4],
    }

    impl TriggerBox {
        fn local_dir(&self, v: [f64; 3]) -> [f64; 3] {
            let x = f64::from(self.rotation[0]);
            let y = f64::from(self.rotation[1]);
            let z = f64::from(self.rotation[2]);
            let w = f64::from(self.rotation[3]);
            let u = [-x, -y, -z];
            let c = cross64(u, v);
            let t = [2.0 * c[0], 2.0 * c[1], 2.0 * c[2]];
            let ut = cross64(u, t);
            [v[0] + w * t[0] + ut[0], v[1] + w * t[1] + ut[1], v[2] + w * t[2] + ut[2]]
        }

        fn local(&self, p: [f32; 3]) -> [f64; 3] {
            self.local_dir([
                f64::from(p[0]) - f64::from(self.center[0]),
                f64::from(p[1]) - f64::from(self.center[1]),
                f64::from(p[2]) - f64::from(self.center[2]),
            ])
        }

        fn car_box(&self, body: Body) -> ([f64; 3], [[f64; 3]; 3]) {
            let r = body.rotation();
            let c = self.local(body.position());
            let a0 = self.local_dir([f64::from(r[0]), f64::from(r[3]), f64::from(r[6])]);
            let a1 = self.local_dir([f64::from(r[1]), f64::from(r[4]), f64::from(r[7])]);
            let a2 = self.local_dir([f64::from(r[2]), f64::from(r[5]), f64::from(r[8])]);
            (
                c,
                [
                    [a0[0] * CAR_HALF[0], a0[1] * CAR_HALF[0], a0[2] * CAR_HALF[0]],
                    [a1[0] * CAR_HALF[1], a1[1] * CAR_HALF[1], a1[2] * CAR_HALF[1]],
                    [a2[0] * CAR_HALF[2], a2[1] * CAR_HALF[2], a2[2] * CAR_HALF[2]],
                ],
            )
        }

        pub fn contains(&self, p: [f32; 3]) -> bool {
            let l = self.local(p);
            l[0].abs() <= f64::from(self.half[0])
                && l[1].abs() <= f64::from(self.half[1])
                && l[2].abs() <= f64::from(self.half[2])
        }

        pub fn touches_car(&self, body: Body) -> bool {
            let (c, a) = self.car_box(body);
            let h = [f64::from(self.half[0]), f64::from(self.half[1]), f64::from(self.half[2])];
            let unit = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
            for i in 0..3 {
                if separates_axis(c, a, h, unit[i]) || separates_axis(c, a, h, a[i]) {
                    return false;
                }
            }
            for u in unit {
                for ax in a {
                    if separates_axis(c, a, h, cross64(u, ax)) {
                        return false;
                    }
                }
            }
            true
        }

        pub fn car_distance(&self, body: Body) -> f64 {
            if self.touches_car(body) {
                return 0.0;
            }
            let (c, a) = self.car_box(body);
            let h = [f64::from(self.half[0]), f64::from(self.half[1]), f64::from(self.half[2])];
            let mut best = box_point_dist(c, h);
            for s in 0..8u32 {
                let s0 = if (s & 1) == 0 { -1.0 } else { 1.0 };
                let s1 = if ((s >> 1) & 1) == 0 { -1.0 } else { 1.0 };
                let s2 = if ((s >> 2) & 1) == 0 { -1.0 } else { 1.0 };
                let p = [
                    c[0] + s0 * a[0][0] + s1 * a[1][0] + s2 * a[2][0],
                    c[1] + s0 * a[0][1] + s1 * a[1][1] + s2 * a[2][1],
                    c[2] + s0 * a[0][2] + s1 * a[1][2] + s2 * a[2][2],
                ];
                best = best.min(box_point_dist(p, h));
            }
            best
        }

        pub fn segment_hits(&self, a: [f32; 3], end_pt: [f32; 3]) -> bool {
            let la = self.local(a);
            let lb = self.local(end_pt);
            let mut t0 = 0.0f64;
            let mut t1 = 1.0f64;
            for k in 0..3 {
                let h = f64::from(self.half[k]);
                let d = lb[k] - la[k];
                if d.abs() < 1.0e-12 {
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

    #[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
    pub enum Goal {
        Point { point: [f32; 3], radius: f32 },
        Box { trigger: TriggerBox },
        Pose { target: PoseGoal },
        Gate { ordinal: usize, gate: Gate, also: Vec<u32> },
    }

    #[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
    pub struct Conditions {
        pub min_speed: Option<f32>,
        pub pitch: Option<[f32; 2]>,
        pub slide: Option<[f32; 2]>,
        pub min_crossings: Option<u32>,
    }

    impl Conditions {
        pub fn is_empty(&self) -> bool {
            *self == Self::default()
        }

        pub fn met(&self, body: Body, crossings: u32) -> bool {
            let ok_cross = self.min_crossings.is_none_or(|mc| crossings >= mc);
            ok_cross && self.seconds_off(body) == 0.0
        }

        fn seconds_off(&self, body: Body) -> f64 {
            let lv = body.local_velocity();
            let (vx, vy, vz) = (f64::from(lv[0]), f64::from(lv[1]), f64::from(lv[2]));
            let speed = (vx * vx + vy * vy + vz * vz).sqrt();
            let (fx, fy, fz) = (f64::from(body.0[2]), f64::from(body.0[5]), f64::from(body.0[8]));
            let mut secs = 0.0f64;
            let outside = |x: f64, r: [f32; 2]| (f64::from(r[0]) - x).max(x - f64::from(r[1])).max(0.0);
            if let Some(m) = self.min_speed {
                secs = secs.max((f64::from(m) - speed).max(0.0) / GAIN_MS2);
            }
            if let Some(r) = self.pitch {
                let deg = fy.clamp(-1.0, 1.0).asin().to_degrees();
                secs = secs.max(outside(deg, r) / TURN_DEG_S);
            }
            if let Some(r) = self.slide {
                let angle = if speed < 1.0e-3 {
                    0.0
                } else {
                    ((fx * vx + fy * vy + fz * vz) / speed).clamp(-1.0, 1.0).acos().to_degrees()
                };
                secs = secs.max(outside(angle, r) / TURN_DEG_S);
            }
            secs
        }
    }
}

pub mod track {
    use super::*;
    use crate::goal::Goal;
    use std::sync::Mutex;

    struct CellsHandle(Mutex<u64>);
    impl Drop for CellsHandle {
        fn drop(&mut self) {
            let h = *self.0.get_mut().unwrap();
            if h != 0 {
                ffi::ensure_thread();
                unsafe { ffi::gb_search_track_cells_drop(h) };
            }
        }
    }

    #[derive(Clone)]
    pub struct Cells {
        handle: Arc<CellsHandle>,
    }

    unsafe impl Send for Cells {}
    unsafe impl Sync for Cells {}

    impl Cells {
        pub fn build(tris: impl IntoIterator<Item = [[f32; 3]; 3]>, cell: f32, clearance: i32) -> Self {
            let items: Vec<[[f32; 3]; 3]> = tris.into_iter().collect();
            let mut w = ffi::BinWriter::new();
            w.u32(items.len() as u32);
            for t in items {
                for v in t {
                    for c in v {
                        w.f32(c);
                    }
                }
            }
            ffi::ensure_thread();
            let h = unsafe {
                ffi::gb_search_track_cells_build_tris(w.buf.as_ptr(), w.buf.len(), cell, clearance)
            };
            Self { handle: Arc::new(CellsHandle(Mutex::new(h))) }
        }

        pub fn from_session(session: &Session, cell: f32, clearance: i32) -> Self {
            ffi::ensure_thread();
            let h = unsafe { ffi::gb_search_track_cells_build(session.handle(), cell, clearance) };
            Self { handle: Arc::new(CellsHandle(Mutex::new(h))) }
        }

        pub fn len(&self) -> usize {
            ffi::ensure_thread();
            let h = self.handle.0.lock().unwrap();
            unsafe { ffi::gb_search_track_cells_len(*h) as usize }
        }

        pub fn is_empty(&self) -> bool {
            self.len() == 0
        }

        fn clone_blood_handle(&self) -> u64 {
            ffi::ensure_thread();
            let h = self.handle.0.lock().unwrap();
            unsafe { ffi::gb_search_track_cells_clone(*h) }
        }
    }

    struct GoalFieldHandle(Mutex<u64>);
    impl Drop for GoalFieldHandle {
        fn drop(&mut self) {
            let h = *self.0.get_mut().unwrap();
            if h != 0 {
                ffi::ensure_thread();
                unsafe { ffi::gb_search_goal_field_drop(h) };
            }
        }
    }

    #[derive(Clone)]
    pub struct GoalField {
        cells: Arc<Cells>,
        handle: Arc<GoalFieldHandle>,
    }

    unsafe impl Send for GoalField {}
    unsafe impl Sync for GoalField {}

    impl GoalField {
        pub fn for_goal(cells: Arc<Cells>, goal: &Goal, prev: Option<&Self>) -> Self {
            ffi::ensure_thread();
            let mut w = ffi::BinWriter::new();
            wire::encode_goal(&mut w, goal);
            // Clone a private Cells handle so parallel GoalField builds run concurrently in Blood
            // without contending on the shared Cells box lock.
            let local_cells_h = cells.clone_blood_handle();
            let prev_guard = prev.map(|p| p.handle.0.lock().unwrap());
            let prev_h = prev_guard.as_deref().copied().unwrap_or(0);
            let mut err = 0u64;
            let h = unsafe {
                ffi::gb_search_goal_field_for_goal(
                    local_cells_h,
                    w.buf.as_ptr(),
                    w.buf.len(),
                    prev_h,
                    &mut err,
                )
            };
            drop(prev_guard);
            if local_cells_h != 0 {
                unsafe { ffi::gb_search_track_cells_drop(local_cells_h) };
            }
            if err != 0 {
                let _ = ffi::take_err(err, "building goal field");
            }
            Self { cells, handle: Arc::new(GoalFieldHandle(Mutex::new(h))) }
        }

        pub fn distance(&self, p: [f32; 3]) -> Option<f64> {
            self.distance_within(p, 1)
        }

        pub fn distance_within(&self, p: [f32; 3], reach: i32) -> Option<f64> {
            ffi::ensure_thread();
            let mut found = false;
            let cells_g = self.cells.handle.0.lock().unwrap();
            let gf_g = self.handle.0.lock().unwrap();
            let d = unsafe {
                ffi::gb_search_goal_field_distance_within(
                    *gf_g,
                    *cells_g,
                    p[0], p[1], p[2],
                    reach,
                    &mut found,
                )
            };
            found.then_some(d)
        }
    }

    #[derive(Clone)]
    pub struct TrackFields {
        pub goals: Vec<Option<GoalField>>,
        pub reach: i32,
    }

    impl TrackFields {
        pub(crate) fn to_blood_handle(&self) -> u64 {
            let Some(first) = self.goals.iter().flatten().next() else {
                return 0;
            };
            let cells_g = first.cells.handle.0.lock().unwrap();
            let guards: Vec<_> = self
                .goals
                .iter()
                .map(|g| g.as_ref().map(|gf| gf.handle.0.lock().unwrap()))
                .collect();
            let mut w = ffi::BinWriter::new();
            w.u32(self.goals.len() as u32);
            for g in &guards {
                w.u64(g.as_deref().copied().unwrap_or(0));
            }
            ffi::ensure_thread();
            unsafe {
                ffi::gb_search_track_fields_from_goals(*cells_g, w.buf.as_ptr(), w.buf.len(), self.reach)
            }
        }
    }
}

pub mod drive {
    use super::*;

    pub struct Driver {
        handle: u64,
    }

    impl Drop for Driver {
        fn drop(&mut self) {
            if self.handle != 0 {
                ffi::ensure_thread();
                unsafe { ffi::gb_search_driver_drop(self.handle) };
            }
        }
    }

    impl Driver {
        pub fn along(points: &[[f32; 3]], look: f32) -> Self {
            let mut w = ffi::BinWriter::new();
            w.u32(points.len() as u32);
            for p in points {
                w.f32(p[0]);
                w.f32(p[1]);
                w.f32(p[2]);
            }
            ffi::ensure_thread();
            let handle = unsafe { ffi::gb_search_driver_along_new(w.buf.as_ptr(), w.buf.len(), look) };
            Self { handle }
        }

        pub fn controls(&mut self, body: Body, goal: usize) -> Controls {
            ffi::ensure_thread();
            let b = ffi::GbBody22 { values: body.0 };
            let mut out = ffi::GbControls::default();
            unsafe { ffi::gb_search_driver_controls(self.handle, &b, goal as u64, &mut out) };
            Controls { gas: out.gas, brake: out.brake, steer: out.steer }
        }
    }
}

pub mod target {
    use super::*;
    use crate::aim::Aim;
    use crate::goal::{Conditions, Goal};
    use crate::input::Timeline;
    use crate::track::TrackFields;
    use crate::tricks::Events;

    #[derive(Clone, Copy, Debug, PartialEq)]
    pub enum Judge {
        Time,
        Speed,
        Both { ms_per_kmh: f64 },
    }

    #[derive(Clone, Default)]
    pub struct Route {
        pub goals: Vec<Goal>,
        pub conditions: Vec<Conditions>,
        pub judges: Vec<Judge>,
        pub exit: Option<Goal>,
        pub fields: Option<Arc<TrackFields>>,
    }

    impl Route {
        pub fn judge(&self, i: usize) -> Judge {
            self.judges.get(i).copied().unwrap_or(Judge::Time)
        }
    }

    #[derive(Clone)]
    pub enum Target {
        Route(Route),
        Moment { aim: Aim, at_ms: i32 },
    }

    #[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
    pub struct Span {
        pub from: usize,
        pub end: usize,
        pub until: usize,
    }

    #[derive(Clone, Debug, PartialEq)]
    pub enum Score {
        Route {
            times: Vec<i32>,
            total: usize,
            eta_ms: f64,
            kmh: f64,
            exit_ms: Option<f64>,
            faster: Vec<f64>,
            key: f64,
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

        pub fn times(&self) -> Option<&[i32]> {
            match self {
                Self::Route { times, .. } => Some(times),
                Self::Moment { .. } => None,
            }
        }

        pub fn quality_cmp(&self, other: &Self) -> std::cmp::Ordering {
            use std::cmp::Ordering;
            match (self, other) {
                (
                    Self::Route { times: ta, total, eta_ms: ea, key: ka, faster: fa, presses: pa, .. },
                    Self::Route { times: tb, eta_ms: eb, key: kb, faster: fb, presses: pb, .. },
                ) => {
                    ta.len()
                        .cmp(&tb.len())
                        .then_with(|| {
                            if ta.len() < *total {
                                eb.total_cmp(ea)
                            } else {
                                fa.iter()
                                    .zip(fb)
                                    .find_map(|(x, y)| {
                                        let o = x.total_cmp(y);
                                        (o != Ordering::Equal).then_some(o)
                                    })
                                    .unwrap_or(Ordering::Equal)
                                    .then_with(|| kb.total_cmp(ka))
                                    .then_with(|| tb.last().cmp(&ta.last()))
                                    .then_with(|| tb.cmp(ta))
                            }
                        })
                        .then_with(|| pb.cmp(pa))
                }
                (
                    Self::Moment { held: ha, value: va, tie: ta, presses: pa },
                    Self::Moment { held: hb, value: vb, tie: tb, presses: pb },
                ) => ha
                    .cmp(hb)
                    .then_with(|| va.total_cmp(vb))
                    .then_with(|| ta.total_cmp(tb))
                    .then_with(|| pb.cmp(pa)),
                _ => Ordering::Equal,
            }
        }
    }

    #[derive(Clone, Debug)]
    pub struct Judged {
        pub scored_until: usize,
        pub score: Score,
        pub controls: Vec<Controls>,
        pub trail: Vec<[f32; 3]>,
        pub events: Events,
        pub end: Body,
    }

    pub fn judge(
        native: &mut Session,
        line: &Timeline,
        target: &Target,
        span: Span,
        look: f32,
    ) -> Result<Judged> {
        ffi::ensure_thread();
        let mut w = ffi::BinWriter::new();
        gearbox_run::encode_run_bin(&mut w, line);
        let fields_h = wire::encode_target(&mut w, target);
        w.u64(span.from as u64);
        w.u64(span.end as u64);
        w.u64(span.until as u64);
        w.f32(look);
        let mut err = 0u64;
        let buf_h = unsafe {
            ffi::gb_search_judge_bin(native.handle(), fields_h, w.buf.as_ptr(), w.buf.len(), &mut err)
        };
        if fields_h != 0 {
            unsafe { ffi::gb_search_track_fields_drop(fields_h) };
        }
        if buf_h == 0 {
            return Err(ffi::take_err(err, "judging target"));
        }
        native.refresh_all();
        let raw = ffi::take_buf(buf_h);
        let mut r = ffi::BinReader::new(&raw);
        let scored_until = r.u64()? as usize;
        let score = wire::decode_score(&mut r)?;
        let nc = r.u32()? as usize;
        let mut controls = Vec::with_capacity(nc);
        for _ in 0..nc {
            controls.push(Controls { gas: r.f32()?, brake: r.f32()?, steer: r.f32()? });
        }
        let nt = r.u32()? as usize;
        let mut trail = Vec::with_capacity(nt);
        for _ in 0..nt {
            trail.push([r.f32()?, r.f32()?, r.f32()?]);
        }
        let events = wire::decode_events(&mut r)?;
        let mut end = [0.0f32; 22];
        for x in &mut end { *x = r.f32()?; }
        Ok(Judged { scored_until, score, controls, trail, events, end: Body(end) })
    }
}

pub mod optimize {
    use super::*;
    use crate::input::Timeline;
    use crate::pose::Placement;
    use crate::session::Origin;
    use crate::target::{Score, Target};
    use crate::tricks::Events;

    pub const MAX_THREADS: usize = 64;

    pub fn default_threads() -> usize {
        ffi::ensure_thread();
        unsafe { ffi::gb_search_default_threads() as usize }
    }

    #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
    pub enum Move {
        Polish,
        Redrive,
        Rebuild,
        Fresh,
        Clean,
        Car,
    }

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
                Self::Polish => "moves a press a few ticks, holds a pedal or steer for a moment, nudges the steer",
                Self::Redrive => "from a tick, drives the rest of the range itself, looking near or far ahead",
                Self::Rebuild => "from a tick, regrows the next seconds press by press, keeping the cars that would get there soonest",
                Self::Fresh => "a whole new line over the range, not built from yours",
                Self::Clean => "takes out one brake press or gas release, which wins whenever it costs nothing",
                Self::Car => "turns the placed car a little and changes its speed",
            }
        }
    }

    #[derive(Clone, Copy, Debug, Default, PartialEq)]
    pub struct MoveStats {
        pub tries: u32,
        pub kept: u32,
        pub best: u32,
        pub share: f64,
        pub secs: f64,
    }

    #[derive(Clone, Debug, Default, PartialEq)]
    pub struct Constraints {
        pub fixed: [bool; 3],
        pub digital_steer: bool,
        pub steer_limit: Option<f32>,
        pub locked: Vec<Range<usize>>,
    }

    pub struct Problem<O: Origin> {
        pub origin: O,
        pub target: Target,
        pub start: Timeline,
        pub range: Range<usize>,
        pub until: usize,
        pub constraints: Constraints,
        pub placement: Option<Placement>,
    }

    #[derive(Clone, Debug)]
    pub struct Line {
        pub scored_until: usize,
        pub inputs: Timeline,
        pub score: Score,
        pub trail: Vec<[f32; 3]>,
        pub made_by: Option<Move>,
        pub id: usize,
        pub placement: Option<Placement>,
        pub events: Events,
        pub end: Body,
    }

    #[derive(Clone, Debug)]
    pub struct Progress<'a> {
        pub initial: &'a Score,
        pub tries: usize,
        pub lines: &'a [Line],
        pub latest: &'a [(Vec<[f32; 3]>, bool)],
        pub moves: &'a [(Move, MoveStats); 6],
    }

    pub(crate) struct OwnedProgress {
        pub initial: Score,
        pub tries: usize,
        pub lines: Vec<Line>,
        pub latest: Vec<(Vec<[f32; 3]>, bool)>,
        pub moves: [(Move, MoveStats); 6],
    }

    extern "C" fn progress_trampoline<F: FnMut(Progress<'_>) -> bool>(ctx: u64, buf_h: u64) -> bool {
        let cb = unsafe { &mut *(ctx as *mut F) };
        let raw = ffi::take_buf(buf_h);
        let mut r = ffi::BinReader::new(&raw);
        match wire::decode_progress(&mut r) {
            Ok(prog) => cb(Progress {
                initial: &prog.initial,
                tries: prog.tries,
                lines: &prog.lines,
                latest: &prog.latest,
                moves: &prog.moves,
            }),
            Err(_) => false,
        }
    }

    pub fn optimize_with_limit<O: Origin, F: FnMut(Progress<'_>) -> bool>(
        p: &Problem<O>,
        threads: usize,
        seed: u64,
        limit: Option<usize>,
        mut report: F,
    ) -> Result<Vec<Line>> {
        ffi::ensure_thread();
        let (sess_h, save_h) = p.origin.ffi_handles();
        let mut w = ffi::BinWriter::new();
        let fields_h = wire::encode_target(&mut w, &p.target);
        gearbox_run::encode_run_bin(&mut w, &p.start);
        w.u64(p.range.start as u64);
        w.u64(p.range.end as u64);
        w.u64(p.until as u64);
        w.bool(p.constraints.fixed[0]);
        w.bool(p.constraints.fixed[1]);
        w.bool(p.constraints.fixed[2]);
        w.bool(p.constraints.digital_steer);
        match p.constraints.steer_limit {
            Some(l) => { w.bool(true); w.f32(l); }
            None => w.bool(false),
        }
        w.u32(p.constraints.locked.len() as u32);
        for r in &p.constraints.locked {
            w.u64(r.start as u64);
            w.u64(r.end as u64);
        }
        match p.placement {
            Some(pl) => { w.bool(true); wire::encode_placement(&mut w, &pl); }
            None => w.bool(false),
        }

        let fp = progress_trampoline::<F> as *const () as usize as u64;
        let ctx = (&mut report as *mut _) as usize as u64;
        let mut err = 0u64;
        let buf_h = unsafe {
            ffi::gb_search_optimize_bin(
                sess_h,
                save_h,
                fields_h,
                w.buf.as_ptr(),
                w.buf.len(),
                threads as u64,
                seed,
                limit.is_some(),
                limit.unwrap_or(0) as u64,
                fp,
                ctx,
                &mut err,
            )
        };
        if fields_h != 0 {
            unsafe { ffi::gb_search_track_fields_drop(fields_h) };
        }
        if buf_h == 0 {
            return Err(ffi::take_err(err, "optimizing"));
        }
        let raw = ffi::take_buf(buf_h);
        let mut r = ffi::BinReader::new(&raw);
        let n = r.u32()? as usize;
        let mut out = Vec::with_capacity(n);
        for _ in 0..n {
            out.push(wire::decode_line(&mut r)?);
        }
        Ok(out)
    }
}

pub mod setups {
    use super::*;
    use crate::aim::Aim;
    use crate::input::Timeline;
    use crate::pose::Placement;
    use crate::session::Origin;
    use crate::target::Score;
    use crate::tricks::Events;

    #[derive(Clone, Debug)]
    pub struct Sweep {
        pub base: Placement,
        pub speeds_kmh: Vec<f32>,
        pub yaws_deg: Vec<f32>,
        pub ticks: usize,
        pub tries: usize,
        pub aim: Aim,
    }

    impl Sweep {
        pub fn len(&self) -> usize {
            self.speeds_kmh.len() * self.yaws_deg.len()
        }

        pub fn is_empty(&self) -> bool {
            self.len() == 0
        }
    }

    #[derive(Clone, Debug)]
    pub struct Cell {
        pub speed_kmh: f32,
        pub yaw_deg: f32,
        pub placement: Placement,
        pub score: Score,
        pub controls: Vec<Controls>,
        pub events: Events,
        pub end: Body,
    }

    struct SweepCtx<'a, F> {
        cancel: &'a AtomicBool,
        found: &'a mut F,
    }

    extern "C" fn cell_trampoline<F: FnMut(usize, &Cell)>(ctx: u64, idx: u64, buf_h: u64) -> bool {
        let state = unsafe { &mut *(ctx as *mut SweepCtx<'_, F>) };
        let raw = ffi::take_buf(buf_h);
        let mut r = ffi::BinReader::new(&raw);
        if let Ok(cell) = wire::decode_cell(&mut r) {
            (state.found)(idx as usize, &cell);
        }
        !state.cancel.load(Ordering::Relaxed)
    }

    pub fn sweep<O: Origin, F: FnMut(usize, &Cell)>(
        origin: &O,
        line: &Timeline,
        at: usize,
        s: &Sweep,
        threads: usize,
        stop: &AtomicBool,
        mut found: F,
    ) -> Result<Vec<Option<Cell>>> {
        ffi::ensure_thread();
        let (sess_h, save_h) = origin.ffi_handles();
        let mut w = ffi::BinWriter::new();
        gearbox_run::encode_run_bin(&mut w, line);
        w.u64(at as u64);
        wire::encode_placement(&mut w, &s.base);
        w.u32(s.speeds_kmh.len() as u32);
        for &sp in &s.speeds_kmh { w.f32(sp); }
        w.u32(s.yaws_deg.len() as u32);
        for &y in &s.yaws_deg { w.f32(y); }
        w.u64(s.ticks as u64);
        w.u64(s.tries as u64);
        wire::encode_aim(&mut w, &s.aim);

        let mut ctx_val = SweepCtx { cancel: stop, found: &mut found };
        let fp = cell_trampoline::<F> as *const () as usize as u64;
        let ctx = (&mut ctx_val as *mut _) as usize as u64;
        let mut err = 0u64;
        let buf_h = unsafe {
            ffi::gb_search_sweep_bin(
                sess_h,
                save_h,
                w.buf.as_ptr(),
                w.buf.len(),
                threads as u64,
                fp,
                ctx,
                &mut err,
            )
        };
        if buf_h == 0 {
            return Err(ffi::take_err(err, "sweeping setups"));
        }
        let raw = ffi::take_buf(buf_h);
        let mut r = ffi::BinReader::new(&raw);
        let n = r.u32()? as usize;
        let mut out = Vec::with_capacity(n);
        for _ in 0..n {
            if r.bool()? {
                out.push(Some(wire::decode_cell(&mut r)?));
            } else {
                out.push(None);
            }
        }
        Ok(out)
    }
}

mod wire {
    use super::*;
    use crate::aim::{Aim, Condition, Judged, Measure, Quantity, Wheels};
    use crate::goal::{Conditions, Goal, TriggerBox};
    use crate::optimize::{Line, Move, MoveStats, OwnedProgress};
    use crate::pose::{Placement, Pose};
    use crate::setups::Cell;
    use crate::target::{Judge, Score, Target};
    use crate::tricks::{Events, TrickKind};

    pub fn encode_pose(w: &mut ffi::BinWriter, p: &Pose) {
        for x in p.position { w.f32(x); }
        for x in p.rotation { w.f32(x); }
        for x in p.velocity { w.f32(x); }
    }

    pub fn decode_pose(r: &mut ffi::BinReader<'_>) -> Result<Pose> {
        Ok(Pose {
            position: [r.f32()?, r.f32()?, r.f32()?],
            rotation: [r.f32()?, r.f32()?, r.f32()?, r.f32()?],
            velocity: [r.f32()?, r.f32()?, r.f32()?],
        })
    }

    pub fn encode_placement(w: &mut ffi::BinWriter, pl: &Placement) {
        encode_pose(w, &pl.pose);
        for x in pl.angular_velocity { w.f32(x); }
        w.bool(pl.reset_contacts);
    }

    pub fn decode_placement(r: &mut ffi::BinReader<'_>) -> Result<Placement> {
        Ok(Placement {
            pose: decode_pose(r)?,
            angular_velocity: [r.f32()?, r.f32()?, r.f32()?],
            reset_contacts: r.bool()?,
        })
    }

    fn encode_trick(w: &mut ffi::BinWriter, k: TrickKind) {
        w.u8(match k {
            TrickKind::Nosebug => 0,
            TrickKind::Bugslide => 1,
            TrickKind::Uberbug => 2,
            TrickKind::Any => 3,
        });
    }

    fn encode_quantity(w: &mut ffi::BinWriter, q: &Quantity) {
        match *q {
            Quantity::Speed => w.u8(0),
            Quantity::Height => w.u8(1),
            Quantity::Distance { to } => { w.u8(2); for x in to { w.f32(x); } }
            Quantity::Angle { yaw, pitch, roll } => {
                w.u8(3);
                for opt in [yaw, pitch, roll] {
                    match opt {
                        Some(v) => { w.bool(true); w.f32(v); }
                        None => w.bool(false),
                    }
                }
            }
            Quantity::Yaw => w.u8(4),
            Quantity::Pitch => w.u8(5),
            Quantity::Roll => w.u8(6),
            Quantity::Trick(k) => { w.u8(7); encode_trick(w, k); }
        }
    }

    fn encode_measure(w: &mut ffi::BinWriter, m: &Measure) {
        encode_quantity(w, &m.quantity);
        w.bool(m.higher);
    }

    fn encode_condition(w: &mut ffi::BinWriter, c: &Condition) {
        match *c {
            Condition::Above(q, v) => { w.u8(0); encode_quantity(w, &q); w.f32(v); }
            Condition::Below(q, v) => { w.u8(1); encode_quantity(w, &q); w.f32(v); }
            Condition::Wheels { which: wh, touching: g } => {
                w.u8(2);
                w.u8(match wh { Wheels::Front => 0, Wheels::Rear => 1, Wheels::All => 2, Wheels::Any => 3 });
                w.bool(g);
            }
            Condition::Inside { min, max } => {
                w.u8(3);
                for x in min { w.f32(x); }
                for x in max { w.f32(x); }
            }
        }
    }

    pub fn encode_aim(w: &mut ffi::BinWriter, a: &Aim) {
        w.u8(match a.judged { Judged::End => 0, Judged::Best => 1 });
        encode_measure(w, &a.measure);
        match &a.then {
            Some(m) => { w.bool(true); encode_measure(w, m); }
            None => w.bool(false),
        }
        w.u32(a.conditions.len() as u32);
        for c in &a.conditions { encode_condition(w, c); }
    }

    fn encode_trigger_box(w: &mut ffi::BinWriter, b: &TriggerBox) {
        for x in b.center { w.f32(x); }
        for x in b.half { w.f32(x); }
        for x in b.rotation { w.f32(x); }
    }

    pub fn encode_goal(w: &mut ffi::BinWriter, g: &Goal) {
        match g {
            Goal::Point { point, radius } => {
                w.u8(0);
                for x in *point { w.f32(x); }
                w.f32(*radius);
            }
            Goal::Pose { target } => {
                w.u8(1);
                encode_pose(w, &target.pose);
                for x in target.position_tolerance { w.f32(x); }
                w.f32(target.angle_tolerance);
                match target.velocity_tolerance {
                    Some(vt) => { w.bool(true); for x in vt { w.f32(x); } }
                    None => w.bool(false),
                }
                for x in target.position_weights { w.f32(x); }
                w.f32(target.angle_weight);
                for x in target.velocity_weights { w.f32(x); }
            }
            Goal::Box { trigger } => {
                w.u8(2);
                encode_trigger_box(w, trigger);
            }
            Goal::Gate { ordinal, gate, also } => {
                w.u8(3);
                w.u64(*ordinal as u64);
                w.u32(gate.waypoint);
                w.u32(gate.kind);
                w.u32(gate.boxes.len() as u32);
                for bx in &gate.boxes {
                    for x in bx.min { w.f32(x); }
                    for x in bx.max { w.f32(x); }
                }
                w.u32(also.len() as u32);
                for &a in also { w.u32(a); }
            }
        }
    }

    fn encode_conditions(w: &mut ffi::BinWriter, c: &Conditions) {
        match c.min_speed { Some(v) => { w.bool(true); w.f32(v); } None => w.bool(false) }
        match c.pitch { Some(v) => { w.bool(true); w.f32(v[0]); w.f32(v[1]); } None => w.bool(false) }
        match c.slide { Some(v) => { w.bool(true); w.f32(v[0]); w.f32(v[1]); } None => w.bool(false) }
        match c.min_crossings { Some(v) => { w.bool(true); w.u32(v); } None => w.bool(false) }
    }

    pub fn encode_target(w: &mut ffi::BinWriter, t: &Target) -> u64 {
        match t {
            Target::Route(r) => {
                w.u8(0);
                w.u32(r.goals.len() as u32);
                for g in &r.goals { encode_goal(w, g); }
                w.u32(r.conditions.len() as u32);
                for c in &r.conditions { encode_conditions(w, c); }
                w.u32(r.judges.len() as u32);
                for j in &r.judges {
                    match *j {
                        Judge::Time => w.u8(0),
                        Judge::Speed => w.u8(1),
                        Judge::Both { ms_per_kmh } => { w.u8(2); w.f64(ms_per_kmh); }
                    }
                }
                match &r.exit {
                    Some(g) => { w.bool(true); encode_goal(w, g); }
                    None => w.bool(false),
                }
                match &r.fields {
                    Some(f) => {
                        let fh = f.to_blood_handle();
                        w.bool(fh != 0);
                        fh
                    }
                    None => { w.bool(false); 0 }
                }
            }
            Target::Moment { aim, at_ms } => {
                w.u8(1);
                encode_aim(w, aim);
                w.i32(*at_ms);
                0
            }
        }
    }

    pub fn decode_score(r: &mut ffi::BinReader<'_>) -> Result<Score> {
        if r.u8()? == 0 {
            let nt = r.u32()? as usize;
            let mut times = Vec::with_capacity(nt);
            for _ in 0..nt { times.push(r.i32()?); }
            let total = r.u64()? as usize;
            let eta_ms = r.f64()?;
            let kmh = r.f64()?;
            let exit_ms = if r.bool()? { Some(r.f64()?) } else { None };
            let nf = r.u32()? as usize;
            let mut faster = Vec::with_capacity(nf);
            for _ in 0..nf { faster.push(r.f64()?); }
            let key = r.f64()?;
            let presses = r.u32()?;
            Ok(Score::Route { times, total, eta_ms, kmh, exit_ms, faster, key, presses })
        } else {
            let held = r.bool()?;
            let value = r.f64()?;
            let tie = r.f64()?;
            let presses = r.u32()?;
            Ok(Score::Moment { held, value, tie, presses })
        }
    }

    pub fn decode_events(r: &mut ffi::BinReader<'_>) -> Result<Events> {
        Ok(Events {
            nosebug_ticks: r.u32()?,
            bugslide_ticks: r.u32()?,
            uberbug_ticks: r.u32()?,
        })
    }

    fn decode_move(v: u8) -> Move {
        match v {
            0 => Move::Polish,
            1 => Move::Redrive,
            2 => Move::Rebuild,
            3 => Move::Fresh,
            4 => Move::Clean,
            _ => Move::Car,
        }
    }

    pub fn decode_line(r: &mut ffi::BinReader<'_>) -> Result<Line> {
        let scored_until = r.u64()? as usize;
        let inputs = gearbox_run::decode_run_bin(r)?;
        let score = decode_score(r)?;
        let nt = r.u32()? as usize;
        let mut trail = Vec::with_capacity(nt);
        for _ in 0..nt { trail.push([r.f32()?, r.f32()?, r.f32()?]); }
        let made_by = if r.bool()? { Some(decode_move(r.u8()?)) } else { None };
        let id = r.u64()? as usize;
        let placement = if r.bool()? { Some(decode_placement(r)?) } else { None };
        let events = decode_events(r)?;
        let mut end = [0.0f32; 22];
        for x in &mut end { *x = r.f32()?; }
        Ok(Line { scored_until, inputs, score, trail, made_by, id, placement, events, end: Body(end) })
    }

    pub fn decode_progress(r: &mut ffi::BinReader<'_>) -> Result<OwnedProgress> {
        let initial = decode_score(r)?;
        let tries = r.u64()? as usize;
        let nl = r.u32()? as usize;
        let mut lines = Vec::with_capacity(nl);
        for _ in 0..nl { lines.push(decode_line(r)?); }
        let nlat = r.u32()? as usize;
        let mut latest = Vec::with_capacity(nlat);
        for _ in 0..nlat {
            let np = r.u32()? as usize;
            let mut pts = Vec::with_capacity(np);
            for _ in 0..np { pts.push([r.f32()?, r.f32()?, r.f32()?]); }
            let ok = r.bool()?;
            latest.push((pts, ok));
        }
        let mut moves = [(Move::Polish, MoveStats::default()); 6];
        for slot in &mut moves {
            let mv = decode_move(r.u8()?);
            let st = MoveStats {
                tries: r.u32()?,
                kept: r.u32()?,
                best: r.u32()?,
                share: r.f64()?,
                secs: r.f64()?,
            };
            *slot = (mv, st);
        }
        Ok(OwnedProgress { initial, tries, lines, latest, moves })
    }

    pub fn decode_cell(r: &mut ffi::BinReader<'_>) -> Result<Cell> {
        let speed_kmh = r.f32()?;
        let yaw_deg = r.f32()?;
        let placement = decode_placement(r)?;
        let score = decode_score(r)?;
        let nc = r.u32()? as usize;
        let mut controls = Vec::with_capacity(nc);
        for _ in 0..nc {
            controls.push(Controls { gas: r.f32()?, brake: r.f32()?, steer: r.f32()? });
        }
        let events = decode_events(r)?;
        let mut end = [0.0f32; 22];
        for x in &mut end { *x = r.f32()?; }
        Ok(Cell { speed_kmh, yaw_deg, placement, score, controls, events, end: Body(end) })
    }
}
