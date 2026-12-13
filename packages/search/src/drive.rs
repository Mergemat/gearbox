//! A plain driver: full gas, steering at a point some metres ahead, either along the track toward the next
//! goal or along a trail. It is how a line carries on past its edits, and how fresh lines are started.

use gearbox_engine::Controls;

use crate::Body;
use crate::target::Route;

const STEER_GAIN: f32 = 2.0;

pub fn steer_toward(body: &Body, aim: [f32; 3]) -> Controls {
    let (p, r) = (body.position(), body.rotation());
    let heading = r[2].atan2(r[8]);
    let mut err = (aim[0] - p[0]).atan2(aim[2] - p[2]) - heading;
    while err > std::f32::consts::PI {
        err -= std::f32::consts::TAU;
    }
    while err < -std::f32::consts::PI {
        err += std::f32::consts::TAU;
    }
    Controls { gas: 1.0, brake: 0.0, steer: (-STEER_GAIN * err).clamp(-1.0, 1.0) }
}

pub struct Driver<'a> {
    route: Option<&'a Route>,
    trail: &'a [[f32; 3]],
    pub near: usize,
    /// Metres ahead it steers at: short looks hug the way, long ones cut corners.
    pub look: f32,
}

impl<'a> Driver<'a> {
    pub fn toward(route: &'a Route, look: f32) -> Self {
        Self { route: Some(route), trail: &[], near: 0, look }
    }

    pub fn along(trail: &'a [[f32; 3]], look: f32) -> Self {
        Self { route: None, trail, near: 0, look }
    }

    /// Controls for this tick, `next` being the first route goal not reached yet.
    pub fn controls(&mut self, body: Body, next: usize) -> Controls {
        let p = body.position();
        if let Some(aim) = self.route.and_then(|r| r.aim_point(next, p, self.look)) {
            return steer_toward(&body, aim);
        }
        if self.trail.len() < 2 {
            return Controls { gas: 1.0, ..Default::default() };
        }
        let flat = |a: [f32; 3], b: [f32; 3]| ((a[0] - b[0]).powi(2) + (a[2] - b[2]).powi(2)).sqrt();
        let window = self.near..(self.near + 300).min(self.trail.len());
        self.near =
            window.min_by(|&a, &b| flat(p, self.trail[a]).total_cmp(&flat(p, self.trail[b]))).unwrap_or(0);
        let (mut aim, mut run) = (self.near, 0.0);
        while aim + 1 < self.trail.len() && run < self.look {
            run += flat(self.trail[aim], self.trail[aim + 1]);
            aim += 1;
        }
        steer_toward(&body, self.trail[aim])
    }
}
