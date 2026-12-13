use glam::{Mat4, Vec2, Vec3, Vec4Swizzles};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    Free,
    Follow,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FlySpeed {
    Slow,
    Normal,
    Fast,
}

impl FlySpeed {
    fn factor(self) -> f32 {
        match self {
            Self::Slow => 0.25,
            Self::Normal => 1.0,
            Self::Fast => 4.0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct View {
    pub pivot: Vec3,
    pub yaw: f32,
    pub pitch: f32,
    pub distance: f32,
}

impl View {
    pub fn dir(&self) -> Vec3 {
        Vec3::new(self.pitch.cos() * self.yaw.sin(), -self.pitch.sin(), self.pitch.cos() * self.yaw.cos())
    }
    pub fn eye(&self) -> Vec3 {
        self.pivot - self.dir() * self.distance
    }
}

/// The standard Behind camera, distinct from AltBehind and Close.
#[derive(Clone, Copy, Debug)]
pub struct Cam1 {
    ahead: f32,
    back: f32,
    height: f32,
    target_height: f32,
    fov: f32,
}

impl Default for Cam1 {
    fn default() -> Self {
        Self { ahead: 4.0, back: 5.0, height: 3.3, target_height: 0.7, fov: 75.0 }
    }
}

impl Cam1 {
    pub fn load(packs: &gearbox_packs::packs::PackSet) -> anyhow::Result<Self> {
        use anyhow::{Context, ensure};
        let bytes = packs.read_path("Vehicles/Cars/CarSport/Camera/Behind.Cam.Gbx")?;
        let header = gearbox_packs::unpack::parse_head(&bytes).context("camera header")??;
        ensure!(header.class_id == 0x090f6000, "expected Race2 camera");
        let body = bytes.get(header.body_start..).context("camera body")?;
        let chunk = body.windows(4).position(|w| w == 0x090f6002u32.to_le_bytes()).context("camera rig")?;
        let mut r = gearbox_gbx::reader::Reader::new(&body[chunk + 4..]);
        ensure!(r.u32()? == 4 && r.id()?.as_deref() == Some("Behind"), "unknown camera rig");
        let cam = Self {
            ahead: r.f32()?,
            back: r.f32()?,
            height: r.f32()?,
            target_height: r.f32()?,
            fov: r.f32()?,
        };
        ensure!(
            (20.0..120.0).contains(&cam.fov)
                && [cam.ahead, cam.back, cam.height, cam.target_height]
                    .iter()
                    .all(|x| (0.0..30.0).contains(x))
                && cam.back > 1.0,
            "invalid camera dimensions"
        );
        Ok(cam)
    }

    fn fov_y(self, speed_kmh: f32) -> f32 {
        // Behind stores a vertical lens. The speed curve is in km/h.
        let extra = 0.04 * speed_kmh.min(200.0) + 0.03 * (speed_kmh - 200.0).clamp(0.0, 200.0);
        (self.fov + extra).to_radians()
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Car {
    pub pos: Vec3,
    pub forward: Vec3,
    pub vel: Vec3,
    model: gearbox_packs::assets::Car,
}

impl Car {
    pub fn from_frame(f: &crate::engine::frame::Frame) -> Self {
        Self { model: f.model, pos: f.position().into(), forward: f.axis(2).into(), vel: f.velocity().into() }
    }

    fn direction(self) -> Vec3 {
        // Momentum wins even in a sideways ice slide. Ease off below walking speed
        // so suspension movement and tiny reverse velocities cannot spin the view.
        let horizontal = |v: Vec3| Vec3::new(v.x, 0.0, v.z);
        let travel = horizontal(self.vel);
        let weight = ((travel.length() - 1.0) / 5.0).clamp(0.0, 1.0);
        let weight = weight * weight * (3.0 - 2.0 * weight);
        let body_yaw = heading(self.forward);
        let mut delta = wrap(heading(travel) - body_yaw);
        // Choose a consistent side for the half-turn when backing up straight.
        // Otherwise tiny lateral jitter flips the interpolated view by 180°.
        if delta > std::f32::consts::PI - 0.05 {
            delta -= std::f32::consts::TAU;
        }
        let yaw = body_yaw + weight * delta;
        let slope = self.vel.y.atan2(travel.length().max(1.0)).clamp(-0.65, 0.65);
        let climb = self.forward.y.clamp(-1.0, 1.0).asin().clamp(-0.65, 0.65);
        frame(yaw, -(climb + weight * (slope - climb))) * Vec3::Z
    }

    /// Rebuild the chase direction in simulation time, including fractional playback ticks.
    /// A seek, a paused editor and slow motion all show the same view of a given frame.
    pub fn chase(mut self, history: &[crate::engine::frame::Frame], fraction: f32) -> Self {
        let current = self.direction();
        let part = damp(14.0, 0.01 * fraction);
        let mut sum = part * current;
        let mut remaining = 1.0 - part;
        let mut direction = history.last().map_or(current, |f| Self::from_frame(f).direction());
        let a = damp(14.0, 0.01);
        for pair in history.windows(2).rev().take(40) {
            if !pair[1].continuous_with(&pair[0]) {
                break;
            }
            sum += remaining * a * direction;
            remaining *= 1.0 - a;
            direction = Self::from_frame(&pair[0]).direction();
        }
        self.forward = (sum + remaining * direction).try_normalize().unwrap_or(current);
        self
    }
}

#[derive(Clone, Copy, Debug)]
struct Follow {
    start: View,
    elapsed: f32,
    goal: Vec3,
    cur: Vec3,
}

const RATE: f32 = 25.0;
const RATE_JUMP: f32 = 10.0;
pub const PITCH_LIMIT: f32 = 1.5607;
const MIN_DIST: f32 = 0.5;
const MAX_DIST: f32 = 12000.0;

#[derive(Clone, Debug)]
pub struct Camera {
    pub mode: Mode,
    pub goal: View,
    pub cur: View,
    pub fov_y: f32,
    rate: f32,
    follow: Option<Follow>,
    pub fly_speed: f32,
    fly_vel: Vec3,
    fly_held: f32,
    pub cam1: Cam1,
    lens: f32,
}

impl Default for Camera {
    fn default() -> Self {
        let v = View { pivot: Vec3::ZERO, yaw: 0.6, pitch: 0.55, distance: 400.0 };
        Self {
            mode: Mode::Free,
            goal: v,
            cur: v,
            fov_y: 50f32.to_radians(),
            rate: RATE,
            follow: None,
            fly_speed: 12.0,
            fly_vel: Vec3::ZERO,
            fly_held: 0.0,
            cam1: Cam1::default(),
            lens: 50f32.to_radians(),
        }
    }
}

fn wrap(a: f32) -> f32 {
    (a + std::f32::consts::PI).rem_euclid(std::f32::consts::TAU) - std::f32::consts::PI
}

fn frame(yaw: f32, pitch: f32) -> glam::Quat {
    glam::Quat::from_rotation_y(yaw) * glam::Quat::from_rotation_x(pitch)
}

fn heading(f: Vec3) -> f32 {
    f.x.atan2(f.z)
}

pub fn damp(rate: f32, dt: f32) -> f32 {
    1.0 - (-rate * dt).exp()
}

impl Camera {
    pub fn update(&mut self, dt: f32, car: Option<Car>, fly: Option<(Vec3, FlySpeed)>) -> bool {
        let dt = dt.clamp(0.0, 0.1);
        let held = fly.is_some_and(|f| f.0 != Vec3::ZERO);
        self.fly_held = if held { self.fly_held + dt } else { 0.0 };
        let ramp = 0.3 + 0.7 * (self.fly_held / 1.0).min(1.0);
        let want = fly.map_or(Vec3::ZERO, |(d, speed)| {
            let (f, r) = (self.cur.dir(), self.cur.dir().cross(Vec3::Y).normalize_or_zero());
            (r * d.x + Vec3::Y * d.y + f * d.z).normalize_or_zero() * self.fly_speed * ramp * speed.factor()
        });
        self.fly_vel += (want - self.fly_vel) * damp(12.0, dt);
        if self.fly_vel.length_squared() > 1e-6 {
            if self.mode == Mode::Follow {
                self.leave_follow();
            }
            let d = self.fly_vel * dt;
            self.goal.pivot += d;
            self.cur.pivot += d;
        }
        let mut moving = self.fly_vel.length_squared() > 1e-6;
        match (self.mode, car) {
            (Mode::Follow, Some(c)) => {
                let fl = self.follow.as_mut().unwrap();
                let (view, blend) = fl.step(c, self.cam1, dt);
                let lens = self.fov_y + blend * (self.cam1.fov_y(c.vel.length() * 3.6) - self.fov_y);
                moving |= self.cur != view || self.lens != lens;
                self.lens = lens;
                self.cur = view;
                self.goal = self.cur;
            }
            _ => {
                moving |= self.lens != self.fov_y;
                self.lens = self.fov_y;
                let a = damp(self.rate, dt);
                let g = self.goal;
                let c = &mut self.cur;
                c.pivot += (g.pivot - c.pivot) * a;
                c.yaw += wrap(g.yaw - c.yaw) * a;
                c.pitch += (g.pitch - c.pitch) * a;
                c.distance = (c.distance.ln() + (g.distance.ln() - c.distance.ln()) * a).exp();
                let settled = c.pivot.distance(g.pivot) < 1e-3 * g.distance.max(1.0)
                    && wrap(g.yaw - c.yaw).abs() < 1e-4
                    && (g.pitch - c.pitch).abs() < 1e-4
                    && (c.distance / g.distance - 1.0).abs() < 1e-4;
                if settled {
                    *c = g;
                    self.rate = RATE;
                }
                moving |= !settled;
            }
        }
        moving
    }

    pub fn eye(&self) -> Vec3 {
        self.cur.eye()
    }

    fn proj(&self, aspect: f32) -> Mat4 {
        let near = (self.cur.distance * 0.01).clamp(0.05, 0.5);
        glam::camera::rh::proj::directx::perspective_infinite_reverse(self.lens, aspect.max(0.01), near)
    }

    pub fn view_proj(&self, aspect: f32) -> Mat4 {
        let eye = self.cur.eye();
        self.proj(aspect) * glam::camera::rh::view::look_at_mat4(eye, eye + self.cur.dir(), Vec3::Y)
    }

    pub fn view_proj_rel(&self, aspect: f32) -> (glam::DVec3, Mat4) {
        let eye = self.cur.eye();
        (
            eye.as_dvec3(),
            self.proj(aspect) * glam::camera::rh::view::look_at_mat4(Vec3::ZERO, self.cur.dir(), Vec3::Y),
        )
    }

    pub fn orbit(&mut self, d: Vec2) {
        self.orbit_about(d, None);
    }

    pub fn orbit_about(&mut self, d: Vec2, center: Option<Vec3>) {
        let (dy, dp) = (-d.x * 0.0055, d.y * 0.0055);
        if self.mode == Mode::Follow
            && let Some(f) = &mut self.follow
        {
            f.goal.x += dy;
            f.goal.y = (f.goal.y + dp).clamp(-0.8, 1.2);
            return;
        }
        let (yaw, pitch) = (self.goal.yaw, self.goal.pitch);
        self.goal.yaw += dy;
        self.goal.pitch = (pitch + dp).clamp(-PITCH_LIMIT, PITCH_LIMIT);
        if let Some(c) = center {
            let r = frame(self.goal.yaw, self.goal.pitch) * frame(yaw, pitch).inverse();
            self.goal.pivot = c + r * (self.goal.pivot - c);
        }
        self.direct();
    }

    fn direct(&mut self) {
        self.cur = self.goal;
        self.rate = RATE;
    }

    pub fn dolly_drag(&mut self, dy: f32, at: Option<Vec3>) {
        self.dolly(-dy / 25.0, at);
    }

    pub fn pan(&mut self, d: Vec2, h: f32) {
        if self.mode == Mode::Follow {
            self.leave_follow();
        }
        let v = self.goal;
        let f = v.dir();
        let right = f.cross(Vec3::Y).normalize_or_zero();
        let up = right.cross(f);
        let per_pt = 2.0 * v.distance * (self.fov_y * 0.5).tan() / h.max(1.0);
        self.goal.pivot += (-right * d.x + up * d.y) * per_pt;
        self.direct();
    }

    pub fn dolly(&mut self, steps: f32, at: Option<Vec3>) {
        let f = 0.88f32.powf(steps);
        if self.mode == Mode::Follow
            && let Some(fl) = &mut self.follow
        {
            fl.goal.z = (fl.goal.z * f).clamp(0.5, 20.0);
            return;
        }
        let v = self.goal;
        let raw = v.distance * f;
        if raw < 1.0 && steps > 0.0 && at.is_none() {
            self.goal.pivot += v.dir() * (v.distance - raw).max(0.25);
            self.direct();
            return;
        }
        let nd = raw.clamp(MIN_DIST, MAX_DIST);
        let f = nd / v.distance;
        if let Some(p) = at {
            self.goal.pivot = p + (v.pivot - p) * f;
        }
        self.goal.distance = nd;
        self.direct();
    }

    pub fn look(&mut self, d: Vec2) {
        if self.mode == Mode::Follow {
            self.leave_follow();
        }
        let eye = self.cur.eye();
        let mut v = self.cur;
        v.yaw -= d.x * 0.0035;
        v.pitch = (v.pitch + d.y * 0.0035).clamp(-PITCH_LIMIT, PITCH_LIMIT);
        v.distance = v.distance.clamp(1.0, 60.0);
        v.pivot = eye + v.dir() * v.distance;
        self.cur = v;
        self.goal = v;
    }

    pub fn fly_speed_steps(&mut self, steps: f32) {
        self.fly_speed = (self.fly_speed * 1.25f32.powf(steps)).clamp(0.5, 1000.0);
    }

    pub fn go(&mut self, v: View) {
        if self.mode == Mode::Follow {
            self.leave_follow();
        }
        self.goal = View {
            pitch: v.pitch.clamp(-PITCH_LIMIT, PITCH_LIMIT),
            distance: v.distance.clamp(MIN_DIST, MAX_DIST),
            ..v
        };
        self.goal.yaw = self.cur.yaw + wrap(self.goal.yaw - self.cur.yaw);
        self.rate = RATE_JUMP;
    }

    pub fn focus(&mut self, center: Vec3, radius: f32) {
        let d = (radius.max(1.0) / (self.fov_y * 0.5).sin()) * 1.1;
        self.go(View { pivot: center, distance: d.max(3.0), ..self.goal });
    }

    pub fn frame(&mut self, min: Vec3, max: Vec3) {
        let r = (max - min).length() * 0.5;
        self.go(View {
            pivot: (min + max) * 0.5,
            distance: (r / (self.fov_y * 0.5).tan()).clamp(20.0, MAX_DIST) * 0.95,
            pitch: 0.75,
            yaw: self.goal.yaw,
        });
    }

    pub fn axis_view(&mut self, yaw: f32, pitch: f32) {
        self.go(View { yaw, pitch, ..self.goal });
    }

    pub fn look_at(&mut self, eye: Vec3, target: Vec3) {
        self.set_follow(false);
        let d = target - eye;
        let distance = d.length().max(MIN_DIST);
        let d = d / distance;
        self.snap_to(View {
            pivot: target,
            yaw: d.x.atan2(d.z),
            pitch: (-d.y).clamp(-1.0, 1.0).asin(),
            distance,
        });
    }

    pub fn snap_to(&mut self, v: View) {
        self.goal = v;
        self.cur = v;
    }

    pub fn set_follow(&mut self, on: bool) {
        match on {
            true if self.mode != Mode::Follow => {
                self.mode = Mode::Follow;
                self.fly_vel = Vec3::ZERO;
                self.follow = Some(Follow { start: self.cur, elapsed: 0.0, goal: Vec3::Z, cur: Vec3::Z });
            }
            false if self.mode == Mode::Follow => self.leave_follow(),
            _ => {}
        }
    }

    fn leave_follow(&mut self) {
        self.mode = Mode::Free;
        self.follow = None;
        self.goal = self.cur;
        self.rate = RATE;
    }
}

impl Follow {
    fn step(&mut self, car: Car, cam: Cam1, dt: f32) -> (View, f32) {
        self.elapsed += dt;
        self.cur = self.cur.lerp(self.goal, damp(20.0, dt));
        if self.cur.distance_squared(self.goal) < 1e-8 {
            self.cur = self.goal;
        }
        let yaw = heading(car.forward) + self.cur.x;
        let grade = car.forward.y.clamp(-1.0, 1.0).asin();
        let pitch = (self.cur.y - grade).clamp(-1.1, 1.1);
        let basis = frame(yaw, pitch);
        // Desert's tail extends another 0.8 m behind the body origin.
        let back = cam.back + if car.model == gearbox_packs::assets::Car::Desert { 0.8 } else { 0.0 };
        let eye = car.pos + basis * Vec3::new(0.0, cam.height, -back) * self.cur.z;
        // Calibrated against the resting Cam 1 wheel bounds at 16:9. The sight
        // line is above the geometric target, keeping the road ahead visible.
        let aim = (cam.height - cam.target_height).atan2(cam.ahead + cam.back);
        let pitch = (pitch + aim - 5.0_f32.to_radians()).clamp(-PITCH_LIMIT, PITCH_LIMIT);
        let dir = frame(yaw, pitch) * Vec3::Z;
        let distance = cam.height.hypot(back) * self.cur.z;
        let view = View { pivot: eye + dir * distance, yaw, pitch, distance };
        let t = (self.elapsed / 0.32).min(1.0);
        if t == 1.0 {
            return (view, t);
        }
        let t = t * t * (3.0 - 2.0 * t);
        let v = self.start;
        (
            View {
                pivot: v.pivot.lerp(view.pivot, t),
                yaw: v.yaw + wrap(yaw - v.yaw) * t,
                pitch: v.pitch + (view.pitch - v.pitch) * t,
                distance: v.distance * (distance / v.distance).powf(t),
            },
            t,
        )
    }
}

pub fn project(vp: &Mat4, size: Vec2, p: Vec3) -> Option<Vec2> {
    let c = *vp * p.extend(1.0);
    if c.w <= 0.01 {
        return None;
    }
    let n = c.xyz() / c.w;
    Some(Vec2::new((n.x * 0.5 + 0.5) * size.x, (0.5 - n.y * 0.5) * size.y))
}

pub fn ray(vp: &Mat4, size: Vec2, s: Vec2) -> (Vec3, Vec3) {
    let inv = vp.inverse();
    let nx = s.x / size.x * 2.0 - 1.0;
    let ny = 1.0 - s.y / size.y * 2.0;
    let a = inv * glam::Vec4::new(nx, ny, 1.0, 1.0);
    let b = inv * glam::Vec4::new(nx, ny, 0.5, 1.0);
    let (a, b) = (a.xyz() / a.w, b.xyz() / b.w);
    (a, (b - a).normalize_or_zero())
}

pub fn ray_plane(o: Vec3, d: Vec3, p: Vec3, n: Vec3) -> Option<Vec3> {
    let den = d.dot(n);
    if den.abs() < 1e-6 {
        return None;
    }
    let t = (p - o).dot(n) / den;
    (t > 0.0).then(|| o + d * t)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn settle(c: &mut Camera, car: Option<Car>, fps: f32, secs: f32) {
        for _ in 0..(fps * secs) as usize {
            c.update(1.0 / fps, car, None);
        }
    }

    #[test]
    fn animated_jumps_are_frame_rate_independent() {
        let run = |fps: f32| {
            let mut c = Camera::default();
            c.snap_to(View { pivot: Vec3::ZERO, yaw: 0.0, pitch: 0.5, distance: 100.0 });
            c.go(View { pivot: Vec3::ZERO, yaw: 1.0, pitch: 0.5, distance: 100.0 });
            for _ in 0..(fps * 0.2).round() as usize {
                c.update(1.0 / fps, None, None);
            }
            c.cur.yaw
        };
        let (a, b) = (run(30.0), run(240.0));
        assert!((a - b).abs() < 0.02, "{a} vs {b}");
        assert!(a > 0.8 && a < 1.0, "most of the way after 0.2 s: {a}");
    }

    #[test]
    fn hand_moves_do_not_drift() {
        let mut c = Camera::default();
        c.snap_to(View { pivot: Vec3::ZERO, yaw: 0.0, pitch: 0.5, distance: 100.0 });
        c.orbit(Vec2::new(-200.0, 0.0));
        c.pan(Vec2::new(30.0, 0.0), 600.0);
        let shown = c.cur;
        assert_eq!(shown, c.goal);
        for _ in 0..60 {
            c.update(1.0 / 60.0, None, None);
        }
        assert_eq!(c.cur, shown);
    }

    #[test]
    fn dolly_keeps_the_point_under_the_cursor() {
        let mut c = Camera::default();
        c.snap_to(View { pivot: Vec3::ZERO, yaw: 0.0, pitch: 0.4, distance: 100.0 });
        let p = Vec3::new(20.0, 0.0, 30.0);
        let (eye0, dir0) = (c.goal.eye(), (p - c.goal.eye()).normalize());
        c.dolly(3.0, Some(p));
        let (eye1, dir1) = (c.goal.eye(), (p - c.goal.eye()).normalize());
        assert!(eye1.distance(p) < eye0.distance(p) * 0.8);
        assert!(dir0.dot(dir1) > 0.99999, "the point stays on the same ray");
        assert!(
            (c.goal.dir() - View { pivot: Vec3::ZERO, yaw: 0.0, pitch: 0.4, distance: 1.0 }.dir()).length()
                < 1e-6,
            "no rotation"
        );
    }

    #[test]
    fn follow_starts_from_the_shown_view_and_settles_behind_the_car() {
        let mut c = Camera::default();
        let start = View { pivot: Vec3::new(50.0, 10.0, 0.0), yaw: 2.0, pitch: 0.8, distance: 300.0 };
        c.snap_to(start);
        let car = Car {
            model: gearbox_packs::assets::Car::Sport,
            pos: Vec3::new(0.0, 0.0, 0.0),
            forward: Vec3::Z,
            vel: Vec3::ZERO,
        };
        c.update(1.0 / 120.0, Some(car), None);
        c.set_follow(true);
        c.update(1.0 / 120.0, Some(car), None);
        assert!(c.cur.pivot.distance(start.pivot) < 2.0, "{:?}", c.cur.pivot);
        assert!((c.cur.distance - 300.0).abs() < 30.0, "{}", c.cur.distance);
        settle(&mut c, Some(car), 120.0, 3.0);
        assert!(c.eye().distance(Vec3::new(0.0, 3.3, -5.0)) < 0.001);
        assert!(wrap(c.cur.yaw).abs() < 0.01);
        assert!((c.lens.to_degrees() - 75.0).abs() < 0.001);
        let vp = c.view_proj(16.0 / 9.0);
        for (z, y) in [(1.78, 0.643), (-1.21, 0.828)] {
            let axle = project(&vp, Vec2::ONE, Vec3::new(0.0, 0.35, z)).unwrap();
            assert!((axle.x - 0.5).abs() < 0.001 && (axle.y - y).abs() < 0.01, "{axle:?}");
        }
    }

    #[test]
    fn follow_tracks_steady_motion_without_lag() {
        let mut c = Camera::default();
        c.set_follow(true);
        let mut car = Car {
            model: gearbox_packs::assets::Car::Sport,
            pos: Vec3::ZERO,
            forward: Vec3::Z,
            vel: Vec3::new(0.0, 0.0, 80.0),
        };
        c.update(1.0 / 60.0, Some(car), None);
        c.set_follow(true);
        for _ in 0..600 {
            car.pos += car.vel / 60.0;
            c.update(1.0 / 60.0, Some(car), None);
        }
        let offset = Vec3::new(0.0, 3.3, -5.0);
        assert!(c.eye().distance(car.pos + offset) < 0.001);
        let paused = c.cur;
        settle(&mut c, Some(car), 60.0, 1.0);
        assert_eq!(c.cur, paused);
        car.pos = Vec3::new(900.0, 150.0, 3.0);
        c.update(1.0 / 60.0, Some(car), None);
        assert!(c.eye().distance(car.pos + offset) < 0.001);
    }

    #[test]
    fn cam1_follows_momentum_even_in_a_slide_but_ignores_suspension_jitter() {
        let mut car = Car {
            model: gearbox_packs::assets::Car::Sport,
            pos: Vec3::ZERO,
            forward: Vec3::Z,
            vel: Vec3::new(0.1, -0.4, -0.1),
        };
        assert!(car.direction().abs_diff_eq(Vec3::Z, 1e-5));
        car.vel = Vec3::new(24.0, 6.0, 0.0);
        assert!(car.direction().abs_diff_eq(car.vel.normalize(), 1e-5));
        car.vel = Vec3::new(0.001, 0.0, -3.5);
        let backing_up = car.direction();
        car.vel.x = -0.001;
        assert!(car.direction().dot(backing_up) > 0.999);
        car.vel = -20.0 * Vec3::Z;
        assert!(car.direction().abs_diff_eq(-Vec3::Z, 1e-5));
        let lens = Cam1::default();
        assert!((lens.fov_y(200.0).to_degrees() - 83.0).abs() < 0.001);
        assert_eq!(lens.fov_y(400.0), lens.fov_y(999.0));
    }

    #[test]
    fn fly_starts_slow_then_reaches_the_set_speed() {
        let mut c = Camera::default();
        c.snap_to(View { pivot: Vec3::ZERO, yaw: 0.0, pitch: 0.0, distance: 10.0 });
        c.fly_speed = 10.0;
        let step = |c: &mut Camera| c.update(1.0 / 120.0, None, Some((Vec3::Z, FlySpeed::Normal)));
        let e0 = c.eye();
        for _ in 0..30 {
            step(&mut c);
        }
        let tap = (c.eye() - e0).z;
        assert!(tap > 0.2 && tap < 1.2, "{tap}");
        for _ in 0..240 {
            step(&mut c);
        }
        let e1 = c.eye();
        step(&mut c);
        let v = (c.eye() - e1) * 120.0;
        assert!((v.z - 10.0).abs() < 0.1 && v.x.abs() < 1e-3, "{v:?}");
    }
}
