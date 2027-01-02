//! Thin Rust FFI bridge to the Blood `engine` package (`libgearbox.a`).

use std::ops::{Add, AddAssign, Index, Mul, Sub};
use std::sync::Arc;

use anyhow::{Result, bail};
use gearbox_ffi as ffi;
use gearbox_packs::assets::Car;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec3 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

impl Vec3 {
    pub const ZERO: Self = Self { x: 0.0, y: 0.0, z: 0.0 };

    pub const fn new(x: f32, y: f32, z: f32) -> Self {
        Self { x, y, z }
    }

    pub const fn to_array(self) -> [f32; 3] {
        [self.x, self.y, self.z]
    }

    pub fn dot(self, other: Self) -> f32 {
        self.x * other.x + self.y * other.y + self.z * other.z
    }
}

impl Index<usize> for Vec3 {
    type Output = f32;
    fn index(&self, i: usize) -> &f32 {
        match i {
            0 => &self.x,
            1 => &self.y,
            2 => &self.z,
            _ => panic!("Vec3 index {i} out of bounds"),
        }
    }
}

impl From<[f32; 3]> for Vec3 {
    fn from(a: [f32; 3]) -> Self {
        Self { x: a[0], y: a[1], z: a[2] }
    }
}

impl Add for Vec3 {
    type Output = Self;
    fn add(self, r: Self) -> Self {
        Self { x: self.x + r.x, y: self.y + r.y, z: self.z + r.z }
    }
}

impl AddAssign for Vec3 {
    fn add_assign(&mut self, r: Self) {
        self.x += r.x;
        self.y += r.y;
        self.z += r.z;
    }
}

impl Sub for Vec3 {
    type Output = Self;
    fn sub(self, r: Self) -> Self {
        Self { x: self.x - r.x, y: self.y - r.y, z: self.z - r.z }
    }
}

impl Mul<f32> for Vec3 {
    type Output = Self;
    fn mul(self, s: f32) -> Self {
        Self { x: self.x * s, y: self.y * s, z: self.z * s }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mat3 {
    pub rows: [Vec3; 3],
}

impl Default for Mat3 {
    fn default() -> Self {
        Self::IDENTITY
    }
}

impl Mat3 {
    pub const IDENTITY: Self = Self {
        rows: [Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, 0.0, 1.0)],
    };

    pub fn from_array(a: [f32; 9]) -> Self {
        Self {
            rows: [
                Vec3::new(a[0], a[1], a[2]),
                Vec3::new(a[3], a[4], a[5]),
                Vec3::new(a[6], a[7], a[8]),
            ],
        }
    }

    pub fn to_array(self) -> [f32; 9] {
        [
            self.rows[0].x, self.rows[0].y, self.rows[0].z,
            self.rows[1].x, self.rows[1].y, self.rows[1].z,
            self.rows[2].x, self.rows[2].y, self.rows[2].z,
        ]
    }

    pub fn col(self, c: usize) -> Vec3 {
        match c {
            0 => Vec3::new(self.rows[0].x, self.rows[1].x, self.rows[2].x),
            1 => Vec3::new(self.rows[0].y, self.rows[1].y, self.rows[2].y),
            _ => Vec3::new(self.rows[0].z, self.rows[1].z, self.rows[2].z),
        }
    }

    pub fn transpose(self) -> Self {
        Self { rows: [self.col(0), self.col(1), self.col(2)] }
    }

    pub fn abs(self) -> Self {
        Self {
            rows: [
                Vec3::new(self.rows[0].x.abs(), self.rows[0].y.abs(), self.rows[0].z.abs()),
                Vec3::new(self.rows[1].x.abs(), self.rows[1].y.abs(), self.rows[1].z.abs()),
                Vec3::new(self.rows[2].x.abs(), self.rows[2].y.abs(), self.rows[2].z.abs()),
            ],
        }
    }

    pub fn transpose_mul_vec(self, v: Vec3) -> Vec3 {
        Vec3::new(
            self.rows[0].x * v.x + self.rows[1].x * v.y + self.rows[2].x * v.z,
            self.rows[0].y * v.x + self.rows[1].y * v.y + self.rows[2].y * v.z,
            self.rows[0].z * v.x + self.rows[1].z * v.y + self.rows[2].z * v.z,
        )
    }
}

impl Mul<Vec3> for Mat3 {
    type Output = Vec3;
    fn mul(self, v: Vec3) -> Vec3 {
        Vec3::new(self.rows[0].dot(v), self.rows[1].dot(v), self.rows[2].dot(v))
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Quat {
    pub w: f32,
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

impl Quat {
    pub const fn new(w: f32, x: f32, y: f32, z: f32) -> Self {
        Self { w, x, y, z }
    }

    pub const fn to_array(self) -> [f32; 4] {
        [self.w, self.x, self.y, self.z]
    }

    pub fn to_mat3(self) -> Mat3 {
        let (w, x, y, z) = (self.w, self.x, self.y, self.z);
        let xx = x * x;
        let yy = y * y;
        let zz = z * z;
        let xy = x * y;
        let xz = x * z;
        let yz = y * z;
        let wx = w * x;
        let wy = w * y;
        let wz = w * z;
        Mat3 {
            rows: [
                Vec3::new(1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)),
                Vec3::new(2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)),
                Vec3::new(2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)),
            ],
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Iso {
    pub rot: Mat3,
    pub pos: Vec3,
}

impl Iso {
    pub const IDENTITY: Self = Self { rot: Mat3::IDENTITY, pos: Vec3::ZERO };

    pub fn new(rot: Mat3, pos: Vec3) -> Self {
        Self { rot, pos }
    }

    pub fn transform_point(self, p: Vec3) -> Vec3 {
        self.rot * p + self.pos
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Aabb {
    pub center: Vec3,
    pub half: Vec3,
}

impl Aabb {
    pub const fn new(center: Vec3, half: Vec3) -> Self {
        Self { center, half }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Controls {
    pub gas: f32,
    pub brake: f32,
    pub steer: f32,
}

impl Controls {
    pub fn bits(self) -> [u32; 3] {
        [self.gas.to_bits(), self.brake.to_bits(), self.steer.to_bits()]
    }
}

pub mod surface {
    pub const CONCRETE: u8 = 0;
    pub const PAVEMENT: u8 = 1;
    pub const GRASS: u8 = 2;
    pub const ICE: u8 = 3;
    pub const METAL: u8 = 4;
    pub const SAND: u8 = 5;
    pub const DIRT: u8 = 6;
    pub const TURBO: u8 = 7;
    pub const DIRT_ROAD: u8 = 8;
    pub const RUBBER: u8 = 9;
    pub const SLIDING_RUBBER: u8 = 10;
    pub const TEST: u8 = 11;
    pub const ROCK: u8 = 12;
    pub const WATER: u8 = 13;
    pub const WOOD: u8 = 14;
    pub const DANGER: u8 = 15;
    pub const ASPHALT: u8 = 16;
    pub const WET_DIRT_ROAD: u8 = 17;
    pub const WET_ASPHALT: u8 = 18;
    pub const WET_PAVEMENT: u8 = 19;
    pub const WET_GRASS: u8 = 20;
    pub const SNOW: u8 = 21;
    pub const RESONANT_METAL: u8 = 22;
    pub const TURBO_2: u8 = 26;
    pub const BUMPER: u8 = 27;
    pub const NOT_COLLIDABLE: u8 = 28;
    pub const FREE_WHEELING: u8 = 29;
    pub const TURBO_ROULETTE: u8 = 30;
    pub const METAL_TRANS: u8 = 32;
    pub const SLIDING_WOOD: u8 = 37;
    pub const TECH_MAGNETIC: u8 = 55;
    pub const TURBO_TECH_MAGNETIC: u8 = 56;
    pub const TURBO_2_TECH_MAGNETIC: u8 = 57;
    pub const TURBO_WOOD: u8 = 58;
    pub const TURBO_2_WOOD: u8 = 59;
    pub const FREE_WHEELING_TECH_MAGNETIC: u8 = 60;
    pub const FREE_WHEELING_WOOD: u8 = 61;
    pub const TECH_SUPER_MAGNETIC: u8 = 62;
    pub const TECH_MAGNETIC_ACCEL: u8 = 64;
    pub const METAL_FENCE: u8 = 65;
    pub const RUBBER_BAND: u8 = 68;
    pub const GRAVEL: u8 = 69;
    pub const NO_GRIP: u8 = 70;
    pub const NO_STEERING: u8 = 72;
    pub const NO_BRAKES: u8 = 73;
    pub const ROAD_ICE: u8 = 74;
    pub const ROAD_SYNTHETIC: u8 = 75;
    pub const PLASTIC: u8 = 77;
}

pub mod gameplay {
    pub const NONE: u8 = 0;
    pub const TURBO: u8 = 1;
    pub const TURBO_2: u8 = 2;
    pub const TURBO_ROULETTE: u8 = 3;
    pub const FREE_WHEELING: u8 = 4;
    pub const NO_GRIP: u8 = 5;
    pub const NO_STEERING: u8 = 6;
    pub const FORCE_ACCELERATION: u8 = 7;
    pub const RESET: u8 = 8;
    pub const SLOW_MOTION: u8 = 9;
    pub const BUMPER: u8 = 10;
    pub const BUMPER_2: u8 = 11;
    pub const REACTOR_BOOST_LEGACY: u8 = 12;
    pub const FRAGILE: u8 = 13;
    pub const REACTOR_BOOST_2_LEGACY: u8 = 14;
    pub const BOUNCY: u8 = 15;
    pub const NO_BRAKES: u8 = 16;
    pub const CRUISE: u8 = 17;
    pub const REACTOR_BOOST_ORIENTED: u8 = 18;
    pub const REACTOR_BOOST_2_ORIENTED: u8 = 19;
    pub const VEHICLE_TRANSFORM_RESET: u8 = 20;
    pub const VEHICLE_TRANSFORM_CAR_SNOW: u8 = 21;
    pub const VEHICLE_TRANSFORM_CAR_RALLY: u8 = 22;
    pub const VEHICLE_TRANSFORM_CAR_DESERT: u8 = 23;
}

pub mod consumer {
    use super::Vec3;

    #[derive(Clone, Copy, Debug, Default, PartialEq)]
    pub struct PhysicalTriangle {
        pub v: [[f32; 3]; 3],
        pub surface: u8,
        pub gameplay: u8,
    }

    #[derive(Clone, Copy, Debug, Default, PartialEq)]
    pub struct EffectTrigger {
        pub effect: u8,
        pub direction: Vec3,
        pub min: [f32; 3],
        pub max: [f32; 3],
    }
}

pub mod collision {
    use super::Vec3;

    #[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
    pub struct ItemEvents(pub u32);

    impl ItemEvents {
        pub const CONTACT_TIME: Self = Self(1);
        pub fn contains(self, other: Self) -> bool {
            (self.0 & other.0) == other.0
        }
    }

    #[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
    pub struct Lists(pub u32);

    impl Lists {
        pub const SURFACES: Self = Self(1);
    }

    #[derive(Clone, Copy, Debug, Default)]
    pub struct QueryFilter {
        pub lists: Lists,
        pub layers: u32,
    }

    #[derive(Clone, Copy, Debug, Default)]
    pub struct Ray {
        pub origin: Vec3,
        pub direction: Vec3,
    }

    #[derive(Clone, Copy, Debug, Default)]
    pub struct RayHit {
        pub fraction: f32,
        pub normal: Vec3,
    }
}

pub mod race {
    use super::Iso;

    pub const NO_RUN: u32 = 0xffff_ffff;

    pub mod replay {
        use crate::Controls;

        const INPUT_EPSILON: f32 = 0.00001;

        #[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
        pub struct InputBits(pub u32);

        impl InputBits {
            pub const REPLAY: Self = Self(2);

            pub fn packed(self, buttons: u32) -> u64 {
                let bits = self.0;
                let signed = (((bits << 21) as i32) >> 28) as u32;
                let low = bits & 16
                    | (signed & 15) << 27
                    | (buttons & 0x3f_ffff) << 5
                    | bits & 15
                    | (bits >> 5) << 31;
                let high = (((bits >> 12) & 1) * 2) | (bits >> 6) & 1;
                (high as u64) << 32 | low as u64
            }
        }

        #[derive(Clone, Copy, Debug, Default, PartialEq)]
        pub struct InputState {
            pub bits: InputBits,
            pub axes: [f32; 4],
            pub shorts: [u16; 2],
            pub buttons: u32,
        }

        impl InputState {
            pub fn from_packed_bits(packed: u64) -> Self {
                let low = packed as u32;
                let bits = low & 31
                    | (low >> 26) & 32
                    | ((packed >> 32) as u32 & 1) << 6
                    | (low >> 20) & 0x780
                    | ((packed >> 33) as u32 & 1) << 12;
                Self {
                    bits: InputBits(bits),
                    buttons: (low >> 5) & 0x3f_ffff,
                    ..Default::default()
                }
            }

            pub fn same(&self, other: &Self) -> bool {
                let maxss = |a: f32, b: f32| if a > b { a } else { b };
                self.bits.packed(self.buttons) == other.bits.packed(other.buttons)
                    && self.shorts == other.shorts
                    && self.axes.iter().zip(other.axes).all(|(&left, right)| {
                        let limit = maxss(1.0, maxss(left.abs(), right.abs())) * INPUT_EPSILON;
                        limit >= (left - right).abs()
                    })
            }
        }

        impl From<Controls> for InputState {
            fn from(c: Controls) -> Self {
                Self {
                    bits: InputBits::REPLAY,
                    axes: [c.steer, c.gas, c.brake, 0.0],
                    ..Default::default()
                }
            }
        }
    }

    #[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
    pub struct WaypointFlags(pub u32);

    impl WaypointFlags {
        pub const SPAWN: Self = Self(1);
        pub const SPECIAL: Self = Self(2);
        pub const CHECKPOINT: Self = Self(0x80);
        pub const GOAL: Self = Self(0x100);

        pub fn contains(self, other: Self) -> bool {
            (self.0 & other.0) == other.0
        }

        pub fn counts(self) -> bool {
            (self.0 & (Self::CHECKPOINT.0 | Self::GOAL.0)) != 0
        }
    }

    #[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
    pub enum Mode {
        #[default]
        Free,
        Race,
        Laps,
        Disabled,
    }

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    enum WaypointKind {
        Ignored,
        Checkpoint,
        Lap,
        Finish,
    }

    #[derive(Clone, Debug, Default, PartialEq, Eq)]
    pub struct RaceState {
        pub checkpoints: Vec<u32>,
        pub laps: u32,
        pub finish: Option<u32>,
    }

    #[derive(Clone, Copy, Debug, Default)]
    pub struct RaceWaypoint {
        pub flags: WaypointFlags,
        pub group: u32,
        pub order: u32,
        pub pose: Iso,
        pub respawn_pose: Iso,
        pub linked: bool,
        pub respawn: bool,
    }

    #[derive(Clone, Debug, Default)]
    pub struct Rules {
        pub mode: Mode,
        pub checkpoints_per_lap: u32,
        pub lap_race: bool,
        pub laps: u32,
        pub waypoints: Vec<RaceWaypoint>,
        pub clear_untouched: bool,
    }

    #[derive(Clone, Copy, Debug, Default)]
    pub struct Player {
        pub race_run: u32,
        pub lap_run: u32,
    }

    #[derive(Clone, Debug, Default)]
    pub struct WaypointState {
        pub arrays: [Vec<u64>; 2],
        pub pairs: [[u32; 2]; 4],
    }

    #[derive(Clone, Debug, Default)]
    pub struct Racer {
        pub player: Player,
        pub controller: Option<()>,
        pub waypoints: WaypointState,
        pub saved_waypoints: WaypointState,
        pub open_lap: Option<usize>,
        pub closed_lap: Option<usize>,
        pub timed_events: [u32; 8],
    }

    #[derive(Clone, Copy, Debug, Default)]
    pub struct RaceRun {
        pub id: u32,
        pub finish: u32,
        pub start: u32,
    }

    #[derive(Clone, Copy, Debug, Default)]
    pub struct IdSequence {
        pub owner: u32,
        pub first: u32,
        pub second: u32,
        pub first_limit: u32,
        pub second_limit: u32,
        pub used: u32,
    }

    #[derive(Clone, Copy, Debug, Default)]
    pub struct Entry {
        pub time: u32,
        pub waypoint: u32,
    }

    #[derive(Clone, Debug, Default)]
    pub struct Chunk {
        pub run: u32,
        pub entries: Vec<Entry>,
    }

    #[derive(Clone, Debug, Default)]
    pub struct Store {
        pub runs: Vec<RaceRun>,
        pub chunks: Vec<Chunk>,
        pub ids: Vec<IdSequence>,
    }

    impl Store {
        fn run(&self, id: u32) -> Option<&RaceRun> {
            self.runs.iter().find(|r| r.id == id)
        }

        fn entries(&self, run: u32) -> Vec<Entry> {
            let mut out = Vec::new();
            for ch in &self.chunks {
                if ch.run != run {
                    continue;
                }
                for &e in &ch.entries {
                    if e.time == NO_RUN {
                        break;
                    }
                    out.push(e);
                }
            }
            out
        }

        fn entry_count(&self, run: u32) -> u32 {
            self.entries(run).len() as u32
        }

        fn record(&mut self, runs: [u32; 2], entry: Entry, finish: bool) {
            for r in runs {
                if r == NO_RUN {
                    continue;
                }
                if let Some(ch) = self.chunks.iter_mut().rev().find(|c| c.run == r) {
                    ch.entries.push(entry);
                } else {
                    self.chunks.push(Chunk { run: r, entries: vec![entry] });
                }
                if finish
                    && let Some(rr) = self.runs.iter_mut().find(|x| x.id == r)
                {
                    rr.finish = entry.time;
                }
            }
        }

        fn alloc_id(&mut self) -> u32 {
            if let Some(seq) = self.ids.first_mut() {
                let id = seq.first + seq.used;
                seq.used += 1;
                id
            } else {
                self.runs.iter().map(|r| r.id).max().unwrap_or(0) + 1
            }
        }
    }

    #[derive(Clone, Debug, Default)]
    pub struct Race {
        pub rules: Rules,
        pub players: Vec<Racer>,
        pub store: Store,
    }

    impl Race {
        fn waypoint_kind(&self, racer: &Racer, waypoint: u32) -> WaypointKind {
            match self.rules.mode {
                Mode::Free => return WaypointKind::Checkpoint,
                Mode::Disabled => return WaypointKind::Ignored,
                _ => {}
            }
            if let Some(run) = self.store.run(racer.player.race_run)
                && run.finish != NO_RUN
            {
                return WaypointKind::Ignored;
            }
            let mark = &self.rules.waypoints[waypoint as usize];
            if !mark.flags.contains(WaypointFlags::GOAL) {
                for e in self.store.entries(racer.player.lap_run) {
                    if self.rules.waypoints[e.waypoint as usize].group == mark.group {
                        return WaypointKind::Ignored;
                    }
                }
                return WaypointKind::Checkpoint;
            }
            if self.store.entry_count(racer.player.lap_run) < self.rules.checkpoints_per_lap {
                return WaypointKind::Ignored;
            }
            if !self.rules.lap_race || self.rules.laps == 0 {
                return WaypointKind::Finish;
            }
            if self.rules.mode == Mode::Laps {
                return WaypointKind::Lap;
            }
            let count = self.store.entry_count(racer.player.race_run);
            let per_lap = self.rules.checkpoints_per_lap.wrapping_add(1);
            let done = (count / per_lap).min(self.rules.laps - 1);
            if done + 1 >= self.rules.laps { WaypointKind::Finish } else { WaypointKind::Lap }
        }

        pub fn waypoint(&mut self, index: usize, _vehicle: Option<&mut ()>, waypoint: u32, time: u32) {
            let Some(mark) = self.rules.waypoints.get(waypoint as usize) else {
                return;
            };
            if !mark.linked || index >= self.players.len() {
                return;
            }
            let kind = self.waypoint_kind(&self.players[index], waypoint);
            if kind == WaypointKind::Ignored {
                return;
            }
            let race_run = self.players[index].player.race_run;
            let lap_run = self.players[index].player.lap_run;
            if self.rules.mode != Mode::Free {
                self.store.record(
                    [race_run, lap_run],
                    Entry { time, waypoint },
                    kind == WaypointKind::Finish,
                );
                if kind == WaypointKind::Lap {
                    let next_id = self.store.alloc_id();
                    self.store.runs.push(RaceRun { id: next_id, finish: NO_RUN, start: (time / 10) * 10 });
                    self.players[index].player.lap_run = next_id;
                }
            }
        }

        pub fn state(&self, player: usize) -> Option<RaceState> {
            let slot = self.players.get(player)?;
            let run_id = slot.player.race_run;
            if run_id == NO_RUN {
                return Some(RaceState::default());
            }
            let run_rec = self.store.run(run_id);
            let start = run_rec.map_or(0, |r| r.start);
            let mut checkpoints = Vec::new();
            let mut laps = 0u32;
            let mut finish = run_rec
                .and_then(|r| (r.finish != NO_RUN).then(|| r.finish.wrapping_sub(start)));
            let target_laps = if self.rules.lap_race { self.rules.laps.max(1) } else { 1 };
            for ch in &self.store.chunks {
                if ch.run != run_id {
                    continue;
                }
                for e in &ch.entries {
                    if e.time == NO_RUN {
                        break;
                    }
                    checkpoints.push(e.time.wrapping_sub(start));
                    if let Some(wp) = self.rules.waypoints.get(e.waypoint as usize)
                        && wp.flags.contains(WaypointFlags::GOAL)
                    {
                        laps += 1;
                        if run_rec.is_none() && laps >= target_laps {
                            finish = Some(e.time.wrapping_sub(start));
                        }
                    }
                }
            }
            Some(RaceState { checkpoints, laps, finish })
        }
    }
}

pub mod vehicle {
    use super::Vec3;

    pub mod effects {
        #[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
        pub struct ActiveEffects(pub u16);

        impl ActiveEffects {
            pub const REACTOR_UP: Self = Self(1);
            pub const REACTOR_DOWN: Self = Self(2);
            pub const REACTOR_2_UP: Self = Self(4);
            pub const REACTOR_2_DOWN: Self = Self(8);
            pub const TURBO: Self = Self(16);
            pub const TURBO_2: Self = Self(32);
            pub const ENGINE_OFF: Self = Self(64);
            pub const FULL_THROTTLE: Self = Self(128);
            pub const NO_BRAKES: Self = Self(256);
            pub const NO_STEERING: Self = Self(512);
            pub const NO_GRIP: Self = Self(1024);
            pub const FRAGILE: Self = Self(2048);
            pub const CRUISE: Self = Self(4096);
            pub const SLOW_MOTION: Self = Self(8192);

            pub fn contains(self, other: Self) -> bool {
                (self.0 & other.0) == other.0
            }

            pub fn is_empty(self) -> bool {
                self.0 == 0
            }

            pub fn names(self) -> impl Iterator<Item = &'static str> {
                const TABLE: [(ActiveEffects, &str); 14] = [
                    (ActiveEffects::REACTOR_UP, "Reactor up"),
                    (ActiveEffects::REACTOR_DOWN, "Reactor down"),
                    (ActiveEffects::REACTOR_2_UP, "Reactor 2 up"),
                    (ActiveEffects::REACTOR_2_DOWN, "Reactor 2 down"),
                    (ActiveEffects::TURBO, "Turbo"),
                    (ActiveEffects::TURBO_2, "Turbo 2"),
                    (ActiveEffects::ENGINE_OFF, "Engine off"),
                    (ActiveEffects::FULL_THROTTLE, "Full throttle"),
                    (ActiveEffects::NO_BRAKES, "No brakes"),
                    (ActiveEffects::NO_STEERING, "No steering"),
                    (ActiveEffects::NO_GRIP, "No grip"),
                    (ActiveEffects::FRAGILE, "Fragile"),
                    (ActiveEffects::CRUISE, "Cruise"),
                    (ActiveEffects::SLOW_MOTION, "Slow-mo"),
                ];
                TABLE.into_iter().filter(move |(flag, _)| self.contains(*flag)).map(|(_, name)| name)
            }
        }
    }

    pub mod forces {
        pub mod common {
            #[derive(Clone, Copy, Debug, PartialEq, Eq)]
            pub enum PedalMode {
                Free,
                Cut,
                Full,
                Reserved,
            }
        }
    }

    #[derive(Clone, Copy, Debug, Default)]
    pub struct BrakeHistory {
        pub count: u32,
    }

    #[derive(Clone, Copy, Debug, Default)]
    pub struct WheelPose {
        pub transform: super::Iso,
    }

    #[derive(Clone, Copy, Debug, Default)]
    pub struct Wheel {
        pub contact: u32,
        pub material: u8,
        pub slipping: u32,
        pub slip: f32,
        pub spin_angle: f32,
        pub spin: f32,
        pub steering_angle: f32,
        pub suspension_length: f32,
        pub suspension_rate: f32,
        pub drive_coefficient: f32,
        pub effect_level: f32,
        pub contact_normal_x: f32,
        pub contact_normal_y: f32,
        pub contact_normal_z: f32,
    }

    #[derive(Clone, Copy, Debug, Default)]
    pub struct VehicleControls {
        pub steer: f32,
        pub gas: f32,
        pub brake: f32,
    }

    #[derive(Clone, Debug, Default)]
    pub struct Vehicle {
        pub pos: Vec3,
        pub rpm: f32,
        pub gear: u32,
        pub model_choice: u8,
        pub turbo_active: u32,
        pub turbo_end: u32,
        pub turbo_duration_ms: u32,
        pub boost_level: u32,
        pub level_power_scale: f32,
        pub steering: f32,
        pub gearbox_state: u32,
        pub shift_remaining: f32,
        pub reversing: u32,
        pub grip_meter: f32,
        pub special_grip_blend: f32,
        pub drift_thrust_scale: f32,
        pub drift_direction: i32,
        pub drift_yaw_state: i32,
        pub slip_armed: u32,
        pub in_water: u32,
        pub immersion: f32,
        pub forced_speed: f32,
        pub forced_speed_integer: u32,
        pub steering_scale: f32,
        pub grip_scale: f32,
        pub vehicle_effect_speed_scale: f32,
        pub gravity_effect_scale: f32,
        pub drift_release_begin: u32,
        pub drift_thrust_begin: u32,
        pub thrust_boost_until: u32,
        pub special_grip_blend_active: u32,
        pub body_contact: u32,
        pub brake_history: BrakeHistory,
        pub controls: VehicleControls,
        pub wheel_layers: [f32; 4],
        pub ground_pull_duration_ms: u32,
        pub boost_last_contact: u32,
        pub frozen_until: u32,
        pub wheels: [Wheel; 4],
        pub wheel_poses: [WheelPose; 4],
        pub surface_contact_effect: u8,
        pub(crate) effect_cut: bool,
        pub(crate) effect_flag_8: bool,
        pub(crate) effect_flag_4: bool,
        pub(crate) effect_flag_16: bool,
        pub(crate) level_power_cached: f32,
    }

    impl Vehicle {
        pub fn effect_mode_is(&self, mode: forces::common::PedalMode) -> bool {
            matches!(mode, forces::common::PedalMode::Cut) && self.effect_cut
        }

        pub fn has_effect_flag(&self, bit: u8) -> bool {
            match bit {
                4 => self.effect_flag_4,
                8 => self.effect_flag_8,
                16 => self.effect_flag_16,
                _ => false,
            }
        }

        pub fn level_power(&self, _tuning: &super::session::Tuning) -> f32 {
            self.level_power_cached
        }
    }
}

pub mod session {
    use super::*;

    #[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
    pub struct Clock {
        pub start: u32,
        pub now: u32,
        pub race_ms: i32,
    }

    impl Clock {
        pub fn new(t0: i32) -> Result<Self> {
            ffi::ensure_thread();
            let mut start = 0u32;
            let mut now = 0u32;
            let mut race_ms = 0i32;
            if unsafe { ffi::gb_clock_new(t0, &mut start, &mut now, &mut race_ms) } {
                Ok(Self { start, now, race_ms })
            } else {
                bail!("invalid clock start {t0}")
            }
        }
    }

    #[derive(Clone, Copy, Debug, Default)]
    pub struct Tuning {
        pub suspension_rest_length: f32,
        pub level_power_base: f32,
    }

    #[derive(Clone, Copy, Debug, Default)]
    pub struct WheelGeometry {
        pub anchor: Vec3,
    }

    #[derive(Clone, Copy, Debug, Default)]
    pub struct ForceGeometry {
        pub wheels: [WheelGeometry; 4],
    }

    #[derive(Clone, Copy, Debug, Default)]
    pub struct VehicleAssets {
        pub tuning: Tuning,
        pub geometry: ForceGeometry,
    }

    #[derive(Clone, Copy, Debug, Default)]
    pub struct VehicleModel {
        pub car: Car,
        pub assets: VehicleAssets,
    }

    #[derive(Clone, Debug, Default)]
    pub struct SessionConfig {
        pub initial_pose: Iso,
        pub(crate) active_model: VehicleModel,
    }

    impl SessionConfig {
        pub fn model(&self, _choice: u8) -> &VehicleModel {
            &self.active_model
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct BodyState {
    pub rot: Mat3,
    pub pos: Vec3,
    pub quat: Quat,
    pub vel: Vec3,
    pub ang_vel: Vec3,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct StaticItem {
    pub shape: u32,
    pub flags: collision::ItemEvents,
    pub iso: Iso,
}

#[derive(Clone, Debug, Default)]
pub struct StaticTreeBounds {
    pub bounds: Aabb,
}

#[derive(Clone, Debug, Default)]
pub struct StaticWorld {
    pub tree: StaticTreeBounds,
    pub items: Vec<StaticItem>,
}

#[derive(Clone, Debug, Default)]
pub struct WorldView {
    pub statics: StaticWorld,
}

struct SessionHandle(std::sync::Mutex<u64>);

impl Drop for SessionHandle {
    fn drop(&mut self) {
        let h = *self.0.get_mut().unwrap();
        if h != 0 {
            ffi::ensure_thread();
            unsafe { ffi::gb_session_drop(h) };
        }
    }
}

pub struct Session {
    handle: u64,
    base_cache: std::sync::OnceLock<Arc<SessionHandle>>,
    pub seed: Option<u32>,
    synced_seed: Option<u32>,
    pub input: race::replay::InputState,
    pub applied: Controls,
    pub clock: session::Clock,
    pub config: session::SessionConfig,
    pub race: race::Race,
    pub world: WorldView,
    body_cache: BodyState,
    vehicle_cache: vehicle::Vehicle,
    effects_cache: vehicle::effects::ActiveEffects,
    respawn_count_cache: u32,
    frame_cache: ffi::GbFrame,
}

// Safety: Blood `std.hot.try_box_new_shared` boxes are cross-thread safe when exclusively owned by one Rust Session.
unsafe impl Send for Session {}
unsafe impl Sync for Session {}

impl Drop for Session {
    fn drop(&mut self) {
        if self.handle != 0 {
            ffi::ensure_thread();
            unsafe { ffi::gb_session_drop(self.handle) };
        }
    }
}

impl Clone for Session {
    fn clone(&self) -> Self {
        ffi::ensure_thread();
        let h = unsafe { ffi::gb_session_clone(self.handle) };
        assert!(h != 0, "gb_session_clone failed");
        Self {
            handle: h,
            base_cache: std::sync::OnceLock::new(),
            seed: self.seed,
            synced_seed: self.synced_seed,
            input: self.input,
            applied: self.applied,
            clock: self.clock,
            config: self.config.clone(),
            race: self.race.clone(),
            world: self.world.clone(),
            body_cache: self.body_cache,
            vehicle_cache: self.vehicle_cache.clone(),
            effects_cache: self.effects_cache,
            respawn_count_cache: self.respawn_count_cache,
            frame_cache: self.frame_cache,
        }
    }
}

impl Session {
    #[doc(hidden)]
    pub fn from_handle(handle: u64) -> Self {
        ffi::ensure_thread();
        let mut has_seed = false;
        let seed_val = unsafe { ffi::gb_session_get_seed(handle, &mut has_seed) };
        let seed = has_seed.then_some(seed_val);
        let mut pose12 = ffi::GbPose12::default();
        unsafe { ffi::gb_session_initial_pose(handle, &mut pose12) };
        let initial_pose = Iso::new(
            Mat3::from_array([
                pose12.m[0], pose12.m[1], pose12.m[2],
                pose12.m[3], pose12.m[4], pose12.m[5],
                pose12.m[6], pose12.m[7], pose12.m[8],
            ]),
            Vec3::new(pose12.m[9], pose12.m[10], pose12.m[11]),
        );
        let mut b6 = ffi::GbBounds6::default();
        unsafe { ffi::gb_session_static_bounds(handle, &mut b6) };
        let bounds = Aabb::new(
            Vec3::new(b6.b[0], b6.b[1], b6.b[2]),
            Vec3::new(b6.b[3], b6.b[4], b6.b[5]),
        );
        let mut s = Self {
            handle,
            base_cache: std::sync::OnceLock::new(),
            seed,
            synced_seed: seed,
            input: race::replay::InputState::default(),
            applied: Controls::default(),
            clock: session::Clock::default(),
            config: session::SessionConfig { initial_pose, active_model: session::VehicleModel::default() },
            race: race::Race::default(),
            world: WorldView {
                statics: StaticWorld { tree: StaticTreeBounds { bounds }, items: Vec::new() },
            },
            body_cache: BodyState::default(),
            vehicle_cache: vehicle::Vehicle::default(),
            effects_cache: vehicle::effects::ActiveEffects::default(),
            respawn_count_cache: 0,
            frame_cache: ffi::GbFrame::default(),
        };
        s.refresh_all();
        s
    }

    #[doc(hidden)]
    pub fn handle(&self) -> u64 {
        self.handle
    }

    #[doc(hidden)]
    pub fn sync_seed_to_blood(&mut self) {
        if self.seed != self.synced_seed {
            ffi::ensure_thread();
            unsafe { ffi::gb_session_set_seed(self.handle, self.seed.is_some(), self.seed.unwrap_or(0)) };
            self.synced_seed = self.seed;
        }
    }

    #[doc(hidden)]
    pub fn refresh_all(&mut self) {
        self.refresh_state();
        self.refresh_race();
    }

    fn refresh_state(&mut self) {
        ffi::ensure_thread();
        let mut ns = ffi::GbNetState::default();
        unsafe { ffi::gb_session_net_state(self.handle, &mut ns) };
        let mut fr = ffi::GbFrame::default();
        unsafe { ffi::gb_session_frame(self.handle, &mut fr) };
        let mut app = ffi::GbControls::default();
        unsafe { ffi::gb_session_applied(self.handle, &mut app) };
        self.applied = Controls { gas: app.gas, brake: app.brake, steer: app.steer };
        let mut inp = ffi::GbInputState::default();
        unsafe { ffi::gb_session_input(self.handle, &mut inp) };
        self.input = race::replay::InputState {
            bits: race::replay::InputBits(inp.bits),
            axes: inp.axes,
            shorts: inp.shorts,
            buttons: inp.buttons,
        };
        self.frame_cache = fr;
        self.clock.now = ns.clock_now;
        self.clock.race_ms = ns.race_ms;
        self.body_cache = BodyState {
            rot: Mat3::from_array(ns.body.rot),
            pos: Vec3::from(ns.body.pos),
            quat: Quat::new(ns.body.quat[0], ns.body.quat[1], ns.body.quat[2], ns.body.quat[3]),
            vel: Vec3::from(ns.body.vel),
            ang_vel: Vec3::from(ns.body.ang_vel),
        };
        self.effects_cache = vehicle::effects::ActiveEffects(fr.effects);
        self.respawn_count_cache = ns.respawn_count;
        let mut wheels = [vehicle::Wheel::default(); 4];
        let mut wheel_poses = [vehicle::WheelPose::default(); 4];
        let mut wheel_geom = [session::WheelGeometry::default(); 4];
        let mut wheel_layers = [0.0f32; 4];
        for i in 0..4 {
            let nw = ns.wheels[i];
            let fw = fr.wheels[i];
            wheels[i] = vehicle::Wheel {
                contact: u32::from(nw.contact),
                material: nw.material,
                slipping: u32::from(nw.slipping),
                slip: nw.slip,
                spin_angle: fw.spin,
                spin: nw.spin,
                steering_angle: nw.steering_angle,
                suspension_length: nw.suspension_length,
                suspension_rate: nw.suspension_rate,
                drive_coefficient: nw.drive_coefficient,
                effect_level: nw.effect_level,
                contact_normal_x: nw.contact_normal[0],
                contact_normal_y: nw.contact_normal[1],
                contact_normal_z: nw.contact_normal[2],
            };
            wheel_poses[i].transform.pos = Vec3::from(fw.position);
            // Anchor y reconstructed so `position.y - anchor.y == fw.travel`.
            wheel_geom[i].anchor.y = fw.position[1] - fw.travel;
            wheel_layers[i] = nw.wheel_layer;
        }
        self.vehicle_cache = vehicle::Vehicle {
            pos: Vec3::from(ns.vehicle_pos),
            rpm: ns.rpm,
            gear: u32::from(ns.gear),
            model_choice: ns.model_choice,
            turbo_active: u32::from(ns.turbo_active),
            turbo_end: ns.turbo_end,
            turbo_duration_ms: ns.turbo_duration_ms,
            boost_level: u32::from(ns.boost_level),
            level_power_scale: ns.level_power_scale,
            steering: ns.steering,
            gearbox_state: u32::from(ns.gearbox_state),
            shift_remaining: ns.shift_remaining,
            reversing: u32::from(ns.reversing),
            grip_meter: ns.grip_meter,
            special_grip_blend: ns.special_grip_blend,
            drift_thrust_scale: ns.drift_thrust_scale,
            drift_direction: i32::from(ns.drift_direction),
            drift_yaw_state: i32::from(ns.drift_yaw_state),
            slip_armed: u32::from(ns.slip_armed),
            in_water: u32::from(ns.in_water),
            immersion: ns.immersion,
            forced_speed: ns.forced_speed,
            forced_speed_integer: u32::from(ns.forced_speed_active),
            steering_scale: ns.steering_scale,
            grip_scale: ns.grip_scale,
            vehicle_effect_speed_scale: ns.vehicle_effect_speed_scale,
            gravity_effect_scale: ns.gravity_effect_scale,
            drift_release_begin: ns.drift_release_begin,
            drift_thrust_begin: ns.drift_thrust_begin,
            thrust_boost_until: ns.thrust_boost_until,
            special_grip_blend_active: u32::from(ns.special_grip_blend_active),
            body_contact: u32::from(ns.body_contact),
            brake_history: vehicle::BrakeHistory { count: ns.brake_history_count },
            controls: vehicle::VehicleControls {
                steer: ns.controls_steer,
                gas: ns.controls_gas,
                brake: ns.controls_brake,
            },
            wheel_layers,
            ground_pull_duration_ms: ns.ground_pull_duration_ms,
            boost_last_contact: ns.boost_last_contact,
            frozen_until: ns.frozen_until,
            wheels,
            wheel_poses,
            surface_contact_effect: 0,
            effect_cut: ns.effect_cut != 0,
            effect_flag_8: ns.effect_flag_8 != 0,
            effect_flag_4: ns.effect_flag_4 != 0,
            effect_flag_16: ns.effect_flag_16 != 0,
            level_power_cached: ns.level_power,
        };
        self.config.active_model = session::VehicleModel {
            car: Car::from_u8(ns.car_id),
            assets: session::VehicleAssets {
                tuning: session::Tuning {
                    suspension_rest_length: ns.suspension_rest_length,
                    level_power_base: ns.level_power_base,
                },
                geometry: session::ForceGeometry { wheels: wheel_geom },
            },
        };
    }

    fn refresh_race(&mut self) {
        ffi::ensure_thread();
        let buf_h = unsafe { ffi::gb_session_race_bin(self.handle) };
        let raw = ffi::take_buf(buf_h);
        let mut r = ffi::BinReader::new(&raw);
        let Ok(lap_race) = r.bool() else { return };
        let Ok(laps) = r.u32() else { return };
        let Ok(checkpoints_per_lap) = r.u32() else { return };
        let Ok(n_wp) = r.u32() else { return };
        let mut waypoints = Vec::with_capacity(n_wp as usize);
        for _ in 0..n_wp {
            let Ok(linked) = r.bool() else { return };
            let Ok(flags) = r.u32() else { return };
            let Ok(group) = r.u32() else { return };
            let Ok(order) = r.u32() else { return };
            let mut rot = [0.0f32; 9];
            for x in &mut rot {
                let Ok(v) = r.f32() else { return };
                *x = v;
            }
            let (Ok(px), Ok(py), Ok(pz)) = (r.f32(), r.f32(), r.f32()) else { return };
            waypoints.push(race::RaceWaypoint {
                linked,
                flags: race::WaypointFlags(flags),
                group,
                order,
                pose: Iso::new(Mat3::from_array(rot), Vec3::new(px, py, pz)),
                respawn_pose: Iso::IDENTITY,
                respawn: false,
            });
        }
        let Ok(n_pl) = r.u32() else { return };
        let mut players = Vec::with_capacity(n_pl as usize);
        for _ in 0..n_pl {
            let (Ok(race_run), Ok(lap_run)) = (r.u32(), r.u32()) else { return };
            players.push(race::Racer {
                player: race::Player { race_run, lap_run },
                ..Default::default()
            });
        }
        let Ok(n_ch) = r.u32() else { return };
        let mut chunks = Vec::with_capacity(n_ch as usize);
        for _ in 0..n_ch {
            let (Ok(run), Ok(ne)) = (r.u32(), r.u32()) else { return };
            let mut entries = Vec::with_capacity(ne as usize);
            for _ in 0..ne {
                let (Ok(time), Ok(waypoint)) = (r.u32(), r.u32()) else { return };
                entries.push(race::Entry { time, waypoint });
            }
            chunks.push(race::Chunk { run, entries });
        }
        self.race = race::Race {
            rules: race::Rules {
                mode: race::Mode::Race,
                checkpoints_per_lap,
                lap_race,
                laps,
                waypoints,
                clear_untouched: false,
            },
            players,
            store: race::Store { runs: Vec::new(), chunks, ids: Vec::new() },
        };
    }

    pub fn step(&mut self, controls: Controls) {
        self.sync_seed_to_blood();
        ffi::ensure_thread();
        let prev_wp = self.frame_cache.waypoints;
        let prev_fin = self.frame_cache.has_finish;
        unsafe { ffi::gb_session_step(self.handle, controls.gas, controls.brake, controls.steer) };
        self.refresh_state();
        if self.frame_cache.waypoints != prev_wp || self.frame_cache.has_finish != prev_fin {
            self.refresh_race();
        }
    }

    pub fn step_applied(&mut self, controls: Controls) {
        self.step_applied_with_input(controls, controls.into());
    }

    pub fn step_with_input(&mut self, controls: Controls, input: race::replay::InputState) {
        self.sync_seed_to_blood();
        ffi::ensure_thread();
        let prev_wp = self.frame_cache.waypoints;
        let prev_fin = self.frame_cache.has_finish;
        let raw = ffi::GbInputState {
            bits: input.bits.0,
            axes: input.axes,
            shorts: input.shorts,
            buttons: input.buttons,
        };
        unsafe {
            ffi::gb_session_step_with_input(
                self.handle,
                controls.gas,
                controls.brake,
                controls.steer,
                &raw,
            )
        };
        self.refresh_state();
        if self.frame_cache.waypoints != prev_wp || self.frame_cache.has_finish != prev_fin {
            self.refresh_race();
        }
    }

    /// Step with post-action-key controls and the corresponding input history.
    /// Replay buttons can change the timing of seeded start adjustments even
    /// when the three applied axes stay constant.
    pub fn step_applied_with_input(&mut self, controls: Controls, input: race::replay::InputState) {
        self.sync_seed_to_blood();
        ffi::ensure_thread();
        let prev_wp = self.frame_cache.waypoints;
        let prev_fin = self.frame_cache.has_finish;
        let raw = ffi::GbInputState {
            bits: input.bits.0,
            axes: input.axes,
            shorts: input.shorts,
            buttons: input.buttons,
        };
        unsafe {
            ffi::gb_session_step_applied_with_input(
                self.handle,
                controls.gas,
                controls.brake,
                controls.steer,
                &raw,
            )
        };
        self.refresh_state();
        if self.frame_cache.waypoints != prev_wp || self.frame_cache.has_finish != prev_fin {
            self.refresh_race();
        }
    }

    pub fn respawn(&mut self, standing: bool) -> bool {
        self.sync_seed_to_blood();
        ffi::ensure_thread();
        let ok = unsafe { ffi::gb_session_respawn(self.handle, standing) };
        self.refresh_all();
        ok
    }

    pub fn place_car(&mut self, iso: Iso, vel: Vec3, ang_vel: Vec3, reset_contacts: bool) {
        ffi::ensure_thread();
        let arg = ffi::GbPlaceCar {
            rot: iso.rot.to_array(),
            pos: iso.pos.to_array(),
            vel: vel.to_array(),
            ang_vel: ang_vel.to_array(),
        };
        unsafe { ffi::gb_session_place_car(self.handle, &arg, reset_contacts) };
        self.refresh_state();
    }

    pub fn save(&self) -> Savestate {
        ffi::ensure_thread();
        let save_h = unsafe { ffi::gb_session_save(self.handle) };
        assert!(save_h != 0, "gb_session_save failed");
        let base = self.base_cache.get_or_init(|| {
            let base_h = unsafe { ffi::gb_session_clone(self.handle) };
            assert!(base_h != 0, "gb_session_clone failed");
            Arc::new(SessionHandle(std::sync::Mutex::new(base_h)))
        }).clone();
        Savestate {
            handle: Arc::new(SavestateHandle(std::sync::Mutex::new(save_h))),
            base,
        }
    }

    pub fn restore(&mut self, saved: &Savestate) {
        ffi::ensure_thread();
        let save_h = *saved.handle.0.lock().unwrap();
        unsafe { ffi::gb_session_restore(self.handle, save_h) };
        let mut has_seed = false;
        let sv = unsafe { ffi::gb_session_get_seed(self.handle, &mut has_seed) };
        self.seed = has_seed.then_some(sv);
        self.synced_seed = self.seed;
        self.refresh_all();
    }

    pub fn race_ms(&self) -> i32 {
        self.clock.race_ms
    }

    pub fn body(&self) -> BodyState {
        self.body_cache
    }

    pub fn try_body(&self) -> Option<BodyState> {
        Some(self.body_cache)
    }

    pub fn waypoint_order(&self, waypoint: u32) -> Option<u32> {
        ffi::ensure_thread();
        let mut found = false;
        let v = unsafe { ffi::gb_session_waypoint_order(self.handle, waypoint, &mut found) };
        found.then_some(v)
    }

    pub fn vehicle(&self) -> &vehicle::Vehicle {
        &self.vehicle_cache
    }

    pub fn effects(&self) -> vehicle::effects::ActiveEffects {
        self.effects_cache
    }

    pub fn respawn_count(&self) -> u32 {
        self.respawn_count_cache
    }

    pub fn race(&self) -> Option<race::RaceState> {
        self.race.state(0)
    }

    pub fn crossing_waypoint(&self, ordinal: usize) -> Option<u32> {
        if ordinal == usize::from(self.frame_cache.waypoints) && self.frame_cache.has_last_crossing != 0 {
            return Some(self.frame_cache.last_crossing_waypoint);
        }
        let slot = self.race.players.first()?;
        let run = slot.player.race_run;
        if run == race::NO_RUN || ordinal == 0 {
            return None;
        }
        let mut idx = 0usize;
        for ch in &self.race.store.chunks {
            if ch.run != run {
                continue;
            }
            for e in &ch.entries {
                if e.time == race::NO_RUN {
                    break;
                }
                idx += 1;
                if idx == ordinal {
                    return Some(e.waypoint);
                }
            }
        }
        None
    }

    pub fn raycast(&self, ray: collision::Ray, filter: collision::QueryFilter) -> Option<collision::RayHit> {
        ffi::ensure_thread();
        let mut out = ffi::GbRayHit::default();
        let hit = unsafe {
            ffi::gb_session_raycast(
                self.handle,
                ray.origin.x, ray.origin.y, ray.origin.z,
                ray.direction.x, ray.direction.y, ray.direction.z,
                filter.layers,
                filter.lists.0,
                &mut out,
            )
        };
        hit.then_some(collision::RayHit { fraction: out.fraction, normal: Vec3::from(out.normal) })
    }

    pub fn static_triangles(&self) -> Vec<consumer::PhysicalTriangle> {
        ffi::ensure_thread();
        let buf_h = unsafe { ffi::gb_session_static_triangles_bin(self.handle) };
        decode_triangles(&ffi::take_buf(buf_h))
    }

    pub fn shape_triangles(&self, shape_id: u32) -> Vec<consumer::PhysicalTriangle> {
        ffi::ensure_thread();
        let buf_h = unsafe { ffi::gb_session_shape_triangles_bin(self.handle, shape_id) };
        decode_triangles(&ffi::take_buf(buf_h))
    }

    pub fn static_triangles_in_aabb(&self, bounds: Aabb) -> Vec<consumer::PhysicalTriangle> {
        ffi::ensure_thread();
        let buf_h = unsafe {
            ffi::gb_session_static_triangles_in_aabb_bin(
                self.handle,
                bounds.center.x, bounds.center.y, bounds.center.z,
                bounds.half.x, bounds.half.y, bounds.half.z,
            )
        };
        decode_triangles(&ffi::take_buf(buf_h))
    }

    pub fn static_items(&self) -> Vec<StaticItem> {
        ffi::ensure_thread();
        let buf_h = unsafe { ffi::gb_session_static_items_bin(self.handle) };
        let raw = ffi::take_buf(buf_h);
        let mut r = ffi::BinReader::new(&raw);
        let Ok(n) = r.u32() else { return Vec::new() };
        let mut out = Vec::with_capacity(n as usize);
        for _ in 0..n {
            let (Ok(shape), Ok(flags)) = (r.u32(), r.u32()) else { break };
            let mut rot = [0.0f32; 9];
            for x in &mut rot {
                let Ok(v) = r.f32() else { return out };
                *x = v;
            }
            let (Ok(px), Ok(py), Ok(pz)) = (r.f32(), r.f32(), r.f32()) else { break };
            out.push(StaticItem {
                shape,
                flags: collision::ItemEvents(flags),
                iso: Iso::new(Mat3::from_array(rot), Vec3::new(px, py, pz)),
            });
        }
        out
    }

    pub fn effect_triggers(&self) -> Vec<consumer::EffectTrigger> {
        ffi::ensure_thread();
        let buf_h = unsafe { ffi::gb_session_effect_triggers_bin(self.handle) };
        let raw = ffi::take_buf(buf_h);
        let mut r = ffi::BinReader::new(&raw);
        let Ok(n) = r.u32() else { return Vec::new() };
        let mut out = Vec::with_capacity(n as usize);
        for _ in 0..n {
            let (Ok(mn0), Ok(mn1), Ok(mn2)) = (r.f32(), r.f32(), r.f32()) else { break };
            let (Ok(mx0), Ok(mx1), Ok(mx2)) = (r.f32(), r.f32(), r.f32()) else { break };
            let (Ok(dx), Ok(dy), Ok(dz)) = (r.f32(), r.f32(), r.f32()) else { break };
            let Ok(effect) = r.u8() else { break };
            out.push(consumer::EffectTrigger {
                effect,
                direction: Vec3::new(dx, dy, dz),
                min: [mn0, mn1, mn2],
                max: [mx0, mx1, mx2],
            });
        }
        out
    }
}

fn decode_triangles(raw: &[u8]) -> Vec<consumer::PhysicalTriangle> {
    let mut r = ffi::BinReader::new(raw);
    let Ok(n) = r.u32() else { return Vec::new() };
    let mut out = Vec::with_capacity(n as usize);
    for _ in 0..n {
        let mut v = [[0.0f32; 3]; 3];
        for vert in &mut v {
            for coord in vert {
                let Ok(val) = r.f32() else { return out };
                *coord = val;
            }
        }
        let (Ok(surface), Ok(gameplay)) = (r.u8(), r.u8()) else { break };
        out.push(consumer::PhysicalTriangle { v, surface, gameplay });
    }
    out
}

struct SavestateHandle(std::sync::Mutex<u64>);

impl Drop for SavestateHandle {
    fn drop(&mut self) {
        let h = *self.0.get_mut().unwrap();
        if h != 0 {
            ffi::ensure_thread();
            unsafe { ffi::gb_savestate_drop(h) };
        }
    }
}

#[derive(Clone)]
pub struct Savestate {
    handle: Arc<SavestateHandle>,
    base: Arc<SessionHandle>,
}

unsafe impl Send for Savestate {}
unsafe impl Sync for Savestate {}

impl Savestate {
    pub fn fork(&self) -> Session {
        ffi::ensure_thread();
        let h = {
            let base_h = self.base.0.lock().unwrap();
            unsafe { ffi::gb_session_clone(*base_h) }
        };
        assert!(h != 0, "gb_session_clone in Savestate::fork failed");
        {
            let save_h = self.handle.0.lock().unwrap();
            unsafe { ffi::gb_session_restore(h, *save_h) };
        }
        Session::from_handle(h)
    }

    #[doc(hidden)]
    pub fn base_session_handle(&self) -> u64 {
        *self.base.0.lock().unwrap()
    }

    #[doc(hidden)]
    pub fn savestate_handle(&self) -> u64 {
        *self.handle.0.lock().unwrap()
    }
}

/// Prefix-sharing replay cache over a `Savestate` origin.
#[derive(Default)]
pub struct ReplayCache {
    origin_id: usize,
    seed: Option<u32>,
    controls: Vec<[u32; 3]>,
    marks: Vec<(usize, Arc<Savestate>)>,
    worker: Option<Session>,
}

impl ReplayCache {
    const STRIDE: usize = 25;

    pub fn reach(
        &mut self,
        origin: &Arc<Savestate>,
        seed: Option<u32>,
        controls: impl IntoIterator<Item = Controls>,
    ) -> Arc<Savestate> {
        let origin_id = Arc::as_ptr(origin) as usize;
        let target: Vec<Controls> = controls.into_iter().collect();
        let target_bits: Vec<[u32; 3]> = target.iter().map(|c| c.bits()).collect();
        let n = target.len();

        if self.origin_id != origin_id || self.seed != seed {
            if self.origin_id != origin_id {
                self.worker = None;
            }
            self.origin_id = origin_id;
            self.seed = seed;
            self.controls.clear();
            self.marks.clear();
        } else {
            let common = self
                .controls
                .iter()
                .zip(&target_bits)
                .take_while(|(a, b)| a == b)
                .count();
            self.controls.truncate(common);
            self.marks.retain(|(k, _)| *k <= common);
        }

        if let Some((_, st)) = self.marks.iter().find(|(k, _)| *k == n) {
            return st.clone();
        }
        if n == 0 && seed.is_none() {
            return origin.clone();
        }

        let (start_k, restore_from) = match self.marks.last() {
            Some((k, st)) => (*k, st.clone()),
            None => (0, origin.clone()),
        };

        let session = match self.worker.as_mut() {
            Some(s) => {
                s.restore(&restore_from);
                if start_k == 0 {
                    s.seed = seed;
                }
                s
            }
            None => {
                let mut s = restore_from.fork();
                if start_k == 0 {
                    s.seed = seed;
                }
                self.worker.insert(s)
            }
        };

        self.controls.truncate(start_k);
        for (i, &c) in target.iter().enumerate().skip(start_k) {
            session.step(c);
            self.controls.push(c.bits());
            let done = i + 1;
            if done % Self::STRIDE == 0 && done < n {
                self.marks.push((done, Arc::new(session.save())));
            }
        }
        let end_state = Arc::new(session.save());
        self.marks.push((n, end_state.clone()));
        end_state
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::race::replay::{InputBits, InputState};

    #[test]
    fn input_state_packed_bits_and_controls_conversion_match_blood() {
        let c = Controls { gas: 1.0, brake: 0.25, steer: -0.5 };
        let from_c = InputState::from(c);
        assert_eq!(from_c.bits, InputBits::REPLAY);
        assert_eq!(from_c.axes, [-0.5, 1.0, 0.25, 0.0]);
        assert_eq!(from_c.shorts, [0, 0]);
        assert_eq!(from_c.buttons, 0);

        let buttons = (1u32 << 10) | (1u32 << 3);
        let packed = InputBits::REPLAY.packed(buttons);
        let decoded = InputState::from_packed_bits(packed);
        assert_eq!(decoded.bits, InputBits::REPLAY);
        assert_eq!(decoded.buttons, buttons);

        let mut a = InputState {
            bits: InputBits::REPLAY,
            axes: [0.6, 1.0, 0.0, 0.25],
            shorts: [7, 13],
            buttons,
        };
        let b = a;
        assert!(a.same(&b));
        a.buttons ^= 1u32 << 10;
        assert!(!a.same(&b));

        assert_eq!(std::mem::size_of::<ffi::GbInputState>(), 28);
    }
}
