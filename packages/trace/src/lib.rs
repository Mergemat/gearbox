//! Thin Rust FFI bridge to the Blood `trace` package (`libgearbox.a`).

use std::path::{Path, PathBuf};

use anyhow::Result;
use gearbox_engine::Controls;
use gearbox_ffi as ffi;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct F32(pub u32);

impl F32 {
    pub fn new(v: f32) -> Self {
        Self(v.to_bits())
    }
}

impl From<f32> for F32 {
    fn from(v: f32) -> Self {
        Self::new(v)
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Body {
    pub rotation: [F32; 9],
    pub position: [F32; 3],
    pub quaternion: [F32; 4],
    pub linear_velocity: [F32; 3],
    pub angular_velocity: [F32; 3],
}

impl Body {
    pub fn from_floats(w: [f32; 22]) -> Self {
        let f = |i| F32::new(w[i]);
        Self {
            rotation: [f(0), f(1), f(2), f(3), f(4), f(5), f(6), f(7), f(8)],
            position: [f(9), f(10), f(11)],
            quaternion: [f(12), f(13), f(14), f(15)],
            linear_velocity: [f(16), f(17), f(18)],
            angular_velocity: [f(19), f(20), f(21)],
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Wheel {
    pub contact: u8,
    pub material: u8,
    pub spin: F32,
    pub spin_rate: F32,
    pub steer: F32,
    pub suspension: F32,
    pub position: [F32; 3],
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Vehicle {
    pub contact_flags: u32,
    pub contact_normal: [F32; 3],
    pub rpm: F32,
    pub gear: u8,
    pub wheels: [Wheel; 4],
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Race {
    pub checkpoints: Vec<u32>,
    pub laps: u32,
    pub finish: Option<u32>,
    pub waypoints: Vec<u32>,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct TickState {
    pub race_ms: i32,
    pub body: Body,
    pub vehicle: Vehicle,
    pub race: Option<Race>,
}

#[derive(Clone, Debug, Default)]
pub struct MapRef {
    pub file: String,
    pub path: String,
    pub hash: u64,
    pub len: u64,
    pub tmx: Option<u32>,
}

#[derive(Clone, Debug, Default)]
pub struct Case {
    pub id: String,
    pub map: MapRef,
    pub source: String,
    pub t0: i32,
    pub seed: Option<u32>,
    pub start_ms: i32,
    pub steps: Vec<Controls>,
}

#[derive(Clone, Debug, Default)]
pub struct Trace {
    pub case: Case,
    pub engine: String,
    pub states: Vec<TickState>,
}

fn read_tick_state(r: &mut ffi::BinReader<'_>) -> Result<TickState> {
    let race_ms = r.i32()?;
    let mut rotation = [F32(0); 9];
    for x in &mut rotation { *x = F32::new(r.f32()?); }
    let position = [F32::new(r.f32()?), F32::new(r.f32()?), F32::new(r.f32()?)];
    let quaternion = [F32::new(r.f32()?), F32::new(r.f32()?), F32::new(r.f32()?), F32::new(r.f32()?)];
    let linear_velocity = [F32::new(r.f32()?), F32::new(r.f32()?), F32::new(r.f32()?)];
    let angular_velocity = [F32::new(r.f32()?), F32::new(r.f32()?), F32::new(r.f32()?)];
    let contact_flags = r.u32()?;
    let contact_normal = [F32::new(r.f32()?), F32::new(r.f32()?), F32::new(r.f32()?)];
    let rpm = F32::new(r.f32()?);
    let gear = r.u8()?;
    let mut wheels = [Wheel::default(); 4];
    for w in &mut wheels {
        w.contact = r.u8()?;
        w.material = r.u8()?;
        w.spin = F32::new(r.f32()?);
        w.spin_rate = F32::new(r.f32()?);
        w.steer = F32::new(r.f32()?);
        w.suspension = F32::new(r.f32()?);
        w.position = [F32::new(r.f32()?), F32::new(r.f32()?), F32::new(r.f32()?)];
    }
    let race = if r.bool()? {
        let nc = r.u32()? as usize;
        let mut checkpoints = Vec::with_capacity(nc);
        for _ in 0..nc { checkpoints.push(r.u32()?); }
        let laps = r.u32()?;
        let finish = if r.bool()? { Some(r.u32()?) } else { None };
        let nw = r.u32()? as usize;
        let mut waypoints = Vec::with_capacity(nw);
        for _ in 0..nw { waypoints.push(r.u32()?); }
        Some(Race { checkpoints, laps, finish, waypoints })
    } else {
        None
    };
    Ok(TickState {
        race_ms,
        body: Body { rotation, position, quaternion, linear_velocity, angular_velocity },
        vehicle: Vehicle { contact_flags, contact_normal, rpm, gear, wheels },
        race,
    })
}

impl Trace {
    pub fn read(path: &Path) -> Result<Self> {
        ffi::ensure_thread();
        let s = path.to_string_lossy();
        let mut err = 0u64;
        let buf_h = unsafe { ffi::gb_trace_read_bin(s.as_ptr(), s.len(), &mut err) };
        if buf_h == 0 {
            return Err(ffi::take_err(err, "reading trace"));
        }
        let raw = ffi::take_buf(buf_h);
        let mut r = ffi::BinReader::new(&raw);
        let id = r.string()?;
        let map = MapRef {
            file: r.string()?,
            path: r.string()?,
            hash: r.u64()?,
            len: r.u64()?,
            tmx: if r.bool()? { Some(r.u32()?) } else { None },
        };
        let source = r.string()?;
        let t0 = r.i32()?;
        let seed = if r.bool()? { Some(r.u32()?) } else { None };
        let start_ms = r.i32()?;
        let n_steps = r.u32()? as usize;
        let mut steps = Vec::with_capacity(n_steps);
        for _ in 0..n_steps {
            steps.push(Controls { gas: r.f32()?, brake: r.f32()?, steer: r.f32()? });
        }
        let engine = r.string()?;
        let n_states = r.u32()? as usize;
        let mut states = Vec::with_capacity(n_states);
        for _ in 0..n_states {
            states.push(read_tick_state(&mut r)?);
        }
        Ok(Self { case: Case { id, map, source, t0, seed, start_ms, steps }, engine, states })
    }
}

pub mod typed {
    use super::*;

    pub struct TypedFactory {
        pub packs: PathBuf,
    }

    impl TypedFactory {
        pub fn new(packs: PathBuf) -> Self {
            Self { packs }
        }

        pub fn session(
            &self,
            map: &Path,
            t0: i32,
            seed: Option<u32>,
            packs: Option<&Path>,
        ) -> Result<gearbox_engine::Session> {
            gearbox_world::open_file(
                map,
                packs.unwrap_or(&self.packs),
                gearbox_world::OpenOptions { t0, seed, car: None },
            )
        }
    }

    pub fn state(session: &gearbox_engine::Session) -> TickState {
        ffi::ensure_thread();
        let buf_h = unsafe { ffi::gb_trace_session_state_bin(session.handle()) };
        let raw = ffi::take_buf(buf_h);
        let mut r = ffi::BinReader::new(&raw);
        read_tick_state(&mut r).expect("decoding Blood TickState")
    }
}
