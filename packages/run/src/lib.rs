//! Thin Rust FFI bridge to the Blood `run` package (`libgearbox.a`).

use std::path::Path;

use anyhow::{Context, Result, bail};
use gearbox_engine::{Controls, Session};
use gearbox_ffi as ffi;

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Run {
    pub t0: i32,
    pub seed: Option<u32>,
    pub controls: Vec<Controls>,
    pub actions: Vec<u32>,
}

pub fn decode_run_bin(r: &mut ffi::BinReader<'_>) -> Result<Run> {
    let t0 = r.i32()?;
    let seed = if r.bool()? { Some(r.u32()?) } else { None };
    let nc = r.u32()? as usize;
    let mut controls = Vec::with_capacity(nc);
    for _ in 0..nc {
        controls.push(Controls { gas: r.f32()?, brake: r.f32()?, steer: r.f32()? });
    }
    let na = r.u32()? as usize;
    let mut actions = Vec::with_capacity(na);
    for _ in 0..na {
        actions.push(r.u32()?);
    }
    Ok(Run { t0, seed, controls, actions })
}

pub fn encode_run_bin(w: &mut ffi::BinWriter, run: &Run) {
    w.i32(run.t0);
    match run.seed {
        Some(s) => {
            w.bool(true);
            w.u32(s);
        }
        None => w.bool(false),
    }
    w.u32(run.controls.len() as u32);
    for c in &run.controls {
        w.f32(c.gas);
        w.f32(c.brake);
        w.f32(c.steer);
    }
    w.u32(run.actions.len() as u32);
    for &a in &run.actions {
        w.u32(a);
    }
}

impl Run {
    pub fn blank(t0: i32) -> Self {
        Self { t0, seed: None, controls: Vec::new(), actions: Vec::new() }
    }

    pub fn read(path: &Path) -> Result<Self> {
        let text = std::fs::read_to_string(path).with_context(|| format!("reading {}", path.display()))?;
        Self::parse(&text)
    }

    pub fn parse(text: &str) -> Result<Self> {
        ffi::ensure_thread();
        let mut err = 0u64;
        let buf_h = unsafe { ffi::gb_run_parse_bin(text.as_ptr(), text.len(), &mut err) };
        if buf_h == 0 {
            return Err(ffi::take_err(err, "parsing run"));
        }
        let raw = ffi::take_buf(buf_h);
        decode_run_bin(&mut ffi::BinReader::new(&raw))
    }

    pub fn to_text(&self) -> String {
        ffi::ensure_thread();
        let mut w = ffi::BinWriter::new();
        encode_run_bin(&mut w, self);
        let mut err = 0u64;
        let buf_h = unsafe { ffi::gb_run_format_str(w.buf.as_ptr(), w.buf.len(), &mut err) };
        if buf_h == 0 {
            return String::new();
        }
        ffi::take_string(buf_h)
    }

    pub fn write(&self, path: &Path) -> Result<()> {
        let text = self.to_text();
        std::fs::write(path, text).with_context(|| format!("writing {}", path.display()))
    }

    pub fn end_ms(&self) -> i32 {
        (i64::from(self.t0) + 10 * self.controls.len() as i64) as i32
    }

    pub fn index(&self, race_ms: i32) -> Option<usize> {
        let d = i64::from(race_ms) - i64::from(self.t0);
        (d >= 0).then_some((d / 10) as usize)
    }

    pub fn tick(&self, race_ms: i32) -> Result<usize> {
        let d = i64::from(race_ms) - i64::from(self.t0);
        if d < 0 || d % 10 != 0 {
            bail!("time {race_ms} is outside the input tick grid starting at {}", self.t0);
        }
        let idx = (d / 10) as usize;
        if idx > self.controls.len() {
            bail!("time {race_ms} exceeds input coverage");
        }
        Ok(idx)
    }

    pub fn at(&self, race_ms: i32) -> Controls {
        self.index(race_ms)
            .and_then(|i| self.controls.get(i).copied())
            .unwrap_or_default()
    }

    pub fn set(&mut self, race_ms: i32, c: Controls) {
        let Some(i) = self.index(race_ms) else { return };
        if self.controls.len() <= i {
            self.controls.resize(i + 1, Controls::default());
        }
        self.controls[i] = c;
    }

    pub fn starting_at(&self, t0: i32) -> Result<Self> {
        let gap = i64::from(self.t0) - i64::from(t0);
        if gap < 0 || gap % 10 != 0 {
            bail!("inputs at T0 {} cannot start at {t0}", self.t0);
        }
        let front = (gap / 10) as usize;
        let mut controls = vec![Controls::default(); front];
        controls.extend_from_slice(&self.controls);
        let mut actions = vec![0u32; front + self.controls.len()];
        let n = self.actions.len().min(self.controls.len());
        actions[front..front + n].copy_from_slice(&self.actions[..n]);
        Ok(Self { t0, seed: self.seed, controls, actions })
    }

    pub fn covering(&self, start_ms: i32, end_ms: i32) -> Self {
        let mut out = if start_ms < self.t0 {
            self.starting_at(start_ms).unwrap_or_else(|_| self.clone())
        } else {
            self.clone()
        };
        let need = (((i64::from(end_ms) - i64::from(out.t0)).max(0) / 10) as usize).max(out.controls.len());
        if out.controls.len() < need {
            out.controls.resize(need, Controls::default());
        }
        out
    }

    pub fn trimmed(&self) -> Self {
        let mut out = self.clone();
        out.trim();
        out
    }

    pub fn trim(&mut self) {
        let mut n = 0;
        for i in (0..self.controls.len()).rev() {
            let a = self.actions.get(i).copied().unwrap_or(0);
            if self.controls[i] != Controls::default() || a != 0 {
                n = i + 1;
                break;
            }
        }
        self.controls.truncate(n);
        if self.actions.len() > n {
            self.actions.truncate(n);
        }
    }
}

pub struct Record {
    handle: u64,
    pub run: Run,
    pub time_ms: i32,
    pub checkpoints_ms: Vec<i32>,
    pub player: Option<String>,
    pub build: Option<String>,
}

impl Drop for Record {
    fn drop(&mut self) {
        if self.handle != 0 {
            ffi::ensure_thread();
            unsafe { ffi::gb_record_drop(self.handle) };
        }
    }
}

impl Record {
    fn from_handle(handle: u64) -> Result<Self> {
        let mut err = 0u64;
        let info_h = unsafe { ffi::gb_record_info_bin(handle, &mut err) };
        if info_h == 0 {
            unsafe { ffi::gb_record_drop(handle) };
            return Err(ffi::take_err(err, "reading record info"));
        }
        let raw = ffi::take_buf(info_h);
        let mut r = ffi::BinReader::new(&raw);
        let run = decode_run_bin(&mut r)?;
        let time_ms = r.i32()?;
        let n_cp = r.u32()? as usize;
        let mut checkpoints_ms = Vec::with_capacity(n_cp);
        for _ in 0..n_cp {
            checkpoints_ms.push(r.i32()?);
        }
        let player = r.opt_string()?;
        let build = r.opt_string()?;
        Ok(Self { handle, run, time_ms, checkpoints_ms, player, build })
    }

    pub fn read(path: &Path) -> Result<Self> {
        ffi::ensure_thread();
        let s = path.to_string_lossy();
        let mut err = 0u64;
        let handle = unsafe { ffi::gb_record_read(s.as_ptr(), s.len(), &mut err) };
        if handle == 0 {
            return Err(ffi::take_err(err, "reading record"));
        }
        Self::from_handle(handle)
    }

    pub fn from_replay(replay: &gearbox_gbx::Replay) -> Result<Self> {
        ffi::ensure_thread();
        let mut err = 0u64;
        let handle = unsafe { ffi::gb_record_from_replay(replay.handle(), &mut err) };
        if handle == 0 {
            return Err(ffi::take_err(err, "extracting record from replay"));
        }
        Self::from_handle(handle)
    }

    pub fn from_ghost(ghost: &gearbox_gbx::Ghost) -> Result<Self> {
        let Some(map_h) = ghost.author_map_handle() else {
            bail!("Record::from_ghost requires a map author ghost");
        };
        ffi::ensure_thread();
        let mut err = 0u64;
        let handle = unsafe { ffi::gb_map_author_ghost_record(map_h, &mut err) };
        if handle == 0 {
            return Err(ffi::take_err(err, "extracting record from author ghost"));
        }
        Self::from_handle(handle)
    }

    pub fn open(&self, map: &gearbox_gbx::Map, packs: &gearbox_packs::packs::PackSet) -> Result<Session> {
        ffi::ensure_thread();
        let mut err = 0u64;
        let sess_h = unsafe { ffi::gb_record_open(self.handle, map.handle(), packs.handle(), &mut err) };
        if sess_h == 0 {
            return Err(ffi::take_err(err, "opening record session"));
        }
        Ok(Session::from_handle(sess_h))
    }

    pub fn applied(&self, map: &gearbox_gbx::Map, packs: &gearbox_packs::packs::PackSet) -> Result<Run> {
        ffi::ensure_thread();
        let mut err = 0u64;
        let buf_h = unsafe { ffi::gb_record_applied_bin(self.handle, map.handle(), packs.handle(), &mut err) };
        if buf_h == 0 {
            return Err(ffi::take_err(err, "computing applied controls"));
        }
        let raw = ffi::take_buf(buf_h);
        decode_run_bin(&mut ffi::BinReader::new(&raw))
    }

    pub fn step(&self, session: &mut Session, tick: usize) -> bool {
        ffi::ensure_thread();
        session.sync_seed_to_blood();
        let ok = unsafe { ffi::gb_record_step(self.handle, session.handle(), tick as u64) };
        session.refresh_all();
        ok
    }
}
