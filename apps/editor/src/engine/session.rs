use std::panic::{AssertUnwindSafe, catch_unwind};
use std::path::{Path, PathBuf};
use std::sync::mpsc::{self, Receiver, Sender, TryRecvError};
use std::sync::{Arc, Mutex};
use std::time::Instant;

use anyhow::Result;
use gearbox_engine::{Controls, Savestate, Session};

use super::frame::Frame;
use crate::background::{Wake, panic_message};
use crate::engine::display::{self, World};
use gearbox_run::Run as InputFile;

pub const SAVESTATE_EVERY: usize = 100;
const CHUNK: usize = 250;
pub const BRANCH_TICKS: usize = 150;
pub const MAX_TICKS: usize = 100 * 60 * 10;
pub const DEFAULT_TICKS: usize = 6000;

#[derive(Clone, Debug, PartialEq)]
pub enum InputSel {
    New,
    File(PathBuf),
    Memory(InputFile, String),
}

impl InputSel {
    fn label(&self) -> Option<String> {
        match self {
            Self::New => None,
            Self::File(p) => Some(p.file_name().unwrap_or_default().to_string_lossy().into_owned()),
            Self::Memory(_, l) => Some(l.clone()),
        }
    }
}

#[derive(Clone, Debug)]
pub struct Probe {
    pub tick: usize,
    pub stepped: usize,
    pub micros: u64,
    pub branches: Vec<Branch>,
}

#[derive(Clone, Debug)]
pub struct Branch {
    pub points: Vec<[f32; 3]>,
}

#[derive(Default)]
pub struct Shared {
    pub applied_edit: u64,
    pub generation: u64,
    pub frames: Vec<Frame>,
    pub len: usize,
    pub stop: Option<(usize, String)>,
    pub busy: Option<String>,
    pub rate: f64,
    pub savestates: usize,
    pub probe: Option<Probe>,
}

pub enum Command {
    Simulate { inputs: Arc<InputFile>, from_tick: usize, len: usize, hold: Option<usize> },
    Probe { tick: usize, branches: bool },
    SetStart { start: Option<(usize, gearbox_search::pose::Placement)> },
}

pub struct Opened {
    pub stem: String,
    pub inputs_label: Option<String>,
    pub race_ms0: i32,
    pub world: Arc<World>,
    pub inputs: InputFile,
    pub len: usize,
    pub world_error: Option<String>,
    pub origin: Savestate,
}

pub struct Engine {
    tx: Sender<(u64, Command)>,
    pub submitted_edit: u64,
    pub events: Receiver<Result<Opened, String>>,
    pub shared: Arc<Mutex<Shared>>,
}

impl Engine {
    pub fn spawn(packs: PathBuf, notify: Wake, map: PathBuf, inputs: InputSel, len: Option<usize>) -> Self {
        let (tx, rx) = mpsc::channel();
        let (etx, events) = mpsc::channel();
        let shared = Arc::new(Mutex::new(Shared::default()));
        let w = Worker { packs, rx, events: etx, shared: shared.clone(), notify };
        std::thread::Builder::new()
            .name("sim".into())
            .spawn(move || w.run(&map, inputs, len))
            .expect("spawning the simulation thread");
        Self { tx, events, shared, submitted_edit: 0 }
    }

    pub fn send(&mut self, command: Command) {
        let edit = self.submitted_edit + u64::from(!matches!(command, Command::Probe { .. }));
        if self.tx.send((edit, command)).is_ok() {
            self.submitted_edit = edit;
        }
    }
}

struct Worker {
    packs: PathBuf,
    rx: Receiver<(u64, Command)>,
    events: Sender<Result<Opened, String>>,
    shared: Arc<Mutex<Shared>>,
    notify: Wake,
}

fn default_len(inputs: &InputFile, race_ms0: i32) -> usize {
    (((inputs.end_ms() - race_ms0).max(0) / 10) as usize).max(DEFAULT_TICKS)
}

impl Worker {
    fn run(mut self, map: &Path, inputs: InputSel, len: Option<usize>) {
        let r = catch_unwind(AssertUnwindSafe(|| self.open(map, inputs, len)));
        if let Err(e) = r.unwrap_or_else(|p| Err(anyhow::anyhow!("{}", panic_message(&*p)))) {
            self.set_busy(None);
            let _ = self.events.send(Err(format!("{e:#}")));
            (self.notify)();
        }
    }

    fn set_busy(&self, b: Option<String>) {
        self.shared.lock().unwrap().busy = b;
        (self.notify)();
    }

    fn open(&mut self, map: &Path, sel: InputSel, len: Option<usize>) -> Result<()> {
        let stem = gearbox_world::paths::map_stem(map)
            .unwrap_or_else(|| map.file_name().unwrap_or_default().to_string_lossy().into_owned());
        self.set_busy(Some(format!("Loading {stem} …")));
        let inputs_label = sel.label();
        let given = match sel {
            InputSel::New => None,
            InputSel::File(p) => Some(InputFile::read(&p)?),
            InputSel::Memory(f, _) => Some(f),
        };
        self.set_busy(Some(format!("Building {stem} from the map and packs …")));
        let session = gearbox_search::session::open(&self.packs, map, given.as_ref())?;
        let inputs = given.unwrap_or_else(|| InputFile::blank(session.race_ms()));
        self.set_busy(Some(format!("Reading the collision world of {stem} …")));
        let (world, world_error) = match catch_unwind(AssertUnwindSafe(|| display::extract(&session))) {
            Ok(w) => (w, None),
            Err(p) => (World::default(), Some(panic_message(&*p))),
        };
        let origin = session.save();
        let race_ms0 = session.race_ms();
        let len = len.unwrap_or_else(|| default_len(&inputs, race_ms0)).clamp(1, MAX_TICKS);
        let mut s = Simulation {
            race_ms0,
            inputs: Arc::new(inputs.clone()),
            states: Vec::new(),
            cur: 0,
            len,
            hold: None,
            stop_at: None,
            probe: None,
            start: None,
            runner: session,
        };
        let f0 = Frame::read(&s.runner, Controls::default());
        s.save_state();
        {
            let mut sh = self.shared.lock().unwrap();
            sh.frames = vec![f0];
            sh.len = len;
            sh.generation += 1;
            sh.busy = None;
            sh.savestates = 1;
        }
        let _ = self.events.send(Ok(Opened {
            stem,
            inputs_label,
            race_ms0,
            world: Arc::new(world),
            inputs,
            len,
            world_error,
            origin,
        }));
        (self.notify)();
        self.session(s)
    }

    fn session(&mut self, mut s: Simulation) -> Result<()> {
        loop {
            let busy = s.has_work(&self.shared);
            let mut cmds = Vec::new();
            if !busy {
                match self.rx.recv() {
                    Ok(c) => cmds.push(c),
                    Err(_) => return Ok(()),
                }
            }
            loop {
                match self.rx.try_recv() {
                    Ok(c) => cmds.push(c),
                    Err(TryRecvError::Empty) => break,
                    Err(TryRecvError::Disconnected) => return Ok(()),
                }
            }
            let last_edit = cmds.last().map(|(edit, _)| *edit);
            for (_, c) in cmds {
                match c {
                    Command::Simulate { inputs, from_tick, len, hold } => {
                        s.edit(&self.shared, inputs, from_tick, len, hold)
                    }
                    Command::Probe { tick, branches } => s.probe = Some((tick, branches)),
                    Command::SetStart { start } => s.set_start(&self.shared, start),
                }
            }
            let edited = last_edit.is_some_and(|edit| {
                let mut shared = self.shared.lock().unwrap();
                std::mem::replace(&mut shared.applied_edit, edit) != edit
            });
            if s.simulate_chunk(&self.shared) {
                (self.notify)();
                continue;
            }
            if edited {
                (self.notify)();
            }
            if let Some((tick, branches)) = s.probe.take() {
                let p = s.run_probe(tick, branches, &self.shared);
                if let Some(p) = p {
                    self.shared.lock().unwrap().probe = Some(p);
                    (self.notify)();
                }
            }
        }
    }
}

struct Simulation {
    runner: Session,
    race_ms0: i32,
    inputs: Arc<InputFile>,
    states: Vec<Savestate>,
    cur: usize,
    len: usize,
    hold: Option<usize>,
    stop_at: Option<usize>,
    probe: Option<(usize, bool)>,
    start: Option<(usize, gearbox_search::pose::Placement)>,
}

impl Simulation {
    fn control(&self, tick: usize) -> Controls {
        self.inputs.at(self.race_ms0 + 10 * tick as i32)
    }

    fn save_state(&mut self) {
        let st = self.runner.save();
        self.states.push(st);
    }

    fn goto(&mut self, tick: usize) -> Result<usize, String> {
        if self.cur == tick {
            return Ok(0);
        }
        let j = (tick / SAVESTATE_EVERY).min(self.states.len() - 1);
        self.runner.restore(&self.states[j]);
        self.cur = j * SAVESTATE_EVERY;
        self.arrive()?;
        let n = tick - self.cur;
        for _ in 0..n {
            let c = self.control(self.cur);
            self.step(c)?;
            self.arrive()?;
        }
        Ok(n)
    }

    fn arrive(&mut self) -> Result<(), String> {
        let Some((tick, placement)) = &self.start else { return Ok(()) };
        if *tick != self.cur {
            return Ok(());
        }
        let placement = placement.clone();
        match catch_unwind(AssertUnwindSafe(|| gearbox_search::pose::place(&mut self.runner, &placement))) {
            Ok(Ok(())) => Ok(()),
            Ok(Err(e)) => {
                self.cur = usize::MAX;
                Err(format!("placing the start state: {e:#}"))
            }
            Err(p) => {
                self.cur = usize::MAX;
                Err(format!("placing the start state: {}", panic_message(&*p)))
            }
        }
    }

    fn set_start(&mut self, shared: &Mutex<Shared>, start: Option<(usize, gearbox_search::pose::Placement)>) {
        let from = match (self.start.as_ref().map(|s| s.0), start.as_ref().map(|s| s.0)) {
            (Some(a), Some(b)) => a.min(b),
            (Some(a), None) | (None, Some(a)) => a,
            (None, None) => return,
        };
        self.start = start;
        if self.stop_at.is_some_and(|s| s >= from) {
            self.stop_at = None;
        }
        self.states.truncate(from / SAVESTATE_EVERY + 1);
        if self.cur != usize::MAX && self.cur >= from {
            self.cur = usize::MAX;
        }
        let mut s = shared.lock().unwrap();
        if s.frames.len() > from {
            s.frames.truncate(from);
            s.generation += 1;
        }
        if self.stop_at.is_none() {
            s.stop = None;
        }
        s.savestates = self.states.len();
    }

    fn step(&mut self, c: Controls) -> Result<(), String> {
        match catch_unwind(AssertUnwindSafe(|| self.runner.step(c))) {
            Ok(()) => {
                self.cur += 1;
                Ok(())
            }
            Err(p) => {
                self.cur = usize::MAX;
                Err(panic_message(&*p))
            }
        }
    }

    fn end(&self) -> usize {
        self.len.min(self.stop_at.unwrap_or(usize::MAX)).min(self.hold.unwrap_or(usize::MAX))
    }

    fn has_work(&self, shared: &Mutex<Shared>) -> bool {
        let have = shared.lock().unwrap().frames.len();
        have < self.end() + 1 || self.probe.is_some()
    }

    fn edit(
        &mut self,
        shared: &Mutex<Shared>,
        inputs: Arc<InputFile>,
        from_tick: usize,
        len: usize,
        hold: Option<usize>,
    ) {
        let from_tick = if inputs.seed != self.runner.seed {
            self.runner.restore(&self.states[0]);
            self.runner.seed = inputs.seed;
            self.states[0] = self.runner.save();
            self.cur = usize::MAX;
            0
        } else {
            from_tick
        };
        self.inputs = inputs;
        self.len = len.clamp(1, MAX_TICKS);
        self.hold = hold;
        let keep = from_tick + 1;
        if self.stop_at.is_some_and(|s| s >= from_tick) {
            self.stop_at = None;
        }
        self.states.truncate(from_tick / SAVESTATE_EVERY + 1);
        if self.cur != usize::MAX && self.cur > from_tick {
            self.cur = usize::MAX;
        }
        let mut s = shared.lock().unwrap();
        if s.frames.len() > keep {
            s.frames.truncate(keep);
            s.generation += 1;
        }
        if s.frames.len() > self.len + 1 {
            s.frames.truncate(self.len + 1);
            s.generation += 1;
        }
        if self.stop_at.is_none() {
            s.stop = None;
        }
        s.len = self.len;
        s.savestates = self.states.len();
    }

    fn simulate_chunk(&mut self, shared: &Mutex<Shared>) -> bool {
        let have = shared.lock().unwrap().frames.len();
        let end = self.end();
        if have > end {
            return false;
        }
        let t = Instant::now();
        let mut out = Vec::with_capacity(CHUNK);
        let mut stop = None;
        if have == 0 {
            if let Err(e) = self.goto(0) {
                shared.lock().unwrap().stop = Some((0, e.clone()));
                self.stop_at = Some(0);
                return true;
            }
            let f = Frame::read(&self.runner, Controls::default());
            let mut s = shared.lock().unwrap();
            s.frames.push(f);
            s.generation += 1;
            return true;
        }
        let mut k = have - 1;
        if let Err(e) = self.goto(k) {
            stop = Some((k, e));
        } else {
            while k < end && out.len() < CHUNK {
                let c = self.control(k);
                if let Err(e) = self.step(c) {
                    stop = Some((k, e));
                    break;
                }
                k += 1;
                if k.is_multiple_of(SAVESTATE_EVERY) && self.states.len() == k / SAVESTATE_EVERY {
                    self.save_state();
                }
                if let Err(e) = self.arrive() {
                    stop = Some((k - 1, e));
                    break;
                }
                let f = catch_unwind(AssertUnwindSafe(|| Frame::read(&self.runner, c)));
                match f {
                    Ok(f) => out.push(f),
                    Err(p) => {
                        stop = Some((k - 1, panic_message(&*p)));
                        break;
                    }
                }
            }
        }
        let el = t.elapsed().as_secs_f64();
        if let Some((tick, _)) = &stop {
            self.stop_at = Some(*tick);
        }
        let mut s = shared.lock().unwrap();
        if !out.is_empty() {
            s.rate = out.len() as f64 / el.max(1e-9);
        }
        s.frames.extend(out);
        s.generation += 1;
        if stop.is_some() {
            s.stop = stop;
        }
        s.savestates = self.states.len();
        true
    }

    fn run_probe(&mut self, tick: usize, branches: bool, shared: &Mutex<Shared>) -> Option<Probe> {
        if tick >= shared.lock().unwrap().frames.len() {
            return None;
        }
        let t = Instant::now();
        let stepped = self.goto(tick).ok()?;
        let micros = t.elapsed().as_micros() as u64;
        let mut out = Vec::new();
        if branches {
            let base = self.runner.save();
            let c = self.control(tick);
            for c in [-1.0, 0.0, 1.0].map(|steer| Controls { steer, ..c }) {
                self.runner.restore(&base);
                let mut points = vec![self.runner.body().pos.to_array()];
                for _ in 0..BRANCH_TICKS {
                    if catch_unwind(AssertUnwindSafe(|| self.runner.step(c))).is_err() {
                        break;
                    }
                    points.push(self.runner.body().pos.to_array());
                }
                out.push(Branch { points });
            }
            self.runner.restore(&base);
            self.cur = tick;
        }
        Some(Probe { tick, stepped, micros, branches: out })
    }
}
