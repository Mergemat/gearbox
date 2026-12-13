use std::collections::HashMap;
use std::path::PathBuf;
use std::rc::Rc;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use crate::background::Wake;
use crate::engine::frame::Frame;
use crate::engine::session::{Command, Engine, InputSel, Opened, Probe};
use crate::memo::Memo;
use gearbox_run::Run as InputFile;

pub struct Sim {
    engine: Option<Engine>,
    packs: PathBuf,
    wake: Wake,
    pub frames: Arc<Vec<Frame>>,
    generation: u64,
    applied_edit: u64,
    rev: u64,
    crossings: Memo<u64, HashMap<u32, usize>>,
    pub len: usize,
    pub busy: Option<String>,
    pub stop: Option<(usize, String)>,
    pub rate: f64,
    pub savestates: usize,
    pub probe: Option<Probe>,
    pub stem: Option<String>,
}

#[derive(Default)]
pub struct Changes {
    pub opened: Option<Result<Opened, String>>,
    pub frames: bool,
    pub edited: bool,
    pub probe: bool,
    pub errors: Vec<String>,
}

impl Sim {
    pub fn new(packs: PathBuf, wake: Wake) -> Self {
        Self {
            engine: None,
            packs,
            wake,
            frames: Arc::default(),
            generation: 0,
            applied_edit: 0,
            rev: 0,
            crossings: Memo::default(),
            len: 0,
            busy: None,
            stop: None,
            rate: 0.0,
            savestates: 0,
            probe: None,
            stem: None,
        }
    }

    pub fn open(&mut self, map: PathBuf, inputs: InputSel, len: Option<usize>) {
        let mut next = Self::new(self.packs.clone(), self.wake.clone());
        next.rev = self.rev + 1;
        next.engine = Some(Engine::spawn(next.packs.clone(), next.wake.clone(), map, inputs, len));
        *self = next;
    }

    fn send(&mut self, command: Command) {
        if self.stem.is_some()
            && let Some(engine) = &mut self.engine
        {
            engine.send(command);
        }
    }

    pub fn simulate(&mut self, inputs: Arc<InputFile>, from: usize, len: usize, hold: Option<usize>) {
        self.send(Command::Simulate { inputs, from_tick: from, len, hold });
    }

    pub fn set_start(&mut self, start: Option<(usize, gearbox_search::pose::Placement)>) {
        self.send(Command::SetStart { start });
    }

    pub fn probe(&mut self, tick: usize, branches: bool) {
        self.send(Command::Probe { tick, branches });
    }

    pub fn poll(&mut self) -> Changes {
        let mut ch = Changes::default();
        let Some(engine) = &self.engine else { return ch };
        while let Ok(event) = engine.events.try_recv() {
            self.stem = event.as_ref().ok().map(|o| o.stem.clone());
            ch.opened = Some(event);
        }
        let s = engine.shared.lock().unwrap();
        self.busy = s.busy.clone();
        if self.stem.is_none() {
            return ch;
        }
        ch.edited = self.applied_edit != s.applied_edit;
        self.applied_edit = s.applied_edit;
        if s.generation != self.generation {
            self.generation = s.generation;
            self.frames = Arc::new(s.frames.clone());
            self.rev += 1;
            ch.frames = true;
        }
        self.len = s.len;
        if self.stop != s.stop {
            if let Some((t, m)) = &s.stop {
                ch.errors.push(format!("simulation stopped at tick {t}: {m}"));
            }
            self.stop = s.stop.clone();
        }
        self.rate = s.rate;
        self.savestates = s.savestates;
        if let Some(p) = &s.probe
            && self.probe.as_ref().is_none_or(|q| q.tick != p.tick || q.micros != p.micros)
        {
            self.probe = Some(p.clone());
            ch.probe = true;
        }
        ch
    }

    pub fn rev(&self) -> u64 {
        self.rev
    }

    pub fn first_crossings(&self) -> Rc<HashMap<u32, usize>> {
        self.crossings.get(self.rev, || {
            let mut first = HashMap::new();
            for (k, f) in self.frames.iter().enumerate() {
                if let Some((w, _)) = f.last_crossing {
                    first.entry(w).or_insert(k);
                }
            }
            first
        })
    }

    pub fn done(&self) -> bool {
        self.busy.is_none()
            && self.engine.as_ref().is_some_and(|e| e.submitted_edit == self.applied_edit)
            && !self.frames.is_empty()
            && (self.frames.len() > self.len || self.stop.is_some())
    }
}

pub struct Waker {
    pending: AtomicBool,
    tx: futures::channel::mpsc::UnboundedSender<()>,
}

impl Waker {
    pub fn new() -> (Arc<Self>, futures::channel::mpsc::UnboundedReceiver<()>) {
        let (tx, rx) = futures::channel::mpsc::unbounded();
        (Arc::new(Self { pending: AtomicBool::new(false), tx }), rx)
    }
    pub fn wake(&self) {
        if !self.pending.swap(true, Ordering::AcqRel) {
            let _ = self.tx.unbounded_send(());
        }
    }
    pub fn taken(&self) {
        self.pending.store(false, Ordering::Release);
    }
}
