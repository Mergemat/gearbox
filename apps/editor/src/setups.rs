//! Setups: what a spot allows. Pick the car (placed, or at the playhead) and what you want from it; every
//! entry speed and heading on a grid gets a short search of its own, and the grid shows what each gives.
//! It runs beside the search and never touches its setup.

use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Instant;

use gearbox_engine::Controls;
use gearbox_search::aim::Aim;
use gearbox_search::setups::{Cell, Sweep};
use gearbox_search::tricks::TrickKind;

use crate::app::Editor;
use crate::background::panic_message;
use crate::doc::{self, Setup, StartState};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Want {
    Nosebug,
    Bugslide,
    Uberbug,
    Fastest,
}

impl Want {
    pub const ALL: [Self; 4] = [Self::Nosebug, Self::Bugslide, Self::Uberbug, Self::Fastest];

    pub fn label(self) -> &'static str {
        match self {
            Self::Nosebug => "nosebug",
            Self::Bugslide => "bugslide",
            Self::Uberbug => "uberbug",
            Self::Fastest => "top speed",
        }
    }

    pub fn note(self) -> &'static str {
        match self {
            Self::Uberbug => "most",
            Self::Fastest => "at the end",
            _ => "longest hold",
        }
    }

    pub fn aim(self) -> Aim {
        match self {
            Self::Nosebug => Aim::longest_trick(TrickKind::Nosebug),
            Self::Bugslide => Aim::longest_trick(TrickKind::Bugslide),
            Self::Uberbug => Aim::longest_trick(TrickKind::Uberbug),
            Self::Fastest => Aim::fastest(),
        }
    }

    /// The cell's measure as shown: seconds of the trick held, or km/h at the end.
    pub fn shown(self, value: f64) -> (f64, String) {
        match self {
            Self::Fastest => (value, format!("{value:.0}")),
            _ => (value / 100.0, format!("{:.2}", value / 100.0)),
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Ask {
    pub want: Want,
    pub ticks: usize,
    /// Entry speeds go this far either side of the car's.
    pub speed_span: f32,
    /// Entry headings go this far either side of the car's.
    pub heading_span: f32,
    pub tries: usize,
}

impl Default for Ask {
    fn default() -> Self {
        Self { want: Want::Bugslide, ticks: 150, speed_span: 40.0, heading_span: 30.0, tries: 200 }
    }
}

/// Entries per side of the grid.
pub const STEPS: usize = 7;

#[derive(Default)]
pub struct Found {
    pub running: bool,
    pub sweep: Option<Sweep>,
    pub want: Option<Want>,
    /// The tick the car enters at.
    pub at: usize,
    pub from: String,
    pub cells: Vec<Option<Cell>>,
    pub error: Option<String>,
    pub elapsed: f32,
}

#[derive(Default)]
pub struct Setups {
    pub ask: Ask,
    pub found: Arc<Mutex<Found>>,
    pub cancel: Arc<AtomicBool>,
    pub picked: Option<usize>,
}

impl Setups {
    pub fn running(&self) -> bool {
        self.found.lock().unwrap().running
    }
}

impl Editor {
    /// Where entries start: the placed car, or the car at the playhead.
    pub fn setup_spot(&self) -> Option<(StartState, String)> {
        let at = |k: usize| crate::fmt::fmt_ms(self.race_ms0 + 10 * k as i32);
        match &self.doc.start {
            Some(s) => Some((s.clone(), format!("the placed car at {} s", at(s.tick)))),
            None => self.start_from_cursor().map(|s| {
                let text = format!("the car at the playhead, {} s", at(s.tick));
                (s, text)
            }),
        }
    }

    pub fn find_setups_for(&mut self, want: Want) {
        self.setups.ask.want = want;
        self.layout.right_tab = 2;
        self.find_setups();
    }

    pub fn find_setups(&mut self) {
        if !self.document_open() {
            return;
        }
        let Some(origin) = self.origin.clone() else { return self.error("setups", "nothing open") };
        let Some((spot, from)) = self.setup_spot() else {
            return self.error("setups", "the run isn't simulated at the playhead yet");
        };
        let ask = self.setups.ask.clone();
        let base = spot.placement();
        let kmh = base.pose.velocity.iter().map(|v| v * v).sum::<f32>().sqrt() * 3.6;
        let spread = |i: usize| i as f32 / (STEPS - 1) as f32 * 2.0 - 1.0;
        let sweep = Sweep {
            base,
            speeds_kmh: (0..STEPS).rev().map(|i| (kmh + ask.speed_span * spread(i)).max(0.0)).collect(),
            yaws_deg: (0..STEPS).map(|i| ask.heading_span * spread(i)).collect(),
            ticks: ask.ticks,
            tries: ask.tries,
            aim: ask.want.aim(),
        };
        let at = spot.tick;
        let need = at + ask.ticks + 100;
        if self.doc.len < need {
            self.edit("setups: extend run", None, |d| d.set_len(need));
        }
        let state = match crate::background::reach(&origin, &self.doc.inputs, at, None) {
            Ok(s) => s,
            Err(e) => return self.error("setups", format!("{e:#}")),
        };
        let until_ms = self.race_ms0 + 10 * (at + ask.ticks) as i32;
        let inputs = self.doc.inputs.covering(self.race_ms0, until_ms);
        let line = gearbox_search::input::Timeline {
            actions: inputs.actions.clone(),
            t0: inputs.t0,
            seed: inputs.seed,
            controls: inputs.controls.clone(),
        };
        let line_at = ((self.race_ms0 + 10 * at as i32 - line.t0).max(0) / 10) as usize;
        self.setups.cancel.store(true, Ordering::Relaxed);
        self.setups.cancel = Arc::new(AtomicBool::new(false));
        self.setups.picked = None;
        self.setups.found = Arc::new(Mutex::new(Found {
            running: true,
            sweep: Some(sweep.clone()),
            want: Some(ask.want),
            at,
            from,
            cells: vec![None; sweep.len()],
            ..Default::default()
        }));
        let (found, cancel, w) = (self.setups.found.clone(), self.setups.cancel.clone(), self.waker.clone());
        let threads = gearbox_search::optimize::default_threads();
        self.info("setups", format!("{} entries, {} tries each", sweep.len(), ask.tries));
        std::thread::Builder::new()
            .name("setups".into())
            .spawn(move || {
                let began = Instant::now();
                let r = catch_unwind(AssertUnwindSafe(|| {
                    gearbox_search::setups::sweep(
                        &state,
                        &line,
                        line_at,
                        &sweep,
                        threads,
                        &cancel,
                        |i, cell| {
                            let mut f = found.lock().unwrap();
                            f.cells[i] = Some(cell.clone());
                            f.elapsed = began.elapsed().as_secs_f32();
                            drop(f);
                            w.wake();
                        },
                    )
                }));
                let mut f = found.lock().unwrap();
                f.running = false;
                f.elapsed = began.elapsed().as_secs_f32();
                match r {
                    Ok(Ok(_)) => {}
                    Ok(Err(e)) => f.error = Some(format!("{e:#}")),
                    Err(p) => f.error = Some(format!("the sweep panicked: {}", panic_message(&*p))),
                }
                drop(f);
                w.wake();
            })
            .expect("spawning the setups thread");
    }

    pub fn stop_setups(&mut self) {
        self.setups.cancel.store(true, Ordering::Relaxed);
    }

    fn found_cell(&self, i: usize) -> Option<(usize, Cell)> {
        let f = self.setups.found.lock().unwrap();
        Some((f.at, f.cells.get(i)?.clone()?))
    }

    /// Places the car as cell `i` enters and writes its inputs after it.
    pub fn try_cell(&mut self, i: usize) {
        let Some((at, cell)) = self.found_cell(i) else { return };
        let need = at + cell.controls.len() + 100;
        self.edit("try entry", None, |d| {
            d.remember("trying an entry");
            d.set_len(d.len.max(need));
        });
        self.place_start(StartState::from_placement(at, &cell.placement));
        self.set_ticks(
            "try entry",
            Some("try entry"),
            cell.controls.iter().enumerate().map(|(j, c)| (at + j, *c)),
        );
        self.info(
            "setups",
            format!(
                "entry at {:.0} km/h, {:+.0}\u{00b0}: placed, with its inputs",
                cell.speed_kmh, cell.yaw_deg
            ),
        );
    }

    /// Keeps cell `i` as a setup, to reach and join from a run later.
    pub fn save_cell(&mut self, i: usize) {
        let Some((at, cell)) = self.found_cell(i) else { return };
        let q = cell.end.0;
        let end_ypr = doc::rot_ypr(glam::Quat::from_xyzw(q[13], q[14], q[15], q[12]));
        let e = cell.events;
        let n = self.doc.setups.len() + 1;
        let mut id = 0;
        self.edit("save setup", None, |d| {
            id = d.id();
            d.setups.push(Setup {
                id,
                name: format!("Setup {n}"),
                start: StartState::from_placement(at, &cell.placement),
                controls: cell.controls.iter().map(|c: &Controls| [c.gas, c.brake, c.steer]).collect(),
                end_pos: cell.end.position(),
                end_ypr,
                end_velocity: cell.end.local_velocity(),
                tricks: Some([e.nosebug_ticks, e.bugslide_ticks, e.uberbug_ticks]),
            });
        });
        self.sel = crate::app::Sel::Setup(id);
        self.info("setups", format!("saved Setup {n}"));
    }
}
