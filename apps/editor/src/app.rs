mod editing;
mod goals;
mod view;
mod world;

use crate::compare::GhostEntry;
use crate::options::{Launch, Options};
use crate::project::manager::{Opening, ProjectsUi};
use std::cell::RefCell;
use std::collections::HashMap;
use std::ops::Range;
use std::path::PathBuf;
use std::rc::Rc;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Instant;

use crate::engine::display::World;
use crate::engine::frame::Frame;
use crate::engine::session::InputSel;
use gearbox_engine::Controls;
use gearbox_engine::Savestate;
use gearbox_run::Run as InputFile;
use glam::{Vec2, Vec3};
use gpui::{App, Bounds, Context, FocusHandle, Pixels, Window};

use crate::background::{self, Aux, GateInfo, Key};
use crate::camera::Camera;
use crate::doc::{self, Doc, Goal, Id, Origin, Reach, StartState, Undo};
use crate::gfx::renderer::Output;
use crate::memo::Memo;
use crate::optimize::{Search, Spec};
use crate::picker::Picker;
use crate::project::Layout;
use crate::scene::Scene;
use crate::sim::{Sim, Waker};
use crate::stats::Stats;
use crate::ui::panes::PaneKind;
use crate::ui::widgets::FieldEdit;

pub fn off_thread<T: Send + 'static>(
    f: impl FnOnce() -> T + Send + 'static,
) -> futures::channel::oneshot::Receiver<T> {
    let (tx, rx) = futures::channel::oneshot::channel();
    std::thread::spawn(move || {
        let _ = tx.send(f());
    });
    rx
}

static QUITTING: AtomicBool = AtomicBool::new(false);

pub fn quit(cx: &App) {
    QUITTING.store(true, Ordering::Relaxed);
    cx.quit();
}

#[cfg(feature = "headless")]
pub fn quitting() -> bool {
    QUITTING.load(Ordering::Relaxed)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tool {
    Select,
    Move,
    Rotate,
    Scale,
    PlaceCar,
    GateGoal,
    PointGoal,
    BoxGoal,
    PoseGoal,
    Line,
}

impl Tool {
    pub fn label(self) -> &'static str {
        match self {
            Self::Select => "Select",
            Self::Move => "Move",
            Self::Rotate => "Rotate",
            Self::Scale => "Scale",
            Self::PlaceCar => "Place car",
            Self::GateGoal => "Gate goal",
            Self::PointGoal => "Point goal",
            Self::BoxGoal => "Box goal",
            Self::PoseGoal => "Pose goal",
            Self::Line => "Guide line",
        }
    }
    pub fn key(self) -> &'static str {
        match self {
            Self::Select => "Q",
            Self::Move => "W",
            Self::Rotate => "E",
            Self::Scale => "S",
            Self::PlaceCar => "C",
            Self::GateGoal => "1",
            Self::PointGoal => "2",
            Self::BoxGoal => "3",
            Self::PoseGoal => "4",
            Self::Line => "5",
        }
    }
    pub fn icon(self) -> &'static str {
        match self {
            Self::Select => "icons/select.svg",
            Self::Move => "icons/move.svg",
            Self::Rotate => "icons/rotate.svg",
            Self::Scale => "icons/scale.svg",
            Self::PlaceCar => "icons/car.svg",
            Self::GateGoal => "icons/gate.svg",
            Self::PointGoal => "icons/point.svg",
            Self::BoxGoal => "icons/box.svg",
            Self::PoseGoal => "icons/pose.svg",
            Self::Line => "icons/line.svg",
        }
    }

    pub fn hint(self) -> &'static str {
        match self {
            Self::Select => "Click objects to select them; drag a point goal's handle to lift it.",
            Self::Move => "Drag an axis to move along it, the centre to slide over the surface.",
            Self::Rotate => "Drag a ring: yaw (green), pitch (red), roll (blue).",
            Self::Scale => {
                "Drag an axis's cube to size along it, the centre to size evenly; \u{21e7} snaps to 0.5 m. Boxes, points (radius) and car poses (how close counts)."
            }
            Self::PlaceCar => "The car follows the surface under the cursor; click to place the start state.",
            Self::GateGoal => "Click a checkpoint or finish trigger to make it a goal.",
            Self::PointGoal => {
                "Click a surface to place a point goal (engine raycast); lift it with its handle."
            }
            Self::BoxGoal => {
                "Click a surface to stand a box trigger on it, across the run; size it in the Inspector."
            }
            Self::PoseGoal => "Click a surface to place a car pose goal facing along the run.",
            Self::Line => {
                "Click along the way you want to go to draw a guide line; the search can measure misses along it. Esc or a double-click ends the line."
            }
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Sel {
    None,
    Goal(Id),
    Start,
    Current,
    Run(Id),
    Ghost(usize),
    Gate(u32),
    Candidate(u64),
    Guide(Id),
    Setup(Id),
    Route,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RunRef {
    Current,
    Previous,
    Run(Id),
    Ghost(usize),
    Candidate(u64),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LogLevel {
    Info,
    Warn,
    Error,
}

pub struct LogEntry {
    pub at: String,
    pub level: LogLevel,
    pub source: &'static str,
    pub text: String,
}

#[derive(Clone, Debug)]
pub enum Drag {
    Press {
        at: Vec2,
        double: bool,
    },
    Orbit {
        last: Vec2,
        center: Option<Vec3>,
    },
    Pan {
        last: Vec2,
    },
    Zoom {
        last: Vec2,
        at: Option<Vec3>,
    },
    Fly {
        last: Vec2,
        at: Vec2,
        t0: std::time::Instant,
        moved: bool,
    },
    Gizmo {
        handle: crate::gizmo::Handle,
        target: GizmoTarget,
        start: f32,
        pos0: Vec3,
        rot0: glam::Quat,
        size0: Vec3,
    },
    Velocity {
        vy: f32,
    },
    Field {
        id: String,
        x0: f32,
        v0: f64,
        step: f64,
        moved: bool,
    },
    Split {
        which: Split,
        start: f32,
        size0: f32,
    },
    Timeline(crate::timeline::sheet::TlDrag),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Split {
    Left,
    Right,
    Bottom,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum GizmoTarget {
    Goal(Id),
    Start,
}

pub enum Setter {
    Num(Rc<dyn Fn(&mut Editor, f64, &mut Context<Editor>)>),
    Text(Rc<dyn Fn(&mut Editor, String, &mut Context<Editor>)>),
}

pub struct Popup {
    pub at: gpui::Point<Pixels>,
    pub items: Vec<(String, Option<String>, Rc<dyn Fn(&mut Editor, &mut Context<Editor>)>)>,
}

#[derive(Default)]
pub struct Memos {
    pub search_ctx: Memo<(u64, Vec<Goal>, Vec<Id>), (Vec<Option<usize>>, Vec<u16>)>,
    pub compare: Memo<(crate::compare::Side, crate::compare::Side), crate::compare::Compared>,
    pub compare_paths: Rc<crate::compare::panel::GraphPaths>,
}

pub struct Editor {
    pub focus: FocusHandle,
    pub memo: Memos,
    pub opts: Options,
    pub home: PathBuf,
    pub game: gearbox_packs::install::Game,
    pub waker: Arc<Waker>,
    pub sim: Sim,
    pub aux: Option<Aux>,
    pub picker: Option<Picker>,
    pub origin: Option<Arc<Savestate>>,
    pub search: Search,
    pub scene: Rc<RefCell<Scene>>,
    pub stats: Stats,
    pub layout: Layout,
    pub map: Option<PathBuf>,
    pub doc: Doc,
    pub undo: Undo,
    pub saves: crate::project::manager::Saves,
    pub project_path: Option<PathBuf>,
    pub spec: Spec,
    pub route: crate::lab::RouteSpec,
    pub setups: crate::setups::Setups,
    pub palette: Option<crate::ui::menus::Palette>,
    pub job: crate::optimize::SearchJob,
    pub trick_spans: Vec<crate::lab::TrickSpan>,
    pub effect_spans: Vec<crate::lab::EffectSpan>,
    pub setup_ticks: usize,
    pub trick_checks: HashMap<Id, [u32; 3]>,
    opening: Opening,
    pub race_ms0: i32,
    pub world: Option<Arc<World>>,
    pub world_ready: bool,
    pub world_tris: usize,
    pub gates: Vec<GateInfo>,
    pub gate_names: HashMap<u32, String>,
    gate_names_gen: Option<u64>,
    gate_names_final: bool,
    pub loading: Option<String>,
    pub open_error: Option<String>,
    pub visual_state: Option<String>,
    pub frames_gen: u64,
    pub reach: Vec<Reach>,
    pub reach_gen: u64,
    pub diff_cache: crate::optimize::panel::DiffCache,
    pub ref_times: Vec<Option<i32>>,
    pub runs_frames: HashMap<Key, Arc<Vec<Frame>>>,
    pub runs_pending: std::collections::HashSet<Key>,
    pub ghosts: Vec<GhostEntry>,
    pub compare: (RunRef, RunRef),
    pub reference: RunRef,
    pub sel: Sel,
    pub tool: Tool,
    pub preview: Option<u64>,
    pub checks: HashMap<u64, String>,
    pub accept_check: Option<(u64, Arc<Vec<Frame>>, usize)>,
    pub camera: Camera,
    pub viewport: Bounds<Pixels>,
    pub vp: glam::Mat4,
    pub drag: Option<Drag>,
    pub hover_handle: Option<crate::gizmo::Handle>,
    pub hover_velocity: bool,
    pub hover_hit: Option<(Vec2, Vec3, Instant)>,
    pub hover_gate: Option<u32>,
    pub mouse: Vec2,
    pub car_preview: Option<StartState>,
    pub fly_keys: [bool; 6],
    pub drawing: Option<Id>,
    pub shift_down: bool,
    pub alt_down: bool,
    pub search_seen: u64,
    pub tries: Arc<Vec<(Vec<[f32; 3]>, crate::optimize::Mark)>>,
    pub tries_gen: u64,
    pub multi: Vec<Sel>,
    pub sel_anchor: Option<Sel>,
    pub search_running: bool,
    pub go_on_pending: bool,
    pub search_key: String,
    pub search_stale: Option<(String, Instant)>,
    pub follow_timer: bool,
    pub auto_preview: bool,
    pub last_paint: Option<Instant>,
    pub last_output: Option<Output>,
    pub present_pending: bool,
    pub dirty: bool,
    pub framed: bool,
    pub scale: f32,
    pub show: Show,
    pub contacts: Option<(usize, [(Vec3, Option<Vec3>); 4])>,
    pub contacts_requested: Option<usize>,
    pub pick_us: Option<u64>,
    pub cursor: usize,
    pub transport: crate::timeline::Transport,
    pub play_speed: f32,
    pub tl: crate::timeline::sheet::TlView,
    pub tick_sel: Option<Range<usize>>,
    pub clipboard: Option<Vec<Controls>>,
    pub paint_tool: bool,
    pub set_value: f32,
    pub lanes: Bounds<Pixels>,
    pub editing: Option<FieldEdit>,
    pub setters: HashMap<String, Setter>,
    pub field_value: HashMap<String, String>,
    pub field_order: Vec<(crate::ui::panes::PaneKind, String)>,
    pub panes: Option<crate::ui::panes::Panes>,
    pub rev: u64,
    pub tl_paint: Option<(u64, std::rc::Rc<crate::timeline::sheet::Paint>)>,
    pub tl_cache: Rc<crate::timeline::sheet::paint::LaneCache>,
    pub tick_pending: bool,
    pub popup: Option<Popup>,
    pub cheatsheet: bool,
    pub collapsed: std::collections::HashSet<String>,
    pub log: Vec<LogEntry>,
    pub status: Option<(String, LogLevel, Instant)>,
    pub field_errors: HashMap<String, String>,
    pub catalog: Vec<PathBuf>,
    pub window_id: Option<isize>,
    pub ui_frame_start: Option<f32>,
    pub script: Option<crate::script::Script>,
    pub shot_frames: u32,
    pub script_ran: Instant,
    pub script_in_frame: bool,
    pub last_undo_merge: Option<(String, Instant)>,
    pub project_name: String,
    pub projects_open: bool,
    pub pm: ProjectsUi,
}

#[derive(Clone, Debug)]
pub struct Show {
    pub physics: bool,
    pub stadium: bool,
    pub contacts: bool,
    pub gates: bool,
    pub trail: bool,
    pub ghosts: bool,
    pub tries: bool,
    pub branches: bool,
    pub tricks: bool,
    pub setups: bool,
    pub hidden_families: Vec<crate::materials::Family>,
}

pub fn v2(p: gpui::Point<Pixels>) -> Vec2 {
    Vec2::new(f32::from(p.x), f32::from(p.y))
}

impl Editor {
    pub fn new(
        opts: Options,
        game: gearbox_packs::install::Game,
        home: PathBuf,
        scene: Scene,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> Self {
        let (waker, mut rx) = Waker::new();
        let w = waker.clone();
        let sim = Sim::new(game.packs.clone(), Arc::new(move || w.wake()));
        let wk = waker.clone();
        if opts.automated() {
            cx.spawn_in(window, async move |this, cx| {
                loop {
                    cx.background_executor().timer(std::time::Duration::from_millis(20)).await;
                    let ran = this.update_in(cx, |e, window, cx| {
                        if e.script_ran.elapsed() > std::time::Duration::from_millis(100) {
                            e.script_in_frame = false;
                            e.advance_unpainted();
                            e.automate(window, cx);
                            window.refresh();
                        }
                    });
                    if ran.is_err() {
                        break;
                    }
                }
            })
            .detach();
        }
        if opts.scenario.is_some() {
            cx.on_app_quit(|e, _| {
                e.quit_script();
                async {}
            })
            .detach();
        }
        cx.spawn(async move |this, cx| {
            use futures::StreamExt;
            while rx.next().await.is_some() {
                wk.taken();
                if this.update(cx, |app, cx| app.poll(cx)).is_err() {
                    break;
                }
            }
        })
        .detach();
        if opts.automated() {
            crate::ui::widgets::TRACKING.store(true, std::sync::atomic::Ordering::Relaxed);
        }
        let focus = cx.focus_handle();
        window.focus(&focus, cx);
        let layout = Layout::load(&home);
        let catalog = crate::catalog::scan_maps(&game);
        let mut app = Self {
            focus,
            memo: Memos::default(),
            home,
            game,
            waker,
            sim,
            aux: None,
            picker: None,
            origin: None,
            search: Search::default(),
            scene: Rc::new(RefCell::new(scene)),
            stats: Stats::default(),
            layout,
            map: None,
            doc: Doc::new(InputFile::blank(-1500), 6000, Origin::Blank),
            undo: Undo::default(),
            saves: Default::default(),
            project_path: None,
            spec: Spec::default(),
            route: crate::lab::RouteSpec::default(),
            setups: Default::default(),
            trick_spans: Vec::new(),
            effect_spans: Vec::new(),
            palette: None,
            job: Default::default(),
            setup_ticks: 150,
            trick_checks: HashMap::new(),
            opening: Opening::default(),
            race_ms0: -1500,
            world: None,
            world_ready: false,
            world_tris: 0,
            gates: Vec::new(),
            gate_names: HashMap::new(),
            gate_names_gen: None,
            gate_names_final: false,
            loading: None,
            open_error: None,
            visual_state: Some("Loading textured models \u{2026}".into()),
            frames_gen: 0,
            reach: Vec::new(),
            reach_gen: 0,
            diff_cache: Default::default(),
            ref_times: Vec::new(),
            runs_frames: HashMap::new(),
            runs_pending: Default::default(),
            ghosts: Vec::new(),
            compare: (RunRef::Current, RunRef::Previous),
            reference: RunRef::Previous,
            sel: Sel::None,
            tool: Tool::Select,
            preview: None,
            checks: HashMap::new(),
            accept_check: None,
            camera: Camera::default(),
            viewport: Bounds::default(),
            vp: glam::Mat4::IDENTITY,
            drag: None,
            hover_handle: None,
            hover_velocity: false,
            hover_hit: None,
            hover_gate: None,
            mouse: Vec2::ZERO,
            car_preview: None,
            fly_keys: [false; 6],
            drawing: None,
            shift_down: false,
            alt_down: false,
            search_seen: 0,
            tries: Arc::default(),
            tries_gen: 0,
            multi: Vec::new(),
            sel_anchor: None,
            search_running: false,
            go_on_pending: false,
            search_key: String::new(),
            search_stale: None,
            follow_timer: false,
            auto_preview: false,
            last_paint: None,
            last_output: None,
            present_pending: false,
            dirty: true,
            framed: false,
            scale: window.scale_factor(),
            show: Show {
                physics: opts.physics,
                stadium: opts.stadium,
                contacts: false,
                gates: true,
                trail: true,
                ghosts: true,
                tries: true,
                branches: false,
                tricks: true,
                setups: true,
                hidden_families: Vec::new(),
            },
            contacts: None,
            contacts_requested: None,
            pick_us: None,
            cursor: 0,
            transport: Default::default(),
            play_speed: 1.0,
            tl: Default::default(),
            tick_sel: None,
            clipboard: None,
            paint_tool: false,
            set_value: 0.0,
            lanes: Bounds::default(),
            editing: None,
            setters: HashMap::new(),
            field_value: HashMap::new(),
            field_order: Vec::new(),
            panes: None,
            rev: 0,
            tl_paint: None,
            tl_cache: Rc::default(),
            tick_pending: false,
            popup: None,
            cheatsheet: false,
            collapsed: ["world".to_string()].into_iter().collect(),
            log: Vec::new(),
            status: None,
            field_errors: HashMap::new(),
            catalog,
            window_id: None,
            ui_frame_start: None,
            script: opts.scenario.as_ref().map(crate::script::Script::new),
            shot_frames: 0,
            script_ran: Instant::now(),
            script_in_frame: false,
            last_undo_merge: None,
            project_name: "project".into(),
            projects_open: false,
            pm: ProjectsUi::default(),
            opts,
        };
        match std::mem::take(&mut app.opts.launch) {
            Launch::Project(path) => app.open_project(&path, cx),
            Launch::Projects => {
                app.show_projects();
                app.pm.picking_map |= app.opts.pick_map;
            }
            Launch::Map { path, inputs } => {
                app.project_name = crate::catalog::map_stem(&path).unwrap_or_else(|| "Project".into());
                let inputs = inputs.unwrap_or_else(|| InputSel::for_map(&app.home, &path));
                app.open_map(&path, inputs, Opening::Map, cx);
            }
        }
        if let Some(g) = app.opts.ghost.clone() {
            app.add_ghost(&g);
        }
        app
    }

    pub fn log(&mut self, level: LogLevel, source: &'static str, text: impl Into<String>) {
        let text = text.into();
        if level != LogLevel::Info || source == "search" || source == "io" {
            eprintln!("[{source}] {text}");
        }
        if level != LogLevel::Info || matches!(source, "goal" | "search" | "edit" | "io" | "view" | "start") {
            self.status = Some((text.clone(), level, Instant::now()));
        }
        self.log.push(LogEntry { at: doc::clock(), level, source, text });
        if self.log.len() > 2000 {
            self.log.remove(0);
        }
    }

    pub fn info(&mut self, source: &'static str, text: impl Into<String>) {
        self.log(LogLevel::Info, source, text);
    }

    pub fn error(&mut self, source: &'static str, text: impl Into<String>) {
        self.log(LogLevel::Error, source, text);
    }

    pub fn poll(&mut self, cx: &mut Context<Self>) {
        let ch = self.sim.poll();
        let mut changed = ch.frames || ch.edited || ch.probe || ch.opened.is_some() || !ch.errors.is_empty();
        for e in ch.errors {
            self.error("sim", e);
        }
        match ch.opened {
            Some(Ok(o)) => self.opened(o, cx),
            Some(Err(e)) => {
                self.loading = None;
                self.opening = Opening::default();
                self.open_error = Some(e.clone());
                self.error("sim", format!("open failed: {e}"));
            }
            None => {}
        }
        if ch.frames {
            self.frames_gen += 1;
            self.trick_spans = crate::lab::trick_spans(&self.sim.frames);
            self.effect_spans = crate::lab::effect_spans(&self.sim.frames);
            self.cursor = self.cursor.max(self.race_start_tick()).min(self.doc.len);
            self.dirty = true;
            self.reevaluate();
            self.frame_run_once();
        }
        if ch.frames || ch.edited {
            self.check_accept();
        }
        if ch.probe {
            cx.notify();
        }
        let picked = self.picker.as_ref().map(Picker::take).unwrap_or_default();
        let hovered =
            !picked.is_empty() && picked.iter().all(|p| matches!(p.purpose, crate::picker::Purpose::Hover));
        changed |= !picked.is_empty() && !hovered;
        for p in picked {
            self.picked(p);
        }
        let done = self.aux.as_ref().map(Aux::take).unwrap_or_default();
        changed |= !done.is_empty();
        for d in done {
            match d {
                background::Done::Gates(Ok(g)) => {
                    self.info(
                        "world",
                        format!(
                            "{} gates ({} checkpoints, {} finishes)",
                            g.len(),
                            g.iter().filter(|g| g.gate.kind != 1).count(),
                            g.iter().filter(|g| g.gate.kind == 1).count()
                        ),
                    );
                    self.gates = g;
                    self.merge_finish_goals();
                }
                background::Done::Gates(Err(e)) => self.error("world", format!("gates: {e}")),
                background::Done::Frames { key, frames, micros, error } => {
                    self.runs_pending.remove(&key);
                    if let Some(e) = error {
                        self.log(LogLevel::Warn, "sim", format!("{key:?}: {e}"));
                    }
                    if let Key::Candidate(id) = key {
                        self.candidate_simulated(id, &frames, micros);
                    }
                    self.runs_frames.insert(key, frames);
                    self.dirty = true;
                }
            }
        }

        let (search_changed, progressed) = self.poll_search();
        changed |= search_changed;
        self.name_gates();
        changed |= self.autosave();
        if let Some(rx) = &self.pm.cards_rx {
            while let Ok(c) = rx.try_recv() {
                self.pm.cards.insert(c.path.clone(), c);
            }
        }
        if changed || self.projects_open {
            cx.notify();
            return;
        }
        if progressed {
            for p in [PaneKind::Title, PaneKind::Right, PaneKind::Viewport] {
                self.notify_pane(p, cx);
            }
        }
        if hovered {
            for p in [PaneKind::Right, PaneKind::Viewport] {
                self.notify_pane(p, cx);
            }
        }
    }

    pub fn save_layout(&mut self) {
        if let Err(e) = self.layout.save(&self.home) {
            self.error("io", format!("save layout: {e:#}"));
        }
    }
}
