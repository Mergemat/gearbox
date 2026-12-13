mod camera;
mod goals;
mod record;
mod smoke;
mod workflow;

use crate::options::Scenario;
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use glam::{Vec2, Vec3};
use gpui::{
    Context, KeyDownEvent, KeyUpEvent, Keystroke, Modifiers, MouseButton, MouseDownEvent, MouseMoveEvent,
    MouseUpEvent, PinchEvent, PlatformInput, ScrollDelta, ScrollWheelEvent, TouchPhase, Window, point, px,
};

use crate::app::{Editor, Sel, Tool};
use crate::doc::GoalKind;
use crate::ui::widgets::HITS;

pub enum Flow {
    Next,
    Wait,
    Fail(String),
}

type StepFn = Box<dyn FnMut(&mut Editor, &mut Ctl) -> Flow>;

pub struct Ctl {
    pub out: Vec<PlatformInput>,
    pub n: u32,
    pub log: Vec<String>,
    pub fails: Vec<String>,
    pub dir: PathBuf,
    pub f: HashMap<&'static str, f64>,
    pub v: HashMap<&'static str, Vec3>,
    pub shots: Vec<PathBuf>,
    pub perf: Vec<String>,
    pub quit_ok: bool,
    shots_due: Vec<Shot>,
    recorder: Option<std::process::Child>,
}

struct Shot {
    path: PathBuf,
    spread: Option<([u32; 4], &'static str)>,
}

fn road_ahead(e: &Editor) -> Option<Vec2> {
    let f = e.sim.frames.get(e.cursor)?;
    let (o, size) = (crate::app::v2(e.viewport.origin), e.vsize());
    let clear = |s: &Vec2| s.x > o.x + 80.0 && s.y < o.y + size.y - 60.0;
    [12.0, 9.0, 6.0, 4.0]
        .into_iter()
        .find_map(|d| e.wpt(Vec3::from(f.position()) + Vec3::from(f.axis(2)) * d).filter(clear))
}

fn newest(e: &Editor) -> Option<&crate::doc::Goal> {
    e.doc.goals.iter().max_by_key(|g| g.id)
}

fn gate_goal(e: &Editor) -> Option<(usize, &crate::doc::Goal)> {
    e.doc.goals.iter().enumerate().find(|(_, g)| matches!(g.kind, GoalKind::Gate(_)))
}

fn secs() -> f64 {
    static T0: std::sync::OnceLock<Instant> = std::sync::OnceLock::new();
    T0.get_or_init(Instant::now).elapsed().as_secs_f64()
}

fn at(p: Vec2) -> gpui::Point<gpui::Pixels> {
    point(px(p.x), px(p.y))
}

fn ks(s: &str) -> Keystroke {
    let mut k = Keystroke::parse(s).unwrap_or_else(|_| panic!("keystroke {s}"));
    if k.modifiers == Modifiers::default() && k.key.chars().count() == 1 {
        k.key_char = Some(k.key.clone());
    }
    k
}

impl Ctl {
    pub fn say(&mut self, s: impl Into<String>) {
        let s = s.into();
        eprintln!("[script] {s}");
        self.log.push(s);
    }
    pub fn key(&mut self, s: &str) {
        self.key_down(s);
        self.key_up(s);
    }
    pub fn key_down(&mut self, s: &str) {
        self.out.push(PlatformInput::KeyDown(KeyDownEvent {
            keystroke: ks(s),
            is_held: false,
            prefer_character_input: false,
        }));
    }
    pub fn key_up(&mut self, s: &str) {
        self.out.push(PlatformInput::KeyUp(KeyUpEvent { keystroke: ks(s) }));
    }
    pub fn typ(&mut self, text: &str) {
        for c in text.chars() {
            let k = Keystroke {
                modifiers: Modifiers::default(),
                key: c.to_string(),
                key_char: Some(c.to_string()),
            };
            self.out.push(PlatformInput::KeyDown(KeyDownEvent {
                keystroke: k.clone(),
                is_held: false,
                prefer_character_input: false,
            }));
            self.out.push(PlatformInput::KeyUp(KeyUpEvent { keystroke: k }));
        }
    }
    pub fn move_to(&mut self, p: Vec2, pressed: Option<MouseButton>, modifiers: Modifiers) {
        self.out.push(PlatformInput::MouseMove(MouseMoveEvent {
            position: at(p),
            pressed_button: pressed,
            modifiers,
        }));
    }
    pub fn down(&mut self, p: Vec2, button: MouseButton, modifiers: Modifiers, count: usize) {
        self.out.push(PlatformInput::MouseDown(MouseDownEvent {
            button,
            position: at(p),
            modifiers,
            click_count: count,
            first_mouse: false,
        }));
    }
    pub fn up(&mut self, p: Vec2, button: MouseButton, modifiers: Modifiers, count: usize) {
        self.out.push(PlatformInput::MouseUp(MouseUpEvent {
            button,
            position: at(p),
            modifiers,
            click_count: count,
        }));
    }
    pub fn click(&mut self, p: Vec2) {
        self.move_to(p, None, Modifiers::default());
        self.down(p, MouseButton::Left, Modifiers::default(), 1);
        self.up(p, MouseButton::Left, Modifiers::default(), 1);
    }
    pub fn drag(&mut self, path: &[Vec2], button: MouseButton, modifiers: Modifiers) {
        self.move_to(path[0], None, modifiers);
        self.down(path[0], button, modifiers, 1);
        for p in &path[1..] {
            self.move_to(*p, Some(button), modifiers);
        }
        self.up(*path.last().unwrap(), button, modifiers, 1);
    }
    pub fn scroll_px(&mut self, p: Vec2, d: Vec2, modifiers: Modifiers, phase: TouchPhase) {
        self.out.push(PlatformInput::ScrollWheel(ScrollWheelEvent {
            position: at(p),
            delta: ScrollDelta::Pixels(point(px(d.x), px(d.y))),
            modifiers,
            touch_phase: phase,
        }));
    }
    pub fn scroll_lines(&mut self, p: Vec2, dy: f32, modifiers: Modifiers) {
        self.out.push(PlatformInput::ScrollWheel(ScrollWheelEvent {
            position: at(p),
            delta: ScrollDelta::Lines(point(0.0, dy)),
            modifiers,
            touch_phase: TouchPhase::Moved,
        }));
    }
    pub fn pinch(&mut self, p: Vec2, delta: f32) {
        self.out.push(PlatformInput::Pinch(PinchEvent {
            position: at(p),
            delta,
            modifiers: Modifiers::default(),
            phase: TouchPhase::Moved,
        }));
    }
    pub fn dbl_click_id(&mut self, id: &str) -> bool {
        let Some(p) = hit(id) else { return false };
        self.move_to(p, None, Modifiers::default());
        for n in 1..=2 {
            self.down(p, MouseButton::Left, Modifiers::default(), n);
            self.up(p, MouseButton::Left, Modifiers::default(), n);
        }
        true
    }
    pub fn click_id(&mut self, id: &str) -> bool {
        match hit(id) {
            Some(c) => {
                self.click(c);
                true
            }
            None => false,
        }
    }
    pub fn shot(&mut self, name: &str) {
        let path = self.dir.join(format!("{name}.png"));
        self.shots_due.push(Shot { path, spread: None });
    }
    pub fn rendered(&mut self, e: &Editor, name: &str, what: &'static str) {
        let path = self.dir.join(format!("{name}.jpg"));
        let (o, size) = (crate::app::v2(e.viewport.origin), e.vsize());
        let k = e.scale;
        let rect = [
            ((o.x + size.x * 0.25) * k) as u32,
            ((o.y + size.y * 0.25) * k) as u32,
            ((o.x + size.x * 0.75) * k) as u32,
            ((o.y + size.y * 0.75) * k) as u32,
        ];
        self.shots_due.push(Shot { path, spread: Some((rect, what)) });
    }
    pub fn check(&mut self, ok: bool, what: impl Into<String>) {
        let w = what.into();
        if ok {
            self.say(format!("  \u{2713} {w}"));
        } else {
            self.say(format!("  \u{2717} {w}"));
            self.fails.push(w);
        }
    }
}

fn luma_spread(path: &Path, [x0, y0, x1, y1]: [u32; 4]) -> f32 {
    let Ok(img) = image::open(path).map(|i| i.to_luma8()) else { return 0.0 };
    let (x1, y1) = (x1.min(img.width()), y1.min(img.height()));
    let px: Vec<f32> = (y0..y1)
        .flat_map(|y| (x0..x1).map(move |x| (x, y)))
        .map(|(x, y)| img.get_pixel(x, y).0[0] as f32)
        .collect();
    let n = px.len().max(1) as f32;
    let mean = px.iter().sum::<f32>() / n;
    (px.iter().map(|v| (v - mean) * (v - mean)).sum::<f32>() / n).sqrt()
}

#[cfg(feature = "headless")]
fn save_frame(window: &Window, path: &Path) -> bool {
    let Ok(frame) = window.render_to_image() else { return false };
    let (w, h) = frame.dimensions();
    let Some(img) = image::RgbaImage::from_raw(w, h, frame.into_raw()) else { return false };
    let img = image::DynamicImage::ImageRgba8(img);
    if path.extension().is_some_and(|x| x == "jpg") {
        img.to_rgb8().save(path).is_ok()
    } else {
        img.save(path).is_ok()
    }
}

#[cfg(not(feature = "headless"))]
fn save_frame(_: &Window, _: &Path) -> bool {
    false
}

pub fn hit(id: &str) -> Option<Vec2> {
    HITS.with(|h| h.borrow().get(id).map(|x| x.1)).map(|b| {
        Vec2::new(f32::from(b.origin.x + b.size.width * 0.5), f32::from(b.origin.y + b.size.height * 0.5))
    })
}

const SHIFT: Modifiers =
    Modifiers { shift: true, control: false, alt: false, platform: false, function: false };
const ALT: Modifiers =
    Modifiers { shift: false, control: false, alt: true, platform: false, function: false };
const NONE: Modifiers =
    Modifiers { shift: false, control: false, alt: false, platform: false, function: false };

pub struct Script {
    report: PathBuf,
    steps: Vec<(&'static str, StepFn)>,
    i: usize,
    wait: u32,
    since: Instant,
    began: Instant,
    pub ctl: Ctl,
    timer_frames: u32,
    done: bool,
    inflight: std::rc::Rc<std::cell::Cell<bool>>,
}

impl Script {
    pub fn new(scenario: &Scenario) -> Self {
        let (dir, report) = match scenario {
            Scenario::Full(dir) | Scenario::Smoke(dir) => (dir.clone(), dir.join("report.txt")),
            Scenario::Record { path, script_dir } => (
                script_dir.clone().unwrap_or_else(|| path.parent().unwrap_or(Path::new(".")).to_owned()),
                path.with_extension("txt"),
            ),
        };
        let ctl = Ctl {
            out: Vec::new(),
            n: 0,
            log: Vec::new(),
            fails: Vec::new(),
            dir,
            recorder: None,
            f: HashMap::new(),
            v: HashMap::new(),
            shots: Vec::new(),
            perf: Vec::new(),
            shots_due: Vec::new(),
            quit_ok: false,
        };
        let mut script = Self {
            report,
            steps: Vec::new(),
            i: 0,
            wait: 0,
            since: Instant::now(),
            began: Instant::now(),
            ctl,
            timer_frames: 0,
            inflight: Default::default(),
            done: false,
        };
        match scenario {
            Scenario::Full(_) => {
                camera::steps(&mut script);
                goals::steps(&mut script);
                workflow::steps(&mut script);
            }
            Scenario::Smoke(_) => smoke::steps(&mut script),
            Scenario::Record { path, .. } => record::steps(&mut script, path.clone()),
        }
        script
    }

    fn add(&mut self, name: &'static str, f: impl FnMut(&mut Editor, &mut Ctl) -> Flow + 'static) {
        self.steps.push((name, Box::new(f)));
    }
}

impl Editor {
    pub fn ready(&self) -> bool {
        self.world_ready
            && self.sim.done()
            && (self.show.physics || self.visual_state.is_none())
            && self.loading.is_none()
    }

    pub fn screenshot(&self, window: &Window, path: &Path) -> bool {
        let _ = std::fs::create_dir_all(path.parent().unwrap_or(Path::new(".")));
        let ok = if self.opts.headless { save_frame(window, path) } else { self.capture_window(path) };
        eprintln!("screenshot {} {}", path.display(), if ok { "saved" } else { "FAILED" });
        ok
    }

    fn capture_window(&self, path: &Path) -> bool {
        let Some(id) = self.window_id else { return false };
        let kind = if path.extension().is_some_and(|x| x == "jpg") { "-tjpg" } else { "-tpng" };
        std::process::Command::new("screencapture")
            .arg("-x")
            .arg("-o")
            .arg(kind)
            .arg(format!("-l{id}"))
            .arg(path)
            .status()
            .is_ok_and(|s| s.success())
    }

    fn take_shots(&self, window: &Window, c: &mut Ctl) {
        for shot in std::mem::take(&mut c.shots_due) {
            let name = shot.path.file_stem().unwrap_or_default().to_string_lossy().into_owned();
            if !self.screenshot(window, &shot.path) {
                c.fails.push(format!("screenshot {name} failed"));
                continue;
            }
            if let Some((rect, what)) = shot.spread {
                let sd = luma_spread(&shot.path, rect);
                c.check(sd > 8.0, format!("{what} (luma spread {sd:.1})"));
            }
            c.shots.push(std::fs::canonicalize(&shot.path).unwrap_or(shot.path));
        }
    }

    pub fn wpt(&self, p: Vec3) -> Option<Vec2> {
        let s = crate::camera::project(&self.vp, self.vsize(), p)?;
        let size = self.vsize();
        (s.x > 4.0 && s.y > 40.0 && s.x < size.x - 4.0 && s.y < size.y - 4.0)
            .then(|| s + crate::app::v2(self.viewport.origin))
    }

    pub fn vcenter(&self) -> Vec2 {
        crate::app::v2(self.viewport.origin) + self.vsize() * 0.5
    }

    pub fn ruler_y(&self) -> f32 {
        f32::from(self.tl.bounds.origin.y) + 9.0
    }

    fn settled(&self) -> bool {
        self.camera.goal == self.camera.cur
    }

    pub fn automate(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        self.script_ran = Instant::now();
        if let Some(path) = self.opts.shot.clone() {
            let cards_loading = self.projects_open && self.pm.cards.len() < self.pm.cards_total;
            if (!self.ready() && self.open_error.is_none() && !self.projects_open) || cards_loading {
                if self.script_in_frame {
                    self.animate(window, cx);
                }
                return;
            }
            self.shot_frames += 1;
            if self.script_in_frame {
                self.animate(window, cx);
            }
            if self.shot_frames == 40 {
                self.screenshot(window, &path);
                self.opts.shot = None;
                if self.opts.exit || (self.opts.headless && self.script.is_none()) {
                    crate::app::quit(cx);
                }
            }
            return;
        }
        let Some(mut s) = self.script.take() else { return };
        if s.done {
            self.script = Some(s);
            return;
        }
        if self.script_in_frame {
            self.animate(window, cx);
        }
        if s.inflight.get() {
            self.script = Some(s);
            return;
        }
        if s.wait > 0 {
            s.wait -= 1;
            self.script = Some(s);
            return;
        }
        if let Some(error) = &self.open_error {
            s.ctl.fails.push(format!("open failed: {error}"));
        }
        if s.i >= s.steps.len() || self.open_error.is_some() {
            self.finish_script(&mut s);
            self.script = Some(s);
            crate::app::quit(cx);
            return;
        }
        let (name, f) = &mut s.steps[s.i];
        s.ctl.n += 1;
        s.timer_frames += !self.script_in_frame as u32;
        let flow = f(self, &mut s.ctl);
        self.take_shots(window, &mut s.ctl);
        let refresh = s.ctl.n == 1 || !matches!(flow, Flow::Wait);
        let elapsed = s.since.elapsed();
        let advance = match flow {
            Flow::Next => {
                let timer = if s.timer_frames * 10 > s.ctl.n {
                    format!(" ({} of {} frames on the timer: the window drew none)", s.timer_frames, s.ctl.n)
                } else {
                    String::new()
                };
                s.ctl.say(format!(
                    "step {} \u{00b7} {name} \u{00b7} {:.2} s{timer}",
                    s.i + 1,
                    elapsed.as_secs_f32()
                ));
                true
            }
            Flow::Wait if elapsed > Duration::from_secs(90) => {
                s.ctl.fails.push(format!("{name}: timed out"));
                s.ctl.say(format!("step {} \u{00b7} {name} \u{00b7} TIMED OUT", s.i + 1));
                true
            }
            Flow::Wait => {
                if s.ctl.n % 600 == 0 {
                    eprintln!(
                        "[script] waiting in {name}: world {} sim done {} ({} frames / {} ticks, busy {:?}) visual {:?} loading {:?} gates {} origin {}",
                        self.world_ready,
                        self.sim.done(),
                        self.sim.frames.len(),
                        self.doc.len,
                        self.sim.busy,
                        self.visual_state,
                        self.loading,
                        self.gates.len(),
                        self.origin.is_some()
                    );
                }
                false
            }
            Flow::Fail(m) => {
                s.ctl.fails.push(format!("{name}: {m}"));
                s.ctl.say(format!("step {} \u{00b7} {name} \u{00b7} FAILED: {m}", s.i + 1));
                let shot = s.ctl.dir.join(format!("failed-{:02}.png", s.i + 1));
                if self.screenshot(window, &shot) {
                    s.ctl.shots.push(shot);
                }
                true
            }
        };
        if advance {
            s.i += 1;
            s.ctl.n = 0;
            s.timer_frames = 0;
            s.wait = 4;
            s.since = Instant::now();
        }
        let events = std::mem::take(&mut s.ctl.out);
        let inflight = s.inflight.clone();
        self.script = Some(s);
        if !events.is_empty() || refresh {
            inflight.set(true);
            cx.spawn_in(window, async move |this, cx| {
                let _ = cx.update(|window, cx| {
                    for e in events {
                        window.dispatch_event(e, cx);
                    }
                });
                inflight.set(false);
                if refresh {
                    let _ = this.update(cx, |_, cx| cx.notify());
                }
            })
            .detach();
        }
    }

    pub fn quit_script(&mut self) {
        let Some(mut s) = self.script.take() else { return };
        if !s.done && !s.steps.is_empty() {
            if let Some((name, _)) = s.steps.get(s.i) {
                let name = *name;
                if s.ctl.quit_ok {
                    s.ctl.say(format!(
                        "step {} \u{00b7} {name} \u{00b7} {:.2} s",
                        s.i + 1,
                        s.since.elapsed().as_secs_f32()
                    ));
                    s.i += 1;
                } else {
                    s.ctl.fails.push(format!("the app quit during step {}: {name}", s.i + 1));
                }
            }
            self.finish_script(&mut s);
        }
        self.script = Some(s);
    }

    fn finish_script(&mut self, s: &mut Script) {
        s.ctl.stop_recording();
        s.done = true;
        let mut r = String::new();
        r += &format!(
            "# editor scripted run \u{00b7} {:.1} s \u{00b7} {} of {} steps\n\n",
            s.began.elapsed().as_secs_f32(),
            s.i.min(s.steps.len()),
            s.steps.len()
        );
        r += &format!("{} checks failed\n\n", s.ctl.fails.len());
        for f in &s.ctl.fails {
            r += &format!("FAIL {f}\n");
        }
        r += "\n## Log\n";
        for l in &s.ctl.log {
            r += &format!("{l}\n");
        }
        r += "\n## Frame times\n";
        for p in &s.ctl.perf {
            r += &format!("{p}\n");
        }
        r += "\n## Screenshots\n";
        for p in &s.ctl.shots {
            r += &format!("{}\n", p.display());
        }
        r += "\n## Console (errors and warnings)\n";
        for l in self.log.iter().filter(|l| l.level != crate::app::LogLevel::Info) {
            r += &format!("{} [{}] {}\n", l.at, l.source, l.text);
        }
        let path = &s.report;
        if let Err(err) = std::fs::write(path, &r) {
            let message = format!("writing script report {}: {err}", path.display());
            eprintln!("{message}");
            s.ctl.fails.push(message);
        }
        eprintln!("{r}");
        eprintln!("report: {}", path.display());
    }
}

fn perf_start(e: &mut Editor) {
    e.stats.clear();
    crate::ui::widgets::TRACKING.store(false, std::sync::atomic::Ordering::Relaxed);
}

fn perf_end(e: &Editor, c: &mut Ctl, label: &str) {
    crate::ui::widgets::TRACKING.store(true, std::sync::atomic::Ordering::Relaxed);
    let s = &e.stats;
    let line = format!(
        "{label}: frame interval p50 {:.2} ms, p95 {:.2} ms, p99 {:.2} ms, max {:.2} ms ({} frames, {:.0} fps median) \u{00b7} UI CPU p50 {:.2} ms p99 {:.2} ms \u{00b7} 3D GPU p50 {:.2} ms \u{00b7} input\u{2192}frame p50 {:.1} ms",
        s.interval.pct(0.5),
        s.interval.pct(0.95),
        s.interval.pct(0.99),
        s.interval.pct(1.0),
        s.interval.len(),
        1000.0 / s.interval.pct(0.5).max(0.01),
        s.ui_frame.pct(0.5),
        s.ui_frame.pct(0.99),
        s.gpu_scene.pct(0.5),
        s.input_latency.pct(0.5)
    );
    c.say(line.clone());
    c.perf.push(line);
}
