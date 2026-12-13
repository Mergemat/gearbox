mod interaction;
pub mod paint;

use paint::{paint_lanes, paint_static};

use std::ops::Range;
use std::sync::Arc;

use gearbox_engine::Controls;

use gpui::{
    App, Bounds, Context, CursorStyle, DispatchPhase, Font, FontWeight, Hitbox, HitboxBehavior,
    InteractiveElement, IntoElement, MouseButton, MouseDownEvent, MouseMoveEvent, MouseUpEvent,
    ParentElement, PathBuilder, PinchEvent, Pixels, Point, ScrollWheelEvent, SharedString,
    StatefulInteractiveElement, Styled, TextAlign, TextRun, Window, canvas, div, fill, point, px, size,
};

use crate::app::*;
use crate::doc;
use crate::fmt::fmt_ms;
use crate::theme::{self, c};
use crate::ui::widgets::*;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Lane {
    Ruler,
    Track,
    Plan,
    Tricks,
    Effects,
    Speed,
    Steer,
    Gas,
    Brake,
    Overview,
}

pub const GUTTER: f32 = 132.0;
const RULER_H: f32 = 28.0;
pub const STRIP_Y: f32 = 18.0;
const STRIP_H: f32 = 9.0;
const TRACK_H: f32 = 20.0;
const PEDAL_H: f32 = 14.0;
const PLAN_H: f32 = 20.0;
const TRICKS_H: f32 = 14.0;
const OVER_H: f32 = 16.0;
const GAP: f32 = 2.0;
const NEAR: f32 = 6.0;

#[derive(Clone, Debug)]
pub enum TlDrag {
    Scrub,
    Select { anchor: usize },
    Paint { lane: Lane, value: f32, last: Option<(usize, f32)>, stroke: u64 },
    Pan { last_x: f32, start0: f64 },
    Window(WindowDrag),
    Split,
    Overview(OverviewDrag),
}

#[derive(Clone, Debug)]
pub enum WindowDrag {
    Start,
    Move { offset: usize },
    New { anchor: usize, previous: usize },
}

#[derive(Clone, Debug)]
pub enum OverviewDrag {
    Left { end: f64 },
    Right { start: f64 },
    Pan { grab: f64 },
}

#[derive(Default)]
pub struct TlView {
    pub start: f64,
    pub ppt: f64,
    pub fit: bool,
    pub bounds: Bounds<Pixels>,
    pub channel: usize,
    pub strokes: u64,
    pub hover: Option<(usize, Lane)>,
    pub split: f32,
}

impl TlView {
    pub fn tick_x(&self, tick: usize) -> f32 {
        f32::from(self.bounds.origin.x) + GUTTER + ((tick as f64 + 0.5 - self.start) * self.ppt) as f32
    }

    fn tick_at(&self, x: f32) -> usize {
        let local = x - f32::from(self.bounds.origin.x) - GUTTER;
        (self.start + local as f64 / self.ppt.max(1e-6)) as usize
    }

    fn split(&self) -> f32 {
        if self.split > 0.0 { self.split } else { 0.55 }
    }

    pub fn width(&self) -> f32 {
        (f32::from(self.bounds.size.width) - GUTTER - 8.0).max(200.0)
    }
}

fn lanes(h: f32, extra: (bool, bool, bool), split: f32) -> Vec<(Lane, f32, f32)> {
    let (plan, tricks) = (if extra.0 { PLAN_H } else { 0.0 }, if extra.1 { TRICKS_H } else { 0.0 });
    let effects = if extra.2 { TRICKS_H } else { 0.0 };
    let fixed = RULER_H + TRACK_H + plan + tricks + effects + 2.0 * PEDAL_H + OVER_H + 10.0 * GAP;
    let flex = (h - fixed).max(40.0);
    let order = [
        (Lane::Ruler, RULER_H),
        (Lane::Track, TRACK_H),
        (Lane::Plan, plan),
        (Lane::Tricks, tricks),
        (Lane::Effects, effects),
        (Lane::Speed, (flex * split).round()),
        (Lane::Steer, (flex * (1.0 - split)).round()),
        (Lane::Gas, PEDAL_H),
        (Lane::Brake, PEDAL_H),
        (Lane::Overview, OVER_H),
    ];
    let mut y = 0.0;
    order
        .iter()
        .map(|(l, hh)| {
            let r = (*l, y, *hh);
            y += hh
                + match l {
                    _ if *hh == 0.0 => 0.0,
                    Lane::Ruler => 0.0,
                    Lane::Brake => 3.0 * GAP,
                    _ => GAP,
                };
            r
        })
        .collect()
}

fn lane_name(l: Lane) -> (&'static str, Option<u32>) {
    match l {
        Lane::Ruler => ("", None),
        Lane::Track => ("Splits", None),
        Lane::Plan => ("Plan", Some(theme::SETUP)),
        Lane::Tricks => ("Tricks", Some(theme::WARN)),
        Lane::Effects => ("Effects", Some(theme::OK)),
        Lane::Speed => ("Speed", Some(theme::SPEED)),
        Lane::Steer => ("Steer", Some(theme::STEER)),
        Lane::Gas => ("Gas", Some(theme::OK)),
        Lane::Brake => ("Brake", Some(theme::ERROR)),
        Lane::Overview => ("Overview", None),
    }
}

#[derive(Clone)]
struct Mark {
    k: usize,
    name: String,
    color: u32,
    solid: bool,
    delta: Option<i32>,
}

pub struct Paint {
    len: usize,
    simulated: usize,
    race_ms0: i32,
    overview: (f64, f64),
    start: f64,
    ppt: f64,
    split: f32,
    speed: Arc<Vec<f32>>,
    b_speed: Option<Vec<(i32, f32)>>,
    b_label: Option<&'static str>,
    controls: Vec<Controls>,
    preview: Option<(Vec<Controls>, Vec<Range<usize>>)>,
    sel: Option<Range<usize>>,
    locks: Vec<Range<usize>>,
    /// From to where tries are driven to: what the search may change.
    window: Range<usize>,
    t0_tick: usize,
    start_tick: Option<usize>,
    marks: Vec<Mark>,
    ghost_ticks: Vec<usize>,
    paint_tool: bool,
    channel: usize,
    route: Option<(usize, usize, String)>,
    clips: Vec<(usize, usize, String, bool)>,
    tricks: Vec<crate::lab::TrickSpan>,
    effects: Vec<crate::lab::EffectSpan>,
    extra: (bool, bool, bool),
}

impl Editor {
    fn tl_tick_at(&self, x: f32) -> usize {
        self.tl.tick_at(x).max(self.race_start_tick())
    }

    pub fn tl_lanes(&self) -> Vec<(Lane, f32, f32)> {
        let b = self.tl.bounds;
        lanes(f32::from(b.size.height), self.tl_extra(), self.tl.split())
            .into_iter()
            .map(|(l, y, h)| (l, y + f32::from(b.origin.y), h))
            .collect()
    }

    fn tl_lane_at(&self, y: f32) -> Option<(Lane, f32, f32)> {
        self.tl_lanes().into_iter().find(|(_, y0, h)| *h > 0.0 && y >= *y0 && y < y0 + h + GAP)
    }

    fn tl_on_split(&self, y: f32) -> bool {
        self.tl_lanes()
            .into_iter()
            .find(|l| l.0 == Lane::Steer)
            .is_some_and(|(_, y0, _)| (y - (y0 - GAP * 0.5)).abs() <= 3.0)
    }

    fn tl_extra(&self) -> (bool, bool, bool) {
        let plan = !self.setup_clips().is_empty()
            || ((self.sel == Sel::Route || matches!(self.job, crate::optimize::SearchJob::Route(_)))
                && self.route_ticks().is_some());
        (plan, !self.trick_spans.is_empty(), !self.effect_spans.is_empty())
    }

    fn tl_fit_end(&self) -> usize {
        let len = self.doc.len.max(1);
        let finish = self.sim.frames.iter().position(|f| f.finish.is_some()).map(|k| k + 100);
        let last_input = self
            .doc
            .inputs
            .controls
            .iter()
            .rposition(|c| *c != gearbox_engine::Controls::default())
            .map(|i| ((self.doc.inputs.t0 - self.race_ms0) / 10).max(0) as usize + i + 200);
        finish.or(last_input).unwrap_or(len).max(self.search_span().end + 50).clamp(100, len.max(100))
    }

    pub fn tl_overview_span(&self) -> (f64, f64) {
        let k0 = self.race_start_tick() as f64;
        let view_end = self.tl.start + self.tl.width() as f64 / self.tl.ppt.max(1e-6);
        (k0, (self.tl_fit_end() as f64).max(view_end).max(k0 + 1.0))
    }

    fn tl_overview_tick(&self, x: f32) -> f64 {
        let (k0, k1) = self.tl_overview_span();
        let lx = (x - f32::from(self.tl.bounds.origin.x) - GUTTER) / self.tl.width();
        k0 + lx.clamp(0.0, 1.0) as f64 * (k1 - k0)
    }

    fn tl_snap(&self, k: usize, free: bool) -> usize {
        if free {
            return k;
        }
        let reach = (NEAR as f64 / self.tl.ppt.max(1e-6)).ceil() as i64;
        self.markers()
            .into_iter()
            .filter(|m| (*m as i64 - k as i64).abs() <= reach)
            .min_by_key(|m| (*m as i64 - k as i64).unsigned_abs())
            .unwrap_or(k)
    }

    pub fn fit_timeline(&mut self) {
        match self.tick_sel.clone() {
            Some(r) if r.len() > 1 && self.tl.ppt > 0.0 => {
                let pad = (r.len() as f64 * 0.08).max(5.0);
                self.tl.ppt = (self.tl.width() as f64 / (r.len() as f64 + 2.0 * pad)).clamp(0.02, 40.0);
                self.tl.start = (r.start as f64 - pad).max(self.race_start_tick() as f64);
            }
            _ => self.tl.fit = true,
        }
    }

    pub fn zoom_timeline(&mut self, f: f32) {
        let x0 = f32::from(self.tl.bounds.origin.x) + GUTTER;
        let cx = x0 + ((self.cursor as f64 - self.tl.start) * self.tl.ppt) as f32;
        let x = if cx >= x0 && cx <= x0 + self.tl.width() { cx } else { x0 + self.tl.width() * 0.5 };
        self.tl_zoom_at(x, f);
    }

    pub fn follow_playhead(&mut self) -> bool {
        let dragging_view =
            matches!(self.drag, Some(Drag::Timeline(TlDrag::Pan { .. } | TlDrag::Overview(_))));
        if !self.transport.playing() || dragging_view || self.tl.ppt <= 0.0 {
            return false;
        }
        let vis = self.tl.width() as f64 / self.tl.ppt;
        let k = self.cursor as f64;
        if k < self.tl.start || k > self.tl.start + vis * 0.95 {
            self.tl.start = (k - vis * 0.05).max(self.race_start_tick() as f64);
            return true;
        }
        false
    }

    pub fn dopesheet(&mut self, cx: &mut Context<Self>) -> impl IntoElement {
        if self.tl.ppt <= 0.0 || self.tl.fit {
            let k0 = self.race_start_tick();
            let span = self.tl_fit_end().saturating_sub(k0).max(100);
            self.tl.ppt = self.tl.width() as f64 / span as f64;
            self.tl.start = k0 as f64;
            self.tl.fit = false;
            self.rev += 1;
        }
        if self.tl_paint.as_ref().is_none_or(|(rev, _)| *rev != self.rev) {
            let p = self.lanes_paint();
            self.tl_paint = Some((self.rev, std::rc::Rc::new(p)));
        }
        self.dopesheet_body(cx)
    }

    fn lanes_paint(&mut self) -> Paint {
        let len = self.doc.len.max(1);
        let simulated = self.sim.frames.len();
        let speed: Arc<Vec<f32>> = Arc::new(self.sim.frames.iter().map(|f| f.speed_kmh()).collect());
        let controls: Vec<Controls> = (0..len).map(|k| self.control(k)).collect();
        let preview = self.preview.and_then(|id| {
            let c = self
                .search
                .live
                .lock()
                .unwrap()
                .candidates
                .iter()
                .find(|c| c.id == id)
                .map(|c| c.inputs.clone())?;
            let diff = doc::diff_ranges(&self.doc.inputs, &c, self.race_ms0, len);
            Some(((0..len).map(|k| doc::control_at(&c, self.race_ms0, k)).collect::<Vec<_>>(), diff))
        });
        let b_frames = match self.compare.1 {
            RunRef::Run(id) => self.runs_frames.get(&crate::background::Key::Run(id)),
            RunRef::Candidate(id) => self.runs_frames.get(&crate::background::Key::Candidate(id)),
            RunRef::Previous => {
                self.doc.history.last().and_then(|h| self.runs_frames.get(&crate::background::Key::Run(h.id)))
            }
            _ => None,
        };
        let (b_speed, b_splits): (Option<Vec<(i32, f32)>>, Option<Vec<i32>>) = match self.compare.1 {
            RunRef::Ghost(i) => match self.ghosts.get(i) {
                Some(g) => (
                    Some(g.track.samples.iter().map(|s| (s.time_ms, s.speed * 3.6)).collect()),
                    Some(g.track.checkpoints_ms.clone()),
                ),
                None => (None, None),
            },
            _ => match b_frames {
                Some(f) => (
                    Some(f.iter().map(|f| (f.race_ms, f.speed_kmh())).collect()),
                    Some(
                        f.windows(2)
                            .filter(|w| w[1].waypoints > w[0].waypoints)
                            .map(|w| w[1].last_crossing.map_or(w[1].race_ms, |c| c.1 as i32))
                            .collect(),
                    ),
                ),
                None => (None, None),
            },
        };
        let b_label = b_speed.as_ref().map(|_| match self.compare.1 {
            RunRef::Ghost(_) => "ghost",
            RunRef::Previous => "previous",
            RunRef::Candidate(_) => "result",
            _ => "run",
        });
        let mut marks: Vec<Mark> = Vec::new();
        for (g, r) in self.doc.goals.iter().zip(&self.reach) {
            if let Some(k) = r.tick {
                marks.push(Mark { k, name: g.name.clone(), color: theme::PIN, solid: true, delta: None });
            } else if let Some((k, _)) = r.closest {
                marks.push(Mark {
                    k,
                    name: format!("{} (closest)", g.name),
                    color: theme::PIN,
                    solid: false,
                    delta: None,
                });
            }
        }
        let mut crossing = 0;
        for k in 1..self.sim.frames.len() {
            let (a, b) = (&self.sim.frames[k - 1], &self.sim.frames[k]);
            if b.waypoints > a.waypoints {
                let name = b.last_crossing.map_or("CP".to_string(), |(w, _)| self.gate_name(w));
                let at = b.last_crossing.map_or(b.race_ms, |c| c.1 as i32);
                let delta = b_splits.as_ref().and_then(|s| s.get(crossing)).map(|t| at - t);
                crossing += 1;
                marks.push(Mark {
                    k,
                    name,
                    color: if b.finish.is_some() && a.finish.is_none() { theme::WARN } else { theme::TEXT },
                    solid: true,
                    delta,
                });
            }
        }
        let ghost_ticks = self
            .ghosts
            .iter()
            .filter(|g| g.visible)
            .flat_map(|g| g.track.checkpoints_ms.iter().map(|t| ((t - self.race_ms0) / 10).max(0) as usize))
            .collect();
        Paint {
            len,
            simulated,
            race_ms0: self.race_ms0,
            overview: self.tl_overview_span(),
            start: self.tl.start,
            ppt: self.tl.ppt,
            split: self.tl.split(),
            speed,
            b_speed,
            b_label,
            controls,
            preview,
            sel: self.tick_sel.clone(),
            locks: self.doc.locks.clone(),
            window: self.search_span(),
            t0_tick: ((self.doc.inputs.t0 - self.race_ms0).max(0) / 10) as usize,
            start_tick: self.start_tick(),
            marks,
            ghost_ticks,
            paint_tool: self.paint_tool,
            channel: self.tl.channel,
            route: (self.sel == Sel::Route || matches!(self.job, crate::optimize::SearchJob::Route(_)))
                .then(|| self.route_ticks())
                .flatten()
                .map(|(a, b)| (a, b, self.route_title())),
            clips: self
                .setup_clips()
                .into_iter()
                .map(|(id, a, b, name)| (a, b, name, self.sel == Sel::Setup(id)))
                .collect(),
            tricks: self.trick_spans.clone(),
            effects: self.effect_spans.clone(),
            extra: self.tl_extra(),
        }
    }

    fn dopesheet_body(&mut self, cx: &mut Context<Self>) -> impl IntoElement {
        let p = self.tl_paint.as_ref().unwrap().1.clone();
        let live = (self.cursor, self.tl.hover);
        let cache = self.tl_cache.clone();
        let this = cx.entity();
        let lanes_el = canvas(
            |b, window, _| window.insert_hitbox(b, HitboxBehavior::Normal),
            move |b: Bounds<Pixels>, hb: Hitbox, window: &mut Window, cx: &mut App| {
                paint_static(window, cx, b, &p, &cache);
                paint_lanes(window, cx, b, &p, Some(live));
                let style = cursor_at(&p, b, window.mouse_position(), window.modifiers().alt);
                window.set_cursor_style(style, &hb);
                this.update(cx, |e, _| {
                    e.tl.bounds = b;
                    e.lanes = b;
                });
                let t = this.clone();
                let h = hb.clone();
                window.on_mouse_event(move |ev: &MouseDownEvent, phase, window, cx| {
                    if phase == DispatchPhase::Bubble && h.is_hovered(window) {
                        t.update(cx, |e, cx| e.timeline_down(ev, cx));
                    }
                });
                let t = this.clone();
                let h = hb.clone();
                window.on_mouse_event(move |ev: &ScrollWheelEvent, phase, window, cx| {
                    if phase == DispatchPhase::Bubble && h.is_hovered(window) {
                        t.update(cx, |e, cx| e.timeline_scroll(ev, cx));
                    }
                });
                let t = this.clone();
                let h = hb.clone();
                window.on_mouse_event(move |ev: &PinchEvent, phase, window, cx| {
                    if phase == DispatchPhase::Bubble && h.is_hovered(window) {
                        t.update(cx, |e, cx| e.timeline_zoom(f32::from(ev.position.x), 1.0 + ev.delta, cx));
                    }
                });
                let t = this.clone();
                window.on_mouse_event(move |ev: &MouseMoveEvent, phase, window, cx| {
                    if phase != DispatchPhase::Bubble || t.read(cx).drag.is_some() {
                        return;
                    }
                    let inside = hb.is_hovered(window);
                    t.update(cx, |e, cx| {
                        let h = inside
                            .then(|| {
                                let lane = e.tl_lane_at(f32::from(ev.position.y)).map(|l| l.0)?;
                                (f32::from(ev.position.x) >= f32::from(e.tl.bounds.origin.x) + GUTTER)
                                    .then(|| (e.tl_tick_at(f32::from(ev.position.x)).min(e.doc.len), lane))
                            })
                            .flatten();
                        if h != e.tl.hover || inside {
                            e.tl.hover = h;
                            e.notify_pane(crate::ui::panes::PaneKind::Bottom, cx);
                        }
                    });
                });
            },
        )
        .size_full();
        let playing = self.transport.playing();
        let sel = self.tick_sel.clone();
        let locked_sel =
            sel.as_ref().is_some_and(|r| self.doc.locks.iter().any(|l| l.start < r.end && r.start < l.end));
        let ms0 = self.race_ms0;
        let tick_f = self.num(
            "tl.tick",
            f64::from(ms0 + 10 * self.cursor as i32) / 1000.0,
            Num { decimals: 2, ..SEC }.w(84.0),
            move |e, x, _| {
                e.pause();
                e.set_cursor((((x * 1000.0).round() as i32 - ms0) / 10).max(0) as usize)
            },
            cx,
        );
        let len_f = self.num(
            "tl.len",
            self.doc.len as f64 / 100.0,
            Num::new(1, "s", 0.1).w(56.0).range(1.0, 600.0),
            |e, x, _| {
                let n = (x * 100.0).round() as usize;
                e.edit("run length", Some("run.len"), |d| d.set_len(n))
            },
            cx,
        );
        let sp = self.choice(
            "tl.speed",
            (self.play_speed * 100.0).round() as u32,
            vec![
                ("\u{00bc}\u{00d7}", 25u32),
                ("\u{00bd}\u{00d7}", 50),
                ("1\u{00d7}", 100),
                ("2\u{00d7}", 200),
            ],
            |e, v, _| e.play_speed = v as f32 / 100.0,
            cx,
        );
        let chan_names = ["@icons/gas.svg|Gas", "@icons/brake.svg|Brake", "@icons/steer.svg|Steer"];
        let ch = self.tl.channel;
        let chan = self.choice(
            "tl.channel",
            ch,
            (0..3).map(|i| (chan_names[i], i)).collect(),
            |e, v, _| e.tl.channel = v,
            cx,
        );
        let (vmin, vmax) = if ch == 2 { (-1.0, 1.0) } else { (0.0, 1.0) };
        let val = self.num(
            "tl.value",
            self.set_value as f64,
            PLAIN.w(54.0).range(vmin, vmax),
            |e, x, _| {
                e.set_value = x as f32;
                e.set_selection_value(x as f32);
            },
            cx,
        );
        let sep = || div().w(px(1.0)).h(px(16.0)).mx(px(theme::SP1)).bg(c(theme::HAIRLINE));
        let transport = div()
            .flex()
            .items_center()
            .gap(px(2.0))
            .child(
                icon_square("tl-start", "icons/tostart.svg", false)
                    .tooltip(tip("To the start", None))
                    .on_click(cx.listener(|e, _, _, cx| {
                        e.pause();
                        e.set_cursor(0);
                        cx.notify();
                    })),
            )
            .child(
                icon_square("tl-back", "icons/stepback.svg", false)
                    .tooltip(tip("Back one tick (\u{2190}, \u{21e7}: ten)", None))
                    .on_click(cx.listener(|e, _, _, cx| {
                        e.step(-1);
                        cx.notify();
                    })),
            )
            .child(
                icon_square("tl-play", if playing { "icons/pause.svg" } else { "icons/play.svg" }, true)
                    .tooltip(tip("Play / pause (Space)", None))
                    .on_click(cx.listener(|e, _, _, cx| {
                        e.toggle_play();
                        cx.notify();
                    })),
            )
            .child(
                icon_square("tl-fwd", "icons/stepfwd.svg", false)
                    .tooltip(tip("Forward one tick (\u{2192}, \u{21e7}: ten)", None))
                    .on_click(cx.listener(|e, _, _, cx| {
                        e.step(1);
                        cx.notify();
                    })),
            );
        let time = div()
            .flex()
            .items_center()
            .gap(px(theme::SP2))
            .child(
                div()
                    .id("tl-time")
                    .child(tick_f)
                    .tooltip(tip("Playhead", Some("Race time in seconds; type one to jump there."))),
            )
            .child(
                mono(format!("tick {}", self.cursor), theme::FS_SMALL)
                    .text_color(c(theme::FAINT))
                    .whitespace_nowrap(),
            );
        let selection = sel.map(|r| {
            div()
                .flex()
                .items_center()
                .gap(px(2.0))
                .pl(px(theme::SP2))
                .pr(px(2.0))
                .h(px(30.0))
                .rounded(px(theme::R_CTL + 1.0))
                .bg(c(theme::SELECT))
                .child(mono(format!("{:.2} s", r.len() as f32 / 100.0), theme::FS_SMALL).mr(px(theme::SP1)).whitespace_nowrap())
                .child(chan)
                .child(val)
                .child(icon_square("tl-set", "icons/check.svg", false).tooltip(tip("Set that input over the selection (Enter)", None)).on_click(cx.listener(|e, _, _, cx| {
                    let v = e.set_value;
                    e.set_selection_value(v);
                    cx.notify();
                })))
                .child(icon_square("tl-clear", "icons/clear.svg", false).tooltip(tip("Release every input in the selection (X)", Some("\u{2325}\u{2190} \u{2325}\u{2192} move the selected inputs a tick earlier or later; \u{2318}C \u{2318}V copy and paste at the playhead."))).on_click(cx.listener(|e, _, _, cx| {
                    e.clear_selection_inputs();
                    cx.notify();
                })))
                .child(icon_square("tl-lock", if locked_sel { "icons/unlock.svg" } else { "icons/lock.svg" }, false).tooltip(tip(if locked_sel { "Unlock (\u{2318}\u{21e7}L)" } else { "Lock (\u{2318}L)" }, Some("Locked ticks are hatched; painting and the search leave them as they are."))).on_click(cx.listener(move |e, _, _, cx| {
                    e.lock_selection(!locked_sel);
                    cx.notify();
                })))
                .child(btn_icon("tl-win", "icons/sparkle.svg", "Search here", Btn::Quiet).px(px(theme::SP2)).tooltip(tip("Search from the start of the selection (\u{2318}W)", None)).on_click(cx.listener(|e, _, _, cx| {
                    if let Some(r) = e.tick_sel.clone() {
                        e.spec.from = r.start;
                    }
                    cx.notify();
                })))
        });
        let tb = div()
            .h(px(38.0))
            .flex_none()
            .px(px(theme::SP3))
            .flex()
            .items_center()
            .gap(px(theme::SP2))
            .border_b_1()
            .border_color(c(theme::HAIRLINE))
            .child(transport)
            .child(time)
            .child(sp)
            .children(selection)
            .child(div().flex_1())
            .child(chip_icon("tl-paint", self.paint_tool, "icons/brush.svg", "Paint").tooltip(tip("Paint inputs (V)", Some("Drag in Steer to draw it (\u{21e7}: quarter steps), in Gas or Brake to switch them. \u{2325}-drag paints without the tool. Locked ticks are skipped."))).on_click(cx.listener(|e, _, _, cx| {
                e.paint_tool = !e.paint_tool;
                cx.notify();
            })))
            .child(chip_icon("tl-rec", self.transport.armed(), "icons/record.svg", "Record").tooltip(tip("Record (R)", Some("Space plays and writes the held keys (arrows or WASD, \u{21e7} half steer) as playback passes each tick."))).on_click(cx.listener(|e, _, _, cx| {
                e.toggle_record_mode();
                cx.notify();
            })))
            .child(btn_icon("tl-newline", "icons/branch.svg", "New line", Btn::Quiet).px(px(theme::SP2)).tooltip(tip("Start a different line at the playhead", Some("Keeps the current run under Runs, releases every input after the playhead and starts the search range there. On released inputs the search builds a line from scratch instead of editing the old one."))).on_click(cx.listener(|e, _, _, cx| {
                e.new_line_from_here();
                cx.notify();
            })))
            .child(sep())
            .child(div().id("tl-len").child(len_f).tooltip(tip("Run length", Some("Ticks after the last input are released; the search extends the run when it needs to."))))
            .child(icon_square("tl-fit", "icons/fit.svg", false).tooltip(tip("Fit the selection, or the run (\\)", Some("= and - zoom about the playhead; drag the overview's box or its ends to pan and zoom."))).on_click(cx.listener(|e, _, _, cx| {
                e.fit_timeline();
                cx.notify();
            })));
        div().size_full().flex().flex_col().child(tb).child(div().flex_1().min_h_0().child(lanes_el))
    }
}

fn cursor_at(p: &Paint, b: Bounds<Pixels>, m: Point<Pixels>, alt: bool) -> CursorStyle {
    let (lx, ly) = (f32::from(m.x) - f32::from(b.origin.x), f32::from(m.y) - f32::from(b.origin.y));
    let ls = lanes(f32::from(b.size.height), p.extra, p.split);
    if ls.iter().find(|l| l.0 == Lane::Steer).is_some_and(|(_, y0, _)| (ly - (y0 - GAP * 0.5)).abs() <= 3.0) {
        return CursorStyle::ResizeUpDown;
    }
    let Some(&(lane, y0, _)) = ls.iter().find(|(_, y0, h)| *h > 0.0 && ly >= *y0 && ly < y0 + h + GAP) else {
        return CursorStyle::Arrow;
    };
    if lx < GUTTER {
        return CursorStyle::Arrow;
    }
    let w = (f32::from(b.size.width) - GUTTER - 8.0).max(200.0);
    let x_of = |k: f64| GUTTER + ((k - p.start) * p.ppt) as f32;
    let k = p.start + (lx - GUTTER) as f64 / p.ppt.max(1e-6);
    match lane {
        Lane::Ruler if ly >= y0 + STRIP_Y - 2.0 => {
            if (lx - x_of(p.window.start as f64)).abs() < NEAR {
                CursorStyle::ResizeLeftRight
            } else if (p.window.start as f64..p.window.end as f64).contains(&k) {
                CursorStyle::OpenHand
            } else {
                CursorStyle::Arrow
            }
        }
        Lane::Overview => {
            let (k0, k1) = p.overview;
            let ox = |t: f64| GUTTER + ((t - k0) / (k1 - k0)) as f32 * w;
            let (a, e) = (ox(p.start), ox(p.start + w as f64 / p.ppt.max(1e-6)));
            if (lx - a).abs() < NEAR || (lx - e).abs() < NEAR {
                CursorStyle::ResizeLeftRight
            } else if lx > a && lx < e {
                CursorStyle::OpenHand
            } else {
                CursorStyle::PointingHand
            }
        }
        Lane::Steer | Lane::Gas | Lane::Brake if p.paint_tool || alt => CursorStyle::Crosshair,
        _ => CursorStyle::Arrow,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tick_centers_hit_the_same_tick_at_every_zoom() {
        for ppt in [0.02, 0.24, 1.0, 2.75, 40.0] {
            let tl = TlView { start: 154.25, ppt, ..Default::default() };
            for k in [155, 455, 1355, 6000] {
                assert_eq!(tl.tick_at(tl.tick_x(k)), k);
            }
        }
    }
}
