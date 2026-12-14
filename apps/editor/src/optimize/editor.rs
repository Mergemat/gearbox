use crate::app::{Editor, LogLevel, RunRef, Sel};
use crate::background::Key;
use crate::doc::{self, Goal, GoalKind, Id, Origin, Reach, Run};
use crate::engine::frame::Frame;
use crate::optimize;
use gearbox_run::Run as InputFile;
use glam::Vec3;
use gpui::Context;
use std::sync::Arc;
use std::time::Instant;

#[derive(Default)]
pub enum SearchJob {
    #[default]
    Search,
    To(String),
    Route(String),
    TryHere,
    Reach(String),
    Join(String),
    Continue(String),
}

impl std::fmt::Display for SearchJob {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Search => f.write_str("Search"),
            Self::To(name) => write!(f, "Search to {name}"),
            Self::Route(title) => write!(f, "Route {title}"),
            Self::TryHere => f.write_str("Try from here"),
            Self::Reach(name) => write!(f, "Reach {name}"),
            Self::Join(name) => write!(f, "Join {name}"),
            Self::Continue(name) => write!(f, "Going on to {name}"),
        }
    }
}

#[derive(Clone, Debug)]
pub struct Splice {
    pub goal: String,
    pub old_tick: usize,
    pub new_tick: usize,
}

const SEARCH_SETTLE: std::time::Duration = std::time::Duration::from_millis(60);

impl Editor {
    pub(crate) fn savestate_at(
        &self,
        tick: usize,
        start: Option<&(usize, gearbox_search::pose::Placement)>,
    ) -> anyhow::Result<Arc<gearbox_engine::Savestate>> {
        let origin = self.origin.as_ref().ok_or_else(|| anyhow::anyhow!("nothing open"))?;
        self.search.cache.reach(origin, &self.doc.inputs, tick, self.race_ms0, start)
    }

    pub(crate) fn poll_search(&mut self) -> (bool, bool) {
        let (progressed, newest, running, best) = {
            let l = self.search.live.lock().unwrap();
            let progressed = l.tries_gen != self.tries_gen;
            if progressed {
                self.tries = Arc::new(l.tries.iter().cloned().collect());
                self.tries_gen = l.tries_gen;
                self.dirty = true;
            }
            (progressed, l.candidates.last().map(|c| c.id), l.running(), l.improved_candidate())
        };
        let mut changed = self.search_running != running;
        if self.search_running
            && !running
            && self.spec.go_on
            && let Some(id) = best
        {
            self.go_on(id);
        }
        self.search_running = running;
        if self.go_on_pending && self.sim.done() {
            changed = true;
            self.go_on_pending = false;
            let next = self.aim_at_next_checkpoint();
            if next {
                self.start_search();
            } else {
                self.info("search", "went on as far as the run goes");
            }
        }
        if let Some(id) = newest
            && id > self.search_seen
        {
            changed = true;
            self.search_seen = id;
            let _ = self.ref_frames(RunRef::Candidate(id));
            if self.preview.is_none() || self.auto_preview {
                self.preview = Some(id);
                self.auto_preview = true;
                self.dirty = true;
            }
        }

        (changed, progressed)
    }
    pub fn go_on(&mut self, id: u64) {
        self.accept(id);
        self.go_on_pending = true;
    }

    /// Adds the next checkpoint the run crosses after the last aimed goal; false when there's none.
    fn aim_at_next_checkpoint(&mut self) -> bool {
        let (reach, _) = self.search_ctx_parts();
        let ids: Vec<Id> = self.spec.ordered_goals(&self.doc.goals).iter().map(|g| g.id).collect();
        let last = ids.last().and_then(|id| self.doc.goals.iter().position(|g| g.id == *id));
        let Some(k) = last.and_then(|i| reach.get(i).copied().flatten()) else { return false };
        let f = &self.sim.frames;
        let Some(had) = f.get(k).map(|f| f.waypoints) else { return false };
        let Some((w, _)) = (k + 1..f.len()).find(|&j| f[j].waypoints > had).and_then(|j| f[j].last_crossing)
        else {
            return false;
        };
        let existing =
            self.doc.goals.iter().find(|g| matches!(&g.kind, GoalKind::Gate(x) if x.has(w))).map(|g| g.id);
        let Some(id) = existing.or_else(|| self.gate_goal(w).map(|gg| self.add_goal(GoalKind::Gate(gg))))
        else {
            return false;
        };
        self.spec.goals = ids;
        if !self.spec.goals.contains(&id) {
            self.spec.goals.push(id);
        }
        self.job = SearchJob::Continue(self.gate_name(w));
        true
    }

    pub fn search_ctx_parts(&self) -> (Vec<Option<usize>>, Vec<u16>) {
        (
            self.aimed_reach(&self.sim.frames).iter().map(|r| r.tick).collect(),
            self.sim.frames.iter().map(|f| f.waypoints).collect(),
        )
    }

    pub fn aimed_goals(&self) -> Vec<Goal> {
        use crate::optimize::ObjKind;
        match self.spec.kind {
            ObjKind::ReachGoals => self.spec.ordered_goals(&self.doc.goals).into_iter().cloned().collect(),
            _ => Vec::new(),
        }
    }

    pub fn aimed_reach(&self, frames: &[Frame]) -> Vec<Reach> {
        let aimed = self.aimed_goals();
        let r = doc::evaluate(&aimed, frames);
        self.doc
            .goals
            .iter()
            .map(|g| aimed.iter().position(|a| a.id == g.id).map(|i| r[i]).unwrap_or_default())
            .collect()
    }

    pub fn speed_worth(&self, id: Id, next: Option<Id>) -> f32 {
        let at = |id: Id| {
            self.doc
                .goals
                .iter()
                .position(|g| g.id == id)
                .and_then(|i| self.reach.get(i))
                .and_then(|r| r.tick)
        };
        let Some(k) = at(id) else { return 0.0 };
        let Some(f) = self.sim.frames.get(k) else { return 0.0 };
        let v = f.speed().max(10.0);
        let end = next
            .and_then(at)
            .or_else(|| self.sim.frames.iter().position(|f| f.finish.is_some()))
            .filter(|e| *e > k);
        let d = end.map_or(100.0, |e| {
            self.sim.frames[k..=e.min(self.sim.frames.len() - 1)]
                .windows(2)
                .map(|w| Vec3::from(w[0].position()).distance(Vec3::from(w[1].position())))
                .sum::<f32>()
        });
        (1000.0 * d / (3.6 * v * v)).clamp(0.1, 100.0)
    }

    pub fn start_search(&mut self) {
        if !self.document_open() {
            return;
        }
        let k0 = self.race_start_tick();
        self.spec.from = self.spec.from.max(k0);
        let Some(origin) = self.origin.clone() else { return self.error("search", "nothing open") };
        let (reach, wps) = self.search_ctx_parts();
        let goals = self.doc.goals.clone();
        let w = |k: usize| wps.get(k.min(wps.len().saturating_sub(1))).copied().unwrap_or(0) as usize;
        let (exit, worth) = self.search_exit(&reach);
        let ctx = optimize::Ctx {
            goals: &goals,
            race_ms0: self.race_ms0,
            reach: &reach,
            waypoints_at: &w,
            exit,
            worth,
        };
        let sentence = self.spec.sentence(&ctx);
        let (target, until_ms) = match self.spec.objective(&ctx) {
            Ok(o) => o,
            Err(e) => {
                self.field_errors.insert("search".into(), format!("{e:#}"));
                return self.error("search", format!("{e:#}"));
            }
        };
        let until = ((until_ms - self.race_ms0) / 10) as usize;
        self.field_errors.remove("search");
        if until > self.doc.len {
            self.edit("extend run for the search", None, |d| d.set_len(until + 100));
        }
        let inputs = self.doc.inputs.covering(self.race_ms0, until_ms);
        let start_line = match self.spec.start_from {
            optimize::StartFrom::Run => None,
            optimize::StartFrom::Line(id) => match self.doc.guide(id) {
                Some(g) => Some(g.points.clone()),
                None => return self.error("search", "the line to start from is gone: pick another"),
            },
            optimize::StartFrom::Ghost => match self.ghosts.first() {
                Some(g) => Some(g.track.samples.iter().map(|s| s.position).fold(
                    Vec::new(),
                    |mut v: Vec<[f32; 3]>, p| {
                        if v.last().is_none_or(|q| Vec3::from(*q).distance(Vec3::from(p)) >= 10.0) {
                            v.push(p);
                        }
                        v
                    },
                )),
                None => {
                    return self.error("search", "no ghost to start from: add one (+ Replay under Ghosts)");
                }
            },
        };
        let mut origin_tick = self.spec.from;
        if matches!(target, gearbox_search::target::Target::Route(_)) {
            for &k in reach.iter().flatten() {
                if k <= self.spec.from {
                    origin_tick = origin_tick.min(k.saturating_sub(1));
                }
            }
        }
        if let Some(s) = &self.doc.start {
            origin_tick = origin_tick.max(s.tick);
        }
        let req = optimize::Request {
            origin,
            inputs,
            race_ms0: self.race_ms0,
            spec: self.spec.clone(),
            target,
            until_ms,
            locks: self.doc.locks.clone(),
            start: self.doc.start.as_ref().map(|s| (s.tick, s.placement())),
            origin_tick,
            start_line,
            world: self.world.clone().map(|w| {
                let pts = self
                    .sim
                    .frames
                    .iter()
                    .map(|f| f.position())
                    .chain(self.doc.goals.iter().map(|g| g.pos().into()));
                let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
                for p in pts {
                    for a in 0..3 {
                        lo[a] = lo[a].min(p[a]);
                        hi[a] = hi[a].max(p[a]);
                    }
                }
                (w, lo.map(|v| v - 150.0), hi.map(|v| v + 150.0))
            }),
        };
        self.info("search", format!("{sentence} \u{00b7} from tick {origin_tick}"));
        let w = self.waker.clone();
        if self.auto_preview {
            self.preview = None;
        }
        self.layout.right_tab = 1;
        self.tries = Arc::default();
        self.tries_gen = 0;
        self.search_running = true;
        self.search.start(req, Arc::new(move || w.wake()));
        self.checks.clear();
        self.search_key = self.aim_key();
        self.search_stale = None;
    }

    /// The checkpoint the run crosses after the last aimed goal (what Judge the exit ranks by), and what a
    /// km/h at that goal is worth.
    pub fn search_exit(
        &self,
        reach: &[Option<usize>],
    ) -> (Option<(String, gearbox_search::goal::Goal)>, Vec<(Id, f64)>) {
        let ids: Vec<Id> = self.spec.ordered_goals(&self.doc.goals).iter().map(|g| g.id).collect();
        let worth = ids
            .iter()
            .enumerate()
            .map(|(i, &id)| (id, f64::from(self.speed_worth(id, ids.get(i + 1).copied()))))
            .collect();
        let last = ids.last().copied();
        let tick = last
            .and_then(|id| self.doc.goals.iter().position(|g| g.id == id))
            .and_then(|i| reach.get(i).copied().flatten());
        let f = &self.sim.frames;
        let exit_at = |w: u32, ordinal: usize| {
            let g = self.gate_goal(w)?;
            let gate = gearbox_search::gate::Gate { waypoint: g.waypoint, kind: g.kind, boxes: g.boxes };
            Some((self.gate_name(w), gearbox_search::goal::Goal::Gate { ordinal, gate, also: g.also }))
        };
        let crossed_next = |k: usize| {
            let had = f.get(k)?.waypoints;
            let j = (k + 1..f.len()).find(|&j| f[j].waypoints > had)?;
            exit_at(f[j].last_crossing?.0, f[j].waypoints as usize)
        };
        // A run that wrecks after the last goal crosses nothing more, and that's when judging the exit matters
        // most: then the exit is the nearest checkpoint ahead it hasn't crossed, or the finish once none is left.
        let nearest_ahead = |k: usize| {
            let at = f.get(k)?;
            let crossed: std::collections::HashSet<u32> =
                f[..=k].iter().filter_map(|x| x.last_crossing.map(|c| c.0)).collect();
            let open: Vec<&crate::background::GateInfo> =
                self.gates.iter().filter(|g| !crossed.contains(&g.gate.waypoint)).collect();
            let cps: Vec<_> = open.iter().copied().filter(|g| g.gate.kind != 1).collect();
            let left = if cps.is_empty() { open } else { cps };
            let (p, v) = (Vec3::from(at.position()), Vec3::from(at.velocity()));
            let centre = |g: &crate::background::GateInfo| {
                g.gate.boxes.first().map_or(Vec3::ZERO, |b| (Vec3::from(b.min) + Vec3::from(b.max)) * 0.5)
            };
            let near = |a: &&&crate::background::GateInfo, b: &&&crate::background::GateInfo| {
                centre(a).distance(p).total_cmp(&centre(b).distance(p))
            };
            let ahead = left.iter().filter(|g| (centre(g) - p).dot(v) > 0.0).min_by(near);
            let g = ahead.or_else(|| left.iter().min_by(near))?;
            exit_at(g.gate.waypoint, at.waypoints as usize + 1)
        };
        let exit = tick.and_then(|k| crossed_next(k).or_else(|| nearest_ahead(k)));
        (exit, worth)
    }

    pub fn aim_key(&self) -> String {
        let mut s = self.spec.clone();
        (s.auto, s.by_time, s.seconds, s.attempts, s.go_on, s.threads) = (true, true, 0.0, 0, false, 0);
        let goals = self.aimed_goals().into_iter().map(|g| (g.id, g.kind, g.when)).collect::<Vec<_>>();
        let locks = if s.honour_locks { self.doc.locks.clone() } else { Vec::new() };
        serde_json::to_string(&(s, goals, &self.doc.start, locks)).unwrap_or_default()
    }

    pub fn follow_search(&mut self, cx: &mut Context<Self>) {
        if !self.search.running() || self.search.cancel.load(std::sync::atomic::Ordering::Relaxed) {
            self.search_stale = None;
            return;
        }
        let key = self.aim_key();
        if key == self.search_key {
            self.search_stale = None;
            return;
        }
        match &self.search_stale {
            Some((k, at)) if *k == key && self.drag.is_none() && at.elapsed() >= SEARCH_SETTLE => {
                self.info("search", "aim changed: searching again");
                self.search.stop();
                self.start_search();
                return;
            }
            Some((k, _)) if *k == key => {}
            _ => self.search_stale = Some((key, Instant::now())),
        }
        if !self.follow_timer {
            self.follow_timer = true;
            let delay = self.search_stale.as_ref().map_or(SEARCH_SETTLE, |(_, at)| {
                if self.drag.is_some() { SEARCH_SETTLE } else { SEARCH_SETTLE.saturating_sub(at.elapsed()) }
            });
            cx.spawn(async move |this, cx| {
                cx.background_executor().timer(delay).await;
                let _ = this.update(cx, |e, cx| {
                    e.follow_timer = false;
                    e.follow_search(cx);
                    cx.notify();
                });
            })
            .detach();
        }
    }

    pub(crate) fn candidate_simulated(&mut self, id: u64, frames: &[Frame], micros: u64) {
        let cand = self.search.live.lock().unwrap().candidates.iter().find(|c| c.id == id).cloned();
        let Some(c) = cand else { return };
        let goals = self.aimed_reach(frames);
        let mut msg =
            format!("editor re-simulation: {} ticks in {:.0} ms", frames.len(), micros as f32 / 1000.0);
        if let Some(times) = c.score.times()
            && self.spec.kind.goals()
        {
            let ids = self.spec.ordered_goals(&self.doc.goals).iter().map(|g| g.id).collect::<Vec<_>>();
            let ours: Vec<Option<i32>> = ids
                .iter()
                .filter_map(|id| self.doc.goals.iter().position(|g| g.id == *id))
                .map(|i| goals.get(i).and_then(|r| r.ms))
                .collect();
            let agree = times
                .iter()
                .enumerate()
                .all(|(i, t)| ours.get(i).copied().flatten().is_some_and(|o| (o - t).abs() <= 10));
            msg += if agree {
                " \u{00b7} goal times agree"
            } else {
                " \u{00b7} goal times DIFFER (see console)"
            };
            if !agree {
                self.log(
                    LogLevel::Warn,
                    "search",
                    format!("candidate #{id}: search times {times:?}, editor {ours:?}"),
                );
            }
        }
        self.checks.insert(id, msg);
    }

    pub fn accept(&mut self, id: u64) {
        let c = self.search.live.lock().unwrap().candidates.iter().find(|c| c.id == id).cloned();
        let Some(c) = c else { return };
        let label = format!("accept candidate #{id}");
        let (inputs, splice) = self.spliced(id).map_or(((*c.inputs).clone(), None), |(i, s)| (i, Some(s)));
        self.replace_run(
            &label,
            inputs,
            Origin::Search(format!("#{id} {}", self.search.live.lock().unwrap().metric(&c.score).text)),
        );
        if let Some(st) = c.start.clone() {
            self.edit("the car it found", Some("start"), |d| d.start = Some(st));
        }
        if let Some(s) = &splice {
            let shift = 10 * (s.new_tick as i32 - s.old_tick as i32);
            self.info(
                "search",
                format!(
                    "kept your route after {}: your inputs from there run {} s {}",
                    s.goal,
                    crate::fmt::fmt_ms(shift.abs()),
                    if shift <= 0 { "earlier" } else { "later" }
                ),
            );
        }
        if let Some(fr) = self.runs_frames.get(&Key::Candidate(id)) {
            self.accept_check =
                Some((id, fr.clone(), splice.as_ref().map_or(usize::MAX, |s| s.new_tick + 1)));
        }
        self.preview = None;
        self.sel = Sel::Current;
        self.info("search", format!("accepted candidate #{id}"));
    }

    pub fn spliced(&self, id: u64) -> Option<(InputFile, Splice)> {
        let c = self.search.live.lock().unwrap().candidates.iter().find(|c| c.id == id).cloned()?;
        let frames = self.runs_frames.get(&Key::Candidate(id))?;
        let (new, old) = (self.aimed_reach(frames), self.aimed_reach(&self.sim.frames));
        let aimed = self.aimed_goals();
        let at = |g: &Goal| self.doc.goals.iter().position(|x| x.id == g.id);
        let judged = aimed.iter().rev().find(|g| at(g).and_then(|i| new.get(i)?.tick).is_some())?;
        let i = at(judged)?;
        let (goal, new_tick, old_tick) = (judged.name.clone(), new.get(i)?.tick?, old.get(i)?.tick?);
        let out = doc::splice(&c.inputs, &self.doc.inputs, self.race_ms0, new_tick, old_tick)?;
        Some((out, Splice { goal, old_tick, new_tick }))
    }

    pub fn keep_candidate(&mut self, id: u64) {
        let c = self.search.live.lock().unwrap().candidates.iter().find(|c| c.id == id).cloned();
        let Some(c) = c else { return };
        let len = self.doc.len;
        let start = c.start.clone().or_else(|| self.doc.start.clone());
        let inputs = self.spliced(id).map_or(c.inputs.clone(), |(i, _)| Arc::new(i));
        let text = self.search.live.lock().unwrap().metric(&c.score).text;
        let mut rid = 0;
        self.edit("keep candidate", None, |d| {
            rid = d.id();
            d.runs.push(Run {
                id: rid,
                name: format!("Candidate #{id}"),
                inputs,
                len,
                start,
                origin: Origin::Search(text),
                at: doc::clock(),
            });
        });
        if let Some(f) = self.runs_frames.get(&Key::Candidate(id)).cloned() {
            self.runs_frames.insert(Key::Run(rid), f);
        }
        self.info("search", format!("kept candidate #{id} as an alternative run"));
    }

    pub fn discard_candidate(&mut self, id: u64) {
        self.search.live.lock().unwrap().candidates.retain(|c| c.id != id);
        if self.preview == Some(id) {
            self.preview = None;
        }
        if self.sel == Sel::Candidate(id) {
            self.sel = Sel::None;
        }
        self.dirty = true;
    }

    pub(crate) fn check_accept(&mut self) {
        let Some((id, cand, upto)) = &self.accept_check else { return };
        if !self.sim.done() {
            return;
        }
        let n = cand.len().min(self.sim.frames.len()).min(*upto);
        let differs =
            (0..n).find(|&k| cand[k].body.map(f32::to_bits) != self.sim.frames[k].body.map(f32::to_bits));
        let same = differs.is_none();
        let msg = match differs {
            None => format!("session re-simulation identical to the preview: {n} ticks, every body bit"),
            Some(k) => {
                format!("session re-simulation DIFFERS from the preview from tick {k} (of {n} compared)")
            }
        };
        let id = *id;
        if same {
            self.info("search", format!("candidate #{id}: {msg}"));
        } else {
            self.error("search", format!("candidate #{id}: {msg}"));
        }
        let prev = self.checks.get(&id).cloned().unwrap_or_default();
        self.checks.insert(id, format!("{prev} \u{00b7} {msg}"));
        self.accept_check = None;
    }
}
