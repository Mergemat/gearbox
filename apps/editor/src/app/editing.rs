use super::{Editor, RunRef, Sel};
use crate::doc::{self, Doc, GoalKind, Id, Origin, Run, StartState};
use gearbox_engine::Controls;
use gearbox_run::Run as InputFile;
use glam::Vec3;
use std::sync::Arc;
use std::time::Instant;

impl Editor {
    pub fn edit(&mut self, label: &str, merge: Option<&str>, f: impl FnOnce(&mut Doc)) {
        if !self.document_open() {
            return;
        }
        let before = self.doc.clone();
        f(&mut self.doc);
        if self.doc == before {
            return;
        }
        let merged = match (merge, &self.last_undo_merge) {
            (Some(k), Some((last, at))) => k == last && at.elapsed().as_secs_f32() < 1.0,
            _ => false,
        };
        if !merged {
            self.undo.push(label, before.clone());
        }
        self.last_undo_merge = merge.map(|k| (k.to_string(), Instant::now()));
        self.sync(&before);
    }

    fn sync(&mut self, before: &Doc) {
        let d = &self.doc;
        if d.start != before.start {
            self.sim.set_start(d.start.as_ref().map(|s| (s.tick, s.placement())));
        }
        if !Arc::ptr_eq(&d.inputs, &before.inputs) || d.len != before.len {
            let from = doc::first_difference(&before.inputs, &d.inputs, self.race_ms0)
                .unwrap_or(d.len.min(before.len));
            self.sim.simulate(
                d.inputs.clone(),
                from,
                d.len,
                self.transport.recording().then_some(self.cursor + 1),
            );
        }
        if d.goals != before.goals || d.guides != before.guides {
            self.reevaluate();
        }
        self.dirty = true;
    }

    pub fn undo(&mut self) {
        if !self.document_open() {
            return;
        }
        if let Some((label, prev)) = self.undo.undo.pop() {
            let cur = std::mem::replace(&mut self.doc, prev);
            self.undo.redo.push((label.clone(), cur.clone()));
            self.last_undo_merge = None;
            self.sync(&cur);
            self.info("edit", format!("undo: {label}"));
        }
    }

    pub fn redo(&mut self) {
        if !self.document_open() {
            return;
        }
        if let Some((label, next)) = self.undo.redo.pop() {
            let cur = std::mem::replace(&mut self.doc, next);
            self.undo.undo.push((label.clone(), cur.clone()));
            self.last_undo_merge = None;
            self.sync(&cur);
            self.info("edit", format!("redo: {label}"));
        }
    }

    pub fn replace_run(&mut self, label: &str, inputs: InputFile, origin: Origin) {
        self.edit(label, None, |d| {
            d.remember(label);
            d.inputs = Arc::new(inputs);
            d.run_origin = origin;
        });
    }

    pub fn set_ticks(
        &mut self,
        label: &str,
        merge: Option<&str>,
        ticks: impl Iterator<Item = (usize, Controls)>,
    ) {
        let ms0 = self.race_ms0;
        self.edit(label, merge, |d| {
            let mut changes =
                ticks.filter(|(k, _)| *k < crate::engine::session::MAX_TICKS && !d.locked(*k)).peekable();
            if changes.peek().is_none() {
                return;
            }
            let mut f = (*d.inputs).clone();
            for (k, c) in changes {
                f.set(ms0 + 10 * k as i32, c);
            }
            d.inputs = Arc::new(f);
            d.run_origin = Origin::Edit;
        });
    }

    pub fn control(&self, k: usize) -> Controls {
        doc::control_at(&self.doc.inputs, self.race_ms0, k)
    }

    pub fn select(&mut self, s: Sel) {
        self.sel = s;
        self.multi.clear();
        self.sel_anchor = Some(s);
        self.dirty = true;
        if !matches!(s, Sel::Candidate(_) | Sel::None) {
            self.layout.right_tab = 0;
        }
        if let Sel::Candidate(id) = s {
            self.preview = Some(id);
            self.auto_preview = false;
            let _ = self.ref_frames(RunRef::Candidate(id));
        }
    }

    pub fn toggle(&mut self, s: Sel) {
        let mut set = std::mem::take(&mut self.multi);
        if set.is_empty() && matches!(self.sel, Sel::Goal(_) | Sel::Gate(_)) {
            set.push(self.sel);
        }
        if let Some(i) = set.iter().position(|x| *x == s) {
            set.remove(i);
        } else {
            set.push(s);
        }
        self.sel = set.last().copied().unwrap_or(Sel::None);
        if set.len() > 1 {
            self.multi = set;
        }
        self.sel_anchor = Some(s);
        self.dirty = true;
    }

    pub fn select_range(&mut self, s: Sel, order: &[Sel]) {
        let from = self.sel_anchor.and_then(|a| order.iter().position(|x| *x == a));
        let Some((a, b)) = from.zip(order.iter().position(|x| *x == s)) else { return self.select(s) };
        let anchor = self.sel_anchor;
        let range = order[a.min(b)..=a.max(b)].to_vec();
        self.select(s);
        self.sel_anchor = anchor;
        if range.len() > 1 {
            self.multi = range;
        }
    }

    pub fn selected(&self) -> Vec<Sel> {
        if !self.multi.is_empty() {
            return self.multi.clone();
        }
        if matches!(self.sel, Sel::Goal(_) | Sel::Gate(_)) { vec![self.sel] } else { Vec::new() }
    }

    pub fn delete_selected(&mut self) {
        if !self.document_open() {
            return;
        }
        match self.sel {
            Sel::Goal(_) => {
                let gone: Vec<Id> = self
                    .selected()
                    .into_iter()
                    .filter_map(|s| if let Sel::Goal(id) = s { Some(id) } else { None })
                    .collect();
                self.edit("delete goals", None, |d| d.goals.retain(|g| !gone.contains(&g.id)));
                self.select(Sel::None);
            }
            Sel::Start => {
                self.edit("remove start state", None, |d| d.start = None);
                self.sel = Sel::None;
            }
            Sel::Setup(id) => {
                self.edit("delete setup", None, |d| d.setups.retain(|s| s.id != id));
                self.sel = Sel::None;
            }
            Sel::Guide(id) => {
                self.edit("delete line", None, |d| d.guides.retain(|g| g.id != id));
                self.drawing = self.drawing.filter(|d| *d != id);
                self.sel = Sel::None;
            }
            Sel::Run(id) => {
                self.edit("delete run", None, |d| {
                    d.runs.retain(|r| r.id != id);
                    d.history.retain(|r| r.id != id);
                });
                self.sel = Sel::None;
            }
            Sel::Ghost(i) if i < self.ghosts.len() => {
                self.ghosts.remove(i);
                self.sel = Sel::None;
                self.dirty = true;
            }
            _ => {}
        }
    }

    pub fn duplicate_selected(&mut self) {
        if let Sel::Goal(id) = self.sel
            && let Some(g) = self.doc.goal(id).cloned()
        {
            let mut nid = 0;
            self.edit("duplicate goal", None, |d| {
                nid = d.id();
                let mut g2 = g.clone();
                g2.id = nid;
                g2.name = format!("{} copy", g.name);
                if let GoalKind::Point { pos, .. } | GoalKind::Box { pos, .. } = &mut g2.kind {
                    pos[0] += 2.0;
                }
                let at = d.goals.iter().position(|x| x.id == id).map_or(d.goals.len(), |i| i + 1);
                d.goals.insert(at, g2);
            });
            self.select(Sel::Goal(nid));
        }
    }

    pub fn place_start(&mut self, s: StartState) {
        let label = if self.doc.start.is_some() { "move start state" } else { "place start state" };
        self.edit(label, Some("start"), |d| d.start = Some(s));
        self.sel = Sel::Start;
    }

    pub fn start_from_cursor(&self) -> Option<StartState> {
        let f = self.sim.frames.get(self.cursor)?;
        Some(StartState {
            tick: self.cursor.max(self.race_start_tick()),
            pos: f.position(),
            ypr: doc::rot_ypr(doc::frame_rot(f)),
            velocity: f.velocity(),
            angular: f.angular_velocity().map(f32::to_degrees),
            reset_contacts: false,
        })
    }

    pub fn new_line_from_here(&mut self) {
        let k = self.cursor.max(self.start_tick().unwrap_or(0));
        let (len, start, inputs, name) =
            (self.doc.len, self.doc.start.clone(), self.doc.inputs.clone(), self.doc.run_name.clone());
        let at = crate::fmt::fmt_ms(self.race_ms0 + 10 * k as i32);
        let label = format!("{name} before {at} s");
        self.edit("keep the old line", None, |d| {
            let rid = d.id();
            d.runs.push(Run {
                id: rid,
                name: label,
                inputs,
                len,
                start,
                origin: Origin::Edit,
                at: doc::clock(),
            });
        });
        self.set_ticks("new line from here", None, (k..self.doc.len).map(|t| (t, Controls::default())));
        self.spec.from = k;
        self.info("edit", format!("new line from {at} s: inputs after it released; the old line is under Runs. Place a goal ahead to search."));
    }

    pub fn add_line_point(&mut self, p: Vec3) {
        let p: [f32; 3] = (p + Vec3::Y * 0.5).into();
        let mut id = self.drawing.unwrap_or(0);
        let n = self.doc.guides.len() + 1;
        self.edit("draw line", Some(&format!("line-{}", self.drawing.unwrap_or(0))), |d| {
            match d.guide_mut(id) {
                Some(g) => g.points.push(p),
                None => {
                    id = d.id();
                    d.guides.push(crate::doc::Guide { id, name: format!("Line {n}"), points: vec![p] });
                }
            }
        });
        self.drawing = Some(id);
        self.sel = Sel::Guide(id);
    }

    pub fn start_tick(&self) -> Option<usize> {
        self.doc.start.as_ref().map(|s| s.tick)
    }
}
