use super::{Editor, LogLevel, off_thread};
use crate::background::{self, Aux};
use crate::doc::{Doc, Origin, Undo};
use crate::engine::session::InputSel;
use crate::picker::Picker;
use crate::project::manager::Opening;
use glam::Vec3;
use gpui::Context;
use std::path::Path;
use std::sync::Arc;

impl Editor {
    pub fn document_open(&self) -> bool {
        self.map.is_some() && self.sim.stem.is_some() && self.open_error.is_none()
    }

    fn reset_interaction(&mut self) {
        self.pause();
        self.transport = Default::default();
        self.drag = None;
        self.sel = super::Sel::None;
        self.multi.clear();
        self.sel_anchor = None;
        self.tick_sel = None;
        self.tl_paint = None;
        self.tool = super::Tool::Select;
        self.drawing = None;
        self.car_preview = None;
        self.fly_keys = [false; 6];
        self.hover_handle = None;
        self.hover_velocity = false;
        self.hover_hit = None;
        self.hover_gate = None;
        self.contacts = None;
        self.contacts_requested = None;
        self.last_undo_merge = None;
        self.editing = None;
        self.setters.clear();
        self.field_value.clear();
        self.field_order.clear();
        self.field_errors.clear();
        self.popup = None;
        self.palette = None;
        self.cheatsheet = false;
        self.auto_preview = false;
    }

    pub fn open_map(&mut self, map: &Path, inputs: InputSel, opening: Opening, cx: &mut Context<Self>) {
        self.reset_interaction();
        self.stop_setups();
        self.setups = Default::default();
        self.trick_checks.clear();
        self.trick_spans.clear();
        self.effect_spans.clear();
        self.checks.clear();
        self.reach.clear();
        self.ref_times.clear();
        let same_map = self.map.as_deref() == Some(map);
        self.map = Some(map.to_path_buf());
        self.loading = Some(format!(
            "Building {} from the map and packs \u{2026}",
            crate::catalog::map_stem(map).unwrap_or_default()
        ));
        self.open_error = None;
        if !matches!(opening, Opening::Replay { .. }) {
            self.cursor = 0;
            self.undo = Undo::default();
            self.ghosts.clear();
            self.compare = (super::RunRef::Current, super::RunRef::Previous);
            self.reference = super::RunRef::Previous;
        }
        self.sim.open(map.to_path_buf(), inputs, opening.len());
        self.opening = opening;
        self.aux = None;
        self.picker = None;
        self.origin = None;
        self.world = None;
        self.accept_check = None;
        self.search.stop();
        self.search = Default::default();
        self.job = Default::default();
        self.search_running = false;
        self.go_on_pending = false;
        self.search_seen = 0;
        self.tries = Arc::default();
        self.tries_gen = 0;
        if !same_map {
            self.world_ready = false;
            self.framed = false;
            self.gates.clear();
            self.gate_names.clear();
            self.gate_names_gen = None;
            self.gate_names_final = false;
            self.load_visuals(map, cx);
        }
        self.runs_frames.clear();
        self.runs_pending.clear();
        self.preview = None;
        self.info("io", format!("opening {}", map.display()));
        cx.notify();
    }

    fn load_visuals(&mut self, map: &Path, cx: &mut Context<Self>) {
        self.visual_state = Some("Loading textured models \u{2026}".into());
        self.scene.borrow_mut().visual = None;
        let bc = self.scene.borrow().renderer.gpu.bc;
        let (vpacks, vmap) = (self.game.packs.clone(), map.to_path_buf());
        let task = off_thread(move || (crate::visual::load(&vpacks, &vmap, bc), vmap));
        let scene = self.scene.clone();
        cx.spawn(async move |this, cx| {
            let Ok((r, map)) = task.await else { return };
            let _ = this.update(cx, |app, cx| {
                if app.map.as_ref() != Some(&map) {
                    return;
                }
                match r {
                    Ok(v) => {
                        app.camera.cam1 = v.cam1;
                        let g = crate::scene::VisualGpu::upload(&mut scene.borrow_mut().renderer, &v);
                        scene.borrow_mut().visual = Some(g);
                        app.visual_state = None;
                        app.info("view", v.report.clone());
                    }
                    Err(e) => {
                        app.visual_state = Some(format!("Realistic view unavailable: {e:#}"));
                        app.show.physics = true;
                        app.log(LogLevel::Warn, "view", format!("realistic view unavailable: {e:#}"));
                    }
                }
                app.dirty = true;
                cx.notify();
            });
        })
        .detach();
    }

    pub(super) fn opened(&mut self, o: crate::engine::session::Opened, cx: &mut Context<Self>) {
        self.race_ms0 = o.race_ms0;
        let opening = std::mem::take(&mut self.opening);
        let save = opening.needs_save();
        let shift = match &opening {
            Opening::Replay { prior_ms, .. } => (prior_ms - o.race_ms0) / 10,
            _ => 0,
        };
        match opening {
            Opening::Project { doc: mut d, .. } | Opening::Replay { doc: mut d, .. } => {
                if shift != 0 {
                    let mv = |k: usize| (k as i64 + shift as i64).max(0) as usize;
                    if let Some(s) = &mut d.start {
                        s.tick = mv(s.tick);
                    }
                    d.locks =
                        d.locks.iter().map(|r| mv(r.start)..mv(r.end)).filter(|r| !r.is_empty()).collect();
                    self.spec.from = mv(self.spec.from);
                }
                d.inputs = Arc::new(o.inputs);
                d.set_len(o.len);
                self.doc = d;
                self.merge_finish_goals();
            }
            Opening::Map | Opening::NewProject => {
                let origin = o.inputs_label.map_or(Origin::Blank, Origin::Inputs);
                self.doc = Doc::new(o.inputs, o.len, origin);
                self.spec.from = self.race_start_tick();
                if matches!(opening, Opening::Map) {
                    self.mark_saved(self.project_name.clone(), self.doc.clone(), Default::default());
                }
            }
        }
        if let Some(e) = &o.world_error {
            self.error("world", format!("collision world: {e}"));
        }
        let w = self.waker.clone();
        self.picker = Some(Picker::spawn(o.origin.clone(), Arc::new(move || w.wake())));
        let w = self.waker.clone();
        let aux = Aux::spawn(o.origin.clone(), Arc::new(move || w.wake()));
        aux.send(background::Job::Gates);
        self.aux = Some(aux);
        self.origin = Some(Arc::new(o.origin));
        if let Some(s) = &self.doc.start {
            self.sim.set_start(Some((s.tick, s.placement())));
        }
        self.world_tris = o.world.tris.len();
        self.world = Some(o.world);
        self.rebuild_world_mesh(cx);
        self.info(
            "sim",
            format!(
                "opened {} \u{00b7} race time at tick 0: {} ms \u{00b7} {} ticks",
                o.stem, self.race_ms0, o.len
            ),
        );
        if save {
            self.save_project();
        }
    }

    pub fn rebuild_world_mesh(&mut self, cx: &mut Context<Self>) {
        let Some(world) = self.world.clone() else { return };
        self.loading.get_or_insert_with(|| "Meshing the collision world \u{2026}".into());
        let current = Arc::downgrade(&world);
        let hidden = self.show.hidden_families.clone();
        let scene = self.scene.clone();
        let task = off_thread(move || {
            let mesh = crate::scene::build_world(&world, &hidden);
            (mesh, Vec3::from(world.min), Vec3::from(world.max), hidden)
        });
        cx.spawn(async move |this, cx| {
            let Ok((mesh, min, max, hidden)) = task.await else { return };
            let _ = this.update(cx, |app, cx| {
                if app.world.as_ref().is_none_or(|w| !current.ptr_eq(&Arc::downgrade(w)))
                    || app.show.hidden_families != hidden
                {
                    return;
                }
                scene.borrow_mut().set_world(&mesh, min, max);
                app.world_ready = true;
                app.loading = None;
                if !app.framed {
                    app.camera.frame(min, max);
                    app.camera.snap_to(app.camera.goal);
                }
                app.frame_run_once();
                app.dirty = true;
                cx.notify();
            });
        })
        .detach();
    }
}
