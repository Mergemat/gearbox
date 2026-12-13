use super::*;

impl Editor {
    pub(super) fn timeline_down(&mut self, e: &MouseDownEvent, cx: &mut Context<Self>) {
        let (x, y) = (f32::from(e.position.x), f32::from(e.position.y));
        let k = self.tl_tick_at(x).min(self.doc.len);
        let Some((lane, y0, h)) = self.tl_lane_at(y) else { return };
        if e.button == MouseButton::Left && self.tl_on_split(y) {
            self.drag = Some(Drag::Timeline(TlDrag::Split));
            return;
        }
        if x < f32::from(self.tl.bounds.origin.x) + GUTTER {
            match lane {
                Lane::Gas => self.tl.channel = 0,
                Lane::Brake => self.tl.channel = 1,
                Lane::Steer => self.tl.channel = 2,
                _ => {}
            }
            cx.notify();
            return;
        }
        if e.button == MouseButton::Middle {
            self.drag = Some(Drag::Timeline(TlDrag::Pan { last_x: x, start0: self.tl.start }));
            return;
        }
        if e.button == MouseButton::Right {
            let mut target = None;
            if lane == Lane::Plan {
                target =
                    self.setup_clips().into_iter().find(|c| (c.1..c.2).contains(&k)).map(|c| Sel::Setup(c.0));
                if target.is_none() && self.route_ticks().is_some_and(|(a, b)| (a..b).contains(&k)) {
                    target = Some(Sel::Route);
                }
            }
            let rows = match target {
                Some(s) => {
                    self.select(s);
                    self.context_rows(s, None)
                }
                None => self.tick_rows(k),
            };
            self.show_rows(e.position, rows);
            cx.stop_propagation();
            cx.notify();
            return;
        }
        if e.button != MouseButton::Left {
            return;
        }
        let paint = self.paint_tool || e.modifiers.alt;
        let ppt = self.tl.ppt as f32;
        let near = |t: usize| ((t as f32 - k as f32) * ppt).abs() < NEAR;
        let d = match lane {
            Lane::Ruler if y >= y0 + STRIP_Y - 2.0 => {
                let w = self.search_span();
                TlDrag::Window(if near(w.start) {
                    WindowDrag::Start
                } else if w.contains(&k) {
                    WindowDrag::Move { offset: k - w.start }
                } else {
                    WindowDrag::New { anchor: k, previous: w.start }
                })
            }
            Lane::Ruler => {
                self.pause();
                self.set_cursor(self.tl_snap(k, e.modifiers.shift));
                TlDrag::Scrub
            }
            Lane::Track => {
                let m = self
                    .markers()
                    .into_iter()
                    .filter(|m| near(*m))
                    .min_by_key(|m| (*m as i64 - k as i64).unsigned_abs());
                self.pause();
                self.set_cursor(m.unwrap_or(k));
                if let Some(m) = m
                    && let Some(i) = self.reach.iter().position(|r| r.tick == Some(m))
                {
                    let id = self.doc.goals[i].id;
                    self.select(Sel::Goal(id));
                }
                TlDrag::Scrub
            }
            Lane::Overview => {
                let vis = self.tl.width() as f64 / self.tl.ppt.max(1e-6);
                let (start, end) = (self.tl.start, self.tl.start + vis);
                let (k0, k1) = self.tl_overview_span();
                let ox = |t: f64| {
                    f32::from(self.tl.bounds.origin.x)
                        + GUTTER
                        + ((t - k0) / (k1 - k0)) as f32 * self.tl.width()
                };
                let at = self.tl_overview_tick(x);
                TlDrag::Overview(if (x - ox(start)).abs() < NEAR {
                    OverviewDrag::Left { end }
                } else if (x - ox(end)).abs() < NEAR {
                    OverviewDrag::Right { start }
                } else {
                    if !(at > start && at < end) {
                        self.tl.start = (at - vis * 0.5).max(k0);
                    }
                    OverviewDrag::Pan { grab: at - self.tl.start }
                })
            }
            Lane::Plan | Lane::Tricks | Lane::Effects => {
                self.pause();
                self.set_cursor(k);
                if lane == Lane::Plan {
                    if let Some((id, ..)) = self.setup_clips().into_iter().find(|c| (c.1..c.2).contains(&k)) {
                        self.select(Sel::Setup(id));
                    } else if self.route_ticks().is_some_and(|(a, b)| (a..b).contains(&k)) {
                        self.select(Sel::Route);
                    }
                } else if let Some(t) = self.trick_spans.iter().find(|t| k + 3 >= t.from && k <= t.to + 3) {
                    self.set_cursor(t.from);
                } else if lane == Lane::Effects
                    && let Some(t) =
                        self.effect_spans.iter().find(|t| k + 3 >= t.from && k <= t.to + 3).copied()
                {
                    self.set_cursor(t.from);
                    let name = crate::lab::effect_names(t.effects);
                    let at = |k: usize| crate::fmt::fmt_ms(self.race_ms0 + 10 * k as i32);
                    self.info("effects", format!("{name}: {} \u{2192} {} s", at(t.from), at(t.to)));
                }
                TlDrag::Scrub
            }
            Lane::Steer | Lane::Gas | Lane::Brake if paint => {
                let ch = match lane {
                    Lane::Gas => 0,
                    Lane::Brake => 1,
                    _ => 2,
                };
                self.tl.channel = ch;
                let cur = self.control(k);
                let value = match lane {
                    Lane::Steer => steer_at(y, y0, h, e.modifiers.shift),
                    Lane::Gas => {
                        if cur.gas > 0.5 {
                            0.0
                        } else {
                            1.0
                        }
                    }
                    _ => {
                        if cur.brake > 0.5 {
                            0.0
                        } else {
                            1.0
                        }
                    }
                };
                self.tl.strokes += 1;
                let stroke = self.tl.strokes;
                let mut d = TlDrag::Paint { lane, value, last: None, stroke };
                self.paint_at(&mut d, k, y, e.modifiers.shift);
                d
            }
            _ => {
                match lane {
                    Lane::Gas => self.tl.channel = 0,
                    Lane::Brake => self.tl.channel = 1,
                    Lane::Steer => self.tl.channel = 2,
                    _ => {}
                }
                let anchor = match (&self.tick_sel, e.modifiers.shift) {
                    (Some(r), true) => {
                        if k >= r.start {
                            r.start
                        } else {
                            r.end
                        }
                    }
                    _ => k,
                };
                self.tick_sel = Some(anchor.min(k)..anchor.max(k) + 1);
                TlDrag::Select { anchor }
            }
        };
        self.drag = Some(Drag::Timeline(d));
        cx.notify();
    }

    fn paint_at(&mut self, d: &mut TlDrag, k: usize, y: f32, fine: bool) {
        let TlDrag::Paint { lane, value, last, stroke } = d else { return };
        let (lane, stroke) = (*lane, *stroke);
        let Some((_, y0, h)) = self.tl_lanes().into_iter().find(|l| l.0 == lane) else { return };
        let v = if lane == Lane::Steer {
            let mut v = steer_at(y, y0, h, fine);
            if self.spec.digital_steer {
                v = if v > 0.5 {
                    1.0
                } else if v < -0.5 {
                    -1.0
                } else {
                    0.0
                };
            }
            v
        } else {
            *value
        };
        let (a, va) = last.unwrap_or((k, v));
        let (lo, hi) = (a.min(k), a.max(k));
        let ticks: Vec<(usize, Controls)> = (lo..=hi)
            .map(|t| {
                let f = if hi == lo { 1.0 } else { (t - a) as f32 / (k as f32 - a as f32) };
                let vv = if lane == Lane::Steer { va + (v - va) * f.clamp(0.0, 1.0) } else { v };
                let mut c = self.control(t);
                match lane {
                    Lane::Gas => c.gas = vv,
                    Lane::Brake => c.brake = vv,
                    _ => c.steer = vv,
                }
                (t, c)
            })
            .collect();
        *last = Some((k, v));
        self.set_ticks("paint inputs", Some(&format!("paint-{stroke}")), ticks.into_iter());
    }

    pub fn timeline_move(&mut self, e: &MouseMoveEvent, cx: &mut Context<Self>) {
        let Some(Drag::Timeline(mut d)) = self.drag.clone() else { return };
        let (x, y) = (f32::from(e.position.x), f32::from(e.position.y));
        let k = self.tl_tick_at(x);
        match &mut d {
            TlDrag::Scrub => {
                self.set_cursor(self.tl_snap(k, e.modifiers.shift));
            }
            TlDrag::Select { anchor } => {
                let a = *anchor;
                self.tick_sel = Some(a.min(k)..(a.max(k) + 1).min(self.doc.len.max(1)));
            }
            TlDrag::Paint { .. } => self.paint_at(&mut d, k, y, e.modifiers.shift),
            TlDrag::Pan { last_x, start0 } => {
                let dx = x - *last_x;
                self.tl.start = (*start0 - dx as f64 / self.tl.ppt).max(self.race_start_tick() as f64);
            }
            TlDrag::Window(gesture) => {
                self.spec.from = match gesture {
                    WindowDrag::Move { offset } => k.saturating_sub(*offset),
                    WindowDrag::Start | WindowDrag::New { .. } => k,
                };
            }
            TlDrag::Split => {
                let ls = self.tl_lanes();
                if let (Some(s), Some(t)) =
                    (ls.iter().find(|l| l.0 == Lane::Speed), ls.iter().find(|l| l.0 == Lane::Steer))
                {
                    let total = s.2 + t.2;
                    self.tl.split = ((y - s.1) / total.max(1.0)).clamp(0.2, 0.8);
                }
            }
            TlDrag::Overview(gesture) => {
                let at = self.tl_overview_tick(x);
                let k0 = self.race_start_tick() as f64;
                let w = self.tl.width() as f64;
                match gesture {
                    OverviewDrag::Left { end: end0 } => {
                        let s = at.min(*end0 - 20.0).max(k0);
                        self.tl.ppt = (w / (*end0 - s)).clamp(0.02, 40.0);
                        self.tl.start = s;
                    }
                    OverviewDrag::Right { start: start0 } => {
                        let end = at.max(*start0 + 20.0);
                        self.tl.ppt = (w / (end - *start0)).clamp(0.02, 40.0);
                        self.tl.start = *start0;
                    }
                    OverviewDrag::Pan { grab } => self.tl.start = (at - *grab).max(k0),
                }
            }
        }
        self.drag = Some(Drag::Timeline(d));
        cx.notify();
    }

    pub fn timeline_up(&mut self, e: &MouseUpEvent, cx: &mut Context<Self>) {
        match self.drag.clone() {
            Some(Drag::Timeline(TlDrag::Select { anchor })) => {
                let k = self.tl_tick_at(f32::from(e.position.x));
                if k == anchor {
                    self.tick_sel = None;
                    self.pause();
                    self.set_cursor(k);
                }
            }
            Some(Drag::Timeline(TlDrag::Window(gesture))) => {
                let k = self.tl_tick_at(f32::from(e.position.x));
                if let WindowDrag::New { anchor, previous } = gesture
                    && k == anchor
                {
                    self.spec.from = previous;
                    self.pause();
                    self.set_cursor(anchor);
                } else {
                    let from = crate::fmt::fmt_ms(self.race_ms0 + 10 * self.spec.from as i32);
                    self.info("search", format!("search from {from} s"));
                }
            }
            _ => {}
        }
        self.drag = None;
        cx.notify();
    }

    pub(super) fn timeline_scroll(&mut self, e: &ScrollWheelEvent, cx: &mut Context<Self>) {
        let d = e.delta.pixel_delta(px(16.0));
        let (dx, dy) = (f32::from(d.x), f32::from(d.y));
        if e.modifiers.platform || e.modifiers.control || (!e.delta.precise() && !e.modifiers.shift) {
            self.timeline_zoom(f32::from(e.position.x), 1.0 + dy * 0.004, cx);
        } else {
            let pan = if dx.abs() > dy.abs() { dx } else { dy };
            self.tl.start = (self.tl.start - pan as f64 / self.tl.ppt).max(self.race_start_tick() as f64);
            cx.notify();
        }
    }

    pub(super) fn timeline_zoom(&mut self, x: f32, f: f32, cx: &mut Context<Self>) {
        self.tl_zoom_at(x, f);
        cx.notify();
    }

    pub(super) fn tl_zoom_at(&mut self, x: f32, f: f32) {
        let at = self.tl.start + (x - f32::from(self.tl.bounds.origin.x) - GUTTER) as f64 / self.tl.ppt;
        self.tl.ppt = (self.tl.ppt * f as f64).clamp(0.02, 40.0);
        self.tl.start = (at - (x - f32::from(self.tl.bounds.origin.x) - GUTTER) as f64 / self.tl.ppt)
            .max(self.race_start_tick() as f64);
    }

    pub fn copy_inputs(&mut self) {
        if let Some(r) = self.tick_sel.clone() {
            self.clipboard = Some(r.clone().map(|k| self.control(k)).collect());
            self.info("edit", format!("copied {} ticks", r.len()));
        }
    }

    pub fn paste_inputs(&mut self) {
        let Some(c) = self.clipboard.clone() else { return };
        let at = self.cursor;
        let n = c.len();
        if at.saturating_add(n) > crate::engine::session::MAX_TICKS {
            return self.error("edit", "pasted inputs would exceed the maximum run length");
        }
        if at + n > self.doc.len {
            let need = at + n + 100;
            self.edit("extend run", None, |d| d.set_len(need));
        }
        self.set_ticks("paste inputs", None, c.into_iter().enumerate().map(|(i, x)| (at + i, x)));
        self.tick_sel = Some(at..at + n);
        self.info("edit", format!("pasted {n} ticks at tick {at}"));
    }

    pub fn lock_selection(&mut self, on: bool) {
        if let Some(r) = self.tick_sel.clone() {
            self.edit(if on { "lock ticks" } else { "unlock ticks" }, None, |d| {
                if on { d.lock(r) } else { d.unlock(r) }
            });
        }
    }

    pub fn clear_selection_inputs(&mut self) {
        if let Some(r) = self.tick_sel.clone() {
            self.set_ticks("clear inputs", None, r.map(|k| (k, Controls::default())));
        }
    }

    pub fn set_selection_value(&mut self, v: f32) {
        let Some(r) = self.tick_sel.clone() else { return };
        let ch = self.tl.channel;
        let ticks: Vec<(usize, Controls)> = r
            .map(|k| {
                let mut c = self.control(k);
                match ch {
                    0 => c.gas = v.clamp(0.0, 1.0).round(),
                    1 => c.brake = v.clamp(0.0, 1.0).round(),
                    _ => c.steer = v.clamp(-1.0, 1.0),
                }
                (k, c)
            })
            .collect();
        self.set_ticks("set inputs", Some("tl.value"), ticks.into_iter());
    }

    pub fn shift_selection(&mut self, n: isize) {
        let Some(r) = self.tick_sel.clone() else { return };
        if r.start.checked_add_signed(n).is_none()
            || r.end.saturating_add_signed(n) > crate::engine::session::MAX_TICKS
        {
            return;
        }
        let src: Vec<Controls> = r.clone().map(|k| self.control(k)).collect();
        let dst = (r.start as isize + n) as usize;
        let mut ticks: Vec<(usize, Controls)> = Vec::new();
        if n > 0 {
            let hold = if r.start > 0 { self.control(r.start - 1) } else { Controls::default() };
            for k in r.start..dst.min(r.end) {
                ticks.push((k, hold));
            }
        } else {
            let hold = self.control(r.end);
            for k in (dst + r.len()).max(r.start)..r.end {
                ticks.push((k, hold));
            }
        }
        for (i, c) in src.into_iter().enumerate() {
            ticks.push((dst + i, c));
        }
        self.set_ticks("shift inputs", None, ticks.into_iter());
        self.tick_sel = Some(dst..dst + r.len());
    }
}

fn steer_at(y: f32, y0: f32, h: f32, fine: bool) -> f32 {
    let v = (1.0 - 2.0 * (y - y0 - 2.0) / (h - 4.0).max(1.0)).clamp(-1.0, 1.0);
    if fine { (v * 4.0).round() / 4.0 } else { (v * 127.0).round() / 127.0 }
}
