use super::{Editor, LogLevel, Sel};
use crate::camera::View;
use crate::doc::{self, GoalKind};
use glam::Vec3;

impl Editor {
    pub(super) fn frame_run_once(&mut self) {
        if self.framed || !self.sim.done() || !self.world_ready {
            return;
        }
        self.framed = true;
        self.tl.fit = true;
        if let Some((min, max)) = self.run_bounds() {
            self.camera.frame(min, max);
        }
        match self.opts.camera {
            crate::options::Camera::LookAt { eye, look } => {
                self.camera.look_at(Vec3::from(eye), Vec3::from(look))
            }
            crate::options::Camera::Follow => self.camera.set_follow(true),
            crate::options::Camera::Frame => {}
        }
    }

    pub fn run_bounds(&self) -> Option<(Vec3, Vec3)> {
        if self.sim.frames.len() > 10 {
            let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
            for f in self.sim.frames.iter() {
                lo = lo.min(Vec3::from(f.position()));
                hi = hi.max(Vec3::from(f.position()));
            }
            let pad = Vec3::splat(((hi - lo).length() * 0.08).max(20.0));
            return Some((lo - pad, hi + pad));
        }
        self.scene.borrow().bounds
    }

    pub fn focus_selection(&mut self) {
        let target: Option<(Vec3, f32)> = match self.sel {
            Sel::Goal(id) => self.doc.goal(id).map(|g| match &g.kind {
                GoalKind::Gate(gate) => {
                    let b = &gate.boxes[0];
                    (
                        (Vec3::from(b.min) + Vec3::from(b.max)) * 0.5,
                        (Vec3::from(b.max) - Vec3::from(b.min)).length() * 0.6,
                    )
                }
                GoalKind::Point { radius, .. } => (g.pos(), radius.max(3.0) * 2.0),
                GoalKind::Pose(_) => (g.pos(), 6.0),
                GoalKind::Box { size, .. } => (g.pos(), Vec3::from(*size).length().max(4.0)),
            }),
            Sel::Start => self.doc.start.as_ref().map(|s| (Vec3::from(s.pos), 6.0)),
            Sel::Gate(w) => self.gates.iter().find(|g| g.gate.waypoint == w).map(|g| {
                let b = &g.gate.boxes[0];
                ((Vec3::from(b.min) + Vec3::from(b.max)) * 0.5, 20.0)
            }),
            _ => self.display_frame().map(|f| (Vec3::from(f.position()), 6.0)),
        };
        if let Some((c, r)) = target {
            self.camera.focus(c, r);
            self.dirty = true;
        }
    }

    pub fn frame_all(&mut self) {
        if let Some((min, max)) = self.run_bounds() {
            self.camera.frame(min, max);
        }
        self.dirty = true;
    }

    pub fn frame_route(&mut self) {
        let Some((a, b)) = self.route_ticks() else { return };
        let pts = self.sim.frames.get(a..=b.min(self.sim.frames.len().saturating_sub(1))).unwrap_or(&[]);
        if pts.is_empty() {
            return;
        }
        let (min, max) = pts
            .iter()
            .map(|f| Vec3::from(f.position()))
            .fold((Vec3::splat(f32::MAX), Vec3::splat(f32::MIN)), |(lo, hi), p| (lo.min(p), hi.max(p)));
        self.camera.frame(min - Vec3::splat(8.0), max + Vec3::splat(8.0));
        self.dirty = true;
    }

    pub fn recall(&mut self, i: usize) {
        if let Some(b) = self.doc.bookmarks.get(i).cloned() {
            self.camera.go(View {
                pivot: Vec3::from(b.pivot),
                yaw: b.yaw,
                pitch: b.pitch,
                distance: b.distance,
            });
            self.info("view", format!("camera bookmark {}: {}", i + 1, b.name));
        } else {
            self.log(
                LogLevel::Warn,
                "view",
                format!("no camera bookmark {} (save one with Ctrl+Shift+{})", i + 1, i + 1),
            );
        }
    }

    pub fn save_view(&mut self, i: usize) {
        let v = self.camera.goal;
        let b = doc::Bookmark {
            name: format!("View {}", i + 1),
            pivot: v.pivot.into(),
            yaw: v.yaw,
            pitch: v.pitch,
            distance: v.distance,
        };
        self.edit("save camera bookmark", None, |d| {
            while d.bookmarks.len() <= i {
                d.bookmarks.push(b.clone());
            }
            d.bookmarks[i] = b;
        });
        self.info("view", format!("saved camera bookmark {}", i + 1));
    }
}
