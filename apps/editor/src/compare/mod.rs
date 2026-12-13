pub mod panel;

use crate::app::{Editor, RunRef};
use crate::background::{self, Key};
use crate::doc::{self, Goal, GoalKind};
use crate::engine::frame::Frame;
use crate::replay::GhostTrack;
use glam::Vec3;
use std::path::Path;
use std::rc::Rc;
use std::sync::Arc;

pub struct GhostEntry {
    pub track: Rc<GhostTrack>,
    pub visible: bool,
}

pub type Track = Vec<(i32, Vec3, f32)>;

pub fn frames_track(f: &[Frame]) -> Track {
    f.iter().map(|f| (f.race_ms, Vec3::from(f.position()), f.speed_kmh())).collect()
}

pub fn ghost_track(g: &GhostTrack) -> Track {
    g.samples.iter().map(|s| (s.time_ms, Vec3::from(s.position), s.speed * 3.6)).collect()
}

pub fn time_delta(a: &Track, b: &Track) -> Vec<Option<f32>> {
    let mut j = 0usize;
    a.iter()
        .map(|&(ta, pa, _)| {
            if b.len() < 2 {
                return None;
            }
            let lo = j.saturating_sub(40);
            let hi = (j + 400).min(b.len() - 1);
            let mut best: Option<(f32, f32, usize)> = None;
            for i in lo..hi {
                let (t0, p0, _) = b[i];
                let (t1, p1, _) = b[i + 1];
                let ab = p1 - p0;
                let u = if ab.length_squared() > 0.0 {
                    ((pa - p0).dot(ab) / ab.length_squared()).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let d = pa.distance(p0 + ab * u);
                if best.is_none_or(|b| d < b.0) {
                    best = Some((d, t0 as f32 + (t1 - t0) as f32 * u, i));
                }
            }
            let (d, tb, i) = best?;
            j = i;
            (d <= 25.0).then_some(ta as f32 - tb)
        })
        .collect()
}

pub fn ghost_reach(goals: &[Goal], g: &GhostTrack, race_ms0: i32) -> Vec<Option<i32>> {
    let end = g.samples.last().map_or(race_ms0, |s| s.time_ms + 50);
    let mut from = race_ms0;
    let mut chain = true;
    goals
        .iter()
        .map(|goal| {
            if !chain {
                return None;
            }
            let hit = (from..end).step_by(10).find(|&t| {
                let Some((p, q, _)) = g.at(t) else { return false };
                let p = Vec3::from(p);
                match &goal.kind {
                    GoalKind::Point { pos, radius } => p.distance(Vec3::from(*pos)) <= *radius,
                    GoalKind::Box { pos, size, ypr } => {
                        crate::doc::trigger_box(*pos, *size, *ypr).contains(p.into())
                    }
                    GoalKind::Pose(s) => {
                        let pose = gearbox_search::pose::Pose {
                            position: p.into(),
                            rotation: [q[3], q[0], q[1], q[2]],
                            velocity: s.velocity,
                        };
                        let mut goal = s.goal();
                        goal.velocity_tolerance = None;
                        goal.contains(pose)
                    }
                    GoalKind::Gate(gate) => {
                        gate.boxes.iter().any(|b| (0..3).all(|k| b.min[k] <= p[k] && p[k] <= b.max[k]))
                    }
                }
            });
            match hit {
                Some(t) => {
                    from = t;
                    Some(t)
                }
                None => {
                    chain = false;
                    None
                }
            }
        })
        .collect()
}

#[derive(Clone)]
pub enum Side {
    Frames(Arc<Vec<Frame>>),
    Ghost(Rc<GhostTrack>),
}

impl PartialEq for Side {
    fn eq(&self, o: &Self) -> bool {
        match (self, o) {
            (Side::Frames(a), Side::Frames(b)) => Arc::ptr_eq(a, b),
            (Side::Ghost(a), Side::Ghost(b)) => Rc::ptr_eq(a, b),
            _ => false,
        }
    }
}

pub struct Compared {
    a: Track,
    b: Track,
    delta: Vec<Option<f32>>,
    speed_b: Vec<Option<f32>>,
}

impl Side {
    fn track(&self) -> Track {
        match self {
            Self::Frames(f) => frames_track(f),
            Self::Ghost(g) => ghost_track(g),
        }
    }
}

impl Editor {
    fn side(&mut self, r: RunRef) -> Option<Side> {
        match r {
            RunRef::Ghost(i) => Some(Side::Ghost(self.ghosts.get(i)?.track.clone())),
            r => self.ref_frames(r).map(Side::Frames),
        }
    }

    fn compared(&mut self, a: RunRef, b: RunRef) -> Option<Rc<Compared>> {
        let (sa, sb) = (self.side(a)?, self.side(b)?);
        Some(self.memo.compare.get((sa.clone(), sb.clone()), || {
            let (ta, tb) = (sa.track(), sb.track());
            let delta = time_delta(&ta, &tb);
            let speed_b = ta
                .iter()
                .map(|&(t, _, _)| {
                    let i = tb.partition_point(|x| x.0 <= t);
                    (i > 0 && i < tb.len()).then(|| tb[i - 1].2)
                })
                .collect();
            Compared { a: ta, b: tb, delta, speed_b }
        }))
    }

    pub fn ref_frames(&mut self, r: RunRef) -> Option<Arc<Vec<Frame>>> {
        let (key, inputs, len, start) = match r {
            RunRef::Current => return Some(self.sim.frames.clone()),
            RunRef::Ghost(_) => return None,
            RunRef::Previous => {
                let run = self.doc.history.last()?;
                (Key::Run(run.id), run.inputs.clone(), run.len, run.start.clone())
            }
            RunRef::Run(id) => {
                let run = self.doc.run(id)?;
                (Key::Run(id), run.inputs.clone(), run.len, run.start.clone())
            }
            RunRef::Candidate(id) => {
                let (c, start) = self
                    .search
                    .live
                    .lock()
                    .unwrap()
                    .candidates
                    .iter()
                    .find(|c| c.id == id)
                    .map(|c| (c.inputs.clone(), c.start.clone()))?;
                (Key::Candidate(id), c, self.doc.len, start.or_else(|| self.doc.start.clone()))
            }
        };
        if let Some(f) = self.runs_frames.get(&key) {
            return Some(f.clone());
        }
        if let Some(a) = &self.aux
            && self.runs_pending.insert(key)
        {
            a.send(background::Job::Simulate {
                key,
                inputs,
                len,
                start: start.map(|s| (s.tick, s.placement())),
            });
        }
        None
    }

    pub fn ref_label(&self, r: RunRef) -> String {
        match r {
            RunRef::Current => format!("{} (current)", self.doc.run_name),
            RunRef::Previous => self
                .doc
                .history
                .last()
                .map_or("previous version (none yet)".into(), |h| format!("previous version ({})", h.at)),
            RunRef::Run(id) => self.doc.run(id).map_or("?".into(), |r| r.name.clone()),
            RunRef::Ghost(i) => self.ghosts.get(i).map_or("?".into(), |g| format!("ghost {}", g.track.name)),
            RunRef::Candidate(id) => format!("candidate #{id}"),
        }
    }

    pub fn ref_reach(&mut self, r: RunRef) -> Option<Vec<Option<i32>>> {
        if let RunRef::Ghost(i) = r {
            let g = &self.ghosts.get(i)?.track;
            return Some(ghost_reach(&self.doc.goals, g, self.race_ms0));
        }
        let f = self.ref_frames(r)?;
        Some(doc::evaluate(&self.doc.goals, &f).iter().map(|x| x.ms).collect())
    }

    pub fn add_ghost(&mut self, path: &Path) -> bool {
        match GhostTrack::read(path) {
            Ok(g) => {
                self.info(
                    "io",
                    format!(
                        "ghost {}: {} samples, {}",
                        g.name,
                        g.samples.len(),
                        g.race_time_ms.map_or("unfinished".into(), crate::fmt::fmt_ms)
                    ),
                );
                self.ghosts.push(GhostEntry { track: Rc::new(g), visible: true });
                self.compare.1 = RunRef::Ghost(self.ghosts.len() - 1);
                self.dirty = true;
                true
            }
            Err(e) => {
                self.error("io", format!("ghost {}: {e:#}", path.display()));
                false
            }
        }
    }
}
