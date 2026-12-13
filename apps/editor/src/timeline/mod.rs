pub mod record;
pub mod sheet;

use crate::app::Editor;
use crate::doc::Origin;
use crate::engine::frame::Frame;
use crate::engine::session::MAX_TICKS;
use record::{Keys, Recorder};
use std::sync::Arc;
use std::time::Instant;

#[derive(Default)]
pub struct Transport {
    active: Option<Playback>,
    armed: bool,
}

struct Playback {
    position: f64,
    last_tick: Option<Instant>,
    recording: Option<(Recorder, Keys)>,
}

impl Transport {
    pub fn playing(&self) -> bool {
        self.active.is_some()
    }

    pub fn armed(&self) -> bool {
        self.armed
    }

    pub fn recording(&self) -> bool {
        self.active.as_ref().is_some_and(|p| p.recording.is_some())
    }

    pub fn drive(&mut self) -> Option<&mut Keys> {
        self.active.as_mut()?.recording.as_mut().map(|(_, keys)| keys)
    }

    pub fn fraction(&self) -> f32 {
        self.active.as_ref().map_or(0.0, |p| p.position.fract() as f32)
    }

    fn start(&mut self, cursor: usize) {
        self.active = Some(Playback {
            position: cursor as f64,
            last_tick: None,
            recording: self.armed.then(|| (Recorder::new(cursor), Keys::default())),
        });
    }

    fn pause(&mut self) -> bool {
        self.active.take().is_some_and(|p| p.recording.is_some())
    }

    fn toggle_record_mode(&mut self) -> bool {
        self.armed = !self.armed;
        self.active.as_mut().is_some_and(|p| p.recording.take().is_some())
    }
}

impl Editor {
    pub fn race_start_tick(&self) -> usize {
        ((-self.race_ms0).max(0) / 10) as usize
    }

    pub fn set_cursor(&mut self, k: usize) {
        if !self.document_open() {
            return;
        }
        let k = k.max(self.race_start_tick()).min(self.doc.len);
        if k != self.cursor {
            self.cursor = k;
            self.dirty = true;
            self.sim.probe(k, self.show.branches);
        }
    }

    pub fn step(&mut self, d: isize) {
        self.pause();
        let target = self.cursor.saturating_add_signed(d).min(MAX_TICKS);
        if target >= self.doc.len {
            let len = target + 100;
            self.edit("extend run", Some("extend"), |doc| doc.set_len(len));
        }
        self.set_cursor(target);
    }

    pub fn toggle_play(&mut self) {
        if !self.document_open() {
            return;
        }
        if self.transport.playing() {
            self.pause();
            return;
        }
        if !self.transport.armed() && self.cursor + 1 >= self.sim.frames.len() && self.sim.done() {
            self.cursor = 0;
        }
        if self.transport.armed() && self.cursor >= MAX_TICKS {
            return;
        }
        self.transport.start(self.cursor);
        if self.transport.recording() {
            self.edit("record", None, |d| d.remember("recording"));
        }
    }

    pub fn pause(&mut self) {
        if self.transport.pause() {
            self.finish_recording();
        }
    }

    pub fn toggle_record_mode(&mut self) {
        if !self.document_open() {
            return;
        }
        if self.transport.toggle_record_mode() {
            self.finish_recording();
        }
        let message = if self.transport.armed() {
            "record mode: Space records from the cursor; arrows/WASD drive, Shift half steer"
        } else {
            "record mode off"
        };
        self.info("edit", message);
    }

    fn finish_recording(&mut self) {
        self.sim.simulate(self.doc.inputs.clone(), self.cursor, self.doc.len, None);
        self.info("edit", format!("recorded up to tick {}", self.cursor));
    }

    pub fn playback(&mut self) {
        let Some(play) = &mut self.transport.active else { return };
        let now = Instant::now();
        let dt = play.last_tick.replace(now).map_or(0.0, |t| (now - t).as_secs_f64());
        let simulated = self.sim.frames.len().saturating_sub(1);
        let mut pos = play.position + dt * 100.0 * self.play_speed as f64;
        let mut ended = false;
        if let Some((rec, keys)) = &mut play.recording {
            let until = (pos as usize).saturating_add(1).min(self.cursor + 20);
            let ms0 = self.race_ms0;
            let mut inputs = (*self.doc.inputs).clone();
            if let Some(first) = rec.write(&mut inputs, ms0, until, *keys) {
                let until = rec.next;
                self.doc.inputs = Arc::new(inputs);
                self.doc.run_origin = Origin::Record;
                if until + 200 > self.doc.len {
                    self.doc.set_len(until + 500);
                }
                self.sim.simulate(self.doc.inputs.clone(), first, self.doc.len, Some(until));
            }
            pos = pos.min(simulated as f64 + 0.99).min(MAX_TICKS as f64);
            ended = pos >= MAX_TICKS as f64;
        } else if pos > simulated as f64 {
            pos = simulated as f64;
            if self.sim.done() && simulated + 1 >= self.doc.len {
                ended = true;
            }
        }
        play.position = pos;
        let k = pos as usize;
        if k != self.cursor {
            self.cursor = k;
            self.dirty = true;
        }
        if ended {
            self.pause();
        }
    }

    pub fn display_frame(&self) -> Option<Frame> {
        let fr = &self.sim.frames;
        let a = fr.get(self.cursor)?;
        let Some(play) = &self.transport.active else { return Some(*a) };
        let k = play.position.floor() as usize;
        match (fr.get(k), fr.get(k + 1)) {
            (Some(a), Some(b)) => Some(crate::scene::lerp_frame(a, b, (play.position - k as f64) as f32)),
            _ => Some(*a),
        }
    }

    pub fn markers(&self) -> Vec<usize> {
        let mut v: Vec<usize> = self.reach.iter().filter_map(|r| r.tick).collect();
        for k in 1..self.sim.frames.len() {
            if self.sim.frames[k].waypoints != self.sim.frames[k - 1].waypoints {
                v.push(k);
            }
        }
        if let Some(s) = &self.doc.start {
            v.push(s.tick);
        }
        v.push(self.spec.from);
        v.sort();
        v.dedup();
        v
    }
}

#[cfg(test)]
mod tests {
    use super::Transport;

    #[test]
    fn pausing_a_recording_releases_held_keys_and_resumes_armed() {
        let mut t = Transport::default();
        assert!(!t.toggle_record_mode());
        t.start(80);
        t.drive().unwrap().set("w", true);
        assert!(t.pause());
        assert!(!t.pause());
        assert!(!t.playing());
        assert!(!t.recording());
        assert!(t.drive().is_none());
        t.start(90);
        assert!(!t.drive().unwrap().gas);
        assert!(t.toggle_record_mode());
        assert!(t.playing());
        assert!(!t.recording());
        assert!(!t.pause());
    }

    #[test]
    fn arming_mid_playback_waits_for_the_next_play() {
        let mut t = Transport::default();
        t.start(10);
        assert!(!t.toggle_record_mode());
        assert!(!t.recording());
        assert!(!t.pause());
        t.start(20);
        assert!(t.recording());
    }
}
