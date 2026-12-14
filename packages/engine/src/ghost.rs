mod trig;

pub use trig::sin_cos;

use crate::{Iso, Mat3, Quat, Vec3, vehicle::ghost::Contact};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum PlaybackTarget {
    #[default]
    Client,
    #[cfg(all(target_os = "linux", target_env = "gnu"))]
    DedicatedServer,
}

impl PlaybackTarget {
    pub fn sample_sin_cos(self, angle: f32) -> (f32, f32) {
        match self {
            Self::Client => sin_cos(angle),
            #[cfg(all(target_os = "linux", target_env = "gnu"))]
            Self::DedicatedServer => crate::math::sincos_precise(angle),
        }
    }

    fn acos(self, x: f32) -> f32 {
        match self {
            Self::Client => trig::acos(x),
            #[cfg(all(target_os = "linux", target_env = "gnu"))]
            Self::DedicatedServer => x.acos(),
        }
    }

    fn sin(self, angle: f32) -> f32 {
        match self {
            Self::Client => sin_cos(angle).0,
            #[cfg(all(target_os = "linux", target_env = "gnu"))]
            Self::DedicatedServer => angle.sin(),
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct Playback {
    pub target: PlaybackTarget,
    pub tracks: Vec<Track>,
    pub clones: Vec<CloneConfig>,
}

#[derive(Clone, Debug, Default)]
pub struct Track {
    pub samples: Vec<Sample>,
    pub start_ms: i32,
    pub end_ms: i32,
}

#[derive(Clone, Copy, Debug)]
pub struct Sample {
    pub time_ms: i32,
    pub sequence: u8,
    pub contact: Contact,
}

#[derive(Clone, Copy, Debug)]
pub struct CloneConfig {
    pub start: f32,
    pub speed: f32,
}

impl Playback {
    pub fn contacts(&self, time: f32) -> Vec<Contact> {
        self.clones
            .iter()
            .filter(|clone| time >= clone.start)
            .flat_map(|clone| {
                let local = ((time - clone.start) * clone.speed).max(0.0);
                let ms = ((local as f64 * 1_000_000_000.0) as i64 / 1_000_000) as i32;
                self.tracks.iter().filter_map(move |track| {
                    if ms < track.start_ms || track.end_ms < ms {
                        return None;
                    }
                    let mut contact = track.sample(ms, local, self.target)?;
                    contact.velocity *= clone.speed;
                    Some(contact)
                })
            })
            .collect()
    }
}

impl Track {
    fn sample(&self, ms: i32, time: f32, target: PlaybackTarget) -> Option<Contact> {
        let last = self.samples.len().checked_sub(1)?;
        let b = self.samples.partition_point(|s| s.time_ms <= ms).min(last);
        let a = if self.samples[b].time_ms > ms { b.saturating_sub(1) } else { b };
        let prev = a.saturating_sub(1);
        let next = (b + 1).min(last);
        let [p, a, b, n] = [prev, a, b, next].map(|i| self.samples[i]);
        if a.sequence != b.sequence {
            return Some(b.contact);
        }
        let k = if a.time_ms == b.time_ms {
            0.0
        } else {
            (time - a.time_ms as f32 * 0.001) / ((b.time_ms - a.time_ms) as f32 * 0.001)
        };
        let ap = a.contact.pose.pos;
        let bp = b.contact.pose.pos;
        let mut position = (bp - ap) * k + ap;
        if [p, a, b, n].iter().all(|s| s.sequence == b.sequence) {
            let da = (bp - p.contact.pose.pos) * 0.5;
            let db = (n.contact.pose.pos - ap) * 0.5;
            let k2 = k * k;
            let k3 = k2 * k;
            position = Vec3::from_array(std::array::from_fn(|i| {
                (((bp[i] - ap[i]) * 3.0 - (da[i] + da[i])) - db[i]) * k2
                    + (da[i] * k + ap[i])
                    + ((ap[i] - bp[i]) + (ap[i] - bp[i]) + da[i] + db[i]) * k3
            }));
        }
        Some(Contact {
            pose: Iso::new(rotation(a.contact.pose.rot, b.contact.pose.rot, k, target), position),
            velocity: (b.contact.velocity - a.contact.velocity) * k + a.contact.velocity,
        })
    }
}

fn rotation(a: Mat3, b: Mat3, k: f32, target: PlaybackTarget) -> Mat3 {
    let original = Quat::from_mat3(&a).to_array();
    let mut qa = original;
    let qb = Quat::from_mat3(&b).to_array();
    let mut dot = ((qa[2] * qb[2] + qb[1] * qa[1]) + qa[3] * qb[3]) + qa[0] * qb[0];
    if dot < 0.0 {
        dot = -dot;
        qa = qa.map(|v| -v);
    }
    let mut left = 1.0 - k;
    let mut right = k;
    if 0.00001 < k.abs().max(left.abs()) * (1.0 - dot) {
        let angle = target.acos(dot);
        let sin = target.sin(angle);
        if 0.00001 <= sin.abs() {
            let inv = 1.0 / sin;
            left = target.sin(angle * left) * inv;
            right = target.sin(angle * right) * inv;
        }
    }
    let q = std::array::from_fn(|i| right * qb[i] + left * qa[i]);
    if (0..4).all(|i| (original[i] - q[i]).abs() <= original[i].abs().max(q[i].abs()).max(1.0) * 0.00001) {
        a
    } else {
        Quat::from_array(q).to_mat3()
    }
}
