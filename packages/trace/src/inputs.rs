use crate::state::Controls;
pub use gearbox_run::Run as Timeline;

pub fn start_ms(t0: i32) -> i32 {
    t0.min(-20)
}

pub(crate) fn step_count(t0: i32, ticks: usize) -> Result<usize, crate::Error> {
    if ticks > ((i32::MAX - 20) / 10) as usize {
        return Err("trace exceeds i32 race time".into());
    }
    Ok(((20 - i64::from(start_ms(t0))) / 10) as usize + ticks)
}

pub fn steps(t: &Timeline, ticks: usize) -> Result<Vec<Controls>, crate::Error> {
    let start = i64::from(start_ms(t.t0));
    let n = step_count(t.t0, ticks)?;
    Ok((0..n).map(|k| t.at((start + 10 * k as i64) as i32)).collect())
}

struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }
    fn unit(&mut self) -> f64 {
        (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }
    fn below(&mut self, n: u64) -> u64 {
        self.next() % n
    }
}

pub fn random_controls(seed: u64, n: usize) -> Vec<Controls> {
    let mut r = Rng(seed);
    let mut out = Vec::with_capacity(n);
    let mut steer = 0f32;
    while out.len() < n {
        let len = 3 + r.below(58) as usize;
        let gas = if r.unit() < 0.85 { 1.0 } else { 0.0 };
        let brake = if r.unit() < 0.08 { 1.0 } else { 0.0 };
        let x = r.unit();
        let target = if x < 0.4 {
            [-1.0, -0.5, 0.0, 0.5, 1.0][r.below(5) as usize]
        } else if x < 0.75 {
            (r.below(255) as i32 - 127) as f32 / 127.0
        } else {
            (steer + (r.below(21) as i32 - 10) as f32 / 100.0).clamp(-1.0, 1.0)
        };
        let ramp = r.unit() < 0.3;
        for k in 0..len {
            let s = if ramp { steer + (target - steer) * (k + 1) as f32 / len as f32 } else { target };
            out.push(Controls { gas, brake, steer: s.clamp(-1.0, 1.0) });
        }
        steer = target;
    }
    out.truncate(n);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn steps_cover_the_countdown_then_ticks_after_20_ms() {
        let t = Timeline::parse("T0 -40 7\n1 0 0\n0 1 0.5\n").unwrap();
        assert_eq!(t.seed, Some(7));
        let s = steps(&t, 2).unwrap();
        assert_eq!(s.len(), 8);
        assert_eq!(s[0].gas, 1.0);
        assert_eq!(s[1].steer, 0.5);
        assert_eq!(s[2], Controls::default());
        let late = Timeline::parse("T0 0\n1 0 0\n").unwrap();
        let s = steps(&late, 0).unwrap();
        assert_eq!((start_ms(0), s.len()), (-20, 4));
        assert_eq!((s[1].gas, s[2].gas), (0.0, 1.0));
        assert!(Timeline::parse("T0 -15\n").is_err());
        assert!(Timeline::parse("T0 0\n2 0 0\n").is_err());
    }

    #[test]
    fn random_driving_is_stable_and_search_like() {
        let a = random_controls(1, 3000);
        assert_eq!(a, random_controls(1, 3000));
        assert_ne!(a, random_controls(2, 3000));
        let changes = a.windows(2).filter(|w| w[0] != w[1]).count();
        let gas = a.iter().filter(|c| c.gas == 1.0).count();
        assert!(changes > 50, "{changes} changes");
        assert!(gas > 2000 && gas < 3000, "{gas} ticks of gas");
        assert!(a.iter().any(|c| c.brake == 1.0));
        assert!(a.iter().all(|c| (-1.0..=1.0).contains(&c.steer)));
    }
}
