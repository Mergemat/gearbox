use crate::pose::Placement;
use anyhow::{Result, ensure};
use gearbox_engine::Controls;
use rand::{Rng, RngExt};
use std::ops::Range;

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Constraints {
    pub fixed: [bool; 3],
    pub digital_steer: bool,
    pub steer_limit: Option<f32>,
    pub locked: Vec<Range<usize>>,
}

impl Constraints {
    pub fn validate(&self) -> Result<()> {
        ensure!(
            self.steer_limit.is_none_or(|l| l.is_finite() && (0.0..=1.0).contains(&l)),
            "steer limit must be in [0, 1]"
        );
        ensure!(self.fixed != [true; 3], "every channel is fixed: nothing can change");
        Ok(())
    }

    pub fn shape(&self, k: usize, proposed: Controls, original: Controls) -> Controls {
        if proposed == original {
            return proposed;
        }
        if self.locked.iter().any(|r| r.contains(&k)) {
            return original;
        }
        let mut c = proposed;
        if self.fixed[0] {
            c.gas = original.gas;
        }
        if self.fixed[1] {
            c.brake = original.brake;
        }
        if self.fixed[2] {
            c.steer = original.steer;
        } else {
            let limit = self.steer_limit.unwrap_or(1.0);
            if self.digital_steer {
                c.steer = if c.steer > 0.5 * limit {
                    limit
                } else if c.steer < -0.5 * limit {
                    -limit
                } else {
                    0.0
                };
            }
            c.steer = c.steer.clamp(-limit, limit);
        }
        c
    }

    pub fn apply(&self, parent: &[Controls], child: &mut [Controls], band: Range<usize>) {
        for k in band {
            let (Some(p), Some(c)) = (parent.get(k), child.get_mut(k)) else { break };
            *c = self.shape(k, *c, *p);
        }
    }
}

pub(super) fn polish(c: &mut [Controls], range: Range<usize>, k: usize, rng: &mut impl Rng) {
    match rng.random_range(0..3) {
        0 => {
            let end = (k + rng.random_range(1..=10)).min(range.end);
            let x = c[k];
            let held = match rng.random_range(0..4) {
                0 => Controls { gas: 1.0 - x.gas.round(), ..x },
                1 => Controls { brake: 1.0 - x.brake.round(), ..x },
                _ => Controls { steer: [-1.0, -0.5, 0.0, 0.5, 1.0][rng.random_range(0..5)], ..x },
            };
            c[k..end].fill(held);
        }
        1 => {
            let channel = rng.random_range(0..3);
            let get = |c: Controls| [c.gas, c.brake, c.steer][channel];
            let (mut chosen, mut seen) = (None, 0);
            for i in (k + 1).max(range.start + 1)..(k + 60).min(range.end) {
                if get(c[i - 1]) != get(c[i]) {
                    seen += 1;
                    if rng.random_range(0..seen) == 0 {
                        chosen = Some(i);
                    }
                }
            }
            let Some(i) = chosen else { return };
            let shift = rng.random_range(1..=10);
            let (span, value) = if rng.random::<bool>() {
                (i..(i + shift).min(range.end), get(c[i - 1]))
            } else {
                (i.saturating_sub(shift).max(range.start)..i, get(c[i]))
            };
            for x in &mut c[span] {
                *[&mut x.gas, &mut x.brake, &mut x.steer][channel] = value;
            }
        }
        _ => {
            let end = (k + rng.random_range(1..=40)).min(range.end);
            let delta = rng.random_range(-0.6..=0.6f32);
            for x in &mut c[k..end] {
                x.steer = (x.steer + delta).clamp(-1.0, 1.0);
            }
        }
    }
}

pub fn presses(c: &[Controls]) -> u32 {
    c.iter().map(|x| u32::from(x.brake >= 0.5) + u32::from(x.gas < 0.5)).sum()
}

pub(super) fn clean(
    c: &mut [Controls],
    range: Range<usize>,
    choose: impl FnOnce(usize) -> usize,
    claim: impl FnOnce(usize, bool) -> bool,
) -> bool {
    let on = |x: &Controls, brake: bool| if brake { x.brake >= 0.5 } else { x.gas < 0.5 };
    let mut spans = Vec::new();
    for brake in [false, true] {
        let mut k = range.start;
        while k < range.end {
            if on(&c[k], brake) {
                let start = k;
                while k < range.end && on(&c[k], brake) {
                    k += 1;
                }
                spans.push((start..k, brake));
            } else {
                k += 1;
            }
        }
    }
    if spans.is_empty() {
        return false;
    }
    let (span, brake) = spans.swap_remove(choose(spans.len()));
    if !claim(span.start, brake) {
        return false;
    }
    for x in &mut c[span] {
        if brake {
            x.brake = 0.0;
        } else {
            x.gas = 1.0;
        }
    }
    true
}

pub(super) fn scribble(c: &mut [Controls], range: Range<usize>, rng: &mut impl Rng) {
    let mut k = range.start;
    while k < range.end {
        let end = (k + rng.random_range(5..=30)).min(range.end);
        let steer = if rng.random_bool(0.5) { rng.random_range(-1.0..=1.0) } else { 0.0 };
        let gas = if rng.random_bool(0.85) { 1.0 } else { 0.0 };
        let brake = if rng.random_bool(0.15) { 1.0 } else { 0.0 };
        c[k..end].fill(Controls { gas, brake, steer });
        k = end;
    }
}
pub(super) fn turn_car(p: &Placement, rng: &mut impl Rng) -> Placement {
    let mut angle =
        |max: f32| if rng.random_bool(0.5) { rng.random_range(-max..=max).to_radians() } else { 0.0 };
    let (yaw, pitch, roll) = (angle(25.0), angle(15.0), angle(15.0));
    let speed = rng.random_range(0.8..=1.2f32);
    crate::pose::turned(p, yaw, pitch, roll, speed)
}
#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn constraints_keep_locked_ticks_and_fixed_channels_and_round_keyboard_steer() {
        let c = |gas: f32, brake: f32, steer: f32| Controls { gas, brake, steer };
        let parent = vec![c(1.0, 0.0, 0.2); 6];
        let mut child = vec![c(0.0, 1.0, -0.3); 6];
        let k = Constraints {
            fixed: [true, false, false],
            digital_steer: true,
            steer_limit: Some(0.6),
            locked: vec![3..5],
        };
        k.apply(&parent, &mut child, 1..6);
        assert_eq!(child[0], c(0.0, 1.0, -0.3), "outside the band");
        assert_eq!(child[1], c(1.0, 1.0, 0.0), "gas kept, steer rounded to the nearest of -0.6, 0, 0.6");
        assert_eq!(child[3], parent[3]);
        assert_eq!(child[4], parent[4]);
    }

    #[test]
    fn cleaning_takes_out_one_whole_press_and_nothing_else() {
        let c = |gas: f32, brake: f32| Controls { gas, brake, steer: 0.3 };
        let line: Vec<Controls> = (0..30)
            .map(|k| {
                c(if (5..8).contains(&k) { 0.0 } else { 1.0 }, if (20..24).contains(&k) { 1.0 } else { 0.0 })
            })
            .collect();
        assert_eq!(presses(&line), 7);
        for (choice, removed) in [(0, 5..8), (1, 20..24)] {
            let mut x = line.clone();
            clean(
                &mut x,
                0..30,
                |n| {
                    assert_eq!(n, 2);
                    choice
                },
                |_, _| true,
            );
            let mut expected = line.clone();
            expected[removed].fill(c(1.0, 0.0));
            assert_eq!(x, expected);
        }
        let mut straight = vec![c(1.0, 0.0); 10];
        clean(&mut straight, 0..10, |_| panic!("no press to choose"), |_, _| true);
        assert_eq!(presses(&straight), 0);
    }
}
