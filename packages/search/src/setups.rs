//! What a spot allows. The car is placed there at a grid of entry speeds and headings, and each entry gets a
//! short search of its own for the aim (a bugslide held longest, the fastest exit...). The grid is the answer
//! to "what does it take, and what can it give".

use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::mpsc;

use anyhow::{Result, anyhow, ensure};
use gearbox_engine::Controls;

use crate::Body;
use crate::aim::Aim;
use crate::input::Timeline;
use crate::optimize::{Constraints, Origin, Problem, optimize};
use crate::pose::{PlacedOrigin, Placement, turned};
use crate::target::{Score, Target};
use crate::tricks::Events;

#[derive(Clone, Debug)]
pub struct Sweep {
    /// The car at the spot; each entry turns it by a yaw and gives it a speed.
    pub base: Placement,
    pub speeds_kmh: Vec<f32>,
    pub yaws_deg: Vec<f32>,
    /// Ticks after the entry the aim is judged over.
    pub ticks: usize,
    /// Tries each entry gets.
    pub tries: usize,
    pub aim: Aim,
}

#[derive(Clone, Debug)]
pub struct Cell {
    pub speed_kmh: f32,
    pub yaw_deg: f32,
    pub placement: Placement,
    pub score: Score,
    /// The inputs from the entry, `Sweep::ticks` long.
    pub controls: Vec<Controls>,
    pub events: Events,
    pub end: Body,
}

impl Sweep {
    pub fn len(&self) -> usize {
        self.speeds_kmh.len() * self.yaws_deg.len()
    }

    /// The entry of cell `i`: rows are speeds, columns headings.
    pub fn entry(&self, i: usize) -> (f32, f32, Placement) {
        let (speed, yaw) = (self.speeds_kmh[i / self.yaws_deg.len()], self.yaws_deg[i % self.yaws_deg.len()]);
        let mut p = turned(&self.base, yaw.to_radians(), 0.0, 0.0, 1.0);
        let v = p.pose.velocity;
        let norm = v.iter().map(|x| x * x).sum::<f32>().sqrt();
        let dir = if norm > 0.5 { v.map(|x| x / norm) } else { forward(p.pose.rotation) };
        p.pose.velocity = dir.map(|x| x * speed / 3.6);
        (speed, yaw, p)
    }
}

fn forward([w, x, y, z]: [f32; 4]) -> [f32; 3] {
    [2.0 * (x * z + w * y), 2.0 * (y * z - w * x), 1.0 - 2.0 * (x * x + y * y)]
}

/// Searches every entry of `s`, `origin` being the session at tick `at` of `line` before the car is placed.
/// `found` hears of each cell as it finishes; a stop leaves the unsearched cells `None`.
pub fn sweep(
    origin: &dyn Origin,
    line: &Timeline,
    at: usize,
    s: &Sweep,
    threads: usize,
    stop: &AtomicBool,
    mut found: impl FnMut(usize, &Cell),
) -> Result<Vec<Option<Cell>>> {
    ensure!(s.len() > 0 && s.ticks > 0 && s.tries > 0, "the sweep needs entries, ticks and tries");
    let mut start = line.clone();
    let end = at + s.ticks;
    if start.controls.len() < end {
        start.controls.resize(end, Controls::default());
    }
    start.controls[at..end].fill(Controls { gas: 1.0, brake: 0.0, steer: 0.0 });
    let at_ms = start.t0 + 10 * end as i32;
    let next = AtomicUsize::new(0);
    let (tx, rx) = mpsc::channel::<(usize, Result<Cell>)>();
    let mut cells: Vec<Option<Cell>> = vec![None; s.len()];
    std::thread::scope(|scope| -> Result<()> {
        let workers: Vec<_> = (0..threads.clamp(1, s.len()))
            .map(|_| {
                let (tx, next, start) = (tx.clone(), &next, &start);
                scope.spawn(move || {
                    loop {
                        let i = next.fetch_add(1, Ordering::Relaxed);
                        if i >= s.len() || stop.load(Ordering::Relaxed) {
                            break;
                        }
                        let (speed_kmh, yaw_deg, placement) = s.entry(i);
                        let placed = PlacedOrigin { origin, placement: placement.clone() };
                        let p = Problem {
                            origin: &placed,
                            target: Target::Moment { aim: s.aim.clone(), at_ms },
                            start: start.clone(),
                            range: at..end,
                            until: end,
                            constraints: Constraints::default(),
                            placement: None,
                        };
                        let cell = optimize(&p, 1, i as u64, |pr| {
                            pr.tries < s.tries && !stop.load(Ordering::Relaxed)
                        })
                        .map(|lines| {
                            let best = lines.into_iter().next().expect("the pool always holds a line");
                            Cell {
                                speed_kmh,
                                yaw_deg,
                                placement,
                                score: best.score,
                                controls: best.inputs.controls[at..end].to_vec(),
                                events: best.events,
                                end: best.end,
                            }
                        });
                        if tx.send((i, cell)).is_err() {
                            break;
                        }
                    }
                })
            })
            .collect();
        drop(tx);
        for (i, cell) in rx {
            let cell = cell?;
            found(i, &cell);
            cells[i] = Some(cell);
        }
        for w in workers {
            w.join().map_err(|_| anyhow!("a sweep worker panicked"))?;
        }
        Ok(())
    })?;
    Ok(cells)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pose::Pose;

    #[test]
    fn entries_turn_the_car_and_point_its_speed_along_its_travel() {
        let s = Sweep {
            base: Placement {
                pose: Pose { position: [0.0; 3], rotation: [1.0, 0.0, 0.0, 0.0], velocity: [0.0, 0.0, 0.1] },
                angular_velocity: [0.0; 3],
                reset_contacts: false,
            },
            speeds_kmh: vec![36.0, 72.0],
            yaws_deg: vec![0.0, 90.0],
            ticks: 10,
            tries: 1,
            aim: Aim::fastest(),
        };
        let (speed, yaw, p) = s.entry(3);
        assert_eq!((speed, yaw), (72.0, 90.0));
        let v = p.pose.velocity;
        assert!((v[0] - 20.0).abs() < 1e-3 && v[2].abs() < 1e-3, "{v:?}");
        let (_, _, still) = s.entry(0);
        assert!((still.pose.velocity[2] - 10.0).abs() < 1e-3, "a parked car sets off along its nose");
    }
}
