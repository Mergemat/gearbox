use super::{Problem, beam, pool::Outcome};
use crate::pose::Placement;
use crate::target::{Route, Target};
use rand::{Rng, RngExt};
use std::sync::atomic::{AtomicUsize, Ordering};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Move {
    Polish,
    Redrive,
    Rebuild,
    Fresh,
    Clean,
    Car,
}

pub const MOVES: [Move; 6] =
    [Move::Polish, Move::Redrive, Move::Rebuild, Move::Fresh, Move::Clean, Move::Car];

impl Move {
    pub fn label(self) -> &'static str {
        match self {
            Self::Polish => "polish",
            Self::Redrive => "re-drive",
            Self::Rebuild => "rebuild",
            Self::Fresh => "fresh",
            Self::Clean => "clean",
            Self::Car => "car",
        }
    }

    pub fn about(self) -> &'static str {
        match self {
            Self::Polish => {
                "moves a press a few ticks, holds a pedal or steer for a moment, nudges the steer"
            }
            Self::Redrive => "from a tick, drives the rest of the range itself, looking near or far ahead",
            Self::Rebuild => {
                "from a tick, regrows the next seconds press by press, keeping the cars that would get there soonest"
            }
            Self::Fresh => "a whole new line over the range, not built from yours",
            Self::Clean => "takes out one brake press or gas release, which wins whenever it costs nothing",
            Self::Car => "turns the placed car a little and changes its speed",
        }
    }
}

const _: () = {
    let mut i = 0;
    while i < MOVES.len() {
        assert!(MOVES[i] as usize == i);
        i += 1;
    }
};

type ByMove<T> = [T; MOVES.len()];

#[derive(Clone, Copy, Debug, Default)]
pub struct MoveStats {
    pub tries: u32,
    pub kept: u32,
    pub best: u32,
    pub share: f64,
    pub secs: f64,
}

const MIN_SHARE: f64 = 0.06;
const FADE: f64 = 0.995;
pub(super) const LOOKS: [f32; 5] = [5.0, 9.0, 15.0, 25.0, 40.0];

#[derive(Clone, Copy, Default)]
struct History {
    gain: f64,
    spent: f64,
    stats: MoveStats,
}

pub(super) struct Scheduler {
    moves: ByMove<Option<History>>,
    beam_weight: f64,
}

pub(super) struct Schedule {
    pub share: ByMove<f64>,
    fresh_beam: f64,
}

impl Scheduler {
    pub fn new(p: &Problem) -> Self {
        Self {
            moves: MOVES.map(|m| p.allowed(m).then(History::default)),
            beam_weight: beam::relative_cost_weight(p),
        }
    }

    pub fn record(&mut self, m: Move, secs: f64, outcome: Outcome) {
        for h in self.moves.iter_mut().flatten() {
            h.gain *= FADE;
            h.spent *= FADE;
        }
        let h = self.moves[m as usize].as_mut().expect("selected move is allowed");
        h.spent += secs;
        h.stats.tries += 1;
        h.stats.secs += secs;
        h.stats.kept += u32::from(outcome != Outcome::Rejected);
        h.stats.best += u32::from(outcome == Outcome::Best);
        h.gain += match outcome {
            Outcome::Rejected => 0.0,
            Outcome::Kept => 1.0,
            Outcome::Best => 3.0,
        };
    }

    pub fn report(&self, share: ByMove<f64>) -> ByMove<(Move, MoveStats)> {
        std::array::from_fn(|i| {
            let stats = self.moves[i].unwrap_or_default().stats;
            (MOVES[i], MoveStats { share: share[i], ..stats })
        })
    }

    pub fn schedule(&self, fresh: Option<&AtomicUsize>) -> Schedule {
        let rate = self.moves.map(|h| h.map_or(0.0, |h| (h.gain + 1.0) / (h.spent + 1.0)));
        let total: f64 = rate.iter().sum();
        let n = self.moves.iter().flatten().count() as f64;
        let mut weights =
            rate.map(|r| if r > 0.0 { MIN_SHARE + (1.0 - MIN_SHARE * n) * r / total } else { 0.0 });
        let mut fresh_beam = 0.0;
        if self.moves[Move::Rebuild as usize].is_some() {
            weights[Move::Rebuild as usize] *= self.beam_weight;
            let exhausted = fresh.is_some_and(|n| n.load(Ordering::Relaxed) >= LOOKS.len());
            let weight = if exhausted { self.beam_weight } else { 1.0 + self.beam_weight };
            weights[Move::Fresh as usize] *= weight * 0.5;
            fresh_beam = self.beam_weight / weight;
        }
        let sum: f64 = weights.iter().sum();
        Schedule { share: weights.map(|w| w / sum), fresh_beam }
    }
}

pub(super) enum Choice<'a> {
    Polish,
    Drive { from_start: bool, look: usize },
    Beam { from_start: bool, route: &'a Route },
    Scribble,
    Clean,
    Turn(&'a Placement),
}

impl Choice<'_> {
    pub fn kind(&self) -> Move {
        match self {
            Self::Polish => Move::Polish,
            Self::Drive { from_start: false, .. } => Move::Redrive,
            Self::Beam { from_start: false, .. } => Move::Rebuild,
            Self::Scribble | Self::Drive { from_start: true, .. } | Self::Beam { from_start: true, .. } => {
                Move::Fresh
            }
            Self::Clean => Move::Clean,
            Self::Turn(_) => Move::Car,
        }
    }
}

impl Schedule {
    pub fn choose<'a>(
        &self,
        target: &'a Target,
        placement: Option<&'a Placement>,
        fresh: Option<&AtomicUsize>,
        rng: &mut impl Rng,
    ) -> Choice<'a> {
        let m = pick(&self.share, rng.random::<f64>());
        let beam = m == Move::Fresh && self.fresh_beam > 0.0 && rng.random_bool(self.fresh_beam);
        let look = rng.random_range(0..LOOKS.len());
        match (m, target) {
            (Move::Polish, _) => Choice::Polish,
            (Move::Clean, _) => Choice::Clean,
            (Move::Car, _) => Choice::Turn(placement.expect("car moves require a placement")),
            (Move::Redrive, _) => Choice::Drive { from_start: false, look },
            (Move::Rebuild, Target::Route(route)) => Choice::Beam { from_start: false, route },
            (Move::Rebuild, Target::Moment { .. }) => unreachable!("rebuild is disabled for moments"),
            (Move::Fresh, Target::Moment { .. }) => Choice::Scribble,
            (Move::Fresh, Target::Route(route)) if beam => Choice::Beam { from_start: true, route },
            (Move::Fresh, Target::Route(_)) => match fresh {
                None => Choice::Drive { from_start: true, look },
                Some(next) => match next.fetch_add(1, Ordering::Relaxed) {
                    unused if unused < LOOKS.len() => Choice::Drive { from_start: true, look: unused },
                    _ => Choice::Drive { from_start: false, look },
                },
            },
        }
    }
}

fn pick(share: &ByMove<f64>, unit: f64) -> Move {
    let mut x = unit * share.iter().sum::<f64>();
    for (i, s) in share.iter().enumerate() {
        if x < *s {
            return MOVES[i];
        }
        x -= s;
    }
    MOVES[share.iter().rposition(|s| *s > 0.0).unwrap_or(0)]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn each_positive_share_has_a_half_open_interval() {
        let shares = [0.5, 0.0, 0.25, 0.125, 0.125, 0.0];
        for (i, m) in [
            Move::Polish,
            Move::Polish,
            Move::Polish,
            Move::Polish,
            Move::Rebuild,
            Move::Rebuild,
            Move::Fresh,
            Move::Clean,
        ]
        .into_iter()
        .enumerate()
        {
            assert_eq!(pick(&shares, i as f64 / 8.0), m);
            assert_eq!(pick(&shares, ((i + 1) as f64 / 8.0).next_down()), m);
        }
        assert_eq!(pick(&shares, 1.0), Move::Clean);
    }
}
