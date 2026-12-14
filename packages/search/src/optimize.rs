mod beam;
mod edits;
mod pool;
mod schedule;
mod workers;

use std::ops::Range;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::time::Instant;

use anyhow::{Result, ensure};
use gearbox_engine::{Controls, Session};
use rand::{RngExt, SeedableRng, rngs::StdRng};

use crate::Body;
use crate::drive::Driver;
use crate::input::Timeline;
use crate::pose::{Placement, place};
use crate::target::{Drive, Judged, Mark, Resume, Score, Span, Target, judge_ready};
use crate::tricks::Events;
use pool::Outcome;
use schedule::{Choice, Schedule, Scheduler};

pub use crate::session::Origin;
pub use edits::{Constraints, presses};
pub use pool::difference;
pub use schedule::{MOVES, Move, MoveStats};
pub use workers::{MAX_THREADS, default_threads, optimize, optimize_with_limit};

pub struct Problem<'a> {
    pub origin: &'a dyn Origin,
    pub target: Target,
    pub start: Timeline,
    pub range: Range<usize>,
    pub until: usize,
    pub constraints: Constraints,
    pub placement: Option<Placement>,
}

impl Problem<'_> {
    fn span(&self) -> Span {
        Span { from: self.range.start, end: self.range.end, until: self.until }
    }

    fn allowed(&self, m: Move) -> bool {
        match m {
            Move::Rebuild => matches!(self.target, Target::Route(_)),
            Move::Car => self.placement.is_some(),
            _ => true,
        }
    }

    fn native(&self, placement: Option<&Placement>) -> Result<Session> {
        let mut n = self.origin.native()?;
        if let Some(p) = placement {
            place(&mut n, p)?;
        }
        n.seed = self.start.seed;
        Ok(n)
    }

    pub fn judge(
        &self,
        controls: Vec<Controls>,
        placement: Option<&Placement>,
        resume: Option<Resume>,
    ) -> Result<Judged> {
        self.span().validate(self.start.t0)?;
        self.target.validate()?;
        self.evaluate(controls, placement, resume, None)
    }

    fn evaluate<'a>(
        &self,
        controls: Vec<Controls>,
        placement: Option<&Placement>,
        resume: Option<Resume>,
        drive: Option<&'a mut Drive<'a>>,
    ) -> Result<Judged> {
        let mut n = match resume.and_then(|r| r.0.last()) {
            Some(m) => m.state().fork(),
            None => self.native(placement)?,
        };
        let line = Timeline { controls, ..Timeline::blank(self.start.t0) };
        let mut j = judge_ready(&mut n, line, &self.target, self.span(), EXIT_LOOK, resume, drive)?;
        j.score.set_presses(presses(&j.controls[self.range.clone()]));
        Ok(j)
    }
}

const EXIT_LOOK: f32 = 15.0;

#[derive(Clone, Debug)]
pub struct Line {
    pub scored_until: usize,
    pub inputs: Timeline,
    pub score: Score,
    pub trail: Vec<[f32; 3]>,
    pub made_by: Option<Move>,
    pub id: usize,
    pub placement: Option<Placement>,
    pub events: Events,
    pub end: Body,
    pub marks: Vec<Arc<Mark>>,
}

impl Line {
    // Edits after the last scored tick can still win on the press-count tie-break.
    fn rescore(&self, mut controls: Vec<Controls>, p: &Problem) -> Judged {
        let mut score = self.score.clone();
        score.set_presses(presses(&controls[p.range.clone()]));
        crate::target::pad_controls(&mut controls, p.until);
        Judged {
            scored_until: self.scored_until,
            controls,
            score,
            trail: self.trail.clone(),
            events: self.events,
            end: self.end,
            marks: self.marks.clone(),
        }
    }

    fn resume(&self, k: usize) -> Option<Resume<'_>> {
        let i = self.marks.iter().rposition(|m| m.k <= k)?;
        Some((&self.marks[..=i], &self.trail))
    }
}

pub struct Progress<'a> {
    pub initial: &'a Score,
    pub tries: usize,
    pub lines: &'a [Line],
    pub latest: &'a [(Vec<[f32; 3]>, bool)],
    pub moves: [(Move, MoveStats); MOVES.len()],
}

struct Tried {
    child: Result<Option<(Judged, Option<Placement>)>>,
    made_by: Move,
    secs: f64,
}

struct Search {
    pool: Vec<Line>,
    scheduler: Scheduler,
    tries: usize,
}

impl Search {
    fn new(p: &Problem) -> Result<Self> {
        ensure!(!p.range.is_empty(), "the edit range must contain at least one tick");
        ensure!(p.start.controls.len() >= p.range.end, "the line must cover the range");
        p.constraints.validate()?;
        let first = p.judge(p.start.controls.clone(), p.placement.as_ref(), None)?;

        Ok(Self {
            pool: vec![line(p, first, None, 0, p.placement.clone())],
            scheduler: Scheduler::new(p),
            tries: 0,
        })
    }

    fn record(
        &mut self,
        p: &Problem,
        tried: Tried,
        latest: Option<&mut Vec<(Vec<[f32; 3]>, bool)>>,
    ) -> Result<bool> {
        self.tries += 1;

        let mut outcome = Outcome::Rejected;
        if let Some((judged, placement)) = tried.child? {
            let child = line(p, judged, Some(tried.made_by), self.tries, placement);
            let trail = latest.as_ref().map(|_| child.trail.clone());
            outcome = pool::insert(&mut self.pool, child);
            if let (Some(latest), Some(trail)) = (latest, trail) {
                latest.push((trail, outcome != Outcome::Rejected));
            }
        }
        self.scheduler.record(tried.made_by, tried.secs, outcome);
        Ok(outcome != Outcome::Rejected)
    }
}

fn attempt(
    p: &Problem,
    pool: &[Line],
    schedule: &Schedule,
    fresh: Option<&AtomicUsize>,
    tried: Option<&[Arc<workers::TriedEdits>]>,
    rng: &mut StdRng,
    stop: &AtomicBool,
) -> Tried {
    let index = rng.random_range(0..pool.len()).min(rng.random_range(0..pool.len()));
    let parent = &pool[index];
    let choice = schedule.choose(&p.target, parent.placement.as_ref(), fresh, rng);
    let mut made_by = choice.kind();
    let began = Instant::now();
    let child = try_move(p, parent, choice, tried.map(|t| t[index].as_ref()), &mut made_by, rng, stop);
    Tried { child, made_by, secs: began.elapsed().as_secs_f64() }
}

pub(crate) fn search_cell(p: &Problem, seed: u64, tries: usize, stop: &AtomicBool) -> Result<Line> {
    let mut search = Search::new(p)?;
    let mut rng = StdRng::seed_from_u64(seed);
    while search.tries < tries && !stop.load(Ordering::Relaxed) {
        let tried = attempt(p, &search.pool, &search.scheduler.schedule(None), None, None, &mut rng, stop);
        search.record(p, tried, None)?;
    }
    Ok(search.pool.swap_remove(0))
}

fn line(p: &Problem, j: Judged, made_by: Option<Move>, id: usize, placement: Option<Placement>) -> Line {
    let mut controls = j.controls;
    controls.truncate(p.start.controls.len().max(p.until));
    Line {
        scored_until: j.scored_until,
        inputs: Timeline { controls, actions: p.start.actions.clone(), t0: p.start.t0, seed: p.start.seed },
        score: j.score,
        trail: j.trail,
        made_by,
        id,
        placement,
        events: j.events,
        end: j.end,
        marks: j.marks,
    }
}

fn try_move(
    p: &Problem,
    parent: &Line,
    choice: Choice,
    tried: Option<&workers::TriedEdits>,
    made_by: &mut Move,
    rng: &mut StdRng,
    stop: &AtomicBool,
) -> Result<Option<(Judged, Option<Placement>)>> {
    let mut c = parent.inputs.controls.clone();
    let range = p.range.clone();
    const _: () = assert!(schedule::LOOKS.len() + 2 <= u8::BITS as usize);
    let claim = |k: usize, bit| tried.is_none_or(|t| t.claim(range.len(), k - range.start, bit));
    match choice {
        Choice::Drive { from_start, look } => {
            let k = if from_start { range.start } else { rng.random_range(range.clone()) };
            if claim(k, look) {
                return redrive(p, parent, c, k, schedule::LOOKS[look]);
            }
            *made_by = Move::Polish;
        }
        Choice::Beam { from_start, route } => {
            let k = if from_start { range.start } else { rng.random_range(range) };
            beam::rebuild(route, p, parent, &mut c, k, rng, stop)?;
        }
        Choice::Polish => {}
        Choice::Scribble => edits::scribble(&mut c, range, rng),
        Choice::Clean => {
            if !edits::clean(
                &mut c,
                range.clone(),
                |n| rng.random_range(0..n),
                |k, brake| claim(k, schedule::LOOKS.len() + usize::from(brake)),
            ) && tried.is_some()
            {
                *made_by = Move::Polish;
            }
        }
        Choice::Turn(original) => {
            let placement = edits::turn_car(original, rng);
            if placement.pose == original.pose {
                return Ok(None);
            }
            let judged = p.evaluate(c, Some(&placement), None, None)?;
            return Ok(Some((judged, Some(placement))));
        }
    }
    if *made_by == Move::Polish {
        let k = rng.random_range(p.range.clone());
        edits::polish(&mut c, p.range.clone(), k, rng);
    }
    let original = &parent.inputs.controls;
    p.constraints.apply(original, &mut c, p.range.clone());
    let Some(first) = p.range.clone().find(|&k| c[k] != original[k]) else { return Ok(None) };
    let judged = if first >= parent.scored_until {
        parent.rescore(c, p)
    } else {
        p.evaluate(c, parent.placement.as_ref(), parent.resume(first), None)?
    };
    Ok(Some((judged, parent.placement.clone())))
}

fn redrive(
    p: &Problem,
    parent: &Line,
    c: Vec<Controls>,
    k: usize,
    look: f32,
) -> Result<Option<(Judged, Option<Placement>)>> {
    let mut driver = match &p.target {
        Target::Route(r) => Driver::toward(r, look),
        Target::Moment { .. } => {
            let mut d = Driver::along(&parent.trail, look);
            d.near = k.saturating_sub(p.range.start).min(parent.trail.len().saturating_sub(1));
            d
        }
    };
    let mut drive = |j: usize, body: Body, goal: usize, original: Controls| {
        if j < k { original } else { p.constraints.shape(j, driver.controls(body, goal), original) }
    };
    let judged = if let Target::Route(r) = &p.target
        && r.exit.is_none()
        && k >= parent.scored_until
    {
        let mut c = c;
        for j in k..p.range.end {
            c[j] = drive(j, parent.end, r.goals.len(), c[j]);
        }
        parent.rescore(c, p)
    } else {
        p.evaluate(c, parent.placement.as_ref(), parent.resume(k), Some(&mut drive))?
    };
    if judged.controls[k..p.range.end] == parent.inputs.controls[k..p.range.end] {
        return Ok(None);
    }
    Ok(Some((judged, parent.placement.clone())))
}
#[cfg(test)]
mod tests {
    use super::*;

    use crate::target::Route;
    #[test]
    #[ignore = "local packs and TMX 54999; run under nice"]
    fn generated_inputs_replay_exactly_before_and_after_the_last_goal() {
        use crate::goal::Goal;
        let data = std::path::PathBuf::from(std::env::var_os("GBX_TEST_DATA").unwrap());
        let packs = gearbox_packs::install::Game::locate(None).unwrap().packs;
        let mut n =
            crate::session::open(&packs, &data.join("tmx/kacky/54999_uberbug.Map.Gbx"), None).unwrap();
        while n.race_ms() < 0 {
            n.step(Controls::default());
        }
        let origin = n.save();
        let c = Controls { gas: 1.0, steer: 0.12, brake: 0.0 };
        for _ in 0..110 {
            n.step(c);
        }
        let goal = Goal::Point { point: Body::from(n.body()).position(), radius: 0.2 };
        let exit = Goal::Point { point: [780.0, 30.0, 900.0], radius: 3.0 };
        let route = Route {
            goals: vec![goal],
            conditions: Vec::new(),
            judges: Vec::new(),
            exit: Some(exit),
            fields: None,
        };
        let mut start = Timeline::blank(0);
        start.seed = n.seed;
        start.controls = vec![c; 220];
        let mut p = Problem {
            origin: &origin,
            target: Target::Route(route),
            start,
            range: 0..220,
            until: 220,
            constraints: Constraints {
                fixed: [true, false, false],
                locked: vec![128..140],
                digital_steer: true,
                ..Default::default()
            },
            placement: None,
        };
        let mut no_exit = p.target.clone();
        if let Target::Route(route) = &mut no_exit {
            route.exit = None;
        }
        for target in
            [p.target.clone(), no_exit, Target::Moment { aim: crate::aim::Aim::fastest(), at_ms: 2200 }]
        {
            p.target = target;
            let moment = matches!(p.target, Target::Moment { .. });
            let parent = Search::new(&p).unwrap().pool.remove(0);
            if !moment {
                assert!(parent.score.reached());
                if matches!(&p.target, Target::Route(r) if r.exit.is_some()) {
                    assert_eq!(parent.marks.last().unwrap().tracker().unwrap().times().len(), 1);
                } else {
                    assert!(parent.scored_until <= 110);
                    let mut tail = parent.inputs.controls.clone();
                    tail[parent.scored_until].brake = 1.0;
                    let rescored = parent.rescore(tail.clone(), &p);
                    assert_ne!(rescored.score, parent.score);
                    assert_eq!(rescored.score, p.judge(tail, None, None).unwrap().score);
                }
            }
            if moment {
                for (threads, limit) in [(1, 1), (4, 2), (3, 17)] {
                    let mut count = 0;
                    optimize_with_limit(&p, threads, 1, Some(limit), |progress| {
                        assert_eq!(progress.initial, &parent.score);
                        assert!(progress.tries <= limit);
                        count = progress.tries;
                        true
                    })
                    .unwrap();
                    assert_eq!(count, limit);
                }
            }
            for k in [0, 68, 122, 173] {
                let (generated, _) =
                    redrive(&p, &parent, parent.inputs.controls.clone(), k, 9.0).unwrap().unwrap();
                assert_eq!(&generated.controls[..k], &p.start.controls[..k]);
                assert_eq!(&generated.controls[128..140], &p.start.controls[128..140]);
                assert!(generated.controls[..220].iter().all(|v| v.gas == c.gas));
                let replay = p.judge(generated.controls[..220].to_vec(), None, None).unwrap();
                assert_eq!(generated.scored_until, replay.scored_until);
                assert_eq!(generated.score, replay.score);
                assert_eq!(generated.controls, replay.controls);
                assert_eq!(generated.trail, replay.trail);
                assert_eq!(generated.events, replay.events);
                assert_eq!(generated.end.0.map(f32::to_bits), replay.end.0.map(f32::to_bits));
                if !moment && k > 110 {
                    assert!(Arc::ptr_eq(generated.marks.last().unwrap(), parent.marks.last().unwrap()));
                }
            }
        }
    }
}
