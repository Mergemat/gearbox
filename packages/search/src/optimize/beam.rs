use std::sync::atomic::{AtomicBool, Ordering};

use anyhow::Result;
use gearbox_engine::{Controls, Savestate, Session};
use rand::{Rng, RngExt};

use super::{Line, Problem};
use crate::Body;
use crate::target::{Route, Score, Tracker};

const BEAM_ACTIONS: usize = 11;
const BEAM_WIDTH: usize = 12;
const BEAM_CHUNK: usize = 10;
const REBUILD_TICKS: usize = 400;

pub(super) fn relative_cost_weight(p: &Problem) -> f64 {
    let rollout = p.until - p.range.start;
    let beam = p.range.len().min(REBUILD_TICKS) * (BEAM_ACTIONS + 1) * BEAM_WIDTH;
    rollout as f64 / (rollout as f64 + beam as f64)
}

fn reach(p: &Problem, route: &Route, parent: &Line, k: usize) -> Result<Option<(Session, Tracker)>> {
    let (mut n, mut t) = match parent.resume(k).and_then(|r| r.0.last()) {
        Some(m) => {
            (m.state().fork(), m.tracker().ok_or_else(|| anyhow::anyhow!("expected a route mark"))?.clone())
        }
        None => {
            let n = p.native(parent.placement.as_ref())?;
            let mut t = Tracker::default();
            if let Some(b) = n.try_body() {
                t.observe(route, &n, Body::from(b));
            }
            (n, t)
        }
    };
    for j in p.start.tick(n.race_ms())?..k {
        if t.done(route) {
            return Ok(None);
        }
        n.step(parent.inputs.controls[j]);
        let Some(b) = n.try_body() else { return Ok(None) };
        t.observe(route, &n, Body::from(b));
    }
    Ok(Some((n, t)))
}

pub(super) fn rebuild(
    route: &Route,
    p: &Problem,
    parent: &Line,
    c: &mut [Controls],
    k: usize,
    rng: &mut impl Rng,
    stop: &AtomicBool,
) -> Result<()> {
    let Some((mut n, t)) = reach(p, route, parent, k)? else { return Ok(()) };
    if t.done(route) {
        return Ok(());
    }
    let end = (k + REBUILD_TICKS).min(p.range.end);
    let jitter = rng.random_range(-0.25..=0.25f32);
    let steers = [-1.0, -0.5, 0.0, 0.5, 1.0].map(|s: f32| (s + jitter).clamp(-1.0, 1.0));
    let mut actions: Vec<Controls> =
        steers.iter().map(|&steer| Controls { gas: 1.0, brake: 0.0, steer }).collect();
    actions.extend(steers.iter().map(|&steer| Controls { gas: 0.0, brake: 1.0, steer }));
    actions.push(Controls::default());
    debug_assert_eq!(actions.len(), BEAM_ACTIONS);
    struct Node {
        state: Savestate,
        t: Tracker,
        line: Vec<Controls>,
    }
    let mut beam = vec![Node { state: n.save(), t, line: Vec::new() }];
    let mut j = k;
    let mut finished: Option<(Score, Vec<Controls>)> = None;
    while j < end && !beam.is_empty() && finished.is_none() {
        let len = BEAM_CHUNK.min(end - j);
        let mut kids: Vec<(Score, usize, usize, Key)> = Vec::new();
        for (si, node) in beam.iter().enumerate() {
            if stop.load(Ordering::Relaxed) {
                return Ok(());
            }
            for (ai, a) in actions.iter().enumerate() {
                n.restore(&node.state);
                let Some((t, body, steps)) = step_chunk(&mut n, route, &node.t, *a, len) else { continue };
                let score = route.rank(&t, &n, body);
                if t.done(route) {
                    if finished.as_ref().is_none_or(|f| score.quality_cmp(&f.0).is_gt()) {
                        let mut line = node.line.clone();
                        line.extend(std::iter::repeat_n(*a, steps));
                        finished = Some((score, line));
                    }
                    continue;
                }
                kids.push((score, si, ai, key(body)));
            }
        }
        if finished.is_some() {
            break;
        }
        kids.sort_by(|a, b| b.0.quality_cmp(&a.0).then((a.1, a.2).cmp(&(b.1, b.2))));
        let mut seen = std::collections::HashSet::new();
        let kept: Vec<_> = kids.into_iter().filter(|kid| seen.insert(kid.3)).take(BEAM_WIDTH).collect();
        let mut next = Vec::with_capacity(kept.len());
        for (_, si, ai, _) in kept {
            let node = &beam[si];
            n.restore(&node.state);
            let Some((t, _, _)) = step_chunk(&mut n, route, &node.t, actions[ai], len) else { continue };
            let mut line = node.line.clone();
            line.extend(std::iter::repeat_n(actions[ai], len));
            next.push(Node { state: n.save(), t, line });
        }
        beam = next;
        j += len;
    }
    let line = finished.map(|f| f.1).or_else(|| beam.into_iter().next().map(|b| b.line)).unwrap_or_default();
    c[k..k + line.len()].copy_from_slice(&line);
    Ok(())
}

fn step_chunk(
    n: &mut Session,
    route: &Route,
    t: &Tracker,
    a: Controls,
    len: usize,
) -> Option<(Tracker, Body, usize)> {
    let mut t = t.clone();
    for s in 0..len {
        n.step(a);
        let body = Body::from(n.try_body()?);
        if !body.0.iter().all(|v| v.is_finite()) {
            return None;
        }
        t.observe(route, n, body);
        if t.done(route) {
            return Some((t, body, s + 1));
        }
    }
    let body = Body::from(n.try_body()?);
    Some((t, body, len))
}

type Key = ([i32; 3], i32, i32);

fn key(b: Body) -> Key {
    let v = b.local_velocity();
    let speed = f64::from(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt() * 3.6;
    let r = b.rotation();
    let heading = f64::from(r[2]).atan2(f64::from(r[8])).to_degrees();
    (
        b.position().map(|x| (x / 2.0).floor() as i32),
        (heading / 15.0).floor() as i32,
        (speed / 5.0).floor() as i32,
    )
}
