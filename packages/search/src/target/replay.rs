use anyhow::{Context, Result, ensure};
use gearbox_engine::{Controls, Session};
use std::sync::Arc;

use super::{Carry, EXIT_TICKS, History, Inputs, Judged, Mark, Route, Score, Span, Tracker};
use crate::Body;
use crate::drive::Driver;
use crate::goal::Goal;
use crate::tricks::Events;

enum Stop {
    Ran,
    Reached(usize),
    Lost,
}

fn walk(
    n: &mut Session,
    route: &Route,
    t: &mut Tracker,
    history: &mut History,
    span: Span,
    from: usize,
    inputs: &mut Inputs,
) -> Stop {
    if t.done(route) {
        return Stop::Reached(from);
    }
    for k in from..span.until {
        if k < span.end {
            history.mark(n, k, span, || Carry::Route(t.clone()));
        }
        let Some(state) = n.try_body() else { return Stop::Lost };
        n.step(inputs.next(k, Body::from(state), t.times().len()));
        let Some(state) = n.try_body() else { return Stop::Lost };
        let body = Body::from(state);
        if !body.0.iter().all(|v| v.is_finite()) {
            return Stop::Lost;
        }

        if k >= span.from {
            history.trail.push(body.position());
        }
        t.observe(route, n, body);
        if t.done(route) {
            return Stop::Reached(k + 1);
        }
    }
    Stop::Ran
}

pub(super) fn judge(
    n: &mut Session,
    mut inputs: Inputs,
    route: &Route,
    span: Span,
    k0: usize,
    look: f32,
    mut history: History,
) -> Result<Judged> {
    let mut t = match history.marks.last() {
        Some(m) => {
            let t = m.tracker().context("cannot resume a route from a moment mark")?;
            ensure!(t.times().len() <= route.goals.len(), "resume mark exceeds the route");
            t.clone()
        }
        None => {
            let mut t = Tracker::default();
            t.observe(route, n, Body::from(n.body()));
            t
        }
    };
    let stop = walk(n, route, &mut t, &mut history, span, k0, &mut inputs);
    let end = n.try_body().map_or(Body([0.0; 22]), Body::from);
    let mut score = match stop {
        Stop::Lost => route.lost(&t),
        _ => route.rank(&t, n, end),
    };
    let mut scored_until = span.until;
    if let Stop::Reached(k) = stop {
        if let Some(goal) = &route.exit {
            let (exit_ms, until) =
                exit(n, route, goal, &mut inputs, k, look, &t, &mut history.marks, history.trail.len());
            scored_until = until;
            if let Score::Route { exit_ms: e, key, eta_ms: last, .. } = &mut score {
                (*e, *key) = (Some(exit_ms), *key - *last + exit_ms);
            }
        } else {
            scored_until = k;
            // Without another goal, the route driver holds full gas straight
            // ahead. Only the tick and input constraints can change its output.
            if inputs.drive.is_some() {
                for j in k..inputs.end {
                    inputs.next(j, end, route.goals.len());
                }
            }
        }
    }
    Ok(history.finish(inputs, score, Events::default(), end, scored_until))
}

fn exit(
    n: &mut Session,
    route: &Route,
    goal: &Goal,
    inputs: &mut Inputs,
    k: usize,
    look: f32,
    t: &Tracker,
    marks: &mut Vec<Arc<Mark>>,
    trail: usize,
) -> (f64, usize) {
    let i = route.goals.len();
    let run = |n: &mut Session, next: &mut dyn FnMut(usize, Body) -> Controls| -> (f64, usize) {
        let mut previous = n.try_body().map(|b| Body::from(b).position());
        for j in k..k + EXIT_TICKS {
            let Some(state) = n.try_body() else { return (f64::INFINITY, j) };
            n.step(next(j, Body::from(state)));
            let Some(state) = n.try_body() else { return (f64::INFINITY, j + 1) };
            let body = Body::from(state);
            if let Some(t) = goal.touched(n, body, previous) {
                return (f64::from(t), j + 1);
            }
            previous = Some(body.position());
        }
        (n.try_body().map_or(f64::INFINITY, |b| route.eta(i, n, Body::from(b))), k + EXIT_TICKS)
    };
    let cached = marks.last().and_then(|m| match &m.carry {
        Carry::Exit { look: old, driven, .. } if m.k == k && *old == look => Some((m.clone(), *driven)),
        _ => None,
    });
    let (crossing, driven) = cached.unwrap_or_else(|| {
        let state = n.save();
        let mut driver = Driver::toward(route, look);
        let (driven, _) = run(n, &mut |_, body| driver.controls(body, i));
        n.restore(&state);
        let carry = Carry::Exit { tracker: t.clone(), look, driven };
        let crossing = Arc::new(Mark { k, state, carry, trail });
        if k < inputs.end {
            if marks.last().is_some_and(|m| m.k == k) {
                marks.pop();
            }
            marks.push(crossing.clone());
        }
        (crossing, driven)
    });
    let (own, end) = run(n, &mut |j, body| inputs.next(j, body, i));
    inputs.finish(n, end, i);
    n.restore(&crossing.state);
    (own.min(driven), end)
}
