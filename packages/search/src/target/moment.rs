use std::ops::Range;

use super::{Carry, History, Inputs, Judged, Score, Span};
use crate::Body;
use crate::aim::{Aim, State, Verdict};
use crate::tricks::{Detector, Observation};
use anyhow::{Result, bail};
use gearbox_engine::Session;

#[derive(Clone, Default)]
pub(super) struct Moment {
    detector: Detector,
    sample: Option<Sample>,
}

#[derive(Clone, Copy)]
struct Sample {
    best: Verdict,
    last: Verdict,
    body: Body,
}

pub(super) fn judge(
    n: &mut Session,
    mut inputs: Inputs,
    aim: &Aim,
    ticks: Range<usize>,
    span: Span,
    mut history: History,
) -> Result<Judged> {
    let mut moment = match history.marks.last().map(|m| &m.carry) {
        Some(Carry::Moment(m)) => m.clone(),
        Some(_) => bail!("cannot resume a moment from a route mark"),
        None => Moment::default(),
    };
    let lost = Score::Moment { held: false, value: f64::NEG_INFINITY, tie: f64::NEG_INFINITY, presses: 0 };
    let at = ticks.end;
    for k in ticks {
        history.mark(n, k, span, || Carry::Moment(moment.clone()));
        let control = if inputs.drive.is_some()
            && let Some(body) = n.try_body()
        {
            inputs.next(k, Body::from(body), 0)
        } else {
            inputs.controls[k]
        };
        n.step(control);
        let Some(state) = n.try_body() else {
            return Ok(history.finish(inputs, lost, moment.detector.events, Body([0.0; 22]), k + 1));
        };
        let body = Body::from(state);
        if k >= span.from {
            history.trail.push(body.position());
        }
        let observation = Observation::read(n, body);
        moment.detector.observe(observation);
        let last = aim.judge(&State { body, observation, events: &moment.detector.events });
        let best = moment.sample.map_or(last, |s| if last.cmp(&s.best).is_gt() { last } else { s.best });
        moment.sample = Some(Sample { best, last, body });
    }
    let end = moment.sample.map_or_else(|| Body::from(n.body()), |s| s.body);
    let score = moment.sample.map_or(lost, |s| {
        let v = match aim.judged {
            crate::aim::Judged::Best => s.best,
            crate::aim::Judged::End => s.last,
        };
        Score::Moment { held: v.held, value: v.value, tie: v.tie, presses: 0 }
    });
    inputs.finish(n, at, 0);
    Ok(history.finish(inputs, score, moment.detector.events, end, at))
}
