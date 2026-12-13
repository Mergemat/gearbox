mod format;
mod sequential;

use gearbox_engine::{Controls, Session};
use sequential::Sequential;

use crate::chart::Chart;
use crate::graph::{Graph, Memory};
use crate::ground::Ground;
use crate::observe;

const MAGIC: &[u8; 4] = b"GNET";
pub const FORMAT: u32 = 5;
pub const FORMAT_RESPAWN: u32 = 6;
pub const FORMAT_IMAGES: u32 = 7;
pub const FORMAT_PLAN: u32 = 8;
pub const FORMAT_GRAPH: u32 = 9;
const HEAD_BINS: usize = 0;
const HEAD_PLAN: usize = 1;
pub const HOLD: u32 = 100;
pub const COMPONENTS: u32 = 2;
pub const HOLD_GIVEN: usize = 4;
pub const PERIOD: u32 = 5;
pub const STEER: [f32; 11] = [-1.0, -0.65, -0.4, -0.2, -0.08, 0.0, 0.08, 0.2, 0.4, 0.65, 1.0];
pub const OUTPUTS: usize = STEER.len() + 2;
pub const RESPAWNS: usize = 3;

#[derive(Clone, Debug)]
enum Network {
    Graph(Graph),
    Sequential(Sequential),
}

#[derive(Clone, Debug, PartialEq)]
enum Head {
    Bins { period: u32 },
    Plan { hold: u32, components: u32, given: Vec<f32>, decode: Decode },
}

#[derive(Clone, Debug)]
pub struct Net {
    format: u32,
    version: u32,
    inputs: usize,
    head: Head,
    network: Network,
    respawns: bool,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Verdict {
    pub steer_logits: [f32; STEER.len()],
    pub gas: f32,
    pub brake: f32,
    pub respawn_logits: [f32; RESPAWNS],
}

#[derive(Clone, Debug, PartialEq)]
pub struct Plan {
    pub controls: Vec<Controls>,
    pub respawn: Respawn,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Respawn {
    None,
    Moving,
    Standing,
}

impl Respawn {
    pub const ALL: [Respawn; RESPAWNS] = [Respawn::None, Respawn::Moving, Respawn::Standing];
}

fn argmax(values: &[f32]) -> usize {
    (0..values.len()).fold(0, |best, i| if values[i] > values[best] { i } else { best })
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Decode {
    mean_steer: bool,
    max_hold: usize,
}

impl Decode {
    fn environment() -> Self {
        Self {
            mean_steer: std::env::var("PILOT_STEER").is_ok_and(|v| v == "mean"),
            max_hold: std::env::var("PILOT_MAX_HOLD").ok().and_then(|v| v.parse().ok()).unwrap_or(usize::MAX),
        }
    }
}

impl Verdict {
    pub fn steer_bin(&self) -> usize {
        argmax(&self.steer_logits)
    }

    pub fn controls(&self) -> Controls {
        Controls {
            steer: STEER[self.steer_bin()],
            gas: f32::from(self.gas > 0.0),
            brake: f32::from(self.brake > 0.0),
        }
    }

    pub fn respawn(&self) -> Respawn {
        Respawn::ALL[argmax(&self.respawn_logits)]
    }
}

impl Net {
    pub fn widen(&self) -> Self {
        let mut net = self.clone();
        if self.version == 8
            && let Network::Sequential(network) = &mut net.network
        {
            net.version = 9;
            net.inputs = observe::LEN_V9;
            network.widen();
        }
        net
    }

    fn graph(&self) -> Option<&Graph> {
        match &self.network {
            Network::Graph(graph) => Some(graph),
            Network::Sequential(_) => None,
        }
    }

    pub fn respawns(&self) -> bool {
        self.respawns
    }

    pub fn version(&self) -> u32 {
        self.version
    }

    pub fn inputs(&self) -> usize {
        self.inputs
    }

    pub fn period(&self) -> Option<u32> {
        match self.head {
            Head::Bins { period } => Some(period),
            Head::Plan { .. } => None,
        }
    }

    pub fn hold(&self) -> Option<u32> {
        match &self.head {
            Head::Bins { .. } => None,
            Head::Plan { hold, .. } => Some(*hold),
        }
    }

    /// A planning head's mixture components and the (4, hold) weights its hold logits take from the held controls.
    pub fn plan_head(&self) -> Option<(u32, &[f32])> {
        match &self.head {
            Head::Bins { .. } => None,
            Head::Plan { components, given, .. } => Some((*components, given)),
        }
    }

    pub fn reads_chart(&self) -> bool {
        self.graph().is_some_and(Graph::reads_chart)
    }

    pub fn prepare(&self, chart: &Chart) -> Option<Memory> {
        self.graph().filter(|graph| graph.reads_chart()).map(|graph| graph.prepare(chart))
    }

    pub fn reads_tokens(&self) -> bool {
        self.graph().is_some_and(Graph::reads_tokens)
    }

    pub fn prepare_tokens(&self, tokens: std::sync::Arc<crate::tokens::Tokens>) -> Option<Memory> {
        self.graph().filter(|graph| graph.reads_tokens()).map(|graph| graph.prepare_tokens(tokens))
    }

    pub fn memory(&self, ground: &Ground, session: &Session) -> Option<Memory> {
        let graph = self.graph()?;
        if graph.reads_tokens() {
            return Some(graph.prepare_tokens(std::sync::Arc::new(ground.tokens(session).clone())));
        }
        graph.reads_chart().then(|| graph.prepare(ground.chart(session)))
    }

    pub fn plan(&self, observation: &[f32]) -> Plan {
        self.plan_with(observation, None)
    }

    pub fn plan_with(&self, observation: &[f32], memory: Option<&Memory>) -> Plan {
        self.plan_from(&self.outputs_with(observation, memory))
    }

    /// The plan for outputs already computed (`outputs_with`), so a caller that keeps them evaluates once.
    pub fn plan_from(&self, x: &[f32]) -> Plan {
        let Head::Plan { hold, components, given, decode } = &self.head else {
            let verdict = self.verdict(x);
            let period = self.period().unwrap_or(PERIOD) as usize;
            return Plan { controls: vec![verdict.controls(); period], respawn: verdict.respawn() };
        };
        let (h, c) = (*hold as usize, *components as usize);
        let steer = if decode.mean_steer {
            let top = x[h..h + c].iter().copied().fold(f32::NEG_INFINITY, f32::max);
            let w: Vec<f32> = x[h..h + c].iter().map(|l| (l - top).exp()).collect();
            let total: f32 = w.iter().sum();
            (0..c).map(|i| w[i] * x[h + c + i].clamp(-1.0, 1.0)).sum::<f32>() / total
        } else {
            x[h + c + argmax(&x[h..h + c])].clamp(-1.0, 1.0)
        };
        let pedals = h + 3 * c;
        let controls = Controls {
            steer,
            gas: f32::from(u8::from(x[pedals] > 0.0)),
            brake: f32::from(u8::from(x[pedals + 1] > 0.0)),
        };
        let features = [controls.steer, controls.steer.abs(), controls.gas, controls.brake];
        let logits: Vec<f32> = (0..h)
            .map(|i| features.iter().enumerate().fold(x[i], |sum, (j, f)| sum + f * given[j * h + i]))
            .collect();
        let respawn = match self.respawns {
            true => Respawn::ALL[argmax(&x[pedals + 2..pedals + 2 + RESPAWNS])],
            false => Respawn::None,
        };
        Plan { controls: vec![controls; (argmax(&logits) + 1).min(decode.max_hold)], respawn }
    }

    pub fn eval(&self, observation: &[f32]) -> Verdict {
        self.eval_with(observation, None)
    }

    pub fn eval_with(&self, observation: &[f32], memory: Option<&Memory>) -> Verdict {
        assert!(self.period().is_some(), "a planning network has no single verdict");
        self.verdict(&self.outputs_with(observation, memory))
    }

    fn verdict(&self, x: &[f32]) -> Verdict {
        Verdict {
            steer_logits: std::array::from_fn(|i| x[i]),
            gas: x[STEER.len()],
            brake: x[STEER.len() + 1],
            respawn_logits: match self.respawns {
                true => std::array::from_fn(|i| x[OUTPUTS + i]),
                false => [0.0, f32::NEG_INFINITY, f32::NEG_INFINITY],
            },
        }
    }

    pub fn outputs(&self, observation: &[f32]) -> Vec<f32> {
        self.outputs_with(observation, None)
    }

    pub fn outputs_with(&self, observation: &[f32], memory: Option<&Memory>) -> Vec<f32> {
        assert!(observation.len() >= self.inputs(), "observation length");
        let observation = &observation[..self.inputs];
        match &self.network {
            Network::Graph(graph) => graph.eval(observation, memory),
            Network::Sequential(network) => network.eval(observation),
        }
    }
}

#[cfg(test)]
mod tests;
