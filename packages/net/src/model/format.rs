use super::*;
use crate::layers::Reader;
use anyhow::{Context, Result, ensure};
use std::path::Path;

impl Net {
    pub fn load(path: &Path) -> Result<Self> {
        Self::read(&std::fs::read(path).with_context(|| format!("reading {}", path.display()))?)
            .with_context(|| format!("loading {}", path.display()))
    }

    pub fn read(bytes: &[u8]) -> Result<Self> {
        Self::read_with(bytes, Decode::environment())
    }

    pub(super) fn read_with(bytes: &[u8], decode: Decode) -> Result<Self> {
        let mut r = Reader::new(bytes);
        ensure!(r.word()?.to_le_bytes() == *MAGIC, "not a network file");
        let format = r.word()?;
        ensure!(
            matches!(format, FORMAT | FORMAT_RESPAWN | FORMAT_IMAGES | FORMAT_PLAN | FORMAT_GRAPH),
            "network file format {format}, this build reads {FORMAT} to {FORMAT_GRAPH}"
        );
        let version = r.word()?;
        let expected = observe::len(version).with_context(|| {
            format!("network was trained on observation version {version}, this build has 8 to 13")
        })?;
        let [len] = r.words()?;
        ensure!(
            len == expected || (version == 12 && observe::dots(len).is_some()),
            "network reads {len} observations, version {version} has {expected}"
        );
        let plan = match format {
            FORMAT_GRAPH => match r.words()? {
                [HEAD_BINS] => false,
                [HEAD_PLAN] => true,
                [head] => anyhow::bail!("network head {head}, this build reads 0 (bins) and 1 (plan)"),
            },
            _ => format == FORMAT_PLAN,
        };
        let (mut head, plan_respawns) = if plan {
            let [respawns, hold, components] = r.words()?;
            ensure!(respawns <= 1, "invalid respawn flag {respawns}");
            ensure!(hold > 0 && hold <= 10_000, "invalid longest hold {hold}");
            ensure!(components > 0 && components <= 16, "invalid steer component count {components}");
            let given = Vec::new();
            (Head::Plan { hold: hold as u32, components: components as u32, given, decode }, respawns == 1)
        } else {
            let [period, steers] = r.words()?;
            ensure!(period > 0, "network has no decision period");
            ensure!(
                steers == STEER.len(),
                "network has {steers} steering bins, this build has {}",
                STEER.len()
            );
            ensure!(r.floats(steers)? == STEER, "network steering bins differ from {STEER:?}");
            (Head::Bins { period: period as u32 }, false)
        };
        let (network, outputs) = if format == FORMAT_GRAPH {
            let graph = Graph::read(&mut r, len)?;
            let outputs = graph.outputs();
            (Network::Graph(graph), outputs)
        } else {
            let (network, outputs) = Sequential::read(&mut r, format, version, len)?;
            (Network::Sequential(network), outputs)
        };
        let respawns = match &mut head {
            Head::Plan { hold, given, .. } => {
                *given = r.floats(HOLD_GIVEN * *hold as usize)?;
                plan_respawns
            }
            Head::Bins { .. } => match format {
                FORMAT_IMAGES | FORMAT_GRAPH => outputs == OUTPUTS + RESPAWNS,
                _ => format == FORMAT_RESPAWN,
            },
        };
        r.finish()?;
        let net = Self { format, version, inputs: len, head, network, respawns };
        ensure!(
            outputs == net.outputs_len(),
            "format {format} network gives {outputs} outputs, expected {}",
            net.outputs_len()
        );
        Ok(net)
    }

    fn outputs_len(&self) -> usize {
        let head = match &self.head {
            Head::Bins { .. } => OUTPUTS,
            Head::Plan { hold, components, .. } => (hold + 3 * components + 2) as usize,
        };
        head + if self.respawns { RESPAWNS } else { 0 }
    }

    pub fn write(&self) -> Vec<u8> {
        let mut out = MAGIC.to_vec();
        let mut words = vec![self.format, self.version, self.inputs as u32];
        if matches!(self.network, Network::Graph(_)) {
            words.push(if self.period().is_some() { HEAD_BINS } else { HEAD_PLAN } as u32);
        }
        match &self.head {
            Head::Bins { period } => words.extend([*period, STEER.len() as u32]),
            Head::Plan { hold, components, .. } => {
                words.extend([u32::from(self.respawns), *hold, *components])
            }
        }
        out.extend(words.iter().flat_map(|w| w.to_le_bytes()));
        if let Head::Bins { .. } = self.head {
            out.extend(STEER.iter().flat_map(|v| v.to_le_bytes()));
        }
        match &self.network {
            Network::Graph(graph) => graph.write(&mut out),
            Network::Sequential(network) => network.write(&mut out, self.format),
        }
        if let Head::Plan { given, .. } = &self.head {
            out.extend(given.iter().flat_map(|v| v.to_le_bytes()));
        }
        out
    }
}
