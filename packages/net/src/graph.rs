use anyhow::Result;

use std::sync::Arc;

use crate::chart::{self, Chart};
use crate::layers::{Conv, Dense, Reader};
use crate::tokens::{DESC, POSE, Tokens};

mod attention;
mod format;
pub const RELATIVE: usize = 4;

#[derive(Clone, Debug)]
struct Attend {
    query: usize,
    pose: usize,
    keys: usize,
    values: usize,
    heads: usize,
    relative_keys: Dense,
    relative_values: Dense,
}

#[derive(Clone, Debug)]
struct Cross {
    query: usize,
    keys: usize,
    values: usize,
    heads: usize,
    pose: usize,
    fine: usize,
    coarse: usize,
    relative_keys: Dense,
    relative_values: Dense,
}

struct CrossGeometry {
    turns: Vec<[f32; 2]>,
    poses: Vec<[f32; POSE]>,
    shapes: Vec<usize>,
}

#[derive(Clone, Debug)]
struct Embed {
    column: usize,
    table: Vec<f32>,
    dense: Dense,
}

#[derive(Clone, Debug)]
enum Op {
    Input { offset: usize },
    Chart,
    Normalize { source: usize, mean: Vec<f32>, std: Vec<f32> },
    Conv { source: usize, conv: Conv },
    Dense { source: usize, dense: Dense },
    Flatten { source: usize },
    Concat { sources: Vec<usize> },
    Add { left: usize, right: usize },
    LayerNorm { source: usize, gain: Vec<f32>, bias: Vec<f32>, epsilon: f32 },
    Relu { source: usize },
    Pool { source: usize },
    Attend(Box<Attend>),
    Select { source: usize, column: usize },
    OneHot { source: usize, column: usize, scale: f32 },
    Pieces { vocab: Vec<u64> },
    Embed { source: usize, embed: Box<Embed> },
    Cross(Box<Cross>),
}

#[derive(Clone, Debug)]
struct Program {
    ops: Vec<(Op, [usize; 3])>,
}

#[derive(Clone, Debug)]
pub struct Graph {
    memory: Program,
    tick: Program,
}

#[derive(Clone, Debug, Default)]
pub struct Memory {
    buffers: Vec<Vec<f32>>,
    tokens: Option<Arc<Tokens>>,
}

struct Map<'a> {
    chart: Option<&'a Chart>,
    tokens: Option<&'a Tokens>,
}

impl Program {
    fn run(&self, observation: &[f32], map: &Map<'_>, memory: Option<&Memory>) -> Vec<Vec<f32>> {
        let mut buffers: Vec<Vec<f32>> = Vec::with_capacity(self.ops.len());
        let mut cross_geometry = None;
        for (op, shape) in &self.ops {
            let size = shape.iter().product::<usize>();
            let value = match op {
                Op::Input { offset } => observation[*offset..*offset + size].to_vec(),
                Op::Chart => map.chart.map_or_else(|| vec![0.0; size], |chart| chart.image.clone()),
                Op::Normalize { source, mean, std } => buffers[*source]
                    .chunks_exact(mean.len())
                    .flat_map(|row| row.iter().zip(mean).zip(std).map(|((v, m), s)| (v - m) / s))
                    .collect(),
                Op::Conv { source, conv } => {
                    let [h, w, c] = self.ops[*source].1;
                    conv.apply(&buffers[*source], [h, w, c])
                }
                Op::Dense { source, dense } => {
                    let inputs = self.ops[*source].1[2];
                    let mut out = vec![0.0; buffers[*source].len() / inputs * dense.outputs];
                    for (x, y) in
                        buffers[*source].chunks_exact(inputs).zip(out.chunks_exact_mut(dense.outputs))
                    {
                        dense.apply(x, y);
                    }
                    out
                }
                Op::Flatten { source } => buffers[*source].clone(),
                Op::Concat { sources } => sources.iter().flat_map(|&s| buffers[s].iter().copied()).collect(),
                Op::Add { left, right } => {
                    buffers[*left].iter().zip(&buffers[*right]).map(|(a, b)| a + b).collect()
                }
                Op::LayerNorm { source, gain, bias, epsilon } => {
                    let n = gain.len();
                    let mut out = Vec::with_capacity(size);
                    for row in buffers[*source].chunks_exact(n) {
                        let mean = row.iter().sum::<f32>() / n as f32;
                        let variance = row.iter().map(|v| (v - mean) * (v - mean)).sum::<f32>() / n as f32;
                        let scale = 1.0 / (variance + epsilon).sqrt();
                        out.extend(
                            row.iter().zip(gain).zip(bias).map(|((v, g), b)| (v - mean) * scale * g + b),
                        );
                    }
                    out
                }
                Op::Relu { source } => buffers[*source].iter().map(|v| v.max(0.0)).collect(),
                Op::Pool { source } => {
                    let c = shape[2] / 2;
                    let rows = buffers[*source].chunks_exact(c);
                    let count = rows.len().max(1) as f32;
                    let mut sum = vec![0.0f32; c];
                    let mut most = vec![f32::NEG_INFINITY; c];
                    for row in rows {
                        for ((s, m), &v) in sum.iter_mut().zip(&mut most).zip(row) {
                            *s += v;
                            *m = m.max(v);
                        }
                    }
                    let most = most.into_iter().map(|m| if m == f32::NEG_INFINITY { 0.0 } else { m });
                    sum.iter().map(|s| s / count).chain(most).collect()
                }
                Op::Select { source, column } => {
                    let c = shape[2];
                    buffers[*source]
                        .chunks_exact(c)
                        .filter(|row| row[*column] != 0.0)
                        .flatten()
                        .copied()
                        .collect()
                }
                Op::OneHot { source, column, scale } => {
                    let c = self.ops[*source].1[2];
                    let classes = shape[2] + 1 - c;
                    let mut out = Vec::with_capacity(buffers[*source].len() / c * shape[2]);
                    for row in buffers[*source].chunks_exact(c) {
                        let index = (row[*column] * scale).round();
                        out.extend(row.iter().enumerate().filter(|&(k, _)| k != *column).map(|(_, v)| *v));
                        let at = out.len();
                        out.resize(at + classes, 0.0);
                        if index >= 0.0 && (index as usize) < classes {
                            out[at + index as usize] = 1.0;
                        }
                    }
                    out
                }
                Op::Attend(a) => match memory {
                    Some(memory) => a.apply(&buffers[a.query], &buffers[a.pose], memory),
                    None => vec![0.0; size],
                },
                Op::Pieces { vocab } => map.tokens.map_or_else(Vec::new, |tokens| pieces(vocab, tokens)),
                Op::Embed { source, embed } => {
                    let c = self.ops[*source].1[2];
                    let outputs = embed.dense.outputs;
                    let classes = embed.table.len() / outputs;
                    let mut out = vec![0.0; buffers[*source].len() / c * outputs];
                    let mut rest = vec![0.0; c - 1];
                    for (row, y) in buffers[*source].chunks_exact(c).zip(out.chunks_exact_mut(outputs)) {
                        let mut k = 0;
                        for (i, &v) in row.iter().enumerate() {
                            if i != embed.column {
                                rest[k] = v;
                                k += 1;
                            }
                        }
                        embed.dense.linear(&rest, y);
                        let index = row[embed.column].round();
                        if index >= 0.0 && (index as usize) < classes {
                            for (sum, &e) in y.iter_mut().zip(&embed.table[index as usize * outputs..]) {
                                *sum += e;
                            }
                        }
                        if embed.dense.relu {
                            for sum in y.iter_mut() {
                                *sum = sum.max(0.0);
                            }
                        }
                    }
                    out
                }
                Op::Cross(c) => match memory {
                    Some(memory) if memory.tokens.is_some() => {
                        let key = (c.pose, c.fine, c.coarse, c.relative_keys.outputs / c.heads / 2);
                        if cross_geometry.as_ref().is_none_or(|(cached, _)| *cached != key) {
                            cross_geometry =
                                Some((key, c.geometry(observation, memory.tokens.as_deref().unwrap())));
                        }
                        c.apply(&buffers[c.query], &cross_geometry.as_ref().unwrap().1, memory)
                    }
                    _ => vec![0.0; size],
                },
            };
            buffers.push(value);
        }
        buffers
    }
}

impl Graph {
    pub(crate) fn outputs(&self) -> usize {
        self.tick.ops.last().map_or(0, |op| op.1.iter().product())
    }

    pub(crate) fn reads_chart(&self) -> bool {
        self.tick.ops.iter().any(|op| matches!(op.0, Op::Attend(_)))
    }

    pub(crate) fn reads_tokens(&self) -> bool {
        self.tick.ops.iter().any(|op| matches!(op.0, Op::Cross(_)))
    }

    pub(crate) fn prepare(&self, chart: &Chart) -> Memory {
        Memory {
            buffers: self.memory.run(&[], &Map { chart: Some(chart), tokens: None }, None),
            tokens: None,
        }
    }

    pub(crate) fn prepare_tokens(&self, tokens: Arc<Tokens>) -> Memory {
        let buffers = self.memory.run(&[], &Map { chart: None, tokens: Some(&tokens) }, None);
        Memory { buffers, tokens: Some(tokens) }
    }

    pub(crate) fn eval(&self, observation: &[f32], memory: Option<&Memory>) -> Vec<f32> {
        self.tick.run(observation, &Map { chart: None, tokens: None }, memory).pop().unwrap_or_default()
    }
}

fn pieces(vocab: &[u64], tokens: &Tokens) -> Vec<f32> {
    let index: std::collections::HashMap<u64, usize> =
        vocab.iter().enumerate().map(|(i, &k)| (k, i)).collect();
    let mut out = Vec::with_capacity(tokens.keys.len() * (1 + DESC));
    for (s, (key, desc)) in tokens.keys.iter().zip(&tokens.descs).enumerate() {
        let id =
            if s >= tokens.shapes { vocab.len() + 1 } else { index.get(key).copied().unwrap_or(vocab.len()) };
        out.push(id as f32);
        out.extend(desc);
    }
    out
}
