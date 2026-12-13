use super::*;
use crate::layers::{DenseEncoding, elements, floats, words};
use anyhow::{Context, bail, ensure};

const INPUT: u32 = 0;
const CHART: u32 = 1;
const NORMALIZE: u32 = 2;
const CONV: u32 = 3;
const DENSE: u32 = 4;
const FLATTEN: u32 = 5;
const CONCAT: u32 = 6;
const ADD: u32 = 7;
const LAYER_NORM: u32 = 8;
const RELU: u32 = 9;
const POOL: u32 = 10;
const ATTEND: u32 = 11;
const SELECT: u32 = 12;
const ONE_HOT: u32 = 13;
const PIECES: u32 = 14;
const EMBED: u32 = 15;
const CROSS: u32 = 16;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Rows {
    Fixed,
    Pieces,
    Selection { source: usize, column: usize },
}

impl Program {
    fn validate_rows(&self, memory: &[Rows]) -> Result<Vec<Rows>> {
        let mut rows = Vec::with_capacity(self.ops.len());
        for (op, _) in &self.ops {
            let kind = match op {
                Op::Chart | Op::Input { .. } | Op::Pool { .. } => Rows::Fixed,
                Op::Pieces { .. } => Rows::Pieces,
                Op::Select { source, column } => Rows::Selection { source: *source, column: *column },
                Op::Normalize { source, .. }
                | Op::Dense { source, .. }
                | Op::LayerNorm { source, .. }
                | Op::Relu { source }
                | Op::OneHot { source, .. }
                | Op::Embed { source, .. } => rows[*source],
                Op::Add { left, right } => {
                    ensure!(rows[*left] == rows[*right], "added buffers have different rows");
                    rows[*left]
                }
                Op::Conv { source, .. } | Op::Flatten { source } => {
                    ensure!(rows[*source] == Rows::Fixed, "operation requires a fixed-size input");
                    Rows::Fixed
                }
                Op::Concat { sources } => {
                    ensure!(
                        sources.iter().all(|&s| rows[s] == Rows::Fixed),
                        "concatenation requires fixed-size vectors"
                    );
                    Rows::Fixed
                }
                Op::Attend(a) => {
                    ensure!(
                        rows[a.query] == Rows::Fixed && rows[a.pose] == Rows::Fixed,
                        "attention requires a fixed query and pose"
                    );
                    ensure!(
                        memory[a.keys] == Rows::Fixed && memory[a.values] == Rows::Fixed,
                        "chart attention requires a fixed grid"
                    );
                    Rows::Fixed
                }
                Op::Cross(c) => {
                    ensure!(rows[c.query] == Rows::Fixed, "attention requires a fixed query");
                    ensure!(
                        memory[c.keys] == Rows::Pieces && memory[c.values] == Rows::Pieces,
                        "piece attention requires one row per piece"
                    );
                    Rows::Fixed
                }
            };
            rows.push(kind);
        }
        Ok(rows)
    }
}

impl Graph {
    pub(crate) fn read(r: &mut Reader<'_>, len: usize) -> Result<Self> {
        let memory = Program::read(r, None, 0)?;
        let tick = Program::read(r, Some(&memory), len)?;
        let map_rows = memory.validate_rows(&[])?;
        let rows = tick.validate_rows(&map_rows)?;
        ensure!(rows.last() == Some(&Rows::Fixed), "network output has a variable number of rows");
        Ok(Self { memory, tick })
    }

    pub(crate) fn write(&self, out: &mut Vec<u8>) {
        self.memory.write(out);
        self.tick.write(out);
    }
}

impl Program {
    fn read(r: &mut Reader<'_>, memory: Option<&Program>, len: usize) -> Result<Self> {
        let [count] = r.words()?;
        ensure!(count <= 256 && (count > 0 || memory.is_none()), "invalid operation count {count}");
        let mut ops: Vec<(Op, [usize; 3])> = Vec::with_capacity(count);
        for _ in 0..count {
            let shape_of = |ops: &[(Op, [usize; 3])], at: usize| {
                ops.get(at)
                    .map(|op| op.1)
                    .with_context(|| format!("operation reads buffer {at} before it exists"))
            };
            let kind = r.word()?;
            let op = match kind {
                INPUT => {
                    ensure!(memory.is_some(), "the per-race program reads the chart, not the observation");
                    let [offset, height, width, channels] = r.words()?;
                    let size = elements([height, width, channels])?;
                    ensure!(offset <= len && size <= len - offset, "input past the observation");
                    (Op::Input { offset }, [height, width, channels])
                }
                CHART => {
                    ensure!(memory.is_none(), "only the per-race program reads the chart");
                    (Op::Chart, [chart::SIDE, chart::SIDE, chart::CHANNELS])
                }
                NORMALIZE => {
                    let [source] = r.words()?;
                    let shape = shape_of(&ops, source)?;
                    let n = shape[2];
                    let (mean, std) = r.normalization(n)?;
                    (Op::Normalize { source, mean, std }, shape)
                }
                CONV => {
                    let [source] = r.words()?;
                    let shape = shape_of(&ops, source)?;
                    let conv = Conv::read(r, shape)?;
                    let out = conv.shape();
                    (Op::Conv { source, conv }, out)
                }
                DENSE => {
                    let [source] = r.words()?;
                    let [h, w, c] = shape_of(&ops, source)?;
                    let dense = Dense::read(r, c, DenseEncoding::Graph)?;
                    let out = [h, w, dense.outputs];
                    (Op::Dense { source, dense }, out)
                }
                FLATTEN => {
                    let [source] = r.words()?;
                    let [h, w, c] = shape_of(&ops, source)?;
                    (Op::Flatten { source }, [1, 1, h * w * c])
                }
                CONCAT => {
                    let [n] = r.words()?;
                    ensure!(n > 0 && n <= 64, "invalid concatenation of {n}");
                    let sources = (0..n).map(|_| r.word().map(|w| w as usize)).collect::<Result<Vec<_>>>()?;
                    let mut total = 0usize;
                    for &source in &sources {
                        let [h, w, c] = shape_of(&ops, source)?;
                        ensure!(h == 1 && w == 1, "only vectors concatenate");
                        total = total.checked_add(c).context("concatenation size overflow")?;
                    }
                    (Op::Concat { sources }, [1, 1, total])
                }
                ADD => {
                    let [left, right] = r.words()?;
                    let shape = shape_of(&ops, left)?;
                    ensure!(shape == shape_of(&ops, right)?, "added buffers differ in shape");
                    (Op::Add { left, right }, shape)
                }
                LAYER_NORM => {
                    let [source] = r.words()?;
                    let shape = shape_of(&ops, source)?;
                    let (gain, bias) = (r.floats(shape[2])?, r.floats(shape[2])?);
                    let epsilon = f32::from_bits(r.word()?);
                    ensure!(epsilon > 0.0 && epsilon.is_finite(), "invalid layer norm epsilon");
                    (Op::LayerNorm { source, gain, bias, epsilon }, shape)
                }
                RELU => {
                    let [source] = r.words()?;
                    (Op::Relu { source }, shape_of(&ops, source)?)
                }
                POOL => {
                    let [source] = r.words()?;
                    let [_, _, c] = shape_of(&ops, source)?;
                    (Op::Pool { source }, [1, 1, 2 * c])
                }
                ATTEND => {
                    let memory = memory.context("the per-race program can't attend")?;
                    let [query, pose, keys, values, heads] = r.words()?;
                    let [_, _, width] = shape_of(&ops, query)?;
                    ensure!(
                        shape_of(&ops, pose)? == [1, 1, chart::POSE_LEN],
                        "attention reads the car's pose"
                    );
                    let [kh, kw, kc] = shape_of(&memory.ops, keys)?;
                    ensure!(
                        kh == kw && shape_of(&memory.ops, values)? == [kh, kw, kc],
                        "keys and values differ"
                    );
                    ensure!(heads > 0 && width == kc && kc % heads == 0, "attention widths don't match");
                    let relative_keys = Dense::read(r, RELATIVE, DenseEncoding::Graph)?;
                    let relative_values = Dense::read(r, RELATIVE, DenseEncoding::Graph)?;
                    ensure!(
                        relative_keys.outputs == kc && relative_values.outputs == kc,
                        "relative widths differ"
                    );
                    let attend = Attend { query, pose, keys, values, heads, relative_keys, relative_values };
                    (Op::Attend(Box::new(attend)), [1, 1, kc])
                }
                SELECT => {
                    let [source, column] = r.words()?;
                    let shape = shape_of(&ops, source)?;
                    ensure!(column < shape[2], "selection by column {column} of {}", shape[2]);
                    (Op::Select { source, column }, shape)
                }
                ONE_HOT => {
                    let [source, column, classes] = r.words()?;
                    let scale = f32::from_bits(r.word()?);
                    let [h, w, c] = shape_of(&ops, source)?;
                    ensure!(column < c && classes > 0 && classes <= 256, "one-hot of column {column} of {c}");
                    ensure!(scale > 0.0 && scale.is_finite(), "invalid one-hot scale");
                    (Op::OneHot { source, column, scale }, [h, w, c - 1 + classes])
                }
                PIECES => {
                    ensure!(memory.is_none(), "only the per-race program reads the map's pieces");
                    let [count] = r.words()?;
                    ensure!(count < 1 << 20, "invalid vocabulary of {count}");
                    let vocab = (0..count)
                        .map(|_| Ok(u64::from(r.word()?) | u64::from(r.word()?) << 32))
                        .collect::<Result<Vec<_>>>()?;
                    (Op::Pieces { vocab }, [1, 1, 1 + DESC])
                }
                EMBED => {
                    let [source, column, classes] = r.words()?;
                    let [h, w, c] = shape_of(&ops, source)?;
                    ensure!(
                        column < c && classes > 0 && classes < 1 << 20,
                        "embedding of column {column} of {c}"
                    );
                    let [outputs] = r.words()?;
                    let table = r.floats(classes.checked_mul(outputs).context("embedding size overflow")?)?;
                    let dense = Dense::read(r, c - 1, DenseEncoding::Graph)?;
                    ensure!(dense.outputs == outputs, "embedding widths differ");
                    (Op::Embed { source, embed: Box::new(Embed { column, table, dense }) }, [h, w, outputs])
                }
                CROSS => {
                    let memory = memory.context("the per-race program can't attend")?;
                    let [query, keys, values, heads, pose, fine, coarse] = r.words()?;
                    let [_, _, width] = shape_of(&ops, query)?;
                    ensure!(pose <= len && len - pose >= 12, "the car's pose is past the observation");
                    let [_, _, kc] = shape_of(&memory.ops, keys)?;
                    ensure!(shape_of(&memory.ops, values)?[2] == kc, "keys and values differ");
                    ensure!(
                        heads > 0 && width == kc && kc % heads == 0 && (kc / heads) % 2 == 0,
                        "attention widths don't match"
                    );
                    ensure!(fine <= 1 << 20 && coarse <= 1 << 16, "invalid token budgets");
                    let relative_keys = Dense::read(r, POSE, DenseEncoding::Graph)?;
                    let relative_values = Dense::read(r, POSE, DenseEncoding::Graph)?;
                    ensure!(
                        relative_keys.outputs == kc && relative_values.outputs == kc,
                        "relative widths differ"
                    );
                    let cross = Cross {
                        query,
                        keys,
                        values,
                        heads,
                        pose,
                        fine,
                        coarse,
                        relative_keys,
                        relative_values,
                    };
                    (Op::Cross(Box::new(cross)), [1, 1, kc])
                }
                _ => bail!("unknown operation {kind}"),
            };
            elements(op.1)?;
            ops.push(op);
        }
        Ok(Self { ops })
    }

    fn write(&self, out: &mut Vec<u8>) {
        words(out, &[self.ops.len()]);
        for (op, shape) in &self.ops {
            match op {
                Op::Input { offset } => words(out, &[INPUT as usize, *offset, shape[0], shape[1], shape[2]]),
                Op::Chart => words(out, &[CHART as usize]),
                Op::Normalize { source, mean, std } => {
                    words(out, &[NORMALIZE as usize, *source]);
                    floats(out, mean.iter().chain(std));
                }
                Op::Conv { source, conv } => {
                    words(out, &[CONV as usize, *source]);
                    conv.write(out);
                }
                Op::Dense { source, dense } => {
                    words(out, &[DENSE as usize, *source]);
                    dense.write(out, DenseEncoding::Graph);
                }
                Op::Flatten { source } => words(out, &[FLATTEN as usize, *source]),
                Op::Concat { sources } => {
                    words(out, &[CONCAT as usize, sources.len()]);
                    words(out, sources);
                }
                Op::Add { left, right } => words(out, &[ADD as usize, *left, *right]),
                Op::LayerNorm { source, gain, bias, epsilon } => {
                    words(out, &[LAYER_NORM as usize, *source]);
                    floats(out, gain.iter().chain(bias).chain([epsilon]));
                }
                Op::Relu { source } => words(out, &[RELU as usize, *source]),
                Op::Pool { source } => words(out, &[POOL as usize, *source]),
                Op::Select { source, column } => words(out, &[SELECT as usize, *source, *column]),
                Op::OneHot { source, column, scale } => {
                    let classes = shape[2] + 1 - self.ops[*source].1[2];
                    words(out, &[ONE_HOT as usize, *source, *column, classes]);
                    floats(out, [scale]);
                }
                Op::Attend(a) => {
                    words(out, &[ATTEND as usize, a.query, a.pose, a.keys, a.values, a.heads]);
                    a.relative_keys.write(out, DenseEncoding::Graph);
                    a.relative_values.write(out, DenseEncoding::Graph);
                }
                Op::Pieces { vocab } => {
                    words(out, &[PIECES as usize, vocab.len()]);
                    for &key in vocab {
                        out.extend((key as u32).to_le_bytes());
                        out.extend(((key >> 32) as u32).to_le_bytes());
                    }
                }
                Op::Embed { source, embed } => {
                    let classes = embed.table.len() / embed.dense.outputs;
                    words(out, &[EMBED as usize, *source, embed.column, classes, embed.dense.outputs]);
                    floats(out, &embed.table);
                    embed.dense.write(out, DenseEncoding::Graph);
                }
                Op::Cross(c) => {
                    words(
                        out,
                        &[CROSS as usize, c.query, c.keys, c.values, c.heads, c.pose, c.fine, c.coarse],
                    );
                    c.relative_keys.write(out, DenseEncoding::Graph);
                    c.relative_values.write(out, DenseEncoding::Graph);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        LEN, Net, VERSION,
        model::{FORMAT_GRAPH, OUTPUTS, PERIOD, STEER},
    };

    fn graph(ops: &[u32]) -> Vec<u8> {
        let mut bytes = b"GNET".to_vec();
        for word in [FORMAT_GRAPH, VERSION, LEN as u32, 0, PERIOD, STEER.len() as u32]
            .into_iter()
            .chain(STEER.map(f32::to_bits))
            .chain([0])
            .chain(ops.iter().copied())
        {
            bytes.extend(word.to_le_bytes());
        }
        bytes
    }

    #[test]
    fn graph_input_and_dense_output_round_trip_exactly() {
        let mut bytes = graph(&[2, INPUT, 1, 1, 1, 2, DENSE, 0, 2, OUTPUTS as u32, 1]);
        floats(&mut bytes, &[1.0; OUTPUTS]);
        floats(&mut bytes, &[-2.0; OUTPUTS]);
        floats(&mut bytes, &[0.25; OUTPUTS]);
        let net = Net::read(&bytes).unwrap();
        assert_eq!(net.write(), bytes);
        let mut obs = [0.; LEN];
        obs[1] = 3.;
        obs[2] = 1.;
        assert_eq!(net.outputs(&obs), [1.25; OUTPUTS]);
        obs[2] = 2.;
        assert_eq!(net.outputs(&obs), [0.; OUTPUTS]);
    }

    #[test]
    fn rejects_variable_logits_and_overflowing_shapes_before_evaluation() {
        let width = OUTPUTS as u32;
        assert!(Net::read(&graph(&[2, INPUT, 0, 1, 1, width, SELECT, 0, 0])).is_err());
        assert!(Net::read(&graph(&[1, INPUT, 0, u32::MAX, u32::MAX, u32::MAX])).is_err());
        assert!(Net::read(&graph(&[2, INPUT, 0, 1, 1, 1, CONV, 0, 1, 1, 1, u32::MAX])).is_err());
        assert_eq!(crate::len_dots(12, usize::MAX), None);
    }
}
