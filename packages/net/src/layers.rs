use anyhow::{Context, Result, ensure};

pub(crate) fn elements(shape: [usize; 3]) -> Result<usize> {
    let size = shape.into_iter().try_fold(1usize, usize::checked_mul).context("tensor size overflow")?;
    ensure!(size > 0 && size <= isize::MAX as usize / size_of::<f32>(), "invalid tensor size {shape:?}");
    Ok(size)
}

pub(crate) struct Reader<'a> {
    remaining: &'a [u8],
}

impl<'a> Reader<'a> {
    pub(crate) fn new(bytes: &'a [u8]) -> Self {
        Self { remaining: bytes }
    }

    pub(crate) fn finish(self) -> Result<()> {
        ensure!(self.remaining.is_empty(), "{} bytes after the network", self.remaining.len());
        Ok(())
    }

    pub(crate) fn word(&mut self) -> Result<u32> {
        let (bytes, rest) = self.remaining.split_first_chunk().context("network file is truncated")?;
        self.remaining = rest;
        Ok(u32::from_le_bytes(*bytes))
    }

    pub(crate) fn words<const N: usize>(&mut self) -> Result<[usize; N]> {
        let mut out = [0; N];
        for v in &mut out {
            *v = self.word()? as usize;
        }
        Ok(out)
    }

    pub(crate) fn floats(&mut self, n: usize) -> Result<Vec<f32>> {
        ensure!(n <= self.remaining.len() / 4, "network file is truncated");
        let (bytes, rest) = self.remaining.split_at(4 * n);
        self.remaining = rest;
        Ok(bytes.as_chunks::<4>().0.iter().map(|&b| f32::from_le_bytes(b)).collect())
    }

    pub(crate) fn normalization(&mut self, width: usize) -> Result<(Vec<f32>, Vec<f32>)> {
        let (mean, std) = (self.floats(width)?, self.floats(width)?);
        ensure!(mean.iter().all(|m| m.is_finite()), "invalid network input mean");
        ensure!(std.iter().all(|s| *s > 0.0 && s.is_finite()), "network input scale is not positive");
        Ok((mean, std))
    }
}

#[derive(Clone, Debug)]
pub(crate) struct Dense {
    pub(crate) outputs: usize,
    pub(crate) relu: bool,
    pub(crate) weights: Vec<f32>,
    pub(crate) bias: Vec<f32>,
}

pub(crate) enum DenseEncoding {
    Graph,
    Sequential { hidden: bool },
}

impl Dense {
    pub(crate) fn read(r: &mut Reader<'_>, inputs: usize, encoding: DenseEncoding) -> Result<Self> {
        let [i, outputs] = r.words()?;
        ensure!(i == inputs && outputs > 0, "dense layer reads {i} of {inputs} values, produces {outputs}");
        let relu = match encoding {
            DenseEncoding::Sequential { hidden } => hidden,
            DenseEncoding::Graph => match r.word()? {
                0 => false,
                1 => true,
                flag => anyhow::bail!("invalid ReLU flag {flag}"),
            },
        };
        let weights = r.floats(inputs.checked_mul(outputs).context("layer size overflow")?)?;
        Ok(Self { outputs, relu, weights, bias: r.floats(outputs)? })
    }

    pub(crate) fn write(&self, out: &mut Vec<u8>, encoding: DenseEncoding) {
        let inputs = self.weights.len() / self.outputs;
        words(out, &[inputs, self.outputs]);
        if matches!(encoding, DenseEncoding::Graph) {
            words(out, &[usize::from(self.relu)]);
        }
        floats(out, self.weights.iter().chain(&self.bias));
    }

    pub(crate) fn apply(&self, x: &[f32], out: &mut [f32]) {
        self.linear(x, out);
        if self.relu {
            for sum in out.iter_mut() {
                *sum = sum.max(0.0);
            }
        }
    }

    pub(crate) fn linear(&self, x: &[f32], out: &mut [f32]) {
        for (&value, row) in x.iter().zip(self.weights.chunks_exact(self.outputs)) {
            if value != 0.0 {
                for (sum, &weight) in out.iter_mut().zip(row) {
                    *sum += value * weight;
                }
            }
        }
        for (sum, &bias) in out.iter_mut().zip(&self.bias) {
            *sum += bias;
        }
    }
}

pub(crate) fn words(out: &mut Vec<u8>, values: &[usize]) {
    out.extend(values.iter().flat_map(|&w| (w as u32).to_le_bytes()));
}

pub(crate) fn floats<'a>(out: &mut Vec<u8>, values: impl IntoIterator<Item = &'a f32>) {
    out.extend(values.into_iter().flat_map(|v| v.to_le_bytes()));
}

#[derive(Clone, Debug)]
pub(crate) struct Conv {
    shape: [usize; 3],
    kernel: usize,
    stride: usize,
    padding: usize,
    weights: Vec<f32>,
    bias: Vec<f32>,
}

impl Conv {
    pub(crate) fn read(r: &mut Reader<'_>, [height, width, channels]: [usize; 3]) -> Result<Self> {
        let [outputs, kernel, stride, padding] = r.words()?;
        ensure!(outputs > 0 && kernel > 0 && stride > 0, "invalid convolution");
        let padded = |n: usize| n.checked_add(padding)?.checked_add(padding)?.checked_sub(kernel);
        let rows = padded(height).context("invalid convolution height")? / stride + 1;
        let cols = padded(width).context("invalid convolution width")? / stride + 1;
        let shape = [rows, cols, outputs];
        elements(shape)?;
        let taps = elements([kernel, kernel, channels])?;
        let weights = r.floats(taps.checked_mul(outputs).context("convolution size overflow")?)?;
        let weights = (0..outputs * taps).map(|i| weights[(i % taps) * outputs + i / taps]).collect();
        let bias = r.floats(outputs)?;
        Ok(Self { shape, kernel, stride, padding, weights, bias })
    }

    pub(crate) fn write(&self, out: &mut Vec<u8>) {
        let outputs = self.shape[2];
        words(out, &[outputs, self.kernel, self.stride, self.padding]);
        let taps = self.weights.len() / outputs;
        let weights = (0..self.weights.len()).map(|i| self.weights[(i % outputs) * taps + i / outputs]);
        out.extend(weights.chain(self.bias.iter().copied()).flat_map(|v| v.to_le_bytes()));
    }

    pub(crate) fn shape(&self) -> [usize; 3] {
        self.shape
    }

    pub(crate) fn apply(&self, x: &[f32], [height, width, channels]: [usize; 3]) -> Vec<f32> {
        let (k, stride, padding) = (self.kernel, self.stride, self.padding);
        let [rows, cols, outputs] = self.shape;
        let taps = k * k * channels;
        let mut patch = vec![0.0; taps];
        let mut y = vec![0.0; rows * cols * outputs];
        for (at, out) in y.chunks_exact_mut(outputs).enumerate() {
            let (row, col) = (at / cols, at % cols);
            patch.fill(0.0);
            for ky in 0..k {
                let Some(iy) = (row * stride + ky).checked_sub(padding).filter(|&v| v < height) else {
                    continue;
                };
                for kx in 0..k {
                    let Some(ix) = (col * stride + kx).checked_sub(padding).filter(|&v| v < width) else {
                        continue;
                    };
                    let to = (ky * k + kx) * channels;
                    patch[to..to + channels].copy_from_slice(&x[(iy * width + ix) * channels..][..channels]);
                }
            }
            for ((value, weights), &bias) in
                out.iter_mut().zip(self.weights.chunks_exact(taps)).zip(&self.bias)
            {
                *value = (dot(&patch, weights) + bias).max(0.0);
            }
        }
        y
    }
}

fn dot(a: &[f32], b: &[f32]) -> f32 {
    let mut lanes = [0.0f32; 8];
    let (chunks, rest) = a.as_chunks::<8>();
    for (x, y) in chunks.iter().zip(b.as_chunks::<8>().0) {
        for i in 0..8 {
            lanes[i] += x[i] * y[i];
        }
    }
    let tail = rest.iter().zip(&b[chunks.len() * 8..]).fold(0.0, |sum, (x, y)| sum + x * y);
    let [a, b, c, d, e, f, g, h] = lanes;
    ((a + b) + (c + d)) + ((e + f) + (g + h)) + tail
}
