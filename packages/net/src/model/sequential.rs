use anyhow::{Context, Result, ensure};

use super::{FORMAT_IMAGES, FORMAT_PLAN};
use crate::{
    layers::{Conv, Dense, DenseEncoding, Reader, elements},
    observe,
};

#[derive(Clone, Debug)]
struct Tower {
    image: [usize; 4],
    convs: Vec<Conv>,
}

#[derive(Clone, Debug)]
pub(super) struct Sequential {
    mean: Vec<f32>,
    std: Vec<f32>,
    towers: Vec<Tower>,
    layers: Vec<Dense>,
}

impl Sequential {
    pub(super) fn read(r: &mut Reader<'_>, format: u32, version: u32, len: usize) -> Result<(Self, usize)> {
        let images = observe::images(version);
        let towered = matches!(format, FORMAT_IMAGES | FORMAT_PLAN);
        let flat = if towered { r.words::<1>()?[0] } else { len };
        ensure!(
            flat == images.first().filter(|_| towered).map_or(len, |image| image[0]),
            "network reads {flat} plain inputs"
        );
        let (mean, std) = r.normalization(flat)?;
        let mut towers = Vec::new();
        if towered {
            let [count] = r.words()?;
            ensure!(count <= 8, "invalid image count {count}");
            for _ in 0..count {
                towers.push(Tower { image: r.words()?, convs: Vec::new() });
            }
            ensure!(
                towers.iter().map(|tower| tower.image).eq(images.iter().copied()),
                "network reads images {:?}, version {version} has {images:?}",
                towers.iter().map(|tower| tower.image).collect::<Vec<_>>()
            );
        }
        let mut inputs = flat;
        for tower in &mut towers {
            let [_, height, width, channels] = tower.image;
            let mut shape = [height, width, channels];
            let [count] = r.words()?;
            ensure!(count > 0 && count <= 8, "invalid convolution count {count}");
            for _ in 0..count {
                let conv = Conv::read(r, shape)?;
                shape = conv.shape();
                tower.convs.push(conv);
            }
            inputs = inputs.checked_add(elements(shape)?).context("tower output size overflow")?;
        }
        let [count] = r.words()?;
        ensure!(count > 0 && count <= 16, "invalid layer count {count}");
        let mut layers = Vec::with_capacity(count);
        for i in 0..count {
            let layer = Dense::read(r, inputs, DenseEncoding::Sequential { hidden: i + 1 < count })?;
            inputs = layer.outputs;
            layers.push(layer);
        }
        Ok((Self { mean, std, towers, layers }, inputs))
    }

    pub(super) fn write(&self, out: &mut Vec<u8>, format: u32) {
        let towered = matches!(format, FORMAT_IMAGES | FORMAT_PLAN);
        if towered {
            out.extend((self.mean.len() as u32).to_le_bytes());
        }
        out.extend(self.mean.iter().chain(&self.std).flat_map(|v| v.to_le_bytes()));
        if towered {
            out.extend((self.towers.len() as u32).to_le_bytes());
            for tower in &self.towers {
                out.extend(tower.image.iter().flat_map(|&w| (w as u32).to_le_bytes()));
            }
            for tower in &self.towers {
                out.extend((tower.convs.len() as u32).to_le_bytes());
                for conv in &tower.convs {
                    conv.write(out);
                }
            }
        }
        out.extend((self.layers.len() as u32).to_le_bytes());
        for layer in &self.layers {
            layer.write(out, DenseEncoding::Sequential { hidden: layer.relu });
        }
    }

    pub(super) fn widen(&mut self) {
        let added = observe::LEN_V9 - observe::LEN;
        self.mean.resize(observe::LEN_V9, 0.0);
        self.std.resize(observe::LEN_V9, 1.0);
        let first = &mut self.layers[0];
        first.weights.resize(first.weights.len() + added * first.outputs, 0.0);
    }

    pub(super) fn eval(&self, observation: &[f32]) -> Vec<f32> {
        let mut x: Vec<f32> =
            observation.iter().zip(&self.mean).zip(&self.std).map(|((v, m), s)| (v - m) / s).collect();
        for tower in &self.towers {
            x.extend(tower.eval(observation));
        }
        let mut y = Vec::new();
        for layer in &self.layers {
            y.clear();
            y.resize(layer.outputs, 0.0);
            layer.apply(&x, &mut y);
            std::mem::swap(&mut x, &mut y);
        }
        x
    }
}

impl Tower {
    fn eval(&self, observation: &[f32]) -> Vec<f32> {
        let [offset, height, width, channels] = self.image;
        let mut shape = [height, width, channels];
        let mut x = observation[offset..offset + height * width * channels].to_vec();
        for conv in &self.convs {
            x = conv.apply(&x, shape);
            shape = conv.shape();
        }
        x
    }
}
