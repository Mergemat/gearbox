use super::*;
use crate::tokens;
use gearbox_engine::{Mat3, Vec3};

fn exponentiate(row: &mut [f32]) -> f32 {
    let most = row.iter().fold(f32::NEG_INFINITY, |m, &v| m.max(v));
    let mut total = 0.0;
    for s in row.iter_mut() {
        *s = libm::expf(*s - most);
        total += *s;
    }
    total
}

impl Attend {
    pub(super) fn apply(&self, query: &[f32], pose: &[f32], memory: &Memory) -> Vec<f32> {
        let keys = &memory.buffers[self.keys];
        let values = &memory.buffers[self.values];
        let width = self.relative_keys.outputs;
        let tokens = keys.len() / width;
        let side = (tokens as f32).sqrt() as usize;
        let dim = width / self.heads;
        let scale = 1.0 / (dim as f32).sqrt();
        let relative = chart::relative(pose, side);
        let mut key = vec![0.0; width];
        let mut value = vec![0.0; tokens * width];
        let mut scores = vec![0.0; tokens * self.heads];
        for t in 0..tokens {
            key.fill(0.0);
            self.relative_keys.apply(&relative[t * RELATIVE..][..RELATIVE], &mut key);
            let row = &mut value[t * width..][..width];
            self.relative_values.apply(&relative[t * RELATIVE..][..RELATIVE], row);
            for ((v, &m), (k, &mk)) in
                row.iter_mut().zip(&values[t * width..]).zip(key.iter_mut().zip(&keys[t * width..]))
            {
                *v += m;
                *k += mk;
            }
            for h in 0..self.heads {
                let q = &query[h * dim..][..dim];
                let k = &key[h * dim..][..dim];
                scores[h * tokens + t] = q.iter().zip(k).fold(0.0, |s, (a, b)| s + a * b) * scale;
            }
        }
        let mut out = vec![0.0; width];
        for h in 0..self.heads {
            let row = &mut scores[h * tokens..][..tokens];
            let total = exponentiate(row);
            let o = &mut out[h * dim..][..dim];
            for (t, &w) in row.iter().enumerate() {
                for (sum, &v) in o.iter_mut().zip(&value[t * width + h * dim..][..dim]) {
                    *sum += w / total * v;
                }
            }
        }
        out
    }
}

impl Cross {
    pub(super) fn geometry(&self, observation: &[f32], tokens: &Tokens) -> CrossGeometry {
        let pairs = self.relative_keys.outputs / self.heads / 2;
        let pose = &observation[self.pose..self.pose + 12];
        let position = [pose[0], pose[1], pose[2]];
        let rotation = Mat3 {
            rows: [
                Vec3::new(pose[3], pose[4], pose[5]),
                Vec3::new(pose[6], pose[7], pose[8]),
                Vec3::new(pose[9], pose[10], pose[11]),
            ],
        };
        let mut selected = Vec::new();
        tokens.select(position, self.fine, self.coarse, &mut selected);
        let n = selected.len();
        let mut turns = vec![[0.0f32; 2]; n * pairs];
        let mut poses = vec![[0.0f32; POSE]; n];
        let mut shapes = vec![0usize; n];
        let (mut offset, mut psi) = ([0.0; 3], [0.0; POSE]);
        for (t, &row) in selected.iter().enumerate() {
            let piece = &tokens.pieces[row as usize];
            tokens::relative(piece, position, &rotation, &mut offset, &mut psi);
            let s = piece[0] as usize;
            shapes[t] = s;
            poses[t] = psi;
            for j in 0..pairs {
                let (sin, cos) = tokens::angle(&offset, j).sin_cos();
                turns[t * pairs + j] = [cos, sin];
            }
        }
        CrossGeometry { turns, poses, shapes }
    }

    pub(super) fn apply(&self, query: &[f32], geometry: &CrossGeometry, memory: &Memory) -> Vec<f32> {
        let CrossGeometry { turns, poses, shapes } = geometry;
        let keys = &memory.buffers[self.keys];
        let values = &memory.buffers[self.values];
        let width = self.relative_keys.outputs;
        let (heads, dim) = (self.heads, width / self.heads);
        let pairs = dim / 2;
        let scale = 1.0 / (dim as f32).sqrt();
        let n = shapes.len();
        if n == 0 {
            return vec![0.0; width];
        }
        let mut seen = vec![0.0; heads * POSE];
        let weights = &self.relative_keys.weights;
        for h in 0..heads {
            for f in 0..POSE {
                seen[h * POSE + f] =
                    (0..dim).map(|d| query[h * dim + d] * weights[f * width + h * dim + d]).sum::<f32>();
            }
        }
        let mut scores = vec![0.0; heads * n];
        for (t, &s) in shapes.iter().enumerate() {
            let key = &keys[s * width..][..width];
            for h in 0..heads {
                let q = &query[h * dim..][..dim];
                let k = &key[h * dim..][..dim];
                let mut sum = 0.0;
                for j in 0..pairs {
                    let [cos, sin] = turns[t * pairs + j];
                    let (q0, q1, k0, k1) = (q[2 * j], q[2 * j + 1], k[2 * j], k[2 * j + 1]);
                    sum += cos * (q0 * k0 + q1 * k1) + sin * (q1 * k0 - q0 * k1);
                }
                sum += (0..POSE).map(|f| seen[h * POSE + f] * poses[t][f]).sum::<f32>();
                scores[h * n + t] = sum * scale;
            }
        }
        let mut out = vec![0.0; width];
        let mut pooled = vec![0.0; heads * POSE];
        for h in 0..heads {
            let row = &mut scores[h * n..][..n];
            let total = exponentiate(row);
            let o = &mut out[h * dim..][..dim];
            for t in 0..n {
                let w = row[t] / total;
                let v = &values[shapes[t] * width + h * dim..][..dim];
                for j in 0..pairs {
                    let [cos, sin] = turns[t * pairs + j];
                    o[2 * j] += w * (v[2 * j] * cos - v[2 * j + 1] * sin);
                    o[2 * j + 1] += w * (v[2 * j] * sin + v[2 * j + 1] * cos);
                }
                for f in 0..POSE {
                    pooled[h * POSE + f] += w * poses[t][f];
                }
            }
        }
        let weights = &self.relative_values.weights;
        for h in 0..heads {
            for d in h * dim..(h + 1) * dim {
                out[d] += self.relative_values.bias[d]
                    + (0..POSE).map(|f| pooled[h * POSE + f] * weights[f * width + d]).sum::<f32>();
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tokens::Grid;

    #[test]
    fn shared_geometry_matches_independent_layers_across_observations_maps_and_budgets() {
        let width = 8;
        let dense = |seed: usize| Dense {
            outputs: width,
            relu: false,
            weights: (0..POSE * width).map(|i| ((i + seed) % 17) as f32 / 19.0 - 0.4).collect(),
            bias: vec![0.1; width],
        };
        let layers: Vec<_> =
            [(0, 3, 1, 2), (0, 3, 1, 2), (12, 3, 1, 2), (12, 1, 1, 2), (12, 1, 0, 2), (12, 1, 0, 1)]
                .into_iter()
                .enumerate()
                .map(|(query, (pose, fine, coarse, heads))| Cross {
                    query,
                    keys: 0,
                    values: 1,
                    heads,
                    pose,
                    fine,
                    coarse,
                    relative_keys: dense(query),
                    relative_values: dense(query + 3),
                })
                .collect();
        let mut ops = vec![(Op::Input { offset: 24 }, [1, 1, width])];
        ops.extend(layers.iter().cloned().map(|c| (Op::Cross(Box::new(c)), [1, 1, width])));
        let program = Program { ops };
        let tokens = Tokens {
            pieces: (0..4)
                .map(|i| [i as f32, 16.0 + 32.0 * i as f32, 0.0, 16.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0])
                .collect(),
            fine: 3,
            drivable: 3,
            grid: Grid { origin: [0.0; 2], size: [3, 1], cell: 32.0 },
            coarse_grid: Grid { origin: [0.0; 2], size: [1, 1], cell: 128.0 },
            drivable_cells: vec![0, 1, 2, 3],
            other_cells: vec![0; 4],
            coarse_cells: vec![0, 1],
            ..Tokens::default()
        };
        let map = Map { chart: None, tokens: None };
        let mut previous = None;
        for shift in [0.0, 7.0] {
            let mut tokens = tokens.clone();
            for piece in &mut tokens.pieces {
                piece[2] += shift;
            }
            let memory = Memory {
                buffers: (0..2)
                    .map(|j| (0..4 * width).map(|i| (i + j) as f32 / 23.0 - 0.5).collect())
                    .collect(),
                tokens: Some(Arc::new(tokens)),
            };
            for x in [16.0, 48.0, 10000.0] {
                let mut observation = vec![
                    x,
                    0.0,
                    16.0,
                    1.0,
                    0.0,
                    0.0,
                    0.0,
                    1.0,
                    0.0,
                    0.0,
                    0.0,
                    1.0,
                    x + 32.0,
                    0.0,
                    16.0,
                    0.0,
                    0.0,
                    1.0,
                    0.0,
                    1.0,
                    0.0,
                    -1.0,
                    0.0,
                    0.0,
                ];
                observation.extend((0..width).map(|i| i as f32 / 7.0));
                let got = program.run(&observation, &map, Some(&memory));
                let mut expected = observation[24..].to_vec();
                for (i, layer) in layers.iter().enumerate() {
                    let geometry = layer.geometry(&observation, memory.tokens.as_deref().unwrap());
                    expected = layer.apply(&expected, &geometry, &memory);
                    assert_eq!(
                        got[i + 1].iter().map(|x| x.to_bits()).collect::<Vec<_>>(),
                        expected.iter().map(|x| x.to_bits()).collect::<Vec<_>>()
                    );
                }
                if x < 10000.0 {
                    assert!(expected.iter().all(|v| v.is_finite()));
                    assert!(expected.iter().any(|v| *v != 0.0));
                    assert_ne!(previous.as_ref(), Some(&expected));
                    previous = Some(expected);
                } else {
                    assert_eq!(expected, vec![0.0; width]);
                }
            }
        }
    }
}
