use std::collections::HashMap;
use std::sync::Arc;

pub const CLIMB_COST: f32 = 8.0;

const CLIMBABLE_NY: f32 = 0.33;

pub struct Cells {
    cell: f32,
    lo: [i32; 3],
    dims: [i32; 3],
    grid: Vec<u32>,
    keys: Vec<[i32; 3]>,
    climb: Vec<bool>,
}

impl Cells {
    pub fn build(tris: impl Iterator<Item = [[f32; 3]; 3]>, cell: f32, clearance: i32) -> Self {
        let key = |p: [f32; 3]| p.map(|v| (v / cell).floor() as i32);
        let mut surface: HashMap<[i32; 3], bool> = HashMap::new();
        for t in tris {
            let e1 = [t[1][0] - t[0][0], t[1][1] - t[0][1], t[1][2] - t[0][2]];
            let e2 = [t[2][0] - t[0][0], t[2][1] - t[0][1], t[2][2] - t[0][2]];
            let len = |e: [f32; 3]| (e[0] * e[0] + e[1] * e[1] + e[2] * e[2]).sqrt();
            let n =
                [e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0]];
            let climbable = len(n) > 0.0 && (n[1] / len(n)).abs() >= CLIMBABLE_NY;
            let n = ((len(e1).max(len(e2)) / (cell * 0.5)).ceil() as usize).clamp(1, 400);
            let mut previous = None;
            for i in 0..=n {
                for j in 0..=(n - i) {
                    let (a, b) = (i as f32 / n as f32, j as f32 / n as f32);
                    let k = key(std::array::from_fn(|k| t[0][k] + a * e1[k] + b * e2[k]));
                    if previous != Some(k) {
                        *surface.entry(k).or_insert(false) |= climbable;
                        previous = Some(k);
                    }
                }
            }
        }
        let (mut lo, mut hi) = ([i32::MAX; 3], [i32::MIN; 3]);
        for s in surface.keys() {
            for a in 0..3 {
                lo[a] = lo[a].min(s[a]);
                hi[a] = hi[a].max(s[a] + if a == 1 { clearance } else { 0 });
            }
        }
        if surface.is_empty() {
            return Self {
                cell,
                lo: [0; 3],
                dims: [0; 3],
                grid: Vec::new(),
                keys: Vec::new(),
                climb: Vec::new(),
            };
        }
        let dims = [hi[0] - lo[0] + 1, hi[1] - lo[1] + 1, hi[2] - lo[2] + 1];
        let mut cells = Self {
            cell,
            lo,
            dims,
            grid: vec![0; (dims[0] * dims[1] * dims[2]) as usize],
            keys: Vec::new(),
            climb: Vec::new(),
        };
        let mut keys: Vec<_> = surface.into_iter().collect();
        keys.sort_unstable();
        for (s, climbable) in keys {
            for up in 0..=clearance {
                let k = [s[0], s[1] + up, s[2]];
                let slot = cells.slot(k).expect("inside the bounds");
                if cells.grid[slot] == 0 {
                    cells.keys.push(k);
                    cells.climb.push(false);
                    cells.grid[slot] = cells.keys.len() as u32;
                }
                if up == 0 {
                    cells.climb[cells.grid[slot] as usize - 1] = climbable;
                }
            }
        }
        cells
    }

    fn slot(&self, k: [i32; 3]) -> Option<usize> {
        let r = [k[0] - self.lo[0], k[1] - self.lo[1], k[2] - self.lo[2]];
        ((0..3).all(|a| (0..self.dims[a]).contains(&r[a])))
            .then(|| ((r[0] * self.dims[1] + r[1]) * self.dims[2] + r[2]) as usize)
    }

    #[inline]
    fn get(&self, k: [i32; 3]) -> Option<u32> {
        self.slot(k).and_then(|s| self.grid[s].checked_sub(1))
    }

    pub fn len(&self) -> usize {
        self.keys.len()
    }

    fn center(&self, k: [i32; 3]) -> [f32; 3] {
        k.map(|v| (v as f32 + 0.5) * self.cell)
    }

    fn key(&self, p: [f32; 3]) -> [i32; 3] {
        p.map(|v| (v / self.cell).floor() as i32)
    }
}

pub struct GoalField {
    cells: Arc<Cells>,
    dist: Vec<f32>,
}

impl GoalField {
    pub fn build(cells: Arc<Cells>, center: [f32; 3], inside: impl Fn([f32; 3]) -> bool) -> Self {
        let mut dist = vec![f32::INFINITY; cells.len()];
        let mut bands = vec![Vec::new()];
        for (i, k) in cells.keys.iter().enumerate() {
            if inside(cells.center(*k)) {
                dist[i] = 0.0;
                bands[0].push((0.0, i as u32));
            }
        }
        if bands[0].is_empty() {
            let d = |k: &[i32; 3]| {
                let c = cells.center(*k);
                (0..3).map(|a| (c[a] - center[a]).powi(2)).sum::<f32>()
            };
            if let Some((i, _)) = cells.keys.iter().enumerate().min_by(|a, b| d(a.1).total_cmp(&d(b.1))) {
                dist[i] = d(&cells.keys[i]).sqrt();
                bands[0].push((dist[i], i as u32));
            }
        }
        // Every move costs at least one cell. Process a cell-wide distance band
        // together, retaining exact floating-point costs for ranking. A rounded
        // distance may land in the current band, so drain it before advancing.
        let base = bands[0].first().map_or(0.0, |&(d, _)| d);
        let lengths = [0.0, cells.cell, cells.cell * 2.0_f32.sqrt(), cells.cell * 3.0_f32.sqrt()];
        let mut band = 0;
        while band < bands.len() {
            while let Some((d, i)) = bands[band].pop() {
                if d > dist[i as usize] {
                    continue;
                }
                let k = cells.keys[i as usize];
                let climb = if cells.climb[i as usize] { 1.0 } else { CLIMB_COST };
                for dx in -1..=1 {
                    for dy in -1..=1 {
                        let cost = if dy < 0 { climb } else { 1.0 };
                        for dz in -1..=1 {
                            let steps = dx * dx + dy * dy + dz * dz;
                            if steps == 0 {
                                continue;
                            }
                            let Some(j) = cells.get([k[0] + dx, k[1] + dy, k[2] + dz]) else { continue };
                            let nd = d + lengths[steps as usize] * cost;
                            if nd < dist[j as usize] {
                                dist[j as usize] = nd;
                                let slot = ((nd - base) / cells.cell) as usize;
                                if slot >= bands.len() {
                                    bands.resize_with(slot + 1, Vec::new);
                                }
                                bands[slot].push((nd, j));
                            }
                        }
                    }
                }
            }
            bands[band] = Vec::new();
            band += 1;
        }
        Self { cells, dist }
    }

    pub fn distance(&self, p: [f32; 3]) -> Option<f64> {
        self.distance_within(p, 1)
    }

    pub fn distance_within(&self, p: [f32; 3], reach: i32) -> Option<f64> {
        self.nearest(p, reach).map(|(_, d)| d)
    }

    /// The open cell around `p` (searched outward up to `reach` cells) with the shortest way to the goal,
    /// and that way's length from `p`.
    fn nearest(&self, p: [f32; 3], reach: i32) -> Option<(usize, f64)> {
        let c = &self.cells;
        let k = c.key(p);
        let mut best: Option<(usize, f64)> = None;
        for r in 0..=reach {
            for dx in -r..=r {
                for dy in -r..=r {
                    for dz in -r..=r {
                        if dx.abs().max(dy.abs()).max(dz.abs()) != r {
                            continue;
                        }
                        let n = [k[0] + dx, k[1] + dy, k[2] + dz];
                        let Some(i) = c.get(n) else { continue };
                        let d = self.dist[i as usize];
                        if !d.is_finite() {
                            continue;
                        }
                        let ctr = c.center(n);
                        let off = (0..3).map(|a| f64::from(p[a] - ctr[a]).powi(2)).sum::<f64>().sqrt();
                        let v = f64::from(d) + off;
                        if best.is_none_or(|b| v < b.1) {
                            best = Some((i as usize, v));
                        }
                    }
                }
            }
            if best.is_some() {
                break;
            }
        }
        best
    }

    /// The point `meters` along the shortest way from `p` to the goal: where a driver should look.
    pub fn ahead(&self, p: [f32; 3], meters: f32, reach: i32) -> Option<[f32; 3]> {
        let c = &self.cells;
        let (mut i, _) = self.nearest(p, reach)?;
        let mut run = 0.0;
        while run < meters && self.dist[i] > 0.0 {
            let k = c.keys[i];
            let mut next: Option<(usize, f32)> = None;
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        let Some(j) = c.get([k[0] + dx, k[1] + dy, k[2] + dz]) else { continue };
                        let d = self.dist[j as usize];
                        if d < self.dist[i] && next.is_none_or(|n| d < n.1) {
                            next = Some((j as usize, d));
                        }
                    }
                }
            }
            let Some((j, _)) = next else { break };
            let step = [0, 1, 2].map(|a| (c.keys[j][a] - k[a]) as f32);
            run += c.cell * (step[0] * step[0] + step[1] * step[1] + step[2] * step[2]).sqrt();
            i = j;
        }
        Some(c.center(c.keys[i]))
    }

    /// Metres per second the car closes on the goal along the way there.
    pub fn closing(&self, p: [f32; 3], velocity: [f32; 3], reach: i32) -> Option<f64> {
        let h = self.cells.cell;
        let mut grad = [0.0f64; 3];
        for (a, g) in grad.iter_mut().enumerate() {
            let (mut lo, mut hi) = (p, p);
            lo[a] -= h;
            hi[a] += h;
            *g = (self.distance_within(hi, reach)? - self.distance_within(lo, reach)?) / f64::from(2.0 * h);
        }
        let norm = grad.iter().map(|g| g * g).sum::<f64>().sqrt();
        (norm > 1e-6).then(|| -(0..3).map(|a| f64::from(velocity[a]) * grad[a]).sum::<f64>() / norm)
    }
}

/// One field per route goal, in order, then one for the exit when the route has one.
pub struct TrackFields {
    pub goals: Vec<Option<GoalField>>,
    pub reach: i32,
}

impl Default for TrackFields {
    fn default() -> Self {
        Self { goals: Vec::new(), reach: 1 }
    }
}

impl std::fmt::Debug for TrackFields {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "TrackFields({} goals)", self.goals.len())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn u_track() -> Vec<[[f32; 3]; 3]> {
        let quad = |x0: f32, x1: f32, z0: f32, z1: f32| {
            [[[x0, 0.0, z0], [x1, 0.0, z0], [x1, 0.0, z1]], [[x0, 0.0, z0], [x1, 0.0, z1], [x0, 0.0, z1]]]
        };
        let mut t = Vec::new();
        t.extend(quad(0.0, 10.0, 0.0, 100.0));
        t.extend(quad(40.0, 50.0, 0.0, 100.0));
        t.extend(quad(0.0, 50.0, 90.0, 100.0));
        t
    }

    fn platform(ramp: bool) -> Vec<[[f32; 3]; 3]> {
        let quad = |a: [f32; 3], b: [f32; 3], c: [f32; 3], d: [f32; 3]| [[a, b, c], [a, c, d]];
        let mut t = Vec::new();
        t.extend(quad([-20.0, 0.0, 0.0], [40.0, 0.0, 0.0], [40.0, 0.0, 20.0], [-20.0, 0.0, 20.0]));
        t.extend(quad([40.0, 10.0, 0.0], [60.0, 10.0, 0.0], [60.0, 10.0, 20.0], [40.0, 10.0, 20.0]));
        t.extend(quad([40.0, 0.0, 0.0], [40.0, 10.0, 0.0], [40.0, 10.0, 20.0], [40.0, 0.0, 20.0]));
        if ramp {
            t.extend(quad([10.0, 0.0, 0.0], [40.0, 10.0, 0.0], [40.0, 10.0, 20.0], [10.0, 0.0, 20.0]));
        }
        t
    }

    #[test]
    fn distance_bands_match_heap_order_with_climbs_and_off_grid_goals() {
        use std::cmp::Reverse;
        use std::collections::BinaryHeap;

        let cells = Arc::new(Cells::build(platform(true).into_iter(), 2.3, 6));
        for center in [[54.0, 11.0, 8.0], [5000.0, 4.0, 20.0]] {
            let gap = |k| {
                let p = cells.center(k);
                (0..3).map(|a| (p[a] - center[a]).powi(2)).sum::<f32>().sqrt()
            };
            let field =
                GoalField::build(cells.clone(), center, |p| (0..3).all(|a| (p[a] - center[a]).abs() < 3.0));
            let mut dist = vec![f32::INFINITY; cells.len()];
            let mut heap = BinaryHeap::new();
            for (i, &k) in cells.keys.iter().enumerate() {
                let p = cells.center(k);
                if (0..3).all(|a| (p[a] - center[a]).abs() < 3.0) {
                    dist[i] = 0.0;
                    heap.push(Reverse((0, i)));
                }
            }
            if heap.is_empty() {
                let i = (0..cells.len()).min_by_key(|&i| gap(cells.keys[i]).to_bits()).unwrap();
                dist[i] = gap(cells.keys[i]);
                heap.push(Reverse((dist[i].to_bits(), i)));
            }
            // Positive floats have the same ordering as their bits.
            while let Some(Reverse((bits, i))) = heap.pop() {
                let d = f32::from_bits(bits);
                if d > dist[i] {
                    continue;
                }
                let [x, y, z] = cells.keys[i];
                for dx in -1..=1 {
                    for dy in -1..=1 {
                        for dz in -1..=1 {
                            let Some(j) = cells.get([x + dx, y + dy, z + dz]) else { continue };
                            let steps = dx * dx + dy * dy + dz * dz;
                            let climb = if dy < 0 && !cells.climb[i] { CLIMB_COST } else { 1.0 };
                            let nd = d + cells.cell * (steps as f32).sqrt() * climb;
                            if nd < dist[j as usize] {
                                dist[j as usize] = nd;
                                heap.push(Reverse((nd.to_bits(), j as usize)));
                            }
                        }
                    }
                }
            }
            assert_eq!(dist, field.dist);
        }
    }

    #[test]
    fn a_sheer_wall_cannot_be_climbed_but_a_ramp_can() {
        let goal = |p: [f32; 3]| p[0] > 50.0 && p[1] > 9.0;
        let before = [5.0, 1.0, 10.0];
        let walled = GoalField::build(
            Arc::new(Cells::build(platform(false).into_iter(), 2.0, 6)),
            [55.0, 11.0, 10.0],
            goal,
        );
        let ramped = GoalField::build(
            Arc::new(Cells::build(platform(true).into_iter(), 2.0, 6)),
            [55.0, 11.0, 10.0],
            goal,
        );
        let (w, r) = (walled.distance(before).unwrap(), ramped.distance(before).unwrap());
        assert!(r < 70.0, "{r}");
        assert!(w > r + 40.0, "{w} vs {r}");
        assert!(walled.distance([45.0, 11.0, 10.0]).unwrap() < 10.0);
    }

    #[test]
    fn the_driver_is_led_around_the_bend_not_across_the_gap() {
        let cells = Arc::new(Cells::build(u_track().into_iter(), 2.0, 2));
        let f = GoalField::build(cells, [45.0, 0.5, 5.0], |p| (40.0..=50.0).contains(&p[0]) && p[2] < 10.0);
        let ahead = f.ahead([5.0, 0.5, 5.0], 20.0, 2).unwrap();
        assert!(ahead[0] < 12.0 && ahead[2] > 20.0, "up the left leg first: {ahead:?}");
        let corner = f.ahead([5.0, 0.5, 95.0], 30.0, 2).unwrap();
        assert!(corner[0] > 25.0, "then across the top: {corner:?}");
        let v = f.closing([5.0, 0.5, 50.0], [0.0, 0.0, 30.0], 2).unwrap();
        assert!(v > 25.0, "driving up the left leg closes on a goal behind and to the right: {v}");
    }

    #[test]
    fn misses_are_measured_around_the_gap_not_across_it() {
        let cells = Arc::new(Cells::build(u_track().into_iter(), 2.0, 2));
        let f = GoalField::build(cells, [45.0, 0.5, 5.0], |p| (40.0..=50.0).contains(&p[0]) && p[2] < 10.0);
        let left = f.distance([5.0, 0.5, 5.0]).unwrap();
        assert!(left > 150.0, "{left}");
        assert!(f.distance([25.0, 0.5, 95.0]).unwrap() < left);
        assert!(f.distance([25.0, 0.5, 5.0]).is_none());
        assert!(f.distance_within([25.0, 0.5, 5.0], 8).unwrap() > 15.0);
    }
}
