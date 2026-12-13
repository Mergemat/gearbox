use super::Line;

const POOL: usize = 6;
const DIFFERENT_M: f32 = 4.0;
const SHAPE_POINTS: usize = 16;

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Outcome {
    Rejected,
    Kept,
    Best,
}

pub(super) fn insert(pool: &mut Vec<Line>, child: Line) -> Outcome {
    let best = child.score.quality_cmp(&pool[0].score).is_gt();
    if !keep(pool, child) {
        return Outcome::Rejected;
    }
    pool.sort_by(|a, b| b.score.quality_cmp(&a.score));
    if best { Outcome::Best } else { Outcome::Kept }
}

fn keep(pool: &mut Vec<Line>, child: Line) -> bool {
    if pool.len() == POOL && !child.score.quality_cmp(&pool[POOL - 1].score).is_gt() {
        return false;
    }
    let mut nearest = None;
    let mut limit = DIFFERENT_M;
    for (i, line) in pool.iter().enumerate() {
        let d = difference_below(&child.trail, &line.trail, limit);
        if d < limit {
            nearest = Some(i);
            limit = d;
            if d == 0.0 {
                break;
            }
        }
    }
    if let Some(near) = nearest {
        if child.score.quality_cmp(&pool[near].score).is_gt() {
            pool[near] = child;
            return true;
        }
        return false;
    }
    if pool.len() < POOL {
        pool.push(child);
        return true;
    }
    let worst = (0..pool.len()).min_by(|&a, &b| pool[a].score.quality_cmp(&pool[b].score)).unwrap();
    pool[worst] = child;
    true
}

pub fn difference(a: &[[f32; 3]], b: &[[f32; 3]]) -> f32 {
    difference_below(a, b, f32::INFINITY)
}

fn difference_below(a: &[[f32; 3]], b: &[[f32; 3]], limit: f32) -> f32 {
    if a.is_empty() || b.is_empty() {
        return f32::INFINITY;
    }
    let mut far = 0.0f32;
    for (from, to) in [(a, b), (b, a)] {
        for sample in (0..SHAPE_POINTS).rev() {
            let i = sample * (from.len() - 1) / (SHAPE_POINTS - 1);
            let p = from[i];
            let squared = |q: &[f32; 3]| (0..3).map(|k| (p[k] - q[k]).powi(2)).sum::<f32>();
            if to.get(i).is_some_and(|q| squared(q).sqrt() <= far) {
                continue;
            }
            let nearest = to.iter().map(squared).fold(f32::INFINITY, f32::min).sqrt();
            far = far.max(nearest);
            if far >= limit {
                return limit;
            }
        }
    }
    far
}

#[cfg(test)]
mod tests {
    use super::*;

    use rand::{RngExt, SeedableRng, rngs::StdRng};
    #[test]
    fn bounded_trail_comparison_matches_exhaustive_sampling() {
        let mut rng = StdRng::seed_from_u64(73);
        for len in [1, 9, 16, 17, 154, 434] {
            let a: Vec<_> = (0..len).map(|i| [i as f32, 0.0, 0.0]).collect();
            let mut b = a.clone();
            for _ in 0..20 {
                let i = rng.random_range(0..len);
                b[i][1] = rng.random_range(-8.0..8.0);
                b.push([len as f32, 0.0, 0.0]);
                let mut expected = 0.0_f32;
                for (from, to) in [(&a, &b), (&b, &a)] {
                    for j in 0..SHAPE_POINTS {
                        let p = from[j * (from.len() - 1) / (SHAPE_POINTS - 1)];
                        let d = to
                            .iter()
                            .map(|q| (0..3).map(|k| (p[k] - q[k]).powi(2)).sum::<f32>())
                            .fold(f32::INFINITY, f32::min)
                            .sqrt();
                        expected = expected.max(d);
                    }
                }
                assert_eq!(difference(&a, &b), expected);
                for limit in [0.1, DIFFERENT_M, expected] {
                    assert_eq!(difference_below(&a, &b, limit), expected.min(limit));
                }
            }
        }
        assert!(difference(&[], &[]).is_infinite());
    }

    #[test]
    fn lines_differ_by_their_farthest_point_not_by_speed() {
        let straight: Vec<[f32; 3]> = (0..100).map(|i| [0.0, 0.0, i as f32]).collect();
        let faster: Vec<[f32; 3]> = (0..50).map(|i| [0.0, 0.0, 2.0 * i as f32]).collect();
        assert!(difference(&straight, &faster) <= 1.0);
        let bulge: Vec<[f32; 3]> =
            (0..100).map(|i| [if (40..60).contains(&i) { 6.0 } else { 0.0 }, 0.0, i as f32]).collect();
        assert!(difference(&straight, &bulge) >= DIFFERENT_M);
    }
}
