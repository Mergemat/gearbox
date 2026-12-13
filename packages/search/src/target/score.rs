use std::cmp::Ordering;

#[derive(Clone, Debug, PartialEq)]
pub enum Score {
    Route {
        times: Vec<i32>,
        total: usize,
        eta_ms: f64,
        kmh: f64,
        exit_ms: Option<f64>,
        faster: Vec<f64>,
        key: f64,
        presses: u32,
    },
    Moment {
        held: bool,
        value: f64,
        tie: f64,
        presses: u32,
    },
}

impl Score {
    pub fn reached(&self) -> bool {
        match self {
            Self::Route { times, total, .. } => times.len() == *total,
            Self::Moment { held, .. } => *held,
        }
    }

    pub fn set_presses(&mut self, n: u32) {
        match self {
            Self::Route { presses, .. } | Self::Moment { presses, .. } => *presses = n,
        }
    }

    pub fn times(&self) -> Option<&[i32]> {
        match self {
            Self::Route { times, .. } => Some(times),
            Self::Moment { .. } => None,
        }
    }

    pub fn quality_cmp(&self, other: &Self) -> Ordering {
        match (self, other) {
            (
                Self::Route { times: a, total, eta_ms: ea, key: ka, faster: fa, presses: pa, .. },
                Self::Route { times: b, eta_ms: eb, key: kb, faster: fb, presses: pb, .. },
            ) => a
                .len()
                .cmp(&b.len())
                .then_with(|| {
                    if a.len() < *total {
                        eb.total_cmp(ea)
                    } else {
                        let speeds = fa.iter().zip(fb).map(|(x, y)| x.total_cmp(y)).find(|o| o.is_ne());
                        speeds
                            .unwrap_or(Ordering::Equal)
                            .then_with(|| kb.total_cmp(ka))
                            .then_with(|| b.last().cmp(&a.last()))
                            .then_with(|| b.cmp(a))
                    }
                })
                .then_with(|| pb.cmp(pa)),
            (
                Self::Moment { held: ha, value: va, tie: ta, presses: pa },
                Self::Moment { held: hb, value: vb, tie: tb, presses: pb },
            ) => ha.cmp(hb).then(va.total_cmp(vb)).then(ta.total_cmp(tb)).then(pb.cmp(pa)),
            _ => Ordering::Equal,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn route(times: &[i32], total: usize, eta: f64, key: f64) -> Score {
        Score::Route {
            times: times.to_vec(),
            total,
            eta_ms: eta,
            kmh: 0.0,
            exit_ms: None,
            faster: Vec::new(),
            key,
            presses: 0,
        }
    }

    #[test]
    fn reaching_more_goals_wins_then_the_sooner_estimate_then_the_key() {
        let near_miss = route(&[1000], 2, 2100.0, 0.0);
        let far_miss = route(&[1000], 2, 2600.0, 0.0);
        let reached_slow = route(&[1000, 4000], 2, 4000.0, 4000.0);
        let reached_fast = route(&[1200, 3000], 2, 3000.0, 3000.0);
        assert!(near_miss.quality_cmp(&far_miss).is_gt());
        assert!(reached_slow.quality_cmp(&near_miss).is_gt());
        assert!(reached_fast.quality_cmp(&reached_slow).is_gt());
        let lost = route(&[1000], 2, f64::INFINITY, f64::INFINITY);
        assert!(far_miss.quality_cmp(&lost).is_gt());
    }

    #[test]
    fn a_tie_goes_to_the_line_with_fewer_presses_but_never_beats_time() {
        let with = |key: f64, presses: u32| {
            let mut s = route(&[1000, key as i32], 2, key, key);
            s.set_presses(presses);
            s
        };
        assert!(with(3000.0, 2).quality_cmp(&with(3000.0, 5)).is_gt());
        assert!(with(2990.0, 9).quality_cmp(&with(3000.0, 0)).is_gt());
    }

    #[test]
    fn a_faster_goal_anywhere_in_the_route_comes_before_the_arrival() {
        let with = |faster: Vec<f64>, key: f64| match route(&[1000, 3000], 2, 3000.0, key) {
            Score::Route { times, total, eta_ms, kmh, exit_ms, .. } => {
                Score::Route { times, total, eta_ms, kmh, exit_ms, faster, key, presses: 0 }
            }
            s => s,
        };
        let quick_but_slow_through_the_first = with(vec![180.0], 2900.0);
        let late_but_fast_through_it = with(vec![200.0], 3400.0);
        assert!(late_but_fast_through_it.quality_cmp(&quick_but_slow_through_the_first).is_gt());
        assert!(with(vec![200.0], 3300.0).quality_cmp(&late_but_fast_through_it).is_gt());
    }
}
