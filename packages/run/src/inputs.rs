use std::path::Path;

use anyhow::{Context, Result, ensure};
use gearbox_engine::Controls;

#[derive(Clone, Debug, PartialEq)]
pub struct Run {
    pub t0: i32,
    pub seed: Option<u32>,
    pub controls: Vec<Controls>,
    pub actions: Vec<u32>,
}

fn parse_tick(line: &str) -> Result<(Controls, u32)> {
    let mut fields = line.split_whitespace();
    let mut axis = || -> Result<f32> { Ok(fields.next().context("expected gas, brake and steer")?.parse()?) };
    let (gas, brake, steer) = (axis()?, axis()?, axis()?);
    ensure!(
        (0.0..=1.0).contains(&gas) && (0.0..=1.0).contains(&brake) && (-1.0..=1.0).contains(&steer),
        "expected gas and brake in [0, 1] and steer in [-1, 1]"
    );
    let action = fields.next().map(str::parse::<u32>).transpose()?.unwrap_or_default();
    ensure!(action & !0x1060 == 0 && fields.next().is_none(), "expected optional action bits within 0x1060");
    Ok((Controls { gas, brake, steer }, action))
}

impl Run {
    pub fn blank(t0: i32) -> Self {
        Self { t0, seed: None, controls: Vec::new(), actions: Vec::new() }
    }

    pub fn read(path: &Path) -> Result<Self> {
        let text = std::fs::read_to_string(path).with_context(|| format!("reading {}", path.display()))?;
        Self::parse(&text).with_context(|| format!("parsing {}", path.display()))
    }

    pub fn parse(text: &str) -> Result<Self> {
        let mut lines = text.lines();
        let header = lines
            .next()
            .and_then(|line| line.strip_prefix("T0 "))
            .context("expected a `T0 <ms> [seed]` header")?;
        let mut fields = header.split_whitespace();
        let t0: i32 = fields.next().context("missing T0")?.parse().context("T0")?;
        ensure!(t0 % 10 == 0, "T0 must be on a 10-ms tick");
        let seed = fields.next().map(str::parse::<u32>).transpose().context("seed")?;
        ensure!(fields.next().is_none(), "unexpected header field");
        let mut run = Self { seed, ..Self::blank(t0) };
        let mut end = t0;
        for (i, line) in lines.enumerate() {
            let (controls, action) =
                parse_tick(line).map_err(|err| anyhow::anyhow!("line {}: {err}", i + 2))?;
            end = end.checked_add(10).context("input timeline exceeds i32 race time")?;
            run.controls.push(controls);
            run.actions.push(action);
        }
        Ok(run)
    }

    pub fn to_text(&self) -> String {
        let mut s = match self.seed {
            Some(seed) => format!("T0 {} {seed}\n", self.t0),
            None => format!("T0 {}\n", self.t0),
        };
        for (i, c) in self.controls.iter().enumerate() {
            let action = self.actions.get(i).copied().unwrap_or_default();
            s.push_str(&format!("{} {} {}", c.gas, c.brake, c.steer));
            if action != 0 {
                s.push_str(&format!(" {action}"));
            }
            s.push('\n');
        }
        s
    }

    pub fn write(&self, path: &Path) -> Result<()> {
        std::fs::write(path, self.to_text()).with_context(|| format!("writing {}", path.display()))
    }

    pub fn end_ms(&self) -> i32 {
        (i64::from(self.t0) + 10 * self.controls.len() as i64) as i32
    }

    pub fn index(&self, race_ms: i32) -> Option<usize> {
        let d = i64::from(race_ms) - i64::from(self.t0);
        (d >= 0).then_some((d / 10) as usize)
    }

    pub fn tick(&self, race_ms: i32) -> Result<usize> {
        let delta = i64::from(race_ms) - i64::from(self.t0);
        ensure!(
            delta >= 0 && delta % 10 == 0,
            "time {race_ms} is outside the input tick grid starting at {}",
            self.t0
        );
        let index = usize::try_from(delta / 10)?;
        ensure!(index <= self.controls.len(), "time {race_ms} exceeds input coverage");
        Ok(index)
    }

    pub fn at(&self, race_ms: i32) -> Controls {
        self.index(race_ms).and_then(|i| self.controls.get(i).copied()).unwrap_or_default()
    }

    pub fn action_at(&self, race_ms: i32) -> u32 {
        self.index(race_ms).and_then(|i| self.actions.get(i).copied()).unwrap_or_default()
    }

    pub fn set(&mut self, race_ms: i32, c: Controls) {
        let Some(i) = self.index(race_ms) else { return };
        if self.controls.len() <= i {
            self.controls.resize(i + 1, Controls::default());
        }
        self.controls[i] = c;
    }

    pub fn starting_at(&self, t0: i32) -> Result<Self> {
        let gap = i64::from(self.t0) - i64::from(t0);
        ensure!(gap >= 0 && gap % 10 == 0, "inputs at T0 {} cannot start at {t0}", self.t0);
        Ok(self.padded(t0, usize::try_from(gap / 10)?))
    }

    fn padded(&self, t0: i32, front: usize) -> Self {
        let mut controls = vec![Controls::default(); front];
        controls.extend_from_slice(&self.controls);
        let mut actions = vec![0; controls.len()];
        let n = self.actions.len().min(self.controls.len());
        actions[front..front + n].copy_from_slice(&self.actions[..n]);
        Self { t0, seed: self.seed, controls, actions }
    }

    pub fn trimmed(&self) -> Self {
        let n = self
            .controls
            .iter()
            .enumerate()
            .rposition(|(i, c)| {
                *c != Controls::default() || self.actions.get(i).copied().unwrap_or_default() != 0
            })
            .map_or(0, |i| i + 1);
        Self {
            t0: self.t0,
            seed: self.seed,
            controls: self.controls[..n].to_vec(),
            actions: self.actions[..n.min(self.actions.len())].to_vec(),
        }
    }

    pub fn covering(&self, t0: i32, end_ms: i32) -> Self {
        let mut run = self.starting_at(t0).unwrap_or_else(|_| self.padded(self.t0, 0));
        let gap = i64::from(end_ms) - i64::from(run.end_ms());
        if gap > 0 {
            let len = run.controls.len() + (gap as usize).div_ceil(10);
            run.controls.resize(len, Controls::default());
        }
        run
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_write_round_trip_keeps_seed_and_exact_floats() {
        let text = "T0 -1510 123456\n0 0 0\n1 0 -0.9133858\n1 1 0.007874016\n";
        let run = Run::parse(text).unwrap();
        assert_eq!(run.seed, Some(123456));
        assert_eq!(run.controls[1].steer.to_bits(), (-0.9133858f32).to_bits());
        assert_eq!(run.to_text(), text);
    }

    #[test]
    fn input_errors_report_the_bad_tick_before_simulation() {
        for bad in ["NaN 0 0", "0 0 inf", "1 0", "1 0 -1 2", "1 0 0 0 0"] {
            let error = Run::parse(&format!("T0 0\n1 0 0\n{bad}\n")).unwrap_err();
            assert!(error.to_string().contains("line 3"), "{error}");
        }
        assert!(Run::parse("T0 2147483640\n1 0 0\n").is_err());
        assert_eq!(Run::blank(-1500).at(i32::MAX), Controls::default());
        assert_eq!(Run::blank(100).index(i32::MIN), None);
    }

    #[test]
    fn action_only_ticks_survive_trimming_and_padding() {
        let run = Run::parse("T0 100 7\n0 0 0\n0 0 0 32\n0 0 0\n0 0 0 4096\n0 0 0\n").unwrap();
        let trimmed = run.trimmed();
        assert_eq!(trimmed.end_ms(), 140);
        assert_eq!(trimmed.action_at(110), 32);
        assert_eq!(trimmed.action_at(120), 0);
        assert_eq!(trimmed.action_at(130), 4096);
        for padded in [trimmed.starting_at(-20).unwrap(), trimmed.covering(-20, 200)] {
            assert_eq!(padded.action_at(100), 0);
            assert_eq!(padded.action_at(110), 32);
            assert_eq!(padded.action_at(130), 4096);
            assert_eq!(padded.action_at(140), 0);
        }
        for bits in ["-1", "32.5", "2", "4294967296", "32 64"] {
            assert!(Run::parse(&format!("T0 0\n0 0 0 {bits}\n")).is_err(), "{bits}");
        }
    }

    #[test]
    fn a_run_with_no_ticks_round_trips() {
        let run = Run::parse("T0 -1500\n").unwrap();
        assert_eq!(run, Run::blank(-1500));
        assert_eq!(run.to_text(), "T0 -1500\n");
    }

    #[test]
    fn trimmed_drops_only_trailing_neutral_ticks() {
        let run = Run::parse("T0 -1500 7\n0 0 0\n1 0 0.5\n0 0 0\n0 0 0\n").unwrap();
        assert_eq!(run.trimmed().to_text(), "T0 -1500 7\n0 0 0\n1 0 0.5\n");
        assert!(Run::parse("T0 0\n0 0 0\n").unwrap().trimmed().controls.is_empty());
    }

    #[test]
    fn covering_pads_with_neutral_and_keeps_every_tick() {
        let run = Run::parse("T0 -400 9\n1 0 -1\n0 1 0.25\n").unwrap();
        let wide = run.covering(-1500, 100);
        assert_eq!((wide.t0, wide.seed, wide.end_ms()), (-1500, Some(9), 100));
        for ms in (-1600..200).step_by(10) {
            assert_eq!(wide.at(ms), run.at(ms), "{ms}");
        }
    }

    #[test]
    fn set_before_t0_is_ignored_and_after_end_extends() {
        let mut run = Run::parse("T0 100\n1 0 0\n").unwrap();
        run.set(50, Controls { gas: 1.0, brake: 0.0, steer: 1.0 });
        assert_eq!(run.controls.len(), 1);
        run.set(130, Controls { gas: 0.0, brake: 1.0, steer: -1.0 });
        assert_eq!(run.controls.len(), 4);
        assert_eq!(run.at(110), Controls::default());
        assert_eq!(run.at(135).brake, 1.0);
        assert_eq!(run.at(90), Controls::default());
    }

    #[test]
    fn tick_needs_the_grid_and_coverage_index_does_not() {
        let run = Run::parse("T0 -1450\n1 0 -0.5\n0 1 0.25\n").unwrap();
        assert_eq!(run.tick(-1440).unwrap(), 1);
        for ms in [-1460, -1449, -1420] {
            assert!(run.tick(ms).is_err(), "{ms}");
        }
        assert_eq!(run.index(-1420), Some(3));
        assert_eq!(run.index(-1460), None);
    }
}
