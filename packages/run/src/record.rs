use std::path::Path;

use anyhow::{Context, Result, ensure};
use gearbox_engine::{Controls, Session, ghost::PlaybackTarget, race::replay::InputState};
use gearbox_gbx::inputs::{DecodedInputs, EventKind};
use gearbox_gbx::{Ghost, Map, Replay};
use gearbox_packs::packs::PackSet;
use gearbox_world::OpenOptions;

use crate::Run;

const COUNTDOWN_MS: i32 = -1500;
const OVERRUN_TICKS: usize = 100;
const STEER_LIMIT_KEYS: u64 = 1 << 15 | 1 << 17 | 1 << 19 | 1 << 21 | 1 << 23;
const STEER_LIMITS: [f32; 5] = [0.2, 0.4, 0.6, 0.8, 1.0];

#[derive(Clone, Debug, PartialEq)]
pub struct Record {
    pub run: Run,
    pub respawns: Vec<Respawn>,
    pub time_ms: i32,
    pub checkpoints_ms: Vec<i32>,
    pub player: Option<String>,
    pub build: Option<String>,
    pub start_landmark: Option<u32>,
    playback: Playback,
}

#[derive(Clone, Debug, PartialEq)]
enum Playback {
    Controls,
    Ghost { states: Vec<InputState>, starting_steer_limit: Option<(usize, f32)>, author_clones: bool },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Respawn {
    pub tick: usize,
    pub standing: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Driven {
    pub finish_ms: Option<i32>,
    pub waypoints: usize,
    pub position: [f32; 3],
}

impl Record {
    /// A `.Replay.Gbx` (its first finished ghost) or an inputs file (`from_run`).
    pub fn read(path: &Path) -> Result<Self> {
        if path.extension().is_some_and(|e| e == "inputs") {
            return Self::from_run(Run::read(path)?).with_context(|| format!("reading {}", path.display()));
        }
        let bytes = std::fs::read(path).with_context(|| format!("reading {}", path.display()))?;
        Self::parse(&bytes).with_context(|| format!("reading the record in {}", path.display()))
    }

    pub fn parse(bytes: &[u8]) -> Result<Self> {
        Self::from_replay(&Replay::parse(bytes)?)
    }

    /// An inputs file's run (search output), driven tick by tick as `Session::step` drives controls, which is how
    /// search scored it. Its time is where its inputs end: cut the file at its finish tick to carry the finish.
    pub fn from_run(run: Run) -> Result<Self> {
        ensure!(!run.controls.is_empty(), "the inputs are empty");
        ensure!(run.actions.iter().all(|&a| a == 0), "the inputs press actions (respawns)");
        Ok(Self {
            time_ms: run.end_ms(),
            run,
            respawns: Vec::new(),
            checkpoints_ms: Vec::new(),
            player: None,
            build: None,
            start_landmark: None,
            playback: Playback::Controls,
        })
    }

    pub fn from_replay(replay: &Replay) -> Result<Self> {
        let ghost = replay
            .ghosts
            .iter()
            .find(|g| g.race_time_ms.is_some() && !g.inputs.is_empty())
            .context("no finished ghost with inputs")?;
        Self::from_ghost(ghost)
    }

    pub fn from_ghost(ghost: &Ghost) -> Result<Self> {
        let time_ms = ghost.race_time_ms.context("the ghost didn't finish")?;
        let inputs = ghost.inputs.first().context("the ghost has no inputs")?.decode()?;
        ensure!(!inputs.ticks.is_empty(), "the ghost has no input ticks");
        let start = if inputs.start_offset_ms >= 0 { COUNTDOWN_MS } else { inputs.start_offset_ms };
        // The session starts at least two ticks before the race, even for a −10 ms input offset.
        let t0 = gearbox_engine::session::Clock::new(start).map_err(anyhow::Error::msg)?.race_ms;
        let offset = i64::from(inputs.start_offset_ms);
        ensure!(
            offset + 10 * inputs.ticks.len() as i64 <= i64::from(i32::MAX),
            "ghost inputs exceed race time"
        );
        let countdown = ((offset - i64::from(t0)) / 10) as usize;
        let mut respawns = Vec::new();
        let mut actions = vec![0; countdown + inputs.ticks.len()];
        // The race reads no input before 0 ms, so a respawn recorded during the countdown does nothing.
        let read = |tick: usize| tick != 0 && offset + 10 * tick as i64 >= 0;
        for event in inputs.events.iter().filter(|e| read(e.tick)) {
            let (standing, bits) = match event.kind {
                EventKind::Respawn => (false, 0x20),
                EventKind::SecondaryRespawn => (true, 0x1000),
                EventKind::Horn(_) => continue,
            };
            let tick = countdown + event.tick;
            *actions.get_mut(tick).context("respawn outside input coverage")? |= bits;
            respawns.push(Respawn { tick, standing });
        }
        let mut input_states = input_states(&inputs, countdown);
        let first_tick = if inputs.start_offset_ms > 0 { (-COUNTDOWN_MS / 10) as usize } else { countdown };
        let first = input_states[countdown];
        input_states[first_tick..countdown].fill(first);
        let starting_steer_limit = starting_steer_limit(ghost, &inputs).map(|limit| (first_tick, limit));
        let controls = input_states
            .iter()
            .enumerate()
            .map(|(index, state)| {
                if index > countdown && state.bits.0 & 0xf != input_states[index - 1].bits.0 & 0xf {
                    return Controls::default();
                }
                let [steer, gas, brake, _] = state.axes;
                Controls { gas, brake, steer }
            })
            .collect();
        Ok(Self {
            run: Run {
                t0,
                actions,
                seed: ghost.validation_seed.map(|s| s as u32).filter(|&s| s != 0),
                controls,
            },
            respawns,
            time_ms,
            checkpoints_ms: ghost.checkpoints_ms.iter().flatten().copied().collect(),
            player: ghost.nickname.clone().or_else(|| ghost.login.clone()),
            build: ghost.exe_version.clone(),
            start_landmark: ghost.start_landmark,
            playback: Playback::Ghost {
                states: input_states,
                starting_steer_limit,
                author_clones: ghost.validate_with_clones,
            },
        })
    }

    pub fn build_date(&self) -> Option<&str> {
        let build = self.build.as_deref()?;
        let at = build.find("date=")? + "date=".len();
        build.get(at..at + 10)
    }

    pub fn open(&self, map: &Map, packs: &PackSet) -> Result<Session> {
        self.open_target(map, packs, PlaybackTarget::Client)
    }

    /// Use the dedicated server's obstacle bodies and GNU math for clone rotations.
    /// Pass the replay's `embedded_map()` to include its author tracks.
    #[cfg(all(target_os = "linux", target_env = "gnu"))]
    pub fn open_for_validation(&self, map: &Map, packs: &PackSet) -> Result<Session> {
        self.open_target(map, packs, PlaybackTarget::DedicatedServer)
    }

    fn open_target(&self, map: &Map, packs: &PackSet, target: PlaybackTarget) -> Result<Session> {
        self.open_prepared(&gearbox_world::Prepared::new_for_target(map, packs, target)?)
    }

    /// Replay many independent records on the same prepared course. Each
    /// session still gets its own countdown, seed, start and clone settings.
    pub fn open_prepared(&self, prepared: &gearbox_world::Prepared<'_>) -> Result<Session> {
        let options = OpenOptions { t0: self.run.t0, seed: self.run.seed, car: None };
        prepared.open_record(options, self.start_landmark, self.uses_author_clones())
    }

    pub fn drive(&self, map: &Map, packs: &PackSet) -> Result<Driven> {
        Ok(self.drive_from(self.open(map, packs)?))
    }

    pub fn applied(&self, map: &Map, packs: &PackSet) -> Result<Run> {
        let mut session = self.open(map, packs)?;
        self.prepare(&mut session);
        let mut controls = Vec::with_capacity(self.run.controls.len());
        for tick in 0..self.run.controls.len() {
            ensure!(self.step(&mut session, tick), "respawn at tick {tick} without a spawn");
            controls.push(session.applied);
        }
        Ok(Run { t0: self.run.t0, seed: self.run.seed, controls, actions: self.run.actions.clone() })
    }

    fn prepare(&self, session: &mut Session) {
        session.seed = self.run.seed;
        if !self.respawns.is_empty() {
            session.track_respawns();
        }
    }

    pub fn drive_from(&self, mut session: Session) -> Driven {
        self.prepare(&mut session);
        let finish = |s: &Session| s.race().and_then(|r| r.finish).map(|t| t as i32);
        let ticks = ((i64::from(self.time_ms) - i64::from(self.run.t0)).max(0) as usize).div_ceil(10);
        for tick in 0..ticks.max(self.run.controls.len()) + OVERRUN_TICKS {
            if !self.step(&mut session, tick) || finish(&session).is_some() {
                break;
            }
        }
        Driven {
            finish_ms: finish(&session),
            waypoints: session.crossing_waypoints().len(),
            position: session.vehicle().pos.to_array(),
        }
    }

    fn uses_author_clones(&self) -> bool {
        !matches!(self.playback, Playback::Ghost { author_clones: false, .. })
    }

    pub fn step(&self, session: &mut Session, tick: usize) -> bool {
        session.seed = self.run.seed;
        // A caller can also supply a session opened independently of this record.
        if tick == 0 && !self.uses_author_clones() && !session.config.ghosts.clones.is_empty() {
            std::sync::Arc::make_mut(&mut session.config).ghosts = Default::default();
        }
        if let Playback::Ghost { starting_steer_limit: Some((start, limit)), .. } = &self.playback
            && tick == *start
        {
            session.vehicle.steer_limit = *limit;
        }
        for respawn in self.respawns.iter().filter(|r| r.tick == tick) {
            if !session.respawn(respawn.standing) {
                return false;
            }
        }
        let controls = self.run.controls.get(tick).or(self.run.controls.last()).copied().unwrap_or_default();
        match &self.playback {
            Playback::Controls => session.step(controls),
            Playback::Ghost { states, .. } => {
                let input = states.get(tick).or(states.last()).copied().unwrap_or_default();
                session.step_with_input(controls, input);
            }
        }
        true
    }
}

fn starting_steer_limit(ghost: &Ghost, inputs: &DecodedInputs) -> Option<f32> {
    if inputs.start_offset_ms < 0 {
        return None;
    }
    let mut held = 0;
    let first_press = inputs
        .state_words
        .iter()
        .find(|&&(tick, word)| {
            let pressed = word & !held & STEER_LIMIT_KEYS;
            held = word;
            tick > 0 && pressed != 0
        })
        .map_or(usize::MAX, |&(tick, _)| tick);
    let end = inputs
        .events
        .iter()
        .filter_map(|event| match event.kind {
            EventKind::Respawn | EventKind::SecondaryRespawn if event.tick > 0 => Some(event.tick),
            _ => None,
        })
        .min()
        .unwrap_or(usize::MAX)
        .min(first_press);
    let entity =
        ghost.record_entities().find(|entity| entity.class_id == gearbox_gbx::record::CLASS_VEHICLE_VIS)?;
    let samples: Vec<_> = entity
        .samples
        .iter()
        .filter_map(|sample| {
            let elapsed = i64::from(sample.time_ms) - i64::from(inputs.start_offset_ms);
            let tick = usize::try_from(elapsed).ok()? / 10;
            let raw = inputs.ticks.get(tick)?;
            (tick < end).then_some((f32::from(raw.steer) / 127.0, sample.vehicle.as_ref()?.steer))
        })
        .collect();
    sample_steer_limit(&samples)
}

fn sample_steer_limit(samples: &[(f32, f32)]) -> Option<f32> {
    let mut limits = STEER_LIMITS.into_iter().filter(|&limit| {
        [false, true].into_iter().any(|clamp| {
            samples.iter().all(|&(raw, applied)| {
                let expected = if clamp { raw.clamp(-limit, limit) } else { raw * limit };
                (expected - applied).abs() < 0.012
            })
        })
    });
    let limit = limits.next()?;
    limits.next().is_none().then_some(limit)
}

fn input_states(inputs: &DecodedInputs, countdown: usize) -> Vec<InputState> {
    let mut words = inputs.state_words.iter().peekable();
    let mut extras = inputs.extra_words.iter().peekable();
    let mut state = InputState::default();
    let mut states = vec![state; countdown];
    for (tick, controls) in inputs.ticks.iter().enumerate() {
        while let Some(&(_, word)) = words.next_if(|(t, _)| *t <= tick) {
            let packed = InputState::from_packed_bits(word);
            state.bits = packed.bits;
            state.buttons = packed.buttons;
        }
        while let Some(&(_, word)) = extras.next_if(|(t, _)| *t <= tick) {
            state.shorts = [word as u16, (word >> 16) as u16];
        }
        state.axes = [
            f32::from(controls.steer) / 127.0,
            f32::from(u8::from(controls.gas)),
            f32::from(u8::from(controls.brake)),
            0.0,
        ];
        states.push(state);
    }
    states
}

#[cfg(test)]
mod tests {
    use super::*;

    fn record(build: &str) -> Record {
        Record {
            run: Run { t0: COUNTDOWN_MS, seed: None, controls: vec![], actions: vec![] },
            respawns: vec![],
            time_ms: 0,
            checkpoints_ms: vec![],
            player: None,
            build: Some(build.into()),
            start_landmark: None,
            playback: Playback::Controls,
        }
    }

    #[test]
    fn only_ghost_playback_requires_the_clone_validation_flag() {
        let mut ghost = Ghost {
            race_time_ms: Some(10),
            inputs: vec![gearbox_gbx::inputs::PlayerInputs {
                version: 12,
                start_offset_ms: Some(0),
                ticks: 1,
                data: vec![0; 10],
            }],
            ..Default::default()
        };
        let original = Record::from_ghost(&ghost).unwrap();
        ghost.validate_with_clones = true;
        let with_clones = Record::from_ghost(&ghost).unwrap();
        assert!(!original.uses_author_clones());
        assert!(with_clones.uses_author_clones());
        assert!(Record::from_run(original.run).unwrap().uses_author_clones());
    }

    #[test]
    fn respawns_count_from_the_race_start_by_their_recorded_time() {
        let mut ghost = Ghost {
            race_time_ms: Some(60),
            inputs: vec![gearbox_gbx::inputs::PlayerInputs {
                version: 12,
                start_offset_ms: Some(0),
                ticks: 6,
                data: vec![8, 0, 0, 0, 48, 2, 0, 0, 128, 172, 35, 0, 0, 0, 224, 8, 0, 0, 0, 240, 1],
            }],
            ..Default::default()
        };
        // Respawn at tick 1 and standing respawn at tick 3. Keep presses at exactly 0 ms.
        for (start, expected) in [
            (0, vec![(10, false), (30, true)]),
            (-10, vec![(0, false), (20, true)]),
            (-20, vec![(10, true)]),
            (-30, vec![(0, true)]),
            (-40, vec![]),
            (-1530, vec![]),
        ] {
            ghost.inputs[0].start_offset_ms = Some(start);
            let Record { run, respawns, .. } = Record::from_ghost(&ghost).unwrap();
            let time = |tick: usize| run.t0 + 10 * tick as i32;
            let pressed: Vec<_> = respawns.iter().map(|r| (time(r.tick), r.standing)).collect();
            assert_eq!(pressed, expected, "inputs from {start} ms");
            let actions = run.actions.iter().enumerate().filter(|&(_, &a)| a != 0);
            let actions: Vec<_> = actions.map(|(tick, &a)| (time(tick), a)).collect();
            let bits: Vec<_> =
                expected.iter().map(|&(ms, standing)| (ms, if standing { 0x1000 } else { 0x20 })).collect();
            assert_eq!(actions, bits);
        }
    }

    #[test]
    fn short_countdown_aligns_controls_and_respawns_with_the_session_clock() {
        let ghost = Ghost {
            race_time_ms: Some(20),
            inputs: vec![gearbox_gbx::inputs::PlayerInputs {
                version: 12,
                start_offset_ms: Some(-10),
                ticks: 3,
                data: vec![8, 0, 0, 0, 16, 64, 8, 0, 0, 0, 242, 1],
            }],
            ..Default::default()
        };
        let record = Record::from_ghost(&ghost).unwrap();
        assert_eq!(record.run.t0, -20);
        assert_eq!(record.run.end_ms(), 20);
        assert_eq!(record.run.at(-20), Controls::default());
        assert_eq!(record.run.at(-10).gas, 1.0);
        assert_eq!(record.run.actions, [0, 0, 0x20, 0]);
        assert_eq!(record.respawns, [Respawn { tick: 2, standing: false }]);
        let Playback::Ghost { states, .. } = record.playback else { panic!() };
        assert_eq!(states[0], InputState::default());
        assert_eq!(states[1].axes[1], 1.0);
    }

    #[test]
    fn direct_inputs_have_no_ghost_state_and_require_playable_controls() {
        assert!(Record::from_run(Run::blank(0)).is_err());
        assert!(Record::from_run(Run::parse("T0 0\n1 0 0 32\n").unwrap()).is_err());
        let record = Record::from_run(Run::parse("T0 -10\n0 0 0\n1 0 0.5\n").unwrap()).unwrap();
        assert_eq!(record.playback, Playback::Controls);
        assert_eq!(record.time_ms, 10);
    }

    #[test]
    fn initial_steering_requires_consistent_samples() {
        assert_eq!(sample_steer_limit(&[(1.0, 0.4), (-1.0, 1.0)]), None);
        assert_eq!(sample_steer_limit(&[(1.0, -0.4)]), None);
        assert_eq!(sample_steer_limit(&[(0.0, 0.003921628)]), None);
    }

    #[test]
    fn analog_samples_can_identify_a_carried_steering_limit() {
        let samples = [(2.0 / 127.0, 0.003921628), (18.0 / 127.0, 0.05098045), (33.0 / 127.0, 0.09803927)];
        assert_eq!(sample_steer_limit(&samples), Some(0.4));
    }

    #[test]
    fn the_build_date_comes_from_the_exe_version() {
        let r = record("Trackmania date=2022-11-16_12_57 git=115165-0f026e419dc GameVersion=3.3.0");
        assert_eq!(r.build_date(), Some("2022-11-16"));
        assert_eq!(record("Trackmania GameVersion=3.3.0").build_date(), None);
    }
}
