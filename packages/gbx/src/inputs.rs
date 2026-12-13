use anyhow::{Result, bail, ensure};
use serde::Serialize;

pub const TICK_MS: i32 = 10;

#[derive(Debug, Clone, Serialize)]
pub struct PlayerInputs {
    pub version: i32,
    pub start_offset_ms: Option<i32>,
    pub ticks: usize,
    #[serde(skip)]
    pub data: Vec<u8>,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize)]
pub struct TickInput {
    pub steer: i8,
    pub gas: bool,
    pub brake: bool,
}

#[derive(Debug, Clone, Serialize)]
pub struct Event {
    pub tick: usize,
    pub kind: EventKind,
}

#[derive(Debug, Clone, Copy, Serialize, PartialEq)]
pub enum EventKind {
    Respawn,
    SecondaryRespawn,
    Horn(bool),
}

#[derive(Debug, Clone, Serialize)]
pub struct DecodedInputs {
    pub start_offset_ms: i32,
    pub ticks: Vec<TickInput>,
    pub events: Vec<Event>,
    pub truncated_at: Option<usize>,
    pub state_words: Vec<(usize, u64)>,
    pub extra_words: Vec<(usize, u32)>,
}

struct Bits<'a> {
    data: &'a [u8],
    pos: usize,
}

struct OutOfBits;

impl<'a> Bits<'a> {
    fn bit(&mut self) -> Result<bool, OutOfBits> {
        let byte = *self.data.get(self.pos / 8).ok_or(OutOfBits)?;
        let v = byte & (1 << (self.pos % 8)) != 0;
        self.pos += 1;
        Ok(v)
    }

    fn num(&mut self, bits: u32) -> Result<u64, OutOfBits> {
        let mut v = 0u64;
        for i in 0..bits {
            v |= (self.bit()? as u64) << i;
        }
        Ok(v)
    }

    fn state(&mut self, previous: u64, width: u32) -> Result<Option<u64>, OutOfBits> {
        let held = previous & 0x07ff_ffef;
        if self.bit()? {
            Ok((held != previous).then_some(held))
        } else if self.bit()? {
            Ok(Some((held & !(3 << 5)) | self.num(2)? << 5))
        } else {
            Ok(Some(self.num(width)?))
        }
    }

    fn extra(&mut self) -> Result<Option<u32>, OutOfBits> {
        if self.bit()? { Ok(None) } else { Ok(Some(self.num(32)? as u32)) }
    }

    fn controls(&mut self, mode: Mode, previous: TickInput) -> Result<TickInput, OutOfBits> {
        match mode {
            Mode::Vehicle if self.bit()? => Ok(previous),
            Mode::Vehicle => {
                Ok(TickInput { steer: self.num(8)? as u8 as i8, gas: self.bit()?, brake: self.bit()? })
            }
            Mode::Character => {
                if !self.bit()? {
                    self.num(8)?;
                }
                Ok(TickInput::default())
            }
            Mode::NotStarted => Ok(TickInput::default()),
        }
    }

    fn rest_is_zero(&self) -> bool {
        let total = self.data.len() * 8;
        (self.pos..total).all(|p| self.data[p / 8] & (1 << (p % 8)) == 0)
    }
}

#[derive(Clone, Copy, PartialEq)]
enum Mode {
    NotStarted,
    Character,
    Vehicle,
}

enum Incomplete {
    State,
    Extra,
    Controls,
}

impl DecodedInputs {
    fn truncate(&mut self, section: Incomplete, total: usize) {
        let tick = self.ticks.len();
        self.state_words.push((tick + usize::from(!matches!(section, Incomplete::State)), 0));
        self.extra_words.push((tick + usize::from(matches!(section, Incomplete::Controls)), 0));
        self.truncated_at = Some(tick);
        self.ticks.resize(total, TickInput::default());
    }
}

impl PlayerInputs {
    pub fn decode(&self) -> Result<DecodedInputs> {
        ensure!(self.version > 8, "input version {} is ShootMania-style and not supported", self.version);
        let start_offset_ms = self.start_offset_ms.unwrap_or(0);
        let max_ticks = (i64::from(i32::MAX) - i64::from(start_offset_ms)) / i64::from(TICK_MS);
        ensure!(self.ticks <= max_ticks as usize, "input duration exceeds i32 race time");
        let state_bits = if self.version == 11 { 33 } else { 34 };
        let mut r = Bits { data: &self.data, pos: 0 };
        let mut horn = false;
        let mut state = 0;
        let mut out = DecodedInputs {
            start_offset_ms,
            ticks: Vec::with_capacity(self.ticks),
            events: Vec::new(),
            truncated_at: None,
            state_words: Vec::new(),
            extra_words: Vec::new(),
        };

        for tick in 0..self.ticks {
            let Ok(update) = r.state(state, state_bits) else {
                out.truncate(Incomplete::State, self.ticks);
                break;
            };
            if let Some(word) = update {
                state = word;
                out.state_words.push((tick, state));
            }
            let mode = match state & 0xF {
                0 => Mode::NotStarted,
                2 | 4 => Mode::Vehicle,
                k @ (0xC | 0xD) => {
                    bail!("input kind 0x{k:X} (float steering) at tick {tick} is not decoded yet")
                }
                _ => Mode::Character,
            };
            let pressed = state & (1 << 6) != 0;
            if mode == Mode::Vehicle && pressed != horn {
                horn = pressed;
                out.events.push(Event { tick, kind: EventKind::Horn(horn) });
            }
            if state & (1 << 31) != 0 {
                out.events.push(Event { tick, kind: EventKind::Respawn });
            }
            if state & (1 << 33) != 0 {
                out.events.push(Event { tick, kind: EventKind::SecondaryRespawn });
            }
            let Ok(extra) = r.extra() else {
                out.truncate(Incomplete::Extra, self.ticks);
                break;
            };
            if let Some(word) = extra {
                out.extra_words.push((tick, word));
            }
            let previous = out.ticks.last().copied().unwrap_or_default();
            let Ok(controls) = r.controls(mode, previous) else {
                out.truncate(Incomplete::Controls, self.ticks);
                break;
            };
            out.ticks.push(controls);
        }
        if out.truncated_at.is_none() && !r.rest_is_zero() {
            bail!("input bitstream has {} unread non-zero bits", self.data.len() * 8 - r.pos);
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn incomplete_ticks_clear_only_the_fields_already_read_on_the_next_tick() {
        for (data, state_at, extra_at) in [(vec![], 0, 0), (vec![1], 1, 0), (vec![8, 0, 0, 0, 16], 1, 1)] {
            let decoded =
                PlayerInputs { version: 12, start_offset_ms: None, ticks: 2, data }.decode().unwrap();
            assert_eq!(decoded.truncated_at, Some(0));
            assert_eq!(decoded.ticks, [TickInput::default(); 2]);
            assert_eq!(decoded.state_words.last(), Some(&(state_at, 0)));
            assert_eq!(decoded.extra_words.last(), Some(&(extra_at, 0)));
        }
    }

    #[test]
    fn impossible_duration_fails_before_allocating_ticks() {
        assert!(
            PlayerInputs { version: 12, start_offset_ms: Some(i32::MAX), ticks: usize::MAX, data: vec![] }
                .decode()
                .is_err()
        );
    }

    #[test]
    fn respawn_flags_clear_when_controls_are_reused() {
        let decoded = PlayerInputs {
            version: 12,
            start_offset_ms: Some(0),
            ticks: 6,
            data: vec![8, 0, 0, 0, 48, 2, 0, 0, 128, 172, 35, 0, 0, 0, 224, 8, 0, 0, 0, 240, 1],
        }
        .decode()
        .unwrap();
        let mut word = 0;
        let states: Vec<_> = (0..6)
            .map(|tick| {
                for &(_, next) in decoded.state_words.iter().filter(|(at, _)| *at == tick) {
                    word = next;
                }
                word & ((1 << 31) | (1 << 33))
            })
            .collect();
        assert_eq!(states, [0, 1 << 31, 0, 1 << 33, 0, 0]);
    }

    #[test]
    fn abbreviated_inputs_keep_buttons_and_clear_transient_flags() {
        let decoded = PlayerInputs {
            version: 12,
            start_offset_ms: Some(0),
            ticks: 3,
            data: vec![72, 0, 2, 224, 159, 74, 215, 1],
        }
        .decode()
        .unwrap();
        assert_eq!(decoded.state_words, [(0, 0x3_f800_8012), (1, 0x8002), (2, 0x8042)]);
        assert!(decoded.ticks.iter().all(|t| t.steer == 42 && t.gas && !t.brake));
    }
}
