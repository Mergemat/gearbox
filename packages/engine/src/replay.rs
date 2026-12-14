use std::{collections::VecDeque, sync::Arc};

use crate::{Controls, Savestate};

const STRIDE: usize = 8;
const MAX_STATES: usize = 32;

#[derive(Default)]
pub struct ReplayCache {
    origin: Option<Arc<Savestate>>,
    seed: Option<u32>,
    controls: Vec<Controls>,
    states: VecDeque<(usize, Arc<Savestate>)>,
}

impl ReplayCache {
    pub fn reach(
        &mut self,
        origin: &Arc<Savestate>,
        seed: Option<u32>,
        controls: impl ExactSizeIterator<Item = Controls>,
    ) -> Arc<Savestate> {
        let end = controls.len();
        if self.seed != seed || self.origin.as_ref().is_none_or(|old| !Arc::ptr_eq(old, origin)) {
            self.states.clear();
            self.controls.clear();
            self.seed = seed;
            self.origin = Some(origin.clone());
        }

        let mut common = 0;
        let mut controls = controls.peekable();
        while let Some(old) = self.controls.get(common) {
            if controls.next_if(|c| c.bits() == old.bits()).is_none() {
                break;
            }
            common += 1;
        }
        while self.states.back().is_some_and(|(tick, _)| *tick > common) {
            self.states.pop_back();
        }
        let (start, saved) = self.states.back().map_or((0, origin), |(tick, state)| (*tick, state));
        if start == end && !self.states.is_empty() {
            return saved.clone();
        }

        let mut session = saved.fork();
        session.seed = seed;
        self.controls.truncate(common);
        self.controls.extend(controls);
        for tick in start..end {
            session.step(self.controls[tick]);
            let next = tick + 1;
            if (next == common || next.is_multiple_of(STRIDE))
                && next < end
                && end - next < MAX_STATES * STRIDE
            {
                self.remember(next, Arc::new(session.save()));
            }
        }
        let result = Arc::new(session.into_savestate());
        self.remember(end, result.clone());
        result
    }

    fn remember(&mut self, tick: usize, state: Arc<Savestate>) {
        if self.states.len() == MAX_STATES {
            self.states.pop_front();
        }
        self.states.push_back((tick, state));
    }
}
