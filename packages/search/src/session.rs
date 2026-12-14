use crate::input::Timeline;
use anyhow::{Context, Result};
use gearbox_engine::{Savestate, Session};
use std::path::Path;

pub fn open(packs: &Path, map: &Path, inputs: Option<&Timeline>) -> Result<Session> {
    gearbox_world::open_file(
        map,
        packs,
        gearbox_world::OpenOptions {
            t0: inputs.map_or(-1500, |t| t.t0),
            seed: inputs.and_then(|t| t.seed),
            car: None,
            start_landmark: None,
        },
    )
    .with_context(|| format!("opening {}", map.display()))
}

pub trait Origin: Sync {
    fn native(&self) -> Result<Session>;
}

impl Origin for Session {
    fn native(&self) -> Result<Session> {
        Ok(self.clone())
    }
}

impl Origin for Savestate {
    fn native(&self) -> Result<Session> {
        Ok(self.fork())
    }
}
