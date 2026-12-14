mod archives;
mod decode;
mod model;
mod register;

use crate::statics::{self, MapAssets, Selection};
use anyhow::{Context, Result};
use gearbox_engine::{
    Iso,
    dyna::{Dyna, DynaModel, KinematicModel},
    ghost::PlaybackTarget,
    race::GateRecord,
};

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Instance {
    pub model: DynaModel,
    pub shape: u32,
    pub animation: Option<u32>,
    pub phase: f32,
    pub placement: Iso,
}

#[derive(Clone)]
pub struct Built {
    pub statics: gearbox_engine::static_world::StaticWorld,
    pub selection: Selection,
    pub gates: Vec<GateRecord>,
    pub animations: Vec<KinematicModel>,
    pub instances: Vec<Instance>,
}

pub fn build(map: &gearbox_gbx::Map, assets: &MapAssets<'_>) -> Result<Built> {
    build_for(map, assets, PlaybackTarget::Client)
}

pub(crate) fn build_for(
    map: &gearbox_gbx::Map,
    assets: &MapAssets<'_>,
    target: PlaybackTarget,
) -> Result<Built> {
    let (mut source, items) = statics::build::static_items(map, assets)?;
    let mut decoder = decode::Decoder::new(map, assets.packs, target);
    decoder.traverse(map, &mut source, &items).context("building map animations")?;
    let selection = Selection { omitted_items: decoder.omitted };
    let effects = std::mem::take(&mut source.gameplay);
    let mut prepared = std::collections::HashSet::new();
    for body in &decoder.bodies {
        statics::shapes::prepare(&mut source.shapes, body.shape, &mut prepared);
    }
    let statics = statics::finish(map, source, items, &selection)?;
    let gates = crate::gameplay::gates::build(&statics, &effects)?;
    Ok(Built { statics, selection, gates, animations: decoder.animations, instances: decoder.bodies })
}

const REGISTRATION_COEFFICIENT: f32 = 1.9;
const INITIAL_RANDOM_SEED: u32 = 0x4174_7526;

pub fn manager(start: u32) -> Dyna {
    Dyna {
        coefficient: REGISTRATION_COEFFICIENT,
        gravity: gearbox_engine::Vec3::new(0.0, -10.0, 0.0),
        race_origin: start,
        rng: INITIAL_RANDOM_SEED,
        ..Dyna::default()
    }
}
