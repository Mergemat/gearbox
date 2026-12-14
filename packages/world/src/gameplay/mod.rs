pub(crate) mod gates;
mod player;
mod scene;

use crate::statics::MapAssets;
use anyhow::{Context, Result};
use gearbox_engine::{
    Iso,
    race::{self, Race, RaceWaypoint, Rules, WaypointFlags},
};
pub use scene::{EntityBinding, EntityKind};

#[derive(Clone, Debug, PartialEq)]
pub struct Gameplay {
    pub race: Race,
    pub settings: race::RaceRules,
    pub scene: gearbox_engine::arena::Scene,
    pub entities: Vec<EntityBinding>,
    pub ghost: gearbox_engine::arena::GhostTarget,
    pub spawn: u32,
    pub initial_pose: Iso,
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Layout {
    waypoints: Vec<RaceWaypoint>,
    checkpoints_per_lap: u32,
    spawn: u32,
    /// Waypoint index of each landmark in the order replays number them.
    recorded: Vec<u32>,
}

pub fn build(map: &gearbox_gbx::Map, assets: &MapAssets<'_>, start: u32, now: u32) -> Result<Gameplay> {
    layout(map, assets)?.gameplay(map, start, now, None)
}

pub(crate) fn layout(map: &gearbox_gbx::Map, assets: &MapAssets<'_>) -> Result<Layout> {
    let catalog = assets.geometry(map)?;
    let environment = crate::statics::packs::environment(map).map_err(anyhow::Error::msg)?;
    let mut landmarks = Vec::new();
    for block in &map.blocks {
        let Some(kind) = block_waypoint(block, &assets.assets, environment) else { continue };
        let pose = crate::statics::block_pose(map, block, &assets.assets, assets.packs, &catalog)?;
        let respawn =
            !assets.assets.block_in(&block.name, environment).block().is_some_and(|info| info.no_respawn);
        landmarks.push(landmark(&kind, block.waypoint.as_ref(), pose, pose, respawn)?);
    }
    let blocks = landmarks.len();
    let item_waypoints = crate::statics::item_waypoint_tags(map, &assets.assets, assets.packs)?;
    for (item, kind) in map.items.iter().zip(item_waypoints) {
        let Some(kind) = kind else { continue };
        let (pose, respawn_pose) = crate::statics::item_poses(map, item, &assets.assets, assets.packs)?;
        landmarks.push(landmark(&kind, item.waypoint.as_ref(), pose, respawn_pose, true)?);
    }
    let spawn = select_spawn(&landmarks)?;
    let recorded = recorded_order(&landmarks, blocks);
    let (waypoints, checkpoints_per_lap) = groups(landmarks);
    Ok(Layout { waypoints, checkpoints_per_lap, spawn, recorded })
}

impl Layout {
    pub(crate) fn gameplay(
        &self,
        map: &gearbox_gbx::Map,
        start: u32,
        now: u32,
        start_landmark: Option<u32>,
    ) -> Result<Gameplay> {
        let Layout { waypoints, checkpoints_per_lap, spawn, recorded } = self.clone();
        let spawn = match start_landmark {
            Some(landmark) => *recorded
                .get(landmark as usize)
                .with_context(|| format!("the map has no start landmark {landmark}"))?,
            None => spawn,
        };
        let initial_pose = Iso::from_array([0.0; 12]);
        let settings = race::RaceRules {
            start,
            mode_bits: LOCAL_RACE_MODE,
            checkpoints: checkpoints_per_lap,
            ..Default::default()
        };
        Ok(Gameplay {
            race: Race {
                rules: Rules {
                    mode: race::Mode::Race,
                    checkpoints_per_lap,
                    lap_race: map.lap_race,
                    laps: if map.lap_race { map.laps } else { 0 },
                    waypoints,
                    clear_untouched: false,
                },
                store: player::store(start),
                players: vec![player::build(start, spawn, 0)],
            },
            settings,
            scene: scene::build(now),
            entities: vec![EntityBinding { handle: 0, kind: EntityKind::Vehicle, index: 0 }],
            ghost: Default::default(),
            spawn,
            initial_pose,
        })
    }
}

pub(crate) fn block_waypoint(
    block: &gearbox_gbx::map::Block,
    assets: &gearbox_packs::assets::Assets,
    environment: &str,
) -> Option<String> {
    assets.block_in(&block.name, environment).block()?.waypoint.clone()
}

fn landmark(
    kind: &str,
    placed: Option<&gearbox_gbx::map::Waypoint>,
    pose: [u32; 12],
    respawn_pose: [u32; 12],
    respawn: bool,
) -> Result<(RaceWaypoint, bool)> {
    let flags = match kind {
        "Spawn" => WaypointFlags::SPAWN,
        "Checkpoint" => WaypointFlags::CHECKPOINT,
        "Goal" => WaypointFlags::GOAL,
        "StartFinish" => WaypointFlags(WaypointFlags::SPAWN.0 | WaypointFlags::GOAL.0),
        _ => anyhow::bail!("unsupported waypoint kind {kind}"),
    };
    let linked = placed.and_then(|waypoint| waypoint.tag.as_deref()) == Some("LinkedCheckpoint")
        && (flags.contains(WaypointFlags::CHECKPOINT) || flags.contains(WaypointFlags::GOAL));
    Ok((
        RaceWaypoint {
            flags,
            group: NO_GROUP,
            order: placed.map_or(0, |waypoint| waypoint.order as u32),
            pose: Iso::from_array(pose.map(f32::from_bits)),
            respawn_pose: Iso::from_array(
                (if flags.counts() { respawn_pose } else { pose }).map(f32::from_bits),
            ),
            linked: flags.counts(),
            respawn,
        },
        linked,
    ))
}

const LOCAL_RACE_MODE: u8 = 0x88;
const NO_GROUP: u32 = u32::MAX;
const LINKED_KEY: u32 = 0x8000_0000;

fn select_spawn(landmarks: &[(RaceWaypoint, bool)]) -> Result<u32> {
    landmarks
        .iter()
        .position(|(mark, _)| mark.flags == WaypointFlags::SPAWN)
        .or_else(|| landmarks.iter().position(|(mark, _)| mark.flags.contains(WaypointFlags::SPAWN)))
        .map(|index| index as u32)
        .context("map has no start")
}

/// The game numbers the landmarks on blocks first, with those that can start a run last, then the ones on items.
fn recorded_order(landmarks: &[(RaceWaypoint, bool)], blocks: usize) -> Vec<u32> {
    let starts = |index: usize| landmarks[index].0.flags.contains(WaypointFlags::SPAWN);
    let mut order: Vec<_> = (0..landmarks.len()).collect();
    order[..blocks].sort_by_key(|&index| starts(index));
    order.into_iter().map(|index| index as u32).collect()
}

fn groups(landmarks: Vec<(RaceWaypoint, bool)>) -> (Vec<RaceWaypoint>, u32) {
    let keys: Vec<_> = landmarks
        .iter()
        .enumerate()
        .map(|(index, (mark, linked))| {
            if mark.flags == WaypointFlags::SPAWN {
                NO_GROUP
            } else if *linked {
                mark.order | LINKED_KEY
            } else {
                index as u32
            }
        })
        .collect();
    let mut unique: Vec<_> = keys.iter().copied().filter(|&key| key != NO_GROUP).collect();
    gearbox_engine::numeric::quicksort(&mut unique, |left, right| match left.cmp(right) {
        std::cmp::Ordering::Less => -1,
        std::cmp::Ordering::Equal => 0,
        std::cmp::Ordering::Greater => 1,
    });
    unique.dedup();
    let mut checkpoints = std::collections::BTreeSet::new();
    let mut waypoints: Vec<_> = landmarks.into_iter().map(|(mark, _)| mark).collect();
    for (mark, key) in waypoints.iter_mut().zip(keys) {
        mark.group = unique.binary_search(&key).map_or(NO_GROUP, |index| index as u32);
        if mark.flags.contains(WaypointFlags::CHECKPOINT) {
            checkpoints.insert(key);
        }
    }
    (waypoints, checkpoints.len() as u32)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn layout(blocks: &[&str], items: &[&str]) -> Layout {
        let landmarks: Vec<_> = blocks
            .iter()
            .chain(items)
            .map(|kind| landmark(kind, None, [0; 12], [0; 12], true).unwrap())
            .collect();
        let spawn = select_spawn(&landmarks).unwrap();
        let recorded = recorded_order(&landmarks, blocks.len());
        let (waypoints, checkpoints_per_lap) = groups(landmarks);
        Layout { waypoints, checkpoints_per_lap, spawn, recorded }
    }

    fn start(layout: &Layout, landmark: Option<u32>) -> Result<u32> {
        let gameplay = layout.gameplay(&gearbox_gbx::Map::default(), 0, 0, landmark)?;
        assert_eq!(gameplay.race.players[0].player.landmark, gameplay.spawn);
        Ok(gameplay.spawn)
    }

    #[test]
    fn a_run_starts_from_the_landmark_it_recorded() {
        // A Royal map's five starts and their goals, in block order.
        let royal = layout(
            &[
                "Spawn", "Goal", "Spawn", "Spawn", "Goal", "Goal", "Goal", "Goal", "Spawn", "Goal", "Spawn",
                "Goal",
            ],
            &[],
        );
        assert_eq!(start(&royal, None).unwrap(), 0);
        for (landmark, spawn) in [(7, 0), (8, 2), (9, 3), (10, 8), (11, 10)] {
            assert_eq!(start(&royal, Some(landmark)).unwrap(), spawn);
        }
        assert!(start(&royal, Some(12)).is_err());
    }

    #[test]
    fn recorded_landmarks_list_block_starts_last_and_items_in_place() {
        let mixed = layout(&["StartFinish", "Checkpoint", "Spawn", "Goal"], &["Checkpoint", "Spawn", "Goal"]);
        assert_eq!(mixed.recorded, [1, 3, 0, 2, 4, 5, 6]);
    }
}
