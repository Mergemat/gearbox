use std::path::PathBuf;

use gearbox_gbx::map::BLOCK_SIZE;
use gearbox_gbx::record::CLASS_VEHICLE_VIS;
use gearbox_gbx::{Map, Replay};

fn replays(recursive: bool) -> Vec<PathBuf> {
    let root = PathBuf::from(std::env::var_os("GBX_TEST_DATA").expect("GBX_TEST_DATA")).join("replays");
    let mut out = vec![];
    let mut dirs = vec![root];
    while let Some(dir) = dirs.pop() {
        for entry in std::fs::read_dir(&dir).unwrap() {
            let entry = entry.unwrap();
            let path = entry.path();
            if recursive && entry.file_type().unwrap().is_dir() {
                dirs.push(path);
            } else if path.to_string_lossy().ends_with(".Replay.Gbx") {
                out.push(path);
            }
        }
    }
    assert!(!out.is_empty(), "no replays in GBX_TEST_DATA/replays");
    out.sort();
    out
}

fn spawns(map: &Map) -> Vec<[f32; 3]> {
    let blocks = map
        .blocks
        .iter()
        .filter(|b| b.waypoint.as_ref().is_some_and(|w| w.tag.as_deref() == Some("Spawn")))
        .map(|b| match b.free {
            Some((pos, _)) => pos,
            None => [
                (b.coord[0] as f32 + 0.5) * BLOCK_SIZE[0],
                (b.coord[1] as f32 - 8.0) * BLOCK_SIZE[1],
                (b.coord[2] as f32 + 0.5) * BLOCK_SIZE[2],
            ],
        });
    let items = map
        .items
        .iter()
        .filter(|i| i.waypoint.as_ref().is_some_and(|w| w.tag.as_deref() == Some("Spawn")))
        .map(|i| i.position);
    blocks.chain(items).collect()
}

#[test]
#[ignore = "requires GBX_TEST_DATA/replays"]
fn first_car_sample_is_at_the_spawn() {
    for path in replays(true) {
        let replay = Replay::parse(&std::fs::read(&path).unwrap()).unwrap();
        let map = Map::parse(replay.map_gbx.as_deref().unwrap()).unwrap();
        let spawns = spawns(&map);
        assert_eq!(spawns.len(), 1, "{path:?}: expected one spawn, got {spawns:?}");
        let spawn = spawns[0];
        for ghost in &replay.ghosts {
            let rec = ghost.record.as_ref().unwrap();
            let car = rec.entities.iter().find(|e| e.class_id == CLASS_VEHICLE_VIS).unwrap();
            let first = car.samples[0].vehicle.as_ref().unwrap().position;
            let horizontal = ((first[0] - spawn[0]).powi(2) + (first[2] - spawn[2]).powi(2)).sqrt();
            let vertical = first[1] - spawn[1];
            assert!(
                horizontal < 16.0 && (0.0..BLOCK_SIZE[1]).contains(&vertical),
                "{path:?}: car starts at {first:?}, spawn is {spawn:?}"
            );
        }
    }
}

#[test]
#[ignore = "requires GBX_TEST_DATA/replays"]
fn recorded_steer_matches_input_stream() {
    for path in replays(false) {
        let replay = Replay::parse(&std::fs::read(&path).unwrap()).unwrap();
        for ghost in &replay.ghosts {
            let inputs = ghost.inputs[0].decode().unwrap();
            let samples = &ghost
                .record
                .as_ref()
                .unwrap()
                .entities
                .iter()
                .find(|e| e.class_id == CLASS_VEHICLE_VIS)
                .unwrap()
                .samples;

            let race_time = ghost.race_time_ms.unwrap();
            assert!(
                inputs.start_offset_ms + inputs.ticks.len() as i32 * 10 >= race_time,
                "{path:?}: inputs end before finish"
            );

            let mut worst = 0f32;
            for s in samples {
                let tick = ((s.time_ms - inputs.start_offset_ms) / 10) as usize;
                let recorded = s.vehicle.as_ref().unwrap().steer;
                let input = inputs.ticks[tick].steer as f32 / 127.0;
                worst = worst.max((recorded - input).abs());
            }
            assert!(worst <= 2.0 / 255.0 + 1e-4, "{path:?}: recorded steer differs from inputs by {worst}");
        }
    }
}
