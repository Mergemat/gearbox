use std::path::PathBuf;

use gearbox_engine::{
    Controls,
    race::replay::{InputBits, InputState},
};
use gearbox_gbx::{Map, Replay};
use gearbox_packs::install::Game;
use gearbox_packs::packs::PackSet;
use gearbox_run::Record;

fn data() -> PathBuf {
    PathBuf::from(std::env::var_os("GBX_TEST_DATA").expect("set GBX_TEST_DATA to the replay fixtures"))
}

fn packs() -> PackSet {
    Game::locate(None).unwrap().open().unwrap()
}

fn bench(id: &str) -> PathBuf {
    data().join("bench/maps").join(id)
}

fn drives_to_its_finish(id: &str) {
    let dir = bench(id);
    let packs = packs();
    let map = Map::parse(&std::fs::read(dir.join("map.Map.Gbx")).unwrap()).unwrap();
    let record = Record::read(&dir.join("wr.Replay.Gbx")).unwrap();
    let driven = record.drive(&map, &packs).unwrap();
    assert_eq!(driven.finish_ms, Some(record.time_ms), "{id}: {driven:?}");
}

#[test]
#[ignore = "requires GBX_TEST_DATA and local game packs"]
fn a_record_whose_inputs_start_at_the_race_start_still_drives_the_countdown() {
    let dir = bench("297170");
    let record = Record::read(&dir.join("wr.Replay.Gbx")).unwrap();
    assert_eq!(record.run.t0, -1500);
    assert!(record.run.controls[..150].iter().all(|c| *c == Default::default()));
    drives_to_its_finish("297170");
}

#[test]
#[ignore = "requires GBX_TEST_DATA and local game packs"]
fn records_with_their_own_countdown_drive_to_their_finish() {
    for id in ["105877", "117913", "126813", "170236", "66836"] {
        drives_to_its_finish(id);
    }
}

#[test]
#[ignore = "requires GBX_TEST_DATA and local game packs"]
fn a_record_with_its_own_countdown_keeps_its_start() {
    let data = data();
    let dir = data.join("tmx/effects");
    let record = Record::read(&dir.join("179381_213194.Replay.Gbx")).unwrap();
    assert_eq!(record.run.t0, -1460);
    let packs = packs();
    let map = Map::parse(&std::fs::read(dir.join("179381_No_Grip_Dirt.Map.Gbx")).unwrap()).unwrap();
    assert_eq!(record.drive(&map, &packs).unwrap().finish_ms, Some(record.time_ms));
}

#[test]
#[ignore = "requires GBX_TEST_DATA and local game packs"]
fn keyboard_records_with_action_keys_drive_to_their_finish() {
    let data = data();
    let packs = packs();
    for id in ["212725", "228722"] {
        let dir = data.join("runs").join(id);
        let record = Record::read(&dir.join("record.Replay.Gbx")).unwrap();
        let map = Map::parse(&std::fs::read(dir.join("map.Map.Gbx")).unwrap()).unwrap();
        assert_eq!(record.drive(&map, &packs).unwrap().finish_ms, Some(record.time_ms), "{id}");
    }
}

#[test]
#[ignore = "requires GBX_TEST_DATA and local game packs"]
fn a_record_with_respawns_drives_to_its_finish() {
    let data = data();
    let bytes = std::fs::read(data.join("runs/river/record.Replay.Gbx")).unwrap();
    let replay = Replay::parse(&bytes).unwrap();
    let record = Record::from_replay(&replay).unwrap();
    assert_eq!(record.respawns.len(), 9);
    let packs = packs();
    let map = replay.embedded_map().unwrap();
    assert_eq!(record.drive(&map, &packs).unwrap().finish_ms, Some(record.time_ms));
}

#[test]
#[ignore = "requires GBX_TEST_DATA and local game packs"]
fn switching_to_standing_during_a_checkpoint_respawn_preserves_the_release() {
    let bytes = std::fs::read(data().join("runs/river/record.Replay.Gbx")).unwrap();
    let replay = Replay::parse(&bytes).unwrap();
    let record = Record::from_replay(&replay).unwrap();
    let mut session = record.open(&replay.embedded_map().unwrap(), &packs()).unwrap();
    session.track_respawns();
    for tick in 0..record.run.controls.len() {
        assert!(record.step(&mut session, tick));
        if !session.crossing_waypoints().is_empty() {
            break;
        }
    }
    assert!(session.respawn(false));
    let release = session.vehicle().frozen_until;
    assert!(release > session.clock.now);
    for standing in [true, false] {
        session.step(Controls::default());
        assert!(session.respawn(standing));
        assert_eq!(session.vehicle().frozen_until, release);
        assert_eq!(session.respawn_count(), 1);
    }
    while session.clock.now < release {
        session.step(Controls::default());
    }
    assert!(session.respawn(false));
    assert_eq!(session.respawn_count(), 2);
}

#[test]
#[ignore = "requires GBX_TEST_DATA and local game packs"]
fn a_respawn_at_the_start_rearms_the_last_start_adjustment() {
    let dir = bench("297170");
    let packs = packs();
    let map = Map::parse(&std::fs::read(dir.join("map.Map.Gbx")).unwrap()).unwrap();
    let record = Record::read(&dir.join("wr.Replay.Gbx")).unwrap();
    let mut session = record.open(&map, &packs).unwrap();
    for tick in 0..record.run.controls.len() {
        record.step(&mut session, tick);
        if session.race.players[0].controller.as_ref().unwrap().start_adjustments != 0 {
            break;
        }
    }
    let before = session.race.players[0].controller.as_ref().unwrap().start_adjustments;
    assert!(before > 0);
    session.track_respawns();
    assert!(session.respawn(false));
    assert_eq!(session.respawn_count(), 1);
    assert_eq!(session.race.players[0].controller.as_ref().unwrap().start_adjustments, before - 1);
    assert_eq!(session.vehicle().frozen_until, session.clock.now);
}

#[test]
#[ignore = "requires GBX_TEST_DATA and local game packs"]
fn applied_controls_advance_a_restored_session_without_a_second_steer_limit() {
    let dir = bench("297170");
    let packs = packs();
    let map = Map::parse(&std::fs::read(dir.join("map.Map.Gbx")).unwrap()).unwrap();
    let mut record = Record::read(&dir.join("wr.Replay.Gbx")).unwrap();
    record.run.t0 = 0;
    let mut session = record.open(&map, &packs).unwrap();
    let model = session.vehicle.model_choice as usize;
    let tuning =
        &mut std::sync::Arc::make_mut(&mut session.config).models[model].as_mut().unwrap().assets.tuning;
    tuning.action_key_steer_limits = 1;
    tuning.steer_limit_clamps = 0;
    session.vehicle.steer_limit = 0.4;
    session.seed = None;
    let saved = session.save();

    let raw = Controls { steer: 0.75, gas: 1.0, brake: 0.0 };
    let effective = Controls { steer: 0.3, ..raw };
    let input = InputState {
        bits: InputBits::REPLAY,
        axes: [raw.steer, raw.gas, raw.brake, 0.0],
        ..Default::default()
    };
    let mut replay = saved.fork();
    replay.step_with_input(raw, input);
    assert_eq!(replay.applied, effective);

    session.step(raw);
    assert_eq!(session.applied, replay.applied);
    assert_eq!(session.vehicle, replay.vehicle);
    assert_eq!(session.body(), replay.body());

    session.restore(&saved);
    session.step_applied(effective);
    assert_eq!(session.applied, effective);
    assert_eq!(session.clock, replay.clock);
    assert_eq!(session.vehicle, replay.vehicle);
    assert_eq!(session.body(), replay.body());
}

#[cfg(all(target_os = "linux", target_env = "gnu"))]
#[test]
#[ignore = "requires GBX_TEST_DATA/233624.Replay.Gbx and local game packs"]
fn skinned_turnstile_uses_the_original_body_for_validation() {
    use gearbox_engine::Vec3;

    let replay = Replay::parse(&std::fs::read(data().join("233624.Replay.Gbx")).unwrap()).unwrap();
    let map = replay.embedded_map().unwrap();
    let record = Record::from_replay(&replay).unwrap();
    let packs = packs();
    let mut client = record.open(&map, &packs).unwrap();
    let mut server = record.open_for_validation(&map, &packs).unwrap();
    let center = |session: &gearbox_engine::Session| {
        let turnstile = session
            .dyna
            .constraints
            .iter()
            .find(|row| row.placement.pos == Vec3::new(653.0, 10.0, 1305.0))
            .expect("4 m triple turnstile");
        session.dyna.body(turnstile.body).model.center()
    };
    assert_eq!(center(&client), Vec3::ZERO);
    assert_eq!(center(&server), Vec3::new(0.79649997, 2.0, 0.0016841888));

    for tick in 0..record.run.controls.len() {
        assert!(record.step(&mut client, tick));
        assert!(record.step(&mut server, tick));
        if server.race_ms() == 92_920 {
            assert_eq!(client.body(), server.body());
            assert_eq!(server.body().vel.x, -17.89494);
        }
        if server.race_ms() == 92_930 {
            assert_eq!(client.body().vel.x, -12.024519);
            assert_eq!(server.body().vel, Vec3::new(-11.961007, 0.15081868, 24.87465));
            return;
        }
    }
    panic!("record ended before the turnstile");
}

#[cfg(all(target_os = "linux", target_env = "gnu"))]
#[test]
#[ignore = "requires GBX_TEST_DATA/216178.Replay.Gbx and local game packs"]
fn validation_follows_the_server_after_hitting_a_skinned_turnstile() {
    use gearbox_engine::Vec3;

    let replay = Replay::parse(&std::fs::read(data().join("216178.Replay.Gbx")).unwrap()).unwrap();
    let map = replay.embedded_map().unwrap();
    let record = Record::from_replay(&replay).unwrap();
    let packs = packs();
    let mut client = record.open(&map, &packs).unwrap();
    let mut server = record.open_for_validation(&map, &packs).unwrap();
    client.track_respawns();
    server.track_respawns();
    // Positions and velocities from a trace of the dedicated server. The car hits the turnstile at 17,512 ms and
    // respawns from 22,700 ms, which hides most of the client's drift by the finish.
    let mut states = [
        (17_510, Vec3::new(418.44144, 424.00705, 746.1071), Vec3::new(-136.2143, -0.5954181, 3.7980597)),
        (17_520, Vec3::new(418.08383, 424.04013, 746.1437), Vec3::new(0.09188303, 4.0567784, 3.070372)),
        (22_680, Vec3::new(142.56738, 508.37296, 681.50226), Vec3::new(-82.56877, -11.606722, -35.2522)),
        (28_810, Vec3::new(31.962984, 426.0174, 746.6485), Vec3::new(-110.66286, 0.20936863, 4.794079)),
    ]
    .into_iter()
    .peekable();
    for tick in 0..record.run.controls.len() {
        assert!(record.step(&mut client, tick));
        assert!(record.step(&mut server, tick));
        if let Some((ms, pos, vel)) = states.next_if(|(ms, ..)| *ms == server.race_ms()) {
            assert_eq!((server.body().pos, server.body().vel), (pos, vel), "{ms} ms");
            assert_eq!(client.body().vel == vel, ms == 17_510, "client at {ms} ms");
        }
    }
    assert_eq!(states.next(), None);
}
