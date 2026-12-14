use std::{path::PathBuf, sync::Arc};

use gearbox_engine::{Controls, ReplayCache};
use gearbox_trace::typed::state;

#[test]
#[ignore = "local game packs"]
fn edited_replay_matches_a_fresh_session() {
    let packs = PathBuf::from(std::env::var_os("GBX_TEST_DATA").unwrap()).join("game/Packs");
    let map = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tests/golden/maps/pf-364816.Map.Gbx");
    let session = gearbox_world::open_file(&map, &packs, Default::default()).unwrap();
    let mut origin = Arc::new(session.save());
    let mut cache = ReplayCache::default();
    let mut line = vec![Controls { gas: 1.0, ..Controls::default() }; 801];
    let mut seed = None;
    for (i, end) in [0, 1, 800, 801, 799, 792, 800, 800, 540, 7, 801, 801, 801].into_iter().enumerate() {
        match i {
            4 => line[798].steer = -1.0,
            5 => line[785].brake = 1.0,
            7 => line[796].steer = 0.5,
            8 => line[152].steer = 0.5,
            11 => seed = Some(42),
            12 => {
                let mut shifted = origin.fork();
                shifted.step(Controls::default());
                origin = Arc::new(shifted.into_savestate());
            }
            _ => {}
        }
        let controls = || line[..end].iter().copied();
        let saved = cache.reach(&origin, seed, controls());
        assert!(Arc::ptr_eq(&saved, &cache.reach(&origin, seed, controls())));
        let mut cached = saved.fork();
        let mut fresh = origin.fork();
        fresh.seed = seed;
        for c in controls() {
            fresh.step(c);
        }
        assert_eq!(cached.seed, seed);
        for _ in 0..16 {
            assert_eq!(state(&cached), state(&fresh));
            cached.step(Controls::default());
            fresh.step(Controls::default());
        }
    }
    line[800].steer = -0.0;
    let changed = cache.reach(&origin, seed, line.iter().copied()).fork();
    assert_eq!(changed.input.axes[0].to_bits(), (-0.0f32).to_bits());
}
