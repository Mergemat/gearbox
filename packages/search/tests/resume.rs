use gearbox_engine::Controls;
use gearbox_search::goal::Goal;
use gearbox_search::input::Timeline;
use gearbox_search::optimize::{Origin, Problem};
use gearbox_search::target::{Route, Target};

fn fixtures() -> std::path::PathBuf {
    std::env::var_os("GBX_TEST_DATA").expect("GBX_TEST_DATA: a folder with tmx/").into()
}

#[test]
#[ignore = "local packs and TMX 54999; run under nice"]
fn a_line_picked_up_from_its_parents_mark_judges_exactly_like_one_driven_from_the_start() {
    let packs = gearbox_packs::install::Game::locate(None).unwrap().packs;
    let s = gearbox_search::session::open(&packs, &fixtures().join("tmx/kacky/54999_uberbug.Map.Gbx"), None)
        .unwrap();
    let origin = s.save();
    let t0 = origin.native().unwrap().race_ms();
    let start = Timeline {
        actions: Vec::new(),
        t0,
        seed: s.seed,
        controls: vec![Controls { gas: 1.0, brake: 0.0, steer: 0.1 }; 600],
    };
    let k0 = start.tick(0).unwrap();
    let far = Goal::Point { point: [780.0, 30.0, 900.0], radius: 3.0 };
    let route =
        Route { goals: vec![far], conditions: Vec::new(), judges: Vec::new(), exit: None, fields: None };
    for target in [
        Target::Route(route),
        Target::Moment { aim: gearbox_search::aim::Aim::fastest(), at_ms: start.t0 + 5000 },
    ] {
        let p = Problem {
            origin: &origin,
            target,
            start: start.clone(),
            range: k0..k0 + 300,
            until: k0 + 350,
            constraints: Default::default(),
            placement: None,
        };
        let parent = p.judge(start.controls.clone(), None, None).unwrap();
        assert!(parent.marks.len() >= 10, "{} marks", parent.marks.len());
        for edit in [k0 + 3, k0 + 140, k0 + 299] {
            let mut child = start.controls.clone();
            child[edit..edit + 1].fill(Controls { gas: 0.0, brake: 1.0, steer: -1.0 });
            let i = parent.marks.iter().rposition(|m| m.k <= edit).unwrap();
            let fresh = p.judge(child.clone(), None, None).unwrap();
            let resumed = p.judge(child, None, Some((&parent.marks[..=i], &parent.trail))).unwrap();
            assert_eq!(fresh.score, resumed.score, "edit at {edit}");
            assert_eq!(fresh.controls, resumed.controls);
            assert_eq!(fresh.trail, resumed.trail);
            assert_eq!(fresh.end.0.map(f32::to_bits), resumed.end.0.map(f32::to_bits));
            assert_eq!(
                fresh.marks.iter().map(|m| m.k).collect::<Vec<_>>(),
                resumed.marks.iter().map(|m| m.k).collect::<Vec<_>>()
            );
        }
    }
}
