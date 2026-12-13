use gearbox_engine::{Controls, Session};
use gearbox_search::Body;
use gearbox_search::optimize::Origin;
use gearbox_search::pose::{Placement, Pose, place};

fn fixtures() -> std::path::PathBuf {
    std::env::var_os("GBX_TEST_DATA").expect("GBX_TEST_DATA: a folder with tmx/ and inputs/").into()
}

fn packs() -> std::path::PathBuf {
    gearbox_packs::install::Game::locate(None).unwrap().packs
}

fn open() -> Session {
    let data = fixtures();
    gearbox_search::session::open(&packs(), &data.join("tmx/kacky/54999_uberbug.Map.Gbx"), None).unwrap()
}
fn advance(s: &mut Session, until: i32) {
    while s.race_ms() < until {
        s.step(Controls::default());
    }
}

#[test]
#[ignore = "local packs and TMX 54999; run under nice"]
fn physical_pick_and_placed_car_falls_and_settles_on_road() {
    let mut s = open();
    advance(&mut s, 0);
    let body = Body::from(s.body());
    let p = body.position();
    let ground = gearbox_search::picking::pick(&mut s, [p[0], p[1] + 5.0, p[2]], [0.0, -20.0, 0.0])
        .expect("spawn road");
    eprintln!("spawn {:?}; physical road {:?}", p, ground);
    assert!((ground.point[1] - 58.0).abs() < 1e-4);
    assert!(ground.normal[1] > 0.99);
    assert!(ground.point[1] < p[1] && p[1] - ground.point[1] < 1.0);
    assert_eq!(ground.item, 0);
    assert!(gearbox_search::picking::pick(&mut s, [p[0], p[1] + 5.0, p[2]], [0.0, 20.0, 0.0]).is_none());
    let wall = gearbox_search::picking::pick(&mut s, [780.0, 8.5, 760.0], [-20.0, 0.0, 0.0])
        .expect("lower-ground wall");
    assert!((wall.point[0] - 768.0).abs() < 1e-4);
    assert!(wall.normal[0] > 0.99);
    assert_eq!(wall.surface, 22);
    let before_pick = s.save();
    for _ in 0..100 {
        gearbox_search::picking::pick(&mut s, p, [0.0, -10.0, 0.0]);
    }
    s.step(Controls::default());
    let picked = Body::from(s.body()).0.map(f32::to_bits);
    s.restore(&before_pick);
    s.step(Controls::default());
    assert_eq!(picked, Body::from(s.body()).0.map(f32::to_bits));

    let mut pose = Pose::from_body(body);
    pose.position[1] = ground.point[1] + 6.0;
    pose.velocity = [0.0; 3];
    place(&mut s, &Placement { pose, angular_velocity: [0.0; 3], reset_contacts: true }).unwrap();
    let start = s.save();
    let placed = s.save();
    for _ in 0..20 {
        s.step(Controls::default());
    }
    let falling = Pose::from_body(Body::from(s.body()));
    assert!(falling.position[1] < pose.position[1] - 0.1);
    assert!(falling.velocity[1] < -1.0);
    for _ in 0..380 {
        s.step(Controls::default());
        assert!(Body::from(s.body()).0.iter().all(|v| v.is_finite()));
    }
    let settled = Body::from(s.body());
    eprintln!("settled {:?}, velocity {:?}", settled.position(), settled.local_velocity());
    assert!(settled.position()[1] > ground.point[1]);
    assert!(settled.position()[1] < ground.point[1] + 1.0);
    assert!(settled.local_velocity()[1].abs() < 0.2);
    assert!(gearbox_search::tricks::Observation::read(&mut s, settled).wheels.iter().any(|v| *v));
    let mut fork = start.native().unwrap();
    fork.restore(&placed);
    s.restore(&placed);
    for _ in 0..200 {
        s.step(Controls::default());
        fork.step(Controls::default());
        assert_eq!(Body::from(s.body()).0.map(f32::to_bits), Body::from(fork.body()).0.map(f32::to_bits));
    }
}

#[test]
#[ignore = "local packs and TMX 54999; run under nice"]
fn placement_velocities_are_world_space_and_rotation_evolves_physically() {
    let mut s = open();
    advance(&mut s, 0);
    let q = std::f32::consts::FRAC_1_SQRT_2;
    let pose =
        Pose { position: [780.0, 30.0, 760.0], rotation: [q, 0.0, q, 0.0], velocity: [7.0, -2.0, 1.0] };
    let clock = s.race_ms();
    place(&mut s, &Placement { pose, angular_velocity: [0.0, 0.5, 0.0], reset_contacts: true }).unwrap();
    assert_eq!(s.race_ms(), clock);
    s.step(Controls::default());
    let after = Pose::from_body(Body::from(s.body()));
    assert!((after.position[0] - pose.position[0] - 0.07).abs() < 0.01, "{after:?}");
    assert!((after.position[2] - pose.position[2] - 0.01).abs() < 0.01, "{after:?}");
    assert!(after.position[1] < pose.position[1] - 0.015);
    let angle = gearbox_search::pose::rotation_distance(pose.rotation, after.rotation);
    assert!((0.001..0.02).contains(&angle), "angle {angle}");
    let pose =
        Pose { position: [800.0, 30.0, 760.0], rotation: [q, 0.0, -q, 0.0], velocity: [-5.0, -1.0, 2.0] };
    place(&mut s, &Placement { pose, angular_velocity: [0.0, 0.0, 0.5], reset_contacts: false }).unwrap();
    s.step(Controls::default());
    let after = Body::from(s.body());
    assert!(after.0.iter().all(|v| v.is_finite()));
    assert!(after.position()[0] < pose.position[0] - 0.04);
    assert!(after.position()[2] > pose.position[2] + 0.015);
}
