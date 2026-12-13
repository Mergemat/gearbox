//! Time a grid of short setup searches, excluding map loading.
//! Run with `sweep_bench <map.Map.Gbx> [game folder]`.

use std::sync::atomic::AtomicBool;
use std::time::Instant;

use gearbox_search::{
    Body, Controls,
    aim::Aim,
    input::Timeline,
    pose::{Placement, Pose},
    setups::{Sweep, sweep},
};

fn main() -> anyhow::Result<()> {
    let mut args = std::env::args_os().skip(1);
    let map = args.next().ok_or_else(|| anyhow::anyhow!("expected a map path"))?;
    let game = args.next();
    let packs = gearbox_packs::install::Game::locate(game.as_deref().map(std::path::Path::new))?.packs;
    let mut n = gearbox_search::session::open(&packs, map.as_ref(), None)?;
    while n.race_ms() < 0 {
        n.step(Controls::default());
    }
    let line = Timeline::blank(0);
    let base = Placement {
        pose: Pose::from_body(Body::from(n.body())),
        angular_velocity: [0.0; 3],
        reset_contacts: true,
    };
    for (ticks, tries) in [(10, 1), (50, 4), (150, 200)] {
        let s = Sweep {
            base: base.clone(),
            speeds_kmh: vec![80.0, 100.0, 120.0, 140.0],
            yaws_deg: vec![-20.0, -10.0, 0.0, 10.0, 20.0],
            ticks,
            tries,
            aim: Aim::fastest(),
        };
        let began = Instant::now();
        let cells = sweep(&n, &line, 0, &s, 2, &AtomicBool::new(false), |_, _| {})?;
        anyhow::ensure!(cells.iter().all(Option::is_some), "incomplete sweep");
        println!(
            "{ticks} ticks x {tries} tries, {} cells in {:?}",
            cells.iter().flatten().count(),
            began.elapsed()
        );
    }
    Ok(())
}
