use std::{
    hint::black_box,
    path::Path,
    sync::Arc,
    time::{Duration, Instant},
};

use gearbox_engine::{Controls, ReplayCache, Savestate};

fn main() -> anyhow::Result<()> {
    let mut args = std::env::args_os().skip(1);
    let map = args.next().ok_or_else(|| anyhow::anyhow!("expected a map path"))?;
    let runs = args.next().map_or(Ok(100), |n| n.to_string_lossy().parse::<usize>())?;
    let ticks = args.next().map_or(Ok(800), |n| n.to_string_lossy().parse::<usize>())?;
    anyhow::ensure!(runs > 0 && ticks > 0, "runs and ticks must be positive");
    let packs = gearbox_packs::install::Game::locate(args.next().as_deref().map(Path::new))?.packs;
    let mut session = gearbox_world::open_file(map.as_ref(), &packs, Default::default())?;
    while session.race_ms() < 0 {
        session.step(Controls::default());
    }
    let start = session.save();
    let controls = Controls { gas: 1.0, ..Default::default() };
    eprintln!(
        "{} bodies, {} shapes, {} surfaces",
        session.dyna.bodies.len(),
        session.state.shape_entry.len(),
        session.world.statics.surfaces.len()
    );
    let mut times = Vec::with_capacity(runs);
    for i in 0..=runs {
        session.restore(&start);
        let began = Instant::now();
        for _ in 0..ticks {
            session.step(controls);
        }
        if i > 0 {
            times.push(began.elapsed());
        }
        black_box(&session);
    }
    times.sort_unstable();
    let per_tick = times[runs / 2].as_secs_f64() / ticks as f64;
    println!(
        "{runs} runs of {ticks} ticks, median {:.0} ns/tick, {:.0} ticks/s, final position {:?}",
        per_tick * 1e9,
        1.0 / per_tick,
        session.try_body().map(|b| b.pose().pos)
    );
    let origin = Arc::new(start);
    let mut line = vec![controls; ticks];
    let tail = ticks.min(8);
    bench_replay(&origin, runs, &mut line, &format!("Editing the final {tail} ticks"), |i, line| {
        let steer = 2.0 * (i as f32 / runs as f32) - 1.0;
        for c in &mut line[ticks - tail..] {
            c.steer = steer;
        }
        ticks
    });
    let seeks = runs.min(ticks);
    line.fill(controls);
    bench_replay(&origin, seeks, &mut line, "Advancing the target by one tick", |i, _| ticks - seeks + i + 1);
    Ok(())
}

fn bench_replay(
    origin: &Arc<Savestate>,
    runs: usize,
    line: &mut [Controls],
    name: &str,
    edit: impl Fn(usize, &mut [Controls]) -> usize,
) {
    let mut replay = ReplayCache::default();
    let mut full = Vec::with_capacity(runs);
    let mut cached = Vec::with_capacity(runs);
    for i in 0..runs {
        let end = edit(i, line);
        let line = &line[..end];
        let began = Instant::now();
        let mut direct = origin.fork();
        for &c in line {
            direct.step(c);
        }
        let expected = black_box(direct.into_savestate());
        full.push(began.elapsed());
        let began = Instant::now();
        let actual = replay.reach(origin, None, line.iter().copied());
        cached.push(began.elapsed());
        let (a, b) = (actual.fork(), expected.fork());
        assert_eq!(a.clock, b.clock);
        assert_eq!(a.applied.bits(), b.applied.bits());
        assert_eq!(a.try_body(), b.try_body());
        assert_eq!(a.race(), b.race());
    }
    let total = |times: &[Duration]| times.iter().sum::<Duration>().as_secs_f64();
    let speedup = total(&full) / total(&cached);
    let cold = cached[0];
    full.sort_unstable();
    cached.sort_unstable();
    println!(
        "{name}, median full {:?}, median cached {:?}, cold {:?}, {:.1}x total including cold",
        full[runs / 2],
        cached[runs / 2],
        cold,
        speedup
    );
}
