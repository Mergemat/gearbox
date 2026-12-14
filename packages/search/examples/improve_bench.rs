//! How close the optimizer gets to a record's first checkpoint from a rough line. The rough line is the
//! driver following the record's path with some sideways jitter; the optimizer may change everything from
//! the race start. Prints one row per map: the rough line's time, the best found, and the record's.

use std::path::PathBuf;
use std::sync::Arc;
use std::time::Instant;

use anyhow::{Context, Result};
use gearbox_engine::Controls;
use gearbox_search::Body;
use gearbox_search::drive::Driver;
use gearbox_search::goal::Goal;
use gearbox_search::input::Timeline;
use gearbox_search::optimize::{Origin as _, Problem, optimize};
use gearbox_search::target::{Route, Score, Target};
use gearbox_search::track::{Cells, GoalField, TrackFields};

#[derive(clap::Parser)]
struct Args {
    #[arg(long)]
    game: Option<PathBuf>,
    dir: PathBuf,
    #[arg(default_value_t = 60.0)]
    secs: f32,
    #[arg(default_value_t = 1)]
    seed: u64,
    #[arg(long, default_value_t = 6.0)]
    jitter: f32,
    /// Rank lines by their checkpoint time alone, without looking on to the next one.
    #[arg(long)]
    no_exit: bool,
    /// Worker count. Defaults to all available cores.
    #[arg(long)]
    threads: Option<usize>,
    /// Repeat the timed search without reloading the map.
    #[arg(long, default_value_t = 1)]
    repeat: usize,
}

fn main() -> Result<()> {
    let args: Args = clap::Parser::parse();
    let packs = gearbox_packs::install::Game::locate(args.game.as_deref())?.packs;
    let dir = args.dir.as_path();
    let wr = Timeline::read(&dir.join("wr.txt"))?;
    let s = gearbox_world::open_file(
        &dir.join("map.Map.Gbx"),
        &packs,
        gearbox_world::OpenOptions { t0: wr.t0, seed: wr.seed, car: None, start_landmark: None },
    )?;
    let start = s.save();
    let mut n = start.native()?;
    let wr = if n.race_ms() < wr.t0 { wr.starting_at(n.race_ms())? } else { wr };
    n.seed = wr.seed;
    let k0 = wr.tick(0)?;
    let (mut path, mut crossings) = (Vec::new(), Vec::new());
    let mut k = wr.tick(n.race_ms())?;
    while k < wr.controls.len() && crossings.len() < 2 {
        if k >= k0 {
            path.push(Body::from(n.body()).position());
        }
        n.step(wr.controls[k]);
        k += 1;
        let cps = n.race().map_or(0, |r| r.checkpoints.len());
        if cps > crossings.len() {
            let wp = n.crossing_waypoint(cps).context("a crossing without a waypoint")?;
            crossings.push((n.race().unwrap().checkpoints[cps - 1] as i32, k, wp));
        }
    }
    let &(wr_ms, wr_tick, first_wp) = crossings.first().context("the record never crosses a checkpoint")?;
    let m = start.native()?;
    let gates = gearbox_search::gate::gates(&m)?;
    let gate = |wp: u32| gates.iter().find(|g| g.waypoint == wp).cloned();
    let measuring = Instant::now();
    let cells =
        Arc::new(Cells::build(m.static_triangles().iter().filter(|t| t.surface != 13).map(|t| t.v), 3.0, 4));
    let built = measuring.elapsed();
    let field = |g: &Goal| {
        let goal = g.clone();
        GoalField::build(cells.clone(), g.point(), move |p| match &goal {
            Goal::Gate { gate, .. } => gate.distance(p) <= 1.5,
            _ => false,
        })
    };
    let cp1 =
        Goal::Gate { ordinal: 1, gate: gate(first_wp).context("crossed gate exists")?, also: Vec::new() };
    let exit = crossings.get(1).filter(|_| !args.no_exit).and_then(|c| gate(c.2)).map(|g| Goal::Gate {
        ordinal: 2,
        gate: g,
        also: Vec::new(),
    });
    let fields: Vec<Option<GoalField>> = std::iter::once(&cp1).chain(&exit).map(|g| Some(field(g))).collect();
    eprintln!(
        "{} track cells in {:.3}s, goal fields in {:.3}s",
        cells.len(),
        built.as_secs_f64(),
        (measuring.elapsed() - built).as_secs_f64()
    );
    let route = Route {
        goals: vec![cp1],
        conditions: Vec::new(),
        judges: Vec::new(),
        exit,
        fields: Some(Arc::new(TrackFields { goals: fields, reach: 8 })),
    };
    let until = wr_tick + 400;
    let end = wr_tick + 200;
    let time = |sc: &Score| if sc.reached() { sc.times().and_then(|t| t.last().copied()) } else { None };

    let mut shake = args.seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1;
    let mut side = move || {
        shake ^= shake << 13;
        shake ^= shake >> 7;
        shake ^= shake << 17;
        (shake >> 11) as f32 / (1u64 << 53) as f32 * 2.0 - 1.0
    };
    let target = Target::Route(route.clone());
    let problem = |line: Timeline| Problem {
        origin: &start,
        target: target.clone(),
        start: line,
        range: k0..end,
        until,
        constraints: Default::default(),
        placement: None,
    };
    let mut drawn = None;
    for jitter in [args.jitter, args.jitter / 2.0, 0.0] {
        let mut pts = vec![path[0]];
        let mut run = 0.0;
        for w in path.windows(2) {
            run += ((w[1][0] - w[0][0]).powi(2) + (w[1][2] - w[0][2]).powi(2)).sqrt();
            if run >= 15.0 {
                let (dx, dz) = (w[1][0] - w[0][0], w[1][2] - w[0][2]);
                let l = (dx * dx + dz * dz).sqrt().max(1e-3);
                let o = jitter * side();
                pts.push([w[1][0] - dz / l * o, w[1][1], w[1][2] + dx / l * o]);
                run = 0.0;
            }
        }
        let mut line = wr.clone();
        line.controls.truncate(k0);
        line.controls.resize(until, Controls { gas: 1.0, ..Default::default() });
        let mut n = start.native()?;
        n.seed = line.seed;
        let mut driver = Driver::along(&pts, 15.0);
        for k in line.tick(n.race_ms())?..until {
            if k >= k0 {
                let Some(b) = n.try_body() else { break };
                line.controls[k] = driver.controls(Body::from(b), 0);
            }
            n.step(line.controls[k]);
        }
        let trial = problem(line);
        let judged = trial.judge(trial.start.controls.clone(), None, None)?;
        if let Some(t) = time(&judged.score) {
            let line = trial.start;
            eprintln!("rough line: {jitter} m of jitter, reaches in {t} ms");
            drawn = Some((line, t));
            break;
        }
    }
    let name = dir.file_name().unwrap().to_string_lossy().to_string();
    let Some((drawn, drawn_ms)) = drawn else {
        println!("{name}\trough -\tbest -\tWR {wr_ms}\tno rough line gets there");
        return Ok(());
    };
    let threads = args.threads.unwrap_or_else(|| std::thread::available_parallelism().map_or(8, |n| n.get()));
    let problem = problem(drawn);
    for _ in 0..args.repeat {
        let mut judged = 0;
        let began = Instant::now();
        let mut last = 0.0;
        let lines = optimize(&problem, threads, args.seed, |p| {
            judged += p.latest.len();
            let el = began.elapsed().as_secs_f32();
            if el - last >= 10.0 || el >= args.secs {
                last = el;
                let moves: Vec<String> = p
                    .moves
                    .iter()
                    .filter(|(_, s)| s.tries > 0)
                    .map(|(m, s)| {
                        format!(
                            "{} {}/{}/{} {:.2}% {:.2}s",
                            m.label(),
                            s.best,
                            s.kept,
                            s.tries,
                            s.share * 100.0,
                            s.secs
                        )
                    })
                    .collect();
                eprintln!(
                    "{el:5.0}s {} tries  best {:?}  exit {:?}  moves {}",
                    p.tries,
                    time(&p.lines[0].score),
                    match &p.lines[0].score {
                        Score::Route { exit_ms, .. } => exit_ms.map(|e| e as i32),
                        _ => None,
                    },
                    moves.join(", ")
                );
            }
            el < args.secs
        })?;
        let elapsed = began.elapsed().as_secs_f64();
        // Verify the retained lines outside the timed section, without reusing marks.
        for line in &lines {
            let replay = problem.judge(line.inputs.controls.clone(), line.placement.as_ref(), None)?;
            anyhow::ensure!(
                replay.score == line.score
                    && replay.trail == line.trail
                    && replay.end.0.map(f32::to_bits) == line.end.0.map(f32::to_bits),
                "line {} failed replay",
                line.id
            );
        }
        eprintln!(
            "{judged} judged in {elapsed:.3}s including shutdown, {:.1} judged/s",
            judged as f64 / elapsed
        );
        println!(
            "{name}\trough {drawn_ms}\tbest {}\tWR {wr_ms}",
            time(&lines[0].score).map_or("-".into(), |t| t.to_string())
        );
    }
    Ok(())
}
