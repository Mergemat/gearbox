use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, Weak};

use gearbox_search::goal::Goal;
use gearbox_search::track::{Cells, GoalField, TrackFields};

use crate::engine::display::World;
use crate::materials::{Family, family};

pub(super) const TRACK_CELL: f32 = 3.0;
pub(super) const TRACK_CLEARANCE: i32 = 4;
const TRACK_REACH: i32 = 8;

#[derive(Default)]
pub(super) struct Cache(Mutex<Option<Arc<Prepared>>>);

struct Prepared {
    world: Weak<World>,
    min: [f32; 3],
    max: [f32; 3],
    cells: Arc<Cells>,
    goals: Vec<Goal>,
    fields: Arc<TrackFields>,
}

impl Cache {
    pub(super) fn fields(
        &self,
        world: &Arc<World>,
        min: [f32; 3],
        max: [f32; 3],
        goals: &[Goal],
        threads: usize,
        cancel: &AtomicBool,
    ) -> Option<Arc<TrackFields>> {
        let world_id = Arc::downgrade(world);
        let old = self
            .0
            .lock()
            .unwrap()
            .clone()
            .filter(|p| p.world.ptr_eq(&world_id) && p.min == min && p.max == max);
        if let Some(p) = &old
            && p.goals == goals
        {
            return Some(p.fields.clone());
        }
        let cells = if let Some(p) = &old {
            p.cells.clone()
        } else {
            let tris =
                world.tris.iter().filter(|t| family(t.surface) != Family::Water).map(|t| t.v).filter(|t| {
                    (0..3).all(|a| t.iter().any(|v| v[a] >= min[a]) && t.iter().any(|v| v[a] <= max[a]))
                });
            Arc::new(Cells::build(tris, TRACK_CELL, TRACK_CLEARANCE))
        };

        let mut fields: Vec<_> = goals
            .iter()
            .map(|goal| {
                old.as_ref().and_then(|p| {
                    let index = p.goals.iter().position(|g| g == goal)?;
                    p.fields.goals[index].clone()
                })
            })
            .collect();
        // Independent fields can flood the grid at the same time. Bound the
        // number of concurrent queues, and keep single-goal edits inline.
        let pending: Vec<_> = fields.iter_mut().enumerate().filter(|(_, f)| f.is_none()).collect();
        let workers = threads.clamp(1, 4).min(pending.len());
        let build = |(i, slot): (usize, &mut Option<GoalField>)| {
            if !cancel.load(Ordering::Relaxed) {
                let previous = old.as_ref().and_then(|p| p.fields.goals.get(i)?.as_ref());
                *slot = Some(GoalField::for_goal(cells.clone(), &goals[i], previous));
            }
        };
        if workers <= 1 {
            pending.into_iter().for_each(build);
        } else {
            let jobs = Mutex::new(pending.into_iter());
            let work = || loop {
                let Some(job) = jobs.lock().unwrap().next() else { break };
                build(job);
            };
            std::thread::scope(|scope| {
                for _ in 1..workers {
                    scope.spawn(work);
                }
                work();
            });
        }
        let fields = Arc::new(TrackFields { goals: fields, reach: TRACK_REACH });
        let mut cache = self.0.lock().unwrap();
        if cancel.load(Ordering::Relaxed) {
            return None;
        }
        *cache = Some(Arc::new(Prepared {
            world: world_id,
            min,
            max,
            cells,
            goals: goals.to_vec(),
            fields: fields.clone(),
        }));
        Some(fields)
    }
}

#[test]
fn fields_follow_goal_order_and_invalidate_on_world_or_bounds_change() {
    let cache = Cache::default();
    let world = Arc::new(World {
        tris: vec![crate::engine::display::Tri {
            v: [[0., 0., 0.], [30., 0., 0.], [0., 0., 30.]],
            surface: 0,
            gameplay: 0,
        }],
        ..World::default()
    });
    let cancel = AtomicBool::new(false);
    let near = [1.5; 3];
    let mut goals =
        [Goal::Point { point: near, radius: 1. }, Goal::Point { point: [16.5, 1.5, 1.5], radius: 1. }];
    let fields = |world, min, goals: &[Goal]| cache.fields(world, min, [40.; 3], goals, 2, &cancel).unwrap();
    let distances = |f: &TrackFields| [0, 1].map(|i| f.goals[i].as_ref().unwrap().distance(near));
    let first = fields(&world, [0.; 3], &goals);
    assert!(Arc::ptr_eq(&first, &fields(&world, [0.; 3], &goals)));
    let [a, b] = distances(&first);
    assert!(a < b);
    goals.reverse();
    assert_eq!(distances(&fields(&world, [0.; 3], &goals)), [b, a]);
    assert_eq!(distances(&fields(&world, [35.; 3], &goals)), [None, None]);
    assert_eq!(distances(&fields(&world, [0.; 3], &goals)), [b, a]);
    assert_eq!(distances(&fields(&Arc::new(World::default()), [0.; 3], &goals)), [None, None]);
}

#[test]
#[ignore = "local map and packs, run in release mode"]
fn time_goal_edits() {
    use gearbox_search::Body;
    use std::time::Instant;
    let cache = Cache::default();
    let data = std::path::PathBuf::from(std::env::var_os("GBX_TEST_DATA").unwrap());
    let n = gearbox_search::session::open(
        &data.join("game/Packs"),
        &data.join("bench/maps/170236/map.Map.Gbx"),
        None,
    )
    .unwrap();
    let world = Arc::new(crate::engine::display::extract(&n));
    let p = Body::from(n.body()).position();
    let min = p.map(|a| a - 150.);
    let max = p.map(|a| a + 150.);
    let mut goals: Vec<_> = gearbox_search::gate::gates(&n)
        .unwrap()
        .into_iter()
        .take(2)
        .map(|gate| Goal::Gate { ordinal: 1, gate, also: vec![] })
        .collect();
    goals.push(Goal::Point { point: p, radius: 4. });
    eprintln!("{} triangles, {} goals, start {p:?}", world.tris.len(), goals.len());
    for shift in [0., 0.01, 5., 5.01, 12., 12.01, 0., 0.01] {
        let mut point = p;
        point[0] += shift;
        *goals.last_mut().unwrap() = Goal::Point { point, radius: 4. };
        let now = Instant::now();
        let fields = cache.fields(&world, min, max, &goals, 4, &AtomicBool::new(false)).unwrap();
        let elapsed = now.elapsed();
        let d: Vec<_> = fields.goals.iter().map(|g| g.as_ref().unwrap().distance_within(p, 8)).collect();
        eprintln!("shift {shift} m {elapsed:?} {d:?}");
    }
}
