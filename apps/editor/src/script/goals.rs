use super::*;

pub(super) fn steps(s: &mut Script) {
    s.add("gate goal: click the first checkpoint", |e, c| {
        let cp = e
            .sim
            .frames
            .windows(2)
            .find(|w| w[1].waypoints > w[0].waypoints)
            .and_then(|w| w[1].last_crossing)
            .map(|x| x.0);
        let Some(w) = cp else { return Flow::Fail("the run crosses no checkpoint".into()) };
        match c.n {
            1 => {
                e.collapsed.remove("world");
                Flow::Wait
            }
            2..=10 => {
                if c.click_id(&format!("gate-{w}")) {
                    c.key("f");
                    c.key("1");
                    c.n = 10;
                } else if c.n == 10 {
                    return Flow::Fail(format!("no gate-{w} row in the Outliner"));
                }
                Flow::Wait
            }
            11..=30 => Flow::Wait,
            31 if !e.settled() => {
                c.n = 30;
                Flow::Wait
            }
            31 => {
                let g = e.gates.iter().find(|g| g.gate.waypoint == w).unwrap();
                let b = &g.gate.boxes[0];
                let center = (Vec3::from(b.min) + Vec3::from(b.max)) * 0.5;
                let Some(p) = e.wpt(center) else { return Flow::Fail("gate off screen".into()) };
                c.move_to(p, None, NONE);
                c.click(p);
                Flow::Wait
            }
            _ if e.doc.goals.is_empty() => Flow::Wait,
            _ if !c.f.contains_key("placed") => {
                c.f.insert("placed", c.n as f64);
                let Some((i, g)) = gate_goal(e) else {
                    return Flow::Fail("the click added no gate goal".into());
                };
                c.check(true, format!("gate goal {} added", g.name));
                let ms = e.reach.get(i).and_then(|r| r.ms);
                c.check(
                    ms.is_some(),
                    format!("the run reaches it at {}", ms.map_or("-".into(), crate::fmt::fmt_ms)),
                );
                c.shot("09-goal-gate");
                Flow::Wait
            }
            _ if !e.search.running() && c.n < c.f["placed"] as u32 + 60 => Flow::Wait,
            _ if !c.f.contains_key("auto") => {
                c.f.insert("auto", 1.0);
                c.check(
                    e.search.running() && matches!(e.job, crate::optimize::SearchJob::To(_)),
                    format!("placing the goal starts a search towards it ({})", e.job),
                );
                c.f.insert("live", std::sync::Arc::as_ptr(&e.search.live) as usize as f64);
                c.f.insert("edited", c.n as f64);
                e.edit("goal speed", None, |d| d.goals[0].when.min_kmh = Some(1.0));
                Flow::Wait
            }
            _ if !c.f.contains_key("followed") => {
                let again = std::sync::Arc::as_ptr(&e.search.live) as usize as f64 != c.f["live"];
                if !again && c.n < c.f["edited"] as u32 + 200 {
                    return Flow::Wait;
                }
                c.f.insert("followed", 1.0);
                c.check(again && e.search.running(), "changing the goal it aims at searches again");
                c.check(
                    e.aimed_goals().iter().map(|g| g.id).eq([e.doc.goals[0].id]),
                    "aimed at the same goal",
                );
                e.edit("goal speed", None, |d| d.goals[0].when.min_kmh = None);
                c.key("cmd-.");
                if !c.click_id("spec-auto") {
                    return Flow::Fail("no Auto checkbox".into());
                }
                Flow::Wait
            }
            _ if e.search.running() => Flow::Wait,
            _ => {
                c.check(!e.spec.auto, "Auto is off");
                c.key("escape");
                Flow::Next
            }
        }
    });
    s.add("point goal: click the road, lift it with its handle", |e, c| {
        let n = e.sim.frames.len();
        let k = n * 35 / 100;
        match c.n {
            1 => {
                e.select(Sel::None);
                c.click(Vec2::new(e.tl.tick_x(k), e.ruler_y()));
                c.key("f");
                Flow::Wait
            }
            2..=40 => Flow::Wait,
            41 if !e.settled() => {
                c.n = 40;
                Flow::Wait
            }
            41 => {
                c.key("2");
                let Some(s) = road_ahead(e) else { return Flow::Fail("road ahead off screen".into()) };
                c.f.insert("goals", e.doc.goals.len() as f64);
                e.spec.auto = true;
                c.click(s);
                Flow::Wait
            }
            42..=200 if e.doc.goals.len() as f64 == c.f["goals"] => Flow::Wait,
            42..=200 => {
                let (gate, point) = (gate_goal(e).map(|(_, g)| g.id), newest(e).map(|g| g.id));
                let aimed = e.aimed_goals().iter().map(|g| g.id).collect::<Vec<_>>();
                c.check(
                    e.search.running()
                        && gate.is_some_and(|g| aimed.contains(&g))
                        && point.is_some_and(|p| aimed.contains(&p)),
                    format!("placing a second goal adds it to the aim ({aimed:?}), searching"),
                );
                e.search.stop();
                e.spec.auto = false;
                c.key("q");
                c.n = 201;
                Flow::Wait
            }
            202..=206 => Flow::Wait,
            207 => {
                let Some((gz, _)) = e.gizmo() else { return Flow::Fail("no lift handle".into()) };
                c.f.insert("y0", gz.center.y as f64);
                let a = e.wpt(gz.center + Vec3::Y * gz.scale * 0.8);
                let Some(a) = a else { return Flow::Fail("handle off screen".into()) };
                let path: Vec<Vec2> = (0..=12).map(|i| a - Vec2::new(0.0, i as f32 * 6.0)).collect();
                c.drag(&path, MouseButton::Left, NONE);
                Flow::Wait
            }
            208..=220 => Flow::Wait,
            _ => {
                let Some(g) = newest(e) else { return Flow::Fail("no goal".into()) };
                let y = g.pos().y as f64;
                c.check(
                    matches!(g.kind, GoalKind::Point { .. }),
                    format!("point goal {} placed by the engine raycast", g.name),
                );
                c.check(
                    y > c.f["y0"] + 0.5,
                    format!("lifted {:.2} m into the air with the handle", y - c.f["y0"]),
                );
                c.shot("10-goal-point-lifted");
                Flow::Next
            }
        }
    });
    s.add("pose goal: place, rotate (ring), type a tolerance", |e, c| {
        let n = e.sim.frames.len();
        let k = n * 55 / 100;
        match c.n {
            1 => {
                e.select(Sel::None);
                c.click(Vec2::new(e.tl.tick_x(k), e.ruler_y()));
                c.key("f");
                Flow::Wait
            }
            2..=40 => Flow::Wait,
            41 if !e.settled() => {
                c.n = 40;
                Flow::Wait
            }
            41 => {
                c.key("4");
                let Some(s) = road_ahead(e) else { return Flow::Fail("road ahead off screen".into()) };
                c.f.insert("goals", e.doc.goals.len() as f64);
                c.click(s);
                Flow::Wait
            }
            42..=200 if e.doc.goals.len() as f64 == c.f["goals"] => Flow::Wait,
            42..=200 => {
                c.key("e");
                c.n = 201;
                Flow::Wait
            }
            202..=206 => Flow::Wait,
            207 => {
                let Some((gz, _)) = e.gizmo() else { return Flow::Fail("no rotate gizmo".into()) };
                let Some(GoalKind::Pose(p)) = newest(e).map(|g| &g.kind) else {
                    return Flow::Fail("not a pose".into());
                };
                c.f.insert("yaw0", p.ypr[0] as f64);
                let n = gz.ring_axis(1);
                let u = n.any_orthonormal_vector();
                let v = n.cross(u);
                let r = gz.scale * 1.2;
                let path: Vec<Vec2> = (0..=10)
                    .filter_map(|i| {
                        let a = i as f32 / 10.0 * 0.6;
                        e.wpt(gz.center + (u * a.cos() + v * a.sin()) * r)
                    })
                    .collect();
                if path.len() < 5 {
                    return Flow::Fail("ring off screen".into());
                }
                c.drag(&path, MouseButton::Left, NONE);
                Flow::Wait
            }
            208..=215 => Flow::Wait,
            216 => {
                let id = newest(e).map_or(0, |g| g.id);
                if !c.click_id(&format!("num:goal.{id}.atol")) {
                    return Flow::Fail("tolerance field not shown".into());
                }
                Flow::Wait
            }
            217..=219 => Flow::Wait,
            220 => {
                c.typ("15");
                c.key("enter");
                Flow::Wait
            }
            221..=226 => Flow::Wait,
            _ => {
                let Some(GoalKind::Pose(p)) = newest(e).map(|g| &g.kind) else {
                    return Flow::Fail("not a pose".into());
                };
                let dyaw = (p.ypr[0] as f64 - c.f["yaw0"]).abs();
                c.check(dyaw > 5.0, format!("yaw ring rotated the pose by {dyaw:.1}\u{00b0}"));
                c.check(
                    (p.angle_tol - 15.0).abs() < 1e-4,
                    format!("typed rotation tolerance: {}\u{00b0}", p.angle_tol),
                );
                c.shot("11-goal-pose");
                c.key("q");
                Flow::Next
            }
        }
    });
    s.add("undo / redo", |e, c| match c.n {
        1 => {
            let Some(g) = newest(e) else {
                return Flow::Fail("no goal to undo (pose goal step failed)".into());
            };
            c.f.insert("tol", if let GoalKind::Pose(p) = &g.kind { p.angle_tol as f64 } else { 0.0 });
            c.key("cmd-z");
            Flow::Wait
        }
        2..=4 => Flow::Wait,
        5 => {
            let t = if let Some(GoalKind::Pose(p)) = newest(e).map(|g| &g.kind) {
                p.angle_tol as f64
            } else {
                0.0
            };
            c.check((t - c.f["tol"]).abs() > 1e-3, format!("undo restored the tolerance to {t}\u{00b0}"));
            c.key("cmd-shift-z");
            Flow::Wait
        }
        6..=8 => Flow::Wait,
        _ => {
            let t = if let Some(GoalKind::Pose(p)) = newest(e).map(|g| &g.kind) {
                p.angle_tol as f64
            } else {
                0.0
            };
            c.check((t - c.f["tol"]).abs() < 1e-3, "redo reapplied it");
            Flow::Next
        }
    });
}
