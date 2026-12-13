use super::*;

pub(super) fn steps(s: &mut Script) {
    s.add("objective: the gate, a 3 s budget", |e, c| {
        let Some(gid) = gate_goal(e).map(|(_, g)| g.id) else {
            return Flow::Fail("no gate goal (gate goal step failed)".into());
        };
        match c.n {
            1 => {
                c.click_id(&format!("goal-{gid}"));
                Flow::Wait
            }
            2..=4 => Flow::Wait,
            5 => {
                e.objective_for_goal(gid);
                if !c.click_id("rtab-1") {
                    return Flow::Fail("no Search tab".into());
                }
                Flow::Wait
            }
            6..=8 => Flow::Wait,
            9 => {
                if c.click_id("num:spec.budget") {
                    return Flow::Wait;
                }
                if c.f.contains_key("unfolded") || !c.click_id("sec-stop") {
                    return Flow::Fail("no budget field under Stop".into());
                }
                c.f.insert("unfolded", 1.0);
                c.n = 6;
                Flow::Wait
            }
            10..=11 => Flow::Wait,
            12 => {
                c.typ("3");
                c.key("enter");
                Flow::Wait
            }
            13..=16 => Flow::Wait,
            _ => {
                let (reach, wps) = e.search_ctx_parts();
                let w = |k: usize| wps.get(k.min(wps.len().saturating_sub(1))).copied().unwrap_or(0) as usize;
                let ctx = crate::optimize::Ctx {
                    goals: &e.doc.goals,
                    race_ms0: e.race_ms0,
                    reach: &reach,
                    waypoints_at: &w,
                    exit: None,
                    worth: Vec::new(),
                };
                let s = e.spec.sentence(&ctx);
                c.say(format!("  objective: {s}"));
                c.say(format!("  constraints: {}", e.spec.constraint_sentence(&ctx)));
                let name = gate_goal(e).map_or(String::new(), |(_, g)| g.name.clone());
                c.check(
                    s.starts_with(&format!("Minimise time to reach {name}")),
                    "the objective is the gate, by time",
                );
                c.check(
                    e.spec.by_time && e.spec.seconds == 3.0,
                    format!("3 s typed into the budget ({} s)", e.spec.seconds),
                );
                c.shot("12-search-objective");
                Flow::Next
            }
        }
    });
    s.add("run the search (\u{2318}R)", |e, c| {
        if c.n == 1 {
            c.key("cmd-r");
            perf_start(e);
            return Flow::Wait;
        }
        if e.search.running() || c.n < 10 {
            let m = e.vcenter();
            let at = |n: u32| m + Vec2::new((n % 120) as f32 * 1.5, 0.0);
            if c.n == 2 {
                c.move_to(at(2), None, ALT);
                c.down(at(2), MouseButton::Left, ALT, 1);
            } else if c.n > 2 && c.n < 400 {
                c.move_to(at(c.n), Some(MouseButton::Left), ALT);
            } else if c.n == 400 {
                c.up(at(c.n), MouseButton::Left, ALT, 1);
            }
            if c.n == 120 {
                c.shot("13-search-running");
            }
            return Flow::Wait;
        }
        if (3..400).contains(&c.n) {
            let m = e.vcenter() + Vec2::new((c.n % 120) as f32 * 1.5, 0.0);
            c.up(m, MouseButton::Left, ALT, 1);
        }
        perf_end(e, c, "orbiting while the search runs (4 search threads)");
        let l = e.search.live.lock().unwrap();
        let (n, att, err, best) =
            (l.candidates.len(), l.attempts, l.error().map(str::to_owned), l.best.clone());
        drop(l);
        c.check(err.is_none(), format!("search finished without error {}", err.unwrap_or_default()));
        c.say(format!(
            "  {att} attempts, {n} candidates, best {}",
            best.map_or("-".into(), |b| crate::optimize::metric(&b).text)
        ));
        c.check(n > 0, "at least one improving candidate (each verified by tas's fresh-runner replay)");
        c.shot("14-search-done");
        Flow::Next
    });
    s.add("preview a candidate, accept it", |e, c| {
        let last = e.search.live.lock().unwrap().candidates.last().map(|x| x.id);
        let Some(id) = last else { return Flow::Fail("no candidate".into()) };
        match c.n {
            1 => {
                if e.sel != Sel::Candidate(id) && !c.click_id(&format!("cand-{id}")) {
                    return Flow::Fail(format!("no result row cand-{id}"));
                }
                Flow::Wait
            }
            _ if !e.runs_frames.contains_key(&crate::background::Key::Candidate(id)) || c.n < 4 => Flow::Wait,
            _ if !c.f.contains_key("previewed") => {
                c.f.insert("previewed", 1.0);
                c.check(e.preview == Some(id), "selected candidate previews (ghost path, timeline diff)");
                c.say(format!("  check: {}", e.checks.get(&id).cloned().unwrap_or_default()));
                c.shot("15-candidate-preview");
                c.f.insert("before", gate_goal(e).and_then(|(i, _)| e.reach.get(i)?.ms).unwrap_or(0) as f64);
                if !c.click_id(&format!("acc-{id}")) {
                    return Flow::Fail("no Accept button".into());
                }
                Flow::Wait
            }
            _ if !matches!(e.doc.run_origin, crate::doc::Origin::Search(_)) && c.n < 300 => Flow::Wait,
            _ if e.accept_check.is_some() || !e.ready() => Flow::Wait,
            _ => {
                let msg = e.checks.get(&id).cloned().unwrap_or_default();
                c.check(msg.contains("identical"), format!("replays exactly: {msg}"));
                let after = gate_goal(e).and_then(|(i, _)| e.reach.get(i)?.ms).unwrap_or(0) as f64;
                c.say(format!(
                    "  gate time {} \u{2192} {}",
                    crate::fmt::fmt_ms(c.f["before"] as i32),
                    crate::fmt::fmt_ms(after as i32)
                ));
                c.check(
                    matches!(e.doc.run_origin, crate::doc::Origin::Search(_)),
                    "the candidate is the run (undoable)",
                );
                c.shot("16-candidate-accepted");
                Flow::Next
            }
        }
    });
    s.add("A/B compare (previous version, then the ghost)", |e, c| match c.n {
        1 => {
            c.click_id("btab-1");
            Flow::Wait
        }
        2..=40 => Flow::Wait,
        41 => {
            c.shot("17-compare-previous");
            c.click_id("ghost-0");
            Flow::Wait
        }
        42..=45 => Flow::Wait,
        46 => {
            if !c.click_id("ghost-b") {
                return Flow::Fail("no compare button on the ghost".into());
            }
            Flow::Wait
        }
        47..=70 => Flow::Wait,
        _ => {
            c.check(matches!(e.compare.1, crate::app::RunRef::Ghost(0)), "B is the replay ghost");
            c.shot("18-compare-ghost");
            c.click_id("btab-0");
            Flow::Next
        }
    });
    s.add("place car on the surface and simulate", |e, c| {
        let n = e.sim.frames.len();
        let k = n * 25 / 100;
        match c.n {
            1 => {
                c.click(Vec2::new(e.tl.tick_x(k), e.ruler_y()));
                c.key("alt-1");
                c.key("f");
                Flow::Wait
            }
            2..=40 => Flow::Wait,
            41 if !e.settled() => {
                c.n = 40;
                Flow::Wait
            }
            41 => {
                c.key("c");
                let f = &e.sim.frames[e.cursor];
                let p = Vec3::from(f.position()) + Vec3::from(f.axis(2)) * 6.0 + Vec3::from(f.axis(0)) * 1.5;
                let Some(s) = e.wpt(p) else { return Flow::Fail("road off screen".into()) };
                c.v.insert("at", s.extend(0.0));
                c.move_to(s - Vec2::new(30.0, 0.0), None, NONE);
                c.move_to(s, None, NONE);
                Flow::Wait
            }
            42..=120 if e.car_preview.is_none() => Flow::Wait,
            42..=120 => {
                c.shot("19-place-car-preview");
                c.click(c.v["at"].truncate());
                c.n = 121;
                Flow::Wait
            }
            122..=130 => Flow::Wait,
            131 => {
                if e.doc.start.is_none() {
                    return Flow::Fail("no start state".into());
                }
                if !c.click_id("num:start.speed") {
                    return Flow::Fail("no speed field".into());
                }
                Flow::Wait
            }
            132..=134 => Flow::Wait,
            135 => {
                c.typ("120");
                c.key("enter");
                Flow::Wait
            }
            136..=140 => Flow::Wait,
            141 => {
                c.key("q");
                c.key("cmd-p");
                Flow::Wait
            }
            _ if !e.sim.done() || c.n < 260 => Flow::Wait,
            _ => {
                let s = e.doc.start.clone().unwrap();
                let f = e.sim.frames.get(s.tick).copied();
                let ok = f.is_some_and(|f| f.position().map(f32::to_bits) == s.pos.map(f32::to_bits));
                c.check(
                    ok,
                    format!("the run arrives at tick {} with the car exactly where it was placed", s.tick),
                );
                let v = glam::Vec3::from(s.velocity).length() * 3.6;
                c.check((v - 120.0).abs() < 0.5, format!("typed start speed {v:.1} km/h along the heading"));
                let after = e
                    .sim
                    .frames
                    .get(s.tick + 50)
                    .map_or(0.0, |f| Vec3::from(f.position()).distance(Vec3::from(s.pos)));
                c.check(after > 5.0, format!("simulated from there: {after:.1} m in 0.5 s"));
                c.shot("20-simulate-from-start");
                c.key("space");
                Flow::Next
            }
        }
    });
    s.add("save the project (\u{2318}S), reopen it", |e, c| match c.n {
        1 => {
            e.project_name = "e2e-script".into();
            c.key("cmd-s");
            Flow::Wait
        }
        2..=6 => Flow::Wait,
        7 => {
            let Some(p) = e.project_path.clone() else { return Flow::Fail("not saved".into()) };
            c.say(format!("  saved {}", p.display()));
            c.f.insert("goals", e.doc.goals.len() as f64);
            c.f.insert("runs", e.doc.runs.len() as f64);
            c.f.insert("bm", e.doc.bookmarks.len() as f64);
            c.v.insert("start", Vec3::from(e.doc.start.as_ref().map_or([0.0; 3], |s| s.pos)));
            c.key("cmd-o");
            Flow::Wait
        }
        8..=10 => Flow::Wait,
        11 => {
            let saved = e.project_path.clone();
            let Some(i) = e.pm_projects().iter().position(|x| Some(&x.path) == saved.as_ref()) else {
                return Flow::Fail("project not listed in Open".into());
            };
            if !c.dbl_click_id(&format!("proj-{i}")) {
                return Flow::Fail(format!("no row proj-{i} on the Projects screen"));
            }
            Flow::Wait
        }
        _ if c.n < 30 || !e.ready() || e.gates.is_empty() => Flow::Wait,
        _ => {
            c.check(
                e.doc.goals.len() as f64 == c.f["goals"],
                format!("reloaded {} goals", e.doc.goals.len()),
            );
            c.check(e.doc.bookmarks.len() as f64 == c.f["bm"], "camera bookmarks reloaded");
            c.check(
                e.doc.start.as_ref().is_some_and(|s| Vec3::from(s.pos) == c.v["start"]),
                "start state reloaded",
            );
            c.check(
                e.sim
                    .frames
                    .get(e.doc.start.as_ref().map_or(0, |s| s.tick))
                    .is_some_and(|f| Vec3::from(f.position()) == c.v["start"]),
                "and simulated from it again",
            );
            c.shot("24-project-reloaded");
            Flow::Next
        }
    });
    s.add("shortcut cheat sheet (?)", |e, c| match c.n {
        1 => {
            c.key("shift-/");
            Flow::Wait
        }
        2..=8 => Flow::Wait,
        9 => {
            c.check(e.cheatsheet, "cheat sheet open");
            c.shot("25-cheatsheet");
            c.key("escape");
            Flow::Wait
        }
        _ => Flow::Next,
    });
    s.add("idle frame times and the final view", |e, c| match c.n {
        1 => {
            c.key("home");
            perf_start(e);
            Flow::Wait
        }
        2 => {
            let m = e.vcenter();
            c.move_to(m, None, ALT);
            c.down(m, MouseButton::Left, ALT, 1);
            Flow::Wait
        }
        3..=240 => {
            let m = e.vcenter() + Vec2::new(((c.n - 2) % 120) as f32 * 2.0, 0.0);
            c.move_to(m, Some(MouseButton::Left), ALT);
            if c.n == 240 {
                c.up(m, MouseButton::Left, ALT, 1);
            }
            Flow::Wait
        }
        _ => {
            perf_end(e, c, "continuous orbit, whole track in view, idle simulation");
            e.sel = Sel::None;
            e.tool = Tool::Select;
            c.shot("26-overview");
            Flow::Next
        }
    });
}
