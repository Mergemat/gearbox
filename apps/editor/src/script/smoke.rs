use super::*;

fn stage(c: &mut Ctl) -> Option<u32> {
    if c.n == 1 {
        c.f.insert("stage", 0.0);
        c.f.insert("acted", 0.0);
    }
    (c.n >= c.f["acted"] as u32 + 3).then(|| c.f["stage"] as u32)
}

fn advance(c: &mut Ctl) -> Flow {
    c.f.insert("stage", c.f["stage"] + 1.0);
    c.f.insert("acted", c.n as f64);
    Flow::Wait
}

fn press(c: &mut Ctl, id: &str, missing: &str) -> Flow {
    if c.click_id(id) {
        advance(c)
    } else if c.n > c.f["acted"] as u32 + 120 {
        Flow::Fail(missing.into())
    } else {
        Flow::Wait
    }
}

pub(super) fn steps(s: &mut Script) {
    s.add("open a map: the 3D view renders", |e, c| {
        if !(e.ready() && !e.gates.is_empty() && e.origin.is_some()) {
            return Flow::Wait;
        }
        let at = *c.f.entry("ready").or_insert(c.n as f64) as u32;
        if c.n < at + 5 {
            return Flow::Wait;
        }
        c.check(
            e.sim.frames.len() == e.doc.len + 1,
            format!("simulated every tick ({} frames for {} ticks)", e.sim.frames.len(), e.doc.len),
        );
        c.rendered(e, "smoke-1-open", "the viewport shows the track");
        Flow::Next
    });
    s.add("import a replay's inputs (\u{2318}I)", |e, c| match stage(c) {
        _ if c.n == 1 => {
            c.key("cmd-i");
            Flow::Wait
        }
        Some(0) => press(c, "menu-0", "no replay in the import menu"),
        Some(_) if matches!(e.doc.run_origin, crate::doc::Origin::Replay(_)) && e.ready() => {
            let fin = e.sim.frames.iter().find_map(|f| f.finish);
            c.check(
                fin.is_some(),
                format!(
                    "the imported run finishes: {}",
                    fin.map_or("no".into(), |t| crate::fmt::fmt_ms(t as i32))
                ),
            );
            Flow::Next
        }
        _ => Flow::Wait,
    });
    s.add("scrub the timeline", |e, c| match stage(c) {
        Some(0) => {
            let (k0, k1) = (e.race_start_tick() + 1200, e.race_start_tick() + 300);
            let vis = e.tl.start..e.tl.start + e.tl.width() as f64 / e.tl.ppt.max(1e-9);
            if !(vis.contains(&(k0 as f64)) && vis.contains(&(k1 as f64))) {
                return Flow::Fail(format!(
                    "ticks {k1}..{k0} are not on the timeline ({:.0}..{:.0})",
                    vis.start, vis.end
                ));
            }
            let y = e.ruler_y();
            let path: Vec<Vec2> = (0..=12)
                .map(|i| {
                    Vec2::new(e.tl.tick_x(k0) + (e.tl.tick_x(k1) - e.tl.tick_x(k0)) * i as f32 / 12.0, y)
                })
                .collect();
            c.f.insert("to", k1 as f64);
            c.drag(&path, MouseButton::Left, NONE);
            advance(c)
        }
        Some(_) if e.cursor.abs_diff(c.f["to"] as usize) > 1 && c.n < c.f["acted"] as u32 + 30 => Flow::Wait,
        Some(_) => {
            let to = c.f["to"] as usize;
            c.check(
                e.cursor.abs_diff(to) <= 1,
                format!("dragging the ruler moved the playhead to tick {} (aimed at {to})", e.cursor),
            );
            Flow::Next
        }
        None => Flow::Wait,
    });
    s.add("play (Space)", |e, c| match stage(c) {
        Some(0) => {
            c.f.insert("from", e.cursor as f64);
            c.f.insert("t0", secs());
            c.key("space");
            advance(c)
        }
        Some(1) if secs() - c.f["t0"] < 0.6 || (!e.transport.playing() && c.n < c.f["acted"] as u32 + 30) => {
            Flow::Wait
        }
        Some(1) => {
            c.check(e.transport.playing(), "Space plays");
            c.key("space");
            advance(c)
        }
        Some(_) if e.transport.playing() && c.n < c.f["acted"] as u32 + 30 => Flow::Wait,
        Some(_) => {
            let moved = e.cursor as f64 - c.f["from"];
            c.check(
                !e.transport.playing() && moved >= 20.0,
                format!("played {moved} ticks in {:.2} s, then Space stopped it", secs() - c.f["t0"]),
            );
            Flow::Next
        }
        None => Flow::Wait,
    });
    s.add("search to the first checkpoint, 2 s budget", |e, c| {
        let cp = e
            .sim
            .frames
            .windows(2)
            .find(|w| w[1].waypoints > w[0].waypoints)
            .and_then(|w| w[1].last_crossing)
            .map(|x| x.0);
        let Some(w) = cp else { return Flow::Fail("the run crosses no checkpoint".into()) };
        match stage(c) {
            Some(0) => press(c, "rtab-1", "no Search tab"),
            Some(1) => {
                if hit("num:spec.budget").is_none() && !c.f.contains_key("unfolded") && c.click_id("sec-stop")
                {
                    c.f.insert("unfolded", 1.0);
                }
                press(c, "num:spec.budget", "no budget field under Stop")
            }
            Some(2) => {
                c.typ("2");
                c.key("enter");
                advance(c)
            }
            Some(3) if e.spec.seconds != 2.0 && c.n < c.f["acted"] as u32 + 60 => Flow::Wait,
            Some(3) => {
                c.check(
                    e.spec.by_time && e.spec.seconds == 2.0,
                    format!("2 s typed into the budget ({} s)", e.spec.seconds),
                );
                advance(c)
            }
            Some(4) => {
                if hit(&format!("gate-{w}")).is_none()
                    && !c.f.contains_key("opened")
                    && c.click_id("grp-world")
                {
                    c.f.insert("opened", 1.0);
                }
                press(c, &format!("gate-{w}"), &format!("no gate-{w} row in the Outliner"))
            }
            Some(5) => press(c, "gate-goal", "no Add as goal button on the checkpoint"),
            Some(6) if gate_goal(e).is_none() && c.n < c.f["acted"] as u32 + 60 => Flow::Wait,
            Some(6) => {
                c.f.insert("t0", secs());
                press(c, "goal-obj", "no Search to here button on the goal")
            }
            Some(7) if e.search.running() => Flow::Wait,
            Some(7) if c.n > c.f["acted"] as u32 + 600 => Flow::Fail("the search never ran".into()),
            Some(7) => {
                let l = e.search.live.lock().unwrap();
                let (n, att, err) = (l.candidates.len(), l.attempts, l.error().map(str::to_owned));
                drop(l);
                if att == 0 && err.is_none() {
                    return Flow::Wait;
                }
                c.check(
                    err.is_none(),
                    format!("the search finished without error {}", err.unwrap_or_default()),
                );
                c.check(
                    n > 0,
                    format!("{n} improving candidates from {att} tries in {:.1} s", secs() - c.f["t0"]),
                );
                Flow::Next
            }
            _ => Flow::Wait,
        }
    });
    s.add("preview a candidate, use it", |e, c| {
        let last = e.search.live.lock().unwrap().candidates.last().map(|x| x.id);
        let Some(id) = last else { return Flow::Fail("no candidate".into()) };
        match stage(c) {
            Some(0) if e.sel == Sel::Candidate(id) => advance(c),
            Some(0) => press(c, &format!("cand-{id}"), &format!("no result row cand-{id}")),
            Some(1)
                if (e.sel != Sel::Candidate(id)
                    || !e.runs_frames.contains_key(&crate::background::Key::Candidate(id)))
                    && c.n < c.f["acted"] as u32 + 300 =>
            {
                Flow::Wait
            }
            Some(1) => {
                c.check(e.preview == Some(id), "the candidate previews");
                c.f.insert(
                    "before",
                    gate_goal(e).and_then(|(i, _)| e.reach.get(i)?.ms).unwrap_or(i32::MAX) as f64,
                );
                press(c, &format!("acc-{id}"), "no Use it button")
            }
            Some(_)
                if e.accept_check.is_some()
                    || !e.ready()
                    || !matches!(e.doc.run_origin, crate::doc::Origin::Search(_)) =>
            {
                if c.n > c.f["acted"] as u32 + 600 {
                    return Flow::Fail("Use it did not make the candidate the run".into());
                }
                Flow::Wait
            }
            Some(_) => {
                let msg = e.checks.get(&id).cloned().unwrap_or_default();
                c.check(msg.contains("identical"), format!("the run replays the preview exactly: {msg}"));
                let after = gate_goal(e).and_then(|(i, _)| e.reach.get(i)?.ms);
                c.check(
                    after.is_some_and(|a| a as f64 <= c.f["before"]),
                    format!(
                        "checkpoint time {} \u{2192} {}",
                        crate::fmt::fmt_ms(c.f["before"] as i32),
                        after.map_or("-".into(), crate::fmt::fmt_ms)
                    ),
                );
                c.rendered(e, "smoke-2-accepted", "the viewport still renders");
                Flow::Next
            }
            None => Flow::Wait,
        }
    });
    s.add("save the project (\u{2318}S)", |e, c| match stage(c) {
        Some(0) => {
            c.key("cmd-s");
            advance(c)
        }
        Some(_) if e.project_path.is_none() && c.n < 120 => Flow::Wait,
        Some(_) => {
            let p = e.project_path.clone();
            c.check(
                p.as_ref().is_some_and(|p| p.exists()),
                format!("saved {}", p.map_or("nothing".into(), |p| p.display().to_string())),
            );
            c.check(!e.dirty_doc(), "nothing left unsaved");
            Flow::Next
        }
        None => Flow::Wait,
    });
    s.add("quit (\u{2318}Q)", |_, c| {
        if c.n == 1 {
            c.f.insert("t0", secs());
            c.quit_ok = true;
            c.key("cmd-q");
        }
        if secs() - c.f["t0"] < 3.0 {
            return Flow::Wait;
        }
        c.quit_ok = false;
        Flow::Fail("\u{2318}Q did not quit".into())
    });
}
