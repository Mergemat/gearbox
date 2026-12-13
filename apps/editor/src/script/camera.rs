use super::*;

pub(super) fn steps(s: &mut Script) {
    s.add("open a map blank", |e, c| {
        if !(e.ready() && !e.gates.is_empty() && e.origin.is_some()) {
            return Flow::Wait;
        }
        c.check(e.doc.inputs.controls.is_empty(), "blank run: no inputs");
        c.check(
            e.sim.frames.len() == e.doc.len + 1,
            format!("simulated every tick ({} frames for {} ticks)", e.sim.frames.len(), e.doc.len),
        );
        c.say(format!("  race time at tick 0: {} ms; {} gates", e.race_ms0, e.gates.len()));
        c.shot("01-open-blank");
        Flow::Next
    });
    s.add("frame the track (Home)", |e, c| {
        if c.n == 1 {
            c.key("home");
            return Flow::Wait;
        }
        if !e.settled() || c.n < 5 {
            return Flow::Wait;
        }
        c.shot("02-camera-frame");
        Flow::Next
    });
    s.add("orbit (Alt+LMB drag)", |e, c| {
        if c.n == 1 {
            c.f.insert("yaw", e.camera.goal.yaw as f64);
            c.f.insert("pitch", e.camera.goal.pitch as f64);
            let m = e.vcenter();
            let path: Vec<Vec2> = (0..=20).map(|i| m + Vec2::new(i as f32 * 12.0, i as f32 * -3.0)).collect();
            c.drag(&path, MouseButton::Left, ALT);
            return Flow::Wait;
        }
        if !e.settled() {
            return Flow::Wait;
        }
        let dy = e.camera.goal.yaw as f64 - c.f["yaw"];
        let dp = e.camera.goal.pitch as f64 - c.f["pitch"];
        c.check(
            (dy + 240.0 * 0.0055).abs() < 1e-3,
            format!("orbit: yaw {dy:+.4} rad for 240 pt right (expected \u{2212}1.32)"),
        );
        c.check((dp + 60.0 * 0.0055).abs() < 1e-3, format!("orbit: pitch {dp:+.4} rad for 60 pt up"));
        c.shot("03-camera-orbit");
        Flow::Next
    });
    s.add("orbit (MMB drag)", |e, c| {
        if c.n == 1 {
            c.f.insert("yaw", e.camera.goal.yaw as f64);
            let m = e.vcenter();
            let path: Vec<Vec2> = (0..=10).map(|i| m - Vec2::new(i as f32 * 8.0, 0.0)).collect();
            c.drag(&path, MouseButton::Middle, NONE);
            return Flow::Wait;
        }
        if !e.settled() {
            return Flow::Wait;
        }
        let dy = e.camera.goal.yaw as f64 - c.f["yaw"];
        c.check((dy - 80.0 * 0.0055).abs() < 1e-3, format!("MMB orbit: yaw {dy:+.4} rad"));
        Flow::Next
    });
    s.add("pan (two-finger trackpad, Shift+MMB)", |e, c| {
        if c.n == 1 {
            c.v.insert("pivot", e.camera.goal.pivot);
            let m = e.vcenter();
            c.scroll_px(m, Vec2::ZERO, NONE, TouchPhase::Started);
            for _ in 0..12 {
                c.scroll_px(m, Vec2::new(-14.0, 6.0), NONE, TouchPhase::Moved);
            }
            c.scroll_px(m, Vec2::ZERO, NONE, TouchPhase::Ended);
            return Flow::Wait;
        }
        if c.n == 2 {
            let m = e.vcenter();
            c.v.insert("pivot2", e.camera.goal.pivot);
            let path: Vec<Vec2> = (0..=10).map(|i| m + Vec2::new(0.0, i as f32 * 6.0)).collect();
            c.drag(&path, MouseButton::Middle, SHIFT);
            return Flow::Wait;
        }
        if !e.settled() {
            return Flow::Wait;
        }
        let d1 = c.v["pivot2"].distance(c.v["pivot"]);
        let d2 = e.camera.goal.pivot.distance(c.v["pivot2"]);
        c.check(d1 > 1.0, format!("two-finger pan moved the pivot {d1:.1} m (no rotation)"));
        c.check(d2 > 1.0, format!("Shift+MMB pan moved the pivot {d2:.1} m"));
        c.shot("04-camera-pan");
        Flow::Next
    });
    s.add("dolly to the cursor (wheel, pinch)", |e, c| {
        let Some(p0) = e.sim.frames.first().map(|f| Vec3::from(f.position())) else { return Flow::Wait };
        if c.n == 1 {
            let m = e.wpt(p0).unwrap_or(e.vcenter());
            c.v.insert("m", m.extend(0.0));
            c.move_to(m, None, NONE);
            return Flow::Wait;
        }
        let m = c.v["m"].truncate();
        if c.n == 2 {
            return Flow::Wait;
        }
        if c.n < 30 && e.hover_hit.is_none() {
            return Flow::Wait;
        }
        if !c.f.contains_key("d0") {
            let hp = e.hover_hit.map_or(p0, |h| h.1);
            c.v.insert("hit", hp);
            c.f.insert("d0", e.camera.goal.distance as f64);
            for _ in 0..4 {
                c.scroll_lines(m, 2.0, NONE);
            }
            return Flow::Wait;
        }
        if !c.f.contains_key("d1") {
            if !e.settled() {
                return Flow::Wait;
            }
            c.f.insert("d1", e.camera.goal.distance as f64);
            c.pinch(m, 0.25);
            return Flow::Wait;
        }
        if !e.settled() {
            return Flow::Wait;
        }
        let (d0, d1, d2) = (c.f["d0"], c.f["d1"], e.camera.goal.distance as f64);
        c.check(d1 < d0 * 0.6, format!("wheel dolly: {d0:.1} m \u{2192} {d1:.1} m"));
        c.check(d2 < d1, format!("pinch dolly: {d1:.1} m \u{2192} {d2:.1} m"));
        let stay = e.wpt(c.v["hit"]).map(|s| s.distance(m));
        c.check(
            stay.is_some_and(|d| d < 3.0),
            format!("the point under the cursor stays under it ({:.2} pt off)", stay.unwrap_or(f32::NAN)),
        );
        c.shot("05-camera-dolly");
        Flow::Next
    });
    s.add("fly (hold RMB + W, E; wheel speed)", |e, c| {
        let m = e.vcenter();
        let t = secs() - c.f.get("t0").copied().unwrap_or(0.0);
        match c.n {
            1 => {
                c.f.insert("t0", secs());
                c.v.insert("eye", e.camera.eye());
                c.move_to(m, None, NONE);
                c.down(m, MouseButton::Right, NONE, 1);
                c.scroll_lines(m, -3.0, NONE);
                c.key_down("w");
                perf_start(e);
                Flow::Wait
            }
            _ if t < 1.5 => {
                c.move_to(m + Vec2::new((t * 90.0) as f32, 0.0), Some(MouseButton::Right), NONE);
                Flow::Wait
            }
            _ if !c.f.contains_key("up") => {
                c.f.insert("up", 1.0);
                c.key_up("w");
                c.key_down("e");
                Flow::Wait
            }
            _ if t < 1.8 => Flow::Wait,
            _ => {
                c.key_up("e");
                c.up(m + Vec2::new(90.0, 0.0), MouseButton::Right, NONE, 1);
                let moved = e.camera.eye().distance(c.v["eye"]);
                c.check(
                    moved > 5.0,
                    format!("fly moved the eye {moved:.1} m at {:.0} m/s", e.camera.fly_speed),
                );
                perf_end(e, c, "fly (RMB held, WASD, mouse look)");
                c.shot("06-camera-fly");
                Flow::Next
            }
        }
    });
    s.add("views: top, bookmark, recall, focus", |e, c| match c.n {
        1 => {
            c.key("alt-1");
            Flow::Wait
        }
        2..=300 if !e.settled() || c.n < 10 => Flow::Wait,
        2..=300 => {
            c.check(e.camera.goal.pitch > 1.5, format!("top view: pitch {:.3} rad", e.camera.goal.pitch));
            c.shot("07-camera-top");
            c.key("ctrl-shift-1");
            c.f.insert("bm", e.camera.goal.yaw as f64);
            c.n = 301;
            Flow::Wait
        }
        302 => {
            c.key("alt-3");
            Flow::Wait
        }
        303..=600 if !e.settled() || c.n < 312 => Flow::Wait,
        303..=600 => {
            c.key("ctrl-1");
            c.n = 601;
            Flow::Wait
        }
        _ if !e.settled() || c.n < 610 => Flow::Wait,
        _ => {
            c.check(
                e.doc.bookmarks.len() == 1 && e.camera.goal.pitch > 1.5,
                format!(
                    "camera bookmark saved and recalled ({} saved, pitch {:.2})",
                    e.doc.bookmarks.len(),
                    e.camera.goal.pitch
                ),
            );
            c.key("f");
            Flow::Next
        }
    });
    s.add("import a replay's inputs (\u{2318}I)", |e, c| {
        if c.n == 1 {
            c.key("cmd-i");
            return Flow::Wait;
        }
        if c.n == 4 {
            if !c.click_id("menu-0") {
                return Flow::Fail("no replay in the import menu".into());
            }
            return Flow::Wait;
        }
        if c.n < 8 || e.doc.inputs.controls.is_empty() || !e.ready() {
            return Flow::Wait;
        }
        let fin = e.sim.frames.iter().find_map(|f| f.finish);
        c.check(
            fin.is_some(),
            format!(
                "the imported run finishes: {}",
                fin.map_or("no".into(), |t| crate::fmt::fmt_ms(t as i32))
            ),
        );
        c.check(matches!(e.doc.run_origin, crate::doc::Origin::Replay(_)), "run origin: replay");
        c.check(e.doc.history.len() == 1, "the blank run is in the history");
        Flow::Next
    });
    s.add("add the replay's ghost (\u{2318}\u{21e7}I)", |e, c| {
        if c.n == 1 {
            c.key("cmd-shift-i");
            return Flow::Wait;
        }
        if c.n == 4 {
            c.click_id("menu-0");
            return Flow::Wait;
        }
        if e.ghosts.is_empty() {
            return Flow::Wait;
        }
        let g = &e.ghosts[0].track;
        c.check(g.samples.len() > 100, format!("ghost {}: {} samples", g.name, g.samples.len()));
        Flow::Next
    });
    s.add("follow the car while playing (\u{21e7}F, Space)", |e, c| match c.n {
        1 => {
            c.key("home");
            Flow::Wait
        }
        2..=30 => Flow::Wait,
        31 => {
            c.key("shift-f");
            c.key("space");
            perf_start(e);
            c.f.insert("t0", secs());
            c.f.insert("from", e.cursor as f64);
            Flow::Wait
        }
        _ if secs() - c.f["t0"] < 1.5 => {
            if secs() - c.f["t0"] > 1.0 && !c.f.contains_key("shot") {
                c.f.insert("shot", 1.0);
                c.shot("08-follow-playback-ghost");
            }
            Flow::Wait
        }
        _ => {
            perf_end(e, c, "follow camera, playback, realistic view");
            let (moved, t) = (e.cursor as f64 - c.f["from"], secs() - c.f["t0"]);
            c.check(
                (moved - t * 100.0).abs() < t * 20.0 + 10.0,
                format!("playback ran at 1\u{00d7}: {moved} ticks in {t:.2} s"),
            );
            c.key("space");
            c.key("shift-f");
            Flow::Next
        }
    });
}
