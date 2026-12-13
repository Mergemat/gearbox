use super::*;

impl Ctl {
    pub(super) fn stop_recording(&mut self) {
        if let Some(mut child) = self.recorder.take() {
            if matches!(child.try_wait(), Ok(None)) {
                let _ = std::process::Command::new("kill").args(["-INT", &child.id().to_string()]).status();
            }
            if let Err(e) = child.wait() {
                self.fails.push(format!("waiting for screen recording: {e}"));
            }
        }
    }
}

pub(super) fn steps(s: &mut Script, path: PathBuf) {
    s.add("ready", |e, c| {
        if !(e.ready() && !e.gates.is_empty() && !e.doc.inputs.controls.is_empty()) {
            return Flow::Wait;
        }
        c.key("home");
        Flow::Next
    });
    s.add("start recording", move |e, c| {
        if c.n < 30 {
            return Flow::Wait;
        }
        let Some(id) = e.window_id else {
            return Flow::Fail("cannot record without a window".into());
        };
        if let Err(err) = std::fs::remove_file(&path)
            && err.kind() != std::io::ErrorKind::NotFound
        {
            return Flow::Fail(format!("replacing {}: {err}", path.display()));
        }
        perf_start(e);
        match std::process::Command::new("screencapture")
            .args(["-v", "-V28", "-x", "-k", &format!("-l{id}")])
            .arg(&path)
            .spawn()
        {
            Ok(child) => c.recorder = Some(child),
            Err(err) => return Flow::Fail(format!("recording {}: {err}", path.display())),
        }
        c.say(format!("recording {} (started)", path.display()));
        Flow::Next
    });
    s.add("orbit", |e, c| {
        let m = e.vcenter();
        if c.n > 150 {
            return Flow::Next;
        }
        let d = Vec2::new(4.0, if c.n < 75 { -0.6 } else { 0.6 });
        c.move_to(m, None, ALT);
        c.down(m, MouseButton::Left, ALT, 1);
        c.move_to(m + d, Some(MouseButton::Left), ALT);
        c.up(m + d, MouseButton::Left, ALT, 1);
        Flow::Wait
    });
    s.add("dolly in to the cursor", |e, c| {
        let Some(p) = e.sim.frames.get(e.sim.frames.len() / 3).map(|f| Vec3::from(f.position())) else {
            return Flow::Next;
        };
        let m = e.wpt(p).unwrap_or(e.vcenter());
        if c.n > 90 {
            return Flow::Next;
        }
        c.move_to(m, None, NONE);
        if c.n > 5 && c.n % 3 == 0 {
            c.scroll_px(m, Vec2::new(0.0, 0.0), Modifiers { platform: true, ..NONE }, TouchPhase::Moved);
            c.pinch(m, 0.035);
        }
        Flow::Wait
    });
    s.add("pan", |e, c| {
        if c.n > 60 {
            return Flow::Next;
        }
        c.scroll_px(e.vcenter(), Vec2::new(-5.0, 1.5), NONE, TouchPhase::Moved);
        Flow::Wait
    });
    s.add("fly", |e, c| {
        let m = e.vcenter();
        match c.n {
            1 => {
                c.down(m, MouseButton::Right, NONE, 1);
                c.key_down("w");
                Flow::Wait
            }
            2..=110 => {
                c.move_to(
                    m + Vec2::new(c.n as f32 * 0.8, (c.n as f32 * 0.05).sin() * 20.0),
                    Some(MouseButton::Right),
                    NONE,
                );
                Flow::Wait
            }
            _ => {
                c.key_up("w");
                c.up(m, MouseButton::Right, NONE, 1);
                Flow::Next
            }
        }
    });
    s.add("follow playback", |e, c| match c.n {
        1 => {
            c.click(Vec2::new(e.tl.tick_x(e.sim.frames.len() / 5), e.ruler_y()));
            c.key("shift-f");
            Flow::Wait
        }
        2 => {
            c.key("space");
            Flow::Wait
        }
        3..=330 => {
            if c.n % 4 == 0 && (100..200).contains(&c.n) {
                let m = e.vcenter();
                c.drag(&[m, m + Vec2::new(5.0, 0.0)], MouseButton::Middle, NONE);
            }
            Flow::Wait
        }
        _ => {
            c.key("space");
            c.key("shift-f");
            c.key("home");
            Flow::Next
        }
    });
    s.add("search session", |e, c| match c.n {
        1 => {
            let cp = e
                .sim
                .frames
                .windows(2)
                .find(|w| w[1].waypoints > w[0].waypoints)
                .and_then(|w| w[1].last_crossing)
                .map(|x| x.0);
            if let Some(w) = cp {
                c.click_id(&format!("gate-{w}"));
            }
            Flow::Wait
        }
        2..=20 => Flow::Wait,
        21 => {
            c.click_id("gate-goal");
            Flow::Wait
        }
        22..=40 => Flow::Wait,
        41 => {
            c.click_id("goal-obj");
            c.key("f");
            Flow::Wait
        }
        42..=70 => Flow::Wait,
        71 => {
            e.spec.attempts = 320;
            c.click_id("sem-toggle");
            Flow::Wait
        }
        72..=120 => Flow::Wait,
        121 => {
            c.key("cmd-r");
            Flow::Wait
        }
        _ if e.search.running() || c.n < 130 => Flow::Wait,
        _ => Flow::Next,
    });
    s.add("preview and accept", |e, c| {
        let last = e.search.live.lock().unwrap().candidates.last().map(|x| x.id);
        match (c.n, last) {
            (_, None) => Flow::Next,
            (1, Some(id)) => {
                c.click_id(&format!("cand-{id}"));
                Flow::Wait
            }
            (2..=150, _) => Flow::Wait,
            (151, Some(id)) => {
                c.click_id(&format!("acc-{id}"));
                Flow::Wait
            }
            (152..=260, _) => Flow::Wait,
            _ => Flow::Next,
        }
    });
    s.add("stop recording", |e, c| {
        perf_end(e, c, "screen recording (camera work + search session)");
        c.stop_recording();
        Flow::Next
    });
}
