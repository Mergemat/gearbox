use anyhow::Result;
use std::io::Read;
use std::process::{Command, Stdio};
use std::sync::{
    Mutex,
    atomic::{AtomicUsize, Ordering},
};
use std::time::{Duration, Instant};

use super::args::Workers;

pub(super) const RESULT: &str = "GOLDEN\t";

pub(super) struct Report {
    pub id: String,
    pub line: String,
    pub success: bool,
}

pub(super) fn fan_out(prefix: &[&str], jobs: Vec<(String, Vec<String>)>, o: &Workers) -> Result<Vec<Report>> {
    let host = std::env::current_exe()?;
    let nice = cfg!(unix) && Command::new("nice").arg("true").status().is_ok_and(|s| s.success());
    let next = AtomicUsize::new(0);
    let results = Mutex::new(Vec::with_capacity(jobs.len()));
    let total = jobs.len();
    std::thread::scope(|s| {
        for _ in 0..o.jobs.get().min(total) {
            s.spawn(|| {
                loop {
                    let i = next.fetch_add(1, Ordering::Relaxed);
                    let Some((id, args)) = jobs.get(i) else { return };
                    let mut cmd = if nice {
                        let mut c = Command::new("nice");
                        c.args(["-n", "10"]).arg(&host);
                        c
                    } else {
                        Command::new(&host)
                    };
                    cmd.args(prefix)
                        .args(args)
                        .stdin(Stdio::null())
                        .stdout(Stdio::piped())
                        .stderr(Stdio::piped());
                    if let Some(p) = &o.packs {
                        cmd.arg("--packs").arg(p);
                    }
                    let (success, line) = run_child(cmd, Duration::from_secs(o.timeout.get()));
                    let mut reports = results.lock().unwrap();
                    println!("[{}/{total}] {id}\t{line}", reports.len() + 1);
                    reports.push((i, Report { id: id.clone(), success, line }));
                }
            });
        }
    });
    let mut results = results.into_inner().unwrap();
    results.sort_unstable_by_key(|(index, _)| *index);
    Ok(results.into_iter().map(|(_, report)| report).collect())
}

fn run_child(mut cmd: Command, timeout: Duration) -> (bool, String) {
    let mut child = match cmd.spawn() {
        Ok(c) => c,
        Err(e) => return (false, format!("ERROR spawning: {e}")),
    };
    let read = |mut r: Box<dyn Read + Send>| {
        std::thread::spawn(move || {
            let mut s = String::new();
            let _ = r.read_to_string(&mut s);
            s
        })
    };
    let out = read(Box::new(child.stdout.take().unwrap()));
    let err = read(Box::new(child.stderr.take().unwrap()));
    let began = Instant::now();
    let status = loop {
        match child.try_wait() {
            Ok(Some(s)) => break Ok(s),
            Ok(None) if began.elapsed() > timeout => {
                let _ = child.kill();
                let _ = child.wait();
                break Err(format!("ERROR timed out after {} s", timeout.as_secs()));
            }
            Ok(None) => std::thread::sleep(Duration::from_millis(50)),
            Err(e) => {
                let _ = child.kill();
                let _ = child.wait();
                break Err(format!("ERROR waiting for worker: {e}"));
            }
        }
    };
    let (out, err) = (out.join().unwrap_or_default(), err.join().unwrap_or_default());
    let status = match status {
        Ok(status) => status,
        Err(error) => return (false, error),
    };
    if let Some(l) = out.lines().find_map(|l| l.strip_prefix(RESULT)) {
        return (status.success(), l.to_string());
    }
    let why = err
        .lines()
        .rev()
        .find(|l| l.contains("panicked") || l.contains("Error") || l.contains("error"))
        .or(err.lines().last())
        .unwrap_or("")
        .chars()
        .take(300)
        .collect::<String>();
    (false, format!("ERROR {status}: {why}"))
}
