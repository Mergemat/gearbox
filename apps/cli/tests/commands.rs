use std::process::{Command, Output};

fn run(args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_gearbox"))
        .args(["--game", "no-such-install"])
        .args(args)
        .output()
        .unwrap()
}

#[test]
fn invalid_commands_fail_before_opening_game_files() {
    for (args, expected) in [
        (&["assets", "list"][..], "<PAK>"),
        (&["assets", "unpack", "a"][..], "<KEY>"),
        (&["assets", "embedded", "a"][..], "<SUBSTRING>"),
        (&["assets", "gltf-car", "no-such-car", "a"][..], "unknown car"),
        (&["assets", "list", "a", "aé00000000000000000000000000000"][..], "hex digits"),
        (&["golden", "check", "--jobs", "0"][..], "--jobs"),
        (&["golden", "check", "--perturb", "0:65"][..], "state word out of range"),
        (&["golden", "check", "--typo"][..], "--typo"),
        (&["golden", "list", "--maps", "a"][..], "--maps"),
        (&["sandbox", "a", "pick", "--origin", "0,nan,0", "--direction", "1,0,0"][..], "finite"),
    ] {
        let result = run(args);
        let error = String::from_utf8_lossy(&result.stderr);
        assert!(!result.status.success(), "{args:?}");
        assert!(error.contains(expected), "{args:?}: {error}");
        assert!(!error.contains("panicked") && !error.contains("no-such-install"), "{args:?}: {error}");
    }
}

#[test]
fn trace_inspection_uses_only_the_requested_files() {
    for filter in ["golden", ".trace.zst"] {
        let listing = run(&["golden", "list", "--case", filter]);
        assert!(listing.status.success() && listing.stdout.is_empty());
    }
    let listing = run(&["golden", "list", "--case", "rec-pf353727"]);
    assert!(listing.status.success(), "{:?}", listing.stderr);
    let stdout = String::from_utf8(listing.stdout).unwrap();
    assert_eq!(stdout.lines().count(), 1);
    assert!(stdout.contains("pf-353727/rec-pf353727"), "{stdout}");
    let trace = concat!(env!("CARGO_MANIFEST_DIR"), "/../../tests/golden/pf-353727/rec-pf353727.trace.zst");
    let shown = run(&["golden", "show", trace, "0"]);
    assert!(shown.status.success());
    assert!(String::from_utf8_lossy(&shown.stdout).contains("tick 0"));
}

#[test]
fn record_workers_accept_option_like_case_ids() {
    for id in ["-case", "--game=demo"] {
        let entry = format!("--entry={id}\tmissing-map\t-\trandom:1\t10");
        let result = run(&["golden", "one-record", ".", &entry, "--packs", "nonexistent"]);
        assert!(!result.status.success());
        let stderr = String::from_utf8_lossy(&result.stderr);
        assert!(stderr.contains("map missing-map:"), "{stderr}");
    }
}
