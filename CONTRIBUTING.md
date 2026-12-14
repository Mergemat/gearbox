# Contributing

Issues and pull requests are welcome.

## Setup

Install Rust with [rustup](https://rustup.rs) and Trackmania 2020, then:

```sh
cargo run --release -p gearbox-cli -- setup
```

## Before you push

```sh
cargo fmt --all
cargo clippy --release --workspace --all-targets -- -D warnings
cargo test --release --workspace
cargo run --release -p gearbox-cli -- golden check
```

CI runs the first three on macOS, Linux and Windows, plus `cargo deny`. It
can't run `golden check`: that needs the game's packs, so run it yourself
when you touch the engine or the world builder. Every case must stay
`EXACT`.

On macOS with Command Line Tools alone, add
`--features gpui_platform/runtime_shaders` to the Clippy and test commands
before any `--` separator. This compiles shaders at runtime when the Metal
compiler is unavailable.

## Engine benchmarks

Run the same map, run count and tick count on both builds. An optional
fourth argument points to the game folder.

```sh
cargo run --release --locked -p gearbox-world --example engine_bench -- tests/golden/maps/pf-364816.Map.Gbx 400 800
```

The first measurement times full-throttle physics after the countdown.
It excludes loading, restoring the starting state and one warmup run.
The other two compare replaying from the start with using `ReplayCache`
when steering changes over the last eight ticks or the target advances
one tick at a time. Each comparison includes its first uncached request
in the total and checks the resulting clock, controls, body and race.

The cache keeps up to 32 savestates and the input history for one origin
and seed. Only matching control bits can reuse a prefix. Fixed placements
in the editor still run from the origin.

## Local fixtures

The default suite uses checked-in fixtures. Tests that need a local game
or a private corpus are marked ignored. Run an individual fixture group
after setting its paths. This example assumes the corpus is in `data/`.

```sh
GBX_TEST_DATA="$PWD/data" cargo test --release --locked -p gearbox-gbx --test replays -- --ignored
```

- `GBX_TEST_DATA` points to the corpus containing `tmx/`, `inputs/`, `replays/`,
  `crystal/` and `game/`. Game-backed tests also use the installation found by
  `gearbox setup`.
- `GBX_PF_MAPS` and `GBX_ITEM_MAPS` point to the respective map directories.
  `GEARBOX_CRYSTAL_TEST_MAP` points to a map with DHA deformation items.
- Network tests use `GEARBOX_TEST_GAME` and a matching map and record for each
  scenario. Set `GEARBOX_TEST_MAP` and `GEARBOX_TEST_RECORD` for the standard
  scenario. Use the prefixes `GEARBOX_TEST_EFFECT_` and `GEARBOX_TEST_LOOP_`
  for the effect and loop scenarios.

Use `-- --include-ignored` to run the default and local tests together when
all fixtures are available. Missing required fixtures fail the selected tests.

## Rules

- The engine must stay exact. Don't reorder float operations, change
  iteration order or swap in "equivalent" math: results must match bit for
  bit.
- Names explain the code; the codebase carries no comments.
- Commit messages follow [Conventional Commits](https://www.conventionalcommits.org):
  `feat:`, `fix:`, `perf:`, `refactor:`, `chore:`, `ci:`. Release notes are
  generated from them.

## Releases

Maintainers release from Actions → **Release** → Run workflow, with a
version like `0.2.0` (or `0.2.0-rc.1` for a pre-release). The workflow tests,
tags, builds every platform and publishes the release.
