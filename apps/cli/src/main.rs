const HELP: &str = "usage: gearbox [--game DIR] <command> [args]

  setup [--game DIR]   find Trackmania, save it, build the pack cache (run this first)
  assets <command>     game packs: extract, glTF export, checks (`gearbox assets` lists them)
  sandbox …            placement and picking (`gearbox sandbox --help`)
  probe MAP INPUTS CSV trick signatures along a run
  golden <command>     golden traces (`gearbox golden` lists them)

--game DIR uses the Trackmania folder (or its Packs folder) DIR for this run.

GBX files:";

fn main() -> anyhow::Result<()> {
    run().or_else(|error| match error.downcast::<clap::Error>() {
        Ok(error) => error.exit(),
        Err(error) => Err(error),
    })
}

fn run() -> anyhow::Result<()> {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    let selection = gearbox_cli::take_game(&mut args)?;
    let game = selection.as_deref();
    let cmd = if args.is_empty() { String::from("help") } else { args.remove(0) };
    match cmd.as_str() {
        "setup" => gearbox_cli::setup::main(args, game),
        "assets" => gearbox_cli::assets::main(args, game),
        "golden" => gearbox_cli::golden::main(args, game),
        "sandbox" => gearbox_cli::sandbox::main(args, game),
        "probe" => gearbox_cli::probe::main(args, game),
        "help" | "-h" | "--help" => {
            println!("{HELP}\n{}", gearbox_cli::gbx::USAGE.trim_start_matches("usage:").trim_end());
            match gearbox_packs::install::Game::locate(game) {
                Ok(game) => println!("\nTrackmania packs: {}", game.packs.display()),
                Err(e) => println!("\n{e}"),
            }
            Ok(())
        }
        _ => gearbox_cli::gbx::main([cmd].into_iter().chain(args).collect(), game),
    }
}
