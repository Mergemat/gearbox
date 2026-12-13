pub mod assets;
pub mod gbx;
pub mod golden;
pub mod probe;
pub mod sandbox;
pub mod setup;

use std::path::PathBuf;

use anyhow::{Context, Result, ensure};

pub fn take_game(args: &mut Vec<String>) -> Result<Option<PathBuf>> {
    let mut game = None;
    let mut rest = Vec::with_capacity(args.len());
    let mut it = std::mem::take(args).into_iter();
    while let Some(arg) = it.next() {
        let dir = if arg == "--game" {
            it.next().context("--game needs the Trackmania folder")?
        } else if let Some(dir) = arg.strip_prefix("--game=") {
            dir.to_owned()
        } else {
            rest.push(arg);
            continue;
        };
        ensure!(game.is_none(), "specify --game only once");
        ensure!(!dir.is_empty() && !dir.starts_with("--"), "--game needs the Trackmania folder");
        game = Some(PathBuf::from(dir));
    }
    *args = rest;
    Ok(game)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn game_selection_is_local_to_each_invocation() {
        for (args, dir) in [
            (vec!["--game", "one", "golden", "list"], Some("one")),
            (vec!["golden", "list", "--game=two"], Some("two")),
            (vec!["golden", "list"], None),
        ] {
            let mut args = args.into_iter().map(String::from).collect();
            assert_eq!(take_game(&mut args).unwrap(), dir.map(PathBuf::from));
            assert_eq!(args, ["golden", "list"]);
        }
        for args in [vec!["--game"], vec!["--game="], vec!["--game", "--dir"], vec!["--game=a", "--game=b"]] {
            assert!(take_game(&mut args.into_iter().map(String::from).collect()).is_err());
        }
    }
}
