mod app;
mod background;
mod bundle;
mod camera;
mod catalog;
mod commands;
mod compare;
mod doc;
mod engine;
mod first_run;
mod fmt;
mod gfx;
mod gizmo;
#[cfg(test)]
mod headless;
mod lab;
mod materials;
mod memo;
#[cfg(feature = "headless")]
mod offscreen;
mod optimize;
mod options;
mod picker;
mod project;
mod replay;
mod scene;
mod script;
mod setups;
mod sim;
mod stats;
mod theme;
mod theme_icons;
mod timeline;
mod ui;
mod visual;

use std::path::PathBuf;

use anyhow::{Context as _, Result};
use gpui::{App, AppContext, Bounds, TitlebarOptions, WindowBounds, WindowOptions, px, size};

use app::Editor;
use gfx::renderer::{Composite, Gpu, Renderer};
use options::Options;

fn window_number(window: &gpui::Window) -> Option<isize> {
    use raw_window_handle::{HasWindowHandle, RawWindowHandle};
    let RawWindowHandle::AppKit(h) = HasWindowHandle::window_handle(window).ok()?.as_raw() else {
        return None;
    };
    let view = h.ns_view.as_ptr() as *mut objc2::runtime::AnyObject;
    unsafe {
        let win: *mut objc2::runtime::AnyObject = objc2::msg_send![&*view, window];
        if win.is_null() {
            return None;
        }
        Some(objc2::msg_send![&*win, windowNumber])
    }
}

fn keep_on_screen(window: &gpui::Window) {
    use raw_window_handle::{HasWindowHandle, RawWindowHandle};
    const ALL_SPACES: usize = 1 << 0;
    const FULL_SCREEN_AUXILIARY: usize = 1 << 8;
    let Ok(handle) = HasWindowHandle::window_handle(window) else { return };
    let RawWindowHandle::AppKit(h) = handle.as_raw() else { return };
    let view = h.ns_view.as_ptr() as *mut objc2::runtime::AnyObject;
    unsafe {
        let win: *mut objc2::runtime::AnyObject = objc2::msg_send![&*view, window];
        if win.is_null() {
            return;
        }
        let _: () = objc2::msg_send![&*win, setCollectionBehavior: ALL_SPACES | FULL_SCREEN_AUXILIARY];
        let _: () = objc2::msg_send![&*win, setHidesOnDeactivate: false];
        let _: () = objc2::msg_send![&*win, orderFrontRegardless];
    }
}

fn script_home(dir: &std::path::Path) -> Result<tempfile::TempDir> {
    std::fs::create_dir_all(dir).with_context(|| format!("creating script directory {}", dir.display()))?;
    tempfile::Builder::new()
        .prefix(".gearbox-")
        .tempdir_in(std::path::absolute(dir)?)
        .context("creating isolated script home")
}

fn main() -> Result<()> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.first().is_some_and(|a| a == "bundle") {
        return bundle::run(&args[1..]);
    }
    let opts = options::parse(args)?;
    let game = match gearbox_packs::install::Game::locate(opts.game.as_deref()) {
        Ok(game) => Some(game),
        Err(e) if opts.game.is_some() || opts.scenario.is_some() || opts.headless => return Err(e),
        Err(_) => None,
    };
    let script_dir = opts.scenario.as_ref().and_then(options::Scenario::script_dir);
    let scratch = script_dir.map(script_home).transpose()?;
    let home = match &scratch {
        Some(dir) => dir.path().join("editor"),
        None => gearbox_packs::install::data_dir().join("editor"),
    };
    let composite = opts.composite.unwrap_or(Composite::Surface);
    let gpu = Gpu::new()?;
    eprintln!("gpu: {} (timestamps {}), composite {:?}", gpu.adapter, gpu.timestamps, composite);
    let mut renderer = Renderer::new(gpu, composite, theme::rgb8(theme::BG));
    renderer.pipelined = !opts.sync;
    let scene = scene::Scene::new(renderer);
    #[cfg(feature = "headless")]
    if opts.headless {
        return offscreen::run(opts, game.context("no game")?, home, scene);
    }
    let (opened_tx, opened_rx) = futures::channel::mpsc::unbounded();
    let application = gpui_platform::application().with_assets(theme_icons::Icons);
    application.on_open_urls(move |urls| {
        for url in urls {
            if let Some(path) = url.strip_prefix("file://").map(percent_decoded) {
                let _ = opened_tx.unbounded_send(PathBuf::from(path));
            }
        }
    });
    application.run(move |cx: &mut App| {
        if let Err(e) = theme::load_fonts(cx) {
            eprintln!("fonts: {e:#}");
        }
        commands::bind_keys(cx);
        let start = move |game, cx: &mut App| open_editor(opts, game, home, scene, opened_rx, cx);
        match game {
            Some(game) => start(game, cx),
            None => first_run::open(cx, start),
        }
        cx.activate(true);
    });
    Ok(())
}

fn open_editor(
    opts: Options,
    game: gearbox_packs::install::Game,
    home: PathBuf,
    scene: scene::Scene,
    mut opened: futures::channel::mpsc::UnboundedReceiver<PathBuf>,
    cx: &mut App,
) {
    let [w, h] = opts.size.unwrap_or([1600.0, 980.0]);
    let bounds = Bounds::centered(None, size(px(w), px(h)), cx);
    let scripted = opts.automated();
    let handle = cx
        .open_window(
            WindowOptions {
                window_bounds: Some(WindowBounds::Windowed(bounds)),
                titlebar: Some(TitlebarOptions {
                    title: Some("Gearbox".into()),
                    appears_transparent: true,
                    traffic_light_position: Some(gpui::point(px(14.0), px(13.0))),
                }),
                focus: true,
                show: true,
                kind: if scripted { gpui::WindowKind::Floating } else { gpui::WindowKind::Normal },
                inactive_frame_interval: if scripted {
                    None
                } else {
                    Some(std::time::Duration::from_micros(33_333))
                },
                ..Default::default()
            },
            move |window, cx| cx.new(|cx| Editor::new(opts, game, home, scene, window, cx)),
        )
        .expect("opening the window");
    let _ = handle.update(cx, |app, window, _| {
        app.window_id = window_number(window);
        if scripted {
            keep_on_screen(window);
        }
    });
    cx.spawn(async move |cx| {
        use futures::StreamExt;
        while let Some(path) = opened.next().await {
            let _ = handle.update(cx, |editor, _, cx| editor.open_file(&path, cx));
        }
    })
    .detach();
}

fn percent_decoded(text: &str) -> String {
    let bytes = text.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        let hex = bytes
            .get(i + 1..i + 3)
            .and_then(|h| std::str::from_utf8(h).ok())
            .and_then(|h| u8::from_str_radix(h, 16).ok());
        match (bytes[i], hex) {
            (b'%', Some(byte)) => {
                out.push(byte);
                i += 3;
            }
            (byte, _) => {
                out.push(byte);
                i += 1;
            }
        }
    }
    String::from_utf8_lossy(&out).into_owned()
}

#[cfg(test)]
mod tests {
    #[test]
    fn scripts_leave_existing_editor_directories_alone() {
        let output = tempfile::tempdir().unwrap();
        let editor = output.path().join("editor");
        std::fs::create_dir(&editor).unwrap();
        let first = super::script_home(output.path()).unwrap();
        let second = super::script_home(output.path()).unwrap();
        assert_ne!(first.path(), second.path());
        assert_ne!(first.path(), editor);
        drop((first, second));
        assert!(editor.exists());
    }
}
