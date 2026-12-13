use gpui::prelude::FluentBuilder;
use gpui::{
    AnyElement, Context, InteractiveElement, IntoElement, ParentElement, StatefulInteractiveElement, Styled,
    div, px,
};

use crate::app::*;
use crate::setups::Want;
use crate::theme::{self, c};
use crate::ui::widgets::*;

const KMH: Num = Num { decimals: 0, unit: "km/h", step: 5.0, min: 0.0, max: 400.0, width: 0.0 };
const DEG: Num = Num { decimals: 0, unit: "\u{00b0}", step: 5.0, min: 0.0, max: 180.0, width: 0.0 };
const CELL_W: f32 = 38.0;

impl Editor {
    pub fn setups_panel(&mut self, cx: &mut Context<Self>) -> impl IntoElement {
        let mut body: Vec<AnyElement> = Vec::new();
        body.push(heading("Setups").into_any_element());
        let spot = self.setup_spot().map_or("nothing simulated at the playhead".into(), |s| s.1);
        body.push(prop("From", muted(spot)).id("setups-from").tooltip(tip("Where entries start", Some("The placed car if there is one, else the car at the playhead. Each entry turns it by a heading and gives it a speed."))).into_any_element());
        let want = self.choice(
            "setups.want",
            self.setups.ask.want,
            Want::ALL.iter().map(|w| (w.label(), *w)).collect(),
            |e, w, _| e.setups.ask.want = w,
            cx,
        );
        body.push(prop("Want", want).into_any_element());
        let over =
            self.duration_field("setups.ticks", self.setups.ask.ticks, |e, k, _| e.setups.ask.ticks = k, cx);
        body.push(
            prop("Over", over)
                .id("setups-over")
                .tooltip(tip("How long after the entry it's judged", None))
                .into_any_element(),
        );
        let speeds = self.num(
            "setups.speeds",
            f64::from(self.setups.ask.speed_span),
            KMH,
            |e, x, _| e.setups.ask.speed_span = x as f32,
            cx,
        );
        body.push(prop("Speeds \u{00b1}", speeds).into_any_element());
        let headings = self.num(
            "setups.headings",
            f64::from(self.setups.ask.heading_span),
            DEG,
            |e, x, _| e.setups.ask.heading_span = x as f32,
            cx,
        );
        body.push(prop("Headings \u{00b1}", headings).into_any_element());
        let tries = self.num(
            "setups.tries",
            self.setups.ask.tries as f64,
            INT.range(1.0, 100_000.0),
            |e, x, _| e.setups.ask.tries = x.round() as usize,
            cx,
        );
        body.push(prop("Tries each", tries).into_any_element());
        let running = self.setups.running();
        body.push(
            div()
                .px(px(theme::PAD))
                .py(px(theme::SP2))
                .flex()
                .child(if running {
                    btn("setups-stop", "Stop", Btn::Danger)
                        .on_click(cx.listener(|this, _, _, cx| {
                            this.stop_setups();
                            cx.notify();
                        }))
                        .into_any_element()
                } else {
                    btn("setups-run", "Find setups", Btn::Primary)
                        .on_click(cx.listener(|this, _, _, cx| {
                            this.find_setups();
                            cx.notify();
                        }))
                        .into_any_element()
                })
                .into_any_element(),
        );
        body.push(self.setups_grid(cx));
        div().id("setups-panel").size_full().overflow_y_scroll().pb(px(16.0)).flex().flex_col().children(body)
    }

    fn setups_grid(&mut self, cx: &mut Context<Self>) -> AnyElement {
        let (sweep, want, cells, error, running, elapsed, from) = {
            let f = self.setups.found.lock().unwrap();
            (f.sweep.clone(), f.want, f.cells.clone(), f.error.clone(), f.running, f.elapsed, f.from.clone())
        };
        let mut v = div().flex().flex_col();
        if let Some(e) = error {
            v = v.child(
                div().px(px(theme::PAD)).text_size(px(theme::FS_BODY)).text_color(c(theme::ERROR)).child(e),
            );
        }
        let (Some(sweep), Some(want)) = (sweep, want) else {
            return v
                .child(div().px(px(theme::PAD)).child(muted(
                    "Place the car or move the playhead to a spot, pick what you want and press Find setups.",
                )))
                .into_any_element();
        };
        let done = cells.iter().filter(|c| c.is_some()).count();
        v = v.child(div().px(px(theme::PAD)).pb(px(theme::SP2)).child(muted(format!(
            "{} from {from} \u{00b7} {done}/{} entries \u{00b7} {elapsed:.0} s{}",
            want.label(),
            cells.len(),
            if running { "" } else { " \u{00b7} done" }
        ))));
        let shown = |cell: &gearbox_search::setups::Cell| match cell.score {
            gearbox_search::target::Score::Moment { held: true, value, .. } => Some(want.shown(value)),
            _ => None,
        };
        let top = cells.iter().flatten().filter_map(shown).map(|s| s.0).fold(0.0f64, f64::max);
        let label = |s: &str, w: f32| {
            div()
                .w(px(w))
                .flex_none()
                .flex()
                .justify_end()
                .text_size(px(theme::FS_SMALL))
                .text_color(c(theme::FAINT))
                .child(s.to_string())
        };
        let mut grid = div().px(px(theme::PAD)).flex().flex_col().gap(px(2.0)).child(
            div()
                .flex()
                .gap(px(2.0))
                .child(label("km/h \\ \u{00b0}", 56.0))
                .children(sweep.yaws_deg.iter().map(|y| label(&format!("{y:+.0}"), CELL_W))),
        );
        let cols = sweep.yaws_deg.len();
        for (r, speed) in sweep.speeds_kmh.iter().enumerate() {
            let mut row = div().flex().gap(px(2.0)).child(label(&format!("{speed:.0}"), 56.0));
            for col in 0..cols {
                let i = r * cols + col;
                let picked = self.setups.picked == Some(i);
                let (bg, text) = match cells[i].as_ref().map(|cell| (cell, shown(cell))) {
                    Some((_, Some((x, t)))) if top > 0.0 => {
                        (theme::alpha(theme::OK, 0.12 + 0.7 * (x / top) as f32), t)
                    }
                    Some((_, Some((_, t)))) => (theme::alpha(theme::OK, 0.12), t),
                    Some((_, None)) => (theme::alpha(theme::MUTED, 0.08), "\u{2014}".into()),
                    None => (theme::alpha(theme::MUTED, 0.03), "\u{00b7}".into()),
                };
                row = row.child(
                    div()
                        .id(("setup-cell", i))
                        .w(px(CELL_W))
                        .h(px(22.0))
                        .flex_none()
                        .flex()
                        .items_center()
                        .justify_center()
                        .rounded(px(3.0))
                        .bg(bg)
                        .when(picked, |d| d.border_1().border_color(c(theme::PIN)))
                        .cursor_pointer()
                        .child(mono(text, theme::FS_SMALL))
                        .on_click(cx.listener(move |this, _, _, cx| {
                            this.setups.picked = Some(i);
                            cx.notify();
                        })),
                );
            }
            grid = grid.child(row);
        }
        v = v.child(grid);
        if let Some(i) = self.setups.picked
            && let Some(Some(cell)) = cells.get(i)
        {
            let exit = cell.end.local_velocity().iter().map(|x| x * x).sum::<f32>().sqrt() * 3.6;
            let what = shown(cell).map_or("doesn't get it".into(), |(_, t)| match want {
                Want::Fastest => format!("{t} km/h at the end"),
                _ => format!("{} held {t} s", want.label()),
            });
            v = v
                .child(heading("Entry").into_any_element())
                .child(prop("Enters at", text(format!("{:.0} km/h, {:+.0}\u{00b0}", cell.speed_kmh, cell.yaw_deg))))
                .child(prop("Gives", text(format!("{what} \u{00b7} leaves at {exit:.0} km/h"))))
                .child(crate::ui::solve::trick_badges(Some([
                    cell.events.nosebug_ticks,
                    cell.events.bugslide_ticks,
                    cell.events.uberbug_ticks,
                ])).px(px(theme::PAD)))
                .child(
                    div()
                        .px(px(theme::PAD))
                        .pt(px(theme::SP2))
                        .flex()
                        .gap(px(theme::SP2))
                        .child(
                            btn("cell-try", "Try it", Btn::Normal)
                                .tooltip(tip("Try it", Some("Places the car as this entry and writes its inputs after it (undoable).")))
                                .on_click(cx.listener(move |this, _, _, cx| {
                                    this.try_cell(i);
                                    cx.notify();
                                })),
                        )
                        .child(
                            btn("cell-save", "Save setup", Btn::Quiet)
                                .tooltip(tip("Save as a setup", Some("Kept under Setups, to Reach from a run and Join.")))
                                .on_click(cx.listener(move |this, _, _, cx| {
                                    this.save_cell(i);
                                    cx.notify();
                                })),
                        ),
                );
        }
        v.into_any_element()
    }
}
