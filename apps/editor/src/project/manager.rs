use crate::app::Editor;
use crate::background::Key;
use crate::doc::{Doc, Origin};
use crate::engine::session::InputSel;
use crate::project;
use gpui::Context;
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::Instant;

#[derive(Default)]
pub struct ProjectsUi {
    pub entries: Vec<project::Entry>,
    pub filter: String,
    pub picking_map: bool,
    pub renaming: Option<PathBuf>,
    pub selected: Option<PathBuf>,
    pub selected_map: Option<PathBuf>,
    pub sort: ProjectSort,
    pub map_sort: MapSort,
    pub new_name: Option<String>,
    pub trashed: Option<(String, Vec<(PathBuf, PathBuf)>, Instant)>,
    pub tab: MapTab,
    pub cards: HashMap<PathBuf, crate::project::mapcards::MapCard>,
    pub cards_total: usize,
    pub cols: usize,
    pub card_w: f32,
    pub cards_rx: Option<std::sync::mpsc::Receiver<crate::project::mapcards::MapCard>>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ProjectSort {
    #[default]
    Edited,
    Name,
    Map,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum MapSort {
    #[default]
    Newest,
    Name,
    AuthorTime,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum MapTab {
    #[default]
    Recent,
    Mine,
    Downloads,
    Test,
}

#[derive(Default)]
pub struct Saves {
    snapshot: Option<Snapshot>,
    deadline: Option<Instant>,
    unavailable_ghosts: Vec<(usize, PathBuf)>,
}

#[derive(Default)]
pub enum Opening {
    #[default]
    Map,
    NewProject,
    Project {
        doc: Doc,
        renamed: bool,
    },
    Replay {
        doc: Doc,
        prior_ms: i32,
    },
}

impl Opening {
    pub fn len(&self) -> Option<usize> {
        match self {
            Self::Map | Self::NewProject => None,
            Self::Project { doc, .. } | Self::Replay { doc, .. } => Some(doc.len),
        }
    }

    pub fn needs_save(&self) -> bool {
        matches!(self, Self::NewProject | Self::Project { renamed: true, .. })
    }
}

struct Snapshot {
    name: String,
    ghosts: Vec<PathBuf>,
    doc: Doc,
    spec: crate::optimize::Spec,
    route: crate::lab::RouteSpec,
    finishes: project::Finishes,
}

impl Snapshot {
    fn matches<'a>(
        &self,
        doc: &Doc,
        spec: &crate::optimize::Spec,
        route: &crate::lab::RouteSpec,
        name: &str,
        ghosts: impl Iterator<Item = &'a PathBuf>,
    ) -> bool {
        self.doc == *doc
            && self.spec == *spec
            && self.route == *route
            && self.name == name
            && ghosts.eq(&self.ghosts)
    }
}

impl Editor {
    fn ghost_paths(&self) -> impl Iterator<Item = &PathBuf> {
        self.ghosts.iter().map(|g| &g.track.path)
    }

    pub(crate) fn mark_saved(&mut self, name: String, doc: Doc, finishes: project::Finishes) {
        self.saves.snapshot = Some(Snapshot {
            name,
            ghosts: self.ghost_paths().cloned().collect(),
            doc,
            spec: self.spec.clone(),
            route: self.route.clone(),
            finishes,
        });
        self.saves.deadline = None;
    }

    pub fn open_project(&mut self, path: &Path, cx: &mut Context<Self>) {
        if !self.save_changes() {
            return;
        }
        match project::load(path, &self.home) {
            Ok(l) => {
                self.project_path = Some(path.to_path_buf());
                let named = self.pm.entries.iter().find(|e| e.path == path).is_none_or(|e| e.named);
                self.project_name = match self.pm.cards.get(&l.map) {
                    Some(card) if !named => card.name.clone(),
                    _ => l.name.clone(),
                };
                let renamed = self.project_name != l.name;
                self.projects_open = false;
                self.spec = l.search;
                self.route = l.route;
                let inputs = InputSel::Memory((*l.doc.inputs).clone(), l.doc.run_name.clone());
                self.saves = Saves::default();
                self.open_map(&l.map, inputs, Opening::Project { doc: l.doc.clone(), renamed }, cx);
                for (index, path) in l.ghosts.into_iter().enumerate() {
                    if !self.add_ghost(&path) {
                        self.saves.unavailable_ghosts.push((index, path));
                    }
                }
                self.mark_saved(l.name, l.doc, l.finishes);
                self.info("io", format!("opened project {}", path.display()));
            }
            Err(e) => {
                let message = format!("open project: {e:#}");
                if self.map.is_none() {
                    self.open_error = Some(message.clone());
                }
                self.error("io", message);
                cx.notify();
            }
        }
    }

    fn save_changes(&mut self) -> bool {
        !self.document_open() || !self.dirty_doc() || self.save_project()
    }

    pub fn save_project(&mut self) -> bool {
        let Some(map) = self.map.as_deref().filter(|_| self.sim.stem.is_some()) else { return false };
        let path =
            self.project_path.clone().unwrap_or_else(|| project::new_path(&self.home, &self.project_name));
        let mut ghosts: Vec<PathBuf> = self.ghost_paths().cloned().collect();
        for (index, path) in &self.saves.unavailable_ghosts {
            ghosts.insert((*index).min(ghosts.len()), path.clone());
        }
        let finishes = self.finishes();
        match project::save(
            &path,
            &self.home,
            &self.project_name,
            &finishes,
            map,
            &self.doc,
            &self.spec,
            &self.route,
            &ghosts,
        ) {
            Ok(_) => {
                self.project_path = Some(path);
                self.mark_saved(self.project_name.clone(), self.doc.clone(), finishes);
                true
            }
            Err(e) => {
                self.error("io", format!("save: {e:#}"));
                false
            }
        }
    }

    pub fn finishes(&self) -> project::Finishes {
        let saved = self.saves.snapshot.as_ref();
        let run = if self.sim.done() {
            self.sim.frames.iter().find_map(|f| f.finish).map(|t| t as i32)
        } else {
            saved.and_then(|s| s.finishes.run)
        };
        let runs = self
            .doc
            .runs
            .iter()
            .map(|r| {
                self.runs_frames.get(&Key::Run(r.id)).map_or_else(
                    || {
                        let s = saved?;
                        let i = s.doc.runs.iter().position(|run| run.id == r.id)?;
                        s.finishes.runs.get(i).copied().flatten()
                    },
                    |f| f.iter().find_map(|f| f.finish).map(|t| t as i32),
                )
            })
            .collect();
        project::Finishes { run, runs }
    }

    pub fn dirty_doc(&self) -> bool {
        self.saves.snapshot.as_ref().is_none_or(|s| {
            !s.matches(&self.doc, &self.spec, &self.route, &self.project_name, self.ghost_paths())
        })
    }

    pub(crate) fn autosave(&mut self) -> bool {
        if !self.document_open() || self.opts.automated() {
            return false;
        }
        let new_times = self.project_path.is_some()
            && self.saves.snapshot.as_ref().is_none_or(|s| s.finishes != self.finishes());
        if !self.dirty_doc() && !new_times {
            self.saves.deadline = None;
            return false;
        }
        let now = Instant::now();
        match self.saves.deadline {
            None => self.saves.deadline = Some(now + std::time::Duration::from_millis(1000)),
            Some(t) if now >= t => {
                self.saves.deadline = None;
                return self.save_project();
            }
            _ => {}
        }
        false
    }

    pub fn show_projects(&mut self) {
        if !self.save_changes() {
            return;
        }
        self.pm.entries = project::list(&self.home);
        self.pm.picking_map = self.pm.entries.is_empty();
        self.pm.filter.clear();
        self.pm.renaming = None;
        self.pm.selected = self
            .project_path
            .clone()
            .filter(|p| self.pm.entries.iter().any(|e| e.path == *p))
            .or_else(|| self.pm.entries.first().map(|e| e.path.clone()));
        self.projects_open = true;
        self.load_map_cards();
    }

    pub fn show_maps(&mut self, map: Option<PathBuf>) {
        self.show_projects();
        self.pm.picking_map = true;
        self.pm.new_name = None;
        if let Some(m) = map {
            if let Some(card) = self.pm.cards.get(&m) {
                self.pm.tab = match card.source {
                    crate::project::mapcards::Source::Test => MapTab::Test,
                    _ => MapTab::Recent,
                };
            }
            self.pm.selected_map = Some(m);
        }
    }

    pub fn load_map_cards(&mut self) {
        if self.pm.cards_rx.is_some() || !self.pm.cards.is_empty() {
            return;
        }
        let mut paths: Vec<(bool, std::time::SystemTime, PathBuf)> = self
            .catalog
            .iter()
            .map(|m| {
                let test = crate::catalog::test_maps().is_some_and(|t| m.starts_with(t));
                let t = std::fs::metadata(m)
                    .and_then(|x| x.modified())
                    .unwrap_or(std::time::SystemTime::UNIX_EPOCH);
                (test, t, m.clone())
            })
            .collect();
        paths.sort_by(|a, b| a.0.cmp(&b.0).then(b.1.cmp(&a.1)));
        let mut order: Vec<PathBuf> = Vec::new();
        for p in self.pm.entries.iter().map(|e| e.map.clone()).chain(paths.into_iter().map(|p| p.2)) {
            if !order.contains(&p) && p.exists() {
                order.push(p);
            }
        }
        self.pm.cards_total = order.len();
        let w = self.waker.clone();
        self.pm.cards_rx = Some(crate::project::mapcards::load(order, Arc::new(move || w.wake())));
    }

    pub fn new_project(&mut self, map: &Path, name: Option<String>, cx: &mut Context<Self>) {
        if !self.save_changes() {
            return;
        }
        let named = name.map(|n| n.trim().to_string()).filter(|n| !n.is_empty());
        self.project_name = named
            .or_else(|| self.pm.cards.get(map).map(|c| c.name.clone()))
            .or_else(|| crate::catalog::map_stem(map))
            .unwrap_or_else(|| "Project".into());
        self.saves = Saves::default();
        self.spec = Default::default();
        self.route = Default::default();
        self.project_path = Some(project::new_path(&self.home, &self.project_name));
        self.projects_open = false;
        let inputs = InputSel::for_map(&self.home, map);
        self.open_map(map, inputs, Opening::NewProject, cx);
    }

    pub fn rename_project(&mut self, path: &Path, name: &str) {
        let name = name.trim();
        if name.is_empty() {
            return;
        }
        if self.project_path.as_deref() == Some(path) {
            let previous = std::mem::replace(&mut self.project_name, name.to_string());
            if !self.save_project() {
                self.project_name = previous;
            }
        } else if let Err(e) = project::rename(path, name) {
            self.error("io", format!("rename: {e:#}"));
        }
        self.pm.entries = project::list(&self.home);
    }

    pub fn duplicate_project(&mut self, path: &Path) {
        if self.project_path.as_deref() == Some(path) && !self.save_changes() {
            return;
        }
        match project::duplicate(path, &self.home) {
            Ok(_) => self.pm.entries = project::list(&self.home),
            Err(e) => self.error("io", format!("duplicate: {e:#}")),
        }
    }

    pub fn trash_project(&mut self, path: &Path) {
        let name = self
            .pm
            .entries
            .iter()
            .find(|e| e.path == path)
            .map_or_else(|| path.display().to_string(), |e| e.name.clone());
        let at = self.pm.entries.iter().position(|e| e.path == path);
        match project::trash(path) {
            Ok(moved) => {
                if self.project_path.as_deref() == Some(path) {
                    self.project_path = None;
                    self.saves = Saves::default();
                    self.map = None;
                }
                self.pm.trashed = Some((name, moved, Instant::now()));
                self.pm.entries = project::list(&self.home);
                if self.pm.selected.as_deref() == Some(path) {
                    self.pm.selected = at
                        .and_then(|i| self.pm.entries.get(i.min(self.pm.entries.len().saturating_sub(1))))
                        .map(|e| e.path.clone());
                }
            }
            Err(e) => self.error("io", format!("move to Trash: {e:#}")),
        }
    }

    pub fn untrash_project(&mut self) {
        let Some((name, moved, _)) = self.pm.trashed.take() else { return };
        match project::restore(&moved) {
            Ok(()) => {
                self.pm.entries = project::list(&self.home);
                self.pm.selected = moved
                    .iter()
                    .map(|(_, to)| if to.is_dir() { to.join("project.tmproj.json") } else { to.clone() })
                    .find(|p| self.pm.entries.iter().any(|e| e.path == *p));
                self.info("io", format!("put {name} back"));
            }
            Err(e) => self.error("io", format!("put back: {e:#}")),
        }
    }

    pub fn open_file(&mut self, path: &Path, cx: &mut Context<Self>) {
        let name = path.file_name().map(|n| n.to_string_lossy().to_ascii_lowercase()).unwrap_or_default();
        if name.ends_with(".replay.gbx") || name.ends_with(".ghost.gbx") {
            self.import_replay(path, cx);
        } else if name.ends_with(".tmproj.json") {
            self.open_project(path, cx);
        } else {
            self.new_project(path, None, cx);
        }
        cx.notify();
    }

    pub fn import_replay(&mut self, path: &Path, cx: &mut Context<Self>) {
        let Some(map) = self.map.clone() else {
            return self.error("io", format!("open a map before importing {}", path.display()));
        };
        if !self.document_open() || self.loading.is_some() || self.sim.busy.is_some() {
            return self.error("io", "wait for a map to open before importing a replay");
        }
        let f =
            match crate::replay::load(path).and_then(|r| crate::replay::inputs(&r, &map, &self.game.packs)) {
                Ok(f) => f,
                Err(e) => return self.error("io", format!("import {}: {e:#}", path.display())),
            };
        let name = path.file_name().unwrap_or_default().to_string_lossy().to_string();
        let start_ms = match gearbox_engine::session::Clock::new(f.t0) {
            Ok(clock) => clock.race_ms,
            Err(e) => return self.error("io", format!("import {}: {e}", path.display())),
        };
        if start_ms != self.race_ms0 && !self.save_changes() {
            return;
        }
        let need = (f.end_ms().saturating_sub(start_ms).max(0) / 10) as usize + 100;
        self.info(
            "io",
            format!("imported {name}: {} ticks from {} ms, seed {:?}", f.controls.len(), f.t0, f.seed),
        );
        if start_ms != self.race_ms0 {
            let mut d = self.doc.clone();
            self.undo.push("import replay", d.clone());
            d.remember("import");
            d.run_origin = Origin::Replay(name.clone());
            d.set_len(d.len.max(need));
            self.info("sim", "rebuilding the session for the replay's countdown");
            self.open_map(
                &map,
                InputSel::Memory(f, name),
                Opening::Replay { doc: d, prior_ms: self.race_ms0 },
                cx,
            );
            return;
        }
        self.edit("import replay", None, |d| {
            d.remember("import");
            d.inputs = Arc::new(f);
            d.run_origin = Origin::Replay(name);
            d.set_len(d.len.max(need));
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn saved_state_includes_project_name_and_ordered_ghost_paths() {
        let saved = Snapshot {
            name: "Original".into(),
            doc: Doc::new(gearbox_run::Run::blank(0), 100, Origin::Blank),
            ghosts: vec!["first".into(), "second".into()],
            spec: Default::default(),
            route: Default::default(),
            finishes: Default::default(),
        };
        let clean = |name: &str, paths: &[PathBuf]| {
            saved.matches(&saved.doc, &saved.spec, &saved.route, name, paths.iter())
        };
        assert!(clean("Original", &saved.ghosts));
        assert!(!clean("Renamed", &saved.ghosts));
        assert!(!clean("Original", &saved.ghosts[1..]));
        assert!(!clean("Original", &["second".into(), "first".into()]));
    }
}
