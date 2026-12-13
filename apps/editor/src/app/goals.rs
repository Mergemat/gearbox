use super::{Editor, Sel};
use crate::doc::{self, Goal, GoalKind, Id};
use std::collections::HashMap;

impl Editor {
    pub fn reevaluate(&mut self) {
        self.reach = doc::evaluate_each(&self.doc.goals, &self.sim.frames);
        let order = doc::run_order(&self.doc.goals, &self.reach, &self.doc.guides);
        if order.iter().enumerate().any(|(k, &i)| k != i) && order.len() == self.reach.len() {
            self.doc.goals = order.iter().map(|&i| self.doc.goals[i].clone()).collect();
            self.reach = order.iter().map(|&i| self.reach[i]).collect();
        }
        self.reach_gen += 1;
        self.ref_times = self.ref_reach(self.reference).unwrap_or_default();
    }

    pub fn add_goal(&mut self, kind: GoalKind) -> Id {
        let prefix = match &kind {
            GoalKind::Point { .. } => "P",
            GoalKind::Pose(_) => "Pose ",
            GoalKind::Box { .. } => "Box ",
            GoalKind::Gate(g) if g.kind == 1 => "Finish",
            GoalKind::Gate(_) => "CP",
        };
        let mut id = 0;
        let name = match &kind {
            GoalKind::Gate(g) => self.gate_name(g.waypoint),
            _ => self.doc.goal_name(prefix),
        };
        self.edit("add goal", None, |d| {
            id = d.id();
            d.goals.push(Goal { id, name, kind, visible: true, when: Default::default() });
        });
        self.select(Sel::Goal(id));
        id
    }

    pub fn finish_groups(&self) -> Vec<Vec<u32>> {
        let fins: Vec<&gearbox_search::gate::Gate> =
            self.gates.iter().map(|g| &g.gate).filter(|g| g.kind == 1).collect();
        doc::touching(&fins)
    }

    pub fn gate_goal(&self, w: u32) -> Option<doc::GateGoal> {
        let g = self.gates.iter().find(|g| g.gate.waypoint == w)?;
        let also: Vec<u32> = if g.gate.kind == 1 {
            self.finish_groups()
                .into_iter()
                .find(|f| f.contains(&w))
                .unwrap_or_default()
                .into_iter()
                .filter(|x| *x != w)
                .collect()
        } else {
            Vec::new()
        };
        let boxes = std::iter::once(&g.gate)
            .chain(self.gates.iter().map(|g| &g.gate).filter(|g| also.contains(&g.waypoint)))
            .flat_map(|g| g.boxes.iter().cloned())
            .collect();
        Some(doc::GateGoal { waypoint: w, kind: g.gate.kind, boxes, ordinal: None, also, parts: Vec::new() })
    }

    pub(super) fn merge_finish_goals(&mut self) {
        let mut renamed: Vec<(Id, Id)> = Vec::new();
        let mut doc = self.doc.clone();
        for group in self.finish_groups() {
            let ids: Vec<Id> = doc
                .goals
                .iter()
                .filter(|g| matches!(&g.kind, GoalKind::Gate(x) if group.iter().any(|w| x.has(*w))))
                .map(|g| g.id)
                .collect();
            let Some(&keep) = ids.first() else { continue };
            let GoalKind::Gate(x) = &doc.goal(keep).expect("listed goal").kind else { continue };
            let Some(full) = self.gate_goal(x.waypoint) else { continue };
            let ordinal = x.ordinal;
            doc.goals.retain(|g| g.id == keep || !ids.contains(&g.id));
            if let Some(g) = doc.goals.iter_mut().find(|g| g.id == keep) {
                g.kind = GoalKind::Gate(doc::GateGoal { ordinal, ..full });
            }
            renamed.extend(ids[1..].iter().map(|id| (*id, keep)));
        }
        if doc == self.doc {
            return;
        }
        self.edit("one goal per finish", None, |d| *d = doc);
        let s = &mut self.spec;
        for (from, to) in renamed {
            for list in [&mut s.goals, &mut s.by_speed, &mut s.both] {
                for id in list.iter_mut().filter(|id| **id == from) {
                    *id = to;
                }
                let mut seen = Vec::new();
                list.retain(|id| {
                    !seen.contains(id) && {
                        seen.push(*id);
                        true
                    }
                });
            }
        }
    }

    pub fn gate_name(&self, waypoint: u32) -> String {
        if let Some(n) = self.gate_names.get(&waypoint) {
            return n.clone();
        }
        let Some(g) = self.gates.iter().find(|g| g.gate.waypoint == waypoint) else {
            return format!("Gate {waypoint}");
        };
        if g.gate.kind == 1 {
            let fins = self.finish_groups();
            if fins.len() > 1 {
                let i = fins.iter().position(|f| f.contains(&waypoint)).unwrap_or(0);
                return format!("Finish {}", i + 1);
            }
            return "Finish".into();
        }
        let mut cps: Vec<(u32, u32)> = self
            .gates
            .iter()
            .filter(|g| g.gate.kind != 1)
            .map(|g| (g.order.unwrap_or(u32::MAX), g.gate.waypoint))
            .collect();
        cps.sort();
        let ordered = cps.iter().all(|c| c.0 != u32::MAX);
        match cps.iter().position(|c| c.1 == waypoint) {
            Some(i) if ordered => format!("CP{}", i + 1),
            _ => format!("CP w{waypoint}"),
        }
    }

    pub(super) fn name_gates(&mut self) {
        if self.gate_names_final
            || self.gates.is_empty()
            || !self.sim.done()
            || self.gate_names_gen == Some(self.frames_gen)
        {
            return;
        }
        self.gate_names_gen = Some(self.frames_gen);
        let mut first: HashMap<u32, u32> = HashMap::new();
        for f in self.sim.frames.iter() {
            if let Some((w, t)) = f.last_crossing {
                first.entry(w).or_insert(t);
            }
        }
        let mut names = HashMap::new();
        let mut cps: Vec<(bool, u32, u32, u32)> = self
            .gates
            .iter()
            .filter(|g| g.gate.kind != 1)
            .map(|g| {
                (
                    !first.contains_key(&g.gate.waypoint),
                    first.get(&g.gate.waypoint).copied().unwrap_or(0),
                    g.order.unwrap_or(u32::MAX),
                    g.gate.waypoint,
                )
            })
            .collect();
        cps.sort();
        for (i, g) in cps.into_iter().enumerate() {
            names.insert(g.3, format!("CP{}", i + 1));
        }
        let mut fins: Vec<((bool, u32, u32), Vec<u32>)> = self
            .finish_groups()
            .into_iter()
            .map(|f| {
                (
                    f.iter()
                        .map(|w| (!first.contains_key(w), first.get(w).copied().unwrap_or(0), *w))
                        .min()
                        .unwrap_or((true, 0, 0)),
                    f,
                )
            })
            .collect();
        fins.sort();
        let n = fins.len();
        for (i, (_, f)) in fins.into_iter().enumerate() {
            for w in f {
                names.insert(w, if n == 1 { "Finish".to_string() } else { format!("Finish {}", i + 1) });
            }
        }
        let old = std::mem::replace(&mut self.gate_names, names);
        for g in &mut self.doc.goals {
            if let GoalKind::Gate(x) = &g.kind {
                let was = old.get(&x.waypoint).cloned();
                if was.as_deref() == Some(g.name.as_str())
                    || (was.is_none() && (g.name.starts_with("CP") || g.name.starts_with("Finish")))
                {
                    g.name = self.gate_names.get(&x.waypoint).cloned().unwrap_or_else(|| g.name.clone());
                }
            }
        }
        self.gate_names_final = !first.is_empty();
    }

    /// Uses the take, then searches again once the run is simulated, with the next checkpoint it crosses
    /// after the last goal added to the goals.
    pub fn merge_selected(&mut self) {
        let mut picks: Vec<(Option<Id>, Vec<doc::GatePart>)> = Vec::new();
        for s in self.selected() {
            let goal = match s {
                Sel::Goal(id) => Some(id),
                Sel::Gate(w) => self
                    .doc
                    .goals
                    .iter()
                    .find(|g| matches!(&g.kind, GoalKind::Gate(x) if x.has(w)))
                    .map(|g| g.id),
                _ => None,
            };
            if goal.is_some() && picks.iter().any(|p| p.0 == goal) {
                continue;
            }
            let parts = match (goal.and_then(|id| self.doc.goal(id)), s) {
                (Some(g), _) => match &g.kind {
                    GoalKind::Gate(x) => x.split(&g.name),
                    _ => return self.error("goals", format!("{} is not a gate: only gates merge", g.name)),
                },
                (None, Sel::Gate(w)) => match self.gate_goal(w) {
                    Some(x) => vec![doc::GatePart { name: self.gate_name(w), gate: x }],
                    None => continue,
                },
                _ => continue,
            };
            picks.push((goal, parts));
        }
        if picks.len() < 2 {
            return self.error(
                "goals",
                "select two or more gates or gate goals to merge (\u{2318}/\u{21e7}-click in the outliner)",
            );
        }
        let parts: Vec<doc::GatePart> = picks.iter().flat_map(|p| p.1.iter().cloned()).collect();
        if parts.iter().any(|p| p.gate.kind != parts[0].gate.kind) {
            return self.error(
                "goals",
                "only gates of one kind merge: finishes with finishes, checkpoints with checkpoints",
            );
        }
        let name = doc::parts_name(&parts);
        let merged = doc::GateGoal::of_parts(parts);
        let goals: Vec<Id> = picks.iter().filter_map(|p| p.0).collect();
        let keep = match goals.first() {
            Some(&id) => {
                self.edit("merge gates", None, |d| {
                    if let Some(g) = d.goals.iter_mut().find(|g| g.id == id) {
                        (g.kind, g.name) = (GoalKind::Gate(merged), name.clone());
                    }
                    d.goals.retain(|g| g.id == id || !goals.contains(&g.id));
                });
                id
            }
            None => {
                let id = self.add_goal(GoalKind::Gate(merged));
                self.edit("name merged goal", None, |d| {
                    if let Some(g) = d.goal_mut(id) {
                        g.name = name.clone();
                    }
                });
                id
            }
        };
        let spec = &mut self.spec.goals;
        let mut placed = spec.contains(&keep);
        spec.retain_mut(|g| {
            if *g != keep && goals.contains(g) {
                if placed {
                    return false;
                }
                (*g, placed) = (keep, true);
            }
            true
        });
        self.select(Sel::Goal(keep));
        self.info("goals", format!("merged into {name}"));
    }

    pub fn unmerge(&mut self, id: Id) {
        let Some(GoalKind::Gate(g)) = self.doc.goal(id).map(|g| g.kind.clone()) else { return };
        if g.parts.len() < 2 {
            return;
        }
        let mut ids = Vec::new();
        self.edit("unmerge", None, |d| {
            let Some(i) = d.goals.iter().position(|x| x.id == id) else { return };
            let base = d.goals[i].clone();
            for (j, p) in g.parts.iter().enumerate() {
                let goal = doc::Goal {
                    id: if j == 0 { id } else { d.id() },
                    name: p.name.clone(),
                    kind: GoalKind::Gate(p.gate.clone()),
                    ..base.clone()
                };
                ids.push(goal.id);
                if j == 0 {
                    d.goals[i] = goal;
                } else {
                    d.goals.insert(i + j, goal);
                }
            }
        });
        if let Some(i) = self.spec.goals.iter().position(|g| *g == id) {
            self.spec.goals.splice(i..=i, ids.iter().copied());
        }
        self.info("goals", format!("unmerged into {} goals", ids.len()));
    }

    pub fn take_out(&mut self, id: Id, j: usize) {
        let Some(GoalKind::Gate(g)) = self.doc.goal(id).map(|g| g.kind.clone()) else { return };
        if g.parts.len() <= 2 {
            return self.unmerge(id);
        }
        let mut rest = g.parts.clone();
        let out = rest.remove(j);
        let name = doc::parts_name(&rest);
        self.edit("take out of merged goal", None, |d| {
            let Some(i) = d.goals.iter().position(|x| x.id == id) else { return };
            let base = d.goals[i].clone();
            let new = doc::Goal {
                id: d.id(),
                name: out.name.clone(),
                kind: GoalKind::Gate(out.gate.clone()),
                ..base.clone()
            };
            (d.goals[i].kind, d.goals[i].name) =
                (GoalKind::Gate(doc::GateGoal::of_parts(rest.clone())), name.clone());
            d.goals.insert(i + 1, new);
        });
        self.info("goals", format!("took {} out", out.name));
    }
}
