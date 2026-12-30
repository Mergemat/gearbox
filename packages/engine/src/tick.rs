use crate::{
    ShapeId, arena,
    collision::{DynaCollision, Geometry},
    dyna::Tick,
    race::{self, replay::InputState},
    session::{Controls, Session},
    shape::Shape,
    vehicle::{before, contacts::TriggerContact, post, step, vis},
};

pub const DT: f32 = 0.010000001;

impl Session {
    pub(crate) fn tick(
        &mut self,
        now: u32,
        controls: Controls,
        seed: Option<u32>,
        input: InputState,
        observe: impl FnMut(&step::StepCtx<'_>, f32, step::ForcePhase),
    ) {
        self.replay_inputs(input, seed);
        let scene = self.scene_update(now);
        self.arena_begin(now);
        self.apply_controls(now, controls);
        self.before_dyna(now);
        let triggers = self.physics(now, observe);
        self.after_dyna();
        self.post(now);
        let crossed = self.respawns.is_some().then(|| self.crossing_waypoints().len());
        self.race_contacts(now, &triggers);
        if let Some(crossed) = crossed {
            self.remember_for_respawn(now, crossed);
        }
        self.transform_car(now);
        self.state.scene.insert(self.config.scene, scene);
    }

    fn replay_inputs(&mut self, input: InputState, seed: Option<u32>) {
        if let Some(seed) = seed {
            for racer in &mut self.race.players {
                if racer.has_entity(self.vehicle.key) {
                    racer.player.replay_inputs(input, seed);
                }
            }
        }
    }

    fn scene_update(&mut self, now: u32) -> arena::Scene {
        let mut scene = self.state.scene.remove(self.config.scene);
        scene.update(now, &mut self.state, self.config.manager);
        scene
    }

    fn arena_begin(&mut self, now: u32) {
        self.vehicle.reset_step();
        let vehicles = std::slice::from_mut(&mut self.vehicle);
        arena::begin(&mut self.race, vehicles, self.config.options);
        arena::players_vehicles(&mut self.race, vehicles, now);
        arena::clear_vehicle_inputs(vehicles);
    }

    fn apply_controls(&mut self, now: u32, controls: Controls) {
        self.countdown(now);
        arena::car_phy_update(std::slice::from_mut(&mut self.vehicle), &self.config.grid);
        self.vehicle.controls.gas = controls.gas;
        self.vehicle.controls.brake = controls.brake;
        self.vehicle.controls.steer = controls.steer;
    }

    fn before_dyna(&mut self, now: u32) {
        let mut scratch = before::Scratch::default();
        let options = before::Options {
            fast: false,
            recent_event_duration: self.config.recent_event_duration,
            zone_source: false,
            pending: 0,
            registration: None,
        };
        before::before_dyna(&mut self.step_context(now), &mut scratch, options);
        let vehicles = std::slice::from_mut(&mut self.vehicle);
        for racer in &self.race.players {
            arena::mute_seats(racer, vehicles);
        }
    }

    fn step_context(&mut self, now: u32) -> step::StepCtx<'_> {
        let model = self.config.model(self.vehicle.model_choice);
        step::StepCtx {
            world: &self.world,
            state: &mut self.state,
            manager: self.config.manager,
            dyna: &mut self.dyna,
            vehicle: &mut self.vehicle,
            assets: model.view(),
            tick: now,
            dt: DT,
            ghost_contacts: &[],
            events: None,
        }
    }

    fn physics(
        &mut self,
        now: u32,
        observe: impl FnMut(&step::StepCtx<'_>, f32, step::ForcePhase),
    ) -> Vec<TriggerContact> {
        self.continuous();
        let active = step::prepare_substeps(&mut self.vehicle, &self.dyna);
        if !active || !step::collision_enabled(&self.vehicle, now) || !self.reuse_vehicle_entries() {
            self.rebuild_entries();
        }
        let mut triggers = Vec::new();
        let mut last_sample = None;
        if active {
            let contacts = self.config.ghosts.contacts(self.clock.race_ms as f32 * 0.001);
            let mut context = self.step_context(now);
            context.ghost_contacts = &contacts;
            step::for_each_substep(&mut context, observe, |mut frame, work| {
                last_sample = Some(frame.time_ns);
                triggers.append(&mut frame.output.triggers);
                work.vehicle_records = frame.contacts.recycle();
                frame.output.pushes.clear();
                work.pushes = frame.output.pushes;
            });
        }
        self.dyna_step(now, last_sample);
        triggers
    }

    fn dyna_step(&mut self, now: u32, last_sample: Option<i64>) {
        let tick = Tick { ms: now, dt: DT };
        let current = last_sample == Some(now as i64 * 1_000_000)
            && self.dyna.constraints.iter().all(|row| {
                row.body.0 != self.vehicle.body
                    && self.dyna.body(row.body).item.is_none_or(|item| {
                        Some(item) != self.vehicle.item
                            && matches!(self.state.dynamic_item[item.index()].shape, ShapeId::Shared(_))
                    })
            });
        let mut collision =
            DynaCollision { world: &self.world, state: &mut self.state, manager: self.config.manager };
        if current {
            self.dyna.finish_step(tick, &mut collision);
        } else {
            self.dyna.step(tick, &mut collision);
        }
    }

    fn after_dyna(&mut self) {
        crate::vehicle::maintenance::process_contact_points(0, 0, 0);
        self.continuous();
        arena::consume_surface_effects(&self.race, std::slice::from_mut(&mut self.vehicle));
    }

    fn post(&mut self, now: u32) {
        let model = self.config.model(self.vehicle.model_choice);
        let mut context = post::Context {
            tuning: &model.assets.tuning,
            geometry: &model.assets.geometry,
            model: Some(&model.assets.post),
            dyna: &self.dyna,
            water: crate::water::WaterManager::new(&self.world.water),
            tick: now,
            dt: DT,
            rng: &mut self.rng,
            parts_count: 0,
            events: None,
        };
        post::post(&mut self.vehicle, &mut context, self.config.recent_event_duration, false);
    }

    fn countdown(&mut self, now: u32) {
        let rules_start = self.config.rules_start;
        self.with_spawner(now, |spawner, vehicle, racers| {
            for racer in racers {
                race::countdown::update(racer, vehicle, rules_start, now, spawner);
            }
        });
    }

    /// Initialize motion on a detached start for physics training. The placement
    /// uses the usual wheel, compound collider and suspension reset. Both
    /// velocities are in world axes. No race command or clock tick is consumed.
    pub fn place_for_training(
        &mut self,
        pose: crate::Iso,
        velocity: crate::Vec3,
        spin: crate::Vec3,
    ) -> Result<(), &'static str> {
        if self.race_ms() != 0 || self.try_body().is_none() {
            return Err("training placement needs an active car at race time zero");
        }
        let reset = crate::vehicle::spawn::Reset::FULL;
        self.respawn_at_pose(self.clock.now, pose, reset);
        let handle = crate::dyna::BodyHandle(self.vehicle.body);
        let body = self.dyna.body_mut(handle);
        body.state.vel = velocity;
        body.state.ang_vel = spin;
        self.vehicle.vel = velocity;
        self.vehicle.ang_vel = spin;
        Ok(())
    }

    pub(crate) fn respawn_at_pose(
        &mut self,
        now: u32,
        pose: crate::Iso,
        reset: crate::vehicle::spawn::Reset,
    ) {
        self.with_spawner(now, |spawner, vehicle, _| spawner.respawn_with(vehicle, pose, reset));
    }

    fn with_spawner<R>(
        &mut self,
        now: u32,
        f: impl FnOnce(&mut step::Countdown<'_>, &mut crate::vehicle::Vehicle, &mut [race::Racer]) -> R,
    ) -> R {
        let model = self.config.model(self.vehicle.model_choice);
        let mut visuals = vis::Refresh {
            config: vis::Config {
                tuning: &model.assets.tuning,
                geometry: &model.assets.geometry,
                tick: now,
                recent_event_duration: self.config.recent_event_duration,
            },
        };
        let mut spawner = step::Countdown {
            world: &self.world,
            state: &mut self.state,
            dyna: &mut self.dyna,
            assets: &model.spawn,
            visuals: &mut visuals,
            effects: &mut self.effects,
            initial_pose: self.config.initial_pose,
            parent_pose: None,
            waypoints: &self.race.rules.waypoints,
        };
        f(&mut spawner, &mut self.vehicle, &mut self.race.players)
    }

    fn continuous(&mut self) {
        self.state.collision_world[self.config.manager].update_continuous(&mut self.state.dynamic_item);
    }

    fn reuse_vehicle_entries(&self) -> bool {
        let Some(id) = self.vehicle.item else { return false };
        let manager = &self.state.collision_world[self.config.manager];
        let entries = &self.state.shape_entry;
        let Some((&last, moving)) = manager.discrete_items.split_last() else { return false };
        if last != id || manager.shape_entries != (0..entries.len() as u32) {
            return false;
        }
        let item = &self.state.dynamic_item[id.index()];
        if item.layer == 0
            || item.entry_start as usize != moving.len()
            || moving.len() + item.entry_count as usize != entries.len()
        {
            return false;
        }
        let geometry = Geometry::new(&self.world, &self.state);
        if !moving.is_empty() {
            if moving.len() != self.dyna.constraints.len() {
                return false;
            }
            for (i, (&other, row)) in moving.iter().zip(&self.dyna.constraints).enumerate() {
                let moving_item = &self.state.dynamic_item[other.index()];
                let entry = &entries[i];
                if self.dyna.body(row.body).item != Some(other)
                    || moving_item.layer == 0
                    || moving_item.entry_start as usize != i
                    || moving_item.entry_count != 1
                    || entry.item != Some(other.into())
                    || entry.shape != moving_item.shape
                    || entry.tag != crate::static_world::NO_CHILD_TAG
                    || !matches!(geometry.shape(entry.shape), Shape::Mesh(_) | Shape::Convex(_))
                {
                    return false;
                }
            }
        }
        let entries = &entries[moving.len()..];
        let Shape::CompoundInstance(instance) = geometry.shape(item.shape) else {
            return false;
        };
        let Shape::Compound(base) = geometry.shape(instance.base) else { return false };
        entries.len() == instance.tags.len()
            && entries.iter().enumerate().all(|(i, e)| {
                matches!(e.shape, ShapeId::Ellipsoid(_) | ShapeId::Sphere(_))
                    && e.shape == base.children[i]
                    && e.tag == instance.tags[i]
                    && e.item == Some(id.into())
            })
    }

    fn rebuild_entries(&mut self) {
        let mut entries = std::mem::take(&mut self.state.shape_entry);
        entries.clear();
        for &id in &self.state.collision_world[self.config.manager].discrete_items {
            let geometry = Geometry::new(&self.world, &self.state);
            if let Some((start, count)) = geometry.add_item_entries(id, &mut entries) {
                let item = &mut self.state.dynamic_item[id.index()];
                item.entry_start = start;
                item.entry_count = count;
            }
        }
        self.state.collision_world[self.config.manager].shape_entries = 0..entries.len() as u32;
        self.state.shape_entry = entries;
    }

    fn race_contacts(&mut self, now: u32, triggers: &[TriggerContact]) {
        let geometry = Geometry::new(&self.world, &self.state);
        let mut raw = Vec::new();
        for contact in triggers {
            if geometry.entry(contact.contact.source_entry()).tag != crate::static_world::NO_CHILD_TAG {
                continue;
            }
            let Some(item) = contact.item.static_item() else {
                continue;
            };
            raw.push(race::trigger::Contact {
                item: item.0,
                vehicle: crate::ids::VehicleId::new(0),
                time: contact.time,
            });
        }
        let mut contacts = race::Contacts::default();
        contacts.begin();
        contacts.flush(&raw);
        race::on_events(
            &mut self.race,
            &self.world.statics,
            std::slice::from_mut(&mut self.vehicle),
            now,
            &contacts.contacts,
        );
    }
}
