use crate::{
    bodies::{self, Built},
    car::{self, Car, CarAssets, VehicleStart},
    gameplay::{self, Gameplay},
    statics::MapAssets,
};
use anyhow::{Context, Result};
use gearbox_engine::{
    Iso, State, World, arena,
    dyna::Dyna,
    ghost::{Playback, PlaybackTarget},
    race::RaceRules,
    session::{Clock, Session, SessionConfig, VehicleAssets, VehicleModel},
    static_world::{Shape, StaticWorld},
    vehicle::{ModelChoice, Vehicle, spawn, vis},
    world_water::Water,
};
use gearbox_packs::packs::PackSet;
use std::sync::Arc;

const RECENT_EVENT_DURATION_MS: u32 = 100;
const DEFAULT_INPUT_START_MS: i32 = -1500;
const VEHICLE_CLASS: u32 = 0x0a02_0000;

#[derive(Clone, Copy, Debug)]
pub struct OpenOptions {
    pub t0: i32,
    pub seed: Option<u32>,
    pub car: Option<Car>,
}
impl Default for OpenOptions {
    fn default() -> Self {
        Self { t0: DEFAULT_INPUT_START_MS, seed: None, car: None }
    }
}

pub fn open(map: &gearbox_gbx::Map, packs: &PackSet, options: OpenOptions) -> Result<Session> {
    Prepared::new(map, packs)?.open(options)
}

pub struct Prepared<'a> {
    map: &'a gearbox_gbx::Map,
    packs: &'a PackSet,
    layout: gameplay::Layout,
    water: Water,
    bodies: bodies::Built,
}

impl<'a> Prepared<'a> {
    pub fn new(map: &'a gearbox_gbx::Map, packs: &'a PackSet) -> Result<Self> {
        Self::new_for_target(map, packs, PlaybackTarget::Client)
    }

    /// Prepare the target's obstacle bodies even for recordings without author clones.
    /// Open the result with `open_with_clone_target` and the same target, or with `None` to leave out the clones.
    /// `open` always plays clones as the client, so it only suits `PlaybackTarget::Client`.
    pub fn new_for_target(
        map: &'a gearbox_gbx::Map,
        packs: &'a PackSet,
        target: PlaybackTarget,
    ) -> Result<Self> {
        let assets = MapAssets::from_packs(packs, &gearbox_packs::catalog::PAKS, map)?;
        Ok(Self {
            map,
            packs,
            layout: gameplay::layout(map, &assets)?,
            water: crate::water::build(map, &assets)?,
            bodies: bodies::build_for(map, &assets, target)?,
        })
    }

    /// What `new_for_target` derived from the map, packs and target, as bytes and the static shapes apart from them
    /// (maps share most shapes, so a cache stores each once); `decode` restores it for the same map, packs, target
    /// and code.
    pub fn encode(&self) -> (Vec<u8>, &[Shape]) {
        let Built { statics, selection, gates, animations, instances } = &self.bodies;
        let StaticWorld { items, surfaces, shapes: _, tree, material14_alias } = statics;
        let rest = (
            &self.layout,
            &self.water,
            items,
            surfaces,
            tree,
            material14_alias,
            selection,
            gates,
            animations,
            instances,
        );
        (postcard::to_stdvec(&rest).expect("a prepared map serializes"), &statics.shapes)
    }

    /// Restore what `encode` returned. The bytes don't record their target and `decode` can't check it, so a cache
    /// must include the target in its key and open the result as `new_for_target` describes.
    pub fn decode(
        map: &'a gearbox_gbx::Map,
        packs: &'a PackSet,
        bytes: &[u8],
        shapes: Vec<Shape>,
    ) -> Result<Self> {
        let (layout, water, items, surfaces, tree, material14_alias, selection, gates, animations, instances) =
            postcard::from_bytes(bytes)?;
        let statics = StaticWorld { items, surfaces, shapes, tree, material14_alias };
        let bodies = Built { statics, selection, gates, animations, instances };
        Ok(Self { map, packs, layout, water, bodies })
    }

    pub fn open(&self, options: OpenOptions) -> Result<Session> {
        self.open_with_clone_target(options, Some(PlaybackTarget::Client))
    }

    /// Pass the target this was prepared for: it sets clone playback only, not the obstacle bodies.
    /// Pass `None` to skip decoding author tracks for a run without clone interactions.
    pub fn open_with_clone_target(
        &self,
        options: OpenOptions,
        target: Option<PlaybackTarget>,
    ) -> Result<Session> {
        let clock = Clock::new(options.t0).map_err(anyhow::Error::msg)?;
        let gameplay = self.layout.gameplay(self.map, clock.start, clock.now);
        let mut world = World { water: self.water.clone(), ..World::default() };
        let mut state = State::default();
        let mut dyna = bodies::manager(clock.start);
        self.bodies.clone().register(&mut world, &mut state, &mut dyna)?;
        let car = load_car(self.map, self.packs, options.car, &mut world, &mut state)?;
        let (vehicle, effects, assets) =
            spawn_car(&car, &gameplay, clock.now, &mut world, &mut state, &mut dyna)?;
        let models = load_models(self.packs, car, assets, &mut world, &mut state)?;
        state.scene.push(gameplay.scene);
        let ghosts = crate::ghost::build_for(self.map, target)?;
        let config = session_config(models, &gameplay.settings, gameplay.initial_pose, ghosts);
        Ok(Session {
            world: Arc::new(world),
            state,
            vehicle,
            dyna,
            race: gameplay.race,
            rng: 1,
            config: Arc::new(config),
            effects,
            clock,
            seed: options.seed,
            input: Default::default(),
            applied: Default::default(),
            respawns: None,
        })
    }
}

fn load_car(
    map: &gearbox_gbx::Map,
    packs: &PackSet,
    override_car: Option<Car>,
    world: &mut World,
    state: &mut State,
) -> Result<CarAssets> {
    let car = match override_car {
        Some(car) => car,
        None => {
            let name = map.player_model.as_deref().unwrap_or(Car::Sport.name());
            Car::from_name(name).with_context(|| format!("unsupported session car {name}"))?
        }
    };
    CarAssets::load(packs, car, world, state)
}

fn spawn_car(
    car: &CarAssets,
    gameplay: &Gameplay,
    now: u32,
    world: &mut World,
    state: &mut State,
    dyna: &mut Dyna,
) -> Result<(Vehicle, spawn::EffectRing, VehicleAssets)> {
    let assets = vehicle_assets(car);
    let mut visuals = vis::Refresh {
        config: vis::Config {
            tuning: &assets.tuning,
            geometry: &assets.geometry,
            tick: now,
            recent_event_duration: RECENT_EVENT_DURATION_MS,
        },
    };
    let start = VehicleStart {
        pose: gameplay
            .race
            .rules
            .waypoints
            .get(gameplay.spawn as usize)
            .context("unknown spawn waypoint")?
            .pose,
        entity: 0,
        class: VEHICLE_CLASS,
        collision_manager: 0,
    };
    let (vehicle, effects) = car::spawn_vehicle(car, start, world, state, dyna, &mut visuals)?;
    Ok((vehicle, effects, assets))
}

fn vehicle_assets(car: &CarAssets) -> VehicleAssets {
    VehicleAssets {
        tuning: car.tuning().clone(),
        geometry: car.geometry.clone(),
        fluid: car.fluid.clone(),
        impacts: car.impacts(),
        post: car.post_model(),
    }
}

fn load_models(
    packs: &PackSet,
    initial: CarAssets,
    assets: VehicleAssets,
    world: &mut World,
    state: &mut State,
) -> Result<[Option<VehicleModel>; 4]> {
    let mut needed = [false; ModelChoice::ALL.len()];
    let mut mark = |effect| {
        if let Some(choice) = ModelChoice::from_effect(effect) {
            needed[choice as usize] = true;
        }
    };
    for gate in &world.gate_record {
        mark(gate.effect);
    }
    for shape in &world.statics.shapes {
        match &shape.geometry {
            gearbox_engine::static_world::Geometry::Mesh(mesh) => {
                for triangle in &mesh.triangles {
                    mark(triangle.gameplay);
                }
            }
            gearbox_engine::static_world::Geometry::Convex(convex) => mark((convex.material >> 8) as u8),
            gearbox_engine::static_world::Geometry::Compound(_) => {}
        }
    }

    let start = initial.car;
    let mut models = std::array::from_fn(|_| None);
    models[ModelChoice::Start as usize] = Some(vehicle_model(initial, assets, state)?);
    for choice in ModelChoice::ALL {
        if choice != ModelChoice::Start && needed[choice as usize] {
            let loaded = CarAssets::load(packs, choice.car(start), world, state)?;
            let assets = vehicle_assets(&loaded);
            models[choice as usize] = Some(vehicle_model(loaded, assets, state)?);
        }
    }
    Ok(models)
}

fn vehicle_model(car: CarAssets, assets: VehicleAssets, state: &State) -> Result<VehicleModel> {
    let collision = car.collision_template(state)?;
    Ok(VehicleModel { car: car.car, assets, spawn: car.spawn, body: car.body, collision })
}

fn session_config(
    models: [Option<VehicleModel>; 4],
    rules: &RaceRules,
    initial_pose: Iso,
    ghosts: Playback,
) -> SessionConfig {
    SessionConfig {
        models,
        manager: 0,
        scene: 0,
        recent_event_duration: RECENT_EVENT_DURATION_MS,
        rules_start: rules.start,
        options: arena::ArenaOptions(rules.flags),
        grid: Default::default(),
        initial_pose,
        ghosts,
    }
}

pub fn open_file(map: &std::path::Path, packs: &std::path::Path, options: OpenOptions) -> Result<Session> {
    let map = gearbox_gbx::Map::parse(&std::fs::read(map)?)?;
    let packs = PackSet::open(packs)?;
    open(&map, &packs, options)
}
