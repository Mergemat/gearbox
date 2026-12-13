use gearbox_engine::{Controls, Session};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Wheel {
    pub contact: bool,
    pub material: u8,
    pub spin: f32,
    pub steer: f32,
    pub position: [f32; 3],
    pub travel: f32,
}

#[derive(Clone, Copy, Debug)]
pub struct Frame {
    pub race_ms: i32,
    pub model: gearbox_packs::assets::Car,
    pub body: [f32; 22],
    pub wheels: [Wheel; 4],
    pub waypoints: u16,
    pub finish: Option<u32>,
    pub last_crossing: Option<(u32, u32)>,
    pub controls: Controls,
    /// Gameplay effects on the car (`gearbox_engine::vehicle::effects::ActiveEffects` bits).
    pub effects: u16,
}

impl Frame {
    pub fn read(runner: &Session, controls: Controls) -> Self {
        let body = gearbox_search::Body::from(runner.body()).0;
        let car = runner.vehicle();
        // Choice zero means the map's starting car, which need not be Stadium.
        let active = runner.config.model(car.model_choice);
        let car_id = active.car;
        let name = gearbox_world::car::Car::ALL[car_id as usize].pack_name();
        let model = gearbox_packs::assets::Car::from_name(name).expect("known session car");
        let wheels = std::array::from_fn(|i| {
            let w = &car.wheels[i];
            let position = car.wheel_poses[i].transform.pos;
            // The archived collision skeleton can differ from the live anchor (by
            // a full metre on Rally's rear left). Only suspension travel is shared.
            let travel = position.y - active.assets.geometry.wheels[i].anchor.y;
            Wheel {
                contact: w.contact != 0,
                material: w.material,
                spin: w.spin_angle,
                steer: w.steering_angle,
                position: position.to_array(),
                travel,
            }
        });
        let race = runner.race();
        let (waypoints, finish, last_ms) = race.map_or((0, None, None), |r| {
            (r.checkpoints.len() as u16, r.finish, r.checkpoints.last().copied())
        });
        let last_crossing = runner.crossing_waypoint(waypoints as usize).zip(last_ms);
        let effects = runner.effects().0;
        Self {
            race_ms: runner.race_ms(),
            model,
            body,
            wheels,
            waypoints,
            finish,
            last_crossing,
            controls,
            effects,
        }
    }

    pub fn position(&self) -> [f32; 3] {
        [self.body[9], self.body[10], self.body[11]]
    }

    /// Adjacent 10 ms samples may straddle a respawn or placed start state.
    pub fn continuous_with(&self, other: &Self) -> bool {
        let distance = glam::Vec3::from(self.position()).distance(other.position().into());
        distance <= 1.0 + 0.01 * (self.speed() + other.speed())
    }

    pub fn rotation(&self) -> [f32; 9] {
        self.body[..9].try_into().unwrap()
    }

    pub fn velocity(&self) -> [f32; 3] {
        [self.body[16], self.body[17], self.body[18]]
    }

    pub fn angular_velocity(&self) -> [f32; 3] {
        [self.body[19], self.body[20], self.body[21]]
    }

    pub fn speed(&self) -> f32 {
        let v = self.velocity();
        (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
    }

    pub fn speed_kmh(&self) -> f32 {
        self.speed() * 3.6
    }

    pub fn axis(&self, k: usize) -> [f32; 3] {
        let r = self.rotation();
        [r[k], r[3 + k], r[6 + k]]
    }

    pub fn yaw_pitch_roll(&self) -> [f32; 3] {
        let f = self.axis(2);
        let u = self.axis(1);
        let yaw = f[0].atan2(f[2]).to_degrees();
        let pitch = f[1].clamp(-1.0, 1.0).asin().to_degrees();
        let s = self.axis(0);
        let roll = (-s[1]).atan2(u[1]).to_degrees();
        [yaw, pitch, roll]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn starting_model_and_suspension_match_the_live_session() {
        let Ok(game) = gearbox_packs::install::Game::locate(None) else { return };
        let packs = game.open().unwrap();
        crate::camera::Cam1::load(&packs).unwrap();
        let map = gearbox_gbx::Map::parse(include_bytes!("../../../../tests/golden/maps/pf-364816.Map.Gbx"))
            .unwrap();
        let prepared = gearbox_world::Prepared::new(&map, &packs).unwrap();
        for car in gearbox_world::car::Car::ALL {
            let session =
                prepared.open(gearbox_world::OpenOptions { car: Some(car), ..Default::default() }).unwrap();
            let frame = Frame::read(&session, Controls::default());
            assert_eq!(frame.model.name(), car.pack_name());
            assert!(frame.wheels.iter().all(|w| w.travel.abs() < 0.5), "{car:?} {:?}", frame.wheels);
        }
    }

    #[test]
    fn author_run_switches_models_at_all_six_gates() {
        use gearbox_packs::assets::Car::{Desert, Rally, Snow, Sport};
        let Some(data) = std::env::var_os("GBX_TEST_DATA") else { return };
        let path = std::path::Path::new(&data).join("tmx/sample/340615.Map.Gbx");
        let (Ok(bytes), Ok(game)) = (std::fs::read(path), gearbox_packs::install::Game::locate(None)) else {
            return;
        };
        let map = gearbox_gbx::Map::parse(&bytes).unwrap();
        let record = gearbox_run::Record::from_ghost(map.author_ghost.as_ref().unwrap()).unwrap();
        let mut session = record.open(&map, &game.open().unwrap()).unwrap();
        let mut models = Vec::new();
        for tick in 0..record.run.controls.len() {
            record.step(&mut session, tick);
            let frame = Frame::read(&session, record.run.controls[tick]);
            if models.last() != Some(&frame.model) {
                models.push(frame.model);
            }
        }
        assert_eq!(models, [Sport, Rally, Sport, Snow, Sport, Desert, Sport]);
    }
}
