use crate::gameplay;

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Car {
    Sport,
    Snow,
    Rally,
    Desert,
}

impl Car {
    pub const ALL: [Car; 4] = [Car::Sport, Car::Snow, Car::Rally, Car::Desert];

    pub fn name(self) -> &'static str {
        match self {
            Car::Sport => "CarSport",
            Car::Snow => "CarSnow",
            Car::Rally => "CarRally",
            Car::Desert => "CarDesert",
        }
    }

    pub fn from_name(name: &str) -> Option<Car> {
        Car::ALL.into_iter().find(|c| c.name().eq_ignore_ascii_case(name))
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub enum ModelChoice {
    #[default]
    Start,
    Snow,
    Rally,
    Desert,
}

impl ModelChoice {
    pub const ALL: [Self; 4] = [Self::Start, Self::Snow, Self::Rally, Self::Desert];

    pub fn car(self, initial: Car) -> Car {
        match self {
            Self::Start => initial,
            Self::Snow => Car::Snow,
            Self::Rally => Car::Rally,
            Self::Desert => Car::Desert,
        }
    }

    pub fn effect(self) -> u8 {
        gameplay::VEHICLE_TRANSFORM_RESET + self as u8
    }

    pub fn from_effect(effect: u8) -> Option<Self> {
        let index = effect.checked_sub(gameplay::VEHICLE_TRANSFORM_RESET)?;
        Self::ALL.get(index as usize).copied()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reset_selects_the_starting_model_even_on_non_sport_maps() {
        for car in Car::ALL {
            assert_eq!(Car::from_name(car.name()), Some(car));
            assert_eq!(ModelChoice::Start.car(car), car);
        }
        let effects = [
            gameplay::VEHICLE_TRANSFORM_RESET,
            gameplay::VEHICLE_TRANSFORM_CAR_SNOW,
            gameplay::VEHICLE_TRANSFORM_CAR_RALLY,
            gameplay::VEHICLE_TRANSFORM_CAR_DESERT,
        ];
        for (choice, effect) in ModelChoice::ALL.into_iter().zip(effects) {
            assert_eq!(choice.effect(), effect);
            assert_eq!(ModelChoice::from_effect(effect), Some(choice));
        }
        assert_eq!(ModelChoice::from_effect(19), None);
        assert_eq!(ModelChoice::from_effect(24), None);
    }
}
