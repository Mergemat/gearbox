use gearbox_engine::{
    collision::ItemEvents,
    static_world::{Entity, LAYER_GATE, LAYER_STATIC, LAYER_TRIGGER},
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Solid,
    Gate,
    Waypoint(Option<u32>),
    DecorationWaypoint,
}

impl Kind {
    pub fn attributes(self, next_gate: &mut u32) -> (Entity, u8, ItemEvents) {
        match self {
            Self::Solid => (Entity::None, LAYER_STATIC, ItemEvents::NONE),
            Self::Gate => {
                let gate = *next_gate;
                *next_gate += 1;
                (Entity::Gate(gate), LAYER_GATE, ItemEvents::NONE)
            }
            Self::Waypoint(id) => (Entity::Waypoint(id), LAYER_TRIGGER, ItemEvents::CONTACT_TIME),
            Self::DecorationWaypoint => (Entity::Waypoint(None), LAYER_TRIGGER, ItemEvents::NONE),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ItemSpec {
    pub kind: Kind,
    pub shape: u32,
    pub transform: gearbox_engine::Iso,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_gates_consume_gate_ids_and_only_course_waypoints_request_contact_times() {
        let mut next = 0;
        assert_eq!(Kind::Gate.attributes(&mut next), (Entity::Gate(0), LAYER_GATE, ItemEvents::NONE));
        assert_eq!(
            Kind::Waypoint(Some(4)).attributes(&mut next),
            (Entity::Waypoint(Some(4)), LAYER_TRIGGER, ItemEvents::CONTACT_TIME)
        );
        assert_eq!(
            Kind::DecorationWaypoint.attributes(&mut next),
            (Entity::Waypoint(None), LAYER_TRIGGER, ItemEvents::NONE)
        );
        assert_eq!(Kind::Gate.attributes(&mut next), (Entity::Gate(1), LAYER_GATE, ItemEvents::NONE));
    }
}
