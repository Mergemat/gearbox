macro_rules! copy_fields {
    ($to:expr, $from:expr, [$($field:ident),* $(,)?]) => {
        $($to.$field = $from.$field;)*
    };
}

pub mod curve;
pub mod gameplay;
pub mod ids;
pub mod math;
pub mod numeric;
pub mod surface;

pub mod arena;
pub mod arrays;
pub mod collision;
pub mod consumer;
pub mod dyna;
pub mod ghost;
pub mod race;
mod replay;
pub mod respawn;
pub mod session;
pub mod shape;
pub mod tick;
pub mod tree;
pub mod vehicle;
pub mod water;
pub mod world;

pub use curve::{Curve, Key};
pub use ids::*;
pub use math::{Aabb, Iso, Mat3, Quat, Vec3};
pub use replay::ReplayCache;
pub use session::{Controls, Savestate, Session};
pub use world::{State, World};

pub mod static_world;
pub mod world_water;
