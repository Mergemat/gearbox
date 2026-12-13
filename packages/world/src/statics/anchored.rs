use gearbox_packs::assets::Role;

use crate::statics::items::{ItemSpec, Kind};
use crate::statics::packs::PackSource;
use crate::statics::place::{self, Iso};

pub use super::spawn::item_location;

pub fn item_iso(item: &gearbox_gbx::map::Item) -> Iso {
    let (r, p) = item_location(item);
    Iso { q: place::rotation_quat(r), p }
}

pub fn items(map: &gearbox_gbx::Map, src: &mut PackSource<'_>) -> Vec<Result<Vec<ItemSpec>, String>> {
    map.items
        .iter()
        .map(|item| {
            let iso = item_iso(item);
            let location = item_location(item);
            let parts = src.item_parts(item, iso, location)?;
            Ok(parts
                .into_iter()
                .map(|(role, shape, transform)| {
                    let kind = match role {
                        Role::SpecialTrigger => Kind::Gate,
                        Role::Waypoint(_) => Kind::Waypoint(None),
                        _ => Kind::Solid,
                    };
                    ItemSpec { kind, shape, transform }
                })
                .collect())
        })
        .collect()
}
