pub mod catalog;
pub use catalog::{Catalog, Geometry};

use crate::statics::place::{self, Iso};

#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct BlockKey {
    pub name: String,
    pub variant: u8,
    pub sub_variant: u8,
    pub flags: u32,
    pub has_waypoint: bool,
}

impl BlockKey {
    pub(super) fn catalog_key(&self) -> (String, bool, u8) {
        (self.name.to_ascii_lowercase(), self.ground(), self.index())
    }

    fn ground(&self) -> bool {
        self.flags & 0x1000 != 0
    }

    fn index(&self) -> u8 {
        gearbox_gbx::map::block_variant(self.flags)
    }

    pub(crate) fn resolve<'a>(
        &self,
        block: &'a gearbox_packs::catalog::Block,
    ) -> Result<(&'a gearbox_packs::catalog::Variant, Option<&'a str>), String> {
        let variant = block
            .variants
            .iter()
            .find(|v| v.ground == self.ground() && v.index == usize::from(self.index()))
            .ok_or_else(|| format!("missing variant {} (ground: {})", self.index(), self.ground()))?;
        let prefab = self.mobil(&variant.mobils).and_then(|mobil| mobil.prefab.as_deref());
        Ok((variant, prefab))
    }

    fn mobil<'a, T>(&self, mobils: &'a [Vec<T>]) -> Option<&'a T> {
        let group = mobils.get(self.variant as usize)?;
        group.get(self.sub_variant as usize).or_else(|| group.first())
    }

    pub fn of(block: &gearbox_gbx::map::Block) -> Self {
        Self {
            name: block.name.clone(),
            variant: block.variant,
            sub_variant: block.sub_variant,
            flags: block.flags & 0x3fe0_1000,
            has_waypoint: block.waypoint.is_some(),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PartLocation {
    Local(Iso),
    Block,
    World(Iso),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Part {
    pub shape: u32,
    pub location: PartLocation,
    pub kind: super::items::Kind,
}

#[derive(Clone, Debug)]
pub struct BlockModel {
    pub geometry: Geometry,
    pub parts: Vec<Part>,
}

pub fn block_location_with(block: &gearbox_gbx::map::Block, geometry: &Geometry) -> ([f32; 9], [f32; 3]) {
    if let Some((pos, ang)) = block.free {
        return place::free_location_variant(pos, ang, geometry.offset);
    }
    place::grid_location_in(
        geometry.cell,
        None,
        block.coord,
        block.dir as u32,
        geometry.size,
        geometry.offset,
    )
}

pub fn block_iso_with(block: &gearbox_gbx::map::Block, geometry: &Geometry) -> Iso {
    if let Some((pos, ang)) = block.free {
        return place::free_iso_variant(pos, ang, geometry.offset);
    }
    place::grid_iso_in(geometry.cell, None, block.coord, block.dir as u32, geometry.size, geometry.offset)
}
