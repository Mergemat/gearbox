use super::PackSource;
use crate::statics::shapes;
use gearbox_engine::arrays::Triangle;
use gearbox_packs::{
    assets::{PlacedSurface, Role},
    material::MaterialIds,
    surface::{MeshTri, Surf},
};

#[derive(Hash, PartialEq, Eq)]
pub(super) struct ShapeKey {
    surface: usize,
    materials: Vec<Option<MaterialIds>>,
    scale: u32,
    preserve_ids: bool,
    mergeable: bool,
}

fn preserve_ids(role: Role) -> bool {
    matches!(role, Role::BlockSpecialTrigger | Role::BlockTrigger(_))
}

pub(super) fn gameplay_effect(placed: &PlacedSurface<'_>) -> Option<u8> {
    placed
        .materials
        .first()
        .and_then(|material| material.as_ref().map(|(_, ids)| ids.gameplay))
        .or_else(|| placed.surface.material_ids.first().map(|id| (id >> 8) as u8))
}

fn game_triangle(triangle: &MeshTri, placed: &PlacedSurface<'_>) -> Triangle {
    let [surface, gameplay] = if !preserve_ids(placed.role)
        && let Some(Some((_, ids))) = placed.materials.get(triangle.material as usize)
    {
        [ids.surface, ids.gameplay]
    } else {
        triangle.flags
    };
    Triangle { verts: triangle.v.map(|v| v as u32), surface, gameplay, tie_break: triangle.material as u16 }
}

impl PackSource<'_> {
    pub fn shape(&mut self, placed: &PlacedSurface<'_>) -> Result<u32, String> {
        self.shape_scaled(placed, 1.0)
    }

    pub(super) fn shape_scaled(&mut self, placed: &PlacedSurface<'_>, scale: f32) -> Result<u32, String> {
        let node = placed.surface.surf.as_ref().ok_or("surface without surf")?;
        let key = ShapeKey {
            surface: placed.id,
            materials: placed.materials.iter().map(|m| m.as_ref().map(|(_, ids)| *ids)).collect(),
            scale: scale.to_bits(),
            preserve_ids: preserve_ids(placed.role),
            mergeable: placed.mergeable,
        };
        if let Some(&shape) = self.shape_cache.get(&key) {
            return Ok(shape);
        }
        if scale != 1.0 && !matches!(node.surf, Surf::Mesh { .. }) {
            return Err("scaled tree collision other than mesh".into());
        }
        let shape = self.surf(node, placed, scale)?;
        if let Some(effect) = gameplay_effect(placed) {
            self.gameplay
                .insert(shape, crate::gameplay::gates::Properties { effect, mergeable: placed.mergeable });
        }
        self.shape_cache.insert(key, shape);
        Ok(shape)
    }

    fn surf(
        &mut self,
        node: &gearbox_packs::surface::SurfNode,
        placed: &PlacedSurface<'_>,
        scale: f32,
    ) -> Result<u32, String> {
        let dir = node.gameplay_main_dir.unwrap_or([0.0, 0.0, 1.0]);
        match &node.surf {
            Surf::Mesh { vertices, triangles, .. } => {
                let tris = triangles.iter().map(|t| game_triangle(t, placed)).collect();
                shapes::mesh_create(&mut self.shapes, vertices, tris, dir, scale)
            }
            Surf::Compound { surfs, locs, joints } => {
                if surfs.len() != locs.len() {
                    return Err("compound collision requires a location per child".into());
                }
                let children =
                    surfs.iter().map(|c| self.surf(c, placed, 1.0)).collect::<Result<Vec<_>, _>>()?;
                Ok(shapes::compound_create(&mut self.shapes, &children, locs, joints, dir))
            }
            Surf::ConvexPolyhedron { raw, material, .. } => {
                let slot = *material as u16 as usize;
                let ids = placed
                    .materials
                    .get(slot)
                    .and_then(|m| m.as_ref())
                    .map(|(_, ids)| u16::from_le_bytes([ids.surface, ids.gameplay]))
                    .or_else(|| placed.surface.material_ids.get(slot).copied())
                    .ok_or_else(|| format!("convex material slot {slot} absent"))?;
                shapes::convex_create(&mut self.shapes, raw, ids, dir)
            }
            _ => Err(format!("surf kind {} not built yet", node.kind)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use gearbox_packs::{assets::Loc, surface::Surface};

    #[test]
    fn block_triggers_keep_archived_flags_even_with_a_material_override() {
        let surface =
            Surface { version: 0, surf_version: 0, surf: None, materials: vec![], material_ids: vec![] };
        let mut placed = PlacedSurface {
            id: 0,
            role: Role::Collision,
            surface: &surface,
            loc: Loc::IDENTITY,
            chain: vec![],
            materials: vec![Some(("road".into(), MaterialIds { surface: 7, gameplay: 2 }))],
            modified: true,
            mergeable: false,
            vertex_loc: None,
        };
        let tri = MeshTri { v: [1, 2, 0], flags: [5, 6], material: 0 };
        let collision = game_triangle(&tri, &placed);
        assert_eq!((collision.surface, collision.gameplay), (7, 2));
        assert_eq!(collision.verts, [1, 2, 0]);
        for role in [Role::BlockTrigger(None), Role::BlockTrigger(Some(1)), Role::BlockSpecialTrigger] {
            placed.role = role;
            let trigger = game_triangle(&tri, &placed);
            assert_eq!((trigger.surface, trigger.gameplay), (5, 6));
        }
        placed.role = Role::Collision;
        let unmapped = game_triangle(&MeshTri { material: -1, ..tri }, &placed);
        assert_eq!((unmapped.surface, unmapped.gameplay, unmapped.tie_break), (5, 6, u16::MAX));
    }

    #[test]
    fn malformed_mesh_indices_do_not_register_a_shape() {
        let mut shapes = Vec::new();
        let bad = Triangle { verts: [0, 1, u32::MAX], ..Default::default() };
        assert!(shapes::mesh_create(&mut shapes, &[[0.0; 3]; 3], vec![bad], [0.0; 3], 1.0).is_err());
        assert!(shapes.is_empty());
    }
}
