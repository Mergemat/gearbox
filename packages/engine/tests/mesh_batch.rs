use gearbox_engine::{
    Aabb, DynamicItemId, EllipsoidId, Iso, Mat3, ShapeId, State, Vec3, World,
    arrays::CookedTriangle,
    collision::{
        CollisionWorld, ContactList, DynamicItem, EllipsoidShape, Geometry, Lists, QueryFilter, ShapeEntry,
    },
    static_world::{self, Entity, Item, Mesh, Shape, Surface, Tree},
    tree::{AabbTree, Leaf},
};

#[test]
fn batched_mesh_contacts_match_individual_queries_including_overflow() {
    let bounds = Aabb::new(Vec3::ZERO, Vec3::new(4.0, 4.0, 4.0));
    let mut world = World::default();
    world.statics.shapes.push(Shape {
        main_dir: Vec3::ZERO,
        geometry: static_world::Geometry::Mesh(Mesh {
            vertices: vec![Vec3::new(-3.0, 0.0, -3.0), Vec3::new(0.0, 0.0, 3.0), Vec3::new(3.0, 0.0, -3.0)],
            triangles: vec![],
            cooked: vec![CookedTriangle {
                normal: Vec3::new(0.0, 1.0, 0.0),
                verts: [0, 1, 2],
                ..Default::default()
            }],
            tree: Tree {
                nodes: AabbTree::build(&mut [Leaf { bounds, index: 0 }], 1).nodes,
                bounds,
                ..Default::default()
            },
        }),
    });
    let mut state = State::default();
    let shape = ShapeId::Ellipsoid(EllipsoidId(0));
    state.ellipsoid_shape.push(EllipsoidShape { material: 1, radii: Vec3::new(0.4, 1.2, 0.6) });
    state.dynamic_item.push(DynamicItem { shape, ..Default::default() });
    for x in [-0.4, 0.4, 10.0] {
        state.shape_entry.push(ShapeEntry {
            shape,
            item: Some(DynamicItemId(0).into()),
            bounds,
            iso: Iso::new(Mat3::IDENTITY, Vec3::new(x, 0.9, 0.0)),
            ..Default::default()
        });
    }
    let manager = CollisionWorld { shape_entries: 0..3, ..Default::default() };
    let filter = QueryFilter { lists: Lists::SURFACES, ..Default::default() };
    let mut leaves = Vec::new();
    for i in 0..5 {
        let rotation = Mat3::from_array([0.8, 0.0, -0.6, 0.0, 1.0, 0.0, 0.6, 0.0, 0.8]);
        let iso = Iso::new(rotation, Vec3::new(0.1, i as f32 * 0.16, 0.1));
        world.statics.items.push(Item {
            entity: Entity::None,
            shape: 0,
            iso,
            layer: 2,
            flags: Default::default(),
            query_flags: Default::default(),
            id: i,
            index: i,
        });
        world.statics.surfaces.push(Surface { shape: 0, iso, item: i, tag: u32::MAX as u64 });
        leaves.push(Leaf { bounds, index: i });
        world.statics.tree.nodes = AabbTree::build(&mut leaves, 1).nodes;
        for capacity in [0, 1, 16] {
            let mut run = |batch| {
                let mut out = ContactList::new(capacity);
                let mut pool = ContactList::new(capacity);
                for first in (0..3).step_by(batch) {
                    state.dynamic_item[0].entry_start = first as _;
                    state.dynamic_item[0].entry_count = batch as _;
                    manager.append_contacts_for_item(
                        Geometry::new(&world, &state),
                        DynamicItemId(0),
                        filter,
                        &mut pool,
                        &mut out,
                    );
                }
                (out, pool)
            };
            let individual = run(1);
            assert_eq!(individual.0.len(), capacity.min(2 * leaves.len()));
            assert_eq!(run(3), individual);
        }
    }
}
