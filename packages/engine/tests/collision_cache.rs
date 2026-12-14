use gearbox_engine::{
    Aabb, DynamicItemId, State, Vec3, World,
    collision::{CollisionWorld, DynaCollision, DynamicItem, ShapeEntry},
    dyna::{Collision, Handles},
};

#[test]
fn reused_records_follow_item_order_and_entry_ranges() {
    let world = World::default();
    let mut state = State::default();
    let handles = Handles::default();
    let a = Aabb::new(Vec3::ZERO, Vec3::new(1., 2., 3.));
    let b = Aabb::new(Vec3::new(3., 2., 1.), Vec3::ZERO);
    state.shape_entry = [Aabb::EMPTY, a, b].map(|bounds| ShapeEntry { bounds, ..Default::default() }).into();
    state.dynamic_item = vec![
        DynamicItem { layer: 21, body: u32::MAX, entry_count: 2, ..Default::default() },
        DynamicItem { layer: 2, body: u32::MAX, ..Default::default() },
    ];
    state.collision_world.push(CollisionWorld {
        discrete_items: vec![DynamicItemId(0), DynamicItemId(1)],
        shape_entries: 1..3,
        ..Default::default()
    });
    let mut collision = DynaCollision { world: &world, state: &mut state, manager: 0 };
    let mut records = collision.cache(&handles, &[]);
    assert_eq!(records[0].boxes, [a, b]);
    let storage = records[0].boxes.as_ptr();
    collision.state.collision_world[0].discrete_items.reverse();
    collision.state.dynamic_item[0].entry_start = 1;
    collision.state.dynamic_item[0].entry_count = 1;
    collision.cache_into(&handles, &[], &mut records);
    assert_eq!(records[0].class, 2);
    assert!(records[0].boxes.is_empty());
    assert_eq!(records[0].boxes.as_ptr(), storage);
    assert_eq!(records[1].class, 21);
    assert_eq!(records[1].boxes, [b]);
    collision.state.collision_world[0].discrete_items.clear();
    collision.cache_into(&handles, &[], &mut records);
    assert!(records.is_empty());
}
