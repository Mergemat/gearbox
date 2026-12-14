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

#[test]
fn shared_motion_keeps_independent_translations_and_rotation_bits() {
    use gearbox_engine::{
        Iso, Mat3, Quat,
        dyna::{
            Body, BodyState, Dyna,
            constants::SAMPLE_DT,
            kinematic::{Easing, KinematicConstraint, Motion, MotionCurve, Segment},
        },
    };
    let mut dyna = Dyna::default();
    let mut state = State::default();
    let world = World::default();
    let curve = MotionCurve {
        segments: vec![Segment { easing: Easing::Linear, reversed: 0, duration: 800 }],
        cached_duration: 0,
    };
    for angle in [0.0, 90.0] {
        let mut motion = Motion::default();
        motion.model.translation = curve.clone();
        motion.model.translation_end = 10.0;
        motion.model.rotation = curve.clone();
        motion.model.rotation_axis = 1;
        motion.model.rotation_end = angle;
        dyna.animations.push(motion);
    }
    let turned = Quat::about_y(0.7).to_mat3();
    let mut signed = Mat3::IDENTITY;
    signed.rows[0].y = -0.0;
    for (animation, rot) in
        [(0, Mat3::IDENTITY), (0, signed), (1, signed), (1, signed), (1, turned), (1, turned)]
    {
        let body = dyna.handles.take();
        let item = DynamicItemId(state.dynamic_item.len() as u32);
        let placement = Iso::new(rot, Vec3::new(1234.5 * item.0 as f32, -0.0, -2.75));
        state.dynamic_item.push(DynamicItem::default());
        dyna.bodies.push(Body { item: Some(item), ..Body::default() });
        dyna.constraints.push(KinematicConstraint { body, placement, animation });
    }
    for time in [0, 133_000_000, 799_000_000, 800_000_000] {
        dyna.kinematic_update(time, &mut DynaCollision { world: &world, state: &mut state, manager: 0 });
        for row in &dyna.constraints {
            let motion = &dyna.animations[row.animation as usize];
            let expected =
                BodyState::kinematic(row.placement * motion.current, row.placement * motion.past, SAMPLE_DT);
            let body = dyna.body(row.body);
            let bits = |v: &BodyState| {
                (
                    v.pose().to_array().map(f32::to_bits),
                    v.quat.to_array().map(f32::to_bits),
                    v.vel.to_array().map(f32::to_bits),
                    v.ang_vel.to_array().map(f32::to_bits),
                )
            };
            assert_eq!(bits(&body.state), bits(&expected));
            let placement = state.dynamic_item[body.item.unwrap().index()].iso;
            assert_eq!(placement.to_array().map(f32::to_bits), expected.pose().to_array().map(f32::to_bits));
        }
    }
}
