use super::*;
use crate::{Mat3, Quat, Vec3};

pub const UNSET_KEY: u32 = 0x0ff0_0000;

pub const VISUAL_STATE: VisualState = VisualState {
    key: UNSET_KEY,
    model_key: UNSET_KEY,
    state: 0xff,
    respawn_sequence: 0,
    state_sequence: 0xff,
    tick: 0xffffffff,
    steering: 0.0,
    gas: 0.0,
    brake: 0.0,
    drivetrain_state: 0,
    braking: 0,
    action: 0,
    secondary_action: 0,
    pose: Iso::new(Mat3::from_array([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]), Vec3::new(0.0, 0.0, 0.0)),
    velocity: Vec3::new(0.0, 0.0, 0.0),
    angular_velocity: Vec3::new(0.0, 0.0, 0.0),
    forward_speed: 0.0,
    lateral_speed: 0.0,
    meter: 1.0,
    speed_kmh: 0,
    flags: 0x8804000,
    wheels: [
        VisualWheel {
            suspension: 0.0,
            spin_angle: 0.0,
            spin: 0.0,
            steering_angle: 0.0,
            material: 0,
            slip: 0.0,
            layer: 0.0,
            effect_loss: 0.0,
            fragility: 0.0,
            forced_effect_flags: 0,
            flags: 0,
        },
        VisualWheel {
            suspension: 0.0,
            spin_angle: 0.0,
            spin: 0.0,
            steering_angle: 0.0,
            material: 0,
            slip: 0.0,
            layer: 0.0,
            effect_loss: 0.0,
            fragility: 0.0,
            forced_effect_flags: 0,
            flags: 0,
        },
        VisualWheel {
            suspension: 0.0,
            spin_angle: 0.0,
            spin: 0.0,
            steering_angle: 0.0,
            material: 0,
            slip: 0.0,
            layer: 0.0,
            effect_loss: 0.0,
            fragility: 0.0,
            forced_effect_flags: 0,
            flags: 0,
        },
        VisualWheel {
            suspension: 0.0,
            spin_angle: 0.0,
            spin: 0.0,
            steering_angle: 0.0,
            material: 0,
            slip: 0.0,
            layer: 0.0,
            effect_loss: 0.0,
            fragility: 0.0,
            forced_effect_flags: 0,
            flags: 0,
        },
    ],
    model_state: [0, 0, 0, 0],
    front_spin: 0.0,
    rear_spin: 0.0,
    turbo: 0,
    maximum_level: 0,
    level: 0,
    boost_fade: 0.0,
    input_direction: [0, 0, 0],
    rpm: 0.0,
    gearbox_state: 3,
    shift_rate: 0.0,
    gear: 1,
    turbo_fraction: 0.0,
    race_start: 0,
    slow_motion: 0,
    effect_flags: 0,
    control_phase: 0,
    model_extra_state: 0,
    sound_speed: -1.0,
    frozen_until: 0xffffffff,
    layer: 0.0,
    spring_forward: 0.0,
    spring_lateral: 0.0,
    level_power: 1.0,
    wear: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    damage_states: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
    detached_parts: [0, 0, 0, 0],
    history_poses: [
        [0x3f800000, 0, 0, 0, 0, 0, 0],
        [0x3f800000, 0, 0, 0, 0, 0, 0],
        [0x3f800000, 0, 0, 0, 0, 0, 0],
        [0x3f800000, 0, 0, 0, 0, 0, 0],
    ],
    wheel_flags: [0, 0, 0, 0, 0],
    recent_events: [0, 0, 0, 0, 0],
    immersion: 0.0,
    bump_frequency: 0.0,
    bump_amplitude: 0.0,
    previous_race_start: 0xffffffff,
    drift_direction: 0,
    previous_angular_freeze: UNSET_KEY,
};

pub fn reset_full_state(v: &mut Vehicle) {
    v.alternate_forward = Vec3::new(0.0, 1.0, 0.0);
    v.key = UNSET_KEY;
    v.model_key = UNSET_KEY;
    v.control_flags = 0;
    v.model_choice = ModelChoice::Start;
    v.control_entity = 0xffffffff;
    v.race_start = 0xffffffff;
    v.frozen_until = 0xffffffff;
    v.quat = Quat::new(1.0, 0.0, 0.0, 0.0);
    v.pos = Vec3::new(0.0, 0.0, 0.0);
    v.vel = Vec3::new(0.0, 0.0, 0.0);
    v.ang_vel = Vec3::new(0.0, 0.0, 0.0);
    v.world_inverse_inertia = Mat3::from_array([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]);
    v.gravity = 3.0;
    v.slow_start_begin = 0xffffffff;
    v.slow_start_end = 0xffffffff;
    v.slow_start_flags = 0;
    v.extra_linear_velocity = Vec3::new(0.0, 0.0, 0.0);
    v.extra_angular_velocity = Vec3::new(0.0, 0.0, 0.0);
    v.wheel_meter_enabled = 0;
    v.wheel_meter = 0.0;
    v.wheel_meter_sum = 0.0;
    v.wheel_meter_count = 0;
    v.effect_flags = 0;
    v.forced_speed = 0.0;
    v.reactor_begin = 0xffffffff;
    v.level_power_scale = 1.0;
    v.slow_motion_until = 0xffffffff;
    v.state_sequence = 0xff;
    v.respawn_sequence = 0;
    v.angular_freeze = 0;
    v.in_water = 0;
    v.slip_armed = 0;
    v.reactor_ready = 0;
    v.water_reentry_until = 0xffffffff;
    v.water_exit_until = 0xffffffff;
    v.immersion = 0.0;
    v.boost_level = 0;
    v.boost_maximum_level = 0;
    v.boost_last_contact = 0;
    v.boost_begin = 0;
    v.ground_pull_begin = 0;
    v.ground_pull_duration_ms = 0;
    v.ground_roll_begin = 0xffffffff;
    v.turbo_active = 0;
    v.turbo_begin = 0xffffffff;
    v.turbo_end = 0xffffffff;
    v.turbo_last_contact = 0xffffffff;
    v.turbo_thrust_scale = 0.0;
    v.turbo_duration_ms = 0;
    v.turbo_fade_ms = 0;
    v.turbo_phase = 0.0;
    v.timed_turbo_contact = None;
    v.reactor_turbo_begin = 0xffffffff;
    v.turbo_contact = None;
    v.body_contact = 0;
    v.last_slip_armed = 0xffffffff;
    v.last_body_contact = 0xffffffff;
    v.angular_control_hold_time = 0;
    v.held_pitch_rate = 0.0;
    v.held_yaw_rate = 0.0;
    v.force_velocity_lateral = 0.0;
    v.force_velocity_vertical = 0.0;
    v.force_velocity_forward = 0.0;
    v.steering = 0.0;
    v.roll_stabilization_active = 0;
    v.roll_stabilization_released = 0;
    v.roll_stabilization_start = 0xffffffff;
    v.adhesion_contact_time = 0xffffffffffffffff;
    v.adhesion_class = 0;
    v.adhesion_normal_x = 0.0;
    v.adhesion_normal_y = 1.0;
    v.adhesion_normal_z = 0.0;
    v.pivot_state = 0;
    v.force_feedback_lateral = 0.0;
    v.force_feedback_vertical = 0.0;
    v.force_feedback_forward = 0.0;
    v.pivot_center_x = 0.0;
    v.pivot_center_y = 0.0;
    v.pivot_center_z = 0.0;
    v.pivot_support_radius = 1.0;
    v.pivot_radius = 2.0;
    v.pivot_arm_begin = 0xffffffff;
    v.pivot_retire_begin = 0xffffffff;
    v.pivot_axis_x = 0.0;
    v.pivot_axis_y = 0.0;
    v.pivot_axis_z = 0.0;
    v.pivot_steering_sign = 1.0;
    v.pivot_blocked = 0;
    v.fixed_wheel_spin = 0;
    v.grip_meter = 1.0;
    v.special_grip_blend_begin = 0;
    v.special_grip_blend_active = 0;
    v.special_grip_blend = 0.0;
    v.thrust_boost_until = 0;
    v.thrust_boost_elapsed = 0;
    v.drift_thrust_begin = 0xffffffff;
    v.drift_thrust_scale = 1.0;
    v.drift_release_begin = 0xffffffff;
    v.drift_yaw_state = 0;
    v.drift_direction = 0;
    v.brake_history = BrakeHistory {
        cursor: 0xffffffff,
        count: 0,
        samples: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
    };
    v.engine_flags = 1;
    v.rpm = 0.0;
    v.gear = 1;
    v.rpm_boost = 1.0;
    v.shift_remaining = 0.0;
    v.gearbox_state = 3;
    v.shift_rpm_rate = 0.0;
    v.reversing = 0;
    v.target_rpm = 0.0;
    v.cached_gear = 1;
    v.impact_thrust_until = 0xffffffffffffffff;
    v.contact_impact_thrust_until = 0xffffffffffffffff;
    v.impact_yaw_change = 0.0;
    v.impact_yaw_begin = 0xffffffff;
    v.drivetrain_flags = 0;
    v.drivetrain_state = 0;
    v.model_visual_0 = 0;
    v.model_visual_1 = 0;
    v.model_visual_2 = 0;
    v.model_visual_3 = 0;
    v.spin_up_duration = 0;
    v.spin_up_torque = 0.0;
    v.spin_up_begin = 0xffffffff;
    v.last_roof_contact = 0xffffffff;
    v.engine_meter = 1.0;
    v.front_spin = 0.0;
    v.rear_spin = 0.0;
    v.idle_position_x = 0.0;
    v.idle_position_y = 0.0;
    v.idle_position_z = 0.0;
    v.suspension_requires_all_contacts = 0;
    v.steer_limit = 1.0;
    v.wear = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
    v.thrust_scale = 1.0;
    v.steering_scale = 1.0;
    v.gravity_scale = 1.0;
    v.signed_speed_control = 0.0;
    v.grip_scale = 1.0;
    v.fragility_offset = 0.0;
    v.forced_speed_integer = 0;
    v.pedal_speed_limit = 0;
    v.forced_effect_flags = 0;
    v.visual_race_start = 0xffffffff;
    v.visual_drift_direction = 0;
    v.visual_angular_freeze = UNSET_KEY;
    v.wheels = [
        Wheel {
            surface_normal: Vec3::new(0.0, 0.0, 0.0),
            suspension_length: 0.0,
            suspension_rate: 0.0,
            suspension_delta: 0.0,
            contact_point_x: 0.0,
            contact_point_y: 0.0,
            contact_point_z: 0.0,
            spin: 0.0,
            previous_contact: 0,
            contact: 0,
            last_impact_time_ns: 0xffffffffffffffff,
            material: 0,
            surface: 0,
            contact_normal_x: 0.0,
            contact_normal_y: 0.0,
            contact_normal_z: 0.0,
            hover_depth: 0.0,
            boost_contact: 0,
            surface_item: None,
            slipping: 0,
            slip: 0.0,
            spin_angle: 0.0,
            steering_angle: 0.0,
            sample_time: 0,
            sample_count: 0,
            sample_sum: 0.0,
            drive_coefficient: 1.0,
            effect_mode: 0,
            effect_start: 0xffffffff,
            effect_level: 0.0,
            effect_floor: 0.0,
            ground_pull_distance: 0.0,
        },
        Wheel {
            surface_normal: Vec3::new(0.0, 0.0, 0.0),
            suspension_length: 0.0,
            suspension_rate: 0.0,
            suspension_delta: 0.0,
            contact_point_x: 0.0,
            contact_point_y: 0.0,
            contact_point_z: 0.0,
            spin: 0.0,
            previous_contact: 0,
            contact: 0,
            last_impact_time_ns: 0xffffffffffffffff,
            material: 0,
            surface: 0,
            contact_normal_x: 0.0,
            contact_normal_y: 0.0,
            contact_normal_z: 0.0,
            hover_depth: 0.0,
            boost_contact: 0,
            surface_item: None,
            slipping: 0,
            slip: 0.0,
            spin_angle: 0.0,
            steering_angle: 0.0,
            sample_time: 0,
            sample_count: 0,
            sample_sum: 0.0,
            drive_coefficient: 1.0,
            effect_mode: 0,
            effect_start: 0xffffffff,
            effect_level: 0.0,
            effect_floor: 0.0,
            ground_pull_distance: 0.0,
        },
        Wheel {
            surface_normal: Vec3::new(0.0, 0.0, 0.0),
            suspension_length: 0.0,
            suspension_rate: 0.0,
            suspension_delta: 0.0,
            contact_point_x: 0.0,
            contact_point_y: 0.0,
            contact_point_z: 0.0,
            spin: 0.0,
            previous_contact: 0,
            contact: 0,
            last_impact_time_ns: 0xffffffffffffffff,
            material: 0,
            surface: 0,
            contact_normal_x: 0.0,
            contact_normal_y: 0.0,
            contact_normal_z: 0.0,
            hover_depth: 0.0,
            boost_contact: 0,
            surface_item: None,
            slipping: 0,
            slip: 0.0,
            spin_angle: 0.0,
            steering_angle: 0.0,
            sample_time: 0,
            sample_count: 0,
            sample_sum: 0.0,
            drive_coefficient: 1.0,
            effect_mode: 0,
            effect_start: 0xffffffff,
            effect_level: 0.0,
            effect_floor: 0.0,
            ground_pull_distance: 0.0,
        },
        Wheel {
            surface_normal: Vec3::new(0.0, 0.0, 0.0),
            suspension_length: 0.0,
            suspension_rate: 0.0,
            suspension_delta: 0.0,
            contact_point_x: 0.0,
            contact_point_y: 0.0,
            contact_point_z: 0.0,
            spin: 0.0,
            previous_contact: 0,
            contact: 0,
            last_impact_time_ns: 0xffffffffffffffff,
            material: 0,
            surface: 0,
            contact_normal_x: 0.0,
            contact_normal_y: 0.0,
            contact_normal_z: 0.0,
            hover_depth: 0.0,
            boost_contact: 0,
            surface_item: None,
            slipping: 0,
            slip: 0.0,
            spin_angle: 0.0,
            steering_angle: 0.0,
            sample_time: 0,
            sample_count: 0,
            sample_sum: 0.0,
            drive_coefficient: 1.0,
            effect_mode: 0,
            effect_start: 0xffffffff,
            effect_level: 0.0,
            effect_floor: 0.0,
            ground_pull_distance: 0.0,
        },
    ];
    v.visual_contact_flags = 0;
}

pub fn reset_state(v: &mut Vehicle) {
    v.alternate_forward = Vec3::new(0.0, 1.0, 0.0);
    v.race_start = 0xffffffff;
    v.frozen_until = 0xffffffff;
    v.quat = Quat::new(1.0, 0.0, 0.0, 0.0);
    v.pos = Vec3::new(0.0, 0.0, 0.0);
    v.vel = Vec3::new(0.0, 0.0, 0.0);
    v.ang_vel = Vec3::new(0.0, 0.0, 0.0);
    v.world_inverse_inertia = Mat3::from_array([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]);
    v.gravity = 3.0;
    v.slow_start_begin = 0xffffffff;
    v.slow_start_end = 0xffffffff;
    v.slow_start_flags = 0;
    v.extra_linear_velocity = Vec3::new(0.0, 0.0, 0.0);
    v.extra_angular_velocity = Vec3::new(0.0, 0.0, 0.0);
    v.wheel_meter_enabled = 0;
    v.wheel_meter = 0.0;
    v.wheel_meter_sum = 0.0;
    v.wheel_meter_count = 0;
    v.effect_flags = 0;
    v.forced_speed = 0.0;
    v.reactor_begin = 0xffffffff;
    v.level_power_scale = 1.0;
    v.slow_motion_until = 0xffffffff;
    v.state_sequence = 0xff;
    v.respawn_sequence = 0;
    v.angular_freeze = 0;
    v.in_water = 0;
    v.slip_armed = 0;
    v.reactor_ready = 0;
    v.water_reentry_until = 0xffffffff;
    v.water_exit_until = 0xffffffff;
    v.immersion = 0.0;
    v.boost_level = 0;
    v.boost_maximum_level = 0;
    v.boost_last_contact = 0;
    v.boost_begin = 0;
    v.ground_pull_begin = 0;
    v.ground_pull_duration_ms = 0;
    v.ground_roll_begin = 0xffffffff;
    v.turbo_active = 0;
    v.turbo_begin = 0xffffffff;
    v.turbo_end = 0xffffffff;
    v.turbo_last_contact = 0xffffffff;
    v.turbo_thrust_scale = 0.0;
    v.turbo_duration_ms = 0;
    v.turbo_fade_ms = 0;
    v.turbo_phase = 0.0;
    v.timed_turbo_contact = None;
    v.reactor_turbo_begin = 0xffffffff;
    v.turbo_contact = None;
    v.body_contact = 0;
    v.last_slip_armed = 0xffffffff;
    v.last_body_contact = 0xffffffff;
    v.angular_control_hold_time = 0;
    v.held_pitch_rate = 0.0;
    v.held_yaw_rate = 0.0;
    v.force_velocity_lateral = 0.0;
    v.force_velocity_vertical = 0.0;
    v.force_velocity_forward = 0.0;
    v.steering = 0.0;
    v.roll_stabilization_active = 0;
    v.roll_stabilization_released = 0;
    v.roll_stabilization_start = 0xffffffff;
    v.adhesion_contact_time = 0xffffffffffffffff;
    v.adhesion_class = 0;
    v.adhesion_normal_x = 0.0;
    v.adhesion_normal_y = 1.0;
    v.adhesion_normal_z = 0.0;
    v.pivot_state = 0;
    v.force_feedback_lateral = 0.0;
    v.force_feedback_vertical = 0.0;
    v.force_feedback_forward = 0.0;
    v.pivot_center_x = 0.0;
    v.pivot_center_y = 0.0;
    v.pivot_center_z = 0.0;
    v.pivot_support_radius = 1.0;
    v.pivot_radius = 2.0;
    v.pivot_arm_begin = 0xffffffff;
    v.pivot_retire_begin = 0xffffffff;
    v.pivot_axis_x = 0.0;
    v.pivot_axis_y = 0.0;
    v.pivot_axis_z = 0.0;
    v.pivot_steering_sign = 1.0;
    v.pivot_blocked = 0;
    v.fixed_wheel_spin = 0;
    v.grip_meter = 1.0;
    v.special_grip_blend_begin = 0;
    v.special_grip_blend_active = 0;
    v.special_grip_blend = 0.0;
    v.thrust_boost_until = 0;
    v.thrust_boost_elapsed = 0;
    v.drift_thrust_begin = 0xffffffff;
    v.drift_thrust_scale = 1.0;
    v.drift_release_begin = 0xffffffff;
    v.drift_yaw_state = 0;
    v.drift_direction = 0;
    v.brake_history = BrakeHistory {
        cursor: 0xffffffff,
        count: 0,
        samples: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
    };
    v.engine_flags = 1;
    v.rpm = 0.0;
    v.gear = 1;
    v.rpm_boost = 1.0;
    v.shift_remaining = 0.0;
    v.gearbox_state = 3;
    v.shift_rpm_rate = 0.0;
    v.reversing = 0;
    v.target_rpm = 0.0;
    v.cached_gear = 1;
    v.impact_thrust_until = 0xffffffffffffffff;
    v.contact_impact_thrust_until = 0xffffffffffffffff;
    v.impact_yaw_change = 0.0;
    v.impact_yaw_begin = 0xffffffff;
    v.drivetrain_flags = 0;
    v.drivetrain_state = 0;
    v.model_visual_0 = 0;
    v.model_visual_1 = 0;
    v.model_visual_2 = 0;
    v.model_visual_3 = 0;
    v.spin_up_duration = 0;
    v.spin_up_torque = 0.0;
    v.spin_up_begin = 0xffffffff;
    v.last_roof_contact = 0xffffffff;
    v.engine_meter = 1.0;
    v.front_spin = 0.0;
    v.rear_spin = 0.0;
    v.idle_position_x = 0.0;
    v.idle_position_y = 0.0;
    v.idle_position_z = 0.0;
    v.suspension_requires_all_contacts = 0;
    v.steer_limit = 1.0;
    v.wear = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
}

pub fn reset_wheel_coefficients(v: &mut Vehicle) {
    v.wheel_grip = [1.0, 1.0, 1.0, 1.0];
    v.front_grip = 1.0;
    v.rear_grip = 1.0;
    v.grip = 1.0;
    v.special_material_present = 0;
}
