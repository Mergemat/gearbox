use anyhow::Result;
use gearbox_engine::vehicle::tuning::GearTable;

use super::{Archive, Entry, Target};

impl Archive<'_> {
    pub(super) fn impact_and_adhesion(&mut self, entry: &mut Entry) -> Result<()> {
        self.version(37)?;
        self.reader.skip(2 * 4)?;
        self.skip_curves(1)?;
        entry.tuning.volume_impact_duration = self.curve()?;
        entry.tuning.impact_thrust_by_speed = self.curve()?;
        self.reader.skip(4)?;
        self.skip_curves(1)?;
        self.reader.skip(4)?;
        self.skip_curves(3)?;
        self.reader.skip(5 * 4)?;
        self.skip_curves(1)?;
        entry.tuning.reverse_speed_limit = self.reader.f32()?;
        self.skip_curves(3)?;
        entry.tuning.impact_thrust_limit_ms = self.reader.u32()?;
        self.reader.skip(4)?;
        self.skip_curves(1)?;
        self.reader.skip(6 * 4)?;
        entry.tuning.adhesion_enabled = self.reader.u32()?;
        entry.tuning.adhesion_force_scale = self.reader.f32()?;
        entry.tuning.adhesion_gravity_scale = self.reader.f32()?;
        entry.tuning.adhesion_by_horizontal_speed = self.curve()?;
        entry.tuning.adhesion_hold_ms = self.reader.u32()?;
        self.reader.skip(6 * 4)?;
        entry.tuning.fallback_mass = self.reader.f32()?;
        entry.tuning.impact_yaw_enabled = self.reader.u32()?;
        entry.tuning.impact_yaw_duration = self.curve()?;
        self.node(entry, Target::Other)?;
        Ok(())
    }

    pub(super) fn air_control(&mut self, entry: &mut Entry) -> Result<()> {
        self.version(7)?;
        entry.tuning.air_control_window = self.reader.u32()?;
        entry.tuning.yaw_hold_threshold = self.reader.f32()?;
        entry.tuning.roll_damping = self.curve()?;
        self.reader.skip(5 * 4)?;
        entry.tuning.level_air_control = self.reader.u32()?;
        entry.tuning.pitch_control = self.curve()?;
        self.skip_curves(1)?;
        entry.tuning.yaw_control = self.curve()?;
        entry.tuning.pitch_control_enabled = self.reader.u32()?;
        entry.tuning.pitch_limit_enabled = self.reader.u32()?;
        self.reader.skip(4)?;
        entry.tuning.pitch_limit_torque = self.curve()?;
        entry.tuning.pitch_limit_degrees = self.reader.f32()?;
        entry.tuning.pitch_limit_scale = self.curve()?;
        Ok(())
    }

    pub(super) fn gearbox(&mut self, entry: &mut Entry) -> Result<()> {
        self.version(5)?;
        entry.tuning.maximum_rpm = self.reader.f32()?;
        self.reader.skip(3 * 4)?;
        entry.tuning.rpm_air_acceleration = self.reader.f32()?;
        entry.tuning.rpm_air_deceleration = self.reader.f32()?;
        entry.tuning.rpm_loaded_deceleration = self.reader.f32()?;
        entry.tuning.rpm_loaded_acceleration = self.reader.f32()?;
        self.reader.skip(2 * 4)?;
        entry.tuning.rpm_launch_rate = self.reader.f32()?;
        entry.tuning.rpm_coast_rate = self.reader.f32()?;
        entry.tuning.forward_launch_upper_speed = self.reader.f32()?;
        entry.tuning.reverse_launch_upper_speed = self.reader.f32()?;
        entry.tuning.forward_launch_lower_speed = self.reader.f32()?;
        entry.tuning.reverse_launch_lower_speed = self.reader.f32()?;
        entry.tuning.gear_ratios = GearTable(self.floats()?);
        entry.tuning.upshift_ratios = GearTable(self.floats()?);
        entry.tuning.downshift_ratios = GearTable(self.floats()?);
        self.reader.skip(3 * 4)?;
        Ok(())
    }

    pub(super) fn friction(&mut self, entry: &mut Entry) -> Result<()> {
        self.version(2)?;
        entry.tuning.body_friction = self.reader.f32()?;
        entry.tuning.dirt_body_friction = self.reader.f32()?;
        entry.tuning.dirt_body_restitution = self.reader.f32()?;
        entry.tuning.body_restitution = self.reader.f32()?;
        entry.tuning.contact_restitution = self.reader.f32()?;
        entry.tuning.dirt_contact_restitution = self.reader.f32()?;
        entry.tuning.floor_friction_disabled = self.reader.u32()?;
        self.node(entry, Target::Materials)?;
        Ok(())
    }

    pub(super) fn jump_and_control(&mut self, entry: &mut Entry) -> Result<()> {
        self.version(5)?;
        entry.tuning.jump_forward = self.reader.f32()?;
        entry.tuning.jump_up = self.reader.f32()?;
        entry.tuning.held_jump_forward = self.reader.f32()?;
        entry.tuning.held_jump_up = self.reader.f32()?;
        entry.tuning.repeat_jump_forward = self.reader.f32()?;
        entry.tuning.repeat_jump_up = self.reader.f32()?;
        entry.tuning.jump_rearm_ms = self.reader.u32()?;
        entry.tuning.jump_repeat_ms = self.reader.u32()?;
        self.reader.skip(4)?;
        let response = &mut entry.tuning.control_response;
        for value in
            response.keys.iter_mut().chain(&mut response.values).chain(&mut response.alternate_values)
        {
            *value = self.reader.f32()?;
        }
        entry.tuning.control_speed_scale = self.reader.f32()?;
        entry.tuning.effect_thrust = self.reader.f32()?;
        entry.tuning.effect_gravity = self.reader.f32()?;
        entry.tuning.effect_speed = self.reader.f32()?;
        self.reader.skip(4 * 4)?;
        self.skip_curves(1)?;
        Ok(())
    }

    pub(super) fn grip(&mut self, entry: &mut Entry) -> Result<()> {
        self.version(13)?;
        entry.tuning.effect_base_grip = self.reader.f32()?;
        entry.tuning.effect_minimum_grip = self.reader.f32()?;
        entry.tuning.effect_rise_ms = self.reader.u32()?;
        entry.tuning.effect_ground_fall_ms = self.reader.u32()?;
        entry.tuning.steering_grip_blend = self.reader.f32()?;
        entry.tuning.forward_hold_speed = self.reader.f32()?;
        entry.tuning.reverse_hold_speed = self.reader.f32()?;
        entry.tuning.effect_coefficient_minimum = self.reader.f32()?;
        entry.tuning.low_grip_threshold = self.reader.f32()?;
        entry.tuning.boost_steering_grip_blend = self.reader.f32()?;
        self.node(entry, Target::Other)?;
        entry.tuning.drive_steering_degrees = self.reader.f32()?;
        self.reader.skip(4 * 4)?;
        self.node(entry, Target::Other)?;
        self.node(entry, Target::Other)?;
        entry.tuning.drive_steering_drag = self.curve()?;
        entry.tuning.drive_lateral_friction = self.curve()?;
        entry.tuning.effect_air_fall_ms = self.reader.u32()?;
        entry.tuning.special_grip_blend_ms = self.reader.u32()?;
        entry.tuning.special_grip_blend_enabled = self.reader.u32()?;
        entry.tuning.effect_activation_speed = self.reader.f32()?;
        entry.tuning.effect_idle_fall_ms = self.reader.u32()?;
        entry.tuning.special_grip_transition_ms = self.reader.u32()?;
        self.reader.skip(4)?;
        entry.tuning.special_material_slip = self.curve()?;
        entry.tuning.material_slip = self.curve()?;
        Ok(())
    }

    pub(super) fn yaw(&mut self, entry: &mut Entry) -> Result<()> {
        self.version(15)?;
        entry.tuning.drive_yaw_by_alignment = self.curve()?;
        entry.tuning.drive_yaw_by_rate = self.curve()?;
        entry.tuning.drive_yaw_by_speed = self.curve()?;
        entry.tuning.grip_meter_recovery_ms = self.reader.u32()?;
        self.reader.skip(2 * 4)?;
        entry.tuning.low_grip_visual_rate = self.reader.f32()?;
        entry.tuning.drive_lateral_force_by_side_speed = self.curve()?;
        entry.tuning.drive_thrust_by_side_speed = self.curve()?;
        entry.tuning.low_grip_visual_angle = self.reader.f32()?;
        entry.tuning.drive_brake_by_speed = self.curve()?;
        entry.tuning.grip_meter_minimum = self.reader.f32()?;
        entry.tuning.drive_transition_thrust = self.curve()?;
        entry.tuning.drive_thrust_by_forward_alignment = self.curve()?;
        self.reader.skip(2 * 4)?;
        entry.tuning.drive_thrust_by_grip = self.curve()?;
        entry.tuning.drive_thrust_by_side = self.curve()?;
        entry.tuning.drive_longitudinal_drag = self.curve()?;
        entry.tuning.drive_yaw_by_total_speed = self.curve()?;
        entry.tuning.drift_thrust_recovery_ms = self.reader.u32()?;
        entry.tuning.drift_release_ms = self.reader.u32()?;
        entry.tuning.drive_thrust_by_slip = self.curve()?;
        Ok(())
    }

    pub(super) fn drag(&mut self, entry: &mut Entry) -> Result<()> {
        self.version(10)?;
        entry.tuning.direction_drag_enabled = self.reader.u32()?;
        entry.tuning.direction_off_axis_drag = self.curve()?;
        entry.tuning.meter_thrust = self.curve()?;
        entry.tuning.meter_steering = self.curve()?;
        entry.tuning.direction_vertical_drag = self.curve()?;
        entry.tuning.meter_ground_drag = self.curve()?;
        entry.tuning.contact_rearm_ms = self.reader.u32()?;
        entry.tuning.sample_window_ms = self.reader.u32()?;
        entry.tuning.sample_expected_scale = self.reader.f32()?;
        self.skip_curves(1)?;
        entry.tuning.direction_speed_drag = self.curve()?;
        entry.tuning.fragility_rate = self.reader.f32()?;
        entry.tuning.fragility_minimum = self.reader.f32()?;
        entry.tuning.wheel_sample_expected = self.curve()?;
        Ok(())
    }

    pub(super) fn steering_and_pivot(&mut self, entry: &mut Entry) -> Result<()> {
        self.version(0)?;
        entry.tuning.grip_by_speed = self.curve()?;
        entry.tuning.slipping_grip_scale = self.reader.f32()?;
        entry.tuning.coast_friction = self.reader.f32()?;
        entry.tuning.suspension_recovery_rate = self.reader.f32()?;
        entry.tuning.lateral_stiffness = self.reader.f32()?;
        entry.tuning.grip_torque_by_speed = self.curve()?;
        entry.tuning.body_contact_drag = self.curve()?;
        entry.tuning.steering_thrust_loss = self.curve()?;
        entry.tuning.grip_torque_by_normal = self.curve()?;
        entry.tuning.yaw_hold_threshold = self.reader.f32()?;
        entry.tuning.brake_speed_scale = self.reader.f32()?;
        entry.tuning.brake_slipping_cap = self.reader.f32()?;
        entry.tuning.brake_gripping_cap = self.reader.f32()?;
        entry.tuning.coast_drag = self.reader.f32()?;
        entry.tuning.steering_by_speed = self.curve()?;
        self.reader.skip(3 * 4)?;
        self.skip_curves(2)?;
        self.reader.skip(4)?;
        self.skip_curves(1)?;
        self.reader.skip(2 * 4)?;
        entry.tuning.slip_thrust = self.curve()?;
        self.skip_curves(2)?;
        entry.models.fluid.scale = self.reader.f32()?;
        self.reader.skip(2 * 4)?;
        self.skip_curves(3)?;
        entry.tuning.grip_by_suspension = self.curve()?;
        entry.tuning.pivot_maximum_speed = self.reader.f32()?;
        entry.tuning.pivot_radius_by_speed = self.curve()?;
        entry.tuning.side_speed_roll_torque = self.curve()?;
        entry.tuning.force_feedback_mass = self.reader.f32()?;
        entry.tuning.reverse_pivot_power_threshold = self.reader.f32()?;
        entry.tuning.engine_thrust = self.curve()?;
        entry.tuning.reverse_thrust = self.curve()?;
        entry.tuning.pivot_lateral_force_by_radius = self.curve()?;
        entry.tuning.pivot_lateral_stiffness = self.reader.f32()?;
        entry.tuning.pivot_minimum_speed = self.reader.f32()?;
        entry.tuning.pivot_angle_stiffness = self.reader.f32()?;
        entry.tuning.pivot_radial_stiffness = self.reader.f32()?;
        entry.tuning.pivot_minimum_radius = self.reader.f32()?;
        entry.tuning.pivot_maximum_lateral_speed = self.reader.f32()?;
        entry.tuning.pivot_return_yaw_damping = self.reader.f32()?;
        entry.tuning.pivot_outer_yaw_damping = self.reader.f32()?;
        entry.tuning.slipping_brake_scale = self.reader.f32()?;
        entry.tuning.pivot_arm_ms = self.reader.u32()?;
        entry.tuning.pivot_arm_thrust_scale = self.reader.f32()?;
        entry.tuning.pivot_retire_thrust_scale = self.reader.f32()?;
        entry.tuning.pivot_retire_ms = self.reader.u32()?;
        entry.tuning.slipping_brake_grip_scale = self.reader.f32()?;
        self.reader.skip(3 * 4)?;
        entry.tuning.pivot_torque_by_forward_speed = self.curve()?;
        entry.tuning.pivot_torque_by_side_speed = self.curve()?;
        entry.tuning.pivot_normal_angle_limit = self.reader.f32()?;
        entry.tuning.fixed_spin_speed = self.reader.f32()?;
        entry.tuning.pivot_positive_angle_limit = self.reader.f32()?;
        entry.tuning.pivot_negative_angle_limit = self.reader.f32()?;
        entry.tuning.pivot_retire_extra_thrust = self.reader.f32()?;
        entry.tuning.steering_angle_by_speed = self.curve()?;
        self.reader.skip(2 * 4)?;
        self.skip_curves(1)?;
        entry.tuning.roll_stabilization_enabled = self.reader.u32()?;
        entry.tuning.roll_stabilization_torque = self.curve()?;
        entry.tuning.roll_stabilization_force = self.curve()?;
        entry.tuning.roll_angular_damping = self.reader.f32()?;
        self.skip_curves(4)?;
        Ok(())
    }
}
