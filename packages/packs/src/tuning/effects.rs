use anyhow::Result;

use super::{Archive, Entry, Target};

impl Archive<'_> {
    pub(super) fn turbo(&mut self, entry: &mut Entry) -> Result<()> {
        self.version(5)?;
        entry.tuning.turbo_thrust = self.reader.f32()?;
        self.skip_curves(1)?;
        entry.tuning.turbo_duration_ms = self.reader.u32()?;
        entry.tuning.red_turbo_thrust = self.reader.f32()?;
        self.skip_curves(1)?;
        entry.tuning.red_turbo_duration_ms = self.reader.u32()?;
        entry.tuning.turbo_fade_ms = self.reader.u32()?;
        entry.tuning.red_turbo_fade_ms = self.reader.u32()?;
        entry.tuning.reactor_turbo_thrust = self.reader.f32()?;
        self.skip_curves(1)?;
        entry.tuning.reactor_turbo_duration_ms = self.reader.u32()?;
        entry.tuning.reactor_turbo_fade_ms = self.reader.u32()?;
        entry.tuning.timed_turbo_period_ms = self.reader.u32()?;
        Ok(())
    }

    pub(super) fn water_reference(&mut self, entry: &mut Entry) -> Result<()> {
        self.version(21)?;
        self.reader.skip(2 * 4)?;
        self.skip_curves(4)?;
        self.reader.skip(3 * 4)?;
        self.skip_curves(4)?;
        self.reader.skip(4)?;
        self.skip_curves(1)?;
        self.reader.skip(3 * 4)?;
        self.skip_curves(1)?;
        self.reader.skip(4)?;
        self.skip_curves(3)?;
        self.reader.skip(4 * 4)?;
        self.skip_curves(1)?;
        self.reader.skip(4)?;
        self.node(entry, Target::Water)?;
        Ok(())
    }

    pub(super) fn water_model(&mut self, entry: &mut Entry) -> Result<()> {
        self.version(3)?;
        entry.models.fluid.scale = self.reader.f32()?;
        entry.models.fluid.reference_speed = self.reader.f32()?;
        entry.models.fluid.reference_length = self.reader.f32()?;
        entry.models.fluid.tangential = self.curve()?;
        self.skip_curves(1)?;
        entry.models.fluid.facing = self.curve()?;
        entry.models.fluid.facing_exponent = self.reader.f32()?;
        entry.models.fluid.trailing = self.curve()?;
        entry.models.fluid.trailing_exponent = self.reader.f32()?;
        self.node(entry, Target::Other)?;
        Ok(())
    }

    pub(super) fn bumper(&mut self, entry: &mut Entry) -> Result<()> {
        self.version(2)?;
        entry.tuning.bumper_offset = self.reader.f32()?;
        entry.tuning.bumper_forward = self.reader.f32()?;
        entry.tuning.bumper_normal = self.reader.f32()?;
        entry.tuning.bumper_alt_forward = self.reader.f32()?;
        entry.tuning.bumper_alt_normal = self.reader.f32()?;
        self.reader.skip(5 * 4)?;
        Ok(())
    }

    pub(super) fn power(&mut self, entry: &mut Entry) -> Result<()> {
        self.version(18)?;
        entry.tuning.level_power_base = self.reader.f32()?;
        entry.tuning.level_power_minimum = self.reader.f32()?;
        entry.tuning.slow_motion_duration_ms = self.reader.u32()?;
        entry.tuning.adhesion_angle_enabled = self.reader.u32()?;
        entry.tuning.adhesion_by_angle = self.curve()?;
        self.reader.skip(4)?;
        entry.tuning.adhesion_angle_degrees = self.reader.f32()?;
        self.reader.skip(4)?;
        entry.tuning.fragility_delay_ms = self.reader.u32()?;
        self.reader.skip(4)?;
        entry.tuning.boost_thrust_by_speed = self.curve()?;
        entry.tuning.adhesion_by_forward_speed = self.curve()?;
        entry.tuning.boost_thrust_by_time = self.curve()?;
        entry.tuning.special_material_enabled = self.reader.u32()?;
        entry.tuning.boost_drag_by_speed = self.curve()?;
        entry.tuning.boost_drag_by_time = self.curve()?;
        entry.tuning.action_key_steer_limits = self.reader.u32()?;
        entry.tuning.material_visual_steering = self.reader.u32()?;
        entry.tuning.air_angular_drag = self.curve()?;
        self.reader.skip(4)?;
        entry.tuning.collision_scale = self.reader.f32()?;
        entry.tuning.steer_limit_clamps = self.reader.u32()?;
        Ok(())
    }

    pub(super) fn hover(&mut self, entry: &mut Entry) -> Result<()> {
        self.version(2)?;
        self.reader.skip(4)?;
        entry.tuning.hover_side_enabled = self.reader.u32()?;
        entry.tuning.hover_spring_strength = self.reader.f32()?;
        entry.tuning.hover_spring_damping = self.reader.f32()?;
        entry.tuning.hover_rest_distance = self.reader.f32()?;
        entry.tuning.hover_down_reach = self.reader.f32()?;
        entry.tuning.hover_side_reach = self.reader.f32()?;
        entry.tuning.hover_side_speed_reach = self.reader.f32()?;
        entry.tuning.hover_side_velocity = self.curve()?;
        entry.tuning.hover_side_distance = self.curve()?;
        Ok(())
    }

    pub(super) fn boost(&mut self, entry: &mut Entry) -> Result<()> {
        self.version(19)?;
        entry.tuning.turbo_boost_enabled = self.reader.u32()?;
        self.reader.skip(4)?;
        entry.tuning.turbo_boost_duration_ms = self.reader.u32()?;
        entry.tuning.level_two_ground_force = self.reader.f32()?;
        entry.tuning.ground_pull_strength = self.reader.f32()?;
        entry.tuning.ground_pull_downforce = self.reader.f32()?;
        entry.tuning.ground_pull_reach = self.reader.f32()?;
        entry.tuning.ground_pull_by_distance = self.curve()?;
        entry.tuning.ground_pull_by_speed = self.curve()?;
        entry.tuning.effect_duration_ms = self.reader.u32()?;
        entry.tuning.level_air_control_delay_ms = self.reader.u32()?;
        entry.tuning.level_thrust = self.curve()?;
        self.reader.skip(4)?;
        entry.tuning.level_start_push = self.reader.f32()?;
        entry.tuning.level_two_model_scale = self.reader.f32()?;
        self.reader.skip(2 * 4)?;
        entry.tuning.level_start_push_ms = self.reader.u32()?;
        self.reader.skip(4)?;
        self.node(entry, Target::Other)?;
        self.reader.skip(4)?;
        entry.tuning.level_brake = self.curve()?;
        entry.tuning.ground_push_by_distance = self.curve()?;
        self.skip_curves(1)?;
        self.reader.skip(4)?;
        entry.tuning.level_two_air_force = self.reader.f32()?;
        entry.tuning.ground_push_by_vertical_speed = self.curve()?;
        entry.tuning.ground_push_by_forward_speed = self.curve()?;
        entry.tuning.level_two_down_reach = self.reader.f32()?;
        entry.tuning.level_two_inverted_force_scale = self.reader.f32()?;
        entry.tuning.ground_push_by_time = self.curve()?;
        entry.tuning.level_side_slip = self.curve()?;
        entry.tuning.level_lateral_damping = self.curve()?;
        entry.tuning.boost_visual_fade_ms = self.reader.u32()?;
        entry.tuning.ground_roll_by_speed = self.curve()?;
        entry.tuning.ground_roll_by_time = self.curve()?;
        entry.tuning.hover_water_fraction = self.reader.f32()?;
        entry.tuning.ground_pull_water_scale = self.reader.f32()?;
        Ok(())
    }

    pub(super) fn contact_impact(&mut self, entry: &mut Entry) -> Result<()> {
        self.version(4)?;
        entry.tuning.contact_impact_timer_enabled = self.reader.u32()?;
        entry.tuning.contact_impact_limit_ms = self.reader.u32()?;
        entry.tuning.contact_impact_duration_by_speed = self.curve()?;
        entry.tuning.contact_impact_thrust_by_speed = self.curve()?;
        entry.tuning.hover_forces_enabled = self.reader.u32()?;
        self.reader.skip(2 * 4)?;
        self.skip_curves(3)?;
        Ok(())
    }

    pub(super) fn water(&mut self, entry: &mut Entry) -> Result<()> {
        self.version(11)?;
        entry.tuning.water_angular_drag = self.curve()?;
        self.reader.skip(3 * 4)?;
        self.node(entry, Target::Other)?;
        self.reader.skip(3 * 4)?;
        entry.tuning.water_enabled = self.reader.u32()?;
        self.node(entry, Target::Other)?;
        entry.tuning.water_yaw_by_steering = self.curve()?;
        self.reader.skip(2 * 4)?;
        self.node(entry, Target::Other)?;
        entry.tuning.water_lift_by_heading = self.curve()?;
        self.node(entry, Target::Other)?;
        entry.tuning.water_lift_by_speed = self.curve()?;
        entry.tuning.water_lift_by_vertical_speed = self.curve()?;
        entry.tuning.water_wheel_drag = self.curve()?;
        entry.tuning.water_lateral_force = self.curve()?;
        entry.tuning.water_righting_enabled = self.reader.u32()?;
        entry.tuning.immersion_rise_ms = self.reader.u32()?;
        entry.tuning.water_transition_ms = self.reader.u32()?;
        entry.tuning.water_righting_by_tilt = self.curve()?;
        entry.tuning.water_exit_righting_by_rate = self.curve()?;
        entry.tuning.wet_grip = self.curve()?;
        entry.tuning.immersion_rise_rate = self.reader.f32()?;
        entry.tuning.water_drag_immersion_power = self.reader.f32()?;
        entry.tuning.wet_brake = self.curve()?;
        self.node(entry, Target::Other)?;
        self.node(entry, Target::Other)?;
        entry.tuning.immersion_drain_by_speed = self.curve()?;
        entry.tuning.buoyancy_fraction_power = self.reader.f32()?;
        entry.tuning.water_exit_righting_ms = self.reader.u32()?;
        Ok(())
    }
}
