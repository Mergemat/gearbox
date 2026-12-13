use anyhow::{Result, bail, ensure};

use super::{Archive, Entry, Target, WATER_MODEL};

impl Archive<'_> {
    pub(super) fn chunk(&mut self, id: u32, entry: &mut Entry) -> Result<()> {
        match id {
            0x090eb000 => {
                self.id()?;
                self.node(entry, Target::Other)?;
                self.reader.skip(4)?;
            }
            0x090eb001 | 0x090ed035 | 0x090ed03b | 0x090ed03c | 0x090ed042 | 0x090ed043 | 0x090ed047
            | 0x090ed05f | 0x090ed066 | 0x090ed078 => self.reader.skip(4)?,
            0x090ed000 => {
                self.reader.skip(4)?;
                entry.tuning.steering_angle_constant = self.reader.f32()?;
                entry.tuning.steering_angle_speed_scale = self.reader.f32()?;
                entry.tuning.forward_speed_limit = self.reader.f32()?;
                entry.tuning.suspension_stiffness = self.reader.f32()?;
                entry.tuning.suspension_damping = self.reader.f32()?;
                entry.tuning.suspension_grip_upper_length = self.reader.f32()?;
                entry.tuning.suspension_grip_lower_length = self.reader.f32()?;
                entry.tuning.suspension_rest_length = self.reader.f32()?;
                self.reader.skip(3 * 4)?;
            }
            0x090ed001 => self.id()?,
            0x090ed002 => {
                entry.tuning.mass = self.reader.f32()?;
                entry.tuning.longitudinal_balance = self.reader.f32()?;
                entry.tuning.center_height_offset = self.reader.f32()?;
            }
            0x090ed005 => {
                entry.tuning.ground_gravity = self.reader.f32()?;
                entry.tuning.air_gravity = entry.tuning.ground_gravity;
            }
            0x090ed007 => entry.tuning.steering_rate = self.reader.f32()?,
            0x090ed009 => entry.tuning.brake_constant = self.reader.f32()?,
            0x090ed00b => {
                entry.tuning.inertia_mass = self.reader.f32()?;
                entry.tuning.inertia_half.x = self.reader.f32()?;
                entry.tuning.inertia_half.y = self.reader.f32()?;
                entry.tuning.inertia_half.z = self.reader.f32()?;
            }
            0x090ed00d => entry.tuning.wheel_surface = self.reader.u32()? as u8,
            0x090ed00e => entry.tuning.suspension_kind = self.reader.u32()?,
            0x090ed010 => {
                entry.tuning.model_kind = self.reader.u32()?;
                entry.tuning.lateral_torque_scale = self.reader.f32()?;
            }
            0x090ed013 => self.reader.skip(12 * 4)?,
            0x090ed014 | 0x090ed039 | 0x090ed03a | 0x090ed041 => self.reader.skip(2 * 4)?,
            0x090ed017 => self.reader.skip(8 * 4)?,
            0x090ed018 => {
                entry.tuning.air_linear_drag = self.reader.f32()?;
                entry.tuning.angular_drag_linear = self.reader.f32()?;
                entry.tuning.angular_drag_quadratic = self.reader.f32()?;
            }
            0x090ed01d => {
                entry.tuning.air_gravity = self.reader.f32()?;
                entry.tuning.thrust_pitch_offset = self.reader.f32()?;
            }
            0x090ed01f | 0x090ed07d | 0x090ed084 => self.reader.skip(3 * 4)?,
            0x090ed020 => self.reader.skip(4 * 4)?,
            0x090ed023 => {
                entry.tuning.impulse_angular_blend = self.reader.f32()?;
                entry.tuning.steering_full_response_speed = self.reader.f32()?;
            }
            0x090ed026 => {
                entry.tuning.grip_slope_lower = self.reader.f32()?;
                entry.tuning.grip_slope_upper = self.reader.f32()?;
                entry.tuning.thrust_slope_lower = self.reader.f32()?;
                entry.tuning.thrust_slope_upper = self.reader.f32()?;
            }
            0x090ed027 => {
                entry.tuning.slipping_steering_scale = self.reader.f32()?;
                entry.tuning.grip_excess_blend = self.reader.f32()?;
            }
            0x090ed02e => {
                entry.tuning.steering_thrust_loss_scale = self.reader.f32()?;
                self.reader.skip(4)?;
            }
            0x090ed031 => {
                entry.tuning.speed_limit_force = self.reader.f32()?;
                entry.tuning.longitudinal_force_feedback = self.reader.f32()?;
            }
            0x090ed033 => entry.tuning.max_angular_velocity = self.reader.f32()?,
            0x090ed034 => entry.tuning.impulse_speed_squared_limit = self.reader.f32()?,
            0x090ed03e => entry.tuning.body_contact_drag_ms = self.reader.u32()?,
            0x090ed044 => entry.tuning.slip_thrust_demand_scale = self.reader.f32()?,
            0x090ed04d => entry.tuning.force_feedback_threshold = self.reader.f32()?,
            0x090ed04e => {
                entry.tuning.force_feedback_pitch_scale = self.reader.f32()?;
                entry.tuning.force_feedback_roll_scale = self.reader.f32()?;
            }
            0x090ed051 => entry.tuning.pivot_arm_grip_scale = self.reader.f32()?,
            0x090ed053 => entry.tuning.pivot_radial_damping = self.reader.f32()?,
            0x090ed056 => {
                entry.tuning.rpm_pivot_rate = self.reader.f32()?;
                entry.tuning.rpm_air_acceleration = self.reader.f32()?;
                entry.tuning.rpm_air_deceleration = self.reader.f32()?;
            }
            0x090ed05c => {
                entry.tuning.reverse_brake_slipping_cap = self.reader.f32()?;
                entry.tuning.reverse_brake_gripping_cap = self.reader.f32()?;
            }
            0x090ed062 => entry.tuning.special_grip_yaw_scale = self.reader.f32()?,
            0x090ed063 => entry.tuning.special_grip_steering_scale = self.reader.f32()?,
            0x090ed064 => entry.tuning.special_grip_yaw_damping = self.reader.f32()?,
            0x090ed065 => entry.tuning.special_grip_lateral_scale = self.reader.f32()?,
            0x090ed06a => {
                entry.tuning.maximum_speed = self.reader.f32()?;
                entry.tuning.reverse_selection_speed = self.reader.f32()?;
            }
            0x090ed06e => entry.tuning.suspension_anchor_offset = self.reader.f32()?,
            0x090ed072 => {
                self.reader.skip(3 * 4)?;
                entry.tuning.drive_selector = self.reader.u32()?;
            }
            0x090ed085 => {
                entry.tuning.pipe_side_contact_enabled = self.reader.u32()?;
                self.reader.skip(4)?;
                entry.tuning.contact_volume_bottom = self.reader.f32()?;
                entry.tuning.contact_volume_top = self.reader.f32()?;
                entry.tuning.contact_volume_half_width = self.reader.f32()?;
                entry.tuning.contact_volume_half_depth = self.reader.f32()?;
            }
            0x090ed086 => {
                self.reader.skip(4)?;
                entry.tuning.contact_volume_inner_scale = self.reader.f32()?;
            }
            0x090ed088 => entry.tuning.substep_distance = self.reader.f32()?,
            0x090ed089 => {
                self.version(10)?;
                entry.tuning.adhesion_downforce = self.curve()?;
                self.reader.skip(17 * 4)?;
                self.skip_curves(3)?;
            }
            0x090ed08a => {
                self.version(8)?;
                self.reader.skip(4 * 4)?;
                self.skip_curves(6)?;
                self.reader.skip(4)?;
                self.skip_curves(1)?;
                self.reader.skip(4)?;
            }
            0x090ed08b => self.impact_and_adhesion(entry)?,
            0x090ed08c => {
                self.version(1)?;
                self.reader.skip(5 * 4)?;
            }
            0x090ed08d => {
                self.version(6)?;
                self.reader.skip(7 * 4)?;
            }
            0x090ed08e => {
                self.version(4)?;
                self.node_array(entry, true)?;
                self.node_array(entry, true)?;
                self.node(entry, Target::Other)?;
                self.node(entry, Target::Other)?;
                self.node_array(entry, false)?;
            }
            0x090ed094 => self.turbo(entry)?,
            0x090ed095 => self.air_control(entry)?,
            0x090ed096 => self.gearbox(entry)?,
            0x090ed097 => self.friction(entry)?,
            0x090ed098 => {
                self.version(2)?;
                self.reader.skip(9 * 4)?;
            }
            0x090ed099 | 0x090ed09a => {
                self.version(0)?;
                self.node(entry, Target::Other)?;
            }
            0x090ed09b => self.jump_and_control(entry)?,
            0x090ed09c => {
                self.version(21)?;
                self.skip_curves(3)?;
                self.reader.skip(2 * 4)?;
                self.node(entry, Target::Other)?;
                self.node(entry, Target::Other)?;
                self.node(entry, Target::Other)?;
                self.skip_curves(4)?;
                self.reader.skip(4)?;
                self.node(entry, Target::Other)?;
                self.reader.skip(4)?;
                self.skip_curves(1)?;
                self.reader.skip(5 * 4)?;
                self.skip_curves(2)?;
                self.reader.skip(2 * 4)?;
                self.skip_curves(4)?;
                self.reader.skip(2 * 4)?;
                self.skip_curves(1)?;
                self.reader.skip(4)?;
            }
            0x090ed09d => self.water_reference(entry)?,
            WATER_MODEL => self.water_model(entry)?,
            0x090ed09e => {
                self.version(8)?;
                self.reader.skip(8 * 4)?;
                self.skip_curves(2)?;
                self.reader.skip(3 * 4)?;
            }
            0x090ed09f => {
                self.version(14)?;
                self.skip_curves(1)?;
                self.reader.skip(4 * 4)?;
                self.skip_curves(2)?;
                self.reader.skip(7 * 4)?;
                self.skip_curves(1)?;
                self.reader.skip(4)?;
                self.skip_curves(2)?;
                self.reader.skip(11 * 4)?;
                self.skip_curves(2)?;
                self.reader.skip(6 * 4)?;
            }
            0x090ed0a0 => self.bumper(entry)?,
            0x090ed0a1 => {
                self.version(2)?;
                self.skip_curves(2)?;
                self.reader.skip(2 * 4)?;
                self.skip_curves(2)?;
                self.reader.skip(5 * 4)?;
                self.skip_curves(1)?;
            }
            0x090ed0a2 => {
                self.version(2)?;
                self.skip_curves(12)?;
            }
            0x090ed0a3 => self.grip(entry)?,
            0x090ed0a4 => self.power(entry)?,
            0x090ed0a5 => self.hover(entry)?,
            0x090ed0a6 => self.yaw(entry)?,
            0x090ed0a7 => self.boost(entry)?,
            0x090ed0a8 => self.drag(entry)?,
            0x090ed0a9 => self.contact_impact(entry)?,
            0x090ed0aa => {
                self.version(0)?;
                entry.tuning.pipe_side_angle = self.reader.f32()?;
            }
            0x090ed0ab => {
                self.version(1)?;
                entry.tuning.slow_start_enabled = self.reader.u32()?;
                entry.tuning.slow_start_release_ms = self.reader.u32()?;
                entry.tuning.slow_start_speed_limit = self.reader.f32()?;
                entry.tuning.slow_start_boost = self.curve()?;
            }
            0x090ed0ac => {
                self.version(0)?;
                self.reader.skip(4)?;
            }
            0x090ed0ad => self.water(entry)?,
            0x090ed0ae => {
                self.version(2)?;
                entry.tuning.special_contact_depth_enabled = self.reader.u32()?;
                entry.tuning.special_contact_depth_by_speed = self.curve()?;
                self.reader.skip(4)?;
            }
            0x090ed0af => self.steering_and_pivot(entry)?,
            0x090ed0b0 => {
                let version = self.reader.u32()?;
                ensure!(version <= 1, "car transform tuning version {version}");
                entry.tuning.transform_suspension_length = self.reader.f32()?;
                if version >= 1 {
                    entry.tuning.transform_height_offset = self.reader.f32()?;
                }
            }
            _ => bail!("unsupported tuning chunk {id:08x}"),
        }
        Ok(())
    }
}
