//! Safe Rust bindings and binary wire helpers for the Blood `libgearbox.a` staticlib.

use std::cell::Cell;
use std::ffi::CStr;
use std::os::raw::c_char;

use anyhow::{Result, bail};

struct BloodThreadGuard;

impl BloodThreadGuard {
    fn enter() -> Self {
        unsafe {
            let _ = blood_thread_enter();
        }
        Self
    }
}

impl Drop for BloodThreadGuard {
    fn drop(&mut self) {
        unsafe {
            blood_thread_leave();
        }
    }
}

thread_local! {
    static THREAD_ENTERED: Cell<bool> = const { Cell::new(false) };
    static THREAD_GUARD: BloodThreadGuard = BloodThreadGuard::enter();
}

#[cold]
fn enter_thread_slow() {
    THREAD_GUARD.with(|_| {});
    THREAD_ENTERED.with(|c| c.set(true));
}

/// Ensures the current OS thread is registered with the Blood runtime before calling into `libgearbox.a`.
#[inline]
pub fn ensure_thread() {
    if !THREAD_ENTERED.with(|c| c.get()) {
        enter_thread_slow();
    }
}

/// Checks whether the immediately preceding Blood FFI call trapped on this thread.
#[inline]
pub fn check_trap() -> Result<()> {
    let code = unsafe { blood_last_trap_code() };
    if code == 0 {
        return Ok(());
    }
    let ptr = unsafe { blood_last_trap_msg() };
    let msg = if ptr.is_null() {
        format!("Blood runtime trap (code {code})")
    } else {
        unsafe { CStr::from_ptr(ptr) }.to_string_lossy().into_owned()
    };
    bail!("Blood trap ({code}): {msg}")
}

/// Copies and frees a Blood byte-buffer handle.
pub fn take_buf(handle: u64) -> Vec<u8> {
    if handle == 0 {
        return Vec::new();
    }
    ensure_thread();
    unsafe {
        let len = gb_buf_len(handle) as usize;
        let mut out = Vec::with_capacity(len);
        if len > 0 {
            let copied = gb_buf_copy(handle, out.as_mut_ptr(), len) as usize;
            out.set_len(copied.min(len));
        }
        gb_buf_drop(handle);
        out
    }
}

/// Copies and frees a Blood UTF-8 string buffer handle.
pub fn take_string(handle: u64) -> String {
    String::from_utf8_lossy(&take_buf(handle)).into_owned()
}

/// Converts a Blood error handle (and any Blood trap) into an `anyhow::Error`.
pub fn take_err(err_handle: u64, fallback: &str) -> anyhow::Error {
    if let Err(trap) = check_trap() {
        if err_handle != 0 {
            unsafe { gb_buf_drop(err_handle) };
        }
        return trap;
    }
    if err_handle != 0 {
        anyhow::anyhow!("{}", take_string(err_handle))
    } else {
        anyhow::anyhow!("{fallback}")
    }
}

/// Compact little-endian binary reader matching `ffi.BinReader` / `ffi.write_*`.
pub struct BinReader<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> BinReader<'a> {
    pub fn new(data: &'a [u8]) -> Self {
        Self { data, pos: 0 }
    }

    pub fn u8(&mut self) -> Result<u8> {
        let b = *self.data.get(self.pos).ok_or_else(|| anyhow::anyhow!("unexpected eof"))?;
        self.pos += 1;
        Ok(b)
    }

    pub fn bool(&mut self) -> Result<bool> {
        Ok(self.u8()? != 0)
    }

    pub fn u32(&mut self) -> Result<u32> {
        let end = self.pos + 4;
        let slice = self.data.get(self.pos..end).ok_or_else(|| anyhow::anyhow!("unexpected eof"))?;
        self.pos = end;
        Ok(u32::from_le_bytes(slice.try_into().unwrap()))
    }

    pub fn i32(&mut self) -> Result<i32> {
        Ok(self.u32()? as i32)
    }

    pub fn u64(&mut self) -> Result<u64> {
        let end = self.pos + 8;
        let slice = self.data.get(self.pos..end).ok_or_else(|| anyhow::anyhow!("unexpected eof"))?;
        self.pos = end;
        Ok(u64::from_le_bytes(slice.try_into().unwrap()))
    }

    pub fn f32(&mut self) -> Result<f32> {
        Ok(f32::from_bits(self.u32()?))
    }

    pub fn f64(&mut self) -> Result<f64> {
        Ok(f64::from_bits(self.u64()?))
    }

    pub fn bytes(&mut self) -> Result<Vec<u8>> {
        let n = self.u32()? as usize;
        let end = self.pos + n;
        let slice = self.data.get(self.pos..end).ok_or_else(|| anyhow::anyhow!("unexpected eof"))?;
        self.pos = end;
        Ok(slice.to_vec())
    }

    pub fn string(&mut self) -> Result<String> {
        Ok(String::from_utf8_lossy(&self.bytes()?).into_owned())
    }

    pub fn opt_string(&mut self) -> Result<Option<String>> {
        if self.bool()? { Ok(Some(self.string()?)) } else { Ok(None) }
    }
}

/// Compact little-endian binary writer matching `ffi.BinReader`.
#[derive(Default)]
pub struct BinWriter {
    pub buf: Vec<u8>,
}

impl BinWriter {
    pub fn new() -> Self {
        Self { buf: Vec::new() }
    }

    pub fn u8(&mut self, v: u8) {
        self.buf.push(v);
    }

    pub fn bool(&mut self, v: bool) {
        self.buf.push(u8::from(v));
    }

    pub fn u32(&mut self, v: u32) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    pub fn i32(&mut self, v: i32) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    pub fn u64(&mut self, v: u64) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    pub fn f32(&mut self, v: f32) {
        self.buf.extend_from_slice(&v.to_bits().to_le_bytes());
    }

    pub fn f64(&mut self, v: f64) {
        self.buf.extend_from_slice(&v.to_bits().to_le_bytes());
    }

    pub fn str(&mut self, s: &str) {
        let b = s.as_bytes();
        self.u32(b.len() as u32);
        self.buf.extend_from_slice(b);
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct GbBody {
    pub rot: [f32; 9],
    pub pos: [f32; 3],
    pub quat: [f32; 4],
    pub vel: [f32; 3],
    pub ang_vel: [f32; 3],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct GbWheelFrame {
    pub contact: u8,
    pub material: u8,
    pub pad0: u16,
    pub spin: f32,
    pub steer: f32,
    pub position: [f32; 3],
    pub travel: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct GbFrame {
    pub race_ms: i32,
    pub model: u8,
    pub has_finish: u8,
    pub has_last_crossing: u8,
    pub pad0: u8,
    pub waypoints: u16,
    pub effects: u16,
    pub finish: u32,
    pub last_crossing_waypoint: u32,
    pub last_crossing_ms: u32,
    pub body: [f32; 22],
    pub wheels: [GbWheelFrame; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct GbNetWheel {
    pub contact: u8,
    pub material: u8,
    pub slipping: u8,
    pub pad0: u8,
    pub slip: f32,
    pub suspension_length: f32,
    pub steering_angle: f32,
    pub spin: f32,
    pub suspension_rate: f32,
    pub drive_coefficient: f32,
    pub effect_level: f32,
    pub contact_normal: [f32; 3],
    pub wheel_layer: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct GbNetState {
    pub body: GbBody,
    pub vehicle_pos: [f32; 3],
    pub clock_now: u32,
    pub race_ms: i32,
    pub rpm: f32,
    pub gear: u8,
    pub model_choice: u8,
    pub car_id: u8,
    pub turbo_active: u8,
    pub boost_level: u8,
    pub effect_cut: u8,
    pub effect_flag_8: u8,
    pub effect_flag_4: u8,
    pub effect_flag_16: u8,
    pub forced_speed_active: u8,
    pub gearbox_state: u8,
    pub reversing: u8,
    pub drift_direction: i8,
    pub drift_yaw_state: i8,
    pub slip_armed: u8,
    pub in_water: u8,
    pub special_grip_blend_active: u8,
    pub body_contact: u8,
    pub pad0: u16,
    pub suspension_rest_length: f32,
    pub turbo_end: u32,
    pub turbo_duration_ms: u32,
    pub level_power_scale: f32,
    pub level_power: f32,
    pub level_power_base: f32,
    pub steering: f32,
    pub shift_remaining: f32,
    pub grip_meter: f32,
    pub special_grip_blend: f32,
    pub drift_thrust_scale: f32,
    pub immersion: f32,
    pub forced_speed: f32,
    pub steering_scale: f32,
    pub grip_scale: f32,
    pub vehicle_effect_speed_scale: f32,
    pub gravity_effect_scale: f32,
    pub drift_release_begin: u32,
    pub drift_thrust_begin: u32,
    pub thrust_boost_until: u32,
    pub brake_history_count: u32,
    pub controls_steer: f32,
    pub controls_gas: f32,
    pub controls_brake: f32,
    pub ground_pull_duration_ms: u32,
    pub boost_last_contact: u32,
    pub frozen_until: u32,
    pub respawn_count: u32,
    pub wheels: [GbNetWheel; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct GbRayHit {
    pub fraction: f32,
    pub normal: [f32; 3],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct GbPickHit {
    pub point: [f32; 3],
    pub normal: [f32; 3],
    pub surface: u8,
    pub gameplay: u8,
    pub material: u16,
    pub item: u64,
    pub triangle: u32,
    pub fraction: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct GbObservation {
    pub speed: f32,
    pub slip: f32,
    pub pitch: f32,
    pub wheels: [u8; 4],
    pub body_contact: u8,
    pub wall_contact: u8,
    pub pad0: [u8; 2],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct GbControls {
    pub gas: f32,
    pub brake: f32,
    pub steer: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct GbInputState {
    pub bits: u32,
    pub axes: [f32; 4],
    pub shorts: [u16; 2],
    pub buttons: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct GbPlaceCar {
    pub rot: [f32; 9],
    pub pos: [f32; 3],
    pub vel: [f32; 3],
    pub ang_vel: [f32; 3],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct GbPosePlace {
    pub pos: [f32; 3],
    pub rot: [f32; 4],
    pub vel: [f32; 3],
    pub ang_vel: [f32; 3],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct GbPose12 {
    pub m: [f32; 12],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct GbBounds6 {
    pub b: [f32; 6],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct GbBody22 {
    pub values: [f32; 22],
}

unsafe extern "C" {
    pub fn blood_thread_enter() -> i32;
    pub fn blood_thread_leave();
    pub fn blood_last_trap_code() -> i32;
    pub fn blood_last_trap_msg() -> *const c_char;

    // Buffers
    pub fn gb_buf_len(handle: u64) -> u64;
    pub fn gb_buf_copy(handle: u64, dst_ptr: *mut u8, dst_len: usize) -> u64;
    pub fn gb_buf_drop(handle: u64);

    // GBX
    pub fn gb_map_parse(ptr: *const u8, len: usize, err_out: *mut u64) -> u64;
    pub fn gb_map_drop(handle: u64);
    pub fn gb_map_info_bin(handle: u64, err_out: *mut u64) -> u64;
    pub fn gb_map_author_ghost_record(map_handle: u64, err_out: *mut u64) -> u64;
    pub fn gb_map_header_read_bin(ptr: *const u8, len: usize, err_out: *mut u64) -> u64;
    pub fn gb_replay_parse(ptr: *const u8, len: usize, err_out: *mut u64) -> u64;
    pub fn gb_replay_drop(handle: u64);
    pub fn gb_replay_info_bin(handle: u64, err_out: *mut u64) -> u64;
    pub fn gb_unpack_parse_head(
        ptr: *const u8,
        len: usize,
        found_out: *mut bool,
        class_id_out: *mut u32,
        body_start_out: *mut u64,
        err_out: *mut u64,
    ) -> bool;

    // Packs
    pub fn gb_install_locate(
        given_ptr: *const u8,
        given_len: usize,
        has_given: bool,
        origin_out: *mut u8,
        err_out: *mut u64,
    ) -> u64;
    pub fn gb_install_at(
        path_ptr: *const u8,
        path_len: usize,
        origin: u8,
        origin_out: *mut u8,
        err_out: *mut u64,
    ) -> u64;
    pub fn gb_install_detect(found_out: *mut bool) -> u64;
    pub fn gb_install_save(
        packs_ptr: *const u8,
        packs_len: usize,
        origin: u8,
        err_out: *mut u64,
    ) -> u64;
    pub fn gb_install_data_dir() -> u64;
    pub fn gb_install_cache_dir() -> u64;
    pub fn gb_install_maps_dirs(packs_ptr: *const u8, packs_len: usize, has_game: bool) -> u64;
    pub fn gb_packset_open(dir_ptr: *const u8, dir_len: usize, err_out: *mut u64) -> u64;
    pub fn gb_packset_drop(handle: u64);
    pub fn gb_packset_read_path(
        handle: u64,
        path_ptr: *const u8,
        path_len: usize,
        err_out: *mut u64,
    ) -> u64;
    pub fn gb_catalog_cached(packset_h: u64, err_out: *mut u64) -> u64;
    pub fn gb_catalog_drop(handle: u64);
    pub fn gb_assets_from_catalog(cat_h: u64, err_out: *mut u64) -> u64;
    pub fn gb_assets_drop(handle: u64);
    pub fn gb_visual_cache_new(packset_h: u64, err_out: *mut u64) -> u64;
    pub fn gb_visual_cache_drop(handle: u64);
    pub fn gb_visual_scene_bin(map_h: u64, assets_h: u64, cache_h: u64, err_out: *mut u64) -> u64;
    pub fn gb_visual_car_bin(cache_h: u64, car_id: u8, err_out: *mut u64) -> u64;
    pub fn gb_visual_cache_snapshot_bin(cache_h: u64, err_out: *mut u64) -> u64;
    pub fn gb_visual_texture_rgba8(
        cache_h: u64,
        tex_id: u64,
        w_out: *mut u32,
        h_out: *mut u32,
        err_out: *mut u64,
    ) -> u64;

    // World & Engine
    pub fn gb_map_stem(path_ptr: *const u8, path_len: usize, found_out: *mut bool) -> u64;
    pub fn gb_clock_new(
        t0: i32,
        start_out: *mut u32,
        now_out: *mut u32,
        race_ms_out: *mut i32,
    ) -> bool;
    pub fn gb_prepared_new(map_h: u64, packset_h: u64, err_out: *mut u64) -> u64;
    pub fn gb_prepared_drop(handle: u64);
    pub fn gb_prepared_open(
        prep_h: u64,
        t0: i32,
        has_seed: bool,
        seed: u32,
        car_id: i32,
        err_out: *mut u64,
    ) -> u64;
    pub fn gb_world_open_file(
        map_ptr: *const u8,
        map_len: usize,
        packs_ptr: *const u8,
        packs_len: usize,
        t0: i32,
        has_seed: bool,
        seed: u32,
        car_id: i32,
        err_out: *mut u64,
    ) -> u64;
    pub fn gb_session_clone(sess_h: u64) -> u64;
    pub fn gb_session_drop(sess_h: u64);
    pub fn gb_session_save(sess_h: u64) -> u64;
    pub fn gb_savestate_drop(save_h: u64);
    pub fn gb_savestate_id(save_h: u64) -> u64;
    pub fn gb_session_restore(sess_h: u64, save_h: u64) -> bool;
    pub fn gb_session_step(sess_h: u64, gas: f32, brake: f32, steer: f32) -> bool;
    pub fn gb_session_step_applied(sess_h: u64, gas: f32, brake: f32, steer: f32) -> bool;
    pub fn gb_session_step_with_input(
        sess_h: u64,
        gas: f32,
        brake: f32,
        steer: f32,
        input: *const GbInputState,
    ) -> bool;
    pub fn gb_session_step_applied_with_input(
        sess_h: u64,
        gas: f32,
        brake: f32,
        steer: f32,
        input: *const GbInputState,
    ) -> bool;
    pub fn gb_session_respawn(sess_h: u64, standing: bool) -> bool;
    pub fn gb_session_place_car(sess_h: u64, arg: *const GbPlaceCar, reset_contacts: bool) -> bool;
    pub fn gb_session_set_seed(sess_h: u64, has_seed: bool, seed: u32) -> bool;
    pub fn gb_session_get_seed(sess_h: u64, has_seed_out: *mut bool) -> u32;
    pub fn gb_session_race_ms(sess_h: u64) -> i32;
    pub fn gb_session_clock_now(sess_h: u64) -> u32;
    pub fn gb_session_applied(sess_h: u64, out: *mut GbControls) -> bool;
    pub fn gb_session_input(sess_h: u64, out: *mut GbInputState) -> bool;
    pub fn gb_session_initial_pose(sess_h: u64, out: *mut GbPose12) -> bool;
    pub fn gb_session_body(sess_h: u64, out: *mut GbBody) -> bool;
    pub fn gb_session_frame(sess_h: u64, out: *mut GbFrame) -> bool;
    pub fn gb_session_net_state(sess_h: u64, out: *mut GbNetState) -> bool;
    pub fn gb_session_raycast(
        sess_h: u64,
        ox: f32,
        oy: f32,
        oz: f32,
        dx: f32,
        dy: f32,
        dz: f32,
        layers: u32,
        lists: u32,
        out: *mut GbRayHit,
    ) -> bool;
    pub fn gb_session_pick_static(
        sess_h: u64,
        ox: f32,
        oy: f32,
        oz: f32,
        dx: f32,
        dy: f32,
        dz: f32,
        out: *mut GbPickHit,
    ) -> bool;
    pub fn gb_session_static_triangles_bin(sess_h: u64) -> u64;
    pub fn gb_session_shape_triangles_bin(sess_h: u64, shape_id: u32) -> u64;
    pub fn gb_session_static_bounds(sess_h: u64, out: *mut GbBounds6) -> bool;
    pub fn gb_session_static_triangles_in_aabb_bin(
        sess_h: u64,
        cx: f32,
        cy: f32,
        cz: f32,
        hx: f32,
        hy: f32,
        hz: f32,
    ) -> u64;
    pub fn gb_session_static_items_bin(sess_h: u64) -> u64;
    pub fn gb_session_effect_triggers_bin(sess_h: u64) -> u64;
    pub fn gb_session_waypoint_order(sess_h: u64, waypoint: u32, found_out: *mut bool) -> u32;
    pub fn gb_session_race_bin(sess_h: u64) -> u64;

    // Run, Trace & Search
    pub fn gb_run_parse_bin(ptr: *const u8, len: usize, err_out: *mut u64) -> u64;
    pub fn gb_run_format_str(ptr: *const u8, len: usize, err_out: *mut u64) -> u64;
    pub fn gb_record_read(path_ptr: *const u8, path_len: usize, err_out: *mut u64) -> u64;
    pub fn gb_record_from_replay(replay_h: u64, err_out: *mut u64) -> u64;
    pub fn gb_record_drop(rec_h: u64);
    pub fn gb_record_info_bin(rec_h: u64, err_out: *mut u64) -> u64;
    pub fn gb_record_open(rec_h: u64, map_h: u64, packset_h: u64, err_out: *mut u64) -> u64;
    pub fn gb_record_applied_bin(rec_h: u64, map_h: u64, packset_h: u64, err_out: *mut u64)
    -> u64;
    pub fn gb_record_step(rec_h: u64, sess_h: u64, tick: u64) -> bool;
    pub fn gb_trace_read_bin(path_ptr: *const u8, path_len: usize, err_out: *mut u64) -> u64;
    pub fn gb_trace_session_state_bin(sess_h: u64) -> u64;
    pub fn gb_search_gates_bin(sess_h: u64, err_out: *mut u64) -> u64;
    pub fn gb_search_pose_place(
        sess_h: u64,
        arg: *const GbPosePlace,
        reset_contacts: bool,
        err_out: *mut u64,
    ) -> bool;
    pub fn gb_search_trick_observe(
        sess_h: u64,
        body_in: *const GbBody22,
        out: *mut GbObservation,
    ) -> bool;
    pub fn gb_search_default_threads() -> u64;
    pub fn gb_search_track_cells_build(sess_h: u64, cell: f32, clearance: i32) -> u64;
    pub fn gb_search_track_cells_build_tris(
        tris_ptr: *const u8,
        tris_len: usize,
        cell: f32,
        clearance: i32,
    ) -> u64;
    pub fn gb_search_track_cells_clone(h: u64) -> u64;
    pub fn gb_search_track_cells_drop(h: u64);
    pub fn gb_search_track_cells_len(h: u64) -> u64;
    pub fn gb_search_goal_field_for_goal(
        cells_h: u64,
        goal_ptr: *const u8,
        goal_len: usize,
        prev_h: u64,
        err_out: *mut u64,
    ) -> u64;
    pub fn gb_search_goal_field_drop(h: u64);
    pub fn gb_search_goal_field_distance_within(
        gf_h: u64,
        cells_h: u64,
        px: f32,
        py: f32,
        pz: f32,
        reach: i32,
        found_out: *mut bool,
    ) -> f64;
    pub fn gb_search_track_fields_from_goals(
        cells_h: u64,
        goal_handles_ptr: *const u8,
        goal_handles_len: usize,
        reach: i32,
    ) -> u64;
    pub fn gb_search_track_fields_build(
        cells_h: u64,
        goals_ptr: *const u8,
        goals_len: usize,
        err_out: *mut u64,
    ) -> u64;
    pub fn gb_search_track_fields_drop(h: u64);
    pub fn gb_search_driver_along_new(pts_ptr: *const u8, pts_len: usize, look: f32) -> u64;
    pub fn gb_search_driver_drop(h: u64);
    pub fn gb_search_driver_controls(
        h: u64,
        body_in: *const GbBody22,
        goal: u64,
        out: *mut GbControls,
    ) -> bool;
    pub fn gb_search_judge_bin(
        sess_h: u64,
        fields_h: u64,
        req_ptr: *const u8,
        req_len: usize,
        err_out: *mut u64,
    ) -> u64;
    pub fn gb_search_optimize_bin(
        origin_sess_h: u64,
        origin_save_h: u64,
        fields_h: u64,
        req_ptr: *const u8,
        req_len: usize,
        threads: u64,
        seed: u64,
        has_limit: bool,
        limit: u64,
        cb_fp: u64,
        cb_ctx: u64,
        err_out: *mut u64,
    ) -> u64;
    pub fn gb_search_sweep_bin(
        origin_sess_h: u64,
        origin_save_h: u64,
        req_ptr: *const u8,
        req_len: usize,
        threads: u64,
        cb_fp: u64,
        cb_ctx: u64,
        err_out: *mut u64,
    ) -> u64;
}
