//! Thin Rust FFI bridge to the Blood `world` package (`libgearbox.a`).

use std::path::Path;

use anyhow::Result;
use gearbox_engine::Session;
use gearbox_ffi as ffi;
use gearbox_packs::assets::Car;

pub mod car {
    pub use gearbox_packs::assets::Car;
}

pub mod paths {
    use super::*;

    pub fn map_stem(path: &Path) -> Option<String> {
        ffi::ensure_thread();
        let s = path.to_string_lossy();
        let mut found = false;
        let buf_h = unsafe { ffi::gb_map_stem(s.as_ptr(), s.len(), &mut found) };
        if !found || buf_h == 0 {
            return None;
        }
        Some(ffi::take_string(buf_h))
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct OpenOptions {
    pub t0: i32,
    pub seed: Option<u32>,
    pub car: Option<Car>,
}

impl Default for OpenOptions {
    fn default() -> Self {
        Self { t0: -1500, seed: None, car: None }
    }
}

pub struct Prepared<'a> {
    handle: u64,
    _marker: std::marker::PhantomData<&'a ()>,
}

impl Drop for Prepared<'_> {
    fn drop(&mut self) {
        if self.handle != 0 {
            ffi::ensure_thread();
            unsafe { ffi::gb_prepared_drop(self.handle) };
        }
    }
}

impl<'a> Prepared<'a> {
    pub fn new(map: &'a gearbox_gbx::Map, packs: &'a gearbox_packs::packs::PackSet) -> Result<Self> {
        ffi::ensure_thread();
        let mut err = 0u64;
        let handle = unsafe { ffi::gb_prepared_new(map.handle(), packs.handle(), &mut err) };
        if handle == 0 {
            return Err(ffi::take_err(err, "preparing map world"));
        }
        Ok(Self { handle, _marker: std::marker::PhantomData })
    }

    pub fn open(&self, options: OpenOptions) -> Result<Session> {
        ffi::ensure_thread();
        let mut err = 0u64;
        let sess_h = unsafe {
            ffi::gb_prepared_open(
                self.handle,
                options.t0,
                options.seed.is_some(),
                options.seed.unwrap_or(0),
                options.car.map_or(-1, |c| c as i32),
                &mut err,
            )
        };
        if sess_h == 0 {
            return Err(ffi::take_err(err, "opening prepared session"));
        }
        Ok(Session::from_handle(sess_h))
    }
}

pub fn open_file(map: &Path, packs: &Path, options: OpenOptions) -> Result<Session> {
    ffi::ensure_thread();
    let ms = map.to_string_lossy();
    let ps = packs.to_string_lossy();
    let mut err = 0u64;
    let sess_h = unsafe {
        ffi::gb_world_open_file(
            ms.as_ptr(),
            ms.len(),
            ps.as_ptr(),
            ps.len(),
            options.t0,
            options.seed.is_some(),
            options.seed.unwrap_or(0),
            options.car.map_or(-1, |c| c as i32),
            &mut err,
        )
    };
    if sess_h == 0 {
        return Err(ffi::take_err(err, "opening map file"));
    }
    Ok(Session::from_handle(sess_h))
}
