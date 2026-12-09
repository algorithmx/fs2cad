//! Raw FFI declarations for `csrc/shim_ops.cpp` (M1.4 geometry ops).
//!
//! Same safety contract as the root module: every entry point catches all
//! C++ exceptions, returns a status code, and hands out owned `SmShimBrep`
//! handles. See `csrc/smlib_shim_ops.h` for the per-function contracts.

use crate::SmShimBrep;

extern "C" {
    pub fn sm_face_linear_sweep(
        brep: *const SmShimBrep,
        face_idx: u32,
        dir: *const f64,
        distance: f64,
        cap_ends: i32,
        out_brep: *mut *mut SmShimBrep,
    ) -> i32;

    pub fn sm_sweep_edges(
        brep: *const SmShimBrep,
        edge_indices: *const u32,
        edge_count: u32,
        dir: *const f64,
        distance: f64,
        cap_ends: i32,
        out_brep: *mut *mut SmShimBrep,
    ) -> i32;

    pub fn sm_taper_extrude(
        curves: *const crate::SmShimCurveInput,
        num_curves: u32,
        height: f64,
        draft_deg: f64,
        cap_ends: i32,
        out_brep: *mut *mut SmShimBrep,
    ) -> i32;

    pub fn sm_create_wire_spline(
        points: *const f64,
        point_count: u32,
        parameters: *const f64,
        start_derivative: *const f64,
        end_derivative: *const f64,
        out_brep: *mut *mut SmShimBrep,
    ) -> i32;

    pub fn sm_create_helix(
        origin: *const f64,
        height: f64,
        radius_start: f64,
        radius_end: f64,
        num_turns: f64,
        right_handed: i32,
        tolerance: f64,
        out_brep: *mut *mut SmShimBrep,
    ) -> i32;

    pub fn sm_extract_wires(
        brep: *const SmShimBrep,
        edge_indices: *const u32,
        edge_count: u32,
        out_breps: *mut *mut SmShimBrep,
        max_out: u32,
        out_count: *mut u32,
    ) -> i32;

    pub fn sm_brep_split_lumps(
        brep: *const SmShimBrep,
        out_breps: *mut *mut SmShimBrep,
        max_out: u32,
        out_count: *mut u32,
    ) -> i32;
}
