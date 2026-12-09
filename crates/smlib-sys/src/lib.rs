//! `smlib-sys` — raw `extern "C"` FFI bindings to `SMLib` + `SM_API`.
//!
//! The build compiles `usd-brep/source/SMLib/src/*.cpp`,
//! `usd-brep/source/SM_API/src/*.cpp`, `csrc/smlib_shim.cpp`, and every
//! `csrc/shim_*.cpp` module standalone (C++17, `-ffp-contract=off`, no
//! OpenUSD/Python/TBB).
//!
//! Safety invariants (see `AGENTS.md` §4):
//! - Every `extern "C"` entrypoint catches all C++ exceptions (`try / catch (...)`).
//! - `sm_init_context()` (`SmApiCreateContext()`) must run single-threaded.
//! - Raw `SmFace*` / `SmEdge*` / `SmVertex*` pointers are never exposed across FFI.

#![allow(non_camel_case_types)]

pub mod eval;
pub mod ops;

use std::os::raw::c_char;

pub const SM_SHIM_SUCCESS: i32 = 1000;
pub const SM_SHIM_ERR: i32 = 1001;
pub const SM_SHIM_ERR_OUT_OF_MEMORY: i32 = 1002;
pub const SM_SHIM_ERR_UNKNOWN: i32 = 1003;
pub const SM_SHIM_ERR_FATAL: i32 = 1004;
pub const SM_SHIM_ERR_ASSERT_FAILURE: i32 = 1005;
pub const SM_SHIM_ERR_NULL_POINTER: i32 = 1006;
pub const SM_SHIM_ERR_INVALID_INPUT: i32 = 1007;
pub const SM_SHIM_ERR_OUTSIDE_DOMAIN: i32 = 1020;
pub const SM_SHIM_ERR_NOT_IN_TOLERANCE: i32 = 1021;
pub const SM_SHIM_ERR_NOT_CONVERGING: i32 = 1022;
pub const SM_SHIM_ERR_CPP_EXCEPTION: i32 = -1000;
pub const SM_SHIM_ERR_NOT_INITIALIZED: i32 = -1001;

pub const SM_SHIM_TAG_ATTR_ID: u64 = 10001;

pub const SM_SURF_UNKNOWN: u32 = 0;
pub const SM_SURF_PLANE: u32 = 1;
pub const SM_SURF_CYLINDER: u32 = 2;
pub const SM_SURF_CONE: u32 = 3;
pub const SM_SURF_SPHERE: u32 = 4;
pub const SM_SURF_TORUS: u32 = 5;
pub const SM_SURF_BSPLINE: u32 = 6;
pub const SM_SURF_OTHER: u32 = 7;
pub const SM_SURF_EXTRUDED: u32 = 8;
pub const SM_SURF_REVOLVED: u32 = 9;

pub const SM_CURVE_UNKNOWN: u32 = 0;
pub const SM_CURVE_LINE: u32 = 1;
pub const SM_CURVE_CIRCLE: u32 = 2;
pub const SM_CURVE_ELLIPSE: u32 = 3;
pub const SM_CURVE_BSPLINE: u32 = 4;
pub const SM_CURVE_OTHER: u32 = 5;

pub const SM_CURVE_INPUT_LINE: u32 = 0;
pub const SM_CURVE_INPUT_CIRCLE_ARC: u32 = 1;
pub const SM_CURVE_INPUT_ELLIPSE_ARC: u32 = 2;
pub const SM_CURVE_INPUT_FIT_SPLINE: u32 = 3;

#[repr(C)]
pub struct SmShimBrep {
    _private: [u8; 0],
}

#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct SmShimCurveInput {
    pub kind: u32,
    pub point_count: u32,
    pub p0: [f64; 3],
    pub p1: [f64; 3],
    pub y_axis: [f64; 3],
    pub radius: f64,
    pub start_deg: f64,
    pub end_deg: f64,
    pub radius2: f64,
    pub points: *const f64,
    pub parameters: *const f64,
    pub start_derivative: *const f64,
    pub end_derivative: *const f64,
}

#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct SmShimMassProperties {
    pub area: f64,
    pub volume: f64,
    pub mass: f64,
    pub centroid: [f64; 3],
    pub moments_of_inertia: [f64; 3],
    pub products_of_inertia: [f64; 3],
}

#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct SmShimBBox {
    pub min: [f64; 3],
    pub max: [f64; 3],
}

#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct SmShimFaceInfo {
    pub index: u32,
    pub surface_kind: u32,
    pub orientation_same: u8,
    pub has_tag: u8,
    pub is_planar: u8,
    pub _pad0: u8,
    pub _pad1: u32,
    pub tag: i64,
    pub area: f64,
    pub origin: [f64; 3],
    pub x_axis: [f64; 3],
    pub y_axis: [f64; 3],
    pub normal: [f64; 3],
    pub param0: f64,
    pub param1: f64,
    pub bbox_min: [f64; 3],
    pub bbox_max: [f64; 3],
    pub loop_count: u32,
    pub edge_ref_offset: u32,
    pub edge_ref_count: u32,
    pub _pad2: u32,
}

#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct SmShimEdgeInfo {
    pub index: u32,
    pub curve_kind: u32,
    pub is_closed: u8,
    pub is_seam: u8,
    pub is_manifold: u8,
    pub is_wire: u8,
    pub is_lamina: u8,
    pub has_tag: u8,
    pub _pad0: [u8; 2],
    pub tag: i64,
    pub start_vertex: u32,
    pub end_vertex: u32,
    pub start_point: [f64; 3],
    pub end_point: [f64; 3],
    pub mid_point: [f64; 3],
    pub mid_tangent: [f64; 3],
    pub length: f64,
    pub param_min: f64,
    pub param_max: f64,
    pub adj_face_offset: u32,
    pub adj_face_count: u32,
    pub edgeuse_count: u32,
    pub _pad1: u32,
}

#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct SmShimVertexInfo {
    pub index: u32,
    pub has_tag: u8,
    pub is_on_pole: u8,
    pub is_on_seam: u8,
    pub _pad0: u8,
    pub tag: i64,
    pub point: [f64; 3],
    pub inc_edge_offset: u32,
    pub inc_edge_count: u32,
}

#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct SmShimTopoSnapshot {
    pub face_count: u32,
    pub edge_count: u32,
    pub vertex_count: u32,
    pub is_manifold_solid: u32,
    pub faces: *mut SmShimFaceInfo,
    pub edges: *mut SmShimEdgeInfo,
    pub vertices: *mut SmShimVertexInfo,
    pub face_edge_indices: *mut u32,
    pub face_edge_index_count: u32,
    pub edge_face_indices: *mut u32,
    pub edge_face_index_count: u32,
    pub vertex_edge_indices: *mut u32,
    pub vertex_edge_index_count: u32,
}

impl Default for SmShimTopoSnapshot {
    fn default() -> Self {
        Self {
            face_count: 0,
            edge_count: 0,
            vertex_count: 0,
            is_manifold_solid: 0,
            faces: std::ptr::null_mut(),
            edges: std::ptr::null_mut(),
            vertices: std::ptr::null_mut(),
            face_edge_indices: std::ptr::null_mut(),
            face_edge_index_count: 0,
            edge_face_indices: std::ptr::null_mut(),
            edge_face_index_count: 0,
            vertex_edge_indices: std::ptr::null_mut(),
            vertex_edge_index_count: 0,
        }
    }
}

#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct SmShimTessParams {
    pub chord_height_tol: f64,
    pub curve_angle_tol_deg: f64,
    pub surface_angle_tol_deg: f64,
    pub max_edge_length: f64,
    pub max_aspect_ratio: f64,
}

impl Default for SmShimTessParams {
    fn default() -> Self {
        Self {
            chord_height_tol: 0.0,
            curve_angle_tol_deg: 25.0,
            surface_angle_tol_deg: 25.0,
            max_edge_length: 0.0,
            max_aspect_ratio: 0.0,
        }
    }
}

#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct SmShimTriMesh {
    pub vertex_count: u32,
    pub triangle_count: u32,
    pub positions: *mut f64,
    pub normals: *mut f64,
    pub indices: *mut u32,
    pub face_ids: *mut u32,
}

impl Default for SmShimTriMesh {
    fn default() -> Self {
        Self {
            vertex_count: 0,
            triangle_count: 0,
            positions: std::ptr::null_mut(),
            normals: std::ptr::null_mut(),
            indices: std::ptr::null_mut(),
            face_ids: std::ptr::null_mut(),
        }
    }
}

extern "C" {
    pub fn sm_init_context() -> i32;
    pub fn sm_last_error_message() -> *const c_char;

    pub fn sm_brep_free(brep: *mut SmShimBrep);
    pub fn sm_brep_copy(src: *const SmShimBrep, out_copy: *mut *mut SmShimBrep) -> i32;

    pub fn sm_create_box(
        origin: *const f64,
        dx: f64,
        dy: f64,
        dz: f64,
        out_brep: *mut *mut SmShimBrep,
    ) -> i32;
    pub fn sm_create_cylinder(
        origin: *const f64,
        radius: f64,
        height: f64,
        out_brep: *mut *mut SmShimBrep,
    ) -> i32;
    pub fn sm_create_sphere(center: *const f64, radius: f64, out_brep: *mut *mut SmShimBrep)
        -> i32;
    pub fn sm_create_plane_sheet(
        origin: *const f64,
        x_axis: *const f64,
        y_axis: *const f64,
        width: f64,
        height: f64,
        out_brep: *mut *mut SmShimBrep,
    ) -> i32;

    pub fn sm_create_planar_face_from_loops(
        loop_curve_counts: *const u32,
        num_loops: u32,
        curves: *const SmShimCurveInput,
        out_brep: *mut *mut SmShimBrep,
    ) -> i32;
    pub fn sm_linear_sweep(
        curves: *const SmShimCurveInput,
        num_curves: u32,
        dir: *const f64,
        distance: f64,
        cap_ends: i32,
        out_brep: *mut *mut SmShimBrep,
    ) -> i32;

    pub fn sm_boolean_union(
        target: *mut SmShimBrep,
        tool: *mut SmShimBrep,
        out_tool_consumed: *mut i32,
        out_result: *mut *mut SmShimBrep,
    ) -> i32;
    pub fn sm_boolean_difference(
        target: *mut SmShimBrep,
        tool: *mut SmShimBrep,
        out_tool_consumed: *mut i32,
        out_result: *mut *mut SmShimBrep,
    ) -> i32;
    pub fn sm_boolean_intersection(
        target: *mut SmShimBrep,
        tool: *mut SmShimBrep,
        out_tool_consumed: *mut i32,
        out_result: *mut *mut SmShimBrep,
    ) -> i32;

    pub fn sm_fillet_edges(
        brep: *mut SmShimBrep,
        edge_indices: *const u32,
        edge_count: u32,
        radius: f64,
    ) -> i32;

    pub fn sm_brep_transform(brep: *mut SmShimBrep, matrix_row_major_4x4: *const f64) -> i32;

    pub fn sm_brep_mass_properties(
        brep: *const SmShimBrep,
        relative_accuracy: f64,
        out_props: *mut SmShimMassProperties,
    ) -> i32;
    pub fn sm_brep_volume(
        brep: *const SmShimBrep,
        relative_accuracy: f64,
        out_volume: *mut f64,
    ) -> i32;
    pub fn sm_brep_area(brep: *mut SmShimBrep, relative_accuracy: f64, out_area: *mut f64) -> i32;
    pub fn sm_brep_bbox(brep: *const SmShimBrep, tight: i32, out_bbox: *mut SmShimBBox) -> i32;
    pub fn sm_brep_is_manifold(brep: *const SmShimBrep, out_is_manifold: *mut i32) -> i32;

    pub fn sm_brep_inspect(
        brep: *mut SmShimBrep,
        include_face_areas: i32,
        out_snapshot: *mut SmShimTopoSnapshot,
    ) -> i32;
    pub fn sm_topo_snapshot_free(snapshot: *mut SmShimTopoSnapshot);

    pub fn sm_face_set_tag(brep: *mut SmShimBrep, face_idx: u32, tag: i64) -> i32;
    pub fn sm_face_get_tag(
        brep: *const SmShimBrep,
        face_idx: u32,
        out_has_tag: *mut i32,
        out_tag: *mut i64,
    ) -> i32;
    pub fn sm_edge_set_tag(brep: *mut SmShimBrep, edge_idx: u32, tag: i64) -> i32;
    pub fn sm_edge_get_tag(
        brep: *const SmShimBrep,
        edge_idx: u32,
        out_has_tag: *mut i32,
        out_tag: *mut i64,
    ) -> i32;
    pub fn sm_vertex_set_tag(brep: *mut SmShimBrep, vertex_idx: u32, tag: i64) -> i32;
    pub fn sm_vertex_get_tag(
        brep: *const SmShimBrep,
        vertex_idx: u32,
        out_has_tag: *mut i32,
        out_tag: *mut i64,
    ) -> i32;

    pub fn sm_brep_tessellate(
        brep: *mut SmShimBrep,
        params: *const SmShimTessParams,
        out_mesh: *mut SmShimTriMesh,
    ) -> i32;
    pub fn sm_tri_mesh_free(mesh: *mut SmShimTriMesh);

    pub fn sm_brep_save_smb(brep: *const SmShimBrep, path: *const c_char, ascii: i32) -> i32;
    pub fn sm_brep_load_smb(
        path: *const c_char,
        ascii: i32,
        rebuild_uv_trims: i32,
        out_brep: *mut *mut SmShimBrep,
    ) -> i32;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn raw_smoke_box_volume() {
        unsafe {
            assert_eq!(sm_init_context(), SM_SHIM_SUCCESS);
            let origin = [0.0_f64, 0.0, 0.0];
            let mut brep: *mut SmShimBrep = std::ptr::null_mut();
            assert_eq!(
                sm_create_box(origin.as_ptr(), 10.0, 10.0, 10.0, &mut brep),
                SM_SHIM_SUCCESS
            );
            assert!(!brep.is_null());

            let mut vol = 0.0_f64;
            assert_eq!(sm_brep_volume(brep, 1e-7, &mut vol), SM_SHIM_SUCCESS);
            assert!((vol - 1000.0).abs() < 1e-6);

            sm_brep_free(brep);
        }
    }
}
