//! Raw FFI declarations for `csrc/shim_eval.cpp` (evaluations: curve/surface
//! definitions, frames, closest points, distances, moments).

#![allow(non_camel_case_types)]

use crate::SmShimBrep;

pub const SM_EVAL_VERTEX: u32 = 0;
pub const SM_EVAL_EDGE: u32 = 1;
pub const SM_EVAL_FACE: u32 = 2;
pub const SM_EVAL_BODY: u32 = 3;

#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct SmShimCurveDef {
    pub kind: u32,
    pub degree: u32,
    pub is_rational: u8,
    pub is_periodic: u8,
    pub is_closed: u8,
    pub _pad0: u8,
    pub origin: [f64; 3],
    pub x_axis: [f64; 3],
    pub y_axis: [f64; 3],
    pub normal: [f64; 3],
    pub radius: f64,
    pub radius2: f64,
    pub control_count: u32,
    pub knot_count: u32,
    pub control_points: *mut f64,
    pub weights: *mut f64,
    pub knots: *mut f64,
}

impl Default for SmShimCurveDef {
    fn default() -> Self {
        Self {
            kind: 0,
            degree: 0,
            is_rational: 0,
            is_periodic: 0,
            is_closed: 0,
            _pad0: 0,
            origin: [0.0; 3],
            x_axis: [0.0; 3],
            y_axis: [0.0; 3],
            normal: [0.0; 3],
            radius: 0.0,
            radius2: 0.0,
            control_count: 0,
            knot_count: 0,
            control_points: std::ptr::null_mut(),
            weights: std::ptr::null_mut(),
            knots: std::ptr::null_mut(),
        }
    }
}

#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct SmShimSurfaceDef {
    pub kind: u32,
    pub is_rational: u8,
    pub is_u_periodic: u8,
    pub is_v_periodic: u8,
    pub _pad0: u8,
    pub u_degree: u32,
    pub v_degree: u32,
    pub origin: [f64; 3],
    pub x_axis: [f64; 3],
    pub y_axis: [f64; 3],
    pub normal: [f64; 3],
    pub param0: f64,
    pub param1: f64,
    pub axis_origin: [f64; 3],
    pub axis_direction: [f64; 3],
    pub u_count: u32,
    pub v_count: u32,
    pub u_knot_count: u32,
    pub v_knot_count: u32,
    pub control_points: *mut f64,
    pub weights: *mut f64,
    pub u_knots: *mut f64,
    pub v_knots: *mut f64,
}

impl Default for SmShimSurfaceDef {
    fn default() -> Self {
        Self {
            kind: 0,
            is_rational: 0,
            is_u_periodic: 0,
            is_v_periodic: 0,
            _pad0: 0,
            u_degree: 0,
            v_degree: 0,
            origin: [0.0; 3],
            x_axis: [0.0; 3],
            y_axis: [0.0; 3],
            normal: [0.0; 3],
            param0: 0.0,
            param1: 0.0,
            axis_origin: [0.0; 3],
            axis_direction: [0.0; 3],
            u_count: 0,
            v_count: 0,
            u_knot_count: 0,
            v_knot_count: 0,
            control_points: std::ptr::null_mut(),
            weights: std::ptr::null_mut(),
            u_knots: std::ptr::null_mut(),
            v_knots: std::ptr::null_mut(),
        }
    }
}

extern "C" {
    pub fn sm_eval_curve_definition(
        brep: *mut SmShimBrep,
        edge_idx: u32,
        out_def: *mut SmShimCurveDef,
    ) -> i32;
    pub fn sm_eval_curve_definition_free(def: *mut SmShimCurveDef);
    pub fn sm_eval_surface_definition(
        brep: *mut SmShimBrep,
        face_idx: u32,
        out_def: *mut SmShimSurfaceDef,
    ) -> i32;
    pub fn sm_eval_surface_definition_free(def: *mut SmShimSurfaceDef);

    pub fn sm_eval_edge_length(
        brep: *mut SmShimBrep,
        edge_idx: u32,
        accuracy: f64,
        out_length: *mut f64,
    ) -> i32;
    pub fn sm_eval_edge_bbox(
        brep: *mut SmShimBrep,
        edge_idx: u32,
        tight: i32,
        out_min: *mut f64,
        out_max: *mut f64,
    ) -> i32;
    pub fn sm_eval_edge_eval(
        brep: *mut SmShimBrep,
        edge_idx: u32,
        params: *const f64,
        count: u32,
        arc_length: i32,
        face_idx: i32,
        out_points: *mut f64,
        out_tangents: *mut f64,
    ) -> i32;
    pub fn sm_eval_edge_frames(
        brep: *mut SmShimBrep,
        edge_idx: u32,
        params: *const f64,
        count: u32,
        arc_length: i32,
        face_idx: i32,
        out_points: *mut f64,
        out_tangents: *mut f64,
        out_normals: *mut f64,
        out_binormals: *mut f64,
        out_curvatures: *mut f64,
    ) -> i32;
    pub fn sm_eval_edge_closest(
        brep: *mut SmShimBrep,
        edge_idx: u32,
        point: *const f64,
        arc_length: i32,
        out_point: *mut f64,
        out_param: *mut f64,
        out_distance: *mut f64,
    ) -> i32;
    pub fn sm_eval_edge_moments(
        brep: *mut SmShimBrep,
        edge_idx: u32,
        accuracy: f64,
        out_length: *mut f64,
        out_centroid: *mut f64,
        out_inertia: *mut f64,
    ) -> i32;

    pub fn sm_eval_face_uv_domain(brep: *mut SmShimBrep, face_idx: u32, out: *mut f64) -> i32;
    pub fn sm_eval_face_eval(
        brep: *mut SmShimBrep,
        face_idx: u32,
        uvs: *const f64,
        count: u32,
        out_points: *mut f64,
        out_normals: *mut f64,
        out_xdirs: *mut f64,
    ) -> i32;
    pub fn sm_eval_face_classify(
        brep: *mut SmShimBrep,
        face_idx: u32,
        uv: *const f64,
        out_classification: *mut i32,
    ) -> i32;
    pub fn sm_eval_face_normal_at(
        brep: *mut SmShimBrep,
        face_idx: u32,
        point: *const f64,
        out_normal: *mut f64,
    ) -> i32;
    pub fn sm_eval_face_closest(
        brep: *mut SmShimBrep,
        face_idx: u32,
        point: *const f64,
        extend: i32,
        out_point: *mut f64,
        out_uv: *mut f64,
        out_distance: *mut f64,
    ) -> i32;
    pub fn sm_eval_brep_closest(
        brep: *mut SmShimBrep,
        point: *const f64,
        out_point: *mut f64,
        out_distance: *mut f64,
    ) -> i32;
    pub fn sm_eval_face_moments(
        brep: *mut SmShimBrep,
        face_idx: u32,
        accuracy: f64,
        out_area: *mut f64,
        out_centroid: *mut f64,
        out_inertia: *mut f64,
    ) -> i32;

    pub fn sm_eval_entity_distance(
        brep_a: *mut SmShimBrep,
        kind_a: u32,
        idx_a: u32,
        brep_b: *mut SmShimBrep,
        kind_b: u32,
        idx_b: u32,
        maximum: i32,
        extend_a: i32,
        extend_b: i32,
        out_point_a: *mut f64,
        out_param_a: *mut f64,
        out_point_b: *mut f64,
        out_param_b: *mut f64,
        out_distance: *mut f64,
    ) -> i32;
}
