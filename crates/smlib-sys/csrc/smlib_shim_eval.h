// SPDX-License-Identifier: MIT
// Evaluation shim: curve/surface definitions, point/tangent/curvature frames,
// closest points and entity distances, centroids and second moments.
// Kept apart from smlib_shim.h so parallel stages never touch the same header.

#ifndef FS2CAD_SMLIB_SHIM_EVAL_H
#define FS2CAD_SMLIB_SHIM_EVAL_H

#include <stdint.h>

#include "smlib_shim.h"

#ifdef __cplusplus
extern "C" {
#endif

// Entity kinds for sm_eval_entity_distance / sm_eval_point_entity.
#define SM_EVAL_VERTEX 0u
#define SM_EVAL_EDGE   1u
#define SM_EVAL_FACE   2u
#define SM_EVAL_BODY   3u

// Analytic or B-spline definition of an edge's curve. Arrays are malloc'd by
// the shim and released with sm_eval_curve_definition_free.
typedef struct SmShimCurveDef {
    uint32_t kind;            // SmShimCurveKind
    uint32_t degree;          // BSPLINE: polynomial degree
    uint8_t  is_rational;     // BSPLINE
    uint8_t  is_periodic;     // BSPLINE: closed with periodic parameterization
    uint8_t  is_closed;       // edge curve closes on itself
    uint8_t  _pad0;
    double   origin[3];       // LINE: a point; CIRCLE/ELLIPSE: center
    double   x_axis[3];       // LINE: unit direction; CIRCLE/ELLIPSE: x axis
    double   y_axis[3];       // CIRCLE/ELLIPSE: y axis
    double   normal[3];       // CIRCLE/ELLIPSE: plane normal (x cross y)
    double   radius;          // CIRCLE: radius; ELLIPSE: x radius
    double   radius2;         // ELLIPSE: y radius
    uint32_t control_count;   // BSPLINE
    uint32_t knot_count;      // BSPLINE: full knot vector length
    double*  control_points;  // BSPLINE: control_count * 3, Euclidean
    double*  weights;         // BSPLINE: control_count, NULL when not rational
    double*  knots;           // BSPLINE: knot_count
} SmShimCurveDef;

// Definition of a face's surface. Analytic kinds fill the frame and params;
// BSPLINE fills the spline data; EXTRUDED/REVOLVED fill the axis.
typedef struct SmShimSurfaceDef {
    uint32_t kind;            // SmShimSurfaceKind
    uint8_t  is_rational;     // BSPLINE
    uint8_t  is_u_periodic;   // BSPLINE
    uint8_t  is_v_periodic;   // BSPLINE
    uint8_t  _pad0;
    uint32_t u_degree;        // BSPLINE
    uint32_t v_degree;        // BSPLINE
    double   origin[3];       // analytic: frame origin (cone: base point)
    double   x_axis[3];
    double   y_axis[3];
    double   normal[3];       // plane normal / axis of revolution
    double   param0;          // CYLINDER/SPHERE: radius; CONE: base radius; TORUS: major
    double   param1;          // CONE: semi angle (degrees); TORUS: minor radius
    double   axis_origin[3];  // EXTRUDED: a point; REVOLVED: point on axis
    double   axis_direction[3]; // EXTRUDED: direction; REVOLVED: axis
    uint32_t u_count;         // BSPLINE: control points along u
    uint32_t v_count;         // BSPLINE: control points along v
    uint32_t u_knot_count;
    uint32_t v_knot_count;
    double*  control_points;  // BSPLINE: u_count * v_count * 3, Euclidean, u-major
    double*  weights;         // BSPLINE: u_count * v_count, NULL when not rational
    double*  u_knots;         // BSPLINE: u_knot_count (full vector)
    double*  v_knots;         // BSPLINE: v_knot_count (full vector)
} SmShimSurfaceDef;

// Curve/surface definitions of one edge / face (indices as sm_brep_inspect).
int32_t sm_eval_curve_definition(SmShimBrep* brep, uint32_t edge_idx, SmShimCurveDef* out_def);
void sm_eval_curve_definition_free(SmShimCurveDef* def);
int32_t sm_eval_surface_definition(SmShimBrep* brep, uint32_t face_idx, SmShimSurfaceDef* out_def);
void sm_eval_surface_definition_free(SmShimSurfaceDef* def);

// Exact edge data.
int32_t sm_eval_edge_length(SmShimBrep* brep, uint32_t edge_idx, double accuracy, double* out_length);
int32_t sm_eval_edge_bbox(SmShimBrep* brep, uint32_t edge_idx, int32_t tight,
                          double out_min[3], double out_max[3]);

// Evaluate an edge at normalized parameters in [0,1]. arc_length != 0 maps the
// parameter to a fraction of the arc length, else to the curve's parameter
// interval. face_idx >= 0 orients every tangent along that face's edgeuse
// (walking so the face stays on the left); pass -1 for the edge's own
// direction. out_points/out_tangents hold count xyz triples each.
int32_t sm_eval_edge_eval(SmShimBrep* brep, uint32_t edge_idx,
                          const double* params, uint32_t count,
                          int32_t arc_length, int32_t face_idx,
                          double* out_points, double* out_tangents);

// Frenet frames: as sm_eval_edge_eval plus unit normal, unit binormal and
// curvature (1/length) per parameter. Zero-curvature points get an arbitrary
// but deterministic normal.
int32_t sm_eval_edge_frames(SmShimBrep* brep, uint32_t edge_idx,
                            const double* params, uint32_t count,
                            int32_t arc_length, int32_t face_idx,
                            double* out_points, double* out_tangents,
                            double* out_normals, double* out_binormals,
                            double* out_curvatures);

// Closest point on an edge to a point. out_param is normalized like
// sm_eval_edge_eval's parameters (arc_length selects the same mapping).
int32_t sm_eval_edge_closest(SmShimBrep* brep, uint32_t edge_idx, const double point[3],
                             int32_t arc_length,
                             double out_point[3], double* out_param, double* out_distance);

// Length centroid and second moments of an edge about the world origin:
// out_inertia = [Ixx, Iyy, Izz, Iyz, Izx, Ixy] of the line integral with
// unit density (length units^3).
int32_t sm_eval_edge_moments(SmShimBrep* brep, uint32_t edge_idx, double accuracy,
                             double* out_length, double out_centroid[3], double out_inertia[6]);

// Face UV domain (the trimmed face's parameter box): out[0..3] = umin, umax, vmin, vmax.
int32_t sm_eval_face_uv_domain(SmShimBrep* brep, uint32_t face_idx, double out[4]);

// Evaluate a face at normalized [0,1]^2 parameters (mapped over the face's UV
// domain): points, outward unit normals and deterministic in-plane unit
// x-directions, count triples each.
int32_t sm_eval_face_eval(SmShimBrep* brep, uint32_t face_idx,
                          const double* uvs, uint32_t count,
                          double* out_points, double* out_normals, double* out_xdirs);

// Classify a normalized UV against the trimmed face: 1 inside, 2 on the
// boundary, 0 outside.
int32_t sm_eval_face_classify(SmShimBrep* brep, uint32_t face_idx, const double uv[2],
                              int32_t* out_classification);

// Outward unit normal of a face at the surface point nearest to `point`.
int32_t sm_eval_face_normal_at(SmShimBrep* brep, uint32_t face_idx, const double point[3],
                               double out_normal[3]);

// Closest point on a face. extend != 0 uses the untrimmed underlying surface.
// out_uv is normalized over the face's UV domain.
int32_t sm_eval_face_closest(SmShimBrep* brep, uint32_t face_idx, const double point[3],
                             int32_t extend,
                             double out_point[3], double out_uv[2], double* out_distance);

// Closest point on a whole brep.
int32_t sm_eval_brep_closest(SmShimBrep* brep, const double point[3],
                             double out_point[3], double* out_distance);

// Area centroid and second moments of a face about the world origin (numeric
// integration over the trimmed domain): out_inertia as in sm_eval_edge_moments
// (length units^4).
int32_t sm_eval_face_moments(SmShimBrep* brep, uint32_t face_idx, double accuracy,
                             double* out_area, double out_centroid[3], double out_inertia[6]);

// Minimum (maximum == 0) or maximum (maximum != 0) distance between two
// entities, each a (brep, kind, index) triple with kind SM_EVAL_*. extend_a /
// extend_b use the untrimmed underlying curve/surface of an edge/face side.
// out_param_* hold the normalized edge parameter or the normalized face UV of
// the attaining point (unused for vertices and bodies).
int32_t sm_eval_entity_distance(SmShimBrep* brep_a, uint32_t kind_a, uint32_t idx_a,
                                SmShimBrep* brep_b, uint32_t kind_b, uint32_t idx_b,
                                int32_t maximum, int32_t extend_a, int32_t extend_b,
                                double out_point_a[3], double out_param_a[2],
                                double out_point_b[3], double out_param_b[2],
                                double* out_distance);

#ifdef __cplusplus
}
#endif

#endif // FS2CAD_SMLIB_SHIM_EVAL_H
