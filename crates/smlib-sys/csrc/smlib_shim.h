// SPDX-License-Identifier: MIT
// Thin, exception-safe extern "C" shim over NVIDIA SMLib and SM_API.

#ifndef FS2CAD_SMLIB_SHIM_H
#define FS2CAD_SMLIB_SHIM_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

// Status codes aligned with SMLib SmMessages.h plus shim-specific negative codes.
#define SM_SHIM_SUCCESS               1000
#define SM_SHIM_ERR                   1001
#define SM_SHIM_ERR_OUT_OF_MEMORY     1002
#define SM_SHIM_ERR_UNKNOWN           1003
#define SM_SHIM_ERR_FATAL             1004
#define SM_SHIM_ERR_ASSERT_FAILURE    1005
#define SM_SHIM_ERR_NULL_POINTER      1006
#define SM_SHIM_ERR_INVALID_INPUT     1007
#define SM_SHIM_ERR_OUTSIDE_DOMAIN    1020
#define SM_SHIM_ERR_NOT_IN_TOLERANCE  1021
#define SM_SHIM_ERR_NOT_CONVERGING    1022
#define SM_SHIM_ERR_CPP_EXCEPTION    -1000
#define SM_SHIM_ERR_NOT_INITIALIZED  -1001

// Tag attribute ID reserved for FS2CAD entity tracking (SM_AI_USER_1 + 1).
#define SM_SHIM_TAG_ATTR_ID          10001UL

typedef enum SmShimSurfaceKind {
    SM_SURF_UNKNOWN  = 0,
    SM_SURF_PLANE    = 1,
    SM_SURF_CYLINDER = 2,
    SM_SURF_CONE     = 3,
    SM_SURF_SPHERE   = 4,
    SM_SURF_TORUS    = 5,
    SM_SURF_BSPLINE  = 6,
    SM_SURF_OTHER    = 7,
    SM_SURF_EXTRUDED = 8,
    SM_SURF_REVOLVED = 9
} SmShimSurfaceKind;

typedef enum SmShimCurveKind {
    SM_CURVE_UNKNOWN = 0,
    SM_CURVE_LINE    = 1,
    SM_CURVE_CIRCLE  = 2,
    SM_CURVE_ELLIPSE = 3,
    SM_CURVE_BSPLINE = 4,
    SM_CURVE_OTHER   = 5
} SmShimCurveKind;

typedef enum SmShimCurveInputKind {
    SM_CURVE_INPUT_LINE        = 0,
    SM_CURVE_INPUT_CIRCLE_ARC  = 1,
    SM_CURVE_INPUT_ELLIPSE_ARC = 2,
    SM_CURVE_INPUT_FIT_SPLINE  = 3
} SmShimCurveInputKind;

typedef struct SmShimCurveInput {
    uint32_t kind;
    uint32_t point_count;   // FIT_SPLINE: number of xyz triples in points
    double   p0[3];         // LINE: start; CIRCLE_ARC/ELLIPSE_ARC: center
    double   p1[3];         // LINE: end;   CIRCLE_ARC/ELLIPSE_ARC: x_axis
    double   y_axis[3];     // CIRCLE_ARC/ELLIPSE_ARC: y_axis
    double   radius;        // CIRCLE_ARC: radius; ELLIPSE_ARC: x radius
    double   start_deg;     // CIRCLE_ARC/ELLIPSE_ARC: start angle in degrees
    double   end_deg;       // CIRCLE_ARC/ELLIPSE_ARC: end angle in degrees
    double   radius2;       // ELLIPSE_ARC: y radius
    const double* points;             // FIT_SPLINE: xyz triples, borrowed for the call
    const double* parameters;         // FIT_SPLINE: optional point_count parameters
    const double* start_derivative;   // FIT_SPLINE: optional xyz derivative
    const double* end_derivative;     // FIT_SPLINE: optional xyz derivative
} SmShimCurveInput;

typedef struct SmShimBrep SmShimBrep;

typedef struct SmShimMassProperties {
    double area;
    double volume;
    double mass;
    double centroid[3];
    double moments_of_inertia[3];
    double products_of_inertia[3];
} SmShimMassProperties;

typedef struct SmShimBBox {
    double min[3];
    double max[3];
} SmShimBBox;

typedef struct SmShimFaceInfo {
    uint32_t index;
    uint32_t surface_kind;
    uint8_t  orientation_same;
    uint8_t  has_tag;
    uint8_t  is_planar;
    uint8_t  _pad0;
    uint32_t _pad1;
    int64_t  tag;
    double   area;
    double   origin[3];
    double   x_axis[3];
    double   y_axis[3];
    double   normal[3];
    double   param0;
    double   param1;
    double   bbox_min[3];
    double   bbox_max[3];
    uint32_t loop_count;
    uint32_t edge_ref_offset;
    uint32_t edge_ref_count;
    uint32_t _pad2;
} SmShimFaceInfo;

typedef struct SmShimEdgeInfo {
    uint32_t index;
    uint32_t curve_kind;
    uint8_t  is_closed;
    uint8_t  is_seam;
    uint8_t  is_manifold;
    uint8_t  is_wire;
    uint8_t  is_lamina;
    uint8_t  has_tag;
    uint8_t  _pad0[2];
    int64_t  tag;
    uint32_t start_vertex;
    uint32_t end_vertex;
    double   start_point[3];
    double   end_point[3];
    double   mid_point[3];
    double   mid_tangent[3];
    double   length;
    double   param_min;
    double   param_max;
    uint32_t adj_face_offset;
    uint32_t adj_face_count;
    uint32_t edgeuse_count;
    uint32_t _pad1;
} SmShimEdgeInfo;

typedef struct SmShimVertexInfo {
    uint32_t index;
    uint8_t  has_tag;
    uint8_t  is_on_pole;
    uint8_t  is_on_seam;
    uint8_t  _pad0;
    int64_t  tag;
    double   point[3];
    uint32_t inc_edge_offset;
    uint32_t inc_edge_count;
} SmShimVertexInfo;

typedef struct SmShimTopoSnapshot {
    uint32_t          face_count;
    uint32_t          edge_count;
    uint32_t          vertex_count;
    uint32_t          is_manifold_solid;
    SmShimFaceInfo*   faces;
    SmShimEdgeInfo*   edges;
    SmShimVertexInfo* vertices;
    uint32_t*         face_edge_indices;
    uint32_t          face_edge_index_count;
    uint32_t*         edge_face_indices;
    uint32_t          edge_face_index_count;
    uint32_t*         vertex_edge_indices;
    uint32_t          vertex_edge_index_count;
} SmShimTopoSnapshot;

typedef struct SmShimTessParams {
    double chord_height_tol;
    double curve_angle_tol_deg;
    double surface_angle_tol_deg;
    double max_edge_length;
    double max_aspect_ratio;
} SmShimTessParams;

typedef struct SmShimTriMesh {
    uint32_t  vertex_count;
    uint32_t  triangle_count;
    double*   positions;
    double*   normals;
    uint32_t* indices;
    uint32_t* face_ids;
} SmShimTriMesh;

// 1. Context & error trail
int32_t sm_init_context(void);
const char* sm_last_error_message(void);

// 2. Lifecycle
void sm_brep_free(SmShimBrep* brep);
int32_t sm_brep_copy(const SmShimBrep* src, SmShimBrep** out_copy);

// 3. Primitives
int32_t sm_create_box(const double origin[3], double dx, double dy, double dz, SmShimBrep** out_brep);
int32_t sm_create_cylinder(const double origin[3], double radius, double height, SmShimBrep** out_brep);
int32_t sm_create_sphere(const double center[3], double radius, SmShimBrep** out_brep);
int32_t sm_create_plane_sheet(
    const double origin[3],
    const double x_axis[3],
    const double y_axis[3],
    double width,
    double height,
    SmShimBrep** out_brep
);

// 4. Planar faces & sweeps
int32_t sm_create_planar_face_from_loops(
    const uint32_t* loop_curve_counts,
    uint32_t num_loops,
    const SmShimCurveInput* curves,
    SmShimBrep** out_brep
);
int32_t sm_linear_sweep(
    const SmShimCurveInput* curves,
    uint32_t num_curves,
    const double dir[3],
    double distance,
    int32_t cap_ends,
    SmShimBrep** out_brep
);

// 5. Booleans (respecting SMLib operand-1 in-place mutation & operand-2 deletion on success)
int32_t sm_boolean_union(SmShimBrep* target, SmShimBrep* tool, int32_t* out_tool_consumed, SmShimBrep** out_result);
int32_t sm_boolean_difference(SmShimBrep* target, SmShimBrep* tool, int32_t* out_tool_consumed, SmShimBrep** out_result);
int32_t sm_boolean_intersection(SmShimBrep* target, SmShimBrep* tool, int32_t* out_tool_consumed, SmShimBrep** out_result);

// 6. Constant-radius circular fillet of selected edges (indices into the brep's
// current edge list, as sm_brep_inspect reports it). Mutates the brep in place;
// on failure it may be partially modified (M0.5: the caller keeps a rescue copy).
int32_t sm_fillet_edges(SmShimBrep* brep, const uint32_t* edge_indices, uint32_t edge_count, double radius);

// 7. Transforms (row-major 4x4 column-vector affine matrix M: p' = M * p)
int32_t sm_brep_transform(SmShimBrep* brep, const double matrix_row_major_4x4[16]);

// 8. Measurements & validity
int32_t sm_brep_mass_properties(const SmShimBrep* brep, double relative_accuracy, SmShimMassProperties* out_props);
int32_t sm_brep_volume(const SmShimBrep* brep, double relative_accuracy, double* out_volume);
int32_t sm_brep_area(SmShimBrep* brep, double relative_accuracy, double* out_area);
int32_t sm_brep_bbox(const SmShimBrep* brep, int32_t tight, SmShimBBox* out_bbox);
int32_t sm_brep_is_manifold(const SmShimBrep* brep, int32_t* out_is_manifold);

// 9. Topology inspection snapshot
int32_t sm_brep_inspect(SmShimBrep* brep, int32_t include_face_areas, SmShimTopoSnapshot* out_snapshot);
void sm_topo_snapshot_free(SmShimTopoSnapshot* snapshot);

// 10. Persistent SmLongAttribute entity tags
int32_t sm_face_set_tag(SmShimBrep* brep, uint32_t face_idx, int64_t tag);
int32_t sm_face_get_tag(const SmShimBrep* brep, uint32_t face_idx, int32_t* out_has_tag, int64_t* out_tag);
int32_t sm_edge_set_tag(SmShimBrep* brep, uint32_t edge_idx, int64_t tag);
int32_t sm_edge_get_tag(const SmShimBrep* brep, uint32_t edge_idx, int32_t* out_has_tag, int64_t* out_tag);
int32_t sm_vertex_set_tag(SmShimBrep* brep, uint32_t vertex_idx, int64_t tag);
int32_t sm_vertex_get_tag(const SmShimBrep* brep, uint32_t vertex_idx, int32_t* out_has_tag, int64_t* out_tag);

// 11. Tessellation & .smb I/O
int32_t sm_brep_tessellate(SmShimBrep* brep, const SmShimTessParams* params, SmShimTriMesh* out_mesh);
void sm_tri_mesh_free(SmShimTriMesh* mesh);
int32_t sm_brep_save_smb(const SmShimBrep* brep, const char* path, int32_t ascii);
int32_t sm_brep_load_smb(const char* path, int32_t ascii, int32_t rebuild_uv_trims, SmShimBrep** out_brep);

#ifdef __cplusplus
}
#endif

#endif // FS2CAD_SMLIB_SHIM_H
