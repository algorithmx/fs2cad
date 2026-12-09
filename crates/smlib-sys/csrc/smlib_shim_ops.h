// SPDX-License-Identifier: MIT
// M1.4 geometry-ops shim entry points: face sweeps, tapered extrusions, wire
// bodies (splines, helices, extracted edges) and connected-lump separation.
//
// This header is deliberately separate from smlib_shim.h so parallel stages
// never contend on that chokepoint file. All functions follow the same
// contract as smlib_shim.h: single-threaded use after sm_init_context(),
// every entry point catches all C++ exceptions and returns a status code
// (SM_SHIM_SUCCESS on success), and output breps are owned by the caller.

#ifndef FS2CAD_SMLIB_SHIM_OPS_H
#define FS2CAD_SMLIB_SHIM_OPS_H

#include "smlib_shim.h"

#ifdef __cplusplus
extern "C" {
#endif

// Sweep the boundary loops of face `face_idx` of `brep` along `dir` by
// `distance` (signed: a negative distance sweeps against `dir`). With
// `cap_ends` nonzero the result is capped into a solid where the loops close.
// The source brep is not modified.
int32_t sm_face_linear_sweep(
    const SmShimBrep* brep,
    uint32_t face_idx,
    const double dir[3],
    double distance,
    int32_t cap_ends,
    SmShimBrep** out_brep);

// Sweep the curves of the edges of `brep` at `edge_indices` along `dir` by
// `distance` (signed). With `cap_ends` nonzero closed loops are capped into
// solids; open curves sweep into sheets either way. The source brep is not
// modified.
int32_t sm_sweep_edges(
    const SmShimBrep* brep,
    const uint32_t* edge_indices,
    uint32_t edge_count,
    const double dir[3],
    double distance,
    int32_t cap_ends,
    SmShimBrep** out_brep);

// Taper (draft) extrude coplanar curves along +Z by `height` (negative sweeps
// -Z). A positive `draft_deg` narrows the section along the sweep direction,
// a negative one widens it; the profile stays neutral at its own plane.
// `cap_ends` nonzero caps both ends where the loops close.
int32_t sm_taper_extrude(
    const SmShimCurveInput* curves,
    uint32_t num_curves,
    double height,
    double draft_deg,
    int32_t cap_ends,
    SmShimBrep** out_brep);

// Interpolating cubic 3D spline through `point_count` points as a wire body.
// `parameters` (strictly increasing, `point_count` entries), and the end
// derivatives may be null. A spline whose first and last points coincide is
// closed and the derivatives are ignored.
int32_t sm_create_wire_spline(
    const double* points,
    uint32_t point_count,
    const double* parameters,
    const double* start_derivative,
    const double* end_derivative,
    SmShimBrep** out_brep);

// Helical (or, with `radius_end` != `radius_start`, conical/spiral) wire body
// along +Z: starts at `origin` + `radius_start` * X, winds `num_turns`
// revolutions over `height`, ending at radius `radius_end`.
// `right_handed` nonzero winds counterclockwise seen from +Z looking down
// (a right-hand screw advancing along +Z).
int32_t sm_create_helix(
    const double origin[3],
    double height,
    double radius_start,
    double radius_end,
    double num_turns,
    int32_t right_handed,
    double tolerance,
    SmShimBrep** out_brep);

// Copy the edges of `brep` at `edge_indices` (positions in the edge list of
// the current topology) into new wire bodies, one per group of edges joined
// through shared vertices. Fails when more than two of the selected edges
// meet at a vertex. `out_breps` receives up to `max_out` breps; `out_count`
// receives the number of groups (which may exceed `max_out`, in which case
// the call fails with SM_SHIM_ERR_INVALID_INPUT after reporting the count).
int32_t sm_extract_wires(
    const SmShimBrep* brep,
    const uint32_t* edge_indices,
    uint32_t edge_count,
    SmShimBrep** out_breps,
    uint32_t max_out,
    uint32_t* out_count);

// Split `brep` into one new brep per connected group of its geometry: faces
// joined through shared edges form one group; in a face-less (wire) brep,
// edges joined through shared vertices do. `brep` itself is not modified;
// every returned brep is a copy that keeps the source entities' attributes.
// A brep of a single group yields exactly one brep. `out_breps` receives up
// to `max_out` breps and `out_count` the number of groups; if the count
// exceeds `max_out` the call fails with SM_SHIM_ERR_INVALID_INPUT.
int32_t sm_brep_split_lumps(
    const SmShimBrep* brep,
    SmShimBrep** out_breps,
    uint32_t max_out,
    uint32_t* out_count);

#ifdef __cplusplus
}
#endif

#endif // FS2CAD_SMLIB_SHIM_OPS_H
