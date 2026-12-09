// SPDX-License-Identifier: MIT
// M1.4 geometry-ops shim: face sweeps, tapered extrusions, wire bodies
// (splines, helices, extracted edges) and connected-lump separation.

#include "shim_internal.hpp"
#include "smlib_shim_ops.h"

#include <SmApiBrep.h>
#include <SmApiCurves.h>
#include <SmApiGeneral.h>
#include <SmBSplineCurve.h>
#include <SmContext.h>
#include <SmCurve.h>
#include <SmEdge.h>
#include <SmEdgeuse.h>
#include <SmFace.h>
#include <SmFaceuse.h>
#include <SmVertex.h>

#include <cmath>
#include <map>
#include <vector>

namespace fs2cad::shim {

// Provided by shim_curves.cpp.
bool build_orthonormal_frame(
    const double origin[3], const double x_axis[3], const double y_axis[3],
    SmAxis2Placement& out_frame);
int32_t create_curve_from_input(const SmShimCurveInput& in, SmCurve*& out_curve);
void delete_curve_array(SmTArray<SmCurve*>& curves);

namespace {

constexpr const char* kFaceSweep = "sm_face_linear_sweep";
constexpr const char* kEdgeSweep = "sm_sweep_edges";
constexpr const char* kTaper = "sm_taper_extrude";
constexpr const char* kSpline = "sm_create_wire_spline";
constexpr const char* kHelix = "sm_create_helix";
constexpr const char* kExtract = "sm_extract_wires";
constexpr const char* kSplit = "sm_brep_split_lumps";

int32_t invalid(const char* op, const char* detail) {
    return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, op, detail);
}

// The boundary curves of a face, one copy per edgeuse of its upward faceuse,
// each oriented the way the faceuse traverses it.
int32_t face_loop_curves(SmContext& ctx, SmFace* face, SmTArray<SmCurve*>& out) {
    SmFaceuse* fu = face ? face->GetUpwardFaceuse() : nullptr;
    if (!fu) {
        return SM_SHIM_ERR_INVALID_INPUT;
    }
    SmTArray<SmEdgeuse*> edgeuses;
    fu->GetEdgeuses(edgeuses);
    if (edgeuses.GetSize() == 0) {
        return SM_SHIM_ERR_INVALID_INPUT;
    }
    for (ULONG i = 0; i < edgeuses.GetSize(); ++i) {
        SmEdge* edge = edgeuses[i]->GetEdge();
        SmCurve* curve = edge ? edge->GetCurve() : nullptr;
        SmCurve* copy = nullptr;
        if (!curve || curve->Copy(ctx, copy) != SM_SUCCESS || !copy) {
            delete copy;
            return SM_SHIM_ERR;
        }
        if (edgeuses[i]->GetOrientation() == SM_OT_OPPOSITE) {
            const SmExtent1d interval = copy->GetNaturalInterval();
            SmExtent1d reversed;
            if (copy->ReverseParameterization(interval, reversed) != SM_SUCCESS) {
                delete copy;
                return SM_SHIM_ERR;
            }
        }
        out.Add(copy);
    }
    return SM_SHIM_SUCCESS;
}

// Wrap a curve the caller owns into a new one-edge wire brep. Consumes the
// curve on success only.
int32_t curve_to_wire_brep(SmContext& ctx, SmCurve* curve, SmShimBrep** out_brep) {
    SmBrep* wire = new (ctx) SmBrep();
    if (!wire) {
        return SM_SHIM_ERR_OUT_OF_MEMORY;
    }
    SmEdge* edge = nullptr;
    const SmStatus st = wire->CreateWireEdgeFromCurve(curve, curve->GetNaturalInterval(), edge);
    if (st != SM_SUCCESS || !edge) {
        delete wire;
        return (st != SM_SUCCESS) ? static_cast<int32_t>(st) : SM_SHIM_ERR;
    }
    *out_brep = from_brep(wire);
    return SM_SHIM_SUCCESS;
}

// Build one wire brep from a group of source edges. Vertices the source
// edges share stay shared in the copy, and each copied edge keeps its
// source's tag.
int32_t build_wire_from_edges(
    SmContext& ctx,
    const SmTArray<SmEdge*>& edges,
    const std::vector<uint32_t>& group,
    SmShimBrep** out_brep,
    const char* op) {
    SmBrep* wire = new (ctx) SmBrep();
    if (!wire) {
        return SM_SHIM_ERR_OUT_OF_MEMORY;
    }
    std::map<const SmVertex*, SmVertex*> welded;
    for (uint32_t at : group) {
        SmEdge* src = edges[at];
        const SmVertex* sv = src ? src->GetStartVertex() : nullptr;
        const SmVertex* ev = src ? src->GetEndVertex() : nullptr;
        if (!src || !sv || !ev || !src->GetCurve()) {
            delete wire;
            return invalid(op, "an edge of the wire has no vertices or no curve");
        }
        SmCurve* curve = nullptr;
        if (src->GetCurve()->Copy(ctx, curve) != SM_SUCCESS || !curve) {
            delete curve;
            delete wire;
            return record_custom_error(SM_SHIM_ERR, op, "an edge's curve could not be copied");
        }
        SmExtent1d interval = curve->GetNaturalInterval();
        // Run the copy from the source edge's start vertex.
        SmPoint3d at_min;
        if (curve->EvaluatePoint(interval.GetMin(), at_min) == SM_SUCCESS &&
            at_min.DistanceBetween(sv->GetPoint()) > SM_EFF_ZERO) {
            SmExtent1d reversed;
            if (curve->ReverseParameterization(interval, reversed) != SM_SUCCESS) {
                delete curve;
                delete wire;
                return record_custom_error(SM_SHIM_ERR, op, "an edge's curve could not be reversed");
            }
            interval = reversed;
        }
        SmVertex* start = nullptr;
        SmVertex* end = nullptr;
        const auto known_start = welded.find(sv);
        if (known_start != welded.end()) {
            start = known_start->second;
        }
        const auto known_end = welded.find(ev);
        if (known_end != welded.end()) {
            end = known_end->second;
        }
        SmEdge* edge = nullptr;
        SmStatus st = SM_SUCCESS;
        if (start && end) {
            st = wire->MakeWireEdge(nullptr, start, end, curve, interval, SM_OT_SAME, edge);
        } else if (start) {
            st = wire->MakeWireEdgeVertex(
                nullptr, start, curve, interval, SM_OT_SAME, ev->GetPoint(), edge, end);
            if (st == SM_SUCCESS && end) {
                welded[ev] = end;
            }
        } else if (end) {
            // Run the curve the other way, so the known vertex starts it.
            SmExtent1d reversed;
            if (curve->ReverseParameterization(interval, reversed) != SM_SUCCESS) {
                delete curve;
                delete wire;
                return record_custom_error(SM_SHIM_ERR, op, "an edge's curve could not be reversed");
            }
            interval = reversed;
            st = wire->MakeWireEdgeVertex(
                nullptr, end, curve, interval, SM_OT_SAME, sv->GetPoint(), edge, start);
            if (st == SM_SUCCESS && start) {
                welded[sv] = start;
            }
        } else {
            st = wire->CreateWireEdgeFromCurve(curve, interval, edge);
            if (st == SM_SUCCESS && edge) {
                welded[sv] = edge->GetStartVertex();
                welded[ev] = edge->GetEndVertex();
            }
        }
        if (st != SM_SUCCESS || !edge) {
            // The wire owns the curve only once its edge was made.
            if (!edge) {
                delete curve;
            }
            delete wire;
            return record_status_error(op, st != SM_SUCCESS ? st : SM_ERR);
        }
        int64_t tag = 0;
        if (get_aobject_tag(src, &tag)) {
            set_aobject_tag(edge, tag);
        }
    }
    *out_brep = from_brep(wire);
    return SM_SHIM_SUCCESS;
}

// A disjoint-set forest over `0..n`.
struct Groups {
    std::vector<uint32_t> parent;

    explicit Groups(uint32_t n) : parent(n) {
        for (uint32_t i = 0; i < n; ++i) {
            parent[i] = i;
        }
    }

    uint32_t find(uint32_t i) {
        while (parent[i] != i) {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        return i;
    }

    void join(uint32_t a, uint32_t b) {
        const uint32_t ra = find(a);
        const uint32_t rb = find(b);
        if (ra != rb) {
            // The lower index is always the root, so groups come out in the
            // order of their first member.
            if (ra < rb) {
                parent[rb] = ra;
            } else {
                parent[ra] = rb;
            }
        }
    }

    // The groups as index lists, ordered by their smallest member.
    std::vector<std::vector<uint32_t>> collect() {
        std::map<uint32_t, std::vector<uint32_t>> by_root;
        for (uint32_t i = 0; i < parent.size(); ++i) {
            by_root[find(i)].push_back(i);
        }
        std::vector<std::vector<uint32_t>> groups;
        for (auto& entry : by_root) {
            groups.push_back(std::move(entry.second));
        }
        return groups;
    }
};

// Hand `groups` of `faces` out as one new brep each.
int32_t copy_groups_to_breps(
    SmContext& ctx,
    SmBrep* src,
    const std::vector<std::vector<uint32_t>>& groups,
    const SmTArray<SmFace*>& faces,
    SmShimBrep** out_breps,
    uint32_t max_out,
    uint32_t* out_count,
    const char* op) {
    if (groups.size() > max_out) {
        *out_count = static_cast<uint32_t>(groups.size());
        return invalid(op, "more groups than the caller's array can hold");
    }
    std::vector<SmBrep*> made;
    for (const auto& group : groups) {
        SmBrep* dst = new (ctx) SmBrep();
        if (!dst) {
            for (SmBrep* b : made) delete b;
            return SM_SHIM_ERR_OUT_OF_MEMORY;
        }
        SmTArray<SmFace*> picked;
        for (uint32_t at : group) {
            picked.Add(faces[at]);
        }
        const SmStatus st = src->CopyFaces(picked, dst);
        if (st != SM_SUCCESS) {
            delete dst;
            for (SmBrep* b : made) delete b;
            return record_status_error(op, st);
        }
        made.push_back(dst);
    }
    for (size_t i = 0; i < made.size(); ++i) {
        out_breps[i] = from_brep(made[i]);
    }
    *out_count = static_cast<uint32_t>(made.size());
    return SM_SHIM_SUCCESS;
}

} // namespace

} // namespace fs2cad::shim

using namespace fs2cad::shim;

int32_t sm_face_linear_sweep(
    const SmShimBrep* brep,
    uint32_t face_idx,
    const double dir[3],
    double distance,
    int32_t cap_ends,
    SmShimBrep** out_brep) {
    return ffi_guard(kFaceSweep, [&]() -> int32_t {
        if (!brep || !out_brep || !finite3(dir) || !std::isfinite(distance)) {
            return invalid(kFaceSweep, "invalid sweep arguments");
        }
        *out_brep = nullptr;
        ensure_context_initialized();
        SmContext* ctx = SmApiGetOrCreateContext();
        if (!ctx) {
            return SM_SHIM_ERR_NOT_INITIALIZED;
        }
        SmVector3d sweep_dir(dir[0], dir[1], dir[2]);
        if (sweep_dir.Unitize() != SM_SUCCESS) {
            return invalid(kFaceSweep, "zero sweep direction");
        }
        double sweep_dist = distance;
        if (std::abs(sweep_dist) <= SM_EFF_ZERO) {
            return invalid(kFaceSweep, "zero sweep distance");
        }
        if (sweep_dist < 0.0) {
            sweep_dir = -sweep_dir;
            sweep_dist = -sweep_dist;
        }
        SmTArray<SmFace*> faces;
        to_brep(brep)->GetFaces(faces);
        if (face_idx >= faces.GetSize()) {
            return invalid(kFaceSweep, "face index out of range");
        }
        SmTArray<SmCurve*> curves;
        const int32_t gathered = face_loop_curves(*ctx, faces[face_idx], curves);
        if (gathered != SM_SHIM_SUCCESS) {
            delete_curve_array(curves);
            return record_custom_error(gathered, kFaceSweep, "the face has no boundary loops to sweep");
        }
        SmBrep* result = nullptr;
        const SmApiStatus st = SmApiCreateLinearSweep(
            curves, sweep_dir, sweep_dist, cap_ends ? TRUE : FALSE, result);
        // The sweep copies its input curves; they stay the caller's to free.
        delete_curve_array(curves);
        if (st != SM_SUCCESS || !result) {
            delete result;
            return record_status_error("SmApiCreateLinearSweep", st != SM_SUCCESS ? st : SM_ERR);
        }
        *out_brep = from_brep(result);
        return SM_SHIM_SUCCESS;
    });
}

int32_t sm_sweep_edges(
    const SmShimBrep* brep,
    const uint32_t* edge_indices,
    uint32_t edge_count,
    const double dir[3],
    double distance,
    int32_t cap_ends,
    SmShimBrep** out_brep) {
    return ffi_guard(kEdgeSweep, [&]() -> int32_t {
        if (!brep || !edge_indices || edge_count == 0 || !out_brep || !finite3(dir) ||
            !std::isfinite(distance)) {
            return invalid(kEdgeSweep, "invalid sweep arguments");
        }
        *out_brep = nullptr;
        ensure_context_initialized();
        SmContext* ctx = SmApiGetOrCreateContext();
        if (!ctx) {
            return SM_SHIM_ERR_NOT_INITIALIZED;
        }
        SmVector3d sweep_dir(dir[0], dir[1], dir[2]);
        if (sweep_dir.Unitize() != SM_SUCCESS) {
            return invalid(kEdgeSweep, "zero sweep direction");
        }
        double sweep_dist = distance;
        if (std::abs(sweep_dist) <= SM_EFF_ZERO) {
            return invalid(kEdgeSweep, "zero sweep distance");
        }
        if (sweep_dist < 0.0) {
            sweep_dir = -sweep_dir;
            sweep_dist = -sweep_dist;
        }
        SmTArray<SmEdge*> edges;
        to_brep(const_cast<SmShimBrep*>(brep))->GetEdges(edges);
        SmTArray<SmCurve*> curves;
        for (uint32_t i = 0; i < edge_count; ++i) {
            if (edge_indices[i] >= edges.GetSize()) {
                delete_curve_array(curves);
                return invalid(kEdgeSweep, "edge index out of range");
            }
            SmCurve* curve = edges[edge_indices[i]]->GetCurve();
            SmCurve* copy = nullptr;
            if (!curve || curve->Copy(*ctx, copy) != SM_SUCCESS || !copy) {
                delete copy;
                delete_curve_array(curves);
                return record_custom_error(SM_SHIM_ERR, kEdgeSweep, "an edge has no curve to sweep");
            }
            curves.Add(copy);
        }
        SmBrep* result = nullptr;
        const SmApiStatus st = SmApiCreateLinearSweep(
            curves, sweep_dir, sweep_dist, cap_ends ? TRUE : FALSE, result);
        delete_curve_array(curves);
        if (st != SM_SUCCESS || !result) {
            delete result;
            return record_status_error("SmApiCreateLinearSweep", st != SM_SUCCESS ? st : SM_ERR);
        }
        *out_brep = from_brep(result);
        return SM_SHIM_SUCCESS;
    });
}

int32_t sm_taper_extrude(
    const SmShimCurveInput* curves_in,
    uint32_t num_curves,
    double height,
    double draft_deg,
    int32_t cap_ends,
    SmShimBrep** out_brep) {
    return ffi_guard(kTaper, [&]() -> int32_t {
        if (!out_brep || !curves_in || num_curves == 0 || !std::isfinite(height) ||
            !std::isfinite(draft_deg)) {
            return invalid(kTaper, "invalid taper arguments");
        }
        *out_brep = nullptr;
        if (std::abs(height) <= SM_EFF_ZERO) {
            return invalid(kTaper, "zero height");
        }
        if (std::abs(draft_deg) >= 90.0) {
            return invalid(kTaper, "draft angle must stay strictly inside (-90, 90) degrees");
        }
        ensure_context_initialized();
        SmTArray<SmCurve*> curves;
        for (uint32_t i = 0; i < num_curves; ++i) {
            SmCurve* c = nullptr;
            const int32_t st = create_curve_from_input(curves_in[i], c);
            if (st != SM_SHIM_SUCCESS) {
                delete_curve_array(curves);
                return record_status_error("sm_taper_extrude(curve)", st);
            }
            curves.Add(c);
        }
        SmBrep* result = nullptr;
        const SmApiStatus st = SmApiCreateTaperExtrude(
            curves, height, draft_deg, cap_ends ? 3 : 0, FALSE, result);
        // SmApiCreateTaperExtrude sweeps copies; the inputs stay ours.
        delete_curve_array(curves);
        if (st != SM_SUCCESS || !result) {
            delete result;
            return record_status_error("SmApiCreateTaperExtrude", st != SM_SUCCESS ? st : SM_ERR);
        }
        *out_brep = from_brep(result);
        return SM_SHIM_SUCCESS;
    });
}

int32_t sm_create_wire_spline(
    const double* points,
    uint32_t point_count,
    const double* parameters,
    const double* start_derivative,
    const double* end_derivative,
    SmShimBrep** out_brep) {
    return ffi_guard(kSpline, [&]() -> int32_t {
        if (!out_brep || !points || point_count < 2) {
            return invalid(kSpline, "a spline needs at least two points");
        }
        *out_brep = nullptr;
        ensure_context_initialized();
        SmContext* ctx = SmApiGetOrCreateContext();
        if (!ctx) {
            return SM_SHIM_ERR_NOT_INITIALIZED;
        }
        SmShimCurveInput in{};
        in.kind = SM_CURVE_INPUT_FIT_SPLINE;
        in.point_count = point_count;
        in.points = points;
        in.parameters = parameters;
        in.start_derivative = start_derivative;
        in.end_derivative = end_derivative;
        SmCurve* curve = nullptr;
        const int32_t st = create_curve_from_input(in, curve);
        if (st != SM_SHIM_SUCCESS || !curve) {
            return record_status_error("sm_create_wire_spline(curve)", st);
        }
        const int32_t wrapped = curve_to_wire_brep(*ctx, curve, out_brep);
        if (wrapped != SM_SHIM_SUCCESS) {
            delete curve;
            return record_status_error(kSpline, static_cast<SmStatus>(wrapped));
        }
        return SM_SHIM_SUCCESS;
    });
}

int32_t sm_create_helix(
    const double origin[3],
    double height,
    double radius_start,
    double radius_end,
    double num_turns,
    int32_t right_handed,
    double tolerance,
    SmShimBrep** out_brep) {
    return ffi_guard(kHelix, [&]() -> int32_t {
        if (!out_brep || !finite3(origin) || !std::isfinite(height) ||
            !std::isfinite(radius_start) || !std::isfinite(radius_end) ||
            !std::isfinite(num_turns) || !std::isfinite(tolerance)) {
            return invalid(kHelix, "invalid helix arguments");
        }
        *out_brep = nullptr;
        if (height <= 0.0 || radius_start <= 0.0 || radius_end <= 0.0 || num_turns <= 0.0 ||
            tolerance <= 0.0) {
            return invalid(kHelix, "height, radii, turns and tolerance must be positive");
        }
        ensure_context_initialized();
        SmContext* ctx = SmApiGetOrCreateContext();
        if (!ctx) {
            return SM_SHIM_ERR_NOT_INITIALIZED;
        }
        SmBSplineCurve* curve = nullptr;
        const SmApiStatus st = SmApiCreateHelix(
            SmPoint3d(origin[0], origin[1], origin[2]), height, radius_start, radius_end,
            num_turns, right_handed ? TRUE : FALSE, tolerance, curve);
        if (st != SM_SUCCESS || !curve) {
            delete curve;
            return record_status_error("SmApiCreateHelix", st != SM_SUCCESS ? st : SM_ERR);
        }
        const int32_t wrapped = curve_to_wire_brep(*ctx, curve, out_brep);
        if (wrapped != SM_SHIM_SUCCESS) {
            delete curve;
            return record_status_error(kHelix, static_cast<SmStatus>(wrapped));
        }
        return SM_SHIM_SUCCESS;
    });
}

int32_t sm_extract_wires(
    const SmShimBrep* brep,
    const uint32_t* edge_indices,
    uint32_t edge_count,
    SmShimBrep** out_breps,
    uint32_t max_out,
    uint32_t* out_count) {
    return ffi_guard(kExtract, [&]() -> int32_t {
        if (!brep || !edge_indices || edge_count == 0 || !out_breps || !out_count) {
            return invalid(kExtract, "invalid extract arguments");
        }
        *out_count = 0;
        ensure_context_initialized();
        SmContext* ctx = SmApiGetOrCreateContext();
        if (!ctx) {
            return SM_SHIM_ERR_NOT_INITIALIZED;
        }
        SmBrep* src_brep = to_brep(const_cast<SmShimBrep*>(brep));
        SmTArray<SmEdge*> edges;
        src_brep->GetEdges(edges);
        for (uint32_t i = 0; i < edge_count; ++i) {
            if (edge_indices[i] >= edges.GetSize()) {
                return invalid(kExtract, "edge index out of range");
            }
        }
        // Group the selected edges through the vertices they share, and
        // refuse a vertex where more than two of them meet.
        Groups groups(edge_count);
        std::map<const SmVertex*, uint32_t> degree;
        std::map<const SmVertex*, uint32_t> first_at;
        for (uint32_t i = 0; i < edge_count; ++i) {
            SmEdge* edge = edges[edge_indices[i]];
            const SmVertex* ends[2] = {edge->GetStartVertex(), edge->GetEndVertex()};
            for (const SmVertex* vertex : ends) {
                if (!vertex) {
                    continue;
                }
                const uint32_t seen = ++degree[vertex];
                if (seen > 2) {
                    return invalid(kExtract, "more than two selected edges meet at a vertex");
                }
                const auto it = first_at.emplace(vertex, i).first;
                groups.join(it->second, i);
            }
        }
        const auto collected = groups.collect();
        if (collected.size() > max_out) {
            *out_count = static_cast<uint32_t>(collected.size());
            return invalid(kExtract, "more groups than the caller's array can hold");
        }
        std::vector<SmBrep*> made;
        for (const auto& group : collected) {
            SmShimBrep* one = nullptr;
            const int32_t st = build_wire_from_edges(*ctx, edges, group, &one, kExtract);
            if (st != SM_SHIM_SUCCESS) {
                for (SmBrep* b : made) {
                    delete b;
                }
                return st;
            }
            made.push_back(to_brep(const_cast<SmShimBrep*>(one)));
        }
        for (size_t i = 0; i < made.size(); ++i) {
            out_breps[i] = from_brep(made[i]);
        }
        *out_count = static_cast<uint32_t>(made.size());
        return SM_SHIM_SUCCESS;
    });
}

int32_t sm_brep_split_lumps(
    const SmShimBrep* brep,
    SmShimBrep** out_breps,
    uint32_t max_out,
    uint32_t* out_count) {
    return ffi_guard(kSplit, [&]() -> int32_t {
        if (!brep || !out_breps || !out_count) {
            return invalid(kSplit, "null argument");
        }
        *out_count = 0;
        ensure_context_initialized();
        SmContext* ctx = SmApiGetOrCreateContext();
        if (!ctx) {
            return SM_SHIM_ERR_NOT_INITIALIZED;
        }
        SmBrep* src = to_brep(const_cast<SmShimBrep*>(brep));
        SmTArray<SmFace*> faces;
        src->GetFaces(faces);
        if (faces.GetSize() > 0) {
            // Faces are joined through the edges they share.
            Groups groups(static_cast<uint32_t>(faces.GetSize()));
            std::map<const SmFace*, uint32_t> index_of;
            for (ULONG i = 0; i < faces.GetSize(); ++i) {
                index_of[faces[i]] = static_cast<uint32_t>(i);
            }
            SmTArray<SmEdge*> edges;
            src->GetEdges(edges);
            for (ULONG i = 0; i < edges.GetSize(); ++i) {
                SmTArray<SmFace*> adj;
                edges[i]->GetFaces(adj);
                for (ULONG a = 0; a < adj.GetSize(); ++a) {
                    for (ULONG b = a + 1; b < adj.GetSize(); ++b) {
                        const auto ia = index_of.find(adj[a]);
                        const auto ib = index_of.find(adj[b]);
                        if (ia != index_of.end() && ib != index_of.end()) {
                            groups.join(ia->second, ib->second);
                        }
                    }
                }
            }
            return copy_groups_to_breps(
                *ctx, src, groups.collect(), faces, out_breps, max_out, out_count, kSplit);
        }
        SmTArray<SmEdge*> edges;
        src->GetEdges(edges);
        if (edges.GetSize() == 0) {
            return invalid(kSplit, "the body has no geometry to split");
        }
        // A wire body: edges are joined through the vertices they share.
        Groups groups(static_cast<uint32_t>(edges.GetSize()));
        std::map<const SmVertex*, uint32_t> first_at;
        for (ULONG i = 0; i < edges.GetSize(); ++i) {
            const SmVertex* ends[2] = {edges[i]->GetStartVertex(), edges[i]->GetEndVertex()};
            for (const SmVertex* vertex : ends) {
                if (!vertex) {
                    continue;
                }
                const auto it = first_at.emplace(vertex, static_cast<uint32_t>(i)).first;
                groups.join(it->second, static_cast<uint32_t>(i));
            }
        }
        const auto collected = groups.collect();
        if (collected.size() > max_out) {
            *out_count = static_cast<uint32_t>(collected.size());
            return invalid(kSplit, "more groups than the caller's array can hold");
        }
        std::vector<SmBrep*> made;
        for (const auto& group : collected) {
            SmShimBrep* one = nullptr;
            const int32_t st = build_wire_from_edges(*ctx, edges, group, &one, kSplit);
            if (st != SM_SHIM_SUCCESS) {
                for (SmBrep* b : made) {
                    delete b;
                }
                return st;
            }
            made.push_back(to_brep(const_cast<SmShimBrep*>(one)));
        }
        for (size_t i = 0; i < made.size(); ++i) {
            out_breps[i] = from_brep(made[i]);
        }
        *out_count = static_cast<uint32_t>(made.size());
        return SM_SHIM_SUCCESS;
    });
}
