// SPDX-License-Identifier: MIT
// Evaluation shim: curve/surface definitions, point/tangent/curvature frames,
// closest points and entity distances, centroids and second moments.

#include "shim_internal.hpp"
#include "smlib_shim_eval.h"

#include <SmApiCurves.h>
#include <SmApiGeneral.h>
#include <SmApiQueries.h>
#include <SmAxis2Placement.h>
#include <SmBSplineCurve.h>
#include <SmBSplineSurface.h>
#include <SmCircle.h>
#include <SmCone.h>
#include <SmCurve.h>
#include <SmCylinder.h>
#include <SmEdge.h>
#include <SmEdgeuse.h>
#include <SmEllipse.h>
#include <SmExtent1d.h>
#include <SmExtent2d.h>
#include <SmFace.h>
#include <SmLine.h>
#include <SmPlane.h>
#include <SmSphere.h>
#include <SmSurfOfExtrusion.h>
#include <SmSurfOfRevolution.h>
#include <SmSurface.h>
#include <SmTorus.h>
#include <SmVertex.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <cstring>
#include <vector>

namespace fs2cad::shim {

using fs2cad::shim::copy_vec3;
using fs2cad::shim::ensure_context_initialized;
using fs2cad::shim::ffi_guard;
using fs2cad::shim::record_custom_error;
using fs2cad::shim::record_status_error;
using fs2cad::shim::to_brep;

namespace {

uint32_t curve_kind_of(const SmCurve* curve) {
    if (!curve) {
        return SM_CURVE_UNKNOWN;
    }
    const SM_TYPE t = curve->GetType();
    if (t == SmLine_TYPE)         return SM_CURVE_LINE;
    if (t == SmCircle_TYPE)       return SM_CURVE_CIRCLE;
    if (t == SmEllipse_TYPE)      return SM_CURVE_ELLIPSE;
    if (t == SmBSplineCurve_TYPE) return SM_CURVE_BSPLINE;
    return SM_CURVE_OTHER;
}

uint32_t surface_kind_of(const SmSurface* surf) {
    if (!surf) {
        return SM_SURF_UNKNOWN;
    }
    const SM_TYPE t = surf->GetType();
    if (t == SmPlane_TYPE)           return SM_SURF_PLANE;
    if (t == SmCylinder_TYPE)        return SM_SURF_CYLINDER;
    if (t == SmCone_TYPE)            return SM_SURF_CONE;
    if (t == SmSphere_TYPE)          return SM_SURF_SPHERE;
    if (t == SmTorus_TYPE)           return SM_SURF_TORUS;
    if (t == SmSurfOfExtrusion_TYPE) return SM_SURF_EXTRUDED;
    if (t == SmSurfOfRevolution_TYPE) return SM_SURF_REVOLVED;
    if (t == SmBSplineSurface_TYPE)  return SM_SURF_BSPLINE;
    return SM_SURF_OTHER;
}

SmEdge* edge_at(SmBrep* b, uint32_t idx) {
    SmTArray<SmEdge*> edges;
    b->GetEdges(edges);
    if (idx >= edges.GetSize()) {
        return nullptr;
    }
    return edges[idx];
}

SmFace* face_at(SmBrep* b, uint32_t idx) {
    SmTArray<SmFace*> faces;
    b->GetFaces(faces);
    if (idx >= faces.GetSize()) {
        return nullptr;
    }
    return faces[idx];
}

SmVertex* vertex_at(SmBrep* b, uint32_t idx) {
    SmTArray<SmVertex*> verts;
    b->GetVertices(verts);
    if (idx >= verts.GetSize()) {
        return nullptr;
    }
    return verts[idx];
}

// Same material-side rule as sm_brep_inspect: TRUE when the face's outward
// side agrees with the surface normal.
bool face_orientation_same(const SmFace* f) {
    const SmFaceuse* fu_up = f->GetUpwardFaceuse();
    const SmFaceuse* fu_dn = fu_up ? fu_up->GetMate() : nullptr;
    if (fu_up && fu_dn) {
        const SmRegion* r_up = fu_up->GetRegion();
        const SmRegion* r_dn = fu_dn->GetRegion();
        const bool up_void = r_up ? (r_up->IsVoid() != 0) : true;
        const bool dn_void = r_dn ? (r_dn->IsVoid() != 0) : true;
        if (!up_void && dn_void) {
            return fu_up->GetOrientation() == SM_OT_OPPOSITE;
        }
        if (!dn_void && up_void) {
            return fu_dn->GetOrientation() == SM_OT_OPPOSITE;
        }
    }
    return true;
}

// The sign the tangent takes when it is oriented along `face`'s edgeuse of
// `edge` (+1 forward, -1 reversed). *found is FALSE when the face is not
// adjacent to the edge.
int edgeuse_sign(SmEdge* edge, SmFace* face, bool* found) {
    *found = false;
    SmTArray<SmEdgeuse*> uses;
    if (edge->GetEdgeuses(uses) != SM_SUCCESS) {
        return 1;
    }
    for (ULONG i = 0; i < uses.GetSize(); ++i) {
        SmEdgeuse* use = uses[i];
        SmFaceuse* fu = use ? use->GetFaceuse() : nullptr;
        SmFace* uf = fu ? fu->GetFace() : nullptr;
        if (uf == face) {
            *found = true;
            return use->GetOrientation() == SM_OT_OPPOSITE ? -1 : 1;
        }
    }
    return 1;
}

// Map a normalized parameter in [0,1] to the edge's curve parameter.
double edge_map_param(SmEdge* edge, double t01, bool arc_length) {
    const SmExtent1d ivl = edge->GetInterval();
    const double t0 = ivl.GetMin();
    const double t1 = ivl.GetMax();
    if (!arc_length) {
        return t0 + t01 * (t1 - t0);
    }
    const SmCurve* curve = edge->GetCurve();
    double total = 0.0;
    if (curve && curve->Length(ivl, 1.0e-9, total) == SM_SUCCESS && total > 0.0) {
        double end = 0.0;
        if (curve->FindParameterAtArcLength(t0, t01 * total, end) == SM_SUCCESS) {
            return end;
        }
    }
    return t0 + t01 * (t1 - t0);
}

// Map a curve parameter back to the normalized parameter of edge_map_param.
double edge_unmap_param(SmEdge* edge, double t, bool arc_length) {
    const SmExtent1d ivl = edge->GetInterval();
    const double t0 = ivl.GetMin();
    const double t1 = ivl.GetMax();
    if (!arc_length) {
        return (t1 > t0) ? (t - t0) / (t1 - t0) : 0.0;
    }
    const SmCurve* curve = edge->GetCurve();
    double total = 0.0;
    double part = 0.0;
    if (curve && curve->Length(ivl, 1.0e-9, total) == SM_SUCCESS && total > 0.0) {
        const SmExtent1d from_start(t0, t);
        if (curve->Length(from_start, 1.0e-9, part) == SM_SUCCESS) {
            return part / total;
        }
    }
    return (t1 > t0) ? (t - t0) / (t1 - t0) : 0.0;
}

int32_t eval_edge_point_tangent(SmEdge* edge, double t, double point[3], double tangent[3]) {
    const SmCurve* curve = edge->GetCurve();
    if (!curve) {
        return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "edge_eval", "edge has no curve");
    }
    SmVector3d derivs[2];
    if (curve->Evaluate(t, 1, TRUE, derivs) != SM_SUCCESS) {
        return record_custom_error(SM_SHIM_ERR, "edge_eval", "curve evaluation failed");
    }
    SmVector3d tang = derivs[1];
    if (tang.Unitize() != SM_SUCCESS) {
        return record_custom_error(SM_SHIM_ERR, "edge_eval", "zero tangent");
    }
    copy_vec3(derivs[0], point);
    copy_vec3(tang, tangent);
    return SM_SHIM_SUCCESS;
}

// Closest point on one entity of a brep. out_param holds the normalized edge
// parameter (curve-normalized) or the normalized face UV.
int32_t closest_on_entity(SmBrep* b, uint32_t kind, uint32_t idx, const SmPoint3d& p,
                          bool extend, SmPoint3d& out_pt, double out_param[2], double& out_dist) {
    out_param[0] = 0.0;
    out_param[1] = 0.0;
    switch (kind) {
        case SM_EVAL_VERTEX: {
            SmVertex* v = vertex_at(b, idx);
            if (!v) {
                return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "closest", "bad vertex index");
            }
            out_pt = v->GetPoint();
            out_dist = out_pt.DistanceBetween(p);
            return SM_SHIM_SUCCESS;
        }
        case SM_EVAL_EDGE: {
            SmEdge* e = edge_at(b, idx);
            if (!e) {
                return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "closest", "bad edge index");
            }
            double param = 0.0;
            SmApiStatus st;
            if (extend) {
                const SmCurve* curve = e->GetCurve();
                if (!curve) {
                    return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "closest", "edge has no curve");
                }
                st = SmApiCurveClosestPoint(curve, p, out_pt, param, out_dist);
            } else {
                st = SmApiEdgeClosestPoint(e, p, out_pt, param, out_dist);
            }
            if (st != SM_SUCCESS) {
                return record_status_error("sm_eval_entity_distance", st);
            }
            out_param[0] = edge_unmap_param(e, param, false);
            return SM_SHIM_SUCCESS;
        }
        case SM_EVAL_FACE: {
            SmFace* f = face_at(b, idx);
            if (!f) {
                return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "closest", "bad face index");
            }
            SmApiStatus st;
            if (extend) {
                const SmSurface* surf = f->GetSurface();
                if (!surf) {
                    return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "closest", "face has no surface");
                }
                SmTArray<SmPoint2d> uvs;
                st = SmApiSurfaceClosestPoint(surf, p, out_pt, uvs, out_dist);
                if (st == SM_SUCCESS && uvs.GetSize() > 0) {
                    const SmExtent2d dom = f->GetUVDomain();
                    out_param[0] = (uvs[0].x - dom.GetUMin()) / std::max(dom.GetUMax() - dom.GetUMin(), 1e-300);
                    out_param[1] = (uvs[0].y - dom.GetVMin()) / std::max(dom.GetVMax() - dom.GetVMin(), 1e-300);
                }
            } else {
                st = SmApiFaceClosestPoint(f, p, out_pt, out_dist);
                if (st == SM_SUCCESS) {
                    // Recover the UV of the trimmed closest point from the
                    // surface's closest-point solver.
                    const SmSurface* surf = f->GetSurface();
                    SmTArray<SmPoint2d> uvs;
                    double ignored = 0.0;
                    SmPoint3d again;
                    if (surf && SmApiSurfaceClosestPoint(surf, out_pt, again, uvs, ignored) == SM_SUCCESS &&
                        uvs.GetSize() > 0) {
                        const SmExtent2d dom = f->GetUVDomain();
                        out_param[0] = (uvs[0].x - dom.GetUMin()) / std::max(dom.GetUMax() - dom.GetUMin(), 1e-300);
                        out_param[1] = (uvs[0].y - dom.GetVMin()) / std::max(dom.GetVMax() - dom.GetVMin(), 1e-300);
                    }
                }
            }
            if (st != SM_SUCCESS) {
                return record_status_error("sm_eval_entity_distance", st);
            }
            return SM_SHIM_SUCCESS;
        }
        case SM_EVAL_BODY: {
            SmPoint3d cp;
            double dist = 0.0;
            if (SmApiGetClosestPoint(b, p, cp, dist) != SM_SUCCESS) {
                return record_custom_error(SM_SHIM_ERR, "closest", "brep closest point failed");
            }
            out_pt = cp;
            out_dist = dist;
            return SM_SHIM_SUCCESS;
        }
        default:
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "closest", "bad entity kind");
    }
}

// Deterministic seed points on an entity: vertices, sampled edge points, or a
// UV grid over a face's domain.
void seed_points(SmBrep* b, uint32_t kind, uint32_t idx, std::vector<SmPoint3d>& out) {
    switch (kind) {
        case SM_EVAL_VERTEX: {
            if (SmVertex* v = vertex_at(b, idx)) {
                out.push_back(v->GetPoint());
            }
            break;
        }
        case SM_EVAL_EDGE: {
            SmEdge* e = edge_at(b, idx);
            if (!e) {
                break;
            }
            for (int i = 0; i <= 8; ++i) {
                const double t = edge_map_param(e, static_cast<double>(i) / 8.0, false);
                SmPoint3d pt;
                if (e->GetCurve() && e->GetCurve()->EvaluatePoint(t, pt) == SM_SUCCESS) {
                    out.push_back(pt);
                }
            }
            break;
        }
        case SM_EVAL_FACE: {
            SmFace* f = face_at(b, idx);
            if (!f || !f->GetSurface()) {
                break;
            }
            const SmSurface* surf = f->GetSurface();
            const SmExtent2d dom = f->GetUVDomain();
            for (int i = 0; i <= 4; ++i) {
                for (int j = 0; j <= 4; ++j) {
                    const SmPoint2d uv(
                        dom.GetUMin() + (dom.GetUMax() - dom.GetUMin()) * static_cast<double>(i) / 4.0,
                        dom.GetVMin() + (dom.GetVMax() - dom.GetVMin()) * static_cast<double>(j) / 4.0);
                    SmPoint3d pt;
                    if (surf->EvaluatePoint(uv, pt) == SM_SUCCESS) {
                        out.push_back(pt);
                    }
                }
            }
            break;
        }
        case SM_EVAL_BODY: {
            SmTArray<SmVertex*> verts;
            b->GetVertices(verts);
            for (ULONG i = 0; i < verts.GetSize(); ++i) {
                out.push_back(verts[i]->GetPoint());
            }
            SmTArray<SmEdge*> edges;
            b->GetEdges(edges);
            for (ULONG i = 0; i < edges.GetSize(); ++i) {
                const double t = edge_map_param(edges[i], 0.5, false);
                SmPoint3d pt;
                if (edges[i]->GetCurve() && edges[i]->GetCurve()->EvaluatePoint(t, pt) == SM_SUCCESS) {
                    out.push_back(pt);
                }
            }
            break;
        }
        default:
            break;
    }
}

// Point on an entity at a parameter: edges take a normalized curve parameter,
// faces a normalized UV pair; vertices and bodies ignore it.
bool entity_point_at(SmBrep* b, uint32_t kind, uint32_t idx, double u, double v, SmPoint3d& out) {
    switch (kind) {
        case SM_EVAL_VERTEX: {
            SmVertex* vtx = vertex_at(b, idx);
            if (vtx) {
                out = vtx->GetPoint();
                return true;
            }
            return false;
        }
        case SM_EVAL_EDGE: {
            SmEdge* e = edge_at(b, idx);
            if (!e || !e->GetCurve()) {
                return false;
            }
            return e->GetCurve()->EvaluatePoint(edge_map_param(e, u, false), out) == SM_SUCCESS;
        }
        case SM_EVAL_FACE: {
            SmFace* f = face_at(b, idx);
            if (!f || !f->GetSurface()) {
                return false;
            }
            const SmExtent2d dom = f->GetUVDomain();
            const SmPoint2d uv(dom.GetUMin() + u * (dom.GetUMax() - dom.GetUMin()),
                               dom.GetVMin() + v * (dom.GetVMax() - dom.GetVMin()));
            return f->GetSurface()->EvaluatePoint(uv, out) == SM_SUCCESS;
        }
        default:
            return false;
    }
}

// Golden-section maximize of |pointA(t) - other| over t in [0,1] for an edge.
double polish_edge_param(SmBrep* b, uint32_t idx, const SmPoint3d& other, double lo, double hi) {
    const double gr = 0.6180339887498949;
    double a = lo;
    double c = hi;
    SmPoint3d pa;
    double x1 = c - gr * (c - a);
    double x2 = a + gr * (c - a);
    double f1 = -1.0;
    double f2 = -1.0;
    if (entity_point_at(b, SM_EVAL_EDGE, idx, x1, 0.0, pa)) {
        f1 = pa.DistanceBetween(other);
    }
    if (entity_point_at(b, SM_EVAL_EDGE, idx, x2, 0.0, pa)) {
        f2 = pa.DistanceBetween(other);
    }
    for (int i = 0; i < 80; ++i) {
        if (f1 < f2) {
            a = x1;
            x1 = x2;
            f1 = f2;
            x2 = a + gr * (c - a);
            f2 = entity_point_at(b, SM_EVAL_EDGE, idx, x2, 0.0, pa) ? pa.DistanceBetween(other) : -1.0;
        } else {
            c = x2;
            x2 = x1;
            f2 = f1;
            x1 = c - gr * (c - a);
            f1 = entity_point_at(b, SM_EVAL_EDGE, idx, x1, 0.0, pa) ? pa.DistanceBetween(other) : -1.0;
        }
    }
    return 0.5 * (a + c);
}

} // namespace

} // namespace fs2cad::shim

using namespace fs2cad::shim;

namespace {

int32_t fill_curve_definition(SmEdge* edge, SmShimCurveDef* out) {
    const SmCurve* curve = edge->GetCurve();
    out->kind = curve_kind_of(curve);
    const SmVertex* vs = edge->GetStartVertex();
    const SmVertex* ve = edge->GetEndVertex();
    out->is_closed = (vs && ve && vs == ve) ? 1 : 0;
    if (!curve) {
        return SM_SHIM_SUCCESS;
    }
    if (out->kind == SM_CURVE_LINE) {
        const SmLine* line = static_cast<const SmLine*>(curve);
        copy_vec3(line->GetLinePoint(), out->origin);
        copy_vec3(line->GetLineVector(), out->x_axis);
    } else if (out->kind == SM_CURVE_CIRCLE) {
        const SmCircle* circle = static_cast<const SmCircle*>(curve);
        const SmAxis2Placement& pos = circle->GetPosition();
        copy_vec3(pos.GetOriginRef(), out->origin);
        copy_vec3(pos.GetXAxisRef(), out->x_axis);
        copy_vec3(pos.GetYAxisRef(), out->y_axis);
        copy_vec3(pos.GetZAxis(), out->normal);
        out->radius = circle->GetRadius();
        out->radius2 = circle->GetRadius();
    } else if (out->kind == SM_CURVE_ELLIPSE) {
        const SmEllipse* ellipse = static_cast<const SmEllipse*>(curve);
        const SmAxis2Placement& pos = ellipse->GetPosition();
        copy_vec3(pos.GetOriginRef(), out->origin);
        copy_vec3(pos.GetXAxisRef(), out->x_axis);
        copy_vec3(pos.GetYAxisRef(), out->y_axis);
        copy_vec3(pos.GetZAxis(), out->normal);
        out->radius = ellipse->GetXRadius();
        out->radius2 = ellipse->GetYRadius();
    } else if (out->kind == SM_CURVE_BSPLINE) {
        const SmBSplineCurve* spline = static_cast<const SmBSplineCurve*>(curve);
        out->degree = spline->GetDegree();
        out->is_rational = spline->IsRational() ? 1 : 0;
        out->is_periodic = curve->IsPeriodic(curve->GetNaturalInterval()) ? 1 : 0;
        const ULONG count = spline->GetNumberControlPoints();
        SmTArray<double> knots;
        if (spline->GetKnotsAll(knots) != SM_SUCCESS || count == 0) {
            return record_custom_error(SM_SHIM_ERR, "sm_eval_curve_definition", "spline data unavailable");
        }
        out->control_count = static_cast<uint32_t>(count);
        out->knot_count = static_cast<uint32_t>(knots.GetSize());
        out->control_points = static_cast<double*>(std::malloc(sizeof(double) * 3u * count));
        out->knots = static_cast<double*>(std::malloc(sizeof(double) * knots.GetSize()));
        if (!out->control_points || !out->knots) {
            sm_eval_curve_definition_free(out);
            return record_custom_error(SM_SHIM_ERR_OUT_OF_MEMORY, "sm_eval_curve_definition", "malloc failed");
        }
        if (out->is_rational) {
            out->weights = static_cast<double*>(std::malloc(sizeof(double) * count));
            if (!out->weights) {
                sm_eval_curve_definition_free(out);
                return record_custom_error(SM_SHIM_ERR_OUT_OF_MEMORY, "sm_eval_curve_definition", "malloc failed");
            }
        }
        for (ULONG i = 0; i < count; ++i) {
            SmPoint3d pt;
            double w = 1.0;
            if (spline->GetControlPoint(SM_CP_EUCLIDIAN_RATIONAL, i, pt, w) != SM_SUCCESS) {
                sm_eval_curve_definition_free(out);
                return record_custom_error(SM_SHIM_ERR, "sm_eval_curve_definition", "control point read failed");
            }
            out->control_points[3 * i + 0] = pt.x;
            out->control_points[3 * i + 1] = pt.y;
            out->control_points[3 * i + 2] = pt.z;
            if (out->weights) {
                out->weights[i] = w;
            }
        }
        for (ULONG i = 0; i < knots.GetSize(); ++i) {
            out->knots[i] = knots[i];
        }
    }
    return SM_SHIM_SUCCESS;
}

int32_t fill_surface_definition(SmFace* face, SmShimSurfaceDef* out) {
    const SmSurface* surf = face->GetSurface();
    out->kind = surface_kind_of(surf);
    if (!surf) {
        return SM_SHIM_SUCCESS;
    }
    if (out->kind == SM_SURF_PLANE) {
        const SmPlane* pl = static_cast<const SmPlane*>(surf);
        const SmAxis2Placement& pos = pl->GetPosition();
        copy_vec3(pos.GetOriginRef(), out->origin);
        copy_vec3(pos.GetXAxisRef(), out->x_axis);
        copy_vec3(pos.GetYAxisRef(), out->y_axis);
        copy_vec3(pos.GetZAxis(), out->normal);
    } else if (out->kind == SM_SURF_CYLINDER) {
        const SmCylinder* cyl = static_cast<const SmCylinder*>(surf);
        SmAxis2Placement pos;
        double r = 0.0;
        if (cyl->GetCanonical(pos, r) == SM_SUCCESS) {
            copy_vec3(pos.GetOriginRef(), out->origin);
            copy_vec3(pos.GetXAxisRef(), out->x_axis);
            copy_vec3(pos.GetYAxisRef(), out->y_axis);
            copy_vec3(pos.GetZAxis(), out->normal);
            out->param0 = r;
        }
    } else if (out->kind == SM_SURF_CONE) {
        const SmCone* cone = static_cast<const SmCone*>(surf);
        SmAxis2Placement pos;
        double r = 0.0;
        double semi = 0.0;
        if (cone->GetCanonical(pos, r, semi) == SM_SUCCESS) {
            copy_vec3(pos.GetOriginRef(), out->origin);
            copy_vec3(pos.GetXAxisRef(), out->x_axis);
            copy_vec3(pos.GetYAxisRef(), out->y_axis);
            copy_vec3(pos.GetZAxis(), out->normal);
            out->param0 = r;
            out->param1 = semi;
        }
    } else if (out->kind == SM_SURF_SPHERE) {
        const SmSphere* sph = static_cast<const SmSphere*>(surf);
        SmAxis2Placement pos;
        double r = 0.0;
        if (sph->GetCanonical(pos, r) == SM_SUCCESS) {
            copy_vec3(pos.GetOriginRef(), out->origin);
            copy_vec3(pos.GetXAxisRef(), out->x_axis);
            copy_vec3(pos.GetYAxisRef(), out->y_axis);
            copy_vec3(pos.GetZAxis(), out->normal);
            out->param0 = r;
        }
    } else if (out->kind == SM_SURF_TORUS) {
        const SmTorus* tor = static_cast<const SmTorus*>(surf);
        SmAxis2Placement pos;
        double r_maj = 0.0;
        double r_min = 0.0;
        if (tor->GetCanonical(pos, r_maj, r_min) == SM_SUCCESS) {
            copy_vec3(pos.GetOriginRef(), out->origin);
            copy_vec3(pos.GetXAxisRef(), out->x_axis);
            copy_vec3(pos.GetYAxisRef(), out->y_axis);
            copy_vec3(pos.GetZAxis(), out->normal);
            out->param0 = r_maj;
            out->param1 = r_min;
        }
    } else if (out->kind == SM_SURF_EXTRUDED) {
        const SmSurfOfExtrusion* ext = static_cast<const SmSurfOfExtrusion*>(surf);
        copy_vec3(ext->GetOrigin(), out->axis_origin);
        copy_vec3(ext->GetExtrusionVector(), out->axis_direction);
    } else if (out->kind == SM_SURF_REVOLVED) {
        const SmSurfOfRevolution* rev = static_cast<const SmSurfOfRevolution*>(surf);
        copy_vec3(rev->GetOrigin(), out->axis_origin);
        copy_vec3(rev->GetXAxis(), out->x_axis);
        copy_vec3(rev->GetYAxis(), out->y_axis);
        copy_vec3(rev->GetZAxis(), out->axis_direction);
        copy_vec3(rev->GetOrigin(), out->origin);
        copy_vec3(rev->GetZAxis(), out->normal);
    } else if (out->kind == SM_SURF_BSPLINE) {
        const SmBSplineSurface* spline = static_cast<const SmBSplineSurface*>(surf);
        ULONG u_count = 0;
        ULONG v_count = 0;
        double* raw_points = nullptr;
        if (spline->GetControlPointsPointer(u_count, v_count, raw_points) != SM_SUCCESS ||
            u_count == 0 || v_count == 0) {
            return record_custom_error(SM_SHIM_ERR, "sm_eval_surface_definition", "spline data unavailable");
        }
        ULONG u_knots = 0;
        ULONG v_knots = 0;
        double* raw_u = nullptr;
        double* raw_v = nullptr;
        if (spline->GetKnotsPointers(u_knots, v_knots, raw_u, raw_v) != SM_SUCCESS) {
            return record_custom_error(SM_SHIM_ERR, "sm_eval_surface_definition", "spline knots unavailable");
        }
        out->is_rational = spline->IsRational() ? 1 : 0;
        out->is_u_periodic = surf->IsPeriodic(surf->GetSTEPUVDomain(), SM_SP_U) ? 1 : 0;
        out->is_v_periodic = surf->IsPeriodic(surf->GetSTEPUVDomain(), SM_SP_V) ? 1 : 0;
        out->u_count = static_cast<uint32_t>(u_count);
        out->v_count = static_cast<uint32_t>(v_count);
        out->u_knot_count = static_cast<uint32_t>(u_knots);
        out->v_knot_count = static_cast<uint32_t>(v_knots);
        out->u_degree = u_knots > u_count ? static_cast<uint32_t>(u_knots - u_count - 1) : 0;
        out->v_degree = v_knots > v_count ? static_cast<uint32_t>(v_knots - v_count - 1) : 0;
        const size_t grid = static_cast<size_t>(u_count) * v_count;
        out->control_points = static_cast<double*>(std::malloc(sizeof(double) * 3u * grid));
        out->u_knots = static_cast<double*>(std::malloc(sizeof(double) * u_knots));
        out->v_knots = static_cast<double*>(std::malloc(sizeof(double) * v_knots));
        if (out->is_rational) {
            out->weights = static_cast<double*>(std::malloc(sizeof(double) * grid));
        }
        if (!out->control_points || !out->u_knots || !out->v_knots ||
            (out->is_rational && !out->weights)) {
            sm_eval_surface_definition_free(out);
            return record_custom_error(SM_SHIM_ERR_OUT_OF_MEMORY, "sm_eval_surface_definition", "malloc failed");
        }
        for (ULONG i = 0; i < u_count; ++i) {
            for (ULONG j = 0; j < v_count; ++j) {
                SmPoint3d pt;
                double w = 1.0;
                if (spline->GetControlPoint(SM_CP_EUCLIDIAN_RATIONAL, i, j, pt, w) != SM_SUCCESS) {
                    sm_eval_surface_definition_free(out);
                    return record_custom_error(SM_SHIM_ERR, "sm_eval_surface_definition", "control point read failed");
                }
                const size_t at = (static_cast<size_t>(i) * v_count + j) * 3;
                out->control_points[at + 0] = pt.x;
                out->control_points[at + 1] = pt.y;
                out->control_points[at + 2] = pt.z;
                if (out->weights) {
                    out->weights[static_cast<size_t>(i) * v_count + j] = w;
                }
            }
        }
        for (ULONG i = 0; i < u_knots; ++i) {
            out->u_knots[i] = raw_u[i];
        }
        for (ULONG i = 0; i < v_knots; ++i) {
            out->v_knots[i] = raw_v[i];
        }
    }
    return SM_SHIM_SUCCESS;
}

} // namespace

extern "C" int32_t sm_eval_curve_definition(SmShimBrep* brep, uint32_t edge_idx, SmShimCurveDef* out_def) {
    return ffi_guard("sm_eval_curve_definition", [&]() -> int32_t {
        if (!brep || !out_def) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_curve_definition", "null argument");
        }
        std::memset(out_def, 0, sizeof(*out_def));
        ensure_context_initialized();
        SmEdge* edge = edge_at(to_brep(brep), edge_idx);
        if (!edge) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_curve_definition", "bad edge index");
        }
        return fill_curve_definition(edge, out_def);
    });
}

extern "C" void sm_eval_curve_definition_free(SmShimCurveDef* def) {
    if (!def) {
        return;
    }
    std::free(def->control_points);
    std::free(def->weights);
    std::free(def->knots);
    def->control_points = nullptr;
    def->weights = nullptr;
    def->knots = nullptr;
}

extern "C" int32_t sm_eval_surface_definition(SmShimBrep* brep, uint32_t face_idx, SmShimSurfaceDef* out_def) {
    return ffi_guard("sm_eval_surface_definition", [&]() -> int32_t {
        if (!brep || !out_def) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_surface_definition", "null argument");
        }
        std::memset(out_def, 0, sizeof(*out_def));
        ensure_context_initialized();
        SmFace* face = face_at(to_brep(brep), face_idx);
        if (!face) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_surface_definition", "bad face index");
        }
        return fill_surface_definition(face, out_def);
    });
}

extern "C" void sm_eval_surface_definition_free(SmShimSurfaceDef* def) {
    if (!def) {
        return;
    }
    std::free(def->control_points);
    std::free(def->weights);
    std::free(def->u_knots);
    std::free(def->v_knots);
    def->control_points = nullptr;
    def->weights = nullptr;
    def->u_knots = nullptr;
    def->v_knots = nullptr;
}

extern "C" int32_t sm_eval_edge_length(SmShimBrep* brep, uint32_t edge_idx, double accuracy, double* out_length) {
    return ffi_guard("sm_eval_edge_length", [&]() -> int32_t {
        if (!brep || !out_length || !std::isfinite(accuracy) || accuracy <= 0.0) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_edge_length", "bad argument");
        }
        ensure_context_initialized();
        SmEdge* edge = edge_at(to_brep(brep), edge_idx);
        if (!edge) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_edge_length", "bad edge index");
        }
        double len = 0.0;
        if (SmApiEdgeComputeLength(edge, accuracy, len) != SM_SUCCESS) {
            return record_custom_error(SM_SHIM_ERR, "sm_eval_edge_length", "length integration failed");
        }
        *out_length = len;
        return SM_SHIM_SUCCESS;
    });
}

extern "C" int32_t sm_eval_edge_bbox(SmShimBrep* brep, uint32_t edge_idx, int32_t tight,
                                     double out_min[3], double out_max[3]) {
    return ffi_guard("sm_eval_edge_bbox", [&]() -> int32_t {
        if (!brep || !out_min || !out_max) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_edge_bbox", "null argument");
        }
        ensure_context_initialized();
        SmEdge* edge = edge_at(to_brep(brep), edge_idx);
        if (!edge) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_edge_bbox", "bad edge index");
        }
        SmPoint3d mn;
        SmPoint3d mx;
        if (SmApiEdgeBoundingBox(edge, tight ? TRUE : FALSE, mn, mx) != SM_SUCCESS) {
            return record_custom_error(SM_SHIM_ERR, "sm_eval_edge_bbox", "bounding box failed");
        }
        copy_vec3(mn, out_min);
        copy_vec3(mx, out_max);
        return SM_SHIM_SUCCESS;
    });
}

extern "C" int32_t sm_eval_edge_eval(SmShimBrep* brep, uint32_t edge_idx,
                                     const double* params, uint32_t count,
                                     int32_t arc_length, int32_t face_idx,
                                     double* out_points, double* out_tangents) {
    return ffi_guard("sm_eval_edge_eval", [&]() -> int32_t {
        if (!brep || !params || !out_points || !out_tangents || count == 0) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_edge_eval", "bad argument");
        }
        ensure_context_initialized();
        SmBrep* b = to_brep(brep);
        SmEdge* edge = edge_at(b, edge_idx);
        if (!edge) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_edge_eval", "bad edge index");
        }
        int sign = 1;
        if (face_idx >= 0) {
            SmFace* face = face_at(b, static_cast<uint32_t>(face_idx));
            if (!face) {
                return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_edge_eval", "bad face index");
            }
            bool found = false;
            sign = edgeuse_sign(edge, face, &found);
            if (!found) {
                return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_edge_eval", "face not adjacent to edge");
            }
        }
        for (uint32_t i = 0; i < count; ++i) {
            if (!std::isfinite(params[i]) || params[i] < 0.0 || params[i] > 1.0) {
                return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_edge_eval", "parameter out of range");
            }
            const double t = edge_map_param(edge, params[i], arc_length != 0);
            double point[3];
            double tangent[3];
            const int32_t st = eval_edge_point_tangent(edge, t, point, tangent);
            if (st != SM_SHIM_SUCCESS) {
                return st;
            }
            for (int k = 0; k < 3; ++k) {
                out_points[3 * i + k] = point[k];
                out_tangents[3 * i + k] = sign * tangent[k];
            }
        }
        return SM_SHIM_SUCCESS;
    });
}

extern "C" int32_t sm_eval_edge_frames(SmShimBrep* brep, uint32_t edge_idx,
                                       const double* params, uint32_t count,
                                       int32_t arc_length, int32_t face_idx,
                                       double* out_points, double* out_tangents,
                                       double* out_normals, double* out_binormals,
                                       double* out_curvatures) {
    return ffi_guard("sm_eval_edge_frames", [&]() -> int32_t {
        if (!brep || !params || !out_points || !out_tangents || !out_normals || !out_binormals ||
            !out_curvatures || count == 0) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_edge_frames", "bad argument");
        }
        ensure_context_initialized();
        SmBrep* b = to_brep(brep);
        SmEdge* edge = edge_at(b, edge_idx);
        if (!edge || !edge->GetCurve()) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_edge_frames", "bad edge index");
        }
        int sign = 1;
        if (face_idx >= 0) {
            SmFace* face = face_at(b, static_cast<uint32_t>(face_idx));
            if (!face) {
                return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_edge_frames", "bad face index");
            }
            bool found = false;
            sign = edgeuse_sign(edge, face, &found);
            if (!found) {
                return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_edge_frames", "face not adjacent to edge");
            }
        }
        const SmCurve* curve = edge->GetCurve();
        for (uint32_t i = 0; i < count; ++i) {
            if (!std::isfinite(params[i]) || params[i] < 0.0 || params[i] > 1.0) {
                return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_edge_frames", "parameter out of range");
            }
            const double t = edge_map_param(edge, params[i], arc_length != 0);
            SmVector3d derivs[3];
            if (curve->Evaluate(t, 2, TRUE, derivs) != SM_SUCCESS) {
                return record_custom_error(SM_SHIM_ERR, "sm_eval_edge_frames", "curve evaluation failed");
            }
            SmVector3d d1 = derivs[1];
            const double speed = d1.Length();
            if (speed <= 0.0) {
                return record_custom_error(SM_SHIM_ERR, "sm_eval_edge_frames", "zero tangent");
            }
            SmVector3d tang = d1;
            tang.Unitize();
            const SmVector3d d2 = derivs[2];
            SmVector3d cross = tang * d2;
            const double curvature = cross.Length() / (speed * speed);
            SmVector3d normal;
            if (cross.Length() > 1e-12 * speed) {
                // Principal normal: the part of d2 perpendicular to the tangent.
                normal = d2 - tang * d2.Dot(tang);
                if (normal.Unitize() != SM_SUCCESS) {
                    normal = SmVector3d(0.0, 0.0, 0.0);
                }
            }
            if (normal.Length() <= 0.0) {
                // Zero curvature: a deterministic arbitrary normal.
                const double ax = std::fabs(tang.x);
                const double ay = std::fabs(tang.y);
                const double az = std::fabs(tang.z);
                SmVector3d ref = (ax <= ay && ax <= az) ? SmVector3d(1.0, 0.0, 0.0)
                                 : (ay <= az)           ? SmVector3d(0.0, 1.0, 0.0)
                                                        : SmVector3d(0.0, 0.0, 1.0);
                normal = ref - tang * ref.Dot(tang);
                normal.Unitize();
            }
            SmVector3d binormal = tang * normal;
            binormal.Unitize();
            copy_vec3(derivs[0], out_points + 3 * i);
            out_tangents[3 * i + 0] = sign * tang.x;
            out_tangents[3 * i + 1] = sign * tang.y;
            out_tangents[3 * i + 2] = sign * tang.z;
            copy_vec3(normal, out_normals + 3 * i);
            out_binormals[3 * i + 0] = sign * binormal.x;
            out_binormals[3 * i + 1] = sign * binormal.y;
            out_binormals[3 * i + 2] = sign * binormal.z;
            out_curvatures[i] = curvature;
        }
        return SM_SHIM_SUCCESS;
    });
}

extern "C" int32_t sm_eval_edge_closest(SmShimBrep* brep, uint32_t edge_idx, const double point[3],
                                        int32_t arc_length,
                                        double out_point[3], double* out_param, double* out_distance) {
    return ffi_guard("sm_eval_edge_closest", [&]() -> int32_t {
        if (!brep || !finite3(point) || !out_point || !out_param || !out_distance) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_edge_closest", "bad argument");
        }
        ensure_context_initialized();
        SmEdge* edge = edge_at(to_brep(brep), edge_idx);
        if (!edge) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_edge_closest", "bad edge index");
        }
        const SmPoint3d p(point[0], point[1], point[2]);
        SmPoint3d cp;
        double param = 0.0;
        double dist = 0.0;
        if (SmApiEdgeClosestPoint(edge, p, cp, param, dist) != SM_SUCCESS) {
            return record_custom_error(SM_SHIM_ERR, "sm_eval_edge_closest", "closest point failed");
        }
        copy_vec3(cp, out_point);
        *out_param = edge_unmap_param(edge, param, arc_length != 0);
        *out_distance = dist;
        return SM_SHIM_SUCCESS;
    });
}

extern "C" int32_t sm_eval_edge_moments(SmShimBrep* brep, uint32_t edge_idx, double accuracy,
                                        double* out_length, double out_centroid[3], double out_inertia[6]) {
    return ffi_guard("sm_eval_edge_moments", [&]() -> int32_t {
        if (!brep || !out_length || !out_centroid || !out_inertia ||
            !std::isfinite(accuracy) || accuracy <= 0.0) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_edge_moments", "bad argument");
        }
        ensure_context_initialized();
        SmEdge* edge = edge_at(to_brep(brep), edge_idx);
        if (!edge || !edge->GetCurve()) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_edge_moments", "bad edge index");
        }
        const SmCurve* curve = edge->GetCurve();
        const SmExtent1d ivl = edge->GetInterval();
        const double t0 = ivl.GetMin();
        const double t1 = ivl.GetMax();
        const int n = 256;
        const double dt = (t1 - t0) / n;
        double length = 0.0;
        double mx = 0.0;
        double my = 0.0;
        double mz = 0.0;
        double ixx = 0.0;
        double iyy = 0.0;
        double izz = 0.0;
        double iyz = 0.0;
        double izx = 0.0;
        double ixy = 0.0;
        for (int i = 0; i < n; ++i) {
            const double t = t0 + (i + 0.5) * dt;
            SmVector3d derivs[2];
            if (curve->Evaluate(t, 1, TRUE, derivs) != SM_SUCCESS) {
                return record_custom_error(SM_SHIM_ERR, "sm_eval_edge_moments", "curve evaluation failed");
            }
            const double w = derivs[1].Length() * dt;
            const double x = derivs[0].x;
            const double y = derivs[0].y;
            const double z = derivs[0].z;
            length += w;
            mx += w * x;
            my += w * y;
            mz += w * z;
            ixx += w * (y * y + z * z);
            iyy += w * (x * x + z * z);
            izz += w * (x * x + y * y);
            iyz += w * y * z;
            izx += w * z * x;
            ixy += w * x * y;
        }
        *out_length = length;
        if (length > 0.0) {
            out_centroid[0] = mx / length;
            out_centroid[1] = my / length;
            out_centroid[2] = mz / length;
        } else {
            out_centroid[0] = 0.0;
            out_centroid[1] = 0.0;
            out_centroid[2] = 0.0;
        }
        out_inertia[0] = ixx;
        out_inertia[1] = iyy;
        out_inertia[2] = izz;
        out_inertia[3] = iyz;
        out_inertia[4] = izx;
        out_inertia[5] = ixy;
        return SM_SHIM_SUCCESS;
    });
}

extern "C" int32_t sm_eval_face_uv_domain(SmShimBrep* brep, uint32_t face_idx, double out[4]) {
    return ffi_guard("sm_eval_face_uv_domain", [&]() -> int32_t {
        if (!brep || !out) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_face_uv_domain", "null argument");
        }
        ensure_context_initialized();
        SmFace* face = face_at(to_brep(brep), face_idx);
        if (!face) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_face_uv_domain", "bad face index");
        }
        const SmExtent2d dom = face->GetUVDomain();
        out[0] = dom.GetUMin();
        out[1] = dom.GetUMax();
        out[2] = dom.GetVMin();
        out[3] = dom.GetVMax();
        return SM_SHIM_SUCCESS;
    });
}

extern "C" int32_t sm_eval_face_eval(SmShimBrep* brep, uint32_t face_idx,
                                     const double* uvs, uint32_t count,
                                     double* out_points, double* out_normals, double* out_xdirs) {
    return ffi_guard("sm_eval_face_eval", [&]() -> int32_t {
        if (!brep || !uvs || !out_points || !out_normals || !out_xdirs || count == 0) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_face_eval", "bad argument");
        }
        ensure_context_initialized();
        SmFace* face = face_at(to_brep(brep), face_idx);
        if (!face || !face->GetSurface()) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_face_eval", "bad face index");
        }
        const SmSurface* surf = face->GetSurface();
        const SmExtent2d dom = face->GetUVDomain();
        const bool flip = !face_orientation_same(face);
        for (uint32_t i = 0; i < count; ++i) {
            const double u = uvs[2 * i + 0];
            const double v = uvs[2 * i + 1];
            if (!std::isfinite(u) || !std::isfinite(v)) {
                return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_face_eval", "parameter not finite");
            }
            const SmPoint2d uv(dom.GetUMin() + u * (dom.GetUMax() - dom.GetUMin()),
                               dom.GetVMin() + v * (dom.GetVMax() - dom.GetVMin()));
            SmPoint3d pt;
            SmVector3d du;
            SmVector3d dv;
            if (surf->Evaluate1stDerivatives(uv, TRUE, TRUE, pt, du, dv) != SM_SUCCESS) {
                return record_custom_error(SM_SHIM_ERR, "sm_eval_face_eval", "surface evaluation failed");
            }
            SmVector3d normal = du * dv;
            if (normal.Unitize() != SM_SUCCESS) {
                return record_custom_error(SM_SHIM_ERR, "sm_eval_face_eval", "degenerate normal");
            }
            if (flip) {
                normal = normal * -1.0;
            }
            SmVector3d xdir = du - normal * du.Dot(normal);
            if (xdir.Unitize() != SM_SUCCESS) {
                xdir = dv - normal * dv.Dot(normal);
                if (xdir.Unitize() != SM_SUCCESS) {
                    return record_custom_error(SM_SHIM_ERR, "sm_eval_face_eval", "degenerate tangent plane");
                }
            }
            copy_vec3(pt, out_points + 3 * i);
            copy_vec3(normal, out_normals + 3 * i);
            copy_vec3(xdir, out_xdirs + 3 * i);
        }
        return SM_SHIM_SUCCESS;
    });
}

extern "C" int32_t sm_eval_face_classify(SmShimBrep* brep, uint32_t face_idx, const double uv[2],
                                         int32_t* out_classification) {
    return ffi_guard("sm_eval_face_classify", [&]() -> int32_t {
        if (!brep || !uv || !out_classification || !std::isfinite(uv[0]) || !std::isfinite(uv[1])) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_face_classify", "bad argument");
        }
        ensure_context_initialized();
        SmFace* face = face_at(to_brep(brep), face_idx);
        if (!face) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_face_classify", "bad face index");
        }
        const SmExtent2d dom = face->GetUVDomain();
        const SmPoint2d at(dom.GetUMin() + uv[0] * (dom.GetUMax() - dom.GetUMin()),
                           dom.GetVMin() + uv[1] * (dom.GetVMax() - dom.GetVMin()));
        int classification = SM_PC_UNKNOWN;
        if (SmApiFaceClassifyUV(face, at, classification) != SM_SUCCESS) {
            return record_custom_error(SM_SHIM_ERR, "sm_eval_face_classify", "classification failed");
        }
        if (classification == SM_PC_FACE) {
            *out_classification = 1;
        } else if (classification == SM_PC_EDGE || classification == SM_PC_VERTEX) {
            *out_classification = 2;
        } else {
            *out_classification = 0;
        }
        return SM_SHIM_SUCCESS;
    });
}

extern "C" int32_t sm_eval_face_normal_at(SmShimBrep* brep, uint32_t face_idx, const double point[3],
                                          double out_normal[3]) {
    return ffi_guard("sm_eval_face_normal_at", [&]() -> int32_t {
        if (!brep || !finite3(point) || !out_normal) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_face_normal_at", "bad argument");
        }
        ensure_context_initialized();
        SmFace* face = face_at(to_brep(brep), face_idx);
        if (!face || !face->GetSurface()) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_face_normal_at", "bad face index");
        }
        const SmPoint3d p(point[0], point[1], point[2]);
        SmPoint3d cp;
        double dist = 0.0;
        if (SmApiFaceClosestPoint(face, p, cp, dist) != SM_SUCCESS) {
            return record_custom_error(SM_SHIM_ERR, "sm_eval_face_normal_at", "closest point failed");
        }
        SmTArray<SmPoint2d> uvs;
        double ignored = 0.0;
        SmPoint3d again;
        if (SmApiSurfaceClosestPoint(face->GetSurface(), cp, again, uvs, ignored) != SM_SUCCESS ||
            uvs.GetSize() == 0) {
            return record_custom_error(SM_SHIM_ERR, "sm_eval_face_normal_at", "parameter recovery failed");
        }
        SmVector3d normal;
        if (face->GetSurface()->EvaluateNormal(uvs[0], TRUE, TRUE, normal) != SM_SUCCESS) {
            return record_custom_error(SM_SHIM_ERR, "sm_eval_face_normal_at", "normal evaluation failed");
        }
        if (!face_orientation_same(face)) {
            normal = normal * -1.0;
        }
        copy_vec3(normal, out_normal);
        return SM_SHIM_SUCCESS;
    });
}

extern "C" int32_t sm_eval_face_closest(SmShimBrep* brep, uint32_t face_idx, const double point[3],
                                        int32_t extend,
                                        double out_point[3], double out_uv[2], double* out_distance) {
    return ffi_guard("sm_eval_face_closest", [&]() -> int32_t {
        if (!brep || !finite3(point) || !out_point || !out_uv || !out_distance) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_face_closest", "bad argument");
        }
        ensure_context_initialized();
        SmFace* face = face_at(to_brep(brep), face_idx);
        if (!face) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_face_closest", "bad face index");
        }
        const SmPoint3d p(point[0], point[1], point[2]);
        SmPoint3d cp;
        double param[2] = {0.0, 0.0};
        double dist = 0.0;
        const int32_t st = closest_on_entity(to_brep(brep), SM_EVAL_FACE, face_idx, p,
                                             extend != 0, cp, param, dist);
        if (st != SM_SHIM_SUCCESS) {
            return st;
        }
        copy_vec3(cp, out_point);
        out_uv[0] = param[0];
        out_uv[1] = param[1];
        *out_distance = dist;
        return SM_SHIM_SUCCESS;
    });
}

extern "C" int32_t sm_eval_brep_closest(SmShimBrep* brep, const double point[3],
                                        double out_point[3], double* out_distance) {
    return ffi_guard("sm_eval_brep_closest", [&]() -> int32_t {
        if (!brep || !finite3(point) || !out_point || !out_distance) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_brep_closest", "bad argument");
        }
        ensure_context_initialized();
        const SmPoint3d p(point[0], point[1], point[2]);
        SmPoint3d cp;
        double dist = 0.0;
        if (SmApiGetClosestPoint(to_brep(brep), p, cp, dist) != SM_SUCCESS) {
            return record_custom_error(SM_SHIM_ERR, "sm_eval_brep_closest", "closest point failed");
        }
        copy_vec3(cp, out_point);
        *out_distance = dist;
        return SM_SHIM_SUCCESS;
    });
}

extern "C" int32_t sm_eval_face_moments(SmShimBrep* brep, uint32_t face_idx, double accuracy,
                                        double* out_area, double out_centroid[3], double out_inertia[6]) {
    return ffi_guard("sm_eval_face_moments", [&]() -> int32_t {
        if (!brep || !out_area || !out_centroid || !out_inertia ||
            !std::isfinite(accuracy) || accuracy <= 0.0) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_face_moments", "bad argument");
        }
        ensure_context_initialized();
        SmFace* face = face_at(to_brep(brep), face_idx);
        if (!face || !face->GetSurface()) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_face_moments", "bad face index");
        }
        const SmSurface* surf = face->GetSurface();
        const SmExtent2d dom = face->GetUVDomain();
        const double u0 = dom.GetUMin();
        const double u1 = dom.GetUMax();
        const double v0 = dom.GetVMin();
        const double v1 = dom.GetVMax();
        const int n = 48;
        const double du = (u1 - u0) / n;
        const double dv = (v1 - v0) / n;
        double area = 0.0;
        double mx = 0.0;
        double my = 0.0;
        double mz = 0.0;
        double ixx = 0.0;
        double iyy = 0.0;
        double izz = 0.0;
        double iyz = 0.0;
        double izx = 0.0;
        double ixy = 0.0;
        for (int i = 0; i < n; ++i) {
            for (int j = 0; j < n; ++j) {
                const SmPoint2d uv(u0 + (i + 0.5) * du, v0 + (j + 0.5) * dv);
                int classification = SM_PC_UNKNOWN;
                if (SmApiFaceClassifyUV(face, uv, classification) != SM_SUCCESS ||
                    classification == SM_PC_UNKNOWN) {
                    continue;
                }
                SmPoint3d pt;
                SmVector3d su;
                SmVector3d sv;
                if (surf->Evaluate1stDerivatives(uv, TRUE, TRUE, pt, su, sv) != SM_SUCCESS) {
                    continue;
                }
                const SmVector3d cross = su * sv;
                const double w = cross.Length() * du * dv;
                const double x = pt.x;
                const double y = pt.y;
                const double z = pt.z;
                area += w;
                mx += w * x;
                my += w * y;
                mz += w * z;
                ixx += w * (y * y + z * z);
                iyy += w * (x * x + z * z);
                izz += w * (x * x + y * y);
                iyz += w * y * z;
                izx += w * z * x;
                ixy += w * x * y;
            }
        }
        *out_area = area;
        if (area > 0.0) {
            out_centroid[0] = mx / area;
            out_centroid[1] = my / area;
            out_centroid[2] = mz / area;
        } else {
            out_centroid[0] = 0.0;
            out_centroid[1] = 0.0;
            out_centroid[2] = 0.0;
        }
        out_inertia[0] = ixx;
        out_inertia[1] = iyy;
        out_inertia[2] = izz;
        out_inertia[3] = iyz;
        out_inertia[4] = izx;
        out_inertia[5] = ixy;
        return SM_SHIM_SUCCESS;
    });
}

namespace {

// Pattern-search maximize of |point(u,v) - other| over the normalized UV box.
void polish_face_uv(SmBrep* b, uint32_t idx, const SmPoint3d& other, double uv[2]) {
    double step = 0.25;
    SmPoint3d pt;
    double best = entity_point_at(b, SM_EVAL_FACE, idx, uv[0], uv[1], pt)
        ? pt.DistanceBetween(other) : -1.0;
    for (int round = 0; round < 24; ++round) {
        bool improved = false;
        for (int du = -1; du <= 1; ++du) {
            for (int dv = -1; dv <= 1; ++dv) {
                if (du == 0 && dv == 0) {
                    continue;
                }
                const double u = std::min(1.0, std::max(0.0, uv[0] + du * step));
                const double v = std::min(1.0, std::max(0.0, uv[1] + dv * step));
                if (entity_point_at(b, SM_EVAL_FACE, idx, u, v, pt)) {
                    const double d = pt.DistanceBetween(other);
                    if (d > best) {
                        best = d;
                        uv[0] = u;
                        uv[1] = v;
                        improved = true;
                    }
                }
            }
        }
        if (!improved) {
            step *= 0.5;
            if (step < 1e-9) {
                break;
            }
        }
    }
}

} // namespace

extern "C" int32_t sm_eval_entity_distance(SmShimBrep* brep_a, uint32_t kind_a, uint32_t idx_a,
                                           SmShimBrep* brep_b, uint32_t kind_b, uint32_t idx_b,
                                           int32_t maximum, int32_t extend_a, int32_t extend_b,
                                           double out_point_a[3], double out_param_a[2],
                                           double out_point_b[3], double out_param_b[2],
                                           double* out_distance) {
    return ffi_guard("sm_eval_entity_distance", [&]() -> int32_t {
        if (!brep_a || !brep_b || !out_point_a || !out_param_a || !out_point_b || !out_param_b ||
            !out_distance) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_entity_distance", "null argument");
        }
        if (kind_a > SM_EVAL_BODY || kind_b > SM_EVAL_BODY) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_eval_entity_distance", "bad entity kind");
        }
        ensure_context_initialized();
        SmBrep* a = to_brep(brep_a);
        SmBrep* b = to_brep(brep_b);
        const bool ext_a = extend_a != 0;
        const bool ext_b = extend_b != 0;

        if (maximum == 0) {
            std::vector<SmPoint3d> seeds_a;
            std::vector<SmPoint3d> seeds_b;
            seed_points(a, kind_a, idx_a, seeds_a);
            seed_points(b, kind_b, idx_b, seeds_b);
            if (seeds_a.empty() || seeds_b.empty()) {
                return record_custom_error(SM_SHIM_ERR, "sm_eval_entity_distance", "no seed points");
            }
            double best = std::numeric_limits<double>::max();
            SmPoint3d pa = seeds_a[0];
            SmPoint3d pb = seeds_b[0];
            double param[2] = {0.0, 0.0};
            for (const SmPoint3d& seed : seeds_a) {
                SmPoint3d cp;
                double dist = 0.0;
                if (closest_on_entity(b, kind_b, idx_b, seed, ext_b, cp, param, dist) == SM_SHIM_SUCCESS &&
                    dist < best) {
                    best = dist;
                    pa = seed;
                    pb = cp;
                }
            }
            for (const SmPoint3d& seed : seeds_b) {
                SmPoint3d cp;
                double dist = 0.0;
                if (closest_on_entity(a, kind_a, idx_a, seed, ext_a, cp, param, dist) == SM_SHIM_SUCCESS &&
                    dist < best) {
                    best = dist;
                    pa = cp;
                    pb = seed;
                }
            }
            // Alternate projections from the best seed pair.
            for (int iter = 0; iter < 64; ++iter) {
                SmPoint3d na;
                SmPoint3d nb;
                double dist = 0.0;
                if (closest_on_entity(a, kind_a, idx_a, pb, ext_a, na, param, dist) != SM_SHIM_SUCCESS) {
                    break;
                }
                if (closest_on_entity(b, kind_b, idx_b, na, ext_b, nb, param, dist) != SM_SHIM_SUCCESS) {
                    break;
                }
                const double moved = na.DistanceBetween(pa) + nb.DistanceBetween(pb);
                pa = na;
                pb = nb;
                if (moved < 1e-13) {
                    break;
                }
            }
            double param_a[2] = {0.0, 0.0};
            double param_b[2] = {0.0, 0.0};
            double dist = 0.0;
            if (closest_on_entity(a, kind_a, idx_a, pb, ext_a, pa, param_a, dist) != SM_SHIM_SUCCESS) {
                return record_custom_error(SM_SHIM_ERR, "sm_eval_entity_distance", "closest point failed");
            }
            if (closest_on_entity(b, kind_b, idx_b, pa, ext_b, pb, param_b, dist) != SM_SHIM_SUCCESS) {
                return record_custom_error(SM_SHIM_ERR, "sm_eval_entity_distance", "closest point failed");
            }
            copy_vec3(pa, out_point_a);
            copy_vec3(pb, out_point_b);
            out_param_a[0] = param_a[0];
            out_param_a[1] = param_a[1];
            out_param_b[0] = param_b[0];
            out_param_b[1] = param_b[1];
            *out_distance = pa.DistanceBetween(pb);
            return SM_SHIM_SUCCESS;
        }

        // Maximum distance: dense deterministic sampling, then a local polish
        // on the parameterized sides.
        std::vector<SmPoint3d> seeds_a;
        std::vector<SmPoint3d> seeds_b;
        seed_points(a, kind_a, idx_a, seeds_a);
        seed_points(b, kind_b, idx_b, seeds_b);
        if (seeds_a.empty() || seeds_b.empty()) {
            return record_custom_error(SM_SHIM_ERR, "sm_eval_entity_distance", "no seed points");
        }
        double best = -1.0;
        SmPoint3d pa = seeds_a[0];
        SmPoint3d pb = seeds_b[0];
        for (const SmPoint3d& sa : seeds_a) {
            for (const SmPoint3d& sb : seeds_b) {
                const double d = sa.DistanceBetween(sb);
                if (d > best) {
                    best = d;
                    pa = sa;
                    pb = sb;
                }
            }
        }
        double uv_a[2] = {0.0, 0.0};
        double uv_b[2] = {0.0, 0.0};
        for (int round = 0; round < 3; ++round) {
            if (kind_a == SM_EVAL_EDGE) {
                // Recover the current parameter by projection, then polish.
                SmPoint3d cp;
                double param[2] = {0.0, 0.0};
                double dist = 0.0;
                if (closest_on_entity(a, kind_a, idx_a, pa, false, cp, param, dist) == SM_SHIM_SUCCESS) {
                    uv_a[0] = polish_edge_param(a, idx_a, pb, std::max(0.0, param[0] - 0.15),
                                                std::min(1.0, param[0] + 0.15));
                    entity_point_at(a, kind_a, idx_a, uv_a[0], 0.0, pa);
                }
            } else if (kind_a == SM_EVAL_FACE) {
                SmPoint3d cp;
                double param[2] = {0.0, 0.0};
                double dist = 0.0;
                if (closest_on_entity(a, kind_a, idx_a, pa, false, cp, param, dist) == SM_SHIM_SUCCESS) {
                    uv_a[0] = param[0];
                    uv_a[1] = param[1];
                }
                polish_face_uv(a, idx_a, pb, uv_a);
                entity_point_at(a, kind_a, idx_a, uv_a[0], uv_a[1], pa);
            }
            if (kind_b == SM_EVAL_EDGE) {
                SmPoint3d cp;
                double param[2] = {0.0, 0.0};
                double dist = 0.0;
                if (closest_on_entity(b, kind_b, idx_b, pb, false, cp, param, dist) == SM_SHIM_SUCCESS) {
                    uv_b[0] = polish_edge_param(b, idx_b, pa, std::max(0.0, param[0] - 0.15),
                                                std::min(1.0, param[0] + 0.15));
                    entity_point_at(b, kind_b, idx_b, uv_b[0], 0.0, pb);
                }
            } else if (kind_b == SM_EVAL_FACE) {
                SmPoint3d cp;
                double param[2] = {0.0, 0.0};
                double dist = 0.0;
                if (closest_on_entity(b, kind_b, idx_b, pb, false, cp, param, dist) == SM_SHIM_SUCCESS) {
                    uv_b[0] = param[0];
                    uv_b[1] = param[1];
                }
                polish_face_uv(b, idx_b, pa, uv_b);
                entity_point_at(b, kind_b, idx_b, uv_b[0], uv_b[1], pb);
            }
        }
        copy_vec3(pa, out_point_a);
        copy_vec3(pb, out_point_b);
        out_param_a[0] = uv_a[0];
        out_param_a[1] = uv_a[1];
        out_param_b[0] = uv_b[0];
        out_param_b[1] = uv_b[1];
        *out_distance = pa.DistanceBetween(pb);
        return SM_SHIM_SUCCESS;
    });
}
