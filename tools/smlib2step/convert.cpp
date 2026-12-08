// Direct SmBrep -> TopoDS conversion (ADR-003). Ground truth established by
// probe (2026-12-08, WORKLOG #011): SMLib face UV domains are in radians for
// periodic analytic surfaces ([0, 2pi] x [v0, v1] for a full cylinder side), the
// SmSTEPSurface wrapper only converts to the degree-valued STEP convention, and
// every edgeuse UV trim curve is an SmBSplineCurve whose parameter range equals
// the 3D edge curve's range (SameParameter holds). A periodic face's loop uses
// the seam edge twice; each use carries its own pcurve (u=0 and u=2pi).
#include "convert.hpp"

// SMLib
#include <SmApiGeneral.h>
#include <SmApiQueries.h>
#include <SmBrep.h>
#include <SmFace.h>
#include <SmEdge.h>
#include <SmEdgeuse.h>
#include <SmFaceuse.h>
#include <SmRegion.h>
#include <SmVertex.h>
#include <SmSurface.h>
#include <SmPlane.h>
#include <SmCylinder.h>
#include <SmCone.h>
#include <SmSphere.h>
#include <SmTorus.h>
#include <SmBSplineSurface.h>
#include <SmBSplineCurve.h>
#include <SmLine.h>
#include <SmCircle.h>
#include <SmEllipse.h>

// OCCT
#include <BRep_Builder.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepGProp.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <Geom_Plane.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_Line.hxx>
#include <Geom_Circle.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_Line.hxx>
#include <gp_Ax2d.hxx>
#include <IntCurvesFace_ShapeIntersector.hxx>
#include <IntCurveSurface_IntersectionPoint.hxx>
#include <TColgp_Array1OfPnt.hxx>
#include <TColgp_Array1OfPnt2d.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TColStd_Array1OfInteger.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
#include <Standard_Type.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>
#include <TopAbs.hxx>
#include <gp_Ax3.hxx>
#include <gp_Pnt.hxx>
#include <gp_Dir.hxx>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>
#include <gp_Cone.hxx>
#include <gp_Sphere.hxx>
#include <gp_Torus.hxx>

#include <map>
#include <vector>
#include <string>
#include <cmath>
#include <algorithm>
#include <cstdio>

namespace {

// ---------------------------------------------------------------------------
// Small geometry helpers
// ---------------------------------------------------------------------------

gp_Ax3 to_ax3(const SmAxis2Placement& pos) {
    return gp_Ax3(
        gp_Pnt(pos.GetOriginRef().x, pos.GetOriginRef().y, pos.GetOriginRef().z),
        gp_Dir(pos.GetZAxis().x, pos.GetZAxis().y, pos.GetZAxis().z),
        gp_Dir(pos.GetXAxisRef().x, pos.GetXAxisRef().y, pos.GetXAxisRef().z));
}

gp_Ax2 to_ax2(const SmAxis2Placement& pos) {
    return gp_Ax2(
        gp_Pnt(pos.GetOriginRef().x, pos.GetOriginRef().y, pos.GetOriginRef().z),
        gp_Dir(pos.GetZAxis().x, pos.GetZAxis().y, pos.GetZAxis().z),
        gp_Dir(pos.GetXAxisRef().x, pos.GetXAxisRef().y, pos.GetXAxisRef().z));
}

// 3D curve: SmLine / SmCircle / SmBSplineCurve (the kinds SMLib emits for the
// geometry smlib2step converts today). Anything else is a named error, never a
// silent approximation.
Handle(Geom_Curve) curve_to_geom(const SmCurve* c, std::string& err) {
    if (!c) {
        err = "edge has no 3D curve";
        return nullptr;
    }
    const SM_TYPE t = c->GetType();
    if (t == SmLine_TYPE) {
        const SmLine* l = static_cast<const SmLine*>(c);
        SmPoint3d pt;
        SmVector3d dir;
        if (l->GetCanonical(pt, dir) != SM_SUCCESS) {
            err = "SmLine::GetCanonical failed";
            return nullptr;
        }
        return new Geom_Line(gp_Pnt(pt.x, pt.y, pt.z),
                             gp_Dir(dir.x, dir.y, dir.z));
    }
    if (t == SmCircle_TYPE) {
        const SmCircle* ci = static_cast<const SmCircle*>(c);
        SmAxis2Placement pos;
        double r = 0.0;
        if (ci->GetCanonical(pos, r) != SM_SUCCESS) {
            err = "SmCircle::GetCanonical failed";
            return nullptr;
        }
        return new Geom_Circle(gp_Circ(to_ax2(pos), r));
    }
    if (t == SmBSplineCurve_TYPE) {
        const SmBSplineCurve* bs = static_cast<const SmBSplineCurve*>(c);
        ULONG dim = 0, deg = 0;
        SmTArray<SmPoint3d> cps;
        SmBSplineCurveForm form;
        SmTArray<ULONG> mults;
        SmTArray<double> knots;
        SmKnotType kt;
        SmTArray<double> weights;
        if (bs->GetCanonical(dim, deg, cps, form, mults, knots, kt, weights) != SM_SUCCESS) {
            err = "SmBSplineCurve::GetCanonical failed";
            return nullptr;
        }
        if (cps.GetSize() == 0 || knots.GetSize() == 0 || mults.GetSize() != knots.GetSize()) {
            err = "SmBSplineCurve has empty poles or knot vectors";
            return nullptr;
        }
        TColgp_Array1OfPnt poles(1, static_cast<Standard_Integer>(cps.GetSize()));
        for (ULONG i = 0; i < cps.GetSize(); ++i) {
            poles.SetValue(static_cast<Standard_Integer>(i + 1),
                           gp_Pnt(cps[i].x, cps[i].y, cps[i].z));
        }
        TColStd_Array1OfReal kn(1, static_cast<Standard_Integer>(knots.GetSize()));
        TColStd_Array1OfInteger mu(1, static_cast<Standard_Integer>(mults.GetSize()));
        for (ULONG i = 0; i < knots.GetSize(); ++i) {
            kn.SetValue(static_cast<Standard_Integer>(i + 1), knots[i]);
            mu.SetValue(static_cast<Standard_Integer>(i + 1),
                        static_cast<Standard_Integer>(mults[i]));
        }
        if (!weights.IsEmpty()) {
            TColStd_Array1OfReal w(1, static_cast<Standard_Integer>(weights.GetSize()));
            for (ULONG i = 0; i < weights.GetSize(); ++i) {
                w.SetValue(static_cast<Standard_Integer>(i + 1), weights[i]);
            }
            return new Geom_BSplineCurve(poles, w, kn, mu,
                                         static_cast<Standard_Integer>(deg));
        }
        return new Geom_BSplineCurve(poles, kn, mu,
                                     static_cast<Standard_Integer>(deg));
    }
    err = "unsupported edge curve type " + std::to_string(static_cast<long>(t));
    return nullptr;
}

// Face surface: the five analytic kinds plus B-spline surfaces.
Handle(Geom_Surface) surface_to_geom(const SmSurface* s, std::string& err) {
    if (!s) {
        err = "face has no surface";
        return nullptr;
    }
    const SM_TYPE t = s->GetType();
    if (t == SmPlane_TYPE) {
        const SmPlane* p = static_cast<const SmPlane*>(s);
        return new Geom_Plane(to_ax3(p->GetPosition()));
    }
    if (t == SmCylinder_TYPE) {
        const SmCylinder* cy = static_cast<const SmCylinder*>(s);
        SmAxis2Placement pos;
        double r = 0.0;
        if (cy->GetCanonical(pos, r) != SM_SUCCESS) {
            err = "SmCylinder::GetCanonical failed";
            return nullptr;
        }
        return new Geom_CylindricalSurface(to_ax3(pos), r);
    }
    if (t == SmCone_TYPE) {
        const SmCone* co = static_cast<const SmCone*>(s);
        SmAxis2Placement pos;
        double r = 0.0, semi_deg = 0.0;
        if (co->GetCanonical(pos, r, semi_deg) != SM_SUCCESS) {
            err = "SmCone::GetCanonical failed";
            return nullptr;
        }
        // SMLib encodes circular fillet surfaces as cones with a zero
        // semi-angle (probed 2026-12-08, WORKLOG #011): a cylinder.
        if (std::fabs(semi_deg) < 1.0e-9) {
            return new Geom_CylindricalSurface(to_ax3(pos), r);
        }
        // SMLib reports the semi-angle in degrees; OCCT takes radians.
        return new Geom_ConicalSurface(gp_Cone(to_ax3(pos), semi_deg * M_PI / 180.0, r));
    }
    if (t == SmSphere_TYPE) {
        const SmSphere* sp = static_cast<const SmSphere*>(s);
        SmAxis2Placement pos;
        double r = 0.0;
        if (sp->GetCanonical(pos, r) != SM_SUCCESS) {
            err = "SmSphere::GetCanonical failed";
            return nullptr;
        }
        return new Geom_SphericalSurface(gp_Sphere(to_ax3(pos), r));
    }
    if (t == SmTorus_TYPE) {
        const SmTorus* to = static_cast<const SmTorus*>(s);
        SmAxis2Placement pos;
        double rmaj = 0.0, rmin = 0.0;
        if (to->GetCanonical(pos, rmaj, rmin) != SM_SUCCESS) {
            err = "SmTorus::GetCanonical failed";
            return nullptr;
        }
        return new Geom_ToroidalSurface(gp_Torus(to_ax3(pos), rmaj, rmin));
    }
    if (t == SmBSplineSurface_TYPE) {
        const SmBSplineSurface* bs = static_cast<const SmBSplineSurface*>(s);
        ULONG udeg = 0, vdeg = 0;
        SmTArray<SmPoint3d> cps;
        SmBSplineSurfaceForm form;
        SmTArray<ULONG> umults, vmults;
        SmTArray<double> uknots, vknots;
        SmKnotType kt;
        SmTArray<double> weights;
        if (bs->GetCanonical(udeg, vdeg, cps, form, umults, vmults, uknots, vknots, kt,
                             weights) != SM_SUCCESS) {
            err = "SmBSplineSurface::GetCanonical failed";
            return nullptr;
        }
        if (cps.GetSize() == 0 || uknots.GetSize() == 0 || vknots.GetSize() == 0 ||
            umults.GetSize() != uknots.GetSize() || vmults.GetSize() != vknots.GetSize()) {
            err = "SmBSplineSurface has empty poles or knot vectors";
            return nullptr;
        }
        // Pole count from the knot vectors (sum of multiplicities minus the
        // clamped end duplicates): nu = 1 + sum(umults) - 2 for a clamped
        // surface; the cross-check against cps below picks the actual layout.
        ULONG nu = 1, nv = 1;
        for (ULONG i = 0; i < umults.GetSize(); ++i) nu += umults[i];
        for (ULONG i = 0; i < vmults.GetSize(); ++i) nv += vmults[i];
        nu = nu > 2 ? nu - 2 : 1;
        nv = nv > 2 ? nv - 2 : 1;
        if (cps.GetSize() != nu * nv) {
            err = "SmBSplineSurface control point count does not match knot vectors";
            return nullptr;
        }
        TColgp_Array2OfPnt poles2(1, static_cast<Standard_Integer>(nu),
                                  1, static_cast<Standard_Integer>(nv));
        // Grid layout not yet probed [I]: assume v-major (v index slowest,
        // cps[j * nu + i]). The nu*nv count cross-check above fails loudly on a
        // wrong guess only when the counts differ, so a layout error would
        // surface as a round-trip failure — verify with a probe before any
        // B-spline-surface case is relied on (filleted-box case, WORKLOG #011).
        for (ULONG i = 0; i < nu; ++i) {
            for (ULONG j = 0; j < nv; ++j) {
                const SmPoint3d& p = cps[j * nu + i];
                poles2.SetValue(static_cast<Standard_Integer>(i + 1),
                                static_cast<Standard_Integer>(j + 1),
                                gp_Pnt(p.x, p.y, p.z));
            }
        }
        TColStd_Array1OfReal ku(1, static_cast<Standard_Integer>(uknots.GetSize()));
        TColStd_Array1OfReal kv(1, static_cast<Standard_Integer>(vknots.GetSize()));
        TColStd_Array1OfInteger mu(1, static_cast<Standard_Integer>(umults.GetSize()));
        TColStd_Array1OfInteger mv(1, static_cast<Standard_Integer>(vmults.GetSize()));
        for (ULONG i = 0; i < uknots.GetSize(); ++i) {
            ku.SetValue(static_cast<Standard_Integer>(i + 1), uknots[i]);
            mu.SetValue(static_cast<Standard_Integer>(i + 1),
                        static_cast<Standard_Integer>(umults[i]));
        }
        for (ULONG i = 0; i < vknots.GetSize(); ++i) {
            kv.SetValue(static_cast<Standard_Integer>(i + 1), vknots[i]);
            mv.SetValue(static_cast<Standard_Integer>(i + 1),
                        static_cast<Standard_Integer>(vmults[i]));
        }
        if (!weights.IsEmpty()) {
            if (weights.GetSize() != cps.GetSize()) {
                err = "SmBSplineSurface weight count does not match poles";
                return nullptr;
            }
            TColStd_Array2OfReal w2(1, static_cast<Standard_Integer>(nu),
                                    1, static_cast<Standard_Integer>(nv));
            for (ULONG i = 0; i < nu; ++i) {
                for (ULONG j = 0; j < nv; ++j) {
                    w2.SetValue(static_cast<Standard_Integer>(i + 1),
                                static_cast<Standard_Integer>(j + 1),
                                weights[j * nu + i]);
                }
            }
            return new Geom_BSplineSurface(
                poles2, w2, ku, kv, mu, mv,
                static_cast<Standard_Integer>(udeg),
                static_cast<Standard_Integer>(vdeg));
        }
        return new Geom_BSplineSurface(
            poles2, ku, kv, mu, mv,
            static_cast<Standard_Integer>(udeg),
            static_cast<Standard_Integer>(vdeg));
    }
    err = "unsupported surface type " + std::to_string(static_cast<long>(t));
    return nullptr;
}

// 2D pcurve: an SmBSplineCurve in the face's UV domain (SMLib stores every UV
// trim as a B-spline, even for analytic boundaries; the line and circle pcurves
// are exact degree-1 / degree-2 forms).
Handle(Geom2d_Curve) uv_to_geom2d(const SmBSplineCurve* pc, std::string& err) {
    if (!pc) {
        err = "edge has no UV trim curve for this face";
        return nullptr;
    }
    ULONG dim = 0, deg = 0;
    SmTArray<SmPoint3d> cps;
    SmBSplineCurveForm form;
    SmTArray<ULONG> mults;
    SmTArray<double> knots;
    SmKnotType kt;
    SmTArray<double> weights;
    if (pc->GetCanonical(dim, deg, cps, form, mults, knots, kt, weights) != SM_SUCCESS) {
        err = "UV trim curve GetCanonical failed";
        return nullptr;
    }
    if (cps.GetSize() == 0 || knots.GetSize() == 0 || mults.GetSize() != knots.GetSize()) {
        err = "UV trim curve has empty poles or knot vectors";
        return nullptr;
    }
    TColgp_Array1OfPnt2d poles(1, static_cast<Standard_Integer>(cps.GetSize()));
    for (ULONG i = 0; i < cps.GetSize(); ++i) {
        poles.SetValue(static_cast<Standard_Integer>(i + 1), gp_Pnt2d(cps[i].x, cps[i].y));
    }
    TColStd_Array1OfReal kn(1, static_cast<Standard_Integer>(knots.GetSize()));
    TColStd_Array1OfInteger mu(1, static_cast<Standard_Integer>(mults.GetSize()));
    for (ULONG i = 0; i < knots.GetSize(); ++i) {
        kn.SetValue(static_cast<Standard_Integer>(i + 1), knots[i]);
        mu.SetValue(static_cast<Standard_Integer>(i + 1),
                    static_cast<Standard_Integer>(mults[i]));
    }
    if (!weights.IsEmpty()) {
        TColStd_Array1OfReal w(1, static_cast<Standard_Integer>(weights.GetSize()));
        for (ULONG i = 0; i < weights.GetSize(); ++i) {
            w.SetValue(static_cast<Standard_Integer>(i + 1), weights[i]);
        }
        return new Geom2d_BSplineCurve(poles, w, kn, mu,
                                       static_cast<Standard_Integer>(deg));
    }
    return new Geom2d_BSplineCurve(poles, kn, mu, static_cast<Standard_Integer>(deg));
}

// The 3D geometry behind one SMLib edge use (curve + end vertices), shared by
// the first TopoDS_Edge and by any clone made for a second use in one face
// (periodic faces use the seam edge twice, with a different pcurve per use).
struct EdgeGeom {
    Handle(Geom_Curve) curve;
    TopoDS_Vertex v1;
    TopoDS_Vertex v2;
};

// SMLib planar faces carry an arbitrary UV parameterization (probed 2026-12-08,
// WORKLOG #011): a cylinder cap's plane has its position at a corner of the
// bounding square with unit axes, while its pcurves live in a [0,1]^2 domain
// scaled to the square. The Geom_Plane this tool builds uses unit axes at the
// same origin, so such pcurves are rescaled by (sx, sy) — the domain-to-length
// ratio measured from three surface evaluations.
struct FaceParam {
    bool rescale_uv = false;
    double sx = 1.0;
    double sy = 1.0;
};

double dist3(const SmPoint3d& a, const SmPoint3d& b) {
    const double dx = a.x - b.x, dy = a.y - b.y, dz = a.z - b.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

} // namespace

// Whether a solid face's surface normal points outward. A face separates a
// material region from a void region, and a faceuse's normal (right-hand rule)
// points INTO its own region: the material-side faceuse is SM_OT_OPPOSITE
// exactly when the surface normal points OUTWARD. Validated 2026-12-08
// (WORKLOG #011) on all six box faces (outward), the lone cylinder, and the
// lateral face of a boolean-cut hole (inward); the same test inverted is what
// M0.4's interface request 1 hit in the shim (smlib_shim.cpp 977-991).
bool face_surface_is_outward(const SmFace* f) {
    SmFaceuse* fu_up = f->GetUpwardFaceuse();
    SmFaceuse* fu_dn = fu_up ? fu_up->GetMate() : nullptr;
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
    return true; // open face or no region info: keep the natural orientation
}

// A missing edgeuse UV trim curve, derived exactly from the 3D edge curve and
// the face surface (SMLib's RebuildUVTrimCurves skips the planar faces a
// swept hole cuts — probed 2026-12-08, WORKLOG #012). Covers the M0/M1 kinds:
// lines and circles on planes, lines on cylinders, each with the pcurve
// parameterized exactly as the 3D edge. Anything else is a named error.
Handle(Geom2d_Curve) derive_pcurve(SmEdge* e, SmFace* f, std::string& err) {
    const SmCurve* c3 = e->GetCurve();
    const SmSurface* surf = f->GetSurface();
    if (!c3 || !surf) {
        err = "no edge curve or face surface to derive a pcurve from";
        return nullptr;
    }
    const SM_TYPE ct = c3->GetType();
    const SM_TYPE st = surf->GetType();
    const SmExtent1d ivl = e->GetInterval();
    const double t0 = ivl.GetMin();
    const double t1 = ivl.GetMax();
    if (st == SmPlane_TYPE) {
        const SmPlane* pl = static_cast<const SmPlane*>(surf);
        const SmAxis2Placement& pos = pl->GetPosition();
        const SmVector3d& o = pos.GetOriginRef();
        const SmVector3d& x = pos.GetXAxisRef();
        const SmVector3d& y = pos.GetYAxisRef();
        const SmVector3d& n = pos.GetZAxis();
        auto to2d = [&](const SmVector3d& v) -> gp_Pnt2d {
            return gp_Pnt2d((v.x - o.x) * x.x + (v.y - o.y) * x.y + (v.z - o.z) * x.z,
                            (v.x - o.x) * y.x + (v.y - o.y) * y.y + (v.z - o.z) * y.z);
        };
        auto dir2d = [&](const SmVector3d& v) -> gp_Dir2d {
            const double dx = v.x * x.x + v.y * x.y + v.z * x.z;
            const double dy = v.x * y.x + v.y * y.y + v.z * y.z;
            return gp_Dir2d(dx, dy);
        };
        if (ct == SmLine_TYPE) {
            const SmLine* l = static_cast<const SmLine*>(c3);
            SmPoint3d pt;
            SmVector3d d;
            if (l->GetCanonical(pt, d) != SM_SUCCESS) {
                err = "SmLine::GetCanonical failed";
                return nullptr;
            }
            return new Geom2d_Line(to2d(pt), dir2d(d));
        }
        if (ct == SmCircle_TYPE) {
            const SmCircle* ci = static_cast<const SmCircle*>(c3);
            SmAxis2Placement cpos;
            double r = 0.0;
            if (ci->GetCanonical(cpos, r) != SM_SUCCESS) {
                err = "SmCircle::GetCanonical failed";
                return nullptr;
            }
            const SmVector3d& c = cpos.GetOriginRef();
            const SmVector3d& x0 = cpos.GetXAxisRef();
            const SmVector3d& cn = cpos.GetZAxis();
            // Exact degree-2 rational circle (9 poles, weights 1 and 1/sqrt2,
            // knots at the quarters, multiplicities 3,2,2,2,3): the parameter
            // is linear in the edge's angle and the pole order encodes the
            // traversal direction. The natural 2D traversal matches the 3D
            // circle when the circle normal opposes the plane normal (rot90
            // in UV maps to -n x X0). Full circles only.
            const double dx = x0.x * x.x + x0.y * x.y + x0.z * x.z;
            const double dy = x0.x * y.x + x0.y * y.y + x0.z * y.z;
            const gp_Pnt2d c2 = to2d(c);
            const bool natural = cn.x * n.x + cn.y * n.y + cn.z * n.z < 0.0;
            const double sgn = natural ? 1.0 : -1.0;
            // The pcurve's parameter range must be the edge's own (the kernel's
            // swept edges run t in [0,1]): the angle is 2*pi*(t-t0)/(t1-t0).
            const double span = t1 - t0;
            TColgp_Array1OfPnt2d poles(1, 9);
            TColStd_Array1OfReal weights(1, 9);
            TColStd_Array1OfReal knots(1, 5);
            TColStd_Array1OfInteger mults(1, 5);
            for (Standard_Integer i = 0; i < 9; ++i) {
                const double ang = sgn * static_cast<double>(i) * M_PI / 4.0;
                const double ca = std::cos(ang), sa = std::sin(ang);
                poles.SetValue(i + 1,
                               gp_Pnt2d(c2.X() + r * (ca * dx - sa * dy),
                                        c2.Y() + r * (ca * dy + sa * dx)));
                weights.SetValue(i + 1, (i % 2 == 0) ? 1.0 : std::sqrt(0.5));
            }
            const double quarter = span / 4.0;
            const double kv[5] = {t0, t0 + quarter, t0 + 2.0 * quarter,
                                  t0 + 3.0 * quarter, t1};
            const Standard_Integer mv[5] = {3, 2, 2, 2, 3};
            for (Standard_Integer k = 0; k < 5; ++k) {
                knots.SetValue(k + 1, kv[k]);
                mults.SetValue(k + 1, mv[k]);
            }
            return new Geom2d_BSplineCurve(poles, weights, knots, mults, 2);
        }
        err = "cannot derive a planar pcurve for this edge curve type";
        return nullptr;
    }
    if (st == SmCylinder_TYPE) {
        const SmCylinder* cy = static_cast<const SmCylinder*>(surf);
        SmAxis2Placement cpos;
        double r = 0.0;
        if (cy->GetCanonical(cpos, r) != SM_SUCCESS) {
            err = "SmCylinder::GetCanonical failed";
            return nullptr;
        }
        const SmVector3d& o = cpos.GetOriginRef();
        const SmVector3d& x = cpos.GetXAxisRef();
        const SmVector3d& y = cpos.GetYAxisRef();
        const SmVector3d& z = cpos.GetZAxis();
        auto to_uv = [&](const SmVector3d& v) -> gp_Pnt2d {
            const double vx = v.x - o.x, vy = v.y - o.y, vz = v.z - o.z;
            const double rx = vx * x.x + vy * x.y + vz * x.z;
            const double ry = vx * y.x + vy * y.y + vz * y.z;
            return gp_Pnt2d(std::atan2(ry, rx), vx * z.x + vy * z.y + vz * z.z);
        };
        if (ct == SmLine_TYPE) {
            const SmLine* l = static_cast<const SmLine*>(c3);
            SmPoint3d pt;
            SmVector3d d;
            if (l->GetCanonical(pt, d) != SM_SUCCESS) {
                err = "SmLine::GetCanonical failed";
                return nullptr;
            }
            const gp_Pnt2d uv0 = to_uv(pt);
            const double vd = d.x * z.x + d.y * z.y + d.z * z.z;
            if (std::fabs(d.x * x.x + d.y * x.y + d.z * x.z) > 1.0e-9 ||
                std::fabs(d.x * y.x + d.y * y.y + d.z * y.z) > 1.0e-9) {
                err = "a cylinder seam whose curve is not parallel to the axis";
                return nullptr;
            }
            return new Geom2d_Line(uv0, gp_Dir2d(0.0, vd));
        }
        err = "cannot derive a cylindrical pcurve for this edge curve type";
        return nullptr;
    }
    err = "cannot derive a pcurve on this surface kind";
    return nullptr;
}

// Point-in-solid by ray parity: count intersections of a fixed-direction ray
// with every face (2D classification inside the face's wires), parity decides.
// Orientation-free, so it works whatever state the brep's faceuse/region data
// is in (SmApiFilletEdges leaves it stale, probed 2026-12-08).
bool point_is_inside(const std::vector<TopoDS_Face>& tfaces, const gp_Pnt& q,
                     double ray_len) {
    const gp_Dir d(0.5773502691896257, 0.5773502691896257, 0.5773502691896257);
    const gp_Pnt far(q.X() + d.X() * ray_len, q.Y() + d.Y() * ray_len,
                     q.Z() + d.Z() * ray_len);
    const gp_Lin ray(q, d);
    BRep_Builder ibb;
    TopoDS_Compound comp;
    ibb.MakeCompound(comp);
    for (const TopoDS_Face& f : tfaces) {
        ibb.Add(comp, f);
    }
    std::vector<double> hits;
    IntCurvesFace_ShapeIntersector inter;
    inter.Load(comp, 1.0e-7);
    inter.Perform(ray, 0.0, ray_len);
    for (Standard_Integer i = 1; i <= inter.NbPnt(); ++i) {
        const double w = inter.WParameter(i);
        if (w > 1.0e-9 && w <= ray_len) {
            hits.push_back(w);
        }
    }
    // Deduplicate crossings reported by two faces at a shared edge.
    std::sort(hits.begin(), hits.end());
    size_t kept = 0;
    for (double w : hits) {
        if (kept == 0 || w - hits[kept - 1] > 1.0e-9) {
            hits[kept++] = w;
        }
    }
    hits.resize(kept);
    return (hits.size() % 2) == 1;
}

TopoDS_Shape smbrep_to_topo(SmBrep* b, std::string& err) {
    err.clear();
    if (!b) {
        err = "null brep";
        return TopoDS_Shape();
    }
    try {
        SmTArray<SmFace*> faces;
        SmTArray<SmEdge*> edges;
        SmTArray<SmVertex*> verts;
        b->GetFaces(faces);
        b->GetEdges(edges);
        b->GetVertices(verts);
        if (faces.GetSize() == 0) {
            err = "brep has no faces";
            return TopoDS_Shape();
        }

        BRep_Builder bb;

        // Vertices, keyed by SMLib pointer (valid for the duration of this call).
        std::map<const SmVertex*, TopoDS_Vertex> vmap;
        for (ULONG i = 0; i < verts.GetSize(); ++i) {
            const SmVector3d& p = verts[i]->GetPoint();
            vmap[verts[i]] = BRepBuilderAPI_MakeVertex(gp_Pnt(p.x, p.y, p.z)).Vertex();
        }

        // Edge geometry (curve + vertices) per SMLib edge.
        std::map<const SmEdge*, EdgeGeom> egmap;
        for (ULONG i = 0; i < edges.GetSize(); ++i) {
            SmEdge* e = edges[i];
            std::string c_err;
            EdgeGeom eg;
            try {
                eg.curve = curve_to_geom(e->GetCurve(), c_err);
            } catch (Standard_Failure const& f_ex) {
                err = "edge " + std::to_string(static_cast<unsigned long>(i)) +
                      " curve_to_geom raised: " + f_ex.GetMessageString();
                return TopoDS_Shape();
            }
            if (eg.curve.IsNull()) {
                err = "edge " + std::to_string(static_cast<unsigned long>(i)) + ": " + c_err;
                return TopoDS_Shape();
            }
            const SmVertex* vs = e->GetStartVertex();
            const SmVertex* ve = e->GetEndVertex();
            eg.v1 = vs ? vmap[vs] : TopoDS_Vertex();
            eg.v2 = ve ? vmap[ve] : TopoDS_Vertex();
            egmap[e] = eg;
        }

        // Faces. Each face starts at its surface's natural domain and is trimmed
        // by its boundary loops; each loop's edge uses carry the UV pcurves.
        std::vector<TopoDS_Face> tfaces;
        tfaces.reserve(faces.GetSize());
        for (ULONG i = 0; i < faces.GetSize(); ++i) {
            SmFace* f = faces[i];
            std::string s_err;
            Handle(Geom_Surface) s;
            try {
                s = surface_to_geom(f->GetSurface(), s_err);
            } catch (Standard_Failure const& f_ex) {
                err = "face " + std::to_string(static_cast<unsigned long>(i)) +
                      " surface_to_geom raised: " + f_ex.GetMessageString();
                return TopoDS_Shape();
            }
            if (s.IsNull()) {
                err = "face " + std::to_string(static_cast<unsigned long>(i)) + ": " + s_err;
                return TopoDS_Shape();
            }
            // BRep_Builder::MakeFace sets the surface WITHOUT adding natural
            // boundaries: BRepBuilderAPI_MakeFace would add its own seam wires
            // on periodic surfaces, which then clash with this tool's wires.
            TopoDS_Face tf;
            bb.MakeFace(tf, s, Precision::Confusion());

            FaceParam fparam;
            if (f->GetSurface() && f->GetSurface()->GetType() == SmPlane_TYPE) {
                const SmExtent2d dom = f->GetUVDomain();
                SmPoint3d p00, p10, p01;
                if (f->GetSurface()->EvaluatePoint(
                        SmPoint2d(dom.GetUMin(), dom.GetVMin()), p00) == SM_SUCCESS &&
                    f->GetSurface()->EvaluatePoint(
                        SmPoint2d(dom.GetUMax(), dom.GetVMin()), p10) == SM_SUCCESS &&
                    f->GetSurface()->EvaluatePoint(
                        SmPoint2d(dom.GetUMin(), dom.GetVMax()), p01) == SM_SUCCESS) {
                    const double du = dom.GetUMax() - dom.GetUMin();
                    const double dv = dom.GetVMax() - dom.GetVMin();
                    fparam.sx = du > 1.0e-30 ? dist3(p00, p10) / du : 1.0;
                    fparam.sy = dv > 1.0e-30 ? dist3(p00, p01) / dv : 1.0;
                    fparam.rescale_uv = true;
                }
            }

            SmTArray<ULONG> loop_counts;
            SmTArray<SmEdge*> loop_edges;
            SmTArray<SmOrientType> loop_orients;
            if (SmApiFaceGetBoundaryLoops(f, loop_counts, loop_edges, loop_orients) != SM_SUCCESS) {
                err = "face " + std::to_string(static_cast<unsigned long>(i)) +
                      ": SmApiFaceGetBoundaryLoops failed";
                return TopoDS_Shape();
            }

            // An SMLib edge used twice in one face (a seam) becomes two distinct
            // TopoDS edges, each carrying the pcurve of its use.
            std::map<const SmEdge*, TopoDS_Edge> used;
            ULONG at = 0;
            for (ULONG li = 0; li < loop_counts.GetSize(); ++li) {
                const ULONG n = loop_counts[li];
                TopoDS_Wire wire;
                bb.MakeWire(wire);
                for (ULONG k = 0; k < n && at < loop_edges.GetSize(); ++k, ++at) {
                    SmEdge* e = loop_edges[at];
                    const SmOrientType o =
                        loop_orients.GetSize() > at ? loop_orients[at] : SM_OT_SAME;
                    TopoDS_Edge te;
                    auto it = used.find(e);
                    if (it == used.end()) {
                        BRepBuilderAPI_MakeEdge me;
                        try {
                            BRepBuilderAPI_MakeEdge made(egmap[e].curve, egmap[e].v1, egmap[e].v2);
                            me = made;
                        } catch (Standard_Failure const& f_ex) {
                            err = "face " + std::to_string(static_cast<unsigned long>(i)) +
                                  " loop " + std::to_string(static_cast<unsigned long>(li)) +
                                  " edge use " + std::to_string(static_cast<unsigned long>(k)) +
                                  ": MakeEdge raised: " + f_ex.GetMessageString();
                            return TopoDS_Shape();
                        }
                        if (!me.IsDone()) {
                            err = "face " + std::to_string(static_cast<unsigned long>(i)) +
                                  ": MakeEdge failed";
                            return TopoDS_Shape();
                        }
                        te = me.Edge();
                        used[e] = te;
                    } else {
                        // Second use of the same edge: a fresh edge over the same
                        // geometry so it can carry this use's own pcurve.
                        BRepBuilderAPI_MakeEdge me2;
                        try {
                            BRepBuilderAPI_MakeEdge made2(egmap[e].curve, egmap[e].v1, egmap[e].v2);
                            me2 = made2;
                        } catch (Standard_Failure const& f_ex) {
                            err = "face " + std::to_string(static_cast<unsigned long>(i)) +
                                  " loop " + std::to_string(static_cast<unsigned long>(li)) +
                                  " edge use " + std::to_string(static_cast<unsigned long>(k)) +
                                  " (second use): MakeEdge raised: " + f_ex.GetMessageString();
                            return TopoDS_Shape();
                        }
                        if (!me2.IsDone()) {
                            err = "face " + std::to_string(static_cast<unsigned long>(i)) +
                                  ": MakeEdge (second use) failed";
                            return TopoDS_Shape();
                        }
                        te = me2.Edge();
                    }
                    if (o == SM_OT_OPPOSITE) {
                        te.Orientation(TopAbs_REVERSED);
                    }

                    // The pcurve of this use: the edgeuse of this face with the
                    // matching orientation, else any edgeuse of this face.
                    SmBSplineCurve* pc = nullptr;
                    SmTArray<SmEdgeuse*> eus;
                    e->GetEdgeuses(eus);
                    for (ULONG u = 0; u < eus.GetSize(); ++u) {
                        if (eus[u]->GetFace() == f) {
                            SmBSplineCurve* cand = eus[u]->GetUVTrimCurve();
                            if (cand && eus[u]->GetOrientation() == o) {
                                pc = cand;
                                break;
                            }
                            if (!pc) {
                                pc = cand;
                            }
                        }
                    }
                    std::string pc_err;
                    Handle(Geom2d_Curve) pc2 = uv_to_geom2d(pc, pc_err);
                    const bool derived = pc2.IsNull() && pc == nullptr;
                    if (derived) {
                        // SMLib left this use without a UV trim (the planar
                        // faces of a swept hole's rim): derive it exactly.
                        pc2 = derive_pcurve(e, f, pc_err);
                    }
                    if (pc2.IsNull()) {
                        err = "face " + std::to_string(static_cast<unsigned long>(i)) +
                              " edge " +
                              std::to_string(static_cast<unsigned long>(at - 1)) + ": " + pc_err;
                        return TopoDS_Shape();
                    }
                    if (fparam.rescale_uv && !derived && !pc2.IsNull()) {
                        Handle(Geom2d_BSplineCurve) bpc =
                            Handle(Geom2d_BSplineCurve)::DownCast(pc2);
                        if (!bpc.IsNull()) {
                            TColgp_Array1OfPnt2d poles2(1, bpc->NbPoles());
                            for (Standard_Integer q = 1; q <= bpc->NbPoles(); ++q) {
                                const gp_Pnt2d& p = bpc->Pole(q);
                                poles2.SetValue(q, gp_Pnt2d(p.X() * fparam.sx, p.Y() * fparam.sy));
                            }
                            Handle(Geom2d_BSplineCurve) sc =
                                bpc->IsRational()
                                    ? new Geom2d_BSplineCurve(poles2, *bpc->Weights(),
                                                             bpc->Knots(), bpc->Multiplicities(),
                                                             bpc->Degree())
                                    : new Geom2d_BSplineCurve(poles2, bpc->Knots(),
                                                             bpc->Multiplicities(), bpc->Degree());
                            pc2 = sc;
                        }
                    }
                    if (pc2.IsNull()) {
                        err = "face " + std::to_string(static_cast<unsigned long>(i)) +
                              " edge " + std::to_string(static_cast<unsigned long>(at - 1)) +
                              ": " + pc_err;
                        return TopoDS_Shape();
                    }
                    bb.UpdateEdge(te, pc2, tf, Precision::Confusion());
                    bb.Add(wire, te);
                }
                bb.Add(tf, wire);
            }
            tfaces.push_back(tf);
        }

        // Orientation: geometric parity test per face. A point offset from the
        // face interior along +n / -n is classified by orientation-free ray
        // parity against all faces; the direction whose point lies OUTSIDE the
        // solid is the outward normal. Falls back to the faceuse-region query
        // when the test is inconclusive. write_step then reverses an
        // inside-out shell, and swaps every ADVANCED_FACE sense when the
        // written file still reads back with a negative volume (ADR-024).
        const ULONG nfaces = faces.GetSize();
        std::vector<bool> outward(nfaces, true);
        std::vector<bool> parity_decided(nfaces, false);
        for (ULONG i = 0; i < nfaces; ++i) {
            outward[i] = face_surface_is_outward(faces[i]);
        }
        // Faces that carry SMLib UV trims: the outer-loop centroid, which the
        // M0.5 solids (including fillets) were validated with.
        for (ULONG i = 0; i < nfaces; ++i) {
            SmFace* f = faces[i];
            SmSurface* s = f->GetSurface();
            if (!s) {
                continue;
            }
            double best = -1.0;
            double cu = 0.0, cv = 0.0;
            {
                SmTArray<ULONG> counts;
                SmTArray<SmEdge*> loop_edges;
                SmTArray<SmOrientType> loop_orients;
                if (SmApiFaceGetBoundaryLoops(f, counts, loop_edges, loop_orients) != SM_SUCCESS) {
                    continue;
                }
                ULONG at2 = 0;
                for (ULONG li = 0; li < counts.GetSize(); ++li) {
                    const ULONG n = counts[li];
                    std::vector<double> xu, xv;
                    for (ULONG k = 0; k < n && at2 < loop_edges.GetSize(); ++k, ++at2) {
                        SmEdge* e = loop_edges[at2];
                        const SmOrientType o =
                            loop_orients.GetSize() > at2 ? loop_orients[at2] : SM_OT_SAME;
                        SmBSplineCurve* pc = nullptr;
                        SmTArray<SmEdgeuse*> eus;
                        e->GetEdgeuses(eus);
                        for (ULONG u = 0; u < eus.GetSize(); ++u) {
                            if (eus[u]->GetFace() == f &&
                                (!pc || eus[u]->GetOrientation() == o)) {
                                pc = eus[u]->GetUVTrimCurve();
                                if (eus[u]->GetOrientation() == o) {
                                    break;
                                }
                            }
                        }
                        if (!pc) {
                            continue;
                        }
                        SmExtent1d ivl = pc->GetNaturalInterval();
                        for (int m = 0; m < 4; ++m) {
                            double t = ivl.GetMin() +
                                       (ivl.GetMax() - ivl.GetMin()) * static_cast<double>(m) / 4.0;
                            if (o == SM_OT_OPPOSITE) {
                                t = ivl.GetMax() - (t - ivl.GetMin());
                            }
                            SmPoint3d pt;
                            if (pc->EvaluatePoint(t, pt) == SM_SUCCESS) {
                                xu.push_back(pt.x);
                                xv.push_back(pt.y);
                            }
                        }
                    }
                    if (xu.size() < 3) {
                        continue;
                    }
                    double a2 = 0.0;
                    for (size_t q = 0; q < xu.size(); ++q) {
                        const size_t q2 = (q + 1) % xu.size();
                        a2 += xu[q] * xv[q2] - xu[q2] * xv[q];
                    }
                    const double mag = std::fabs(a2);
                    if (mag > best) {
                        best = mag;
                        cu = 0.0;
                        cv = 0.0;
                        for (size_t q = 0; q < xu.size(); ++q) {
                            cu += xu[q];
                            cv += xv[q];
                        }
                        cu /= static_cast<double>(xu.size());
                        cv /= static_cast<double>(xv.size());
                    }
                }
            }
            if (best < 0.0) {
                continue;
            }
            SmPoint3d pt;
            SmVector3d nrm;
            if (s->EvaluatePoint(SmPoint2d(cu, cv), pt) != SM_SUCCESS ||
                s->EvaluateNormal(SmPoint2d(cu, cv), TRUE, TRUE, nrm) != SM_SUCCESS) {
                continue;
            }
            const gp_Pnt p(pt.x, pt.y, pt.z);
            gp_Dir n(nrm.x, nrm.y, nrm.z);
            if (n.X() * n.X() + n.Y() * n.Y() + n.Z() * n.Z() < 1.0e-30) {
                continue;
            }
            const double delta = 1.0e-4 * std::sqrt(best);
            const gp_Pnt qplus(p.X() + n.X() * delta, p.Y() + n.Y() * delta,
                               p.Z() + n.Z() * delta);
            const gp_Pnt qminus(p.X() - n.X() * delta, p.Y() - n.Y() * delta,
                                p.Z() - n.Z() * delta);
            double diag = 1.0;
            SmPoint3d bmin, bmax;
            if (SmApiBrepBoundingBox(b, FALSE, bmin, bmax) == SM_SUCCESS) {
                diag = dist3(bmin, bmax);
            }
            const double ray_len = 3.0 * (diag + 1.0);
            const bool in_plus = point_is_inside(tfaces, qplus, ray_len);
            const bool in_minus = point_is_inside(tfaces, qminus, ray_len);
            if (in_plus != in_minus) {
                outward[i] = !in_plus;
                parity_decided[i] = true;
            }
        }
        // Faces the parity could not decide: for the failure class this tool
        // has met (a cylindrical face of a swept body whose region seed says
        // outward — probed WORKLOG #012), the hole-or-boss test decides: a ray
        // just beyond the cylinder's far cap along the axis is OUTSIDE the
        // body exactly when the cylinder is a hole (material outside, outward
        // toward the axis = opposite the surface normal). A blind hole would
        // fool this test; none exists in the M0/M1 envelope.
        for (ULONG i = 0; i < nfaces; ++i) {
            if (parity_decided[i] || !outward[i]) {
                continue;
            }
            SmFace* f = faces[i];
            if (!f->GetSurface() || f->GetSurface()->GetType() != SmCylinder_TYPE) {
                continue;
            }
            const SmCylinder* cy = static_cast<const SmCylinder*>(f->GetSurface());
            SmAxis2Placement cpos;
            double cr = 0.0;
            if (cy->GetCanonical(cpos, cr) != SM_SUCCESS) {
                continue;
            }
            const SmVector3d& ax = cpos.GetZAxis();
            SmTArray<ULONG> counts;
            SmTArray<SmEdge*> loop_edges;
            SmTArray<SmOrientType> loop_orients;
            if (SmApiFaceGetBoundaryLoops(f, counts, loop_edges, loop_orients) != SM_SUCCESS) {
                continue;
            }
            // The rim circle centres, in axial order; test beyond the far one.
            // A solid cylinder's lateral face reads "hole" to the point test
            // too, so the test applies only when a rim is adjacent to a face
            // with several loops (a plate with a hole in it — or a boss on a
            // plate, whose beyond-the-cap point is inside the boss).
            double far_ax = -1.0e300;
            SmVector3d far_center{0.0, 0.0, 0.0};
            bool have_rim = false;
            bool rim_touches_multi_loop_face = false;
            for (ULONG k = 0; k < loop_edges.GetSize(); ++k) {
                SmEdge* e = loop_edges[k];
                if (!e->GetCurve() || e->GetCurve()->GetType() != SmCircle_TYPE) {
                    continue;
                }
                SmTArray<SmFace*> rim_faces;
                e->GetFaces(rim_faces);
                for (ULONG rf = 0; rf < rim_faces.GetSize(); ++rf) {
                    if (rim_faces[rf] == f) {
                        continue;
                    }
                    SmTArray<ULONG> rcounts;
                    SmTArray<SmEdge*> redges;
                    SmTArray<SmOrientType> rorients;
                    if (SmApiFaceGetBoundaryLoops(rim_faces[rf], rcounts, redges, rorients) ==
                            SM_SUCCESS &&
                        rcounts.GetSize() >= 2) {
                        rim_touches_multi_loop_face = true;
                    }
                }
                const SmCircle* ci = static_cast<const SmCircle*>(e->GetCurve());
                SmAxis2Placement cipos;
                double cir = 0.0;
                if (ci->GetCanonical(cipos, cir) != SM_SUCCESS) {
                    continue;
                }
                const SmVector3d& cc = cipos.GetOriginRef();
                const double axc = cc.x * ax.x + cc.y * ax.y + cc.z * ax.z;
                if (axc > far_ax) {
                    far_ax = axc;
                    far_center = cc;
                    have_rim = true;
                }
            }
            if (!have_rim || !rim_touches_multi_loop_face) {
                continue;
            }
            SmPoint3d bmin, bmax;
            double diag = 1.0;
            if (SmApiBrepBoundingBox(b, FALSE, bmin, bmax) == SM_SUCCESS) {
                diag = dist3(bmin, bmax);
            }
            const double delta = 1.0e-3 * (diag + 1.0);
            const gp_Pnt q(far_center.x + ax.x * delta, far_center.y + ax.y * delta,
                           far_center.z + ax.z * delta);
            const bool beyond_is_inside = point_is_inside(tfaces, q, 3.0 * (diag + 1.0));
            if (!beyond_is_inside) {
                outward[i] = false;
            }
        }
        TopoDS_Shell sh;
        bb.MakeShell(sh);
        for (ULONG i = 0; i < nfaces; ++i) {
            TopoDS_Face ff = tfaces[i];
            if (!outward[i]) {
                ff.Reverse();
            }
            bb.Add(sh, ff);
        }
        TopoDS_Solid solid;
        bb.MakeSolid(solid);
        bb.Add(solid, sh);
        return solid;
    } catch (Standard_Failure const& f) {
        err = f.GetMessageString();
        return TopoDS_Shape();
    } catch (...) {
        err = "unknown exception during conversion";
        return TopoDS_Shape();
    }
}
