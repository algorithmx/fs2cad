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
#include <SmContext.h>
#include <SmApiQueries.h>
#include <SmBrep.h>
#include <SmFace.h>
#include <SmEdge.h>
#include <SmEdgeuse.h>
#include <SmFaceuse.h>
#include <SmLoopuse.h>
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
#include <Geom_Ellipse.hxx>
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
#include <gp_Elips.hxx>
#include <gp_Cone.hxx>
#include <gp_Sphere.hxx>
#include <gp_Torus.hxx>

#include <map>
#include <set>
#include <vector>
#include <string>
#include <cmath>
#include <algorithm>
#include <cstdio>
#include <cstdlib>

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
    if (t == SmEllipse_TYPE) {
        const SmEllipse* el = static_cast<const SmEllipse*>(c);
        SmAxis2Placement pos;
        double r1 = 0.0, r2 = 0.0;
        // r1 is the radius along the placement's X axis, r2 along its Y axis.
        if (el->GetCanonical(pos, r1, r2) != SM_SUCCESS) {
            err = "SmEllipse::GetCanonical failed";
            return nullptr;
        }
        gp_Ax2 ax = to_ax2(pos);
        if (r2 > r1) {
            // gp_Elips requires major >= minor: rotate the frame a quarter
            // turn so the major radius lies on the new X axis.
            ax = gp_Ax2(ax.Location(), ax.Direction(), ax.YDirection());
            std::swap(r1, r2);
        }
        return new Geom_Ellipse(gp_Elips(ax, r1, r2));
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

// A B-spline surface's canonical form as a Geom_BSplineSurface. Pole counts
// come from the surface itself (probed 2026-12-09, M1.G: the
// knot-multiplicity sum does NOT give them — a 3x3 net reported 5x5), and the
// pole grid is v-fastest — cps[i * nv + j] is pole (u_i, v_j) (probed
// 2026-12-09, M1.G, probe_bsurf; the earlier v-major guess [I] was
// transposed).
Handle(Geom_Surface) bspline_surface_to_geom(const SmBSplineSurface* bs, std::string& err) {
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
    const ULONG nu = bs->GetNumberControlPoints(SM_SP_U);
    const ULONG nv = bs->GetNumberControlPoints(SM_SP_V);
    if (nu == 0 || nv == 0 || cps.GetSize() != nu * nv) {
        err = "SmBSplineSurface control point count does not match its net";
        return nullptr;
    }
    TColgp_Array2OfPnt poles2(1, static_cast<Standard_Integer>(nu),
                              1, static_cast<Standard_Integer>(nv));
    for (ULONG i = 0; i < nu; ++i) {
        for (ULONG j = 0; j < nv; ++j) {
            const SmPoint3d& p = cps[i * nv + j];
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
                            weights[i * nv + j]);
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
        // A real cone's UV is normalized with u = slant and v = azimuth
        // wrapped like a NURBS circle, not OCCT's (u = azimuth radians,
        // v = slant length) — an affine pcurve remap cannot express it
        // (probed 2026-12-09, M1.G: 0.5 degrees of angular wobble at v=0.6).
        // CopyAnalyticAsNurb is exact (4e-15 over a 5x5 grid) and keeps the
        // parameterization, so the pcurves pass through unchanged.
        SmSurface* nurb = nullptr;
        if (s->CopyAnalyticAsNurb(*SmApiGetOrCreateContext(), nurb) != SM_SUCCESS || !nurb ||
            nurb->GetType() != SmBSplineSurface_TYPE) {
            delete nurb;
            err = "SmCone::CopyAnalyticAsNurb failed";
            return nullptr;
        }
        Handle(Geom_Surface) out =
            bspline_surface_to_geom(static_cast<const SmBSplineSurface*>(nurb), err);
        delete nurb;
        return out;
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
        return bspline_surface_to_geom(static_cast<const SmBSplineSurface*>(s), err);
    }
    if (t == SmSurfOfExtrusion_TYPE) {
        // A swept profile that is not analytic (an elliptical or spline
        // prism's side, probed 2026-12-09, M1.G). The exact NURBS form keeps
        // the parameterization, so the pcurves pass through unchanged.
        SmSurface* nurb = nullptr;
        if (s->CopyAnalyticAsNurb(*SmApiGetOrCreateContext(), nurb) != SM_SUCCESS || !nurb ||
            nurb->GetType() != SmBSplineSurface_TYPE) {
            delete nurb;
            err = "SmSurfOfExtrusion::CopyAnalyticAsNurb failed";
            return nullptr;
        }
        Handle(Geom_Surface) out =
            bspline_surface_to_geom(static_cast<const SmBSplineSurface*>(nurb), err);
        delete nurb;
        return out;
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
        if (ct == SmEllipse_TYPE) {
            const SmEllipse* el = static_cast<const SmEllipse*>(c3);
            SmAxis2Placement epos;
            double ra = 0.0, rb = 0.0;
            if (el->GetCanonical(epos, ra, rb) != SM_SUCCESS) {
                err = "SmEllipse::GetCanonical failed";
                return nullptr;
            }
            const SmVector3d& c = epos.GetOriginRef();
            const SmVector3d& x0 = epos.GetXAxisRef();
            const SmVector3d& y0 = epos.GetYAxisRef();
            const SmVector3d& en = epos.GetZAxis();
            // Full ellipses only (the sketch-region case); an elliptical arc
            // would need its start/end angles mapped, a named error for now.
            const double span3d = t1 - t0;
            if (span3d <= 0.0) {
                err = "ellipse edge has an empty interval";
                return nullptr;
            }
            // Exact degree-2 rational ellipse (9 poles, the affine image of
            // the full-circle NURBS): pole i sits at eccentric anomaly
            // sgn*i*45deg, weights 1 and 1/sqrt2, knots at the edge's
            // quarter parameters. ex/ey are the ellipse axes in the plane's
            // 2D frame; a vs b scale the cosine and sine parts.
            const double exx = x0.x * x.x + x0.y * x.y + x0.z * x.z;
            const double exy = x0.x * y.x + x0.y * y.y + x0.z * y.z;
            const double eyx = y0.x * x.x + y0.y * x.y + y0.z * x.z;
            const double eyy = y0.x * y.x + y0.y * y.y + y0.z * y.z;
            const gp_Pnt2d c2 = to2d(c);
            const bool natural = en.x * n.x + en.y * n.y + en.z * n.z < 0.0;
            const double sgn = natural ? 1.0 : -1.0;
            TColgp_Array1OfPnt2d poles(1, 9);
            TColStd_Array1OfReal weights(1, 9);
            TColStd_Array1OfReal knots(1, 5);
            TColStd_Array1OfInteger mults(1, 5);
            for (Standard_Integer i = 0; i < 9; ++i) {
                const double ang = sgn * static_cast<double>(i) * M_PI / 4.0;
                const double ca = std::cos(ang), sa = std::sin(ang);
                poles.SetValue(i + 1,
                               gp_Pnt2d(c2.X() + ra * ca * exx + rb * sa * eyx,
                                        c2.Y() + ra * ca * exy + rb * sa * eyy));
                weights.SetValue(i + 1, (i % 2 == 0) ? 1.0 : std::sqrt(0.5));
            }
            const double quarter = span3d / 4.0;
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

// Point-in-solid by ray parity: count intersections of a ray with every face
// (2D classification inside the face's wires), parity decides.
// Orientation-free, so it works whatever state the brep's faceuse/region data
// is in (SmApiFilletEdges leaves it stale, probed 2026-12-08).
//
// One fixed direction is not enough: from a box face's centroid the (1,1,1)
// diagonal exits exactly through the far corner, every exit face classifies
// the crossing as outside, and the parity comes out wrong (probed 2026-12-09,
// M1.G: the x-min face of a boolean intersection box read inward, and the
// STEP volume came back 2/3). Three fixed, mutually incommensurate directions
// vote; a grazing ray loses to the two clean ones.
bool point_is_inside(const std::vector<TopoDS_Face>& tfaces, const gp_Pnt& q,
                     double ray_len) {
    static const double kDirs[3][3] = {
        {0.5773502691896257, 0.5773502691896257, 0.5773502691896257},
        {0.2672612419124244, 0.5345224838248488, 0.8017837257372732},
        {0.9284766908852593, 0.1856953381770519, 0.3244668428098407},
    };
    int votes_inside = 0;
    for (const auto& kDir : kDirs) {
        const gp_Dir d(kDir[0], kDir[1], kDir[2]);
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
        if ((hits.size() % 2) == 1) {
            ++votes_inside;
        }
    }
    return votes_inside >= 2;
}

// A full SMLib sphere is one spherical face whose single loop uses one seam
// edge (a half-meridian circle from pole to pole) twice, with normalized UV
// in [0,1]x[0,1] (probed 2026-12-09, M1.G — NOT the radian domain cylinders
// use). OCCT needs the seam twice (u=0 and u=2pi, pcurves in radians) plus a
// degenerate edge at each pole, or the STEP writer drops the face and the
// read-back volume is 0 (M0.5 addendum). Returns 1 when the face was built,
// 0 when the face is not the full-sphere pattern (caller falls through to
// the generic path), -1 on error (err set).
int full_sphere_face(SmFace* f, BRep_Builder& bb,
                     const std::map<const SmVertex*, TopoDS_Vertex>& vmap,
                     const std::map<const SmEdge*, EdgeGeom>& egmap,
                     TopoDS_Face& out, std::string& err) {
    SmSurface* s = f->GetSurface();
    const SmSphere* sp = static_cast<const SmSphere*>(s);
    SmAxis2Placement pos;
    double r = 0.0;
    if (sp->GetCanonical(pos, r) != SM_SUCCESS || r <= 0.0) {
        err = "SmSphere::GetCanonical failed";
        return -1;
    }
    const SmVector3d& c = pos.GetOriginRef();
    const SmVector3d& z = pos.GetZAxis();
    // The poles, from the surface itself (v-min / v-max at mid-u).
    const SmExtent2d dom = f->GetUVDomain();
    const double umid = 0.5 * (dom.GetUMin() + dom.GetUMax());
    SmPoint3d pole_lo, pole_hi;
    if (s->EvaluatePoint(SmPoint2d(umid, dom.GetVMin()), pole_lo) != SM_SUCCESS ||
        s->EvaluatePoint(SmPoint2d(umid, dom.GetVMax()), pole_hi) != SM_SUCCESS) {
        err = "sphere surface evaluation failed";
        return -1;
    }
    auto near = [](const SmPoint3d& a, const SmVector3d& b, double tol) {
        const double dx = a.x - b.x, dy = a.y - b.y, dz = a.z - b.z;
        return std::sqrt(dx * dx + dy * dy + dz * dz) <= tol;
    };
    auto near_v = [](const SmVector3d& a, const SmVector3d& b, double tol) {
        const double dx = a.x - b.x, dy = a.y - b.y, dz = a.z - b.z;
        return std::sqrt(dx * dx + dy * dy + dz * dz) <= tol;
    };
    const double tol = 1.0e-6 * (r > 1.0 ? r : 1.0);
    const SmVector3d south_c(c.x - r * z.x, c.y - r * z.y, c.z - r * z.z);
    const SmVector3d north_c(c.x + r * z.x, c.y + r * z.y, c.z + r * z.z);
    if (!near(pole_lo, south_c, tol) || !near(pole_hi, north_c, tol)) {
        return 0; // v does not run pole to pole: not the full-sphere pattern
    }
    // The loop must be one seam edge used twice, its curve a circle.
    SmTArray<ULONG> counts;
    SmTArray<SmEdge*> loop_edges;
    SmTArray<SmOrientType> loop_orients;
    if (SmApiFaceGetBoundaryLoops(f, counts, loop_edges, loop_orients) != SM_SUCCESS) {
        err = "SmApiFaceGetBoundaryLoops failed";
        return -1;
    }
    if (counts.GetSize() != 1 || counts[0] != 2 || loop_edges.GetSize() != 2 ||
        loop_edges[0] != loop_edges[1] || !loop_edges[0]->GetCurve() ||
        loop_edges[0]->GetCurve()->GetType() != SmCircle_TYPE) {
        return 0;
    }
    SmEdge* seam = loop_edges[0];
    const SmCircle* ci = static_cast<const SmCircle*>(seam->GetCurve());
    SmAxis2Placement cpos;
    double cr = 0.0;
    if (ci->GetCanonical(cpos, cr) != SM_SUCCESS) {
        err = "SmCircle::GetCanonical failed";
        return -1;
    }
    if (std::fabs(cr - r) > tol || !near_v(cpos.GetOriginRef(), c, tol)) {
        return 0; // the seam is not the sphere's own meridian
    }
    // The pole vertices, matched by position.
    TopoDS_Vertex v_s, v_n;
    for (const auto& kv : vmap) {
        const SmVector3d& p = kv.first->GetPoint();
        if (v_s.IsNull() && near_v(p, south_c, tol)) v_s = kv.second;
        if (v_n.IsNull() && near_v(p, north_c, tol)) v_n = kv.second;
    }
    if (v_s.IsNull() || v_n.IsNull()) {
        err = "sphere poles have no vertices";
        return -1;
    }
    // Azimuth of the seam's mid point becomes u=0 of the OCCT surface, so the
    // pcurves below (u=0 and u=2pi) are the seam's two sides exactly.
    const SmExtent1d ivl = seam->GetInterval();
    SmPoint3d mid;
    if (seam->GetCurve()->EvaluatePoint(0.5 * (ivl.GetMin() + ivl.GetMax()), mid) != SM_SUCCESS) {
        err = "seam evaluation failed";
        return -1;
    }
    // x = the seam azimuth direction, orthogonalized against the axis.
    SmVector3d x(mid.x - c.x, mid.y - c.y, mid.z - c.z);
    const double xz = x.x * z.x + x.y * z.y + x.z * z.z;
    x.x -= xz * z.x;
    x.y -= xz * z.y;
    x.z -= xz * z.z;
    const double xlen = std::sqrt(x.x * x.x + x.y * x.y + x.z * x.z);
    if (xlen < 1.0e-12) {
        err = "sphere seam has no azimuth";
        return -1;
    }
    x.x /= xlen;
    x.y /= xlen;
    x.z /= xlen;
    // Pole angles on the meridian circle.
    const SmVector3d& cx = cpos.GetXAxisRef();
    const SmVector3d& cz = cpos.GetZAxis();
    const SmVector3d cy(cz.y * cx.z - cz.z * cx.y, cz.z * cx.x - cz.x * cx.z,
                        cz.x * cx.y - cz.y * cx.x);
    auto angle_on_circle = [&](const SmVector3d& p) {
        const double dx = p.x - cpos.GetOriginRef().x;
        const double dy = p.y - cpos.GetOriginRef().y;
        const double dz = p.z - cpos.GetOriginRef().z;
        return std::atan2(dx * cy.x + dy * cy.y + dz * cy.z,
                          dx * cx.x + dy * cx.y + dz * cx.z);
    };
    const double th_s = angle_on_circle(south_c);
    double th_n = angle_on_circle(north_c);
    while (th_n <= th_s) th_n += 2.0 * M_PI;
    if (std::fabs((th_n - th_s) - M_PI) > 1.0e-3) {
        return 0; // the seam is not a half meridian
    }
    const auto& eg = egmap.find(seam);
    if (eg == egmap.end() || eg->second.curve.IsNull()) {
        err = "seam edge has no 3D curve";
        return -1;
    }
    Handle(Geom_SphericalSurface) sph =
        new Geom_SphericalSurface(gp_Sphere(gp_Ax3(gp_Pnt(c.x, c.y, c.z),
                                                  gp_Dir(z.x, z.y, z.z),
                                                  gp_Dir(x.x, x.y, x.z)),
                                            r));
    TopoDS_Face tf;
    bb.MakeFace(tf, sph, Precision::Confusion());
    auto line2d = [](double u0, double v0, double u1, double v1, double t0, double t1) {
        TColgp_Array1OfPnt2d poles(1, 2);
        poles.SetValue(1, gp_Pnt2d(u0, v0));
        poles.SetValue(2, gp_Pnt2d(u1, v1));
        TColStd_Array1OfReal kn(1, 2);
        kn.SetValue(1, t0);
        kn.SetValue(2, t1);
        TColStd_Array1OfInteger mu(1, 2);
        mu.SetValue(1, 2);
        mu.SetValue(2, 2);
        return Handle(Geom2d_Curve)(new Geom2d_BSplineCurve(poles, kn, mu, 1));
    };
    // One seam edge carrying BOTH pcurves (u=0 forward, u=2pi reversed), used
    // twice in the wire. Two distinct TopoDS edges over the same 3D curve do
    // not survive ShapeFix_Shape: it merges them and the face is dropped from
    // the STEP file (probed 2026-12-09, M1.G — the M0.5 "volume 0" defect).
    TopoDS_Edge seam_edge;
    try {
        BRepBuilderAPI_MakeEdge ma(eg->second.curve, v_s, v_n, th_s, th_n);
        if (!ma.IsDone()) {
            err = "sphere seam MakeEdge failed";
            return -1;
        }
        seam_edge = ma.Edge();
    } catch (Standard_Failure const& fx) {
        err = std::string("sphere seam MakeEdge raised: ") + fx.GetMessageString();
        return -1;
    }
    bb.UpdateEdge(seam_edge,
                  line2d(0.0, -M_PI / 2.0, 0.0, M_PI / 2.0, th_s, th_n),
                  line2d(2.0 * M_PI, -M_PI / 2.0, 2.0 * M_PI, M_PI / 2.0, th_s, th_n),
                  tf, Precision::Confusion());
    // Degenerate pole edges over their own [0,1] range.
    auto degenerate = [&](const TopoDS_Vertex& v, double u0, double v0, double u1,
                          double v1, TopoDS_Edge& de) {
        bb.MakeEdge(de);
        bb.Add(de, v.Oriented(TopAbs_FORWARD));
        bb.Add(de, v.Oriented(TopAbs_REVERSED));
        bb.Degenerated(de, Standard_True);
        bb.UpdateEdge(de, line2d(u0, v0, u1, v1, 0.0, 1.0), tf, Precision::Confusion());
        bb.Range(de, tf, 0.0, 1.0);
    };
    TopoDS_Edge d_n, d_s;
    degenerate(v_n, 0.0, M_PI / 2.0, 2.0 * M_PI, M_PI / 2.0, d_n);
    degenerate(v_s, 2.0 * M_PI, -M_PI / 2.0, 0.0, -M_PI / 2.0, d_s);
    TopoDS_Wire wire;
    bb.MakeWire(wire);
    bb.Add(wire, seam_edge);
    bb.Add(wire, d_n);
    TopoDS_Edge seam_rev = seam_edge;
    seam_rev.Reverse();
    bb.Add(wire, seam_rev);
    bb.Add(wire, d_s);
    bb.Add(tf, wire);
    out = tf;
    return 1;
}

// One TopoDS edge over an SMLib edge's geometry. A closed edge (start vertex
// == end vertex: a full circle or ellipse stored as one edge) gets the curve's
// own parameter bounds explicitly — with identical vertices and no span,
// MakeEdge fails on B-spline curves (probed 2026-12-09, M1.G: the cap circles
// of a taper extrude are closed SmBSplineCurves).
bool make_topo_edge(const EdgeGeom& eg, TopoDS_Edge& out, std::string& err) {
    try {
        if (!eg.v1.IsNull() && eg.v1.IsSame(eg.v2)) {
            BRepBuilderAPI_MakeEdge me(eg.curve, eg.v1, eg.v2,
                                       eg.curve->FirstParameter(),
                                       eg.curve->LastParameter());
            if (!me.IsDone()) {
                err = "MakeEdge (closed edge) failed";
                return false;
            }
            out = me.Edge();
            return true;
        }
        BRepBuilderAPI_MakeEdge me(eg.curve, eg.v1, eg.v2);
        if (!me.IsDone()) {
            err = "MakeEdge failed";
            return false;
        }
        out = me.Edge();
        return true;
    } catch (Standard_Failure const& fx) {
        err = std::string("MakeEdge raised: ") + fx.GetMessageString();
        return false;
    }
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

        // One TopoDS_Edge per SMLib edge, shared by every face that uses it.
        // A closed shell needs shared edges: a per-face duplicate (the previous
        // behaviour) is never sewn into a solid by ShapeFix_Shape, so the STEP
        // writer emits SHELL_BASED_SURFACE_MODEL / OPEN_SHELL and the read-back
        // volume loses the face whose edge pair did not close (probed
        // 2026-12-09, M1.G: 24 edges for a 12-edge box, volume exactly 2/3).
        std::map<const SmEdge*, TopoDS_Edge> edge_map;
        // Faces. Each face starts at its surface's natural domain and is trimmed
        // by its boundary loops; each loop's edge uses carry the UV pcurves.
        std::vector<TopoDS_Face> tfaces;
        tfaces.reserve(faces.GetSize());
        for (ULONG i = 0; i < faces.GetSize(); ++i) {
            SmFace* f = faces[i];
            // Edges already used by THIS face. A seam is used twice in one
            // face; its second use needs its own TopoDS edge (with its own
            // pcurve), while the first use is the shared edge.
            std::set<const SmEdge*> face_used;
            // A full sphere needs degenerate pole edges and radian pcurves the
            // generic path does not build (M0.5 addendum: the face was dropped
            // on read-back, volume 0).
            if (f->GetSurface() && f->GetSurface()->GetType() == SmSphere_TYPE) {
                TopoDS_Face sphere_tf;
                const int sres = full_sphere_face(f, bb, vmap, egmap, sphere_tf, err);
                if (sres < 0) {
                    err = "face " + std::to_string(static_cast<unsigned long>(i)) + ": " + err;
                    return TopoDS_Shape();
                }
                if (sres > 0) {
                    tfaces.push_back(sphere_tf);
                    continue;
                }
            }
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

            // SMLib planar faces carry an arbitrary UV parameterization
            // (M0.5, WORKLOG #011): the placement axes are unit vectors while
            // the parameterization is affine in them — scaled (a [0,1] domain
            // spanning the face) and offset (a sub-domain not starting at the
            // position, probed 2026-12-09, M1.G on a boolean box). The map
            // from SMLib UV to the OCCT plane's UV (unit axes at the SMLib
            // position) is therefore affine per axis: u' = pa*u + pb,
            // v' = pc_*v + pd, measured from three surface evaluations. Each
            // planar pcurve is VERIFIED against its 3D edge below and mapped
            // only when the direct reading misses and the mapped one lands.
            double pa = 1.0, pb = 0.0, pc_ = 1.0, pd = 0.0;
            bool plane_measured = false;
            if (f->GetSurface() && f->GetSurface()->GetType() == SmPlane_TYPE) {
                const SmPlane* pl = static_cast<const SmPlane*>(f->GetSurface());
                const SmAxis2Placement& ppos = pl->GetPosition();
                const SmVector3d& po = ppos.GetOriginRef();
                const SmVector3d& px = ppos.GetXAxisRef();
                const SmVector3d& pz = ppos.GetZAxis();
                const SmVector3d py(pz.y * px.z - pz.z * px.y, pz.z * px.x - pz.x * px.z,
                                    pz.x * px.y - pz.y * px.x);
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
                    if (du > 1.0e-30 && dv > 1.0e-30) {
                        pa = ((p10.x - p00.x) * px.x + (p10.y - p00.y) * px.y +
                              (p10.z - p00.z) * px.z) /
                             du;
                        pb = (p00.x - po.x) * px.x + (p00.y - po.y) * px.y +
                             (p00.z - po.z) * px.z - pa * dom.GetUMin();
                        pc_ = ((p01.x - p00.x) * py.x + (p01.y - p00.y) * py.y +
                               (p01.z - p00.z) * py.z) /
                              dv;
                        pd = (p00.x - po.x) * py.x + (p00.y - po.y) * py.y +
                             (p00.z - po.z) * py.z - pc_ * dom.GetVMin();
                        plane_measured = true;
                    }
                }
            }

            // Loops come from the surface-side faceuse (its loops run CCW in
            // UV, matching what SmApiFaceGetBoundaryLoops returned), walked
            // edgeuse by edgeuse: each use carries its OWN orientation and UV
            // trim. The flattened SmApiFaceGetBoundaryLoops walk had to guess
            // the pcurve of a repeated (seam) edge from its orientation, which
            // picks the wrong one on a sphere or cone (probed 2026-12-09, M1.G).
            struct LoopUse {
                SmEdge* edge;
                SmOrientType orient;
                SmBSplineCurve* pcurve;
            };
            std::vector<std::vector<LoopUse>> loops;
            {
                SmFaceuse* up = f->GetUpwardFaceuse();
                SmFaceuse* mate = up ? up->GetMate() : nullptr;
                SmFaceuse* side = nullptr;
                if (up && up->GetOrientation() == SM_OT_SAME) {
                    side = up;
                } else if (mate && mate->GetOrientation() == SM_OT_SAME) {
                    side = mate;
                } else {
                    side = up;
                }
                if (!side) {
                    err = "face " + std::to_string(static_cast<unsigned long>(i)) +
                          ": no faceuse";
                    return TopoDS_Shape();
                }
                SmTArray<SmLoopuse*> loopuses;
                side->GetLoopuses(loopuses);
                for (ULONG li = 0; li < loopuses.GetSize(); ++li) {
                    SmTArray<SmEdgeuse*> eus;
                    loopuses[li]->GetEdgeuses(eus);
                    std::vector<LoopUse> loop;
                    loop.reserve(eus.GetSize());
                    for (ULONG k = 0; k < eus.GetSize(); ++k) {
                        loop.push_back(LoopUse{eus[k]->GetEdge(), eus[k]->GetOrientation(),
                                               eus[k]->GetUVTrimCurve()});
                    }
                    loops.push_back(std::move(loop));
                }
            }

            if (std::getenv("SMLIB2STEP_DEBUG") != nullptr) {
                std::fprintf(stderr, "smlib2step: face %lu: %lu loops",
                             static_cast<unsigned long>(i),
                             static_cast<unsigned long>(loops.size()));
                for (const auto& l : loops) {
                    std::fprintf(stderr, " [%lu edges]", static_cast<unsigned long>(l.size()));
                }
                std::fprintf(stderr, "\n");
            }
            for (ULONG li = 0; li < loops.size(); ++li) {
                TopoDS_Wire wire;
                bb.MakeWire(wire);
                for (ULONG k = 0; k < loops[li].size(); ++k) {
                    SmEdge* e = loops[li][k].edge;
                    const SmOrientType o = loops[li][k].orient;
                    // First use in this face: the edge is the shared one (so
                    // adjacent faces close the shell). A repeated use in the
                    // same face (a seam) gets a fresh edge over the same
                    // geometry, carrying this use's own pcurve.
                    TopoDS_Edge te;
                    const bool first_in_face = face_used.insert(e).second;
                    // A closed edge (a full circle/ellipse: start vertex ==
                    // end vertex) is kept per face. Sharing one closed edge
                    // between the two faces that use it makes ShapeFix split
                    // it at the shared vertex and mangle the adjacent face's
                    // wire (probed 2026-12-09, M1.G: a plate hole's rim became
                    // a two-edge wire and the face bbox grew by the radius).
                    const bool closed = !egmap[e].v1.IsNull() && egmap[e].v1.IsSame(egmap[e].v2);
                    if (!closed && first_in_face) {
                        auto eit = edge_map.find(e);
                        if (eit == edge_map.end()) {
                            std::string me_err;
                            if (!make_topo_edge(egmap[e], te, me_err)) {
                                err = "face " + std::to_string(static_cast<unsigned long>(i)) +
                                      " loop " + std::to_string(static_cast<unsigned long>(li)) +
                                      " edge use " + std::to_string(static_cast<unsigned long>(k)) +
                                      ": " + me_err;
                                return TopoDS_Shape();
                            }
                            edge_map.emplace(e, te);
                        } else {
                            te = eit->second;
                        }
                    } else {
                        std::string me_err;
                        if (!make_topo_edge(egmap[e], te, me_err)) {
                            err = "face " + std::to_string(static_cast<unsigned long>(i)) +
                                  " loop " + std::to_string(static_cast<unsigned long>(li)) +
                                  " edge use " + std::to_string(static_cast<unsigned long>(k)) +
                                  " (closed or repeated use): " + me_err;
                            return TopoDS_Shape();
                        }
                    }
                    if (o == SM_OT_OPPOSITE) {
                        te.Orientation(TopAbs_REVERSED);
                    }

                    // The pcurve of THIS use, straight from its edgeuse.
                    SmBSplineCurve* pc = loops[li][k].pcurve;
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
                              " loop " + std::to_string(static_cast<unsigned long>(li)) +
                              " edge use " + std::to_string(static_cast<unsigned long>(k)) +
                              ": " + pc_err;
                        return TopoDS_Shape();
                    }
                    if (plane_measured && !derived && !pc2.IsNull()) {
                        // Does the pcurve, on the OCCT plane this tool built
                        // (unit axes at the SMLib position), land on the 3D
                        // edge? Checked at the shared parameter midpoint
                        // (SameParameter holds, M0.5). The SMLib plane's own
                        // parameterization may be scaled (its axes carry the
                        // face size, probed 2026-12-09), so the check must go
                        // through the OCCT surface, not SMLib's.
                        auto lands_on_edge = [&](const Handle(Geom2d_Curve)& c2d) -> bool {
                            const SmExtent1d ivl = e->GetInterval();
                            const double tm = 0.5 * (ivl.GetMin() + ivl.GetMax());
                            gp_Pnt2d uv;
                            try {
                                c2d->D0(tm, uv);
                            } catch (Standard_Failure const&) {
                                return false;
                            }
                            const gp_Pnt on_surf = s->Value(uv.X(), uv.Y());
                            SmPoint3d on_edge;
                            if (e->GetCurve()->EvaluatePoint(tm, on_edge) != SM_SUCCESS) {
                                return false;
                            }
                            const double dx = on_surf.X() - on_edge.x;
                            const double dy = on_surf.Y() - on_edge.y;
                            const double dz = on_surf.Z() - on_edge.z;
                            return std::sqrt(dx * dx + dy * dy + dz * dz) <= 1.0e-6;
                        };
                        if (!lands_on_edge(pc2)) {
                            if (std::getenv("SMLIB2STEP_DEBUG") != nullptr) {
                                const SmExtent1d ivl = e->GetInterval();
                                const double tm = 0.5 * (ivl.GetMin() + ivl.GetMax());
                                gp_Pnt2d uv0;
                                pc2->D0(tm, uv0);
                                std::fprintf(stderr,
                                             "smlib2step: face %lu use %lu: direct missed at "
                                             "uv (%.6g, %.6g), affine (%.6g, %.6g, %.6g, %.6g)\n",
                                             static_cast<unsigned long>(i),
                                             static_cast<unsigned long>(k), uv0.X(), uv0.Y(),
                                             pa, pb, pc_, pd);
                            }
                            Handle(Geom2d_BSplineCurve) bpc =
                                Handle(Geom2d_BSplineCurve)::DownCast(pc2);
                            Handle(Geom2d_Curve) scaled;
                            if (!bpc.IsNull()) {
                                TColgp_Array1OfPnt2d poles2(1, bpc->NbPoles());
                                for (Standard_Integer q = 1; q <= bpc->NbPoles(); ++q) {
                                    const gp_Pnt2d& p = bpc->Pole(q);
                                    poles2.SetValue(q, gp_Pnt2d(pa * p.X() + pb,
                                                                pc_ * p.Y() + pd));
                                }
                                scaled = bpc->IsRational()
                                             ? Handle(Geom2d_Curve)(new Geom2d_BSplineCurve(
                                                   poles2, *bpc->Weights(), bpc->Knots(),
                                                   bpc->Multiplicities(), bpc->Degree()))
                                             : Handle(Geom2d_Curve)(new Geom2d_BSplineCurve(
                                                   poles2, bpc->Knots(), bpc->Multiplicities(),
                                                   bpc->Degree()));
                            }
                            if (scaled.IsNull() || !lands_on_edge(scaled)) {
                                err = "face " +
                                      std::to_string(static_cast<unsigned long>(i)) +
                                      " loop " + std::to_string(static_cast<unsigned long>(li)) +
                                      " edge use " +
                                      std::to_string(static_cast<unsigned long>(k)) +
                                      ": planar pcurve matches neither the direct nor the "
                                      "measured-ratio UV reading of its 3D edge";
                                return TopoDS_Shape();
                            }
                            pc2 = scaled;
                        }
                    }
                    // Attach this use's pcurve to the edge for this face.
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
            if (std::getenv("SMLIB2STEP_DEBUG") != nullptr) {
                double farea = -1.0;
                try {
                    GProp_GProps fa;
                    BRepGProp::SurfaceProperties(tfaces[i], fa);
                    farea = fa.Mass();
                } catch (...) {
                }
                std::fprintf(stderr,
                             "smlib2step: face %lu parity: centroid (%.6g, %.6g, %.6g) "
                             "n (%.6g, %.6g, %.6g) in_plus=%d in_minus=%d seed_outward=%d "
                             "tface_area=%.6g\n",
                             static_cast<unsigned long>(i), pt.x, pt.y, pt.z, nrm.x, nrm.y,
                             nrm.z, static_cast<int>(in_plus), static_cast<int>(in_minus),
                             static_cast<int>(outward[i]), farea);
            }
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
