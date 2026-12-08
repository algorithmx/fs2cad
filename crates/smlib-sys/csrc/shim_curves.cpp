// SPDX-License-Identifier: MIT
// Curve construction shared by planar-face and linear-sweep shim entry points.

#include "shim_internal.hpp"

#include <SmApiCurves.h>
#include <SmApiGeneral.h>
#include <SmBSplineCurve.h>
#include <SmCircle.h>
#include <SmContext.h>
#include <SmEllipse.h>
#include <SmExtent1d.h>
#include <SmLine.h>

#include <algorithm>
#include <cmath>

namespace fs2cad::shim {

bool build_orthonormal_frame(
    const double origin[3], const double x_axis[3], const double y_axis[3],
    SmAxis2Placement& out_frame);
int32_t create_curve_from_input(const SmShimCurveInput& in, SmCurve*& out_curve);
void delete_curve_array(SmTArray<SmCurve*>& curves);

bool build_orthonormal_frame(
    const double origin[3],
    const double x_axis[3],
    const double y_axis[3],
    SmAxis2Placement& out_frame
) {
    if (!finite3(origin) || !finite3(x_axis) || !finite3(y_axis)) {
        return false;
    }
    SmVector3d x(x_axis[0], x_axis[1], x_axis[2]);
    if (x.Unitize() != SM_SUCCESS) {
        return false;
    }
    SmVector3d y(y_axis[0], y_axis[1], y_axis[2]);
    y = y - x * x.Dot(y);
    if (y.Unitize() != SM_SUCCESS) {
        return false;
    }
    const SmPoint3d org(origin[0], origin[1], origin[2]);
    return out_frame.SetCanonical(org, x, y) == SM_SUCCESS;
}

namespace {

int32_t create_line(const SmShimCurveInput& in, SmCurve*& out_curve) {
    if (!finite3(in.p0) || !finite3(in.p1)) {
        return SM_SHIM_ERR_INVALID_INPUT;
    }
    const SmPoint3d p0(in.p0[0], in.p0[1], in.p0[2]);
    const SmPoint3d p1(in.p1[0], in.p1[1], in.p1[2]);
    if (p0.DistanceBetween(p1) <= SM_EFF_ZERO) {
        return SM_SHIM_ERR_INVALID_INPUT;
    }
    SmLine* line = nullptr;
    const SmApiStatus st = SmApiCreateLineSegment(p0, p1, line);
    if (st != SM_SUCCESS || !line) {
        delete line;
        return (st != SM_SUCCESS) ? static_cast<int32_t>(st) : SM_SHIM_ERR;
    }
    out_curve = line;
    return SM_SHIM_SUCCESS;
}

bool conic_interval(const SmShimCurveInput& in, SmExtent1d& interval, bool& reversed) {
    if (!std::isfinite(in.start_deg) || !std::isfinite(in.end_deg)) {
        return false;
    }
    double a0 = in.start_deg;
    double a1 = in.end_deg;
    reversed = a1 < a0;
    if (reversed) {
        std::swap(a0, a1);
    }
    const double span = a1 - a0;
    if (span <= 1e-9 || span > 360.0 + 1e-7) {
        return false;
    }
    if (span > 360.0) {
        a1 = a0 + 360.0;
    }
    while (a0 < -360.0) {
        a0 += 360.0;
        a1 += 360.0;
    }
    while (a1 > 360.0) {
        a0 -= 360.0;
        a1 -= 360.0;
    }
    if (a0 < -360.0 || a1 > 360.0) {
        return false;
    }
    interval = SmExtent1d(a0, a1);
    return true;
}

int32_t create_circle(const SmShimCurveInput& in, SmContext& ctx, SmCurve*& out_curve) {
    if (!std::isfinite(in.radius) || in.radius <= SM_EFF_ZERO) {
        return SM_SHIM_ERR_INVALID_INPUT;
    }
    SmAxis2Placement frame;
    SmExtent1d interval;
    bool reversed = false;
    if (!build_orthonormal_frame(in.p0, in.p1, in.y_axis, frame) ||
        !conic_interval(in, interval, reversed)) {
        return SM_SHIM_ERR_INVALID_INPUT;
    }
    SmBoolean inside_out = reversed ? TRUE : FALSE;
    SmCircle* circle = nullptr;
    const SmStatus st =
        SmCircle::CreateCanonical(ctx, frame, in.radius, circle, &interval, &inside_out);
    if (st != SM_SUCCESS || !circle) {
        delete circle;
        return (st != SM_SUCCESS) ? static_cast<int32_t>(st) : SM_SHIM_ERR;
    }
    out_curve = circle;
    return SM_SHIM_SUCCESS;
}

int32_t create_ellipse(const SmShimCurveInput& in, SmContext& ctx, SmCurve*& out_curve) {
    if (!std::isfinite(in.radius) || !std::isfinite(in.radius2) ||
        in.radius <= SM_EFF_ZERO || in.radius2 <= SM_EFF_ZERO) {
        return SM_SHIM_ERR_INVALID_INPUT;
    }
    SmAxis2Placement frame;
    SmExtent1d interval;
    bool reversed = false;
    if (!build_orthonormal_frame(in.p0, in.p1, in.y_axis, frame) ||
        !conic_interval(in, interval, reversed)) {
        return SM_SHIM_ERR_INVALID_INPUT;
    }
    SmBoolean inside_out = reversed ? TRUE : FALSE;
    SmEllipse* ellipse = nullptr;
    const SmStatus st = SmEllipse::CreateCanonical(
        ctx, frame, in.radius, in.radius2, ellipse, &interval, &inside_out);
    if (st != SM_SUCCESS || !ellipse) {
        delete ellipse;
        return (st != SM_SUCCESS) ? static_cast<int32_t>(st) : SM_SHIM_ERR;
    }
    out_curve = ellipse;
    return SM_SHIM_SUCCESS;
}

int32_t create_spline(const SmShimCurveInput& in, SmContext& ctx, SmCurve*& out_curve) {
    if (!in.points || in.point_count < 2 ||
        (in.parameters && !in.point_count) ||
        (in.start_derivative && !finite3(in.start_derivative)) ||
        (in.end_derivative && !finite3(in.end_derivative))) {
        return SM_SHIM_ERR_INVALID_INPUT;
    }
    SmTArray<SmPoint3d> points;
    for (uint32_t i = 0; i < in.point_count; ++i) {
        const double* xyz = in.points + 3 * i;
        if (!finite3(xyz)) {
            return SM_SHIM_ERR_INVALID_INPUT;
        }
        points.Add(SmPoint3d(xyz[0], xyz[1], xyz[2]));
    }
    SmTArray<double> parameters;
    if (in.parameters) {
        for (uint32_t i = 0; i < in.point_count; ++i) {
            if (!std::isfinite(in.parameters[i]) ||
                (i > 0 && in.parameters[i] <= in.parameters[i - 1])) {
                return SM_SHIM_ERR_INVALID_INPUT;
            }
            parameters.Add(in.parameters[i]);
        }
    }
    const SmPoint3d& first = points[0];
    const SmPoint3d& last = points[points.GetSize() - 1];
    const bool closed = first.DistanceBetween(last) <= SM_EFF_ZERO;
    SmVector3d start_derivative(0.0, 0.0, 0.0);
    SmVector3d end_derivative(0.0, 0.0, 0.0);
    if (!closed && in.start_derivative) {
        start_derivative = SmVector3d(
            in.start_derivative[0], in.start_derivative[1], in.start_derivative[2]);
    }
    if (!closed && in.end_derivative) {
        end_derivative = SmVector3d(
            in.end_derivative[0], in.end_derivative[1], in.end_derivative[2]);
    }
    SmBSplineCurve* spline = nullptr;
    const ULONG degree = std::min<ULONG>(3, in.point_count - 1);
    const SmStatus st = SmBSplineCurve::InterpolatePoints(
        ctx,
        points,
        in.parameters ? &parameters : nullptr,
        degree,
        !closed && in.start_derivative ? &start_derivative : nullptr,
        !closed && in.end_derivative ? &end_derivative : nullptr,
        closed ? TRUE : FALSE,
        SM_IT_CENTRIPETAL,
        spline);
    if (st != SM_SUCCESS || !spline) {
        delete spline;
        return (st != SM_SUCCESS) ? static_cast<int32_t>(st) : SM_SHIM_ERR;
    }
    out_curve = spline;
    return SM_SHIM_SUCCESS;
}

} // namespace

int32_t create_curve_from_input(const SmShimCurveInput& in, SmCurve*& out_curve) {
    out_curve = nullptr;
    SmContext* ctx = SmApiGetOrCreateContext();
    if (!ctx) {
        return SM_SHIM_ERR_NOT_INITIALIZED;
    }
    switch (in.kind) {
        case SM_CURVE_INPUT_LINE:
            return create_line(in, out_curve);
        case SM_CURVE_INPUT_CIRCLE_ARC:
            return create_circle(in, *ctx, out_curve);
        case SM_CURVE_INPUT_ELLIPSE_ARC:
            return create_ellipse(in, *ctx, out_curve);
        case SM_CURVE_INPUT_FIT_SPLINE:
            return create_spline(in, *ctx, out_curve);
        default:
            return SM_SHIM_ERR_INVALID_INPUT;
    }
}

void delete_curve_array(SmTArray<SmCurve*>& curves) {
    for (ULONG i = 0; i < curves.GetSize(); ++i) {
        delete curves[i];
        curves[i] = nullptr;
    }
    curves.ReSet();
}

} // namespace fs2cad::shim
