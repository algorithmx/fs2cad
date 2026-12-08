// SPDX-License-Identifier: MIT
// Exception-safe C shim over NVIDIA SMLib and SM_API.

#include "smlib_shim.h"

#include <SmApiBrep.h>
#include <SmApiCurves.h>
#include <SmApiGeneral.h>
#include <SmApiImportExport.h>
#include <SmApiPrimitives.h>
#include <SmApiQueries.h>
#include <SmApiTessellationParams.h>
#include <SmApiTrimmedSurfaces.h>
#include <SmApiTypes.h>

#include <SmAttribute.h>
#include <SmAxis2Placement.h>
#include <SmBSplineCurve.h>
#include <SmBSplineSurface.h>
#include <SmBrep.h>
#include <SmBrepData.h>
#include <SmCircle.h>
#include <SmCone.h>
#include <SmContext.h>
#include <SmCurve.h>
#include <SmCurveTypes.h>
#include <SmCylinder.h>
#include <SmEdge.h>
#include <SmEdgeuse.h>
#include <SmEllipse.h>
#include <SmExtent1d.h>
#include <SmExtent2d.h>
#include <SmExtent3d.h>
#include <SmFace.h>
#include <SmFaceuse.h>
#include <SmLine.h>
#include <SmLoop.h>
#include <SmMessages.h>
#include <SmPlane.h>
#include <SmPoly.h>
#include <SmPrimitiveCreation.h>
#include <SmRegion.h>
#include <SmShell.h>
#include <SmSphere.h>
#include <SmSurfTypes.h>
#include <SmSurface.h>
#include <SmTArray.h>
#include <SmThreadLocalStorage.h>
#include <SmTorus.h>
#include <SmVector2d.h>
#include <SmVector3d.h>
#include <SmVertex.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <limits>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace {

constexpr size_t kMaxTrailBytes = 4096;

thread_local std::string t_last_error;
thread_local std::string t_error_trail;
thread_local bool        t_trail_truncated = false;

SmErrorCallbackFunctionPtr s_prev_error_cb = nullptr;
std::atomic<bool>          s_initialized{false};

struct StatusEntry {
    SmStatus    code;
    const char* name;
};

constexpr StatusEntry kStatusTable[] = {
    { SM_SUCCESS,                     "SM_SUCCESS"                     },
    { SM_ERR,                         "SM_ERR"                         },
    { SM_ERR_OUT_OF_MEMORY,           "SM_ERR_OUT_OF_MEMORY"           },
    { SM_ERR_UNKNOWN,                 "SM_ERR_UNKNOWN"                 },
    { SM_ERR_FATAL,                   "SM_ERR_FATAL"                   },
    { SM_ERR_ASSERT_FAILURE,          "SM_ERR_ASSERT_FAILURE"          },
    { SM_ERR_NULL_POINTER,            "SM_ERR_NULL_POINTER"            },
    { SM_ERR_INVALID_INPUT,           "SM_ERR_INVALID_INPUT"           },
    { SM_ERR_NON_NULL_OUTPUT_POINTER, "SM_ERR_NON_NULL_OUTPUT_POINTER" },
    { SM_ERR_ASSERTVALID_FAILURE,     "SM_ERR_ASSERTVALID_FAILURE"     },
    { SM_ERR_OUTSIDE_OF_DOMAIN,       "SM_ERR_OUTSIDE_OF_DOMAIN"       },
    { SM_ERR_NOT_WITHIN_TOLERANCE,    "SM_ERR_NOT_WITHIN_TOLERANCE"    },
    { SM_ERR_NOT_CONVERGING,          "SM_ERR_NOT_CONVERGING"          },
    { SM_ERR_WARNING,                 "SM_ERR_WARNING"                 },
    { SM_ERR_MESSAGE,                 "SM_ERR_MESSAGE"                 },
    { SM_ERR_AXIS_INSIDE_FACE,        "SM_ERR_AXIS_INSIDE_FACE"        },
    { SM_ERR_LICENSE_EXPIRED,         "SM_ERR_LICENSE_EXPIRED"         },
    { SM_ERR_BAD_INTERSECTIONS,       "SM_ERR_BAD_INTERSECTIONS"       },
    { SM_ERR_BAD_COINCIDENT_VERTICES, "SM_ERR_BAD_COINCIDENT_VERTICES" },
    { SM_ERR_BAD_SURFACE_POINT,       "SM_ERR_BAD_SURFACE_POINT"       },
    { SM_ERR_BAD_TANGENT_DROP,        "SM_ERR_BAD_TANGENT_DROP"        },
    { SM_ERR_DEGENERATE_SURFACE,      "SM_ERR_DEGENERATE_SURFACE"      },
    { SM_ERR_BAD_FIND_DEGEN_PARAM,    "SM_ERR_BAD_FIND_DEGEN_PARAM"    },
    { SM_ERR_METHOD_FAILURE_QUITING,  "SM_ERR_METHOD_FAILURE_QUITING"  },
    { SM_ERR_NOTYET_HEAL_FACE,        "SM_ERR_NOTYET_HEAL_FACE"        },
    { SM_ERR_TESS_FAIL_FACE,          "SM_ERR_TESS_FAIL_FACE"          },
};

const char* status_name(SmStatus s) {
    for (const auto& entry : kStatusTable) {
        if (entry.code == s) {
            return entry.name;
        }
    }
    return "SM_ERR_???";
}

std::string basename_of(const std::string& path) {
    const size_t pos = path.find_last_of("/\\");
    return (pos == std::string::npos) ? path : path.substr(pos + 1);
}

void shim_error_callback(SmStatus error, const TCHAR* file_name, ULONG line_num, const TCHAR* message) {
    if (s_prev_error_cb) {
        s_prev_error_cb(error, file_name, line_num, message);
    }
    if (error == SM_SUCCESS || error == SM_ERR_WARNING || error == SM_ERR_MESSAGE) {
        return;
    }
    if (t_trail_truncated) {
        return;
    }
    std::string entry = status_name(error);
    if (file_name) {
        const std::string f = smos_FromTChar(file_name);
        if (!f.empty()) {
            entry += " at ";
            entry += basename_of(f);
            entry += ":";
            entry += std::to_string(line_num);
        }
    }
    if (message) {
        const std::string m = smos_FromTChar(message);
        if (!m.empty()) {
            entry += " (";
            entry += m;
            entry += ")";
        }
    }
    if (!t_error_trail.empty()) {
        t_error_trail += "; ";
    }
    t_error_trail += entry;
    if (t_error_trail.size() >= kMaxTrailBytes) {
        t_error_trail += " ...[truncated]";
        t_trail_truncated = true;
    }
}

void clear_error_state() {
    t_last_error.clear();
    t_error_trail.clear();
    t_trail_truncated = false;
}

int32_t record_status_error(const char* op, SmStatus status) {
    if (status == SM_SUCCESS) {
        return SM_SHIM_SUCCESS;
    }
    t_last_error = op;
    t_last_error += " failed: ";
    t_last_error += status_name(status);
    t_last_error += " (";
    t_last_error += std::to_string(static_cast<long>(status));
    t_last_error += ")";
    if (!t_error_trail.empty()) {
        t_last_error += ". Kernel trace: ";
        t_last_error += t_error_trail;
    }
    return static_cast<int32_t>(status);
}

int32_t record_custom_error(int32_t code, const char* op, const std::string& detail) {
    t_last_error = op;
    t_last_error += ": ";
    t_last_error += detail;
    if (!t_error_trail.empty()) {
        t_last_error += ". Kernel trace: ";
        t_last_error += t_error_trail;
    }
    return code;
}

template <typename Fn>
int32_t ffi_guard(const char* op, Fn&& fn) {
    clear_error_state();
    try {
        return fn();
    } catch (const std::exception& e) {
        return record_custom_error(SM_SHIM_ERR_CPP_EXCEPTION, op,
                                   std::string("C++ exception: ") + e.what());
    } catch (...) {
        return record_custom_error(SM_SHIM_ERR_CPP_EXCEPTION, op, "unknown C++ exception");
    }
}

inline SmBrep* to_brep(SmShimBrep* h) {
    return reinterpret_cast<SmBrep*>(h);
}

inline const SmBrep* to_brep(const SmShimBrep* h) {
    return reinterpret_cast<const SmBrep*>(h);
}

inline SmShimBrep* from_brep(SmBrep* b) {
    return reinterpret_cast<SmShimBrep*>(b);
}

bool finite3(const double v[3]) {
    return v != nullptr && std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}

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
    // Gram-Schmidt orthogonalize y against x
    y = y - x * x.Dot(y);
    if (y.Unitize() != SM_SUCCESS) {
        return false;
    }
    const SmPoint3d org(origin[0], origin[1], origin[2]);
    return out_frame.SetCanonical(org, x, y) == SM_SUCCESS;
}

void ensure_context_initialized() {
    if (!s_initialized.load(std::memory_order_acquire)) {
        SmApiCreateContext();
        bool expected = false;
        if (s_initialized.compare_exchange_strong(expected, true)) {
            s_prev_error_cb = SmThreadLocalStorage::GetErrCallbackFunction();
            smos_SetErrorCallback(shim_error_callback);
        }
    }
}

void copy_vec3(const SmVector3d& v, double out[3]) {
    out[0] = v.x;
    out[1] = v.y;
    out[2] = v.z;
}

SmVector3d unit_normal_or(const SmVector3d& v, const SmVector3d& fallback) {
    const double len = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
    if (!std::isfinite(len) || len <= 1e-30) {
        return fallback;
    }
    return v / len;
}

SmVector3d poly_vertex_normal(SmPolyVertex* vertex, SmFace* original, const SmVector3d& face_fallback) {
    const auto& normals = vertex->GetNormalsRef();
    const auto& faces = vertex->GetFacesRef();
    SmVector3d avg(0.0, 0.0, 0.0);
    for (ULONG i = 0; i < normals.GetSize(); ++i) {
        avg += normals[i];
    }
    avg = unit_normal_or(avg, face_fallback);
    if (original) {
        for (ULONG i = 0; i < faces.GetSize() && i < normals.GetSize(); ++i) {
            if (faces[i] == static_cast<SmTopology*>(original)) {
                return unit_normal_or(normals[i], avg);
            }
        }
    }
    return avg;
}

int32_t create_curve_from_input(const SmShimCurveInput& in, SmCurve*& out_curve) {
    out_curve = nullptr;
    SmContext* ctx = SmApiGetOrCreateContext();
    if (!ctx) {
        return SM_SHIM_ERR_NOT_INITIALIZED;
    }

    if (in.kind == SM_CURVE_INPUT_LINE) {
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

    if (in.kind == SM_CURVE_INPUT_CIRCLE_ARC) {
        if (!std::isfinite(in.radius) || in.radius <= SM_EFF_ZERO ||
            !std::isfinite(in.start_deg) || !std::isfinite(in.end_deg)) {
            return SM_SHIM_ERR_INVALID_INPUT;
        }
        SmAxis2Placement frame;
        if (!build_orthonormal_frame(in.p0, in.p1, in.y_axis, frame)) {
            return SM_SHIM_ERR_INVALID_INPUT;
        }
        double a0 = in.start_deg;
        double a1 = in.end_deg;
        if (a1 <= a0) {
            a1 += 360.0;
        }
        double span = a1 - a0;
        if (span <= 1e-9 || span > 360.0 + 1e-7) {
            return SM_SHIM_ERR_INVALID_INPUT;
        }
        if (span > 360.0) {
            a1 = a0 + 360.0;
        }
        // Shift into [-360, 360] required by SmCircle::CreateCanonical.
        while (a0 < -360.0) {
            a0 += 360.0;
            a1 += 360.0;
        }
        while (a1 > 360.0) {
            a0 -= 360.0;
            a1 -= 360.0;
        }
        if (a0 < -360.0 || a1 > 360.0) {
            return SM_SHIM_ERR_INVALID_INPUT;
        }
        const SmExtent1d interval(a0, a1);
        SmCircle* circle = nullptr;
        const SmStatus st = SmCircle::CreateCanonical(*ctx, frame, in.radius, circle, &interval, nullptr);
        if (st != SM_SUCCESS || !circle) {
            delete circle;
            return (st != SM_SUCCESS) ? static_cast<int32_t>(st) : SM_SHIM_ERR;
        }
        out_curve = circle;
        return SM_SHIM_SUCCESS;
    }

    return SM_SHIM_ERR_INVALID_INPUT;
}

void delete_curve_array(SmTArray<SmCurve*>& curves) {
    for (ULONG i = 0; i < curves.GetSize(); ++i) {
        delete curves[i];
        curves[i] = nullptr;
    }
    curves.ReSet();
}

int32_t set_aobject_tag(SmAObject* obj, int64_t tag) {
    if (!obj) {
        return SM_SHIM_ERR_NULL_POINTER;
    }
    SmAttribute* existing = obj->FindAttribute(SM_SHIM_TAG_ATTR_ID);
    if (existing) {
        if (existing->IsKindOf(SmLongAttribute_TYPE)) {
            static_cast<SmLongAttribute*>(existing)->SetValue(static_cast<long>(tag));
            return SM_SHIM_SUCCESS;
        }
        obj->RemoveAttribute(existing);
    }
    const SmContext* ctx = SmApiGetOrCreateContext();
    if (!ctx) {
        return SM_SHIM_ERR_NOT_INITIALIZED;
    }
    SmLongAttribute* attr = new (*ctx) SmLongAttribute(
        SM_SHIM_TAG_ATTR_ID, static_cast<long>(tag), SM_AB_COPY);
    if (!attr) {
        return SM_SHIM_ERR_OUT_OF_MEMORY;
    }
    obj->AddAttribute(attr);
    return SM_SHIM_SUCCESS;
}

bool get_aobject_tag(const SmAObject* obj, int64_t* out_tag) {
    if (!obj) {
        return false;
    }
    SmAttribute* attr = obj->FindAttribute(SM_SHIM_TAG_ATTR_ID);
    if (!attr) {
        return false;
    }
    if (attr->IsKindOf(SmLongAttribute_TYPE)) {
        if (out_tag) {
            *out_tag = static_cast<int64_t>(static_cast<SmLongAttribute*>(attr)->GetValue());
        }
        return true;
    }
    if (attr->GetNumLongElements() >= 1 && attr->GetLongElementsAddress() != nullptr) {
        if (out_tag) {
            *out_tag = static_cast<int64_t>(attr->GetLongElementsAddress()[0]);
        }
        return true;
    }
    return false;
}

int32_t run_boolean(
    SmShimBrep* target_h,
    SmShimBrep* tool_h,
    SmBooleanOperationType op_type,
    const char* op_name,
    int32_t* out_tool_consumed,
    SmShimBrep** out_result
) {
    if (out_tool_consumed) {
        *out_tool_consumed = 0;
    }
    if (out_result) {
        *out_result = nullptr;
    }
    if (!target_h || !tool_h || !out_tool_consumed || !out_result) {
        return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, op_name, "null argument");
    }
    if (target_h == tool_h) {
        return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, op_name, "target and tool must be distinct");
    }
    ensure_context_initialized();
    SmBrep* b1 = to_brep(target_h);
    SmBrep* b2 = to_brep(tool_h);
    SmBrep* res = nullptr;
    const SmApiStatus st = SmApiBoolean(b1, b2, op_type, res);
    if (st != SM_SUCCESS || res == nullptr) {
        *out_tool_consumed = 0;
        *out_result = nullptr;
        return record_status_error(op_name, st != SM_SUCCESS ? st : SM_ERR);
    }
    // SmApiBoolean deletes b2 on success and returns modified b1 in place.
    *out_tool_consumed = 1;
    *out_result = from_brep(res);
    return SM_SHIM_SUCCESS;
}

uint32_t classify_surface_kind(const SmSurface* surf) {
    if (!surf) {
        return SM_SURF_UNKNOWN;
    }
    const SM_TYPE t = surf->GetType();
    if (t == SmPlane_TYPE)          return SM_SURF_PLANE;
    if (t == SmCylinder_TYPE)       return SM_SURF_CYLINDER;
    if (t == SmCone_TYPE)           return SM_SURF_CONE;
    if (t == SmSphere_TYPE)         return SM_SURF_SPHERE;
    if (t == SmTorus_TYPE)          return SM_SURF_TORUS;
    if (t == SmBSplineSurface_TYPE) return SM_SURF_BSPLINE;
    return SM_SURF_OTHER;
}

uint32_t classify_curve_kind(const SmCurve* curve) {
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

template <typename T>
T* alloc_copy_vec(const std::vector<T>& src) {
    if (src.empty()) {
        return nullptr;
    }
    const size_t bytes = src.size() * sizeof(T);
    T* dst = static_cast<T*>(std::malloc(bytes));
    if (!dst) {
        return nullptr;
    }
    std::memcpy(dst, src.data(), bytes);
    return dst;
}

} // namespace

extern "C" {

int32_t sm_init_context(void) {
    return ffi_guard("sm_init_context", []() -> int32_t {
        ensure_context_initialized();
        return SmApiGetOrCreateContext() ? SM_SHIM_SUCCESS : SM_SHIM_ERR_NOT_INITIALIZED;
    });
}

const char* sm_last_error_message(void) {
    return t_last_error.c_str();
}

void sm_brep_free(SmShimBrep* brep) {
    if (!brep) {
        return;
    }
    try {
        delete to_brep(brep);
    } catch (...) {
    }
}

int32_t sm_brep_copy(const SmShimBrep* src, SmShimBrep** out_copy) {
    return ffi_guard("sm_brep_copy", [&]() -> int32_t {
        if (!src || !out_copy) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_brep_copy", "null argument");
        }
        *out_copy = nullptr;
        ensure_context_initialized();
        SmBrep* copy = nullptr;
        const SmApiStatus st = SmApiBrepCopy(to_brep(src), copy);
        if (st != SM_SUCCESS || !copy) {
            delete copy;
            return record_status_error("SmApiBrepCopy", st != SM_SUCCESS ? st : SM_ERR);
        }
        *out_copy = from_brep(copy);
        return SM_SHIM_SUCCESS;
    });
}

int32_t sm_create_box(const double origin[3], double dx, double dy, double dz, SmShimBrep** out_brep) {
    return ffi_guard("sm_create_box", [&]() -> int32_t {
        if (!out_brep || !finite3(origin) ||
            !std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(dz) ||
            dx <= SM_EFF_ZERO || dy <= SM_EFF_ZERO || dz <= SM_EFF_ZERO) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_create_box", "invalid box dimensions or origin");
        }
        *out_brep = nullptr;
        ensure_context_initialized();
        SmBrep* brep = nullptr;
        const SmApiStatus st = SmApiCreateBox(
            SmVector3d(origin[0], origin[1], origin[2]), dx, dy, dz, brep);
        if (st != SM_SUCCESS || !brep) {
            delete brep;
            return record_status_error("SmApiCreateBox", st != SM_SUCCESS ? st : SM_ERR);
        }
        *out_brep = from_brep(brep);
        return SM_SHIM_SUCCESS;
    });
}

int32_t sm_create_cylinder(const double origin[3], double radius, double height, SmShimBrep** out_brep) {
    return ffi_guard("sm_create_cylinder", [&]() -> int32_t {
        if (!out_brep || !finite3(origin) ||
            !std::isfinite(radius) || !std::isfinite(height) ||
            radius <= SM_EFF_ZERO || height <= SM_EFF_ZERO) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_create_cylinder", "invalid cylinder dimensions");
        }
        *out_brep = nullptr;
        ensure_context_initialized();
        SmBrep* brep = nullptr;
        const SmApiStatus st = SmApiCreateCylinder(
            SmVector3d(origin[0], origin[1], origin[2]), radius, height, brep);
        if (st != SM_SUCCESS || !brep) {
            delete brep;
            return record_status_error("SmApiCreateCylinder", st != SM_SUCCESS ? st : SM_ERR);
        }
        *out_brep = from_brep(brep);
        return SM_SHIM_SUCCESS;
    });
}

int32_t sm_create_sphere(const double center[3], double radius, SmShimBrep** out_brep) {
    return ffi_guard("sm_create_sphere", [&]() -> int32_t {
        if (!out_brep || !finite3(center) || !std::isfinite(radius) || radius <= SM_EFF_ZERO) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_create_sphere", "invalid sphere center or radius");
        }
        *out_brep = nullptr;
        ensure_context_initialized();
        SmBrep* brep = nullptr;
        const SmApiStatus st = SmApiCreateSphere(
            SmVector3d(center[0], center[1], center[2]), radius, brep);
        if (st != SM_SUCCESS || !brep) {
            delete brep;
            return record_status_error("SmApiCreateSphere", st != SM_SUCCESS ? st : SM_ERR);
        }
        *out_brep = from_brep(brep);
        return SM_SHIM_SUCCESS;
    });
}

int32_t sm_create_plane_sheet(
    const double origin[3],
    const double x_axis[3],
    const double y_axis[3],
    double width,
    double height,
    SmShimBrep** out_brep
) {
    return ffi_guard("sm_create_plane_sheet", [&]() -> int32_t {
        if (!out_brep || !std::isfinite(width) || !std::isfinite(height) ||
            width <= SM_EFF_ZERO || height <= SM_EFF_ZERO) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_create_plane_sheet", "invalid plane sheet dimensions");
        }
        *out_brep = nullptr;
        SmAxis2Placement frame;
        if (!build_orthonormal_frame(origin, x_axis, y_axis, frame)) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_create_plane_sheet", "invalid plane coordinate frame");
        }
        ensure_context_initialized();
        SmContext* ctx = SmApiGetOrCreateContext();
        SmBrep* brep = SmPrimitiveCreation::CreateRectangle(*ctx, 1.0e-5, width, height, frame);
        if (!brep || brep->GetNumFaces() == 0) {
            delete brep;
            return record_custom_error(SM_SHIM_ERR, "sm_create_plane_sheet", "CreateRectangle returned empty brep");
        }
        *out_brep = from_brep(brep);
        return SM_SHIM_SUCCESS;
    });
}

int32_t sm_create_planar_face_from_loops(
    const uint32_t* loop_curve_counts,
    uint32_t num_loops,
    const SmShimCurveInput* curves_in,
    SmShimBrep** out_brep
) {
    return ffi_guard("sm_create_planar_face_from_loops", [&]() -> int32_t {
        if (!out_brep || !loop_curve_counts || !curves_in || num_loops == 0) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_create_planar_face_from_loops", "null or empty loop input");
        }
        *out_brep = nullptr;
        ensure_context_initialized();

        uint64_t total_curves = 0;
        for (uint32_t i = 0; i < num_loops; ++i) {
            if (loop_curve_counts[i] == 0) {
                return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_create_planar_face_from_loops", "empty loop count");
            }
            total_curves += loop_curve_counts[i];
        }

        SmTArray<SmCurve*> sm_curves;
        for (uint64_t i = 0; i < total_curves; ++i) {
            SmCurve* c = nullptr;
            const int32_t st = create_curve_from_input(curves_in[i], c);
            if (st != SM_SHIM_SUCCESS) {
                delete_curve_array(sm_curves);
                return record_status_error("sm_create_planar_face_from_loops(curve)", st);
            }
            sm_curves.Add(c);
        }

        SmBrep* brep = nullptr;
        const SmApiStatus st = SmApiCreatePlanarFaces(sm_curves, brep);
        if (st != SM_SUCCESS || !brep || brep->GetNumFaces() == 0) {
            // SmApiCreatePlanarFaces detaches input curves on failure and leaves ownership to caller.
            delete brep;
            delete_curve_array(sm_curves);
            return record_status_error("SmApiCreatePlanarFaces", st != SM_SUCCESS ? st : SM_ERR);
        }
        *out_brep = from_brep(brep);
        return SM_SHIM_SUCCESS;
    });
}

int32_t sm_linear_sweep(
    const SmShimCurveInput* curves_in,
    uint32_t num_curves,
    const double dir[3],
    double distance,
    int32_t cap_ends,
    SmShimBrep** out_brep
) {
    return ffi_guard("sm_linear_sweep", [&]() -> int32_t {
        if (!out_brep || !curves_in || num_curves == 0 || !finite3(dir) || !std::isfinite(distance)) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_linear_sweep", "invalid sweep arguments");
        }
        *out_brep = nullptr;
        ensure_context_initialized();

        SmVector3d sweep_dir(dir[0], dir[1], dir[2]);
        if (sweep_dir.Unitize() != SM_SUCCESS) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_linear_sweep", "zero sweep direction");
        }
        double sweep_dist = distance;
        if (std::abs(sweep_dist) <= SM_EFF_ZERO) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_linear_sweep", "zero sweep distance");
        }
        if (sweep_dist < 0.0) {
            sweep_dir = -sweep_dir;
            sweep_dist = -sweep_dist;
        }

        SmTArray<SmCurve*> sm_curves;
        for (uint32_t i = 0; i < num_curves; ++i) {
            SmCurve* c = nullptr;
            const int32_t st = create_curve_from_input(curves_in[i], c);
            if (st != SM_SHIM_SUCCESS) {
                delete_curve_array(sm_curves);
                return record_status_error("sm_linear_sweep(curve)", st);
            }
            sm_curves.Add(c);
        }

        SmBrep* brep = nullptr;
        const SmApiStatus st = SmApiCreateLinearSweep(
            sm_curves, sweep_dir, sweep_dist, cap_ends ? TRUE : FALSE, brep);
        // SmApiCreateLinearSweep copies input curves; caller still owns sm_curves.
        delete_curve_array(sm_curves);

        if (st != SM_SUCCESS || !brep) {
            delete brep;
            return record_status_error("SmApiCreateLinearSweep", st != SM_SUCCESS ? st : SM_ERR);
        }
        *out_brep = from_brep(brep);
        return SM_SHIM_SUCCESS;
    });
}

int32_t sm_boolean_union(SmShimBrep* target, SmShimBrep* tool, int32_t* out_tool_consumed, SmShimBrep** out_result) {
    return ffi_guard("sm_boolean_union", [&]() {
        return run_boolean(target, tool, SM_BO_UNION, "SmApiBoolean(UNION)", out_tool_consumed, out_result);
    });
}

int32_t sm_boolean_difference(SmShimBrep* target, SmShimBrep* tool, int32_t* out_tool_consumed, SmShimBrep** out_result) {
    return ffi_guard("sm_boolean_difference", [&]() {
        return run_boolean(target, tool, SM_BO_DIFFERENCE, "SmApiBoolean(DIFFERENCE)", out_tool_consumed, out_result);
    });
}

int32_t sm_boolean_intersection(SmShimBrep* target, SmShimBrep* tool, int32_t* out_tool_consumed, SmShimBrep** out_result) {
    return ffi_guard("sm_boolean_intersection", [&]() {
        return run_boolean(target, tool, SM_BO_INTERSECTION, "SmApiBoolean(INTERSECTION)", out_tool_consumed, out_result);
    });
}

int32_t sm_fillet_edges(SmShimBrep* brep, const uint32_t* edge_indices, uint32_t edge_count, double radius) {
    return ffi_guard("sm_fillet_edges", [&]() -> int32_t {
        if (!brep || (edge_count != 0 && !edge_indices) || !std::isfinite(radius) ||
            radius <= SM_EFF_ZERO) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_fillet_edges", "invalid argument");
        }
        ensure_context_initialized();
        SmBrep* b = to_brep(brep);
        SmTArray<SmEdge*> all_edges;
        b->GetEdges(all_edges);
        SmTArray<SmEdge*> edges;
        for (uint32_t i = 0; i < edge_count; ++i) {
            if (edge_indices[i] >= all_edges.GetSize()) {
                return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_fillet_edges",
                                           "edge index out of range");
            }
            edges.Add(all_edges[edge_indices[i]]);
        }
        if (edges.GetSize() == 0) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_fillet_edges", "no edges");
        }
        // lXSectType=1: circular; lContinuity=1: G1 (three-edge corners are G1
        // regardless); dThumbweight=1.0: the documented default.
        const SmApiStatus st = SmApiFilletEdges(b, edges, radius, 1, 1, 1.0);
        if (st != SM_SUCCESS) {
            return record_status_error("SmApiFilletEdges", st);
        }
        return SM_SHIM_SUCCESS;
    });
}

int32_t sm_brep_transform(SmShimBrep* brep, const double m[16]) {
    return ffi_guard("sm_brep_transform", [&]() -> int32_t {
        if (!brep || !m) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_brep_transform", "null argument");
        }
        for (int i = 0; i < 16; ++i) {
            if (!std::isfinite(m[i])) {
                return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_brep_transform", "non-finite matrix entry");
            }
        }
        // Must be an affine matrix: bottom row [0, 0, 0, 1].
        if (std::abs(m[12]) > 1e-12 || std::abs(m[13]) > 1e-12 ||
            std::abs(m[14]) > 1e-12 || std::abs(m[15] - 1.0) > 1e-12) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_brep_transform", "bottom row must be [0,0,0,1]");
        }
        const SmVector3d col0(m[0], m[4], m[8]);
        const SmVector3d col1(m[1], m[5], m[9]);
        const SmVector3d col2(m[2], m[6], m[10]);
        const double det = col0.Dot(col1 * col2);
        if (std::abs(det) <= 1e-24) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_brep_transform", "singular transform matrix");
        }

        ensure_context_initialized();
        SmBrep* b = to_brep(brep);

        // Fast rigid-body path preserves analytic surfaces cleanly without SVD noise.
        const double l0 = col0.Length();
        const double l1 = col1.Length();
        const double l2 = col2.Length();
        if (std::abs(l0 - 1.0) < SM_EFF_ZERO &&
            std::abs(l1 - 1.0) < SM_EFF_ZERO &&
            std::abs(l2 - 1.0) < SM_EFF_ZERO &&
            det > 0.0 &&
            std::abs(col0.Dot(col1)) < SM_EFF_ZERO &&
            std::abs(col0.Dot(col2)) < SM_EFF_ZERO &&
            std::abs(col1.Dot(col2)) < SM_EFF_ZERO) {
            SmAxis2Placement placement;
            const SmPoint3d disp(m[3], m[7], m[11]);
            SmVector3d ux = col0;
            SmVector3d uy = col1;
            ux.Unitize();
            uy.Unitize();
            if (placement.SetCanonical(disp, ux, uy) == SM_SUCCESS) {
                const SmStatus st = b->Transform(placement, nullptr, TRUE);
                return st == SM_SUCCESS ? SM_SHIM_SUCCESS : record_status_error("SmBrep::Transform(rigid)", st);
            }
        }

        // Row-vector transpose for SmBrep::Transform(double[4][4]): p_row' = p_row * A.
        double a[4][4];
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c) {
                a[c][r] = m[r * 4 + c];
            }
        }
        const SmStatus st = b->Transform(a, TRUE);
        return st == SM_SUCCESS ? SM_SHIM_SUCCESS : record_status_error("SmBrep::Transform(4x4)", st);
    });
}

int32_t sm_brep_mass_properties(
    const SmShimBrep* brep,
    double relative_accuracy,
    SmShimMassProperties* out_props
) {
    return ffi_guard("sm_brep_mass_properties", [&]() -> int32_t {
        if (!brep || !out_props || !std::isfinite(relative_accuracy) || relative_accuracy <= 0.0) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_brep_mass_properties", "invalid argument");
        }
        ensure_context_initialized();
        const SmBrep* b = to_brep(brep);

        SmPoint3d bb_min, bb_max;
        SmApiStatus st = SmApiBrepBoundingBox(b, FALSE, bb_min, bb_max);
        if (st != SM_SUCCESS) {
            return record_status_error("SmApiBrepBoundingBox", st);
        }
        const SmPoint3d mid = 0.5 * (bb_min + bb_max);

        double area = 0.0, volume = 0.0, mass = 0.0;
        SmPoint3d centroid;
        SmVector3d moments_mid, products_mid;
        st = SmApiBrepComputeMassProperties(
            b, relative_accuracy, 1.0, mid,
            area, volume, mass, centroid, moments_mid, products_mid);
        if (st != SM_SUCCESS) {
            return record_status_error("SmApiBrepComputeMassProperties", st);
        }

        // Shift moments/products from mid to centroid using parallel-axis theorem.
        // Since centroid is the center of mass (first moment about centroid == 0):
        //   I_mid = I_cm + m * ... => I_cm = I_mid - m * ...
        const SmVector3d d = mid - centroid;
        out_props->area = area;
        out_props->volume = volume;
        out_props->mass = mass;
        copy_vec3(centroid, out_props->centroid);
        out_props->moments_of_inertia[0] = moments_mid.x - mass * (d.y * d.y + d.z * d.z);
        out_props->moments_of_inertia[1] = moments_mid.y - mass * (d.x * d.x + d.z * d.z);
        out_props->moments_of_inertia[2] = moments_mid.z - mass * (d.x * d.x + d.y * d.y);
        out_props->products_of_inertia[0] = products_mid.x - mass * (d.y * d.z);
        out_props->products_of_inertia[1] = products_mid.y - mass * (d.z * d.x);
        out_props->products_of_inertia[2] = products_mid.z - mass * (d.x * d.y);
        return SM_SHIM_SUCCESS;
    });
}

int32_t sm_brep_volume(const SmShimBrep* brep, double relative_accuracy, double* out_volume) {
    return ffi_guard("sm_brep_volume", [&]() -> int32_t {
        if (!brep || !out_volume || !std::isfinite(relative_accuracy) || relative_accuracy <= 0.0) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_brep_volume", "invalid argument");
        }
        ensure_context_initialized();
        double vol = 0.0;
        const SmApiStatus st = SmApiBrepComputeVolume(to_brep(brep), relative_accuracy, vol);
        if (st != SM_SUCCESS) {
            return record_status_error("SmApiBrepComputeVolume", st);
        }
        *out_volume = vol;
        return SM_SHIM_SUCCESS;
    });
}

int32_t sm_brep_area(SmShimBrep* brep, double relative_accuracy, double* out_area) {
    return ffi_guard("sm_brep_area", [&]() -> int32_t {
        if (!brep || !out_area || !std::isfinite(relative_accuracy) || relative_accuracy <= 0.0) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_brep_area", "invalid argument");
        }
        ensure_context_initialized();
        double area = 0.0;
        const SmApiStatus st = SmApiBrepComputeArea(to_brep(brep), relative_accuracy, area);
        if (st != SM_SUCCESS) {
            return record_status_error("SmApiBrepComputeArea", st);
        }
        *out_area = area;
        return SM_SHIM_SUCCESS;
    });
}

int32_t sm_brep_bbox(const SmShimBrep* brep, int32_t tight, SmShimBBox* out_bbox) {
    return ffi_guard("sm_brep_bbox", [&]() -> int32_t {
        if (!brep || !out_bbox) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_brep_bbox", "null argument");
        }
        ensure_context_initialized();
        SmPoint3d mn, mx;
        const SmApiStatus st = SmApiBrepBoundingBox(to_brep(brep), tight ? TRUE : FALSE, mn, mx);
        if (st != SM_SUCCESS) {
            return record_status_error("SmApiBrepBoundingBox", st);
        }
        copy_vec3(mn, out_bbox->min);
        copy_vec3(mx, out_bbox->max);
        return SM_SHIM_SUCCESS;
    });
}

int32_t sm_brep_is_manifold(const SmShimBrep* brep, int32_t* out_is_manifold) {
    return ffi_guard("sm_brep_is_manifold", [&]() -> int32_t {
        if (!brep || !out_is_manifold) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_brep_is_manifold", "null argument");
        }
        ensure_context_initialized();
        SmBoolean m = FALSE;
        const SmApiStatus st = SmApiBrepIsManifoldSolid(to_brep(brep), m);
        if (st != SM_SUCCESS) {
            return record_status_error("SmApiBrepIsManifoldSolid", st);
        }
        *out_is_manifold = m ? 1 : 0;
        return SM_SHIM_SUCCESS;
    });
}

int32_t sm_brep_inspect(SmShimBrep* brep, int32_t include_face_areas, SmShimTopoSnapshot* out_snap) {
    return ffi_guard("sm_brep_inspect", [&]() -> int32_t {
        if (!brep || !out_snap) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_brep_inspect", "null argument");
        }
        std::memset(out_snap, 0, sizeof(*out_snap));
        ensure_context_initialized();

        SmBrep* b = to_brep(brep);
        SmBoolean manifold = FALSE;
        if (SmApiBrepIsManifoldSolid(b, manifold) != SM_SUCCESS) {
            manifold = FALSE;
        }
        out_snap->is_manifold_solid = manifold ? 1u : 0u;

        SmTArray<SmFace*> sm_faces;
        SmTArray<SmEdge*> sm_edges;
        SmTArray<SmVertex*> sm_vertices;
        b->GetFaces(sm_faces);
        b->GetEdges(sm_edges);
        b->GetVertices(sm_vertices);

        std::unordered_map<const SmFace*, uint32_t> face_idx;
        face_idx.reserve(sm_faces.GetSize());
        for (ULONG i = 0; i < sm_faces.GetSize(); ++i) {
            face_idx[sm_faces[i]] = static_cast<uint32_t>(i);
        }

        std::unordered_map<const SmEdge*, uint32_t> edge_idx;
        edge_idx.reserve(sm_edges.GetSize());
        for (ULONG i = 0; i < sm_edges.GetSize(); ++i) {
            edge_idx[sm_edges[i]] = static_cast<uint32_t>(i);
        }

        std::unordered_map<const SmVertex*, uint32_t> vert_idx;
        vert_idx.reserve(sm_vertices.GetSize());
        for (ULONG i = 0; i < sm_vertices.GetSize(); ++i) {
            vert_idx[sm_vertices[i]] = static_cast<uint32_t>(i);
        }

        std::vector<SmShimFaceInfo> faces_vec;
        std::vector<uint32_t> face_edge_refs;
        faces_vec.reserve(sm_faces.GetSize());

        for (ULONG i = 0; i < sm_faces.GetSize(); ++i) {
            SmFace* f = sm_faces[i];
            SmShimFaceInfo fi{};
            fi.index = static_cast<uint32_t>(i);

            int64_t tag = 0;
            if (get_aobject_tag(f, &tag)) {
                fi.has_tag = 1;
                fi.tag = tag;
            }

            // Determine solid-outward faceuse orientation.
            fi.orientation_same = 1;
            SmFaceuse* fu_up = f->GetUpwardFaceuse();
            SmFaceuse* fu_dn = fu_up ? fu_up->GetMate() : nullptr;
            if (fu_up && fu_dn) {
                const SmRegion* r_up = fu_up->GetRegion();
                const SmRegion* r_dn = fu_dn->GetRegion();
                const bool up_void = r_up ? (r_up->IsVoid() != 0) : true;
                const bool dn_void = r_dn ? (r_dn->IsVoid() != 0) : true;
                if (!up_void && dn_void) {
                    fi.orientation_same = (fu_up->GetOrientation() == SM_OT_SAME) ? 1 : 0;
                } else if (!dn_void && up_void) {
                    fi.orientation_same = (fu_dn->GetOrientation() == SM_OT_SAME) ? 1 : 0;
                }
            }

            SmSurface* surf = f->GetSurface();
            fi.surface_kind = classify_surface_kind(surf);
            if (surf) {
                SmPoint3d p_pt;
                SmVector3d p_norm;
                if (surf->IsPlanar(SM_EFF_ZERO, &p_pt, &p_norm) == TRUE) {
                    fi.is_planar = 1;
                }
                if (fi.surface_kind == SM_SURF_PLANE) {
                    const SmPlane* pl = static_cast<const SmPlane*>(surf);
                    const SmAxis2Placement& pos = pl->GetPosition();
                    copy_vec3(pos.GetOriginRef(), fi.origin);
                    copy_vec3(pos.GetXAxisRef(), fi.x_axis);
                    copy_vec3(pos.GetYAxisRef(), fi.y_axis);
                    copy_vec3(pos.GetZAxis(), fi.normal);
                } else if (fi.surface_kind == SM_SURF_CYLINDER) {
                    const SmCylinder* cyl = static_cast<const SmCylinder*>(surf);
                    SmAxis2Placement pos;
                    double r = 0.0;
                    if (cyl->GetCanonical(pos, r) == SM_SUCCESS) {
                        copy_vec3(pos.GetOriginRef(), fi.origin);
                        copy_vec3(pos.GetXAxisRef(), fi.x_axis);
                        copy_vec3(pos.GetYAxisRef(), fi.y_axis);
                        copy_vec3(pos.GetZAxis(), fi.normal);
                        fi.param0 = r;
                    }
                } else if (fi.surface_kind == SM_SURF_CONE) {
                    const SmCone* cone = static_cast<const SmCone*>(surf);
                    SmAxis2Placement pos;
                    double r = 0.0, semi = 0.0;
                    if (cone->GetCanonical(pos, r, semi) == SM_SUCCESS) {
                        copy_vec3(pos.GetOriginRef(), fi.origin);
                        copy_vec3(pos.GetXAxisRef(), fi.x_axis);
                        copy_vec3(pos.GetYAxisRef(), fi.y_axis);
                        copy_vec3(pos.GetZAxis(), fi.normal);
                        fi.param0 = r;
                        fi.param1 = semi;
                    }
                } else if (fi.surface_kind == SM_SURF_SPHERE) {
                    const SmSphere* sph = static_cast<const SmSphere*>(surf);
                    SmAxis2Placement pos;
                    double r = 0.0;
                    if (sph->GetCanonical(pos, r) == SM_SUCCESS) {
                        copy_vec3(pos.GetOriginRef(), fi.origin);
                        copy_vec3(pos.GetXAxisRef(), fi.x_axis);
                        copy_vec3(pos.GetYAxisRef(), fi.y_axis);
                        copy_vec3(pos.GetZAxis(), fi.normal);
                        fi.param0 = r;
                    }
                } else if (fi.surface_kind == SM_SURF_TORUS) {
                    const SmTorus* tor = static_cast<const SmTorus*>(surf);
                    SmAxis2Placement pos;
                    double r_maj = 0.0, r_min = 0.0;
                    if (tor->GetCanonical(pos, r_maj, r_min) == SM_SUCCESS) {
                        copy_vec3(pos.GetOriginRef(), fi.origin);
                        copy_vec3(pos.GetXAxisRef(), fi.x_axis);
                        copy_vec3(pos.GetYAxisRef(), fi.y_axis);
                        copy_vec3(pos.GetZAxis(), fi.normal);
                        fi.param0 = r_maj;
                        fi.param1 = r_min;
                    }
                } else {
                    const SmExtent2d dom = f->GetUVDomain();
                    const SmPoint2d uv_mid(0.5 * (dom.GetUMin() + dom.GetUMax()),
                                           0.5 * (dom.GetVMin() + dom.GetVMax()));
                    SmPoint3d pt;
                    SmVector3d nrm;
                    if (surf->EvaluatePoint(uv_mid, pt) == SM_SUCCESS) {
                        copy_vec3(pt, fi.origin);
                    }
                    if (surf->EvaluateNormal(uv_mid, TRUE, TRUE, nrm) == SM_SUCCESS) {
                        copy_vec3(nrm, fi.normal);
                    }
                    if (fi.is_planar) {
                        copy_vec3(p_pt, fi.origin);
                        copy_vec3(p_norm, fi.normal);
                    }
                }
            }

            if (include_face_areas) {
                double area = 0.0;
                if (SmApiFaceComputeArea(f, 1.0e-6, area) == SM_SUCCESS) {
                    fi.area = area;
                }
            }

            SmPoint3d fmin, fmax;
            if (SmApiFaceBoundingBox(f, FALSE, fmin, fmax) == SM_SUCCESS) {
                copy_vec3(fmin, fi.bbox_min);
                copy_vec3(fmax, fi.bbox_max);
            }

            SmTArray<ULONG> loop_counts;
            SmTArray<SmEdge*> loop_edges;
            SmTArray<SmOrientType> loop_orients;
            fi.edge_ref_offset = static_cast<uint32_t>(face_edge_refs.size());
            if (SmApiFaceGetBoundaryLoops(f, loop_counts, loop_edges, loop_orients) == SM_SUCCESS) {
                fi.loop_count = static_cast<uint32_t>(loop_counts.GetSize());
                for (ULONG k = 0; k < loop_edges.GetSize(); ++k) {
                    const auto it = edge_idx.find(loop_edges[k]);
                    face_edge_refs.push_back(it != edge_idx.end() ? it->second : UINT32_MAX);
                }
                fi.edge_ref_count = static_cast<uint32_t>(face_edge_refs.size()) - fi.edge_ref_offset;
            }

            faces_vec.push_back(fi);
        }

        std::vector<SmShimEdgeInfo> edges_vec;
        std::vector<uint32_t> edge_face_refs;
        edges_vec.reserve(sm_edges.GetSize());

        for (ULONG i = 0; i < sm_edges.GetSize(); ++i) {
            SmEdge* e = sm_edges[i];
            SmShimEdgeInfo ei{};
            ei.index = static_cast<uint32_t>(i);
            ei.curve_kind = classify_curve_kind(e->GetCurve());
            ei.is_closed = e->IsClosed() ? 1 : 0;
            ei.is_manifold = e->IsManifold() ? 1 : 0;
            ei.is_wire = e->IsWire() ? 1 : 0;
            ei.is_lamina = e->IsLamina() ? 1 : 0;
            ei.edgeuse_count = static_cast<uint32_t>(e->GetEdgeuseCount());

            int64_t tag = 0;
            if (get_aobject_tag(e, &tag)) {
                ei.has_tag = 1;
                ei.tag = tag;
            }

            const SmVertex* vs = e->GetStartVertex();
            const SmVertex* ve = e->GetEndVertex();
            auto it_vs = vs ? vert_idx.find(vs) : vert_idx.end();
            auto it_ve = ve ? vert_idx.find(ve) : vert_idx.end();
            ei.start_vertex = (it_vs != vert_idx.end()) ? it_vs->second : UINT32_MAX;
            ei.end_vertex = (it_ve != vert_idx.end()) ? it_ve->second : UINT32_MAX;

            const SmExtent1d ivl = e->GetInterval();
            ei.param_min = ivl.GetMin();
            ei.param_max = ivl.GetMax();

            if (const SmCurve* crv = e->GetCurve()) {
                SmPoint3d sp, ep, mp;
                if (crv->EvaluatePoint(ivl.GetMin(), sp) == SM_SUCCESS) copy_vec3(sp, ei.start_point);
                if (crv->EvaluatePoint(ivl.GetMax(), ep) == SM_SUCCESS) copy_vec3(ep, ei.end_point);
                const double t_mid = 0.5 * (ivl.GetMin() + ivl.GetMax());
                if (crv->EvaluatePoint(t_mid, mp) == SM_SUCCESS) copy_vec3(mp, ei.mid_point);
                SmVector3d tang;
                if (SmApiEdgeTangent(e, t_mid, tang) == SM_SUCCESS) copy_vec3(tang, ei.mid_tangent);
            }

            double len = 0.0;
            if (SmApiEdgeComputeLength(e, 1.0e-6, len) == SM_SUCCESS) {
                ei.length = len;
            }

            SmTArray<SmFace*> adj_faces;
            e->GetFaces(adj_faces);
            ei.adj_face_offset = static_cast<uint32_t>(edge_face_refs.size());
            for (ULONG k = 0; k < adj_faces.GetSize(); ++k) {
                const auto it = face_idx.find(adj_faces[k]);
                if (it != face_idx.end()) {
                    edge_face_refs.push_back(it->second);
                }
            }
            ei.adj_face_count = static_cast<uint32_t>(edge_face_refs.size()) - ei.adj_face_offset;

            const bool same_face_seam = (ei.adj_face_count == 1 && ei.edgeuse_count >= 4);
            ei.is_seam = (e->IsSeam() || same_face_seam) ? 1 : 0;

            edges_vec.push_back(ei);
        }

        std::vector<SmShimVertexInfo> verts_vec;
        std::vector<uint32_t> vert_edge_refs;
        verts_vec.reserve(sm_vertices.GetSize());

        for (ULONG i = 0; i < sm_vertices.GetSize(); ++i) {
            SmVertex* v = sm_vertices[i];
            SmShimVertexInfo vi{};
            vi.index = static_cast<uint32_t>(i);
            vi.is_on_pole = v->IsOnPole() ? 1 : 0;
            vi.is_on_seam = v->IsOnSeam() ? 1 : 0;

            int64_t tag = 0;
            if (get_aobject_tag(v, &tag)) {
                vi.has_tag = 1;
                vi.tag = tag;
            }
            copy_vec3(v->GetPoint(), vi.point);

            SmTArray<SmEdge*> inc_edges;
            v->GetEdges(inc_edges);
            vi.inc_edge_offset = static_cast<uint32_t>(vert_edge_refs.size());
            for (ULONG k = 0; k < inc_edges.GetSize(); ++k) {
                const auto it = edge_idx.find(inc_edges[k]);
                if (it != edge_idx.end()) {
                    vert_edge_refs.push_back(it->second);
                }
            }
            vi.inc_edge_count = static_cast<uint32_t>(vert_edge_refs.size()) - vi.inc_edge_offset;

            verts_vec.push_back(vi);
        }

        out_snap->face_count = static_cast<uint32_t>(faces_vec.size());
        out_snap->edge_count = static_cast<uint32_t>(edges_vec.size());
        out_snap->vertex_count = static_cast<uint32_t>(verts_vec.size());
        out_snap->face_edge_index_count = static_cast<uint32_t>(face_edge_refs.size());
        out_snap->edge_face_index_count = static_cast<uint32_t>(edge_face_refs.size());
        out_snap->vertex_edge_index_count = static_cast<uint32_t>(vert_edge_refs.size());

        out_snap->faces = alloc_copy_vec(faces_vec);
        out_snap->edges = alloc_copy_vec(edges_vec);
        out_snap->vertices = alloc_copy_vec(verts_vec);
        out_snap->face_edge_indices = alloc_copy_vec(face_edge_refs);
        out_snap->edge_face_indices = alloc_copy_vec(edge_face_refs);
        out_snap->vertex_edge_indices = alloc_copy_vec(vert_edge_refs);

        if ((!faces_vec.empty() && !out_snap->faces) ||
            (!edges_vec.empty() && !out_snap->edges) ||
            (!verts_vec.empty() && !out_snap->vertices) ||
            (!face_edge_refs.empty() && !out_snap->face_edge_indices) ||
            (!edge_face_refs.empty() && !out_snap->edge_face_indices) ||
            (!vert_edge_refs.empty() && !out_snap->vertex_edge_indices)) {
            sm_topo_snapshot_free(out_snap);
            return record_custom_error(SM_SHIM_ERR_OUT_OF_MEMORY, "sm_brep_inspect", "allocation failed");
        }
        return SM_SHIM_SUCCESS;
    });
}

void sm_topo_snapshot_free(SmShimTopoSnapshot* snap) {
    if (!snap) {
        return;
    }
    std::free(snap->faces);
    std::free(snap->edges);
    std::free(snap->vertices);
    std::free(snap->face_edge_indices);
    std::free(snap->edge_face_indices);
    std::free(snap->vertex_edge_indices);
    std::memset(snap, 0, sizeof(*snap));
}

int32_t sm_face_set_tag(SmShimBrep* brep, uint32_t face_idx, int64_t tag) {
    return ffi_guard("sm_face_set_tag", [&]() -> int32_t {
        if (!brep) return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_face_set_tag", "null brep");
        ensure_context_initialized();
        SmTArray<SmFace*> faces;
        to_brep(brep)->GetFaces(faces);
        if (face_idx >= faces.GetSize()) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_face_set_tag", "face index out of range");
        }
        const int32_t st = set_aobject_tag(faces[face_idx], tag);
        return st == SM_SHIM_SUCCESS ? SM_SHIM_SUCCESS : record_status_error("sm_face_set_tag", st);
    });
}

int32_t sm_face_get_tag(const SmShimBrep* brep, uint32_t face_idx, int32_t* out_has_tag, int64_t* out_tag) {
    return ffi_guard("sm_face_get_tag", [&]() -> int32_t {
        if (!brep || !out_has_tag || !out_tag) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_face_get_tag", "null argument");
        }
        *out_has_tag = 0;
        *out_tag = 0;
        SmTArray<SmFace*> faces;
        to_brep(brep)->GetFaces(faces);
        if (face_idx >= faces.GetSize()) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_face_get_tag", "face index out of range");
        }
        int64_t val = 0;
        if (get_aobject_tag(faces[face_idx], &val)) {
            *out_has_tag = 1;
            *out_tag = val;
        }
        return SM_SHIM_SUCCESS;
    });
}

int32_t sm_edge_set_tag(SmShimBrep* brep, uint32_t edge_idx, int64_t tag) {
    return ffi_guard("sm_edge_set_tag", [&]() -> int32_t {
        if (!brep) return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_edge_set_tag", "null brep");
        ensure_context_initialized();
        SmTArray<SmEdge*> edges;
        to_brep(brep)->GetEdges(edges);
        if (edge_idx >= edges.GetSize()) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_edge_set_tag", "edge index out of range");
        }
        const int32_t st = set_aobject_tag(edges[edge_idx], tag);
        return st == SM_SHIM_SUCCESS ? SM_SHIM_SUCCESS : record_status_error("sm_edge_set_tag", st);
    });
}

int32_t sm_edge_get_tag(const SmShimBrep* brep, uint32_t edge_idx, int32_t* out_has_tag, int64_t* out_tag) {
    return ffi_guard("sm_edge_get_tag", [&]() -> int32_t {
        if (!brep || !out_has_tag || !out_tag) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_edge_get_tag", "null argument");
        }
        *out_has_tag = 0;
        *out_tag = 0;
        SmTArray<SmEdge*> edges;
        to_brep(brep)->GetEdges(edges);
        if (edge_idx >= edges.GetSize()) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_edge_get_tag", "edge index out of range");
        }
        int64_t val = 0;
        if (get_aobject_tag(edges[edge_idx], &val)) {
            *out_has_tag = 1;
            *out_tag = val;
        }
        return SM_SHIM_SUCCESS;
    });
}

int32_t sm_vertex_set_tag(SmShimBrep* brep, uint32_t vertex_idx, int64_t tag) {
    return ffi_guard("sm_vertex_set_tag", [&]() -> int32_t {
        if (!brep) return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_vertex_set_tag", "null brep");
        ensure_context_initialized();
        SmTArray<SmVertex*> verts;
        to_brep(brep)->GetVertices(verts);
        if (vertex_idx >= verts.GetSize()) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_vertex_set_tag", "vertex index out of range");
        }
        const int32_t st = set_aobject_tag(verts[vertex_idx], tag);
        return st == SM_SHIM_SUCCESS ? SM_SHIM_SUCCESS : record_status_error("sm_vertex_set_tag", st);
    });
}

int32_t sm_vertex_get_tag(const SmShimBrep* brep, uint32_t vertex_idx, int32_t* out_has_tag, int64_t* out_tag) {
    return ffi_guard("sm_vertex_get_tag", [&]() -> int32_t {
        if (!brep || !out_has_tag || !out_tag) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_vertex_get_tag", "null argument");
        }
        *out_has_tag = 0;
        *out_tag = 0;
        SmTArray<SmVertex*> verts;
        to_brep(brep)->GetVertices(verts);
        if (vertex_idx >= verts.GetSize()) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_vertex_get_tag", "vertex index out of range");
        }
        int64_t val = 0;
        if (get_aobject_tag(verts[vertex_idx], &val)) {
            *out_has_tag = 1;
            *out_tag = val;
        }
        return SM_SHIM_SUCCESS;
    });
}

int32_t sm_brep_tessellate(
    SmShimBrep* brep,
    const SmShimTessParams* params,
    SmShimTriMesh* out_mesh
) {
    return ffi_guard("sm_brep_tessellate", [&]() -> int32_t {
        if (!brep || !out_mesh) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_brep_tessellate", "null argument");
        }
        std::memset(out_mesh, 0, sizeof(*out_mesh));
        ensure_context_initialized();

        SmBrep* b = to_brep(brep);
        SmTArray<SmFace*> brep_faces;
        b->GetFaces(brep_faces);
        std::unordered_map<const SmFace*, uint32_t> face_map;
        face_map.reserve(brep_faces.GetSize());
        for (ULONG i = 0; i < brep_faces.GetSize(); ++i) {
            face_map[brep_faces[i]] = static_cast<uint32_t>(i);
        }

        SmTessellationParams tess_params;
        if (params) {
            tess_params.dChordHeightTol = params->chord_height_tol;
            tess_params.dCurveAngleTolDeg = params->curve_angle_tol_deg;
            tess_params.dSurfaceAngleTolDeg = params->surface_angle_tol_deg;
            tess_params.dMaxEdgeLength = params->max_edge_length;
            tess_params.dMaxAspectRatio = params->max_aspect_ratio;
        }

        SmPolyBrep* raw_poly = nullptr;
        const SmApiStatus st = SmApiTessellate(b, raw_poly, tess_params, FALSE, nullptr, nullptr);
        std::unique_ptr<SmPolyBrep> poly(raw_poly);
        if (st != SM_SUCCESS || !poly) {
            return record_status_error("SmApiTessellate", st != SM_SUCCESS ? st : SM_ERR);
        }

        SmTArray<SmPolyVertex*> poly_verts;
        SmTArray<SmPolyFace*> poly_faces;
        poly->GetPolyVertices(poly_verts);
        poly->GetPolyFaces(poly_faces);

        std::unordered_map<const SmPolyVertex*, uint32_t> pv_idx;
        pv_idx.reserve(poly_verts.GetSize());
        for (ULONG i = 0; i < poly_verts.GetSize(); ++i) {
            pv_idx[poly_verts[i]] = static_cast<uint32_t>(i);
        }

        std::vector<double> positions;
        std::vector<double> normals;
        std::vector<uint32_t> indices;
        std::vector<uint32_t> face_ids;
        std::unordered_map<uint64_t, uint32_t> dedup_vert;

        positions.reserve(poly_verts.GetSize() * 3);
        normals.reserve(poly_verts.GetSize() * 3);
        indices.reserve(poly_faces.GetSize() * 3);
        face_ids.reserve(poly_faces.GetSize());
        dedup_vert.reserve(poly_verts.GetSize());

        for (ULONG i = 0; i < poly_faces.GetSize(); ++i) {
            SmPolyFace* pf = poly_faces[i];
            SmPolyLoop* loop = pf->GetOuterPolyLoop();
            if (!loop) {
                continue;
            }
            SmTArray<SmPolyEdge*> p_edges;
            loop->GetPolyEdges(p_edges);
            const ULONG n_edges = p_edges.GetSize();
            if (n_edges < 3) {
                continue;
            }

            SmFace* orig_face = pf->GetOriginalFace();
            uint32_t face_id = UINT32_MAX;
            if (orig_face) {
                const auto fit = face_map.find(orig_face);
                if (fit != face_map.end()) {
                    face_id = fit->second;
                }
            }
            const SmVector3d face_fallback = unit_normal_or(pf->GetNormal(TRUE, FALSE), SmVector3d(0.0, 0.0, 1.0));

            std::vector<uint32_t> poly_indices;
            poly_indices.reserve(n_edges);
            bool valid_face = true;

            for (ULONG j = 0; j < n_edges; ++j) {
                SmPolyVertex* pv = p_edges[j]->GetStartPolyVertex();
                const auto vit = pv_idx.find(pv);
                if (!pv || vit == pv_idx.end()) {
                    valid_face = false;
                    break;
                }
                const uint64_t key = (static_cast<uint64_t>(vit->second) << 32) | static_cast<uint64_t>(face_id);
                const auto dit = dedup_vert.find(key);
                if (dit != dedup_vert.end()) {
                    poly_indices.push_back(dit->second);
                } else {
                    const uint32_t out_v = static_cast<uint32_t>(positions.size() / 3);
                    const SmPoint3d pt = pv->GetPoint();
                    const SmVector3d nrm = poly_vertex_normal(pv, orig_face, face_fallback);
                    positions.push_back(pt.x);
                    positions.push_back(pt.y);
                    positions.push_back(pt.z);
                    normals.push_back(nrm.x);
                    normals.push_back(nrm.y);
                    normals.push_back(nrm.z);
                    dedup_vert.emplace(key, out_v);
                    poly_indices.push_back(out_v);
                }
            }
            if (!valid_face) {
                continue;
            }
            for (size_t k = 1; k + 1 < poly_indices.size(); ++k) {
                indices.push_back(poly_indices[0]);
                indices.push_back(poly_indices[k]);
                indices.push_back(poly_indices[k + 1]);
                face_ids.push_back(face_id);
            }
        }

        out_mesh->vertex_count = static_cast<uint32_t>(positions.size() / 3);
        out_mesh->triangle_count = static_cast<uint32_t>(face_ids.size());
        out_mesh->positions = alloc_copy_vec(positions);
        out_mesh->normals = alloc_copy_vec(normals);
        out_mesh->indices = alloc_copy_vec(indices);
        out_mesh->face_ids = alloc_copy_vec(face_ids);

        if ((!positions.empty() && !out_mesh->positions) ||
            (!normals.empty() && !out_mesh->normals) ||
            (!indices.empty() && !out_mesh->indices) ||
            (!face_ids.empty() && !out_mesh->face_ids)) {
            sm_tri_mesh_free(out_mesh);
            return record_custom_error(SM_SHIM_ERR_OUT_OF_MEMORY, "sm_brep_tessellate", "allocation failed");
        }
        return SM_SHIM_SUCCESS;
    });
}

void sm_tri_mesh_free(SmShimTriMesh* mesh) {
    if (!mesh) {
        return;
    }
    std::free(mesh->positions);
    std::free(mesh->normals);
    std::free(mesh->indices);
    std::free(mesh->face_ids);
    std::memset(mesh, 0, sizeof(*mesh));
}

int32_t sm_brep_save_smb(const SmShimBrep* brep, const char* path, int32_t ascii) {
    return ffi_guard("sm_brep_save_smb", [&]() -> int32_t {
        if (!brep || !path || !*path) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_brep_save_smb", "null argument or empty path");
        }
        ensure_context_initialized();
        const std::basic_string<TCHAR> tpath = smos_ToTChar(path);
        SmTArray<SmCurve*> curves;
        SmTArray<SmSurface*> surfaces;
        SmTArray<long> tree_nodes;
        SmTArray<SmBrep*> breps;
        breps.Add(const_cast<SmBrep*>(to_brep(brep)));
        const SmStatus st = SmBrepData::WritePartToFile(
            tpath.c_str(),
            curves,
            surfaces,
            tree_nodes,
            breps,
            ascii ? SM_ASCII : SM_BINARY,
            TRUE,
            FALSE);
        return st == SM_SUCCESS ? SM_SHIM_SUCCESS : record_status_error("SmBrepData::WritePartToFile", st);
    });
}

int32_t sm_brep_load_smb(const char* path, int32_t ascii, int32_t rebuild_uv_trims, SmShimBrep** out_brep) {
    return ffi_guard("sm_brep_load_smb", [&]() -> int32_t {
        if (!path || !*path || !out_brep) {
            return record_custom_error(SM_SHIM_ERR_INVALID_INPUT, "sm_brep_load_smb", "null argument or empty path");
        }
        *out_brep = nullptr;
        ensure_context_initialized();
        const std::basic_string<TCHAR> tpath = smos_ToTChar(path);

        SmTArray<SmCurve*> curves;
        SmTArray<SmSurface*> surfaces;
        SmTArray<long> tree_nodes;
        SmTArray<SmBrep*> breps;
        const SmApiStatus part_st = SmApiReadPartFromFile(
            tpath.c_str(), ascii ? TRUE : FALSE, curves, surfaces, tree_nodes, breps);
        for (ULONG i = 0; i < curves.GetSize(); ++i) delete curves[i];
        for (ULONG i = 0; i < surfaces.GetSize(); ++i) delete surfaces[i];
        if (part_st == SM_SUCCESS && breps.GetSize() >= 1 && breps[0] != nullptr) {
            SmBrep* primary = breps[0];
            for (ULONG i = 1; i < breps.GetSize(); ++i) delete breps[i];
            if (rebuild_uv_trims) {
                const SmStatus uv_st = primary->RebuildUVTrimCurves();
                if (uv_st != SM_SUCCESS) {
                    delete primary;
                    return record_status_error("SmBrep::RebuildUVTrimCurves", uv_st);
                }
            }
            *out_brep = from_brep(primary);
            return SM_SHIM_SUCCESS;
        }
        for (ULONG i = 0; i < breps.GetSize(); ++i) delete breps[i];

        // Fallback for bare SmApiWriteBrepToFile .smb files without Part wrapper.
        clear_error_state();
        SmBrep* brep = nullptr;
        const SmApiStatus st = SmApiReadBrepFromFile(
            tpath.c_str(), ascii ? TRUE : FALSE, rebuild_uv_trims ? TRUE : FALSE, brep);
        if (st != SM_SUCCESS || !brep) {
            delete brep;
            return record_status_error("SmApiReadBrepFromFile", st != SM_SUCCESS ? st : SM_ERR);
        }
        *out_brep = from_brep(brep);
        return SM_SHIM_SUCCESS;
    });
}

} // extern "C"
