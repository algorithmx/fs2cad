// SPDX-License-Identifier: MIT
// Internal helpers shared by smlib_shim.cpp and csrc/shim_*.cpp modules.

#ifndef FS2CAD_SHIM_INTERNAL_HPP
#define FS2CAD_SHIM_INTERNAL_HPP

#include "smlib_shim.h"

#include <SmBrep.h>
#include <SmMessages.h>
#include <SmVector3d.h>

#include <cmath>
#include <cstdint>
#include <exception>
#include <string>
#include <utility>

namespace fs2cad::shim {

void clear_error_state();
int32_t record_status_error(const char* op, SmStatus status);
int32_t record_custom_error(int32_t code, const char* op, const std::string& detail);
void ensure_context_initialized();
int32_t set_aobject_tag(SmAObject* obj, int64_t tag);
bool get_aobject_tag(const SmAObject* obj, int64_t* out_tag);

template <typename Fn>
int32_t ffi_guard(const char* op, Fn&& fn) {
    clear_error_state();
    try {
        return std::forward<Fn>(fn)();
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

inline bool finite3(const double v[3]) {
    return v != nullptr && std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}

inline void copy_vec3(const SmVector3d& v, double out[3]) {
    out[0] = v.x;
    out[1] = v.y;
    out[2] = v.z;
}

} // namespace fs2cad::shim

#endif // FS2CAD_SHIM_INTERNAL_HPP
