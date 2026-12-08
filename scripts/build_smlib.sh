#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
WORKSPACE_ROOT="$(cd "${REPO_ROOT}/.." && pwd)"

if [[ -n "${SMLIB_SRC:-}" ]]; then
  SRC_ROOT="$(cd "${SMLIB_SRC}" && pwd)"
elif [[ -d "${WORKSPACE_ROOT}/usd-brep/source/SMLib" ]]; then
  SRC_ROOT="${WORKSPACE_ROOT}/usd-brep"
elif [[ -d "${REPO_ROOT}/third_party/usd-brep/source/SMLib" ]]; then
  SRC_ROOT="${REPO_ROOT}/third_party/usd-brep"
else
  echo "ERROR: Could not locate usd-brep; set SMLIB_SRC=/path/to/usd-brep" >&2
  exit 1
fi

DEFAULT_TARGET="${CARGO_TARGET_DIR:-${REPO_ROOT}/target}"
OUT_DIR="${1:-${SMLIB_PREBUILT_DIR:-${DEFAULT_TARGET}/smlib-cache}}"
mkdir -p "${OUT_DIR}/obj/SMLib" "${OUT_DIR}/obj/SM_API"

CXX_BIN="${CXX:-g++}"
AR_BIN="${AR:-ar}"
JOBS="${SMLIB_JOBS:-$(nproc 2>/dev/null || echo 8)}"

COMMON_FLAGS=(
  -std=c++17
  -O2
  -fPIC
  -ffp-contract=off
  -D_GLIBCXX_USE_CXX11_ABI=1
  -DSM_API_EXPORTS
  -DNDEBUG
  -DNOMINMAX
  -DSM_NO_DEBUG_CODE
  -DSM_NO_GFX_OUTPUT_CODE
  -Wno-write-strings
  -Wno-template-id-cdtor
  -Wno-maybe-uninitialized
  -Wno-unused-parameter
  -Wno-deprecated-declarations
)

STAMP_FILE="${OUT_DIR}/.build_flags"
FLAGS_SIG="${CXX_BIN}|${COMMON_FLAGS[*]}|${SRC_ROOT}"
if [[ ! -f "${STAMP_FILE}" ]] || [[ "$(cat "${STAMP_FILE}")" != "${FLAGS_SIG}" ]]; then
  rm -rf "${OUT_DIR}/obj/SMLib"/*.o "${OUT_DIR}/obj/SM_API"/*.o \
         "${OUT_DIR}/libSMLib.a" "${OUT_DIR}/libSM_API.a"
  printf '%s' "${FLAGS_SIG}" > "${STAMP_FILE}"
fi

compile_component() {
  local name="$1"
  local src_dir="$2"
  shift 2
  local -a inc_flags=("$@")
  local obj_dir="${OUT_DIR}/obj/${name}"
  local archive="${OUT_DIR}/lib${name}.a"
  local mkfile="${OUT_DIR}/${name}.mk"

  local flags_str="${COMMON_FLAGS[*]} ${inc_flags[*]}"
  {
    printf 'CXX := %s\n' "${CXX_BIN}"
    printf 'AR := %s\n' "${AR_BIN}"
    printf 'CXXFLAGS := %s\n' "${flags_str}"
    printf 'OBJS :='
    for cpp in "${src_dir}"/*.cpp; do
      local base
      base="$(basename "${cpp}" .cpp)"
      printf ' %s/%s.o' "${obj_dir}" "${base}"
    done
    printf '\n\nall: %s\n\n' "${archive}"
    printf '%s: $(OBJS)\n\trm -f $@\n\t$(AR) rcs $@ $^\n\n' "${archive}"
    for cpp in "${src_dir}"/*.cpp; do
      local base
      base="$(basename "${cpp}" .cpp)"
      printf '%s/%s.o: %s\n\t$(CXX) $(CXXFLAGS) -c $< -o $@\n' "${obj_dir}" "${base}" "${cpp}"
    done
  } > "${mkfile}"

  echo "[build_smlib] Building ${name} (${JOBS} jobs)..."
  make -s -j"${JOBS}" -f "${mkfile}"
}

compile_component \
  "SMLib" \
  "${SRC_ROOT}/source/SMLib/src" \
  "-I${SRC_ROOT}/source/SMLib/inc"

compile_component \
  "SM_API" \
  "${SRC_ROOT}/source/SM_API/src" \
  "-I${SRC_ROOT}/source/SM_API/inc" \
  "-I${SRC_ROOT}/source/SMLib/inc"

echo "[build_smlib] Ready:"
echo "  ${OUT_DIR}/libSMLib.a"
echo "  ${OUT_DIR}/libSM_API.a"
echo "  export SMLIB_PREBUILT_DIR=\"${OUT_DIR}\""
