#!/usr/bin/env bash
# Build the out-of-process `smlib2step` helper (ADR-003): SmBrep -> TopoDS ->
# STEP AP242. Links the prebuilt libSMLib.a/libSM_API.a (see scripts/build_smlib.sh)
# against the system OCCT runtime with the -dev headers from a private prefix.
#
# Requirements (all root-free):
#   - $SMLIB_PREBUILT_DIR (default $CARGO_TARGET_DIR/smlib-cache): libSMLib.a, libSM_API.a
#   - $OCCT_ROOT (default $CARGO_TARGET_DIR/occt-dev): OCCT -dev headers +
#     libTK*.so symlinks, produced by:
#       mkdir -p "$OCCT_ROOT" && cd "$OCCT_ROOT"
#       apt download libocct-foundation-dev libocct-modeling-data-dev \
#           libocct-modeling-algorithms-dev libocct-data-exchange-dev libocct-ocaf-dev
#       for f in *.deb; do dpkg -x "$f" .; done
#       for so in /usr/lib/x86_64-linux-gnu/libTK*.so.7; do
#           b=$(basename "$so" .7); ln -sf "$so" usr/lib/x86_64-linux-gnu/"$b".7
#           ln -sf "$so" usr/lib/x86_64-linux-gnu/"$b"
#       done
#       # Ubuntu 24.04's libocct-foundation-dev omits one header (LP #2059404);
#       # the 7.6.3-era file is fetched from upstream:
#       curl -fsSL -o usr/include/opencascade/NCollection_AliasedArray.hxx \
#           https://raw.githubusercontent.com/Open-Cascade-SAS/OCCT/V7_6_3/src/NCollection/NCollection_AliasedArray.hxx
#
# Link set (trimmed 2026-12-08, WORKLOG #011 addendum): the plain STEPControl
# writer/reader, the healing stack, and the modeling core — no XCAF/OCAF, no
# primitives, booleans, fillets, or meshing toolkits. The linker's --as-needed
# prunes anything a given OCCT version does not actually need.
#
# The tool itself is a build artifact: it lands in $CARGO_TARGET_DIR/smlib2step/
# and is never compiled by cargo (LGPL isolation stays out-of-process).
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TARGET_DIR="${CARGO_TARGET_DIR:-/opt/cargo/target-fs2cad}"
OUT="$TARGET_DIR/smlib2step"
SMLIB_PREBUILT="${SMLIB_PREBUILT_DIR:-$TARGET_DIR/smlib-cache}"
OCCT_ROOT="${OCCT_ROOT:-$TARGET_DIR/occt-dev}"
OCCT_INC="$OCCT_ROOT/usr/include/opencascade"
OCCT_LIB="$OCCT_ROOT/usr/lib/x86_64-linux-gnu"
# SMLIB_SRC may name the usd-brep checkout (as the Rust build.rs takes it) or
# its source/ directory; default is the sibling checkout of this repo.
SMLIB_SRC="${SMLIB_SRC:-$ROOT/../usd-brep}"
if [ -d "$SMLIB_SRC/source/SMLib/inc" ]; then
    SMLIB_SRC="$SMLIB_SRC/source"
fi

if [ ! -f "$SMLIB_PREBUILT/libSMLib.a" ] || [ ! -f "$SMLIB_PREBUILT/libSM_API.a" ]; then
    echo "error: prebuilt SMLib libraries not found in $SMLIB_PREBUILT" >&2
    echo "       run scripts/build_smlib.sh first (AGENTS.md §6)." >&2
    exit 1
fi
if [ ! -d "$OCCT_INC" ]; then
    echo "error: OCCT -dev headers not found at $OCCT_INC" >&2
    echo "       see the provisioning recipe in this script's header comment." >&2
    exit 1
fi
if [ ! -f "$OCCT_INC/NCollection_AliasedArray.hxx" ]; then
    echo "error: $OCCT_INC/NCollection_AliasedArray.hxx is missing" >&2
    echo "       (Ubuntu 24.04 packaging gap, LP #2059404). Fetch it with:" >&2
    echo "         curl -fsSL -o '$OCCT_INC/NCollection_AliasedArray.hxx' \\" >&2
    echo "           https://raw.githubusercontent.com/Open-Cascade-SAS/OCCT/V7_6_3/src/NCollection/NCollection_AliasedArray.hxx" >&2
    exit 1
fi

mkdir -p "$OUT"
CXX="${CXX:-g++}"
COMMON_FLAGS=(
    -std=c++17 -O2 -ffp-contract=off
    -D_GLIBCXX_USE_CXX11_ABI=1 -DSM_API_EXPORTS
    -DNDEBUG -DNOMINMAX -DSM_NO_DEBUG_CODE -DSM_NO_GFX_OUTPUT_CODE
)

# Relocatable artifact: the OCCT runtime set is vendored next to the binary
# and found via $ORIGIN, so the tool no longer depends on the distro's library
# layout (only on libc/libm/libstdc++). This also seals the exact .so set the
# contract uses.
"$CXX" "${COMMON_FLAGS[@]}" -Wall -Wextra \
    -Wl,-rpath,'$ORIGIN/lib' \
    -I"$ROOT/tools/smlib2step" \
    -isystem "$SMLIB_SRC/SMLib/inc" \
    -isystem "$SMLIB_SRC/SM_API/inc" \
    -isystem "$OCCT_INC" \
    "$ROOT/tools/smlib2step/main.cpp" \
    "$ROOT/tools/smlib2step/convert.cpp" \
    -o "$OUT/smlib2step" \
    "$SMLIB_PREBUILT/libSM_API.a" \
    "$SMLIB_PREBUILT/libSMLib.a" \
    -L"$OCCT_LIB" \
    -lTKSTEP -lTKSTEP209 -lTKSTEPAttr -lTKSTEPBase -lTKXSBase \
    -lTKShHealing -lTKTopAlgo -lTKBRep -lTKG3d -lTKG2d \
    -lTKGeomAlgo -lTKGeomBase -lTKMath -lTKernel \
    -lpthread -ldl

# Vendor the OCCT runtime set the binary actually needs (the linker's
# --as-needed set is definitive) so the artifact is self-contained.
mkdir -p "$OUT/lib"
readelf -d "$OUT/smlib2step" | grep NEEDED | grep -oE 'libTK[^]]*' | sed 's/\.so.*/.so.7/' \
    | while read -r so; do
        src="/usr/lib/x86_64-linux-gnu/$so"
        if [ ! -f "$src" ]; then
            echo "error: OCCT runtime library $so not found in /usr/lib/x86_64-linux-gnu" >&2
            echo "       install the libocct-* runtime packages (or copy the .so.7 set)." >&2
            exit 1
        fi
        cp -L "$src" "$OUT/lib/"
    done
echo "smlib2step built: $OUT/smlib2step (self-contained with $OUT/lib)"
