#!/usr/bin/env bash
# build_gtsam_ios.sh
#
# Builds Boost (subset) and GTSAM as static libraries for iOS arm64 devices.
# Run once from the repo root before opening Xcode:
#
#   chmod +x build_gtsam_ios.sh && ./build_gtsam_ios.sh
#
# Outputs (linked by project.yml):
#   Frameworks/gtsam/include/   -- GTSAM headers
#   Frameworks/gtsam/lib/       -- libgtsam.a, libgtsam_unstable.a (not built)
#   Frameworks/boost/include/   -- Boost headers (needed when #including GTSAM)
#   Frameworks/boost/lib/       -- libboost_*.a
#
# Prerequisites:
#   brew install cmake          (>= 3.21 for built-in iOS support)
#   Xcode command-line tools    (xcode-select --install)

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="$SCRIPT_DIR/.gtsam-build"
GTSAM_OUT="$SCRIPT_DIR/Frameworks/gtsam"
BOOST_OUT="$SCRIPT_DIR/Frameworks/boost"

BOOST_VERSION="1.85.0"
BOOST_UNDERSCORED="${BOOST_VERSION//./_}"   # 1_85_0
GTSAM_TAG="4.2.0"

MIN_IOS="17.0"
ARCH="arm64"

SDK_PATH="$(xcrun --sdk iphoneos --show-sdk-path)"
IOS_CLANG="$(xcrun --sdk iphoneos --find clang)"
IOS_CLANGXX="$(xcrun --sdk iphoneos --find clang++)"
IOS_AR="$(xcrun --sdk iphoneos --find ar)"

IOS_CFLAGS="-arch $ARCH -miphoneos-version-min=$MIN_IOS -isysroot $SDK_PATH"
IOS_CXXFLAGS="$IOS_CFLAGS -std=c++17 -stdlib=libc++"
IOS_LDFLAGS="-arch $ARCH -isysroot $SDK_PATH"

NPROC=$(sysctl -n hw.logicalcpu)

echo "=== iphone-calib: GTSAM iOS build ==="
echo "    SDK      : $SDK_PATH"
echo "    Arch     : $ARCH"
echo "    Boost    : $BOOST_VERSION"
echo "    GTSAM    : $GTSAM_TAG"
echo ""

# ---------------------------------------------------------------------------
# Guards: skip stages that are already complete
# ---------------------------------------------------------------------------
BOOST_DONE=false
GTSAM_DONE=false
[ -f "$BOOST_OUT/lib/libboost_serialization.a" ] && BOOST_DONE=true
[ -f "$GTSAM_OUT/lib/libgtsam.a" ]               && GTSAM_DONE=true

if $BOOST_DONE && $GTSAM_DONE; then
    echo "Already built — remove Frameworks/gtsam and Frameworks/boost to rebuild."
    exit 0
fi

mkdir -p "$BUILD_DIR"

BOOST_SRC="$BUILD_DIR/boost_${BOOST_UNDERSCORED}"
BOOST_TGZ="$BUILD_DIR/boost_${BOOST_UNDERSCORED}.tar.gz"

# ---------------------------------------------------------------------------
# 1. Boost
#    GTSAM needs: serialization, system, filesystem, thread, date_time, regex
# ---------------------------------------------------------------------------
if ! $BOOST_DONE; then

if [ ! -d "$BOOST_SRC" ]; then
    echo ">>> Downloading Boost $BOOST_VERSION …"
    BOOST_URL="https://archives.boost.io/release/${BOOST_VERSION}/source/boost_${BOOST_UNDERSCORED}.tar.gz"
    curl -L --fail --progress-bar "$BOOST_URL" -o "$BOOST_TGZ"
    echo ">>> Extracting Boost …"
    tar -xzf "$BOOST_TGZ" -C "$BUILD_DIR"
fi

pushd "$BOOST_SRC" > /dev/null

echo ">>> Bootstrapping Boost …"
./bootstrap.sh --with-libraries=serialization,system,filesystem,thread,date_time,regex,timer,chrono \
               --with-toolset=clang 2>&1 | tail -5

# Write an iOS user-config so b2 uses the iOS SDK clang.
cat > user-config.jam <<JAM
using clang : ios
    : $IOS_CLANGXX
    : <cflags>"$IOS_CFLAGS"
      <cxxflags>"$IOS_CXXFLAGS"
      <linkflags>"$IOS_LDFLAGS"
      <archiver>"$IOS_AR"
      <ranlib>"$(xcrun --sdk iphoneos --find ranlib)"
    ;
JAM

echo ">>> Building Boost for iOS arm64 (this takes a few minutes) …"
./b2 \
    --user-config=user-config.jam \
    toolset=clang-ios \
    target-os=iphone \
    architecture=arm \
    address-model=64 \
    link=static \
    runtime-link=static \
    threading=multi \
    variant=release \
    --prefix="$BOOST_OUT" \
    --build-dir="$BUILD_DIR/boost-build" \
    -j"$NPROC" \
    install 2>&1 | grep -E "^(Building|Skipping|\.\.\.|ERROR|error:)" || true

popd > /dev/null
echo ">>> Boost done: $BOOST_OUT"

fi  # end BOOST_DONE guard

# ---------------------------------------------------------------------------
# 2. GTSAM
# ---------------------------------------------------------------------------
GTSAM_SRC="$BUILD_DIR/gtsam"
if [ ! -d "$GTSAM_SRC" ]; then
    echo ">>> Cloning GTSAM $GTSAM_TAG …"
    git clone --depth 1 --branch "$GTSAM_TAG" \
        https://github.com/borglab/gtsam.git "$GTSAM_SRC"
fi

GTSAM_BUILD="$BUILD_DIR/gtsam-cmake-build"
mkdir -p "$GTSAM_BUILD"

# ---------------------------------------------------------------------------
# Patch GTSAM source for iOS compatibility (run once; idempotent)
# ---------------------------------------------------------------------------
echo ">>> Patching GTSAM for iOS …"

# 1. DecisionTree-inl.h calls system() to invoke graphviz — unavailable on iOS.
python3 - <<PYPATCH
import re
fname = "$GTSAM_SRC/gtsam/discrete/DecisionTree-inl.h"
with open(fname) as f:
    src = f.read()
patched = re.sub(
    r'int result =\s*\n\s*system\(\("dot -Tpdf.*?\.c_str\(\)\);\s*\n\s*if \(result == -1\)\s*\n\s*throw[^;]+;',
    '// iOS: system() unavailable \xe2\x80\x94 graphviz PDF export disabled\n    (void)0;',
    src, flags=re.DOTALL
)
if patched == src:
    print("  DecisionTree-inl.h: already patched or pattern not found")
else:
    with open(fname, 'w') as f:
        f.write(patched)
    print("  DecisionTree-inl.h: patched")
PYPATCH

echo ">>> Configuring GTSAM …"

# GTSAM 4.2.0 uses old FindBoost-style variables (Boost_SERIALIZATION_LIBRARY etc.)
# which CMake 4.x no longer sets.  Write a shim FindBoost.cmake that provides
# those variables from our known static build so GTSAM's HandleBoost.cmake is satisfied.
SHIM_DIR="$BUILD_DIR/cmake-shims"
mkdir -p "$SHIM_DIR"
BOOST_INC="$BOOST_OUT/include"
BOOST_LIB="$BOOST_OUT/lib"

cat > "$SHIM_DIR/FindBoost.cmake" <<SHIM
# Auto-generated by build_gtsam_ios.sh — provides old FindBoost variables.
set(Boost_FOUND TRUE)
set(Boost_VERSION_STRING "1.85.0")
set(Boost_MAJOR_VERSION 1)
set(Boost_MINOR_VERSION 85)
set(Boost_SUBMINOR_VERSION 0)
set(Boost_INCLUDE_DIR "$BOOST_INC")
set(Boost_INCLUDE_DIRS "$BOOST_INC")
set(Boost_LIBRARY_DIRS "$BOOST_LIB")

foreach(_comp serialization system filesystem thread date_time regex atomic timer chrono)
  string(TOUPPER "\${_comp}" _COMP)
  set(Boost_\${_COMP}_FOUND TRUE)
  set(Boost_\${_COMP}_LIBRARY "$BOOST_LIB/libboost_\${_comp}.a")
  set(Boost_\${_COMP}_LIBRARY_RELEASE "$BOOST_LIB/libboost_\${_comp}.a")
  set(Boost_\${_COMP}_LIBRARY_DEBUG "$BOOST_LIB/libboost_\${_comp}.a")
  if(NOT TARGET Boost::\${_comp})
    add_library(Boost::\${_comp} STATIC IMPORTED GLOBAL)
    set_target_properties(Boost::\${_comp} PROPERTIES
      IMPORTED_LOCATION "$BOOST_LIB/libboost_\${_comp}.a"
      INTERFACE_INCLUDE_DIRECTORIES "$BOOST_INC"
    )
  endif()
endforeach()

# program_options only used by disabled tools/unstable targets.
foreach(_comp program_options)
  string(TOUPPER "\${_comp}" _COMP)
  set(Boost_\${_COMP}_FOUND FALSE)
  set(Boost_\${_COMP}_LIBRARY "")
endforeach()

foreach(_alias boost headers)
  if(NOT TARGET Boost::\${_alias})
    add_library(Boost::\${_alias} INTERFACE IMPORTED GLOBAL)
    set_target_properties(Boost::\${_alias} PROPERTIES
      INTERFACE_INCLUDE_DIRECTORIES "$BOOST_INC"
    )
  endif()
endforeach()
SHIM

cmake -S "$GTSAM_SRC" -B "$GTSAM_BUILD" \
    -DCMAKE_POLICY_VERSION_MINIMUM=3.5 \
    -DCMAKE_MODULE_PATH="$SHIM_DIR" \
    -DCMAKE_SYSTEM_NAME=iOS \
    -DCMAKE_OSX_SYSROOT="$SDK_PATH" \
    -DCMAKE_OSX_ARCHITECTURES="$ARCH" \
    -DCMAKE_OSX_DEPLOYMENT_TARGET="$MIN_IOS" \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="$GTSAM_OUT" \
    -DCMAKE_C_COMPILER="$IOS_CLANG" \
    -DCMAKE_CXX_COMPILER="$IOS_CLANGXX" \
    -DCMAKE_CXX_FLAGS="-std=c++17 -stdlib=libc++" \
    -DGTSAM_BUILD_TESTS=OFF \
    -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF \
    -DGTSAM_BUILD_DOCS=OFF \
    -DGTSAM_BUILD_UNSTABLE=OFF \
    -DGTSAM_WITH_TBB=OFF \
    -DGTSAM_SUPPORT_NESTED_DISSECTION=OFF \
    -DBUILD_SHARED_LIBS=OFF \
    -DGTSAM_BUILD_STATIC_LIBRARY=ON \
    -DGTSAM_USE_SYSTEM_EIGEN=OFF \
    -DGTSAM_POSE3_EXPMAP=ON \
    -DGTSAM_ROT3_EXPMAP=ON \
    2>&1 | tail -20

echo ">>> Building GTSAM (this takes 5–15 minutes) …"
cmake --build "$GTSAM_BUILD" --config Release -j"$NPROC"

echo ">>> Installing GTSAM …"
cmake --install "$GTSAM_BUILD"

echo ""
echo "=== Build complete ==="
echo "    $GTSAM_OUT"
echo "    $BOOST_OUT"
echo ""
echo "Run 'xcodegen generate' to refresh the Xcode project, then build."
