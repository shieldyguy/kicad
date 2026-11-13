#!/bin/bash
# build.sh: the macOS arm64 build of this tree, the whole app (kicad, pcbnew, eeschema, the other
# editors, kicad-cli with pcb route-field and api-server), configured, built with ccache and
# installed by KiCad's own macOS install steps into STAGE/KiCad.app: the runtime libraries copied
# into Contents/Frameworks, every load path rewritten to @rpath (cmake/InstallSteps/RefixupMacOS.cmake,
# which fails on any library left outside the bundle) and the bundle ad-hoc signed (SignMacOS.cmake).
# The CI workflow (mac-build.yml) runs it; a laptop with the Homebrew formulas in brew-deps.txt can too.
#
#   BUILD=/path/build STAGE=/path/stage JOBS=3 NNG_PREFIX=/path/nng .github/mac/build.sh
#
# The flags are ~/tools/docs/kicad-11-pin.md's (the recipe that builds the laptop's app), with the
# install, i18n, demos, QA and update check settled for a release. nng 1.10.2 is built here into
# NNG_PREFIX with an absolute install name, so KiCad's install step finds it and bundles it. The
# release runs on macOS 15 and later (Homebrew's bottles for the runner set that floor).
# A build folder under /tmp (a symlink to /private/tmp) fails KiCad's banned-functions check: use a real path.
set -euo pipefail

SRC=${SRC:-$(cd "$(dirname "$0")/../.." && pwd)}
BUILD=${BUILD:-$SRC/build-mac}
STAGE=${STAGE:-$BUILD/stage}
JOBS=${JOBS:-$(sysctl -n hw.ncpu)}
NNG_PREFIX=${NNG_PREFIX:-$BUILD/nng-install}
BREW=${BREW:-$(brew --prefix)}
SDK=${SDK:-$(xcrun --sdk macosx --show-sdk-path)}

# nng 1.x, built once (its prefix is cached by the workflow), for the same macOS floor as the rest
TARGET=${MACOSX_DEPLOYMENT_TARGET:-15.0}
minos() { otool -l "$1" 2>/dev/null | awk '/LC_BUILD_VERSION/{f=1} f&&/minos/{print $2; exit}'; }
if [ ! -f "$NNG_PREFIX/lib/libnng.dylib" ] || [ "$(minos "$NNG_PREFIX/lib/libnng.dylib")" != "$TARGET" ]; then
  rm -rf "${NNG_PREFIX:?}"
  rm -rf "${BUILD:?}/nng-src"
  git clone -q --depth 1 --branch v1.10.2 https://github.com/nanomsg/nng.git "$BUILD/nng-src"
  cmake -G Ninja -S "$BUILD/nng-src" -B "$BUILD/nng-src/build" -DCMAKE_BUILD_TYPE=Release \
    -DNNG_TESTS=OFF -DNNG_TOOLS=OFF -DBUILD_SHARED_LIBS=ON \
    -DCMAKE_INSTALL_PREFIX="$NNG_PREFIX" -DCMAKE_INSTALL_NAME_DIR="$NNG_PREFIX/lib" \
    -DCMAKE_OSX_DEPLOYMENT_TARGET="$TARGET" > /dev/null
  ninja -C "$BUILD/nng-src/build" install > /dev/null
fi
echo "nng: $(otool -D "$NNG_PREFIX/lib/libnng.dylib" | tail -1), macOS $(minos "$NNG_PREFIX/lib/libnng.dylib")"

mkdir -p "$BUILD"
if [ ! -f "$BUILD/build.ninja" ]; then
  PKG_CONFIG_PATH="$NNG_PREFIX/lib/pkgconfig:$BREW/lib/pkgconfig:$BREW/share/pkgconfig" \
  cmake -G Ninja -S "$SRC" -B "$BUILD" \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_OSX_SYSROOT="$SDK" -DCMAKE_C_COMPILER=/usr/bin/clang -DCMAKE_CXX_COMPILER=/usr/bin/clang++ \
    -DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache \
    -DCMAKE_CXX_FLAGS="-Xclang -fno-pch-timestamp" \
    -DCMAKE_PREFIX_PATH="$NNG_PREFIX;$BREW" \
    -DCMAKE_INSTALL_PREFIX="$STAGE" \
    -DKICAD_BUILD_QA_TESTS=OFF \
    -DKICAD_SCRIPTING_WXPYTHON=OFF \
    -DKICAD_BUILD_I18N=OFF \
    -DKICAD_USE_SENTRY=OFF \
    -DKICAD_UPDATE_CHECK=OFF \
    -DKICAD_SPICE_QA=OFF \
    -DKICAD_INSTALL_DEMOS=OFF \
    -DNGSPICE_LIBRARY="$BREW/lib/libngspice.dylib" -DNGSPICE_DLL="$BREW/lib/libngspice.dylib" \
    -DNGSPICE_INCLUDE_DIR="$BREW/include/ngspice" \
    -DOCC_INCLUDE_DIR="$BREW/opt/opencascade/include/opencascade" \
    -DOCC_LIBRARY_DIR="$BREW/opt/opencascade/lib" \
    -DNNG_INCLUDE_DIR="$NNG_PREFIX/include" -DNNG_LIBRARY="$NNG_PREFIX/lib/libnng.dylib"
fi

ninja -C "$BUILD" -j"$JOBS" ${TARGETS:-}
[ -n "${TARGETS:-}" ] && { echo "built $TARGETS only; not installed"; exit 0; }
rm -rf "${STAGE:?}"
cmake --install "$BUILD" > "$BUILD/install.log" 2>&1 || { tail -40 "$BUILD/install.log"; exit 1; }
grep -E "Unresolved|FATAL|failed" "$BUILD/install.log" | head -5 || true
echo "installed: $STAGE/KiCad.app"
