#!/bin/bash
# build.sh: the headless Linux build of this tree (kicad-cli, its kifaces, the libraries they load),
# configured, built with ccache and installed into a staging folder. The CI workflow and a local
# ubuntu:24.04 container both run it.
#
#   BUILD=/path/build STAGE=/path/stage JOBS=6 .github/linux/build.sh
#
# The install prefix is /opt/kicad-gs; the tree is relocatable through the wrapper package.sh writes
# (kifaces sit beside the binaries, libraries are found through $ORIGIN/../lib, stock data through
# KICAD_STOCK_DATA_HOME).
set -euo pipefail

SRC=${SRC:-$(cd "$(dirname "$0")/../.." && pwd)}
BUILD=${BUILD:-$SRC/build-linux}
STAGE=${STAGE:-$BUILD/stage}
JOBS=${JOBS:-$(nproc)}
PREFIX=/opt/kicad-gs

mkdir -p "$BUILD"

if [ ! -f "$BUILD/build.ninja" ]; then
  cmake -G Ninja -S "$SRC" -B "$BUILD" \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache \
    -DCMAKE_INSTALL_PREFIX=$PREFIX -DCMAKE_INSTALL_LIBDIR=lib \
    -DCMAKE_INSTALL_RPATH='$ORIGIN/../lib:$ORIGIN/../lib/deps:$ORIGIN:$ORIGIN/../../lib' \
    -DKICAD_BUILD_QA_TESTS=OFF \
    -DKICAD_SCRIPTING_WXPYTHON=OFF \
    -DKICAD_BUILD_I18N=OFF \
    -DKICAD_WAYLAND=OFF \
    -DKICAD_USE_SENTRY=OFF \
    -DKICAD_UPDATE_CHECK=OFF \
    -DKICAD_SPICE_QA=OFF \
    -DKICAD_INSTALL_DEMOS=OFF \
    -DKICAD_BUILD_NATIVE_MODEL_PREVIEW=OFF
fi

ninja -C "$BUILD" -j"$JOBS" -k 0
rm -rf "${STAGE:?}"
DESTDIR="$STAGE" cmake --install "$BUILD" >/dev/null
echo "installed: $STAGE$PREFIX"
