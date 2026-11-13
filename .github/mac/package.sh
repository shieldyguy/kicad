#!/bin/bash
# package.sh: build.sh's installed app as a relocatable macOS release.
#
#   OUT=/path/out .github/mac/package.sh STAGE/KiCad.app SHA
#
# Writes OUT/kicad-gs-macos-arm64-SHA12.tar.xz (macOS's own tar unpacks it: no zstd on a fresh Mac),
# OUT/manifest-macos-arm64.json and OUT/SHA256SUMS-macos-arm64. The tree, the Linux one's shape:
#   kicad-gs/KiCad Braid.app  the app: kicad, pcbnew, eeschema and the other editors, kicad-cli
#                             (pcb route-field, api-server) in Contents/MacOS, every library it
#                             loads in Contents/Frameworks, ad-hoc signed, bundle id org.kicad.kicad-braid
#   kicad-gs/kicad-cli        a wrapper that runs the app's kicad-cli (a path without a space)
#   kicad-gs/kicad-python     Python 3.12 with kipy built from this tree's protos (../linux/python.sh)
#   kicad-gs/env.sh           `. kicad-gs/env.sh`: KICAD_CLI, KICAD11_CLI, KIPY_PYTHON, PATH
#   kicad-gs/python           the interpreter (python-build-standalone, relocatable)
# It fails when any Mach-O in the app still loads a library from Homebrew or another absolute path
# outside /System and /usr/lib, or when the signature does not verify.
set -euo pipefail

APP_IN=$1
SHA=$2
OUT=${OUT:-$PWD/out}
HERE=$(cd "$(dirname "$0")" && pwd)
SRC=${SRC:-$(cd "$HERE/../.." && pwd)}
ARCH=$(uname -m)
PLAT=macos-$ARCH
NAME=kicad-gs-$PLAT-${SHA:0:12}
WORK=$(mktemp -d)
ROOT=$WORK/kicad-gs
APP="$ROOT/KiCad Braid.app"
trap 'rm -rf "${WORK:?}"' EXIT

mkdir -p "$OUT" "$ROOT"
ditto "$APP_IN" "$APP"

# The name Chris knows it by, an id of its own (not the stock release's org.kicad.kicad)
P="$APP/Contents/Info.plist"
plutil -replace CFBundleName -string "KiCad Braid" "$P"
plutil -replace CFBundleDisplayName -string "KiCad Braid" "$P"
plutil -replace CFBundleIdentifier -string "org.kicad.kicad-braid" "$P"
ver="10.99.0-g${SHA:0:12}"
plutil -replace CFBundleShortVersionString -string "$ver" "$P"
plutil -replace CFBundleLongVersionString -string "$ver" "$P"

# Nothing may load from outside the bundle but the system
bad=$(find "$APP" -type f \( -perm -u+x -o -name '*.dylib' -o -name '*.kiface' -o -name '*.so' \) -print0 |
  xargs -0 file | awk -F: '/Mach-O/{print $1}' | while read -r f; do
    otool -L "$f" | tail -n +2 | awk '{print $1}' | grep -Ev '^(@rpath|@loader_path|@executable_path|/System/|/usr/lib/)' | sed "s#^#$f: #"
  done || true)
if [ -n "$bad" ]; then echo "package.sh: libraries from outside the bundle:"; echo "$bad" | head -20; exit 1; fi
echo "otool: every Mach-O loads only @rpath, @loader_path, /System and /usr/lib"

# The plist changed: the outer seal again (the nested code keeps KiCad's own signatures)
codesign --force --sign - "$APP"
codesign --verify --deep --strict "$APP"
echo "codesign: ad-hoc, verifies (--deep --strict)"

cat > "$ROOT/kicad-cli" <<'EOF'
#!/bin/sh
# kicad-cli from this tree's app wherever it was unpacked (the app finds its own data and libraries).
here=$(dirname "$(readlink -f "$0")")
exec "$here/KiCad Braid.app/Contents/MacOS/kicad-cli" "$@"
EOF
chmod +x "$ROOT/kicad-cli"

"$HERE/../linux/python.sh" "$ROOT" "$SRC"
cat > "$ROOT/kicad-python" <<'EOF'
#!/bin/sh
# Python 3.12 with kipy (the IPC API client for this KiCad), from this tree wherever it was unpacked.
# No `pcbnew` module by design (upstream removed SWIG): kipy.KiCad(headless=True) starts this tree's
# `kicad-cli api-server` and talks to it; KiCad(socket_path=...) reaches a running editor.
here=$(dirname "$(readlink -f "$0")")
export KICAD11_CLI="${KICAD11_CLI:-$here/kicad-cli}"
export KICAD_GS_CLI="$here/kicad-cli"
export PYTHONNOUSERSITE=1
exec "$here/python/bin/python3" "$@"
EOF
chmod +x "$ROOT/kicad-python"

cat > "$ROOT/env.sh" <<'EOF'
# . kicad-gs/env.sh: this KiCad for every tool in this shell. kicad-cli and kicad-python on the PATH,
# KICAD_CLI / KICAD11_CLI the cli, KIPY_PYTHON the Python with kipy, KICAD_APP the app.
_kgs=$(cd "$(dirname "${BASH_SOURCE:-$0}")" && pwd)
case ":$PATH:" in *":$_kgs/path:"*) ;; *) export PATH="$_kgs/path:$PATH" ;; esac
export KICAD_GS="$_kgs" KICAD_CLI="$_kgs/kicad-cli" KICAD11_CLI="$_kgs/kicad-cli" KIPY_PYTHON="$_kgs/kicad-python"
export KICAD_APP="$_kgs/KiCad Braid.app"
unset _kgs
EOF
mkdir -p "$ROOT/path"
ln -sf ../kicad-cli "$ROOT/path/kicad-cli"
ln -sf ../kicad-python "$ROOT/path/kicad-python"

kv=$("$APP/Contents/MacOS/kicad-cli" version 2>/dev/null | tail -1)
minos=$(otool -l "$APP/Contents/MacOS/kicad" | awk '/LC_BUILD_VERSION/{f=1} f&&/minos/{print $2; exit}')
cat > "$ROOT/manifest.json" <<EOF
{
  "sha": "$SHA",
  "tag": "build-${SHA:0:12}",
  "platform": "$PLAT",
  "date": "$(date -u +%Y-%m-%dT%H:%M:%SZ)",
  "os": "macOS $(sw_vers -productVersion)",
  "arch": "$ARCH",
  "macos_min": "$minos",
  "build_seconds": ${BUILD_SECONDS:-null},
  "kicad_version": "$kv",
  "app": "kicad-gs/KiCad Braid.app",
  "bundle_id": "org.kicad.kicad-braid",
  "entry": "kicad-gs/kicad-cli",
  "python": "$("$ROOT/python/bin/python3" -c 'import platform; print(platform.python_version())')",
  "kipy_commit": "$(awk '$1=="kipy_commit"{print $2}' "$HERE/../linux/kipy/kipy.lock")",
  "pcbnew_module": false,
  "signed": "ad-hoc",
  "archives": ["$NAME.tar.xz"]
}
EOF
cp "$ROOT/manifest.json" "$OUT/manifest-$PLAT.json"
xattr -cr "$ROOT" 2>/dev/null || true

/usr/bin/tar --options xz:compression-level=6,xz:threads=0 -C "$WORK" -cJf "$OUT/$NAME.tar.xz" kicad-gs
(cd "$OUT" && shasum -a 256 "$NAME.tar.xz" > "SHA256SUMS-$PLAT")
du -sh "$ROOT" "$APP" "$APP/Contents/Frameworks" "$APP/Contents/PlugIns" "$APP/Contents/SharedSupport" "$ROOT/python" "$OUT"/*
