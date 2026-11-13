#!/bin/bash
# package.sh: the installed tree (build.sh's stage) as a relocatable release.
#
#   OUT=/path/out .github/linux/package.sh STAGE/opt/kicad-gs SHA
#
# Writes OUT/kicad-gs-linux-ARCH-SHA12.tar.zst and .tar.gz (the same tree; gzip for a machine without
# zstd) and OUT/manifest.json. The tree:
#   kicad-gs/kicad-cli     the wrapper to run (stock data from the tree, bundled libraries on the path)
#   kicad-gs/kicad-python  Python 3.12 with kipy, the IPC API client built from this tree's protos
#                          (python.sh). There is no `pcbnew` module: upstream removed the SWIG
#                          bindings; kipy on `kicad-cli api-server` is the Python way in.
#   kicad-gs/env.sh        `. kicad-gs/env.sh` sets KICAD_CLI, KICAD11_CLI, KIPY_PYTHON, PATH
#   kicad-gs/python        the interpreter itself (python-build-standalone, relocatable)
#   kicad-gs/bin           kicad-cli and the kifaces beside it, the GUI programs
#   kicad-gs/lib           KiCad's own libraries
#   kicad-gs/lib/deps      every other library the binaries load, from the build machine, except the C
#                          runtime: a machine without apt (or without the packages) runs it as is
#   kicad-gs/share/kicad   stock data
# manifest.json names the apt packages those libraries came from, for a machine that can install them.
set -euo pipefail

SRCTREE=$1
SHA=$2
OUT=${OUT:-$PWD/out}
ARCH=$(uname -m)
NAME=kicad-gs-linux-$ARCH-${SHA:0:12}
WORK=$(mktemp -d)
ROOT=$WORK/kicad-gs

mkdir -p "$OUT"
cp -a "$SRCTREE" "$ROOT"
mkdir -p "$ROOT/lib/deps"

# The C runtime and the dynamic loader stay the machine's own.
EXCLUDE='^(linux-vdso|linux-gate|ld-linux.*|libc|libm|libdl|libpthread|librt|libresolv|libutil|libstdc\+\+|libgcc_s|libmvec|libanl|libnsl|libBrokenLocale)\.so'

elfs=$(find "$ROOT/bin" "$ROOT/lib" -type f \( -perm -u+x -o -name '*.so*' -o -name '*.kiface' \) \
         -exec sh -c 'file -b "$1" | grep -q "^ELF" && echo "$1"' _ {} \;)

: > "$WORK/libpaths"
for f in $elfs; do
  LD_LIBRARY_PATH="$ROOT/lib:$ROOT/lib/deps" ldd "$f" 2>/dev/null | awk '/=> \//{print $1" "$3}' >> "$WORK/libpaths"
  if LD_LIBRARY_PATH="$ROOT/lib" ldd "$f" 2>/dev/null | grep -q "not found"; then
    echo "unresolved in $f:"; LD_LIBRARY_PATH="$ROOT/lib" ldd "$f" | grep "not found"; exit 1
  fi
done
sort -u "$WORK/libpaths" -o "$WORK/libpaths"

: > "$WORK/pkgs"
while read -r soname path; do
  case "$path" in "$ROOT"/*) continue ;; esac
  echo "$soname" | grep -Eq "$EXCLUDE" && continue
  cp -L "$path" "$ROOT/lib/deps/$soname"
  real=$(readlink -f "$path")
  dpkg -S "$real" 2>/dev/null | head -1 | cut -d: -f1 >> "$WORK/pkgs" \
    || dpkg -S "$path" 2>/dev/null | head -1 | cut -d: -f1 >> "$WORK/pkgs" || true
done < "$WORK/libpaths"
sort -u "$WORK/pkgs" -o "$WORK/pkgs"

cat > "$ROOT/kicad-cli" <<'EOF'
#!/bin/sh
# kicad-cli from this tree wherever it was unpacked: stock data from share/kicad, the bundled libraries
# (lib/deps, the build machine's) ahead of the system's.
here=$(dirname "$(readlink -f "$0")")
export KICAD_STOCK_DATA_HOME="${KICAD_STOCK_DATA_HOME:-$here/share/kicad}"
export LD_LIBRARY_PATH="$here/lib:$here/lib/deps${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
exec "$here/bin/kicad-cli" "$@"
EOF
chmod +x "$ROOT/kicad-cli"

"$(dirname "$0")/python.sh" "$ROOT" "${SRC:-$(cd "$(dirname "$0")/../.." && pwd)}"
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
# KICAD_CLI / KICAD11_CLI the cli, KIPY_PYTHON the Python with kipy. Nothing to export by hand.
_kgs=$(cd "$(dirname "${BASH_SOURCE:-$0}")" && pwd)
case ":$PATH:" in *":$_kgs/path:"*) ;; *) export PATH="$_kgs/path:$PATH" ;; esac
export KICAD_GS="$_kgs" KICAD_CLI="$_kgs/kicad-cli" KICAD11_CLI="$_kgs/kicad-cli" KIPY_PYTHON="$_kgs/kicad-python"
unset _kgs
EOF
mkdir -p "$ROOT/path"
ln -sf ../kicad-cli "$ROOT/path/kicad-cli"
ln -sf ../kicad-python "$ROOT/path/kicad-python"

OS=$(. /etc/os-release && echo "$ID $VERSION_ID")    # in a subshell: os-release sets NAME too
pkgs_json=$(sed 's/.*/"&"/' "$WORK/pkgs" | paste -sd, -)
cat > "$ROOT/manifest.json" <<EOF
{
  "sha": "$SHA",
  "tag": "build-${SHA:0:12}",
  "date": "$(date -u +%Y-%m-%dT%H:%M:%SZ)",
  "os": "$OS",
  "arch": "$ARCH",
  "glibc": "$(ldd --version | head -1 | awk '{print $NF}')",
  "build_seconds": ${BUILD_SECONDS:-null},
  "kicad_version": "$(LD_LIBRARY_PATH="$ROOT/lib" KICAD_STOCK_DATA_HOME="$ROOT/share/kicad" "$ROOT/bin/kicad-cli" version 2>/dev/null | tail -1)",
  "entry": "kicad-gs/kicad-cli",
  "python": "$("$ROOT/python/bin/python3" -c 'import platform; print(platform.python_version())')",
  "kipy_commit": "$(awk '$1=="kipy_commit"{print $2}' "$(dirname "$0")/kipy/kipy.lock")",
  "pcbnew_module": false,
  "archives": ["$NAME.tar.zst", "$NAME.tar.gz"],
  "apt_runtime": [$pkgs_json]
}
EOF
cp "$ROOT/manifest.json" "$OUT/manifest.json"

tar -C "$WORK" -cf - kicad-gs | zstd -q -T0 -19 -o "$OUT/$NAME.tar.zst"
tar -C "$WORK" -cf - kicad-gs | gzip -6 > "$OUT/$NAME.tar.gz"
(cd "$OUT" && sha256sum "$NAME.tar.zst" "$NAME.tar.gz" > SHA256SUMS)
du -sh "$ROOT" "$ROOT/bin" "$ROOT/lib" "$ROOT/lib/deps" "$ROOT/share" "$ROOT/python" "$OUT"/*
rm -rf "${WORK:?}"
