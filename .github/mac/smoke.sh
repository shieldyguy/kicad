#!/bin/bash
# smoke.sh: the packed Mac tree on a machine that has nothing for it: unpack, clear quarantine, check
# the signature, then check.sh on it (the same checks as Linux).
#
#   smoke.sh ARCHIVE.tar.xz SRC
#
# The workflow runs it with Homebrew moved out of the way, so a library the bundle forgot fails here.
set -euo pipefail
ARCHIVE=$1
SRC=$2
DEST=$(mktemp -d)
trap 'rm -rf "${DEST:?}"' EXIT
now() { perl -MTime::HiRes=time -e 'printf "%.2f\n", time'; }

t0=$(now)
tar -xJf "$ARCHIVE" -C "$DEST"
xattr -dr com.apple.quarantine "$DEST/kicad-gs" 2>/dev/null || true
t1=$(now)
awk -v a="$t0" -v b="$t1" 'BEGIN{printf "unpack %.1f s\n", b-a}'
codesign --verify --deep --strict "$DEST/kicad-gs/KiCad Braid.app" && echo "codesign: verifies"
"$SRC/.github/linux/check.sh" "$DEST/kicad-gs" "$SRC"
