#!/bin/sh
# Copies the field planner core (braid-field, branch field, field/core) into this folder,
# unmodified, and records the commit it came from in COMMIT.
#   ./sync.sh [CORE_DIR]      default: ~/Desktop/shieldy/Dev-Embedded/braid-field/field/core
# Only the library is copied: the command line (fieldplan.cpp), the wasm entry (api.cpp) and
# the build script stay behind.  Rebuild KiCad after a sync; the core's own tests live there.
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
CORE="${1:-$HOME/Desktop/shieldy/Dev-Embedded/braid-field/field/core}"
FILES="band.cpp band.h board.cpp board.h chart.cpp chart.h detmath.h field.cpp field.h field_json.cpp field_json.h geom.h grid.cpp grid.h json.h parts.h power.cpp power.h"
for f in $FILES; do
    cp "$CORE/$f" "$HERE/field_core/$f"
done
REPO="$(cd "$CORE" && git rev-parse --show-toplevel)"
{
    echo "$(cd "$CORE" && git rev-parse HEAD)"
    echo "branch: $(cd "$CORE" && git rev-parse --abbrev-ref HEAD)"
    echo "from: $REPO/field/core"
    if [ -n "$(cd "$CORE" && git status --short -- .)" ]; then echo "dirty: the core had uncommitted changes"; fi
} > "$HERE/COMMIT"
cat "$HERE/COMMIT"
