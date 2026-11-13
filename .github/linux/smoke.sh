#!/bin/bash
# smoke.sh: the packed tree on a clean machine, nothing installed: unpack, then check.sh on it.
#
#   smoke.sh ARCHIVE.tar.gz SRC
#
# Run inside a bare ubuntu:24.04 container (the workflow does); prints the wall times.
set -euo pipefail
ARCHIVE=$1
SRC=$2
DEST=$(mktemp -d)

t0=$EPOCHREALTIME
tar -xzf "$ARCHIVE" -C "$DEST"
t1=$EPOCHREALTIME
awk -v a="$t0" -v b="$t1" 'BEGIN{printf "unpack %.1f s\n", b-a}'
"$SRC/.github/linux/check.sh" "$DEST/kicad-gs" "$SRC"
