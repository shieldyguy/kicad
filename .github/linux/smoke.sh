#!/bin/bash
# smoke.sh: the packed tree on a clean machine, nothing installed: unpack, version, one real route.
#
#   smoke.sh ARCHIVE.tar.gz QA_FIELD_TEST_DIR
#
# Run inside a bare ubuntu:24.04 container (the workflow does); prints the wall times.
set -euo pipefail
ARCHIVE=$1
QA=$2
DEST=$(mktemp -d)
OUTD=$(mktemp -d)

t0=$EPOCHREALTIME
tar -xzf "$ARCHIVE" -C "$DEST"
t1=$EPOCHREALTIME
K=$DEST/kicad-gs/kicad-cli
"$K" version
"$K" pcb route-field --help > /dev/null && echo "route-field --help: ok"
t2=$EPOCHREALTIME
"$K" pcb route-field "$QA/keys-mini/keys-mini.kicad_pcb" -f "$QA/field_keys_mini.json" \
  -o "$OUTD/routed.kicad_pcb" --report "$OUTD/report.json"
t3=$EPOCHREALTIME
awk -v a="$t0" -v b="$t1" -v c="$t2" -v d="$t3" 'BEGIN{printf "unpack %.1f s, route %.1f s\n", b-a, d-c}'
head -c 800 "$OUTD/report.json"; echo
