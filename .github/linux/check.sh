#!/bin/bash
# check.sh: one screen saying an installed release works: the cli, kipy's Python, a sheet with its
# project's own library, the headless API round trip, and one real route-field job.
#
#   check.sh KICAD_GS_DIR [SRC]        SRC: a checkout of this repo (its qa/data); default: this one
#
# Each line: ok/FAIL, what it did, seconds. Exits 1 when any check failed. install.sh runs it
# (--check), the release workflow's smoke test and linux-prove run it.
set -uo pipefail
K=$(cd "$1" && pwd)
SRC=${2:-$(cd "$(dirname "$0")/../.." && pwd)}
CLI=$K/kicad-cli
PY=$K/kicad-python
Q=$SRC/qa/data
OUT=$(mktemp -d)
FAIL=0

now() { echo "${EPOCHREALTIME:-$(date +%s)}"; }
line() { printf '  %-4s %-16s %6s s  %s\n' "$1" "$2" "$3" "$4"; }
check() {  # LABEL CMD...: ok with the last line of output, FAIL with the last line of the error
  local label=$1 t0 out rc; shift
  t0=$(now)
  out=$("$@" 2>&1); rc=$?
  local dt; dt=$(awk -v a="$t0" -v b="$(now)" 'BEGIN{printf "%.1f", b-a}')
  if [ $rc = 0 ]; then line ok "$label" "$dt" "$(printf '%s\n' "$out" | grep -v '^\s*$' | tail -1 | cut -c1-90)"
  else FAIL=1; line FAIL "$label" "$dt" "$(printf '%s\n' "$out" | grep -v '^\s*$' | tail -1 | cut -c1-90)"
       printf '%s\n' "$out" | tail -15 | sed 's/^/         | /'; fi
}

echo "check: $K"
check "kicad-cli" sh -c "\"$CLI\" version"
check "kicad-python" "$PY" -c "import platform, sys; print('Python', platform.python_version(), sys.executable)"
check "no pcbnew" "$PY" -I -c "
try:
    import pcbnew
except ImportError:
    print('no pcbnew module (by design: upstream removed SWIG; kipy is the Python way in)')
else:
    raise SystemExit('a pcbnew module is importable: ' + pcbnew.__file__)"
check "kipy" "$PY" -c "import kipy, kipy.board, kipy.schematic; from kipy.kicad_api_version import KICAD_API_VERSION as v; print('kipy on', v[:12])"
H=$Q/eeschema/netlists/test_hier_no_connect
check "sym export svg" "$CLI" sym export svg -o "$OUT/sym" "$H/TEST_LIB.kicad_sym"
cp -r "$H" "$OUT/sheet"
check "sch erc" sh -c "cd \"$OUT/sheet\" && \"$CLI\" sch erc --format json --severity-all -o erc.json test_hier_no_connect.kicad_sch > erc.log 2>&1; \
  \"$PY\" -c '
import json, sys
r = json.load(open(\"erc.json\"))
v = [x for s in r.get(\"sheets\", []) for x in s.get(\"violations\", [])]
lib = [x for x in v if \"lib\" in x.get(\"type\", \"\")]
print(f\"ERC: {len(v)} findings, {len(lib)} library ones\", *[x[\"type\"] for x in lib][:3])
sys.exit(1 if lib else 0)'"
check "sch netlist" sh -c "cd \"$OUT/sheet\" && \"$CLI\" sch export netlist -o n.net test_hier_no_connect.kicad_sch > /dev/null && echo \"netlist written, \$(grep -c 'comp' n.net) comp lines, \$(wc -l < n.net) lines\""
F=$Q/pcbnew/field_test
cp -r "$F/keys-mini" "$OUT/board"
check "api round trip" "$PY" - "$OUT/board/keys-mini.kicad_pcb" "$OUT/roundtrip.kicad_pcb" <<'EOF'
import os, sys, shutil, tempfile
from kipy import KiCad
k = KiCad(headless=True, kicad_cli_path=os.environ["KICAD_GS_CLI"], file_path=sys.argv[1], timeout_ms=60000)
try:
    v = k.get_version()
    b = k.get_board()
    fps = b.get_footprints()
    nets = b.get_nets()
    d = tempfile.mkdtemp()
    p = os.path.join(d, "rt.kicad_pcb")
    b.save_as(p, include_project=False)
    shutil.copy(p, sys.argv[2])
finally:
    k.close()
head = open(sys.argv[2]).read(200).split("\n")[1].strip()
print(f"api-server {v.full_version}: {len(fps)} footprints, {len(nets)} nets read, saved ({head})")
EOF
check "route-field" sh -c "\"$CLI\" pcb route-field \"$F/keys-mini/keys-mini.kicad_pcb\" -f \"$F/field_keys_mini.json\" \
  -o \"$OUT/routed.kicad_pcb\" --report \"$OUT/report.json\" > \"$OUT/route.log\" 2>&1 && \
  \"$PY\" -c 'import json,sys; r=json.load(open(sys.argv[1])); print({k: r[k] for k in list(r)[:6]})' \"$OUT/report.json\""
rm -rf "${OUT:?}"
[ $FAIL = 0 ] && echo "check: all ok" || echo "check: FAILED"
exit $FAIL
