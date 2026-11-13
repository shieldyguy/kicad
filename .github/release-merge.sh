#!/bin/bash
# release-merge.sh: put one platform's build on the release `build-<sha12>`, beside the others.
#
#   GH_TOKEN=... release-merge.sh SHA PLATFORM MANIFEST SUMS ARCHIVE... [-- NOTES]
#
# The Linux and the Mac workflows build the same commit apart and both end here. Each uploads its
# archives, its manifest as manifest-PLATFORM.json and then merges into the release's shared files:
#   manifest.json  the Linux manifest at the top level (what every install.sh before the Mac release
#                  reads), and "platforms": {PLATFORM: its manifest, ...} for every platform built
#   SHA256SUMS     every platform's archive lines
# The two can finish at once, so the merge is read, write, read back, and again until both stay.
set -euo pipefail
SHA=$1 PLAT=$2 MAN=$3 SUMS=$4; shift 4
FILES=(); NOTES=""
while [ $# -gt 0 ]; do
  if [ "$1" = -- ]; then shift; NOTES=$*; break; fi
  FILES+=("$1"); shift
done
TAG=build-${SHA:0:12}
R=${GITHUB_REPOSITORY:-shieldyguy/kicad}
W=$(mktemp -d); trap 'rm -rf "${W:?}"' EXIT
cp "$MAN" "$W/manifest-$PLAT.json"

if ! gh release view "$TAG" -R "$R" > /dev/null 2>&1; then
  gh release create "$TAG" -R "$R" --target "$SHA" --title "$TAG" --prerelease \
    --notes "${NOTES:-Builds of $SHA. manifest.json lists every platform; install.sh installs the one for the machine.}" \
    || gh release view "$TAG" -R "$R" > /dev/null    # the other workflow made it first
fi
gh release upload "$TAG" -R "$R" --clobber "${FILES[@]}" "$W/manifest-$PLAT.json"

merge() {
  rm -f "$W/manifest.json" "$W/SHA256SUMS"
  gh release download "$TAG" -R "$R" -D "$W" -p manifest.json -p SHA256SUMS 2> /dev/null || true
  python3 - "$W" "$PLAT" "$MAN" "$SUMS" <<'EOF'
import json, os, sys
w, plat, man, sums = sys.argv[1:]
mine = json.load(open(man))
p = os.path.join(w, "manifest.json")
m = json.load(open(p)) if os.path.exists(p) else {}
plats = m.pop("platforms", {})
if not plats and m.get("archives"):          # a Linux-only manifest from before this script
    plats["linux-" + m.get("arch", "x86_64")] = dict(m)
plats[plat] = mine
if plat.startswith("linux-"):
    m = dict(mine)
elif not m:
    m = {"sha": mine["sha"], "tag": mine["tag"]}
m["platforms"] = plats
json.dump(m, open(p, "w"), indent=2)
lines = {}
for f in (os.path.join(w, "SHA256SUMS"), sums):
    if os.path.exists(f):
        for l in open(f):
            if l.strip():
                lines[l.split()[-1]] = l.rstrip("\n")
open(os.path.join(w, "SHA256SUMS"), "w").write("".join(v + "\n" for _, v in sorted(lines.items())))
print("manifest.json platforms:", ", ".join(sorted(plats)))
EOF
  gh release upload "$TAG" -R "$R" --clobber "$W/manifest.json" "$W/SHA256SUMS"
}
for i in 1 2 3 4 5; do
  merge
  sleep $(( 5 + RANDOM % 10 ))
  rm -f "$W/manifest.json"
  gh release download "$TAG" -R "$R" -D "$W" -p manifest.json
  if python3 -c 'import json,sys; m=json.load(open(sys.argv[1])); sys.exit(0 if sys.argv[2] in m.get("platforms", {}) else 1)' "$W/manifest.json" "$PLAT"; then
    echo "release $TAG: $PLAT merged (try $i)"; exit 0
  fi
  echo "release $TAG: $PLAT lost to a concurrent merge; again"
done
echo "release $TAG: could not merge $PLAT"; exit 1
