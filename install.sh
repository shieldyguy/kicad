#!/bin/bash
# install.sh [--commit SHA] [--dest DIR] [--env-file FILE] [--no-source | --source] [--no-apt] [--quick] [--json] [--which]
#   Install this KiCad (the Braid build, 10.99) from its GitHub release: no compile. Linux x86_64
#   (headless: kicad-cli, kicad-python) and macOS arm64 (the app, KiCad Braid.app, with the same).
#
# From a clone of this repo it installs the release built from the checked-out commit, or, when that
# commit has none, the newest release whose commit is an ancestor of it and that carries this
# machine's platform (it says which it picked). --commit SHA asks for that commit instead (same rule).
# Releases are `build-<sha12>`, made by .github/workflows/linux-build.yml and mac-build.yml, which
# run only when asked (./make-release.sh); each platform is its own asset.
#
# What lands in DEST/kicad-gs (DEST: --dest, else $SETUP_KICAD_DEST, $KICAD_GS_DEST, else
# ~/.local/kicad-gs on Linux and ~/Applications on macOS, where Finder, Spotlight and Launchpad
# look for a user's apps and no admin rights are needed):
#   kicad-cli      the cli (pcb route-field, pcb braid, api-server, every stock verb)
#   kicad-python   Python 3.12 with kipy, the IPC API client built from this commit's protos.
#                  There is no `pcbnew` module: upstream removed the SWIG bindings; kipy is the way in.
#   env.sh         sourced, it sets PATH, KICAD_CLI, KICAD11_CLI, KIPY_PYTHON
#   KiCad Braid.app  (macOS) the editors; kicad-cli above runs the cli inside it
# and DEST/env.sh (or --env-file FILE; on macOS kicad-gs/env.sh itself, so nothing else lands in
# ~/Applications): the same exports as plain lines, printed at the end too.
# No stock symbol/footprint/3D libraries ship: designs carry their own library tables (the parts
# library on ${GS_LIB}); a missing global table is not an error for kicad-cli.
#
# Download routes, first that delivers: gh (logged in, or GH_TOKEN/GITHUB_TOKEN); GitHub's REST API
# by curl, with the token when set and without (a proxy that authenticates GitHub); the browser URL
# (exact commit only). The archive is checked against the release's SHA256SUMS. No token is written.
# A second run with the same release does nothing and says so.
#
# No release at or before the commit: --no-source fails there; otherwise it builds from this clone
# (.github/linux/build.sh, about 3 hours on 2 cores; ccache keeps the next one short), loudly.
# --source forces that build. --no-apt: never install the manifest's apt packages (the tree carries
# every library but the C runtime, so they are optional). After installing, .github/linux/check.sh
# runs (cli, kicad-python, no pcbnew, kipy, a sheet, the API round trip, a netlist import with
# footprints turned through kipy, a route-field job);
# --quick checks only the cli and kipy's import. --which says which release it would install, and
# stops (any OS).
#
# macOS: the archive is unpacked with the system's tar, its quarantine flag cleared, and the
# signature checked. A KiCad Braid running from DEST/kicad-gs (the app, an editor, a headless
# api-server) is never replaced: the new one goes beside it (DEST/kicad-gs-<sha12>) and the env file
# points there; run again once it is closed. No release for the Mac: it stops (--source builds by
# .github/mac/build.sh, with the Homebrew formulas in .github/mac/brew-deps.txt).
set -euo pipefail

CLONE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
OS=$(uname -s)
if [ "$OS" = Darwin ]; then DEFDEST=$HOME/Applications; else DEFDEST=$HOME/.local/kicad-gs; fi
COMMIT=""; DEST=${SETUP_KICAD_DEST:-${KICAD_GS_DEST:-$DEFDEST}}; ENVF=""
APT=1; SOURCE=auto; QUICK=0; JSON=0; WHICH=0
while [ $# -gt 0 ]; do
  case "$1" in
    --commit) COMMIT=$2; shift ;;
    --dest) DEST=$2; shift ;;
    --env-file) ENVF=$2; shift ;;
    --no-source) SOURCE=never ;;
    --source) SOURCE=always ;;
    --no-apt) APT=0 ;;
    --quick) QUICK=1 ;;
    --json) JSON=1 ;;
    --which) WHICH=1 ;;
    -h|--help) sed -n '2,/^set -euo/p' "$0" | sed '$d' | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "install.sh: unknown argument $1 (see --help)" >&2; exit 2 ;;
  esac
  shift
done

say() { echo "install.sh: $*"; }
now() { if [ "$OS" = Darwin ]; then perl -MTime::HiRes=time -e 'printf "%.3f\n", time'; else date +%s.%N; fi; }
secs() { awk -v a="$1" -v b="$2" 'BEGIN{printf "%.1f", b-a}'; }
emit() {
  [ "$JSON" = 1 ] || return 0
  local s="{\"status\":\"$1\""; shift
  for kv in "$@"; do s="$s,\"${kv%%=*}\":\"${kv#*=}\""; done
  echo "$s}"
}
J() { python3 -c "import json,sys; d=json.load(open(sys.argv[1])); print(eval(sys.argv[2]))" "$@"; }   # FILE EXPR (d)

# The GitHub repo this clone came from (owner/name), else the fork's own.
REPO=${KICAD_GS_REPO:-$(git -C "$CLONE" remote get-url origin 2>/dev/null | sed -nE 's#.*github\.com[:/]([^/]+/[^/.]+)(\.git)?/?$#\1#p')}
REPO=${REPO:-shieldyguy/kicad}
[ -n "$COMMIT" ] || COMMIT=$(git -C "$CLONE" rev-parse HEAD 2>/dev/null || true)

mkdir -p "$DEST"; DEST=$(cd "$DEST" && pwd)
KG=$DEST/kicad-gs
ARCH=$(uname -m)
case "$OS-$ARCH" in
  Linux-x86_64) PLAT=linux-x86_64; ENVF=${ENVF:-$DEST/env.sh}; MANI=$DEST/manifest.json ;;
  Darwin-arm64) PLAT=macos-arm64;  ENVF=${ENVF:-$KG/env.sh}; MANI=$KG/manifest.json ;;
  *) PLAT=""; ENVF=${ENVF:-$DEST/env.sh}; MANI=$DEST/manifest.json ;;
esac
MANF=manifest.json   # the release asset to read as this platform's manifest: pick_release sets it per release
# A KiCad Braid running from KG (the app, an editor, a headless api-server) is not replaced: beside it.
BUSY=""
[ "$WHICH" = 0 ] && [ -d "$KG" ] && BUSY=$(ps -axo command= 2>/dev/null | grep -F "$KG/" | grep -v grep | head -1 || true)
CLI=$KG/kicad-cli
sumcheck() {  # DIR FILE: FILE's line in DIR/SHA256SUMS holds
  local want got
  want=$(awk -v f="$2" '$2==f || $2=="*"f {print $1}' "$1/SHA256SUMS" | head -1)
  got=$( (sha256sum "$1/$2" 2>/dev/null || shasum -a 256 "$1/$2") | cut -d' ' -f1)
  [ -n "$want" ] && [ "$want" = "$got" ]
}
TOKEN=${GH_TOKEN:-${GITHUB_TOKEN:-}}
WORK=$(mktemp -d)
trap 'rm -rf "${WORK:?}"' EXIT
API=https://api.github.com/repos/$REPO
AUTH=(); [ -n "$TOKEN" ] && AUTH=(-H "Authorization: Bearer $TOKEN")
have_gh() { command -v gh > /dev/null && { [ -n "$TOKEN" ] || gh auth status > /dev/null 2>&1; }; }
api() {  # PATH OUT: a REST GET by gh when it can, else curl
  if have_gh; then GH_TOKEN=${TOKEN:-${GH_TOKEN:-}} gh api "repos/$REPO/$1" > "$2" 2>/dev/null && return 0; fi
  curl -fsSL -m 30 ${AUTH[@]+"${AUTH[@]}"} -H "Accept: application/vnd.github+json" "$API/$1" -o "$2"
}

# ---- which release
# A release is a candidate only when it carries this machine's platform. By its assets' names:
#   manifest-PLAT.json            a platform put there by .github/release-merge.sh
#   manifest.json + kicad-gs-PLAT-*   the same, its own manifest gone: manifest.json lists every platform
#   manifest.json and no other platform's files   a release from before the Mac's: Linux x86_64
# manifest.json alone says nothing: release-merge.sh writes one on every release, and on a Mac-only
# release it has no archives at its top level. relmanf prints the manifest to read ("" when the
# release has nothing for this machine); for a list of releases, "tag sha manifest" lines, newest first.
relmanf() {  # FILE (a release, or a list of releases)
  python3 -c '
import json, sys
plat = sys.argv[2]
def manf(r):
    names = [a.get("name", "") for a in r.get("assets") or []]
    if "manifest-%s.json" % plat in names: return "manifest-%s.json" % plat
    if "manifest.json" not in names: return ""
    if not plat or any(n.startswith("kicad-gs-%s-" % plat) for n in names): return "manifest.json"
    others = [n for n in names if n.startswith(("manifest-", "kicad-gs-"))]
    return "manifest.json" if plat == "linux-x86_64" and not others else ""
d = json.load(open(sys.argv[1]))
if isinstance(d, dict): print(manf(d))
else:
    for r in sorted(d, key=lambda r: r["created_at"], reverse=True):
        if manf(r): print(r["tag_name"], r["target_commitish"], manf(r))' "$1" "$PLAT"
}
# This platform's manifest out of a release's: SRC is manifest-PLAT.json (the platform's own) or
# manifest.json (the Linux one at the top level, every platform under "platforms"). Written to DST.
# No archive for this platform in it: it says so in a line and returns 3; unreadable: 1.
platmanifest() {  # SRC DST WHAT
  python3 -c '
import json, sys
src, dst, plat, what = sys.argv[1:5]
try:
    d = json.load(open(src))
    if not isinstance(d, dict): raise ValueError("not a JSON object")
except Exception as e:
    print("install.sh: %s is not a readable manifest (%s)" % (what, e)); sys.exit(1)
plats = d.get("platforms") if isinstance(d.get("platforms"), dict) else {}
p = plats.get(plat)
if p is None and d.get("platform", "linux-%s" % d.get("arch", "x86_64")) == plat:
    p = {k: v for k, v in d.items() if k != "platforms"}
a = p.get("archives") if isinstance(p, dict) else None
if not (isinstance(a, list) and a and all(isinstance(x, str) for x in a)):
    has = (" (it has: %s)" % ", ".join(sorted(plats))) if plats else ""
    print("install.sh: %s lists no archive for %s%s" % (what, plat, has)); sys.exit(3)
json.dump(p, open(dst, "w"), indent=2)' "$1" "$2" "$PLAT" "$3"
}

TAG=""; RSHA=""; PICK=""; SKIP=""   # SKIP: releases that turned out to have nothing for this machine
pick_release() {
  [ -n "$COMMIT" ] || return 1
  local want=build-${COMMIT:0:12} none="that commit has no release" m
  TAG=""; RSHA=""; PICK=""
  case " $SKIP " in
    *" $want "*) none="its release has nothing for $PLAT" ;;
    *) if api "releases/tags/$want" "$WORK/release.json" 2>/dev/null; then
         m=$(relmanf "$WORK/release.json")
         if [ -n "$m" ]; then
           TAG=$want; MANF=$m; RSHA=$(J "$WORK/release.json" 'd["target_commitish"]'); PICK="built from that very commit"; return 0
         fi
         none="its release has nothing for $PLAT"
       fi ;;
  esac
  rm -f "$WORK/release.json"
  api "releases?per_page=100" "$WORK/releases.json" 2>/dev/null || {
    # no listing (the browser route only): the exact tag or nothing
    case " $SKIP " in *" $want "*) return 1 ;; esac
    for m in ${PLAT:+"manifest-$PLAT.json"} manifest.json; do
      curl -fsSL -m 30 -o "$WORK/probe.json" "https://github.com/$REPO/releases/download/$want/$m" 2>/dev/null || continue
      [ -z "$PLAT" ] || platmanifest "$WORK/probe.json" "$WORK/probe.out" "$want: $m" > /dev/null || continue
      TAG=$want; MANF=$m; RSHA=$COMMIT; PICK="built from that very commit (browser URL)"; return 0
    done
    return 1; }
  local tag sha back
  while read -r tag sha m; do
    case "$tag" in build-*) ;; *) continue ;; esac
    case " $SKIP " in *" $tag "*) continue ;; esac
    if git -C "$CLONE" cat-file -e "$sha^{commit}" 2>/dev/null && git -C "$CLONE" cat-file -e "$COMMIT^{commit}" 2>/dev/null; then
      git -C "$CLONE" merge-base --is-ancestor "$sha" "$COMMIT" || continue
      back=$(git -C "$CLONE" rev-list --count "$sha..$COMMIT" 2>/dev/null || echo 0)
    else
      api "compare/$sha...$COMMIT" "$WORK/cmp.json" 2>/dev/null || continue
      case "$(J "$WORK/cmp.json" 'd["status"]')" in ahead|identical) ;; *) continue ;; esac
      back=$(J "$WORK/cmp.json" 'd.get("ahead_by", 0)')
    fi
    TAG=$tag; RSHA=$sha; MANF=$m
    PICK="the newest release${PLAT:+ for $PLAT} at or before ${COMMIT:0:12} ($back commits back; $none)"
    api "releases/tags/$TAG" "$WORK/release.json" 2>/dev/null || rm -f "$WORK/release.json"
    return 0
  done < <(relmanf "$WORK/releases.json")
  return 1
}

# ---- download (into WORK: manifest.json, SHA256SUMS, one archive)
ROUTE=""
pick_archive() { python3 -c 'import json,sys; a=json.load(open(sys.argv[1]))["archives"]; print(a[0 if sys.argv[2]=="1" else min(1, len(a)-1)])' "$WORK/manifest.json" "$1"; }
platman() {  # the downloaded $MANF becomes WORK/manifest.json, this platform's manifest alone; 3: the release has none
  platmanifest "$WORK/$MANF" "$WORK/manifest.new.json" "$TAG: $MANF" || return $?
  rm -f "$WORK/$MANF"; mv "$WORK/manifest.new.json" "$WORK/manifest.json"
}
fetch_gh() {
  have_gh || return 1
  ROUTE="gh release download"
  GH_TOKEN=${TOKEN:-${GH_TOKEN:-}} gh release download "$TAG" -R "$REPO" -D "$WORK" --clobber -p "$MANF" -p SHA256SUMS 2>/dev/null || return 1
  platman || return $?
  GH_TOKEN=${TOKEN:-${GH_TOKEN:-}} gh release download "$TAG" -R "$REPO" -D "$WORK" --clobber -p "$(pick_archive "$1")" || return 1
}
fetch_api() {
  if [ -n "$TOKEN" ]; then ROUTE="GitHub REST API, token from the environment"
  else ROUTE="GitHub REST API, no token (https_proxy=${https_proxy:-${HTTPS_PROXY:-none}})"; fi
  [ -s "$WORK/release.json" ] || curl -fsSL ${AUTH[@]+"${AUTH[@]}"} -H "Accept: application/vnd.github+json" "$API/releases/tags/$TAG" -o "$WORK/release.json" || return 1
  asset() {  # NAME: its asset id; 3 (and a line) when the release has no such asset
    python3 -c 'import json,sys
ids = {a.get("name"): a.get("id") for a in json.load(open(sys.argv[1])).get("assets") or []}
sys.exit(1) if sys.argv[2] not in ids else print(ids[sys.argv[2]])' "$WORK/release.json" "$1" && return 0
    say "$TAG has no asset $1" >&2; return 3
  }
  local name id
  for name in "$MANF" SHA256SUMS; do
    id=$(asset "$name") || return 3
    curl -fsSL ${AUTH[@]+"${AUTH[@]}"} -H "Accept: application/octet-stream" "$API/releases/assets/$id" -o "$WORK/$name" || return 1
  done
  platman || return $?
  name=$(pick_archive "$1"); id=$(asset "$name") || return 3
  curl -fSL --progress-bar ${AUTH[@]+"${AUTH[@]}"} -H "Accept: application/octet-stream" "$API/releases/assets/$id" -o "$WORK/$name" || return 1
}
fetch_browser() {
  local base=https://github.com/$REPO/releases/download/$TAG
  ROUTE="browser URL $base/"
  curl -fsSL "$base/$MANF" -o "$WORK/$MANF" || return 1
  platman || return $?
  curl -fsSL "$base/SHA256SUMS" -o "$WORK/SHA256SUMS" || return 1
  curl -fSL --progress-bar "$base/$(pick_archive "$1")" -o "$WORK/$(pick_archive "$1")" || return 1
}
fetch_release() {  # 0: downloaded. 3: the release has nothing for this machine after all (said why). 1: no route delivered it
  local r rc
  for r in fetch_gh fetch_api fetch_browser; do
    rc=0; "$r" "$1" || rc=$?
    [ "$rc" = 0 ] && return 0
    rm -f "$WORK"/manifest*.json "$WORK"/SHA256SUMS "$WORK"/*.tar.*
    if [ "$rc" = 3 ]; then ROUTE=""; return 3; fi
    [ -n "$ROUTE" ] && say "no download by $ROUTE"
    ROUTE=""
  done
  return 1
}

install_tree() {  # ARCHIVE: unpacked beside, swapped in once whole
  local new=$DEST/.kicad-gs-new
  rm -rf "${new:?}"; mkdir -p "$new"
  case "$1" in *.zst) zstd -dc "$1" | tar -xf - -C "$new" ;; *.xz) tar -xJf "$1" -C "$new" ;; *) tar -xzf "$1" -C "$new" ;; esac
  if [ "$OS" = Darwin ]; then
    xattr -dr com.apple.quarantine "$new/kicad-gs" 2>/dev/null || true
    codesign --verify --deep --strict "$new/kicad-gs/KiCad Braid.app" || { say "the app's signature does not verify"; exit 1; }
    say "codesign: the app verifies (ad-hoc); quarantine cleared"
  fi
  if [ -n "$BUSY" ]; then
    say "KiCad Braid is running from $KG ($(echo "$BUSY" | cut -c1-100)): not replacing it"
    local old=$KG
    KG=$DEST/kicad-gs-${RSHA:0:12}; CLI=$KG/kicad-cli
    [ "$ENVF" = "$old/env.sh" ] && ENVF=$KG/env.sh
    [ "$MANI" = "$old/manifest.json" ] && MANI=$KG/manifest.json
    say "installing beside it: $KG (run install.sh again once it is closed to take the usual place)"
  fi
  rm -rf "${KG:?}"; mv "$new/kicad-gs" "$KG"; rm -rf "${new:?}"
  [ "$MANI" = "$KG/manifest.json" ] || cp "$KG/manifest.json" "$MANI"
}

apt_runtime() {
  [ "$OS" = Linux ] || return 0
  [ "$APT" = 1 ] || { say "apt: skipped (--no-apt); the bundled libraries carry it"; return 0; }
  . /etc/os-release 2>/dev/null || true
  case " ${ID:-} ${ID_LIKE:-} " in *" debian "*|*" ubuntu "*) ;; *) say "apt: not Debian/Ubuntu; the bundled libraries carry it"; return 0 ;; esac
  local sudo=""
  if [ "$(id -u)" != 0 ]; then sudo -n true 2>/dev/null && sudo="sudo -n" || { say "apt: not root and no passwordless sudo; skipped"; return 0; }; fi
  local missing
  missing=$(J "$1" '"\n".join(d.get("apt_runtime", []))' | while read -r p; do dpkg-query -W -f='${Status}' "$p" 2>/dev/null | grep -q "ok installed" || echo "$p"; done | tr '\n' ' ')
  [ -n "${missing// /}" ] || { say "apt: every runtime package is installed"; return 0; }
  say "apt: installing $(echo $missing | wc -w) runtime packages"
  if $sudo env DEBIAN_FRONTEND=noninteractive apt-get install -y -q --no-install-recommends $missing > "$WORK/apt.log" 2>&1 ||
     { $sudo apt-get update -q > /dev/null 2>&1 && $sudo env DEBIAN_FRONTEND=noninteractive apt-get install -y -q --no-install-recommends $missing > "$WORK/apt.log" 2>&1; }; then
    say "apt: done"
  else say "apt: failed, continuing on the bundled libraries"; tail -3 "$WORK/apt.log"; fi
}

source_build() {
  echo "################################################################################"
  echo "install.sh: NO RELEASE at or before ${COMMIT:0:12} ($ARCH) by ${ROUTE:-any route}: BUILDING KICAD FROM SOURCE"
  echo "install.sh: from $CLONE. Hours on a small machine; ccache keeps a second build short."
  echo "################################################################################"
  if [ "$APT" = 1 ] && command -v apt-get > /dev/null; then
    local sudo=""; [ "$(id -u)" = 0 ] || sudo="sudo -n"
    $sudo apt-get update -q > /dev/null && $sudo env DEBIAN_FRONTEND=noninteractive apt-get install -y -q --no-install-recommends \
      $(grep -v '^#' "$CLONE/.github/linux/build-deps.txt") > /dev/null
  fi
  export CCACHE_DIR=${CCACHE_DIR:-$DEST/.ccache}
  RSHA=$(git -C "$CLONE" rev-parse HEAD)
  if [ "$OS" = Darwin ]; then
    brew install --quiet $(grep -v '^#' "$CLONE/.github/mac/brew-deps.txt")
    export CCACHE_SLOPPINESS=pch_defines,time_macros,include_file_mtime,include_file_ctime
    BUILD=$DEST/.kicad-gs-build STAGE=$WORK/stage JOBS=${JOBS:-$(sysctl -n hw.ncpu)} nice -n 10 "$CLONE/.github/mac/build.sh"
    OUT=$WORK/out SRC=$CLONE "$CLONE/.github/mac/package.sh" "$WORK/stage/KiCad.app" "$RSHA"
    install_tree "$(ls "$WORK"/out/*.tar.xz)"
    return
  fi
  BUILD=$DEST/.build STAGE=$WORK/stage JOBS=${JOBS:-$(nproc)} nice -n 10 "$CLONE/.github/linux/build.sh"
  OUT=$WORK/out SRC=$CLONE "$CLONE/.github/linux/package.sh" "$WORK/stage/opt/kicad-gs" "$(git -C "$CLONE" rev-parse HEAD)"
  install_tree "$(ls "$WORK"/out/*.tar.gz)"
}

write_env() {
  cat > "$ENVF" <<EOF
# written by $CLONE/install.sh ($(date -u +%FT%TZ)); source it: . $ENVF
export KICAD_GS=$KG
export PATH="$KG/path:\$PATH"
export KICAD_CLI=$KG/kicad-cli
export KICAD11_CLI=$KG/kicad-cli
export KIPY_PYTHON=$KG/kicad-python
EOF
  if [ "$OS" = Darwin ]; then echo "export KICAD_APP=\"$KG/KiCad Braid.app\"" >> "$ENVF"; fi
  say "environment ($ENVF):"; grep '^export' "$ENVF" | sed 's/^/  /'
}

self_check() {
  if [ "$QUICK" = 1 ] || [ ! -x "$CLONE/.github/linux/check.sh" ] || [ ! -d "$CLONE/qa/data/pcbnew/field_test" ]; then
    "$CLI" version
    "$KG/kicad-python" -c "import kipy.board; from kipy.kicad_api_version import KICAD_API_VERSION as v; print('kipy on', v[:12])"
    "$CLI" pcb route-field --help > /dev/null && say "pcb route-field: ok"
  else
    "$CLONE/.github/linux/check.sh" "$KG" "$CLONE"
  fi
  if [ -n "${GS_LIB:-}" ] && [ -f "$GS_LIB/GS.kicad_sym" ]; then say "library: parts (GS) at $GS_LIB"
  else say "library: none set (the parts library is \${GS_LIB}: a clone of the parts repo's kicad/)"; fi
}

# ---- run
if [ "$WHICH" = 1 ]; then
  if pick_release; then say "would install $TAG ($RSHA), $PICK"; emit which "tag=$TAG" "sha=$RSHA"; exit 0; fi
  say "no release${PLAT:+ for $PLAT} at or before ${COMMIT:0:12} reachable from here"; emit which "tag="; exit 1
fi
t0=$(now)
ZST=0; command -v zstd > /dev/null && ZST=1
how=""
if [ "$SOURCE" != always ] && [ -n "$PLAT" ]; then
  while pick_release; do
    say "release: $TAG, $PICK"
    if [ -f "$MANI" ] && grep -q "\"sha\": \"$RSHA\"" "$MANI" && "$CLI" version > /dev/null 2>&1; then
      say "already installed: $TAG at $KG ($("$CLI" version | tail -1)); nothing to do"
      write_env
      emit unchanged "tag=$TAG" "dest=$KG" "env=$ENVF"
      exit 0
    fi
    rc=0; fetch_release "$ZST" || rc=$?
    [ "$rc" = 0 ] && break
    if [ "$rc" = 3 ]; then SKIP="$SKIP $TAG"; say "$TAG has nothing for $PLAT: trying the release before it"; continue; fi
    say "release $TAG listed but no route delivered it"; [ "$SOURCE" = never ] && { emit error "why=download"; exit 1; }
    break
  done
fi
if [ -f "$WORK/manifest.json" ]; then
  t1=$(now)
  archive=$(ls "$WORK"/*.tar.* | head -1)
  sumcheck "$WORK" "$(basename "$archive")" || { say "checksum mismatch"; emit error "why=checksum"; exit 1; }
  say "downloaded by $ROUTE: $(basename "$archive"), $(du -h "$archive" | cut -f1), $(secs "$t0" "$t1") s"
  apt_runtime "$WORK/manifest.json"
  t2=$(now); install_tree "$archive"
  say "unpacked into $KG ($(du -sh "$KG" | cut -f1)) in $(secs "$t2" "$(now)") s"
  how=release
elif [ "$SOURCE" = never ] || { [ "$OS" = Darwin ] && [ "$SOURCE" != always ]; }; then
  [ -n "$PLAT" ] || say "the releases are Linux x86_64 and macOS arm64; this machine is $OS $ARCH"
  [ "$OS" = Darwin ] && say "a Mac build from source is --source (.github/mac/build.sh, the Homebrew formulas in .github/mac/brew-deps.txt, an hour or more)"
  say "no release${PLAT:+ for $PLAT} at or before ${COMMIT:0:12} of $REPO reachable from here, and --no-source: stopping"
  emit error "why=no release"; exit 1
else
  source_build; how=source; TAG=source-$(git -C "$CLONE" rev-parse --short=12 HEAD)
fi
say "installed $TAG from the $how in $(secs "$t0" "$(now)") s"
write_env
self_check
emit installed "tag=$TAG" "from=$how" "route=${ROUTE:-source}" "dest=$KG" "env=$ENVF"
