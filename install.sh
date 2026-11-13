#!/bin/bash
# install.sh [--commit SHA] [--dest DIR] [--env-file FILE] [--no-source | --source] [--no-apt] [--quick] [--json] [--which]
#   Install this KiCad (the Braid build, 10.99) on Linux from its GitHub release: no compile.
#
# From a clone of this repo it installs the release built from the checked-out commit, or, when that
# commit has none, the newest release whose commit is an ancestor of it (it says which it picked).
# --commit SHA asks for that commit instead (same rule). Releases are `build-<sha12>`, made by
# .github/workflows/linux-build.yml on every push to gs-patches and linux-build.
#
# What lands in DEST/kicad-gs (DEST: --dest, else $SETUP_KICAD_DEST, $KICAD_GS_DEST, ~/.local/kicad-gs):
#   kicad-cli      the cli (pcb route-field, pcb braid, api-server, every stock verb)
#   kicad-python   Python 3.12 with kipy, the IPC API client built from this commit's protos.
#                  There is no `pcbnew` module: upstream removed the SWIG bindings; kipy is the way in.
#   env.sh         sourced, it sets PATH, KICAD_CLI, KICAD11_CLI, KIPY_PYTHON
# and DEST/env.sh (or --env-file FILE): the same exports as plain lines, printed at the end too.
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
# runs (cli, kicad-python, no pcbnew, kipy, a sheet, the API round trip, a route-field job);
# --quick checks only the cli and kipy's import. --which says which release it would install, and
# stops (any OS).
#
# macOS: installs nothing. It reports the KiCad Braid build it finds (KICAD11_CLI, this clone's
# build/, or ~/tools/vendor/kicad/build); building it is the recipe in ~/tools/docs/kicad-11-pin.md.
set -euo pipefail

CLONE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
COMMIT=""; DEST=${SETUP_KICAD_DEST:-${KICAD_GS_DEST:-$HOME/.local/kicad-gs}}; ENVF=""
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
now() { date +%s.%N 2>/dev/null || date +%s; }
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

if [ "$(uname -s)" = Darwin ] && [ "$WHICH" = 0 ]; then
  say "macOS: nothing to install (the release is Linux x86_64). The KiCad Braid app is built by ~/tools/docs/kicad-11-pin.md."
  for c in "${KICAD11_CLI:-}" "$CLONE/build/kicad/KiCad.app/Contents/MacOS/kicad-cli" "$HOME/tools/vendor/kicad/build/kicad/KiCad.app/Contents/MacOS/kicad-cli"; do
    if [ -n "$c" ] && [ -x "$c" ]; then
      say "found: $c ($("$c" version 2>/dev/null | tail -1))"
      "$c" pcb --help 2>&1 | grep -q route-field && say "  pcb route-field: yes" || say "  pcb route-field: no (an older build; rebuild from gs-patches)"
      emit macos "cli=$c"; exit 0
    fi
  done
  say "no KiCad Braid build found here"; emit macos "cli="; exit 0
fi

mkdir -p "$DEST"; DEST=$(cd "$DEST" && pwd)
ENVF=${ENVF:-$DEST/env.sh}
KG=$DEST/kicad-gs
CLI=$KG/kicad-cli
ARCH=$(uname -m)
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
TAG=""; RSHA=""; PICK=""
pick_release() {
  [ -n "$COMMIT" ] || return 1
  local want=build-${COMMIT:0:12}
  if api "releases/tags/$want" "$WORK/release.json" 2>/dev/null; then
    TAG=$want; RSHA=$(J "$WORK/release.json" 'd["target_commitish"]'); PICK="built from that very commit"; return 0
  fi
  api "releases?per_page=40" "$WORK/releases.json" 2>/dev/null || {
    # no listing (the browser route only): the exact tag or nothing
    curl -fsSL -m 30 -o /dev/null "https://github.com/$REPO/releases/download/$want/SHA256SUMS" 2>/dev/null || return 1
    TAG=$want; RSHA=$COMMIT; PICK="built from that very commit (browser URL)"; return 0; }
  local tag sha
  while read -r tag sha; do
    case "$tag" in build-*) ;; *) continue ;; esac
    if git -C "$CLONE" cat-file -e "$sha^{commit}" 2>/dev/null && git -C "$CLONE" cat-file -e "$COMMIT^{commit}" 2>/dev/null; then
      git -C "$CLONE" merge-base --is-ancestor "$sha" "$COMMIT" || continue
    else
      api "compare/$sha...$COMMIT" "$WORK/cmp.json" 2>/dev/null || continue
      case "$(J "$WORK/cmp.json" 'd["status"]')" in ahead|identical) ;; *) continue ;; esac
    fi
    TAG=$tag; RSHA=$sha
    PICK="the newest release at or before ${COMMIT:0:12} ($(( $(git -C "$CLONE" rev-list --count "$sha..$COMMIT" 2>/dev/null || echo 0) )) commits back; that commit has no release)"
    api "releases/tags/$TAG" "$WORK/release.json" 2>/dev/null || true
    return 0
  done < <(python3 -c 'import json,sys
for r in sorted(json.load(open(sys.argv[1])), key=lambda r: r["created_at"], reverse=True):
    print(r["tag_name"], r["target_commitish"])' "$WORK/releases.json")
  return 1
}

# ---- download (into WORK: manifest.json, SHA256SUMS, one archive)
ROUTE=""
pick_archive() { python3 -c 'import json,sys; m=json.load(open(sys.argv[1])); print(m["archives"][0 if sys.argv[2]=="1" else 1])' "$WORK/manifest.json" "$1"; }
fetch_gh() {
  have_gh || return 1
  ROUTE="gh release download"
  GH_TOKEN=${TOKEN:-${GH_TOKEN:-}} gh release download "$TAG" -R "$REPO" -D "$WORK" --clobber -p manifest.json -p SHA256SUMS 2>/dev/null || return 1
  GH_TOKEN=${TOKEN:-${GH_TOKEN:-}} gh release download "$TAG" -R "$REPO" -D "$WORK" --clobber -p "$(pick_archive "$1")" || return 1
}
fetch_api() {
  if [ -n "$TOKEN" ]; then ROUTE="GitHub REST API, token from the environment"
  else ROUTE="GitHub REST API, no token (https_proxy=${https_proxy:-${HTTPS_PROXY:-none}})"; fi
  [ -s "$WORK/release.json" ] || curl -fsSL ${AUTH[@]+"${AUTH[@]}"} -H "Accept: application/vnd.github+json" "$API/releases/tags/$TAG" -o "$WORK/release.json" || return 1
  asset() { python3 -c 'import json,sys; print({a["name"]: a["id"] for a in json.load(open(sys.argv[1]))["assets"]}[sys.argv[2]])' "$WORK/release.json" "$1"; }
  local name id
  for name in manifest.json SHA256SUMS; do
    id=$(asset "$name") || return 1
    curl -fsSL ${AUTH[@]+"${AUTH[@]}"} -H "Accept: application/octet-stream" "$API/releases/assets/$id" -o "$WORK/$name" || return 1
  done
  name=$(pick_archive "$1"); id=$(asset "$name") || return 1
  curl -fSL --progress-bar ${AUTH[@]+"${AUTH[@]}"} -H "Accept: application/octet-stream" "$API/releases/assets/$id" -o "$WORK/$name" || return 1
}
fetch_browser() {
  local base=https://github.com/$REPO/releases/download/$TAG
  ROUTE="browser URL $base/"
  curl -fsSL "$base/manifest.json" -o "$WORK/manifest.json" || return 1
  curl -fsSL "$base/SHA256SUMS" -o "$WORK/SHA256SUMS" || return 1
  curl -fSL --progress-bar "$base/$(pick_archive "$1")" -o "$WORK/$(pick_archive "$1")" || return 1
}
fetch_release() {
  local r
  for r in fetch_gh fetch_api fetch_browser; do
    if "$r" "$1"; then return 0; fi
    [ -n "$ROUTE" ] && say "no download by $ROUTE"
    ROUTE=""
    rm -f "$WORK"/manifest.json "$WORK"/SHA256SUMS "$WORK"/*.tar.*
  done
  return 1
}

install_tree() {  # ARCHIVE: unpacked beside, swapped in once whole
  local new=$DEST/.new
  rm -rf "${new:?}"; mkdir -p "$new"
  case "$1" in *.zst) zstd -dc "$1" | tar -xf - -C "$new" ;; *) tar -xzf "$1" -C "$new" ;; esac
  rm -rf "${KG:?}"; mv "$new/kicad-gs" "$KG"; rm -rf "${new:?}"
  cp "$KG/manifest.json" "$DEST/manifest.json"
}

apt_runtime() {
  [ "$APT" = 1 ] || { say "apt: skipped (--no-apt); the bundled libraries carry it"; return 0; }
  . /etc/os-release 2>/dev/null || true
  case " ${ID:-} ${ID_LIKE:-} " in *" debian "*|*" ubuntu "*) ;; *) say "apt: not Debian/Ubuntu; the bundled libraries carry it"; return 0 ;; esac
  local sudo=""
  if [ "$(id -u)" != 0 ]; then sudo -n true 2>/dev/null && sudo="sudo -n" || { say "apt: not root and no passwordless sudo; skipped"; return 0; }; fi
  local missing
  missing=$(J "$1" '"\n".join(d["apt_runtime"])' | while read -r p; do dpkg-query -W -f='${Status}' "$p" 2>/dev/null | grep -q "ok installed" || echo "$p"; done | tr '\n' ' ')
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
  say "no release at or before ${COMMIT:0:12} reachable from here"; emit which "tag="; exit 1
fi
t0=$(now)
ZST=0; command -v zstd > /dev/null && ZST=1
how=""
if [ "$SOURCE" != always ] && [ "$ARCH" = x86_64 ] && pick_release; then
  say "release: $TAG, $PICK"
  if [ -f "$DEST/manifest.json" ] && grep -q "\"sha\": \"$RSHA\"" "$DEST/manifest.json" && "$CLI" version > /dev/null 2>&1; then
    say "already installed: $TAG at $KG ($("$CLI" version | tail -1)); nothing to do"
    write_env
    emit unchanged "tag=$TAG" "dest=$KG" "env=$ENVF"
    exit 0
  fi
  fetch_release "$ZST" || { say "release $TAG listed but no route delivered it"; [ "$SOURCE" = never ] && { emit error "why=download"; exit 1; }; }
fi
if [ -f "$WORK/manifest.json" ]; then
  t1=$(now)
  archive=$(ls "$WORK"/*.tar.* | head -1)
  (cd "$WORK" && grep -F "$(basename "$archive")" SHA256SUMS | sha256sum -c --quiet -) || { say "checksum mismatch"; emit error "why=checksum"; exit 1; }
  say "downloaded by $ROUTE: $(basename "$archive"), $(du -h "$archive" | cut -f1), $(secs "$t0" "$t1") s"
  apt_runtime "$WORK/manifest.json"
  t2=$(now); install_tree "$archive"
  say "unpacked into $KG ($(du -sh "$KG" | cut -f1)) in $(secs "$t2" "$(now)") s"
  how=release
elif [ "$SOURCE" = never ]; then
  [ "$ARCH" = x86_64 ] || say "the releases are x86_64; this machine is $ARCH"
  say "no release at or before ${COMMIT:0:12} of $REPO reachable from here, and --no-source: stopping"
  emit error "why=no release"; exit 1
else
  source_build; how=source; TAG=source-$(git -C "$CLONE" rev-parse --short=12 HEAD)
fi
say "installed $TAG from the $how in $(secs "$t0" "$(now)") s"
write_env
self_check
emit installed "tag=$TAG" "from=$how" "route=${ROUTE:-source}" "dest=$KG" "env=$ENVF"
