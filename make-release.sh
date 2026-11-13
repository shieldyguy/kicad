#!/bin/bash
# make-release.sh [linux|mac|both] [BRANCH] — ask GitHub to build the release for a branch's tip
#
# Nothing builds on a push: a cold build is hours. This starts the Linux and/or macOS build
# (workflows linux-build.yml, mac-build.yml) for BRANCH (default: the current branch, which must be
# pushed), and prints how to watch it. The result is the release build-<first 12 of the sha>, which
# ./install.sh installs. Needs a logged-in gh.
set -euo pipefail
what=${1:-both}
branch=${2:-$(git rev-parse --abbrev-ref HEAD)}
repo=$(git config --get remote.origin.url | sed -E 's#(git@github.com:|https://github.com/)##; s#\.git$##')
local_sha=$(git rev-parse "$branch")
remote_sha=$(git ls-remote origin "refs/heads/$branch" | cut -f1)
[ "$local_sha" = "$remote_sha" ] || { echo "push $branch first: origin has ${remote_sha:-nothing}, here is $local_sha" >&2; exit 1; }
case "$what" in linux) flows="linux-build.yml";; mac) flows="mac-build.yml";; both) flows="linux-build.yml mac-build.yml";;
  *) echo "usage: make-release.sh [linux|mac|both] [BRANCH]" >&2; exit 2;; esac
for f in $flows; do gh workflow run "$f" --repo "$repo" --ref "$branch"; done
echo "building build-${local_sha:0:12} from $branch ($what); watch: gh run list --repo $repo --limit 4"
