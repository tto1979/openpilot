#!/usr/bin/env bash
# TOP: put release branches verified on one repo (tto1979, where remote_release.sh pushes) on another (ct921, the
# one users install from), with their installers.
#
#   tools/release/mirror_release.sh FROM TO BRANCH...
#
# Force-pushes each BRANCH to TO as it is on FROM, then puts each one's installer on TO's gh-pages
# (publish_installers.sh), filled in from the generic installer on FROM's gh-pages so that it clones from TO.
# Devices installed from TO update from TO: mirror every release meant for them.
set -euo pipefail

usage="usage: $0 FROM TO BRANCH..."
[ $# -ge 3 ] || { echo "$usage" >&2; exit 2; }
FROM="$1"
TO="$2"
shift 2
for branch in "$@"; do
  if [[ ! "$branch" =~ ^[A-Za-z0-9._-]+$ ]] || [ "$branch" = gh-pages ] || [ "$branch" = installer_openpilot ]; then
    echo "$branch: not a release branch to mirror" >&2
    exit 1
  fi
done

HERE="$(cd "$(dirname "$0")" && pwd)"
cd "$HERE/../.."
scratch="$(mktemp -d)"
cleanup() {
  git for-each-ref --format='%(refname)' refs/top-mirror/ | while read -r ref; do git update-ref -d "$ref"; done
  rm -rf "$scratch"
}
trap cleanup EXIT

# everything is checked before anything is pushed
fetch=()
for branch in "$@"; do
  fetch+=("+refs/heads/$branch:refs/top-mirror/$branch")
done
if ! git fetch -q "$FROM" "${fetch[@]}"; then
  echo "$FROM doesn't have all of: $*" >&2
  exit 1
fi
if ! git fetch -q "$FROM" "+refs/heads/gh-pages:refs/top-mirror/gh-pages" 2>/dev/null ||
   ! git cat-file -e refs/top-mirror/gh-pages:installer_openpilot 2>/dev/null; then
  echo "$FROM has no generic installer on gh-pages: push a main-0.11.3-dev release there first" >&2
  exit 1
fi
git cat-file blob refs/top-mirror/gh-pages:installer_openpilot > "$scratch/installer_openpilot"

push=()
for branch in "$@"; do
  echo "$branch: $(git rev-parse --short "refs/top-mirror/$branch") $(git log -1 --format=%s "refs/top-mirror/$branch")"
  push+=("+refs/top-mirror/$branch:refs/heads/$branch")
done
git push "$TO" "${push[@]}"
"$HERE/publish_installers.sh" -g "$scratch/installer_openpilot" "$TO" "$@"
