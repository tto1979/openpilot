#!/usr/bin/env bash
# TOP: put release branches verified on one repo (tto1979, where remote_release.sh pushes) on another (ct921, the
# one users install from), with their installers and the driving model list.
#
#   tools/release/mirror_release.sh FROM TO [BRANCH...]
#
# Force-pushes each BRANCH to TO as it is on FROM, then puts each one's installer on TO's gh-pages
# (publish_installers.sh), filled in from the generic installer on FROM's gh-pages so that it clones from TO.
# Devices installed from TO update from TO: mirror every release meant for them.
# FROM's models branch (the driving model list, top/selfdrive/modeld/driving_models.py) goes along too: devices
# fetch the list from the repo they were installed from. With no BRANCH, only the list is mirrored.
set -euo pipefail

usage="usage: $0 FROM TO [BRANCH...]"
[ $# -ge 2 ] || { echo "$usage" >&2; exit 2; }
FROM="$1"
TO="$2"
shift 2
HERE="$(cd "$(dirname "$0")" && pwd)"
# TOP (B-94): release branch names, as remote_release.sh push takes them (release_names.py): also not .nojekyll,
# main-..., a name installer.cc migrates, or one longer than the installer has room for
if [ $# -gt 0 ]; then
  python3 "$HERE/release_names.py" "$@"
fi
cd "$HERE/../.."
scratch="$(mktemp -d)"
cleanup() {
  git for-each-ref --format='%(refname)' refs/top-mirror/ | while read -r ref; do git update-ref -d "$ref"; done
  rm -rf "$scratch"
}
trap cleanup EXIT

# everything is checked before anything is pushed
push=()
if [ $# -gt 0 ]; then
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
  for branch in "$@"; do
    echo "$branch: $(git rev-parse --short "refs/top-mirror/$branch") $(git log -1 --format=%s "refs/top-mirror/$branch")"
    push+=("+refs/top-mirror/$branch:refs/heads/$branch")
  done
fi
if git fetch -q "$FROM" "+refs/heads/models:refs/top-mirror/models" 2>/dev/null; then
  echo "models: $(git rev-parse --short refs/top-mirror/models) (driving model list)"
  push+=("+refs/top-mirror/models:refs/heads/models")
elif [ $# -eq 0 ]; then
  echo "$FROM has no models branch, nothing to mirror" >&2
  exit 1
fi
git push "$TO" "${push[@]}"
if [ $# -gt 0 ]; then
  "$HERE/publish_installers.sh" -g "$scratch/installer_openpilot" "$TO" "$@"
fi
