#!/usr/bin/env bash
# TOP: put release branches verified on one repo (tto1979, where remote_release.sh pushes) on another (ct921, the
# one users install from), with their installers and the data branches.
#
#   tools/release/mirror_release.sh FROM TO [BRANCH...]
#
# Force-pushes each BRANCH to TO as it is on FROM, with each one's installer on TO's gh-pages
# (publish_installers.sh), filled in from the generic installer on FROM's gh-pages so that it clones from TO.
# Everything is made first, then pushed in one atomic push: all of it lands, or none (TOP, B-89).
# Devices installed from TO update from TO: mirror every release meant for them.
# FROM's data branches go along too, devices read them from the repo they were installed from: models (the driving
# model list, top/selfdrive/modeld/driving_models.py) and tw-limits (Taiwan's provincial highways' speed limits,
# top/mapd/tw_limits/sources.py). With no BRANCH, only they are mirrored.
set -euo pipefail

DATA_BRANCHES=(models tw-limits)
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
# TOP (B-96): this run's own refs. All of refs/top-mirror/ was used and deleted at the end, another mirror's in the
# middle of its run too: it then pushed whatever its refs had become, or failed
refs="refs/top-mirror/$(basename "$scratch")"
cleanup() {
  git for-each-ref --format='%(refname)' "$refs/" | while read -r ref; do git update-ref -d "$ref"; done
  rm -rf "$scratch"
}
trap cleanup EXIT

# everything is checked before anything is pushed
push=()
if [ $# -gt 0 ]; then
  fetch=()
  for branch in "$@"; do
    fetch+=("+refs/heads/$branch:$refs/$branch")
  done
  if ! git fetch -q "$FROM" "${fetch[@]}"; then
    echo "$FROM doesn't have all of: $*" >&2
    exit 1
  fi
  if ! git fetch -q "$FROM" "+refs/heads/gh-pages:$refs/gh-pages" 2>/dev/null ||
     ! git cat-file -e "$refs/gh-pages:installer_openpilot" 2>/dev/null; then
    echo "$FROM has no generic installer on gh-pages: push a main-0.11.3-dev release there first" >&2
    exit 1
  fi
  git cat-file blob "$refs/gh-pages:installer_openpilot" > "$scratch/installer_openpilot"
  for branch in "$@"; do
    echo "$branch: $(git rev-parse --short "$refs/$branch") $(git log -1 --format=%s "$refs/$branch")"
    push+=("+$refs/$branch:refs/heads/$branch")
  done
fi
# TOP (B-92): a data branch FROM has but that can't be fetched stops it. A failed fetch was taken for no branch: the
# branches were pushed without it, the public model list left behind, and it said nothing
for data in "${DATA_BRANCHES[@]}"; do
  if ! found="$(git ls-remote --heads "$FROM" "refs/heads/$data")"; then
    echo "can't list $FROM's branches" >&2
    exit 1
  fi
  [ -n "$found" ] || continue
  if ! git fetch -q "$FROM" "+refs/heads/$data:$refs/$data"; then
    echo "$FROM has a $data branch that can't be fetched: nothing pushed" >&2
    exit 1
  fi
  about="driving model list"
  if [ "$data" = tw-limits ]; then
    # its date, to see whether newer files should go there first (by hand, every month or two); data that devices
    # couldn't read isn't published
    if ! about="$(git cat-file blob "$refs/tw-limits:tw_limits.json.gz" | python3 -c '
import datetime, gzip, json, sys
group = json.loads(gzip.decompress(sys.stdin.buffer.read()))["provincial"]
days = (datetime.date.today() - datetime.date.fromisoformat(group["date"])).days
old = f", {days} days old: put newer files on that branch first (its README)" if days > 60 else ""
print("speed limits of provincial highways, {}, {} signs{}".format(group["date"], int(group["count"]), old))')"; then
      echo "$FROM's tw-limits branch has no speed limits that can be read: nothing pushed" >&2
      exit 1
    fi
  fi
  echo "$data: $(git rev-parse --short "$refs/$data") ($about)"
  push+=("+$refs/$data:refs/heads/$data")
done
if [ ${#push[@]} -eq 0 ]; then
  echo "$FROM has none of the data branches (${DATA_BRANCHES[*]}), nothing to mirror" >&2
  exit 1
fi
# TOP (B-89): the installers and gh-pages' commit are made before anything is pushed, and go in the same atomic push
# as the branches. The branches went first, alone, then publish_installers.sh: when it failed (a branch name the
# installer has no room for, no git identity for gh-pages' commit, a push refused), the public branches were new and
# their installers missing or old. gh-pages isn't forced: if TO's moved meanwhile, nothing is pushed
if [ $# -gt 0 ]; then
  if ! git var GIT_COMMITTER_IDENT > /dev/null; then
    echo "no git identity for gh-pages' commit (user.name, user.email): nothing pushed" >&2
    exit 1
  fi
  "$HERE/publish_installers.sh" -g "$scratch/installer_openpilot" -o "$scratch/pages" "$TO" "$@"
  pages="$(cat "$scratch/pages")"
  if [ -n "$pages" ]; then
    push+=("$pages:refs/heads/gh-pages")
  fi
fi
git push --atomic "$TO" "${push[@]}"
url="$(git config --get "remote.$TO.url" 2>/dev/null || echo "$TO")"
if [ $# -gt 0 ] && [[ "$url" =~ github\.com[:/]([^/]+)/([^/.]+)(\.git)?$ ]]; then
  for branch in "$@"; do
    echo "Install URL (comma three on AGNOS 14+): ${BASH_REMATCH[1],,}.github.io/${BASH_REMATCH[2]}/$branch"
  done
fi
