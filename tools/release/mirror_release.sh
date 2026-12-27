#!/usr/bin/env bash
# TOP: put release branches verified on one repo (tto1979, where remote_release.sh pushes) on another (ct921, the
# one users install from), with their installers and the data branches.
#
#   tools/release/mirror_release.sh FROM TO [BRANCH...]
#
# Force-pushes each BRANCH to TO as it is on FROM, with each one's installer on TO's gh-pages
# (publish_installers.sh), filled in from the generic installer on FROM's gh-pages so that it clones from TO.
# Everything is made first, then pushed in one atomic push: all of it lands, or none (TOP, B-89). None too if a branch
# of TO's changed since it was looked at.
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

# TO's branches before anything is checked: only what's looked at here is overwritten. Another push meanwhile (a development
# branch under a release's name, a newer list) was, unseen
if ! theirs="$(git ls-remote --heads "$TO")"; then
  echo "can't list $TO's branches" >&2
  exit 1
fi

# everything is checked before anything is pushed
push=()
leases=()
# put REF on TO's BRANCH, over what it has now (nothing: over nothing). Without a "+", which would push whatever it has by then
add_push() {
  push+=("$1:refs/heads/$2")
  leases+=("--force-with-lease=refs/heads/$2:$(awk -v ref="refs/heads/$2" '$2 == ref {print $1}' <<< "$theirs")")
}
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
    echo "$FROM has no generic installer on gh-pages: push a release built from main-0.11.3-dev or later there first" >&2
    exit 1
  fi
  git cat-file blob "$refs/gh-pages:installer_openpilot" > "$scratch/installer_openpilot"
  # as remote_release.sh push checks its build (check_release.py): a finished prebuilt, and over a prebuilt only. What FROM's
  # branch held was taken for one: overwritten there with something else (a development branch), users got that
  for branch in "$@"; do
    if ! python3 "$HERE/check_release.py" --remote "$TO" "$branch" "$refs/$branch"; then
      echo "$FROM's $branch isn't a release that can go to $TO (above): nothing pushed" >&2
      exit 1
    fi
    echo "$branch: $(git rev-parse --short "$refs/$branch") $(git log -1 --format=%s "$refs/$branch")"
    add_push "$refs/$branch" "$branch"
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
  # checked as devices check them: what they wouldn't take isn't published
  if [ "$data" = models ]; then
    # and TO's list now: one that takes all of its models from this modeld's devices isn't either. (No branch is named _there)
    replaced="$scratch/driving_models.json"
    : > "$replaced"
    if grep -q "[[:space:]]refs/heads/models$" <<< "$theirs"; then
      if ! git fetch -q "$TO" "+refs/heads/models:$refs/_there/models"; then
        echo "can't fetch $TO's models branch: nothing pushed" >&2
        exit 1
      fi
      git cat-file blob "$refs/_there/models:driving_models.json" > "$replaced" 2>/dev/null || true  # nothing usable there: nothing lost
    fi
    if ! about="$(git cat-file blob "$refs/models:driving_models.json" | python3 -I top/selfdrive/modeld/model_list.py "$replaced")"; then
      echo "$FROM's models branch has no driving model list that can be used (above): nothing pushed" >&2
      exit 1
    fi
  fi
  if [ "$data" = tw-limits ]; then
    # and its date, to see whether newer files should go there first (by hand, every month or two)
    if ! about="$(git cat-file blob "$refs/tw-limits:tw_limits.json.gz" | python3 -I top/mapd/tw_limits/check.py)"; then
      echo "$FROM's tw-limits branch has no speed limits that can be used (above): nothing pushed" >&2
      exit 1
    fi
  fi
  echo "$data: $(git rev-parse --short "$refs/$data") ($about)"
  add_push "$refs/$data" "$data"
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
git push --atomic "${leases[@]}" "$TO" "${push[@]}"
url="$(git config --get "remote.$TO.url" 2>/dev/null || echo "$TO")"
if [ $# -gt 0 ] && [[ "$url" =~ github\.com[:/]([^/]+)/([^/.]+)(\.git)?$ ]]; then
  for branch in "$@"; do
    echo "Install URL (comma three on AGNOS 14+): ${BASH_REMATCH[1],,}.github.io/${BASH_REMATCH[2]}/$branch"
  done
fi
