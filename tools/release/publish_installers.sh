#!/usr/bin/env bash
# TOP: put an installer for each BRANCH on REMOTE's gh-pages, where GitHub Pages serves it as
# https://<owner>.github.io/<repo>/<branch>. A comma three on AGNOS 14+ can't use installer.comma.ai's,
# which no longer knows a comma three. Each installer clones its branch from REMOTE.
#
#   tools/release/publish_installers.sh [-g GENERIC] [-o COMMIT_FILE] REMOTE BRANCH...
#
# Every branch's installer is filled in (make_installer.py) from one generic installer_openpilot, kept on
# gh-pages next to them; -g replaces it with a new one. It comes from a release build of main-0.11.3-dev or later
# (build_release.sh, remote_release.sh push): that tree's installer needs no libzmq and draws on the CPU,
# like comma's own for AGNOS 14+, so it runs on any AGNOS from 14 on, whichever branch it installs.
# An installer built from main-0.11.2 wouldn't start on AGNOS 20, which has no libzmq.
#
# REMOTE is a remote's name or URL. What's on gh-pages for other branches is kept. Nothing is checked
# out: the commit is built in a scratch index on top of REMOTE's gh-pages. With -o it isn't pushed: its id goes to
# COMMIT_FILE (nothing, when gh-pages already has these installers), for mirror_release.sh to push with its branches.
set -euo pipefail

usage="usage: $0 [-g GENERIC] [-o COMMIT_FILE] REMOTE BRANCH..."
GENERIC=""
COMMIT_FILE=""
while getopts g:o: opt; do
  case "$opt" in
    g) GENERIC="$(realpath "$OPTARG")" ;;
    o) COMMIT_FILE="$(realpath -m "$OPTARG")" ;;
    *) echo "$usage" >&2; exit 2 ;;
  esac
done
shift $((OPTIND - 1))
[ $# -ge 2 ] || { echo "$usage" >&2; exit 2; }
REMOTE="$1"
shift
HERE="$(cd "$(dirname "$0")" && pwd)"
# TOP (B-94): names that can have an installer (release_names.py): not gh-pages (an installer cloning the pages), not
# .nojekyll (it replaced the file that keeps Pages from Jekyll, which hides dotfiles) nor installer_openpilot (the
# generic one), not models or a name installer.cc migrates. Only installer_openpilot was refused
python3 "$HERE/release_names.py" --installer "$@"
cd "$HERE/../.."
# the remote's URL as configured: get-url applies this machine's insteadOf rewrites, which the device doesn't have
url="$(git config --get "remote.$REMOTE.url" 2>/dev/null || echo "$REMOTE")"

scratch="$(mktemp -d)"
# TOP (B-96): REMOTE's gh-pages in this run's own ref, not FETCH_HEAD: a fetch elsewhere in the repo (another publish,
# a mirror) meanwhile changed it, and the commit was built on that repo's gh-pages
pages_ref="refs/top-publish/$(basename "$scratch")/gh-pages"
trap 'git update-ref -d "$pages_ref" 2>/dev/null; rm -rf "$scratch"' EXIT
export GIT_INDEX_FILE="$scratch/index"

# TOP (B-92): a gh-pages REMOTE has but that can't be fetched stops it. A failed fetch was taken for no gh-pages: a
# new one was started without the other branches' installers (and refused as not a fast-forward, at best)
if ! pages="$(git ls-remote --heads "$REMOTE" refs/heads/gh-pages)"; then
  echo "can't list $url's branches" >&2
  exit 1
fi
parent=""
if [ -n "$pages" ]; then
  if ! git fetch -q "$REMOTE" "+refs/heads/gh-pages:$pages_ref"; then
    echo "$url has a gh-pages that can't be fetched" >&2
    exit 1
  fi
  parent="$(git rev-parse "$pages_ref")"
  git read-tree "$parent"
fi

if [ -n "$GENERIC" ]; then
  git update-index --add --cacheinfo "100755,$(git hash-object -w "$GENERIC"),installer_openpilot"
elif [ -n "$parent" ] && git cat-file -e "$parent:installer_openpilot" 2>/dev/null; then
  GENERIC="$scratch/installer_openpilot"
  git cat-file blob "$parent:installer_openpilot" > "$GENERIC"
else
  echo "$url has no generic installer on gh-pages yet: push a release built from main-0.11.3-dev or later first, it brings one" >&2
  exit 1
fi

# TOP: an installer clones its branch from REMOTE. Not checked with -o: the branches go there with it
if [ -z "$COMMIT_FILE" ]; then
  for branch in "$@"; do
    if ! git ls-remote --exit-code --heads "$REMOTE" "refs/heads/$branch" > /dev/null; then
      echo "warning: $url has no branch $branch: its installer can't install it until it's there" >&2
    fi
  done
fi

python3 "$HERE/make_installer.py" "$GENERIC" "$scratch/site" "$@" --repo "$url"

empty="$(git hash-object -w --stdin < /dev/null)"
git update-index --add --cacheinfo "100644,$empty,.nojekyll"  # serve files as they are
for branch in "$@"; do
  git update-index --add --cacheinfo "100755,$(git hash-object -w "$scratch/site/$branch"),$branch"
done

tree="$(git write-tree)"
commit=""
if [ -n "$parent" ] && [ "$tree" = "$(git rev-parse "$parent^{tree}")" ]; then
  echo "gh-pages already has these installers"
else
  parents=()
  if [ -n "$parent" ]; then
    parents=(-p "$parent")
  fi
  commit="$(git commit-tree "$tree" "${parents[@]}" -m "installers: $*")"
fi
if [ -n "$COMMIT_FILE" ]; then
  echo "$commit" > "$COMMIT_FILE"
  exit 0
fi
if [ -n "$commit" ]; then
  git push "$REMOTE" "$commit:refs/heads/gh-pages"
fi

if [[ "$url" =~ github\.com[:/]([^/]+)/([^/.]+)(\.git)?$ ]]; then
  for branch in "$@"; do
    echo "Install URL (comma three on AGNOS 14+): ${BASH_REMATCH[1],,}.github.io/${BASH_REMATCH[2]}/$branch"
  done
fi
