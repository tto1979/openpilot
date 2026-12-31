#!/usr/bin/env bash
# Run from WSL: the comma device compiles the prebuilt release, WSL pushes it to GitHub.
#
#   DEVICE=comma@192.168.1.50 ./tools/release/remote_release.sh build
#     Clones/updates SRC_BRANCH on the device into /data/openpilot_source and builds the
#     prebuilt into /data/openpilot (replaces what the device currently runs), then
#     restarts openpilot so you can test the exact build before publishing.
#     The prebuilt runs on comma 3 / 3X / four whichever of them builds it. Its branch is named
#     after openpilot/common/version.h: TOP01100 for "0.11.0.0 DEV. - ..." (set RELEASE_BRANCH to override).
#     Its commit message ends with "Install URL:" and https://bit.ly/ct921_top01100 (set INSTALL_URL for another link),
#     and the topview (phone app) it goes with: top/TOPVIEW.
#     SRC_BRANCH defaults to this checkout's branch if SRC_REPO has it (main-1.0.0.2), else the one named
#     after openpilot/common/version.h (main-1.0.0.2 for "1.0.0.2 DEV. - ...", main-0.11.0 for "0.11.0.0 DEV. - ...").
#     The device has to be on the AGNOS the branch runs on: install the branch on it first.
#
#   DEVICE=comma@192.168.1.50 ./tools/release/remote_release.sh push
#     Fetches the build the device last finished (build_release.sh's /data/top_release_build) and force-pushes it to
#     the same branch name using WSL's GitHub credentials, once it's checked (tools/release/check_release.py): still
#     the device's branch, a prebuilt, a release branch name, and only over a prebuilt. Then it publishes the
#     branch's installer on PUSH_REMOTE's GitHub Pages:
#     https://<owner>.github.io/<repo>/<branch>, for a comma three on AGNOS 14+, where installer.comma.ai's
#     no longer knows it. It clones the branch from PUSH_REMOTE. A main-0.11.3-dev build also brings the
#     generic installer every branch's is filled in from (tools/release/publish_installers.sh).
#     GitHub Pages has to be turned on for gh-pages, once.
#
#   RELEASE_BRANCH=TOP01030 ./tools/release/remote_release.sh installer
#     Publishes the installer of a branch already pushed, without building it again (no DEVICE needed).
#
#   ./tools/release/remote_release.sh script
#     Prints what build runs on the device. device_release.sh runs it there itself, without a computer.
#
#   ./tools/release/remote_release.sh publish TOP01130 TOP01120
#     After testing them from PUSH_REMOTE (tto1979), puts the branches on PUBLIC_REMOTE (ct921, the repo users
#     install from) as they are, with their installers on its GitHub Pages: tools/release/mirror_release.sh.
#     GitHub Pages has to be turned on for PUBLIC_REMOTE's gh-pages too, once. No DEVICE needed.
#     The data branches go along: models (the driving model list) and tw-limits (省道's speed limits, kept by hand on
#     PUSH_REMOTE's: its README). `publish` with no branch mirrors only them, after a new list or new speed limits.
set -euo pipefail

DEVICE="${DEVICE:-}"
need_device() { [ -n "$DEVICE" ] || { echo "set DEVICE, e.g. DEVICE=comma@192.168.1.50" >&2; exit 1; }; }
RELEASE_BRANCH="${RELEASE_BRANCH:-}"  # empty: build_release.sh names it after openpilot/common/version.h
SRC_REPO="${SRC_REPO:-https://github.com/tto1979/openpilot.git}"
PUSH_REMOTE="${PUSH_REMOTE:-git@github.com:tto1979/openpilot.git}"
PUBLIC_REMOTE="${PUBLIC_REMOTE:-git@github.com:ct921/openpilot.git}"

cd "$(dirname "${BASH_SOURCE[0]}")/../.."

# source branch: this checkout's, if SRC_REPO has it, else from its version: "1.0.0.2 DEV. - ..." -> main-1.0.0.2 if it has
# that, else its first three numbers, "0.11.0.0 DEV. - ..." -> main-0.11.0
VERSION_BRANCH=$(awk -F'"' '/COMMA_VERSION/{split($2,a," "); print "main-" a[1]}' openpilot/common/version.h)
if [ -z "${SRC_BRANCH:-}" ]; then
  for SRC_BRANCH in "$(git symbolic-ref --short -q HEAD || true)" "$VERSION_BRANCH" "$(cut -d . -f 1-3 <<< "$VERSION_BRANCH")"; do
    if [ -n "$SRC_BRANCH" ] && git ls-remote --exit-code --heads "$SRC_REPO" "refs/heads/$SRC_BRANCH" > /dev/null; then
      break
    fi
  done
fi
[ "${1:-}" = script ] || echo "source branch: $SRC_BRANCH"

check_names() {
  git check-ref-format --branch "$SRC_BRANCH" > /dev/null || { echo "SRC_BRANCH: not a branch name" >&2; exit 1; }
  if [ -n "$RELEASE_BRANCH" ]; then
    python3 tools/release/release_names.py "$RELEASE_BRANCH"
  fi
}

# TOP (B-97): the values go to the device's bash in the script it reads, quoted for it (printf %q), not in the ssh
# command line between single quotes: one with a ' in it (a branch name may have one, and ; $( ) too) ended the
# quote, and the rest ran in the device's shell
build_script() {
  printf 'SRC_BRANCH=%q RELEASE_BRANCH=%q INSTALL_URL=%q SRC_REPO=%q\n' "$SRC_BRANCH" "$RELEASE_BRANCH" "${INSTALL_URL:-}" "$SRC_REPO"
  cat <<'EOF'
source /etc/profile
set -ex

# AGNOS 20 has no git-lfs, though its ~/.gitconfig still names it for the LFS filter. Check out with that filter
# off (as updated.py does), then fill in the LFS files with the branch's own client, lfs.py, or with git-lfs
NOLFS=(-c filter.lfs.process= -c filter.lfs.required=false)
SRC=/data/openpilot_source
if [ ! -d "$SRC/.git" ]; then
  git "${NOLFS[@]}" clone -b "$SRC_BRANCH" "$SRC_REPO" "$SRC"
fi
cd "$SRC"
# TOP (B-88): SRC_REPO every time: cloned once, the source kept its first origin, and a build with another SRC_REPO
# built the old repo's branch (checked against the new one here)
git remote set-url origin "$SRC_REPO"
# TOP: without the submodules: by default fetch also gets the submodule commit of each new commit's pin, and one bad
# pin in history (4cf97dddc's opendbc, a mistyped hash) failed the build ("not our ref"). The submodule update below
# gets the built commit's own pins
git fetch --no-recurse-submodules origin "$SRC_BRANCH"
git "${NOLFS[@]}" checkout -f -B "$SRC_BRANCH" "origin/$SRC_BRANCH"
git clean -xdff
git submodule sync --recursive
git "${NOLFS[@]}" submodule update --init --recursive --force
git "${NOLFS[@]}" submodule foreach --recursive "git reset --hard && git clean -xdff"
# TOP: a prebuilt (a release branch, build_release.sh's prebuilt file at its root) isn't a source to build: say so here,
# before openpilot is stopped. It got as far as the build, after stopping it (run from a checkout of a release branch,
# SRC_BRANCH is that branch)
if [ -f prebuilt ]; then
  echo "$SRC_BRANCH is a prebuilt release, not a source branch: set SRC_BRANCH (main-1.0.0.2) or run from its checkout" >&2
  exit 3
fi
if [ -f lfs.py ]; then
  ./lfs.py pull
else
  git lfs version > /dev/null || { echo "git-lfs not found on device"; exit 1; }
  git lfs pull
fi

sudo systemctl stop comma
# TOP (B-90): push pushes the build recorded here once build_release.sh got through. main-0.11.3-dev's records it
# itself; another branch's (main-0.11.2) doesn't, so it's recorded here too, after it succeeded
rm -f /data/top_release_build
# TOP (B-91): and the generic installer of an earlier build: main-0.11.2's build_release.sh makes none
rm -rf /data/top_installer
RELEASE_BRANCH="$RELEASE_BRANCH" INSTALL_URL="$INSTALL_URL" PANDA_DEBUG_BUILD=1 ./tools/release/build_release.sh
BUILT_BRANCH="$(git -C /data/openpilot rev-parse --abbrev-ref HEAD)"
BUILT_COMMIT="$(git -C /data/openpilot rev-parse HEAD)"
echo "$BUILT_BRANCH $BUILT_COMMIT" > /data/top_release_build
sudo systemctl start comma
EOF
}

case "${1:-}" in
  build)
    need_device
    check_names
    BUILD_STATUS=0
    build_script | ssh "$DEVICE" "bash -s" || BUILD_STATUS=$?
    if [ "$BUILD_STATUS" -eq 3 ]; then
      echo "Not built (see above). openpilot on the device wasn't stopped." >&2
      exit 1
    elif [ "$BUILD_STATUS" -ne 0 ]; then
      echo "Build failed. openpilot on the device is stopped; fix and rerun 'build', or 'sudo reboot' the device."
      exit 1
    fi
    BUILT_BRANCH=$(ssh "$DEVICE" "cut -d ' ' -f 1 /data/top_release_build")
    echo "Build done ($BUILT_BRANCH), device is running the new build. After testing it, run: $0 push"
    ;;
  script)
    check_names
    build_script
    ;;
  push)
    need_device
    # TOP (B-90): what's pushed is the last build build_release.sh finished (/data/top_release_build: its branch and
    # commit), still the device's branch (not switched or updated since), a prebuilt, under a release branch name,
    # and only over a prebuilt. It pushed whatever the device's branch had, under whatever name it was given
    if ! BUILT="$(ssh "$DEVICE" "cat /data/top_release_build")" || [ -z "$BUILT" ]; then
      echo "$DEVICE has no finished build (build_release.sh writes /data/top_release_build last): run '$0 build'" >&2
      exit 1
    fi
    read -r BUILT_BRANCH BUILT_COMMIT <<< "$BUILT"
    if [ -n "$RELEASE_BRANCH" ] && [ "$RELEASE_BRANCH" != "$BUILT_BRANCH" ]; then
      echo "the device's last build is $BUILT_BRANCH, not $RELEASE_BRANCH" >&2
      exit 1
    fi
    RELEASE_BRANCH="$BUILT_BRANCH"
    python3 tools/release/release_names.py "$RELEASE_BRANCH"
    git fetch "$DEVICE:/data/openpilot" "+refs/heads/$RELEASE_BRANCH:refs/remotes/device/$RELEASE_BRANCH"
    FETCHED="$(git rev-parse "refs/remotes/device/$RELEASE_BRANCH")"
    if [ "$FETCHED" != "$BUILT_COMMIT" ]; then
      echo "the device's $RELEASE_BRANCH is $FETCHED, not the build ($BUILT_COMMIT): switched or updated since, build again" >&2
      exit 1
    fi
    # what's there before it's checked: pushed over that only, not over what someone pushed meanwhile
    if ! THERE="$(git ls-remote --heads "$PUSH_REMOTE" "refs/heads/$RELEASE_BRANCH")"; then
      echo "can't list $PUSH_REMOTE's branches" >&2
      exit 1
    fi
    python3 tools/release/check_release.py --remote "$PUSH_REMOTE" "$RELEASE_BRANCH" "$FETCHED"
    git push --force-with-lease="refs/heads/$RELEASE_BRANCH:${THERE%%[[:space:]]*}" "$PUSH_REMOTE" "$FETCHED:refs/heads/$RELEASE_BRANCH"
    if [[ "$PUSH_REMOTE" =~ github\.com[:/]([^/]+)/([^/.]+)(\.git)?$ ]]; then
      echo "Pushed: https://github.com/${BASH_REMATCH[1]}/${BASH_REMATCH[2]}/tree/$RELEASE_BRANCH"
      echo "Install URL: installer.comma.ai/${BASH_REMATCH[1]}/$RELEASE_BRANCH"
    fi
    # TOP: the branch's installer on GitHub Pages, with the generic one a main-0.11.3-dev build made. TOP (B-92): a
    # device without one (a main-0.11.2 build) leaves gh-pages' as it is; one it has but that doesn't come over (scp,
    # ssh) publishes nothing: that was taken for none, and the installer made from gh-pages' older one
    GENERIC="$(mktemp)"
    HAS_GENERIC=0
    ssh "$DEVICE" "test -f /data/top_installer/installer_openpilot" || HAS_GENERIC=$?
    # TOP (B-91): and checked again where it runs: one that can't start there (a build_release.sh that only noted it)
    # would become every branch's generic installer
    if [ "$HAS_GENERIC" -eq 0 ]; then
      if ! LIBS="$(ssh "$DEVICE" "ldd /data/top_installer/installer_openpilot" 2>&1)" || grep -q "not found" <<< "$LIBS"; then
        HAS_GENERIC=2
        echo "Installer not published: the device's generic installer can't start there (ldd): $LIBS" >&2
      fi
    fi
    if [ "$HAS_GENERIC" -eq 0 ]; then
      if scp -q "$DEVICE:/data/top_installer/installer_openpilot" "$GENERIC"; then
        ./tools/release/publish_installers.sh -g "$GENERIC" "$PUSH_REMOTE" "$RELEASE_BRANCH" || echo "Installer not published, see above"
      else
        echo "Installer not published: couldn't copy the device's generic installer. Run '$0 push' again" >&2
      fi
    elif [ "$HAS_GENERIC" -eq 1 ]; then
      ./tools/release/publish_installers.sh "$PUSH_REMOTE" "$RELEASE_BRANCH" || echo "Installer not published, see above"
    elif [ "$HAS_GENERIC" -ne 2 ]; then
      echo "Installer not published: couldn't ask $DEVICE for its generic installer. Run '$0 push' again" >&2
    fi
    rm -f "$GENERIC"
    ;;
  publish)
    shift
    ./tools/release/mirror_release.sh "$PUSH_REMOTE" "$PUBLIC_REMOTE" "$@"
    ;;
  installer)
    [ -n "$RELEASE_BRANCH" ] || { echo "set RELEASE_BRANCH, e.g. RELEASE_BRANCH=TOP01030" >&2; exit 1; }
    ./tools/release/publish_installers.sh "$PUSH_REMOTE" "$RELEASE_BRANCH"
    ;;
  *)
    echo "usage: DEVICE=comma@<device-ip> $0 build|push, RELEASE_BRANCH=<branch> $0 installer, or $0 publish [<branch>...]"
    exit 1
    ;;
esac
