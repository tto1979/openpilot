#!/usr/bin/env bash
# Run from WSL: the comma device compiles the prebuilt release, WSL pushes it to GitHub.
#
#   DEVICE=comma@192.168.1.50 ./tools/release/remote_release.sh build
#     Clones/updates SRC_BRANCH on the device into /data/openpilot_source and builds the
#     prebuilt into /data/openpilot (replaces what the device currently runs), then
#     restarts openpilot so you can test the exact build before publishing.
#     The prebuilt runs on comma 3 / 3X / four whichever of them builds it. Its branch is named
#     after openpilot/common/version.h: TOP01100 for "0.11.0.0 DEV. - ..." (set RELEASE_BRANCH to override).
#     Its commit message ends with "Install URL:" and https://bit.ly/top01100 (set INSTALL_URL for another link).
#     SRC_BRANCH defaults to this checkout's branch if SRC_REPO has it (main-0.11.3-dev), else the one named
#     after openpilot/common/version.h (main-0.11.0 for "0.11.0.0 DEV. - ...").
#     The device has to be on the AGNOS the branch runs on: install the branch on it first.
#
#   DEVICE=comma@192.168.1.50 ./tools/release/remote_release.sh push
#     Fetches the built commit from the device and force-pushes it to the same branch
#     name using WSL's GitHub credentials, then publishes the branch's installer on PUSH_REMOTE's GitHub Pages:
#     https://<owner>.github.io/<repo>/<branch>, for a comma three on AGNOS 14+, where installer.comma.ai's
#     no longer knows it. It clones the branch from PUSH_REMOTE. A main-0.11.3-dev build also brings the
#     generic installer every branch's is filled in from (tools/release/publish_installers.sh).
#     GitHub Pages has to be turned on for gh-pages, once.
#
#   RELEASE_BRANCH=TOP01030 ./tools/release/remote_release.sh installer
#     Publishes the installer of a branch already pushed, without building it again (no DEVICE needed).
#
#   ./tools/release/remote_release.sh publish TOP01130 TOP01120
#     After testing them from PUSH_REMOTE (tto1979), puts the branches on PUBLIC_REMOTE (ct921, the repo users
#     install from) as they are, with their installers on its GitHub Pages: tools/release/mirror_release.sh.
#     GitHub Pages has to be turned on for PUBLIC_REMOTE's gh-pages too, once. No DEVICE needed.
#     The models branch (the driving model list) goes along; `publish` with no branch mirrors only the list.
set -euo pipefail

DEVICE="${DEVICE:-}"
need_device() { [ -n "$DEVICE" ] || { echo "set DEVICE, e.g. DEVICE=comma@192.168.1.50" >&2; exit 1; }; }
RELEASE_BRANCH="${RELEASE_BRANCH:-}"  # empty: build_release.sh names it after openpilot/common/version.h
SRC_REPO="${SRC_REPO:-https://github.com/tto1979/openpilot.git}"
PUSH_REMOTE="${PUSH_REMOTE:-git@github.com:tto1979/openpilot.git}"
PUBLIC_REMOTE="${PUBLIC_REMOTE:-git@github.com:ct921/openpilot.git}"

cd "$(dirname "${BASH_SOURCE[0]}")/../.."

# source branch: this checkout's, if SRC_REPO has it, else from its version: "0.11.0.0 DEV. - ..." -> main-0.11.0
VERSION_BRANCH=$(awk -F'"' '/COMMA_VERSION/{split($2,a," "); split(a[1],v,"."); print "main-" v[1] "." v[2] "." v[3]}' openpilot/common/version.h)
if [ -z "${SRC_BRANCH:-}" ]; then
  SRC_BRANCH=$(git symbolic-ref --short -q HEAD || true)
  if [ -z "$SRC_BRANCH" ] || ! git ls-remote --exit-code --heads "$SRC_REPO" "$SRC_BRANCH" > /dev/null; then
    SRC_BRANCH=$VERSION_BRANCH
  fi
fi
echo "source branch: $SRC_BRANCH"

case "${1:-}" in
  build)
    need_device
    if ! ssh "$DEVICE" "SRC_BRANCH='$SRC_BRANCH' RELEASE_BRANCH='$RELEASE_BRANCH' INSTALL_URL='${INSTALL_URL:-}' SRC_REPO='$SRC_REPO' bash -s" <<'EOF'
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
git fetch origin "$SRC_BRANCH"
git "${NOLFS[@]}" checkout -f -B "$SRC_BRANCH" "origin/$SRC_BRANCH"
git clean -xdff
git submodule sync --recursive
git "${NOLFS[@]}" submodule update --init --recursive --force
git "${NOLFS[@]}" submodule foreach --recursive "git reset --hard && git clean -xdff"
if [ -f lfs.py ]; then
  ./lfs.py pull
else
  git lfs version > /dev/null || { echo "git-lfs not found on device"; exit 1; }
  git lfs pull
fi

sudo systemctl stop comma
RELEASE_BRANCH="$RELEASE_BRANCH" INSTALL_URL="$INSTALL_URL" PANDA_DEBUG_BUILD=1 ./tools/release/build_release.sh
sudo systemctl start comma
EOF
    then
      echo "Build failed. openpilot on the device is stopped; fix and rerun 'build', or 'sudo reboot' the device."
      exit 1
    fi
    BUILT_BRANCH=$(ssh "$DEVICE" "git -C /data/openpilot rev-parse --abbrev-ref HEAD")
    echo "Build done ($BUILT_BRANCH), device is running the new build. After testing it, run: $0 push"
    ;;
  push)
    need_device
    if [ -z "$RELEASE_BRANCH" ]; then
      RELEASE_BRANCH=$(ssh "$DEVICE" "git -C /data/openpilot rev-parse --abbrev-ref HEAD")
    fi
    git fetch "$DEVICE:/data/openpilot" "+refs/heads/$RELEASE_BRANCH:refs/remotes/device/$RELEASE_BRANCH"
    git push -f "$PUSH_REMOTE" "refs/remotes/device/$RELEASE_BRANCH:refs/heads/$RELEASE_BRANCH"
    if [[ "$PUSH_REMOTE" =~ github\.com[:/]([^/]+)/([^/.]+)(\.git)?$ ]]; then
      echo "Pushed: https://github.com/${BASH_REMATCH[1]}/${BASH_REMATCH[2]}/tree/$RELEASE_BRANCH"
      echo "Install URL: installer.comma.ai/${BASH_REMATCH[1]}/$RELEASE_BRANCH"
    fi
    # TOP: the branch's installer on GitHub Pages, with the generic one a main-0.11.3-dev build made
    GENERIC="$(mktemp)"
    if scp -q "$DEVICE:/data/top_installer/installer_openpilot" "$GENERIC" 2>/dev/null; then
      ./tools/release/publish_installers.sh -g "$GENERIC" "$PUSH_REMOTE" "$RELEASE_BRANCH" || echo "Installer not published, see above"
    else
      ./tools/release/publish_installers.sh "$PUSH_REMOTE" "$RELEASE_BRANCH" || echo "Installer not published, see above"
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
