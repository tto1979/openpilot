#!/usr/bin/env bash
set -e
set -x

# git diff --name-status origin/release3-staging | grep "^A" | less

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" >/dev/null && pwd)"

cd "$DIR"

# TOP: no big model in TOP's releases, and none of what it takes here (upstream's setup_lfs): release_files.py would
# keep .lfsconfig and the big_ model's LFS pointer, not the model. Refused before anything, not a release without it
if [ -n "$INCLUDE_BIG_MODEL" ]; then
  echo "INCLUDE_BIG_MODEL: TOP's build_release.sh makes no release with the big model, unset it"
  exit 1
fi

BUILD_DIR="${BUILD_DIR:-/data/openpilot}"
SOURCE_DIR="$(git rev-parse --show-toplevel)"

# TOP (B-93): BUILD_DIR is emptied before the copy, so it can't be the source, nor a folder in it or above it. Run
# from /data/openpilot itself (ssh in, the checkout openpilot runs from), it deleted the source, this script and the
# installed openpilot. remote_release.sh builds from /data/openpilot_source
SOURCE_REAL="$(realpath -m "$SOURCE_DIR")"
BUILD_REAL="$(realpath -m "$BUILD_DIR")"
SOURCE_REAL="${SOURCE_REAL%/}/" BUILD_REAL="${BUILD_REAL%/}/"  # "/" stays "/", not "//"
if [[ "$SOURCE_REAL" == "$BUILD_REAL"* || "$BUILD_REAL" == "$SOURCE_REAL"* ]]; then
  echo "build_release.sh empties $BUILD_DIR, which is or holds the source ($SOURCE_DIR) or is in it: run it from" \
       "another checkout (tools/release/remote_release.sh builds from /data/openpilot_source)"
  exit 1
fi

# prebuilt must be compiled on the comma device (comma_arm64 + Adreno GPU for tinygrad DEV=QCOM)
if [ ! -f /AGNOS ]; then
  echo "build_release.sh must run on a comma device. From WSL use tools/release/remote_release.sh"
  exit 1
fi

# the prebuilt links the libraries of the AGNOS it's built on, which must be the one this version runs on
REQUIRED_AGNOS=$(bash -c "unset AGNOS_VERSION; source '$SOURCE_DIR/launch_env.sh' > /dev/null; echo \$AGNOS_VERSION")
if [ "$(< /VERSION)" != "$REQUIRED_AGNOS" ]; then
  echo "this version needs AGNOS $REQUIRED_AGNOS, the device has AGNOS $(< /VERSION): install the branch on the device first (it updates AGNOS on boot)"
  exit 1
fi

# TOP: one prebuilt for comma 3 / 3X / four (a build from any of them runs on all three, like upstream
# pushing its tizi build to release-mici), named after openpilot/common/version.h:
#   "0.11.0.0 DEV. - 2026.11.26 (CH Model)" -> branch TOP01100, commit "Update to T.O.P v0.11.0.0 DEV. - 2026.11.26" / "CH Model"
#   / "Install URL:" and https://bit.ly/ct921_top01100 (ct921_ and the branch in lower case, bit.ly/top1000 being
#   taken; INSTALL_URL=... for another link) / "topview 0.3.0:" and where to get it
#   a suffix in the version's second word names the branch too: "DEV._C3" -> TOP01100-C3
VERSION=$(cat "$SOURCE_DIR/openpilot/common/version.h" | awk -F'"' '{print $2}' | awk -F'(' '{print $1}' | sed 's/ *$//')
MODEL=$(cat "$SOURCE_DIR/openpilot/common/version.h" | awk -F'"' '{print $2}' | awk -F'[()]' '{print $2}')
BRANCH=$(awk -F'"' '/COMMA_VERSION/{split($2,a," "); v=a[1]; gsub(/[^0-9]/,"",v); s=""; if (index(a[2],"_")) {s=a[2]; sub(/.*_/,"",s); s="-"s}; print v s}' "$SOURCE_DIR/openpilot/common/version.h")
RELEASE_BRANCH="${RELEASE_BRANCH:-TOP$BRANCH}"
COMMIT_TITLE="Update to T.O.P v$VERSION"
INSTALL_URL="${INSTALL_URL:-https://bit.ly/ct921_${RELEASE_BRANCH,,}}"
# the phone app this version goes with: change top/TOPVIEW when a release needs another one. The app says so on a device with
# this version when it's an older one itself (top/system/opview_api/update.py)
TOPVIEW="$(< "$SOURCE_DIR/top/TOPVIEW")"
COMMIT_MESSAGE=(-m "$COMMIT_TITLE" -m "$MODEL" -m "Install URL:"$'\n'"$INSTALL_URL" -m "$TOPVIEW")
echo "[-] $RELEASE_BRANCH: \"$COMMIT_TITLE\" / \"$MODEL\" / $INSTALL_URL / ${TOPVIEW%%:*}"
# TOP (B-90): a name a prebuilt can be force-pushed to (not gh-pages, models, main-..., comma's migrated names)
python3 "$DIR/release_names.py" "$RELEASE_BRANCH"
# TOP (B-90): the branch and commit of the last build that got through every check, written at the end:
# remote_release.sh push pushes nothing else
BUILD_STAMP="${BUILD_STAMP:-/data/top_release_build}"


# set git identity
source "$DIR/identity.sh"

echo "[-] Setting up repo T=$SECONDS"
rm -f "$BUILD_STAMP"
rm -rf "$BUILD_DIR"
mkdir -p "$BUILD_DIR"
cd "$BUILD_DIR"
git init
git remote add origin "${RELEASE_REMOTE:-https://github.com/tto1979/openpilot.git}"
git checkout --orphan "$RELEASE_BRANCH"

# do the files copy
echo "[-] copying files T=$SECONDS"
cd "$SOURCE_DIR"
./tools/release/release_files.py | xargs -0 cp -pR --parents -t "$BUILD_DIR" --

# TOP: what it's built from, in the release: the source's branch and commit, and the files changed since without a commit (LFS
# files aside: filled in on the device, git takes them for changed; and without git-lfs' filter, which AGNOS doesn't have).
# Nothing in a release told which source it was
echo "$(git rev-parse --abbrev-ref HEAD) $(git rev-parse HEAD)" > "$BUILD_DIR/top/SOURCE"
CHANGED="$(git -c filter.lfs.process= -c filter.lfs.clean= -c filter.lfs.required=false diff --name-only HEAD | git check-attr --stdin filter | sed -n '/: filter: lfs$/!s/: filter: [^:]*$//p')"
if [ -n "$CHANGED" ]; then
  echo "[-] the source has changes that aren't committed:"$'\n'"$CHANGED"
  echo "changed since:"$'\n'"$CHANGED" >> "$BUILD_DIR/top/SOURCE"
fi

# in the directory
cd "$BUILD_DIR"

rm -f panda/board/obj/panda.bin.signed
rm -f panda/board/obj/panda_h7.bin.signed

# a plain version in the root common/version.h, or a comma four's setup won't install the branch. TOP (B-87): set
# apart, so that its failure stops the build (set -e): inside echo's argument it was echo's status that counted, and
# the release went out with the version.h of the source's last commit
ROOT_VERSION="$("$DIR/root_version.sh" "$BUILD_DIR")"
echo "[-] common/version.h: $ROOT_VERSION T=$SECONDS"

# make sure LFS objects were pulled, not just pointer files (models, fonts, icons, sounds, acados libs)
LFS_POINTERS="$(find . -type f -not -path './.git/*' -size -200c -exec grep -l '^version https://git-lfs.github.com/spec/v1' {} + || true)"
if [ -n "$LFS_POINTERS" ]; then
  echo "LFS pointer files instead of their content, run 'git lfs pull' in $SOURCE_DIR first:"
  echo "$LFS_POINTERS"
  exit 1
fi

echo "[-] committing version $VERSION T=$SECONDS"
git add -f .
git commit -a "${COMMIT_MESSAGE[@]}"

# use the full CPU available for speeding up the build.
# openpilot resets the CPU frequencies when it starts.
for policy in /sys/devices/system/cpu/cpufreq/policy*; do
  [ -d "$policy" ] || continue
  hardware_max="$(cat "$policy/cpuinfo_max_freq")"
  echo "$hardware_max" | sudo tee "$policy/scaling_max_freq" >/dev/null || true
done

# Build
export PYTHONPATH="$BUILD_DIR:$BUILD_DIR/msgq_repo:$BUILD_DIR/opendbc_repo:$BUILD_DIR/rednose_repo:$BUILD_DIR/teleoprtc_repo:$BUILD_DIR/tinygrad_repo"
scons

if [ -z "$PANDA_DEBUG_BUILD" ]; then
  # release panda fw
  CERT=/data/pandaextra/certs/release RELEASE=1 scons -j"$(nproc)" panda/
else
  # build with ALLOW_DEBUG=1 to enable features like experimental longitudinal
  scons -j"$(nproc)" panda/
fi

# TOP: the generic installer, which remote_release.sh push fills in for this branch and keeps on gh-pages for the
# others (publish_installers.sh): installer.comma.ai's no longer knows a comma three on AGNOS 14 and up. Built
# from this tree, which needs no libzmq and draws on the CPU, it runs on any AGNOS from 14 on. Kept out of the
# release. A failure leaves the release without one, said at the end.
INSTALLER_DIR=/data/top_installer
GENERIC_INSTALLER=openpilot/selfdrive/ui/installer/installers/installer_openpilot
INSTALLER_NOTE="not built, see the installer step above"
rm -rf "$INSTALLER_DIR"
if scons --installers "$GENERIC_INSTALLER" && mkdir -p "$INSTALLER_DIR" && cp "$GENERIC_INSTALLER" "$INSTALLER_DIR/"; then
  INSTALLER_NOTE="$INSTALLER_DIR/installer_openpilot, for remote_release.sh push"
  # TOP (B-91): one that can't start on this AGNOS (a library missing, or ldd can't tell) isn't kept: it was only
  # noted, and push made it every branch's generic installer on gh-pages
  if ! LIBS="$(ldd "$INSTALLER_DIR/installer_openpilot" 2>&1)" || grep -q 'not found' <<< "$LIBS"; then
    rm -rf "$INSTALLER_DIR"
    INSTALLER_NOTE="not kept, it can't start on this AGNOS: $(grep 'not found' <<< "$LIBS" || echo "$LIBS")"
  fi
fi
rm -rf openpilot/selfdrive/ui/installer/installers

# Ensure no submodules in release
# (git submodule--helper list was removed in git 2.38)
if [ -n "$(git ls-files -s | awk '$1 == "160000"')" ]; then
  echo "submodules found:"
  git ls-files -s | awk '$1 == "160000"'
  exit 1
fi
git submodule status

# Cleanup
find . -name '*.a' -delete
find . -name '*.o' -delete
find . -name '*.os' -delete
find . -name '*.pyc' -delete
find . -name 'moc_*' -delete
find . -name '__pycache__' -delete
rm -rf .sconsign.dblite tools/release/ alfred.toml
# modeld only loads the compiled tinygrad artifacts
rm -f openpilot/selfdrive/modeld/models/*.onnx*

# Mark as prebuilt release
touch prebuilt

# Add built files to git
git add -f .
git commit --amend "${COMMIT_MESSAGE[@]}"

# GitHub rejects files over 100MB
BIG_FILES="$(find . -type f -not -path './.git/*' -size +95M)"
if [ -n "$BIG_FILES" ]; then
  echo "Found files exceeding GitHub's 100MB limit:"
  echo "$BIG_FILES"
  exit 1
fi

# Run tests (opt-in)
if [ -n "$RUN_TESTS" ]; then
  cd "$BUILD_DIR"
  RELEASE=1 ./openpilot/selfdrive/test/test_onroad.py
fi

BUILT_COMMIT="$(git rev-parse HEAD)"
echo "$RELEASE_BRANCH $BUILT_COMMIT" > "$BUILD_STAMP"

# Push from device (opt-in). Default flow pushes from WSL via tools/release/remote_release.sh
if [ -n "$PUSH" ]; then
  echo "[-] pushing release T=$SECONDS"
  git push -f origin "$RELEASE_BRANCH:$RELEASE_BRANCH"
fi

echo "[-] generic installer: $INSTALLER_NOTE"
echo "[-] done T=$SECONDS"
