#!/usr/bin/env bash
# TOP: the root common/version.h, for installer.comma.ai.
#
# A comma four's setup gets its installer from installer.comma.ai, which reads COMMA_VERSION from the branch's root
# common/version.h and answers 409 ("Incompatible openpilot version.") unless it is a plain version: comma's
# release-mici has "0.11.2" there and installs; TOP's own string ("0.11.2.0 DEV. - 2026.12.05 (CH3 Model)"), or no
# file at all, is turned away. The comma 3/3X's setup isn't checked. TOP's string stays in openpilot/common/version.h,
# which the build (SConstruct searches #openpilot before #), the UI and updated read.
#
#   root_version.sh [REPO_DIR]   writes REPO_DIR/common/version.h from REPO_DIR/openpilot/common/version.h
set -euo pipefail

REPO="${1:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}"
BASE=$(awk -F'"' '/COMMA_VERSION/{split($2,a," "); n=split(a[1],v,"."); if (n >= 3) print v[1] "." v[2] "." v[3]}' \
  "$REPO/openpilot/common/version.h")
if ! [[ "$BASE" =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]]; then
  echo "no x.y.z at the start of COMMA_VERSION in $REPO/openpilot/common/version.h" >&2
  exit 1
fi

mkdir -p "$REPO/common"
rm -f "$REPO/common/version.h"  # upstream's is a symlink: writing to it would change openpilot/common/version.h
printf '#define COMMA_VERSION "%s"\n' "$BASE" > "$REPO/common/version.h"
echo "$BASE"
