#!/usr/bin/env bash
# TOP: a release built and pushed on the comma device itself, over a phone's SSH. From a computer: remote_release.sh, whose build
# this runs. It says what it does in Chinese, to be read on a phone.
#
#   curl -fsSLo /data/device_release.sh https://raw.githubusercontent.com/tto1979/openpilot/main-1.0.0.2/tools/release/device_release.sh
#   bash /data/device_release.sh build main-1.0.0.2
#     In the background: SSH may be lost meanwhile, the device's power not. openpilot is stopped, and there again with the build. After a
#     build that failed it's the one from before.
#   bash /data/device_release.sh log
#     How the build goes.
#   bash /data/device_release.sh restore
#     The openpilot from before the build, for one that was cut off (the device lost its power).
#   bash /data/device_release.sh push
#     The finished build, over the same branch on GitHub. It asks for a GitHub token, which isn't kept. Only what changed is sent.
set -euo pipefail

DATA="${DATA:-/data}"
REPO="${REPO:-https://github.com/tto1979/openpilot.git}"
TOOLS="$DATA/top_release_tools"
LOG="$DATA/top_release.log"
BEFORE="$DATA/openpilot_before"
NOLFS=(-c filter.lfs.process= -c filter.lfs.required=false)

die() { echo "✗ $*" >&2; exit 1; }

# the release tools of branch $1, apart from the source and from what's installed: both are changed underneath
get_tools() {
  rm -rf "$TOOLS"
  git "${NOLFS[@]}" clone -q --depth=1 --filter=blob:none --no-checkout -b "$1" "$REPO" "$TOOLS" || die "讀不到 $REPO 的 $1"
  git -C "$TOOLS" "${NOLFS[@]}" checkout -q HEAD -- tools/release openpilot/common/version.h || die "$1 沒有發佈工具，不是原始碼分支"
}

building() { ! flock -n "$DATA/top_release.lock" true; }

restore() {
  [ -d "$BEFORE" ] || die "沒有編譯前的版本可以還原"
  sudo rm -rf "$DATA/openpilot"
  mv "$BEFORE" "$DATA/openpilot"
  sudo systemctl restart comma
}

case "${1:-}" in
  build)
    BRANCH="${2:-}"
    [ -n "$BRANCH" ] || die "要指定分支，例如：build main-1.0.0.2"
    if building; then die "已經在編譯了，用 log 看進度"; fi
    [ "$(cat "$DATA/params/d/IsOffroad" 2> /dev/null)" = 1 ] || die "openpilot 正在運作：請先停好車，熄火或切到離線模式"
    [ ! -d "$BEFORE" ] || die "上次的編譯中斷了，請先執行 restore"
    get_tools "$BRANCH"
    SRC_BRANCH="$BRANCH" SRC_REPO="$REPO" bash "$TOOLS/tools/release/remote_release.sh" script > "$TOOLS/build.sh"
    sed -i "1!s#/data/#$DATA/#g" "$TOOLS/build.sh"  # the tests' /data
    if [ -d "$DATA/openpilot" ]; then
      sudo rm -rf "$BEFORE.new"
      sudo cp -al "$DATA/openpilot" "$BEFORE.new"  # hard links, no space. root's: only its owner may link a file
      mv "$BEFORE.new" "$BEFORE"
    fi
    setsid nohup bash "$0" _build < /dev/null > "$LOG" 2>&1 &
    echo "開始編譯 $BRANCH。可以關掉 SSH，但裝置不能斷電。之後用 log 看進度"
    sleep 1
    exec tail --pid=$! -n +1 -f "$LOG"
    ;;
  _build)
    exec 9> "$DATA/top_release.lock"
    flock -n 9 || die "已經在編譯了"
    status=0
    bash "$TOOLS/build.sh" 9>&- || status=$?
    if [ "$status" -eq 0 ]; then
      sudo rm -rf "$BEFORE"
      echo "✓ 編譯完成：$(cat "$DATA/top_release_build")，裝置已換成這一版"
    elif [ -d "$BEFORE" ]; then
      restore 9>&-
      echo "✗ 編譯失敗（$status），已還原成編譯前的版本。原因在上面"
    else
      echo "✗ 編譯失敗（$status）。原因在上面"
    fi
    ;;
  log)
    [ -f "$LOG" ] || die "還沒有編譯過"
    tail -n 15 "$LOG" | cut -c 1-300
    if building; then
      echo "… 編譯中"
    elif ! tail -n 1 "$LOG" | grep -q '^[✓✗]'; then
      echo "✗ 編譯中斷了（裝置斷電或重開機過），請執行 restore"
    fi
    ;;
  restore)
    if building; then die "還在編譯"; fi
    restore
    echo "✓ 已還原成編譯前的版本"
    ;;
  push)
    if building; then die "還在編譯"; fi
    read -r BRANCH COMMIT 2> /dev/null < "$DATA/top_release_build" || die "沒有編譯完成的版本，請先執行 build"
    if [ "$(git -C "$DATA/openpilot" rev-parse HEAD "refs/heads/$BRANCH" 2> /dev/null | sort -u)" != "$COMMIT" ]; then
      die "裝置上的已經不是編好的 $BRANCH（更新或切換過），請重新 build"
    fi
    get_tools "$(cut -d ' ' -f 1 "$DATA/openpilot/top/SOURCE" | head -1)"
    # what's there: its commit and folders are enough for git to send only what's new
    PUSH="$DATA/top_release_push"
    rm -rf "$PUSH"
    git init -q --bare "$PUSH"
    echo "$DATA/openpilot/.git/objects" > "$PUSH/objects/info/alternates"
    cd "$PUSH"
    git remote add origin "$REPO"
    THERE="$(git ls-remote --heads origin "refs/heads/$BRANCH")" || die "連不上 GitHub"
    THERE="${THERE%%[[:space:]]*}"
    if [ -n "$THERE" ]; then
      git fetch -q --depth=1 --filter=blob:none origin "+refs/heads/$BRANCH:refs/remotes/origin/$BRANCH"
      [ "$(git rev-parse "refs/remotes/origin/$BRANCH")" = "$THERE" ] || die "GitHub 上的 $BRANCH 剛才又變了，請再試一次"
      [ -n "$(git ls-tree "$THERE" prebuilt)" ] || die "GitHub 上的 $BRANCH 不是發佈版，不能蓋掉"
    fi
    python3 "$TOOLS/tools/release/check_release.py" "$BRANCH" "$COMMIT" || die "這一版不能發佈，原因在上面"
    if [ "$THERE" = "$COMMIT" ]; then
      echo "✓ GitHub 上已經是這一版"
      exit 0
    fi
    # the account in the address: git asks for the password only, which is the token
    URL="$REPO"
    if [[ "$REPO" =~ ^https://github\.com/([^/]+)/ ]]; then
      URL="https://${BASH_REMATCH[1]}@${REPO#https://}"
      echo "Password 請貼上 GitHub 權杖（token），貼上時畫面不會顯示"
    fi
    git -c credential.helper= push --force-with-lease="refs/heads/$BRANCH:$THERE" "$URL" "$COMMIT:refs/heads/$BRANCH" || die "沒有推上去"
    echo "✓ 已推送 $BRANCH ${COMMIT:0:9}"
    git fetch -q --depth=1 --filter=blob:none origin "+refs/heads/gh-pages:refs/remotes/origin/gh-pages" 2> /dev/null || true
    if [ -z "$(git ls-tree refs/remotes/origin/gh-pages "$BRANCH" 2> /dev/null)" ]; then
      echo "  $BRANCH 還沒有安裝檔，之後在電腦上執行：RELEASE_BRANCH=$BRANCH ./tools/release/remote_release.sh installer"
    fi
    cd /
    rm -rf "$PUSH"
    ;;
  *)
    echo "用法：bash $0 build <分支>｜log｜push｜restore" >&2
    exit 1
    ;;
esac
