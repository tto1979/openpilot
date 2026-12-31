#!/usr/bin/env bash
# TOP: a release built and pushed on the comma device itself, over a phone's SSH. From a computer: remote_release.sh, whose build
# this runs. It says what it does in Chinese, to be read on a phone.
#
#   curl -fsSLo /data/device_release.sh https://raw.githubusercontent.com/tto1979/openpilot/main-1.0.0.2/tools/release/device_release.sh
#   bash /data/device_release.sh build main-1.0.0.2
#     In the background: SSH may be lost meanwhile, the device's power not. With the car off, or in P with openpilot kept offroad.
#     openpilot is stopped, and there again with the build. After a build that failed it's the one from before.
#   bash /data/device_release.sh start
#     After a build with the car on: openpilot isn't started by itself then, the car may have moved off meanwhile.
#   bash /data/device_release.sh log
#     How the build goes.
#   bash /data/device_release.sh restore
#     The openpilot from before the build, for one that was cut off (the device lost its power).
#   bash /data/device_release.sh push
#     The finished build, over the same branch on GitHub. Only what changed is sent. With an SSH key in the agent, else it asks for a
#     GitHub token (sign_in below): neither is kept.
#   bash /data/device_release.sh publish TOP1002
#     What was pushed, and tried, for everybody: from REPO to PUBLIC, as remote_release.sh publish does (mirror_release.sh: with the
#     installers and the data branches, all of it or nothing).
set -euo pipefail

DATA="${DATA:-/data}"
REPO="${REPO:-https://github.com/tto1979/openpilot.git}"
PUBLIC="${PUBLIC:-https://github.com/ct921/openpilot.git}"
TOOLS="$DATA/top_release_tools"
LOG="$DATA/top_release.log"
BEFORE="$DATA/openpilot_before"
NOLFS=(-c filter.lfs.process= -c filter.lfs.required=false)

die() { echo "✗ $*" >&2; exit 1; }

# files of branch $1, the release tools: apart from the source and from what's installed, both are changed underneath
get_tools() {
  local branch="$1"
  shift
  [ $# -gt 0 ] || set -- tools/release openpilot/common/version.h
  rm -rf "$TOOLS"
  git "${NOLFS[@]}" clone -q --depth=1 --filter=blob:none --no-checkout -b "$branch" "$REPO" "$TOOLS" || die "讀不到 $REPO 的 $branch"
  git -C "$TOOLS" "${NOLFS[@]}" checkout -q HEAD -- "$@" || die "$branch 沒有 $*"
  rm -rf "$TOOLS/.git"  # it lacks most of the files, and would get them one by one
}

# a repo to push from in $1, with what the device's openpilot has. REPO is its origin
get_repo() {
  git init -q "$1"
  cd "$1"
  git config gc.auto 0
  git remote add origin "$REPO"
  if [ -d "$DATA/openpilot/.git/objects" ]; then
    echo "$DATA/openpilot/.git/objects" > .git/objects/info/alternates
  fi
}

# how the repo in here pushes to $1: with the SSH key that's in the agent, the phone's own (ssh -A) or one that was only pasted into it
# (eval "$(ssh-agent)"; ssh-add -t 3600 -). The device's other programs could use it as long as it's there: ssh-add -D once it's done, or
# leave with a forwarded one. Else with a token of $1's account, which git asks for as the password and forgets
sign_in() {
  if ssh-add -l > /dev/null 2>&1; then
    git config url.git@github.com:.pushInsteadOf https://github.com/
    # https://docs.github.com/en/authentication/keeping-your-account-and-data-secure/githubs-ssh-key-fingerprints
    echo "github.com ssh-ed25519 AAAAC3NzaC1lZDI1NTE5AAAAIOMqqnkVzrm0SdG6UOoqKLsabgH5C9okWi0dh2l9GKJl" > "$DATA/top_release_hosts"
    export GIT_SSH_COMMAND="ssh -o HostKeyAlgorithms=ssh-ed25519 -o StrictHostKeyChecking=yes -o UserKnownHostsFile=$DATA/top_release_hosts"
    echo "用 SSH 金鑰登入 GitHub"
  elif [[ "$1" =~ ^https://github\.com/([^/]+)/ ]]; then
    git config --replace-all credential.helper ""
    git config credential.https://github.com.username "${BASH_REMATCH[1]}"
    echo "Password 請貼上 ${BASH_REMATCH[1]} 的 GitHub 權杖（token），貼上時畫面不會顯示"
  fi
}

# a commit and its folders, without the files: enough for git to send only what's new after it. With --depth, or git doesn't compare a
# release with another one, which isn't one of its parents. What is pushed itself is never fetched so: GitHub refuses that
look_at() {
  git fetch -q --depth=1 --filter=blob:none "$1" "+refs/heads/$2:refs/remotes/$1/$2"
  git config --unset "remote.$1.partialclonefilter"  # only this one
}

param() { cat "$DATA/params/d/$1" 2> /dev/null || true; }

# $1 GB are free
need_space() {
  [ "$(df --output=avail -k "$DATA" | tail -1)" -ge $(($1 * 1024 * 1024)) ] || die "裝置空間不足，要留 $1 GB。請刪除一些行程"
}

# openpilot may be stopped and started. Kept offroad with the car on it's as in topview's way back from that (home.py's may_start): only in
# P, ALKA steers as soon as the car moves. Read from the car while openpilot is there to read it, else the driver has to say so.
# Not by may_start itself: an openpilot that doesn't find that setting would say yes
may_start() {
  [ "$(param dp_device_offroad)" = 1 ] || return 0
  if (cd "$DATA/openpilot" && PYTHONPATH="$PWD" timeout 30 python3 -c '
import sys
from openpilot.common.params import Params
from openpilot.top.system.opview_api.home import HomeAPI
home = HomeAPI(Params())
sys.exit(0 if home.ignition() is False or home.parked() else 1)') > /dev/null 2>&1; then
    return 0
  fi
  local answer=""
  read -r -p "讀不到車子停在 P 檔。確定已經停好、排入 P 檔，做完之前都不會開車嗎？輸入 y 繼續：" answer || true
  [ "$answer" = y ]
}

building() { ! flock -n "$DATA/top_release.lock" true; }

restore() {
  sudo rm -rf "$DATA/openpilot"
  mv "$BEFORE" "$DATA/openpilot"
}

case "${1:-}" in
  build)
    BRANCH="${2:-}"
    [ -n "$BRANCH" ] || die "要指定分支，例如：build main-1.0.0.2"
    if building; then die "已經在編譯了，用 log 看進度"; fi
    [ "$(param IsOffroad)" = 1 ] || die "openpilot 正在運作：請先停好車，熄火或切到離線模式"
    [ ! -d "$BEFORE" ] || die "上次的編譯中斷了，請先執行 restore"
    need_space 3
    get_tools "$BRANCH"
    SRC_BRANCH="$BRANCH" SRC_REPO="$REPO" bash "$TOOLS/tools/release/remote_release.sh" script > "$TOOLS/build.sh"
    sed -i "1!s#/data/#$DATA/#g" "$TOOLS/build.sh"  # the tests' /data
    rm -f "$TOOLS/car_on"
    if [ "$(param dp_device_offroad)" = 1 ]; then
      touch "$TOOLS/car_on"
      sed -i '$ {/^sudo systemctl start comma$/d}' "$TOOLS/build.sh"
      ! tail -n 1 "$TOOLS/build.sh" | grep -q "systemctl start" || die "這個分支的編譯腳本不一樣，沒有編譯"
    fi
    may_start || die "沒有編譯：車子要停在 P 檔"  # last, right before it: the tools can take a while to come
    if [ -d "$DATA/openpilot" ]; then
      sudo rm -rf "$BEFORE.new"
      sudo cp -al "$DATA/openpilot" "$BEFORE.new"  # hard links, no space. root's: only its owner may link a file
      mv "$BEFORE.new" "$BEFORE"
    fi
    cp "$0" "$TOOLS/device_release.sh"  # a newer one may be downloaded over this one meanwhile
    setsid nohup bash "$TOOLS/device_release.sh" _build < /dev/null > "$LOG" 2>&1 &
    echo "開始編譯 $BRANCH。可以關掉 SSH，但裝置不能斷電。之後用 log 看進度"
    sleep 1
    exec tail --pid=$! -n +1 -f "$LOG"
    ;;
  _build)
    exec 9> "$DATA/top_release.lock"
    flock -n 9 || die "已經在編譯了"
    status=0 next=""
    if [ -f "$TOOLS/car_on" ]; then
      next="。openpilot 還沒啟動：車子停在 P 檔時執行 start，或熄火重開機"
    fi
    bash "$TOOLS/build.sh" 9>&- || status=$?
    if [ "$status" -eq 0 ]; then
      sudo rm -rf "$BEFORE"
      echo "✓ 編譯完成：$(cat "$DATA/top_release_build")，裝置已換成這一版$next"
    elif [ -d "$BEFORE" ]; then
      restore
      if [ -z "$next" ]; then sudo systemctl restart comma 9>&-; fi
      echo "✗ 編譯失敗（$status），已還原成編譯前的版本，原因在上面$next"
    else
      echo "✗ 編譯失敗（$status），原因在上面$next"
    fi
    ;;
  start)
    if building; then die "還在編譯"; fi
    may_start || die "沒有啟動：車子要停在 P 檔"
    sudo systemctl start comma
    echo "✓ openpilot 已啟動"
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
    [ -d "$BEFORE" ] || die "沒有編譯前的版本可以還原"
    [ "$(param IsOffroad)" != 0 ] || die "openpilot 正在運作：請先停好車，熄火或切到離線模式"
    may_start || die "沒有還原：車子要停在 P 檔"
    restore
    sudo systemctl restart comma
    echo "✓ 已還原成編譯前的版本"
    ;;
  push)
    if building; then die "還在編譯"; fi
    read -r BRANCH COMMIT 2> /dev/null < "$DATA/top_release_build" || die "沒有編譯完成的版本，請先執行 build"
    if [ "$(git -C "$DATA/openpilot" rev-parse HEAD "refs/heads/$BRANCH" 2> /dev/null | sort -u)" != "$COMMIT" ]; then
      die "裝置上的已經不是編好的 $BRANCH（更新或切換過），請重新 build"
    fi
    get_tools "$(cut -d ' ' -f 1 "$DATA/openpilot/top/SOURCE" | head -1)"
    PUSH="$DATA/top_release_push"
    rm -rf "$PUSH"
    get_repo "$PUSH"
    THERE="$(git ls-remote --heads origin "refs/heads/$BRANCH")" || die "連不上 GitHub"
    THERE="${THERE%%[[:space:]]*}"
    if [ -n "$THERE" ]; then
      look_at origin "$BRANCH"
      [ "$(git rev-parse "refs/remotes/origin/$BRANCH")" = "$THERE" ] || die "GitHub 上的 $BRANCH 剛才又變了，請再試一次"
      [ -n "$(git ls-tree "$THERE" prebuilt)" ] || die "GitHub 上的 $BRANCH 不是發佈版，不能蓋掉"
    fi
    python3 "$TOOLS/tools/release/check_release.py" "$BRANCH" "$COMMIT" || die "這一版不能發佈，原因在上面"
    if [ "$THERE" = "$COMMIT" ]; then
      echo "✓ GitHub 上已經是這一版"
      exit 0
    fi
    sign_in "$REPO"
    git push --force-with-lease="refs/heads/$BRANCH:$THERE" origin "$COMMIT:refs/heads/$BRANCH" || die "沒有推上去"
    echo "✓ 已推送 $BRANCH ${COMMIT:0:9}"
    look_at origin gh-pages 2> /dev/null || true
    if [ -z "$(git ls-tree refs/remotes/origin/gh-pages "$BRANCH" 2> /dev/null)" ]; then
      echo "  $BRANCH 還沒有安裝檔，之後在電腦上執行：RELEASE_BRANCH=$BRANCH ./tools/release/remote_release.sh installer"
    fi
    cd /
    rm -rf "$PUSH"
    ;;
  publish)
    BRANCH="${2:-}"
    [ -n "$BRANCH" ] || die "要指定發佈版，例如：publish TOP1002"
    if building; then die "還在編譯"; fi
    need_space 1
    trap 'cd /; rm -rf "$TOOLS"' EXIT  # 200 MB
    # with the tools of the source it was built from
    get_tools "$BRANCH" top/SOURCE
    get_tools "$(cut -d ' ' -f 1 "$TOOLS/top/SOURCE" | head -1)" tools/release openpilot/common/version.h \
      top/selfdrive/modeld/model_list.py top/mapd/tw_limits/check.py
    get_repo "$TOOLS"
    echo "讀取 $BRANCH…（裝置上不是這一版時，要下載約 200 MB）"
    git fetch -q origin "+refs/heads/$BRANCH:refs/remotes/origin/$BRANCH"
    git remote add public "$PUBLIC"
    # the same branch there, else the newest of its kind: only what's new since that one is sent
    THERE="$(git ls-remote --heads public | sed 's#.*refs/heads/##')" || die "連不上 GitHub"
    LIKE="$(grep -E "^$(sed 's/[0-9]/[0-9]/g' <<< "$BRANCH")\$" <<< "$THERE" | sort | tail -1 || true)"
    if grep -qxF "$BRANCH" <<< "$THERE"; then LIKE="$BRANCH"; fi
    if [ -n "$LIKE" ]; then look_at public "$LIKE"; fi
    source tools/release/identity.sh
    echo "要把 $BRANCH 發佈到 $PUBLIC，使用者會收到更新。不發佈請按 Ctrl+C"
    sign_in "$PUBLIC"
    ./tools/release/mirror_release.sh origin public "$BRANCH" || die "沒有發佈，公開的版本沒有變"
    echo "✓ 已發佈 $BRANCH"
    ;;
  *)
    echo "用法：bash $0 build <分支>｜log｜start｜push｜publish <發佈版>｜restore" >&2
    exit 1
    ;;
esac
