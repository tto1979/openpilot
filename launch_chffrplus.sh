#!/usr/bin/env bash

DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" >/dev/null && pwd )"

source "$DIR/launch_env.sh"

# TOP: comma three (tici) AGNOS changes. Every main-* branch carries these, so a comma three installed from the AGNOS
# setup screen boots whichever branch it gets, from whatever AGNOS it's on.

# Hand a comma three back to AGNOS setup: without /data/continue.sh AGNOS boots into its setup screen, where another
# branch can be installed, and puts its setup SSH key back itself if no GitHub key is set (private networks only).
# Waiting here instead would leave no screen and no SSH (AGNOS turns SSH off once continue.sh exists). continue.sh is
# kept as continue.sh.refused, the reason in /data/tici_agnos_refused; agnos_init removes both once a boot gets past
function tici_back_to_setup {
  local msg="$1"
  if [ -f /data/continue.sh ]; then
    msg+=" (to try again: mv /data/continue.sh.refused /data/continue.sh and reboot)"
  fi
  echo "$msg"
  echo "$(date -u '+%F %T') $(git -C "$DIR" rev-parse --abbrev-ref HEAD 2>/dev/null) $(git -C "$DIR" rev-parse --short HEAD 2>/dev/null): $msg" > /data/tici_agnos_refused
  # started by hand (no continue.sh): stay here, the reason is above
  if [ -f /data/continue.sh ] && mv -f /data/continue.sh /data/continue.sh.refused; then
    sync
    echo "going back to AGNOS setup"
    sudo reboot
  fi
  while true; do sleep 60; done
}

# Flash this branch's AGNOS on a comma three without a screen, then boot it, when no updater has (tici_agnos_update).
# Same download, flash, verify and swap as the updater (agnos.py --swap), up or down; the boot logo stays up for the
# few minutes it takes. If it keeps failing, back to AGNOS setup
function tici_agnos_flash {
  echo "flashing AGNOS $AGNOS_VERSION over $(< /VERSION) without the updater, this takes a few minutes"
  for i in $(seq 1 30); do
    if "$AGNOS_PY" --swap "$MANIFEST"; then
      sudo reboot
      while true; do sleep 60; done
    fi
    echo "AGNOS flash failed ($i/30), retrying in 10s"
    sleep 10
  done
  tici_back_to_setup "AGNOS $AGNOS_VERSION couldn't be downloaded and flashed over AGNOS $(< /VERSION) (30 tries): check the network and the clock (date)"
}

# Change AGNOS on a comma three with the update screen when one can come up, else without one (tici_agnos_flash):
# - AGNOS 16 and up ship their own updater, built for the AGNOS it's on. From AGNOS 20 its display goes through the
#   rotator, which fails on the comma three's kernel: tici_rotator.c does that part on the CPU (LD_PRELOAD)
# - AGNOS 12.8 and 13.1 run weston, for the weston updater
# The updater waits for Install to be tapped. If it quits, or nothing is flashing after 5 minutes (no picture, or
# nobody there), tici_agnos_flash carries on without a screen
function tici_agnos_update {
  local updater="" preload="${LD_PRELOAD:-}" pid i
  local weston_updater="$DIR/system/hardware/tici/updater" rotator_src="$DIR/system/hardware/tici/tici_rotator.c"
  if [ -x /usr/comma/updater ]; then
    updater=/usr/comma/updater
    if [ "$(cut -d. -f1 /VERSION)" -ge 20 ] 2>/dev/null && [[ "$preload" != *tici_rotator* ]]; then
      local cc
      cc="$(command -v clang || command -v cc)"
      if [ -n "$cc" ] && [ -f "$rotator_src" ] && "$cc" -O2 -fPIC -shared -o /tmp/tici_rotator.so "$rotator_src" -ldl -lpthread; then
        preload="/tmp/tici_rotator.so${preload:+:$preload}"
      fi
    fi
  elif systemctl is-active --quiet weston-ready && [ -x "$weston_updater" ]; then
    updater="$weston_updater"
  fi
  if [ -n "$updater" ]; then
    echo "AGNOS $AGNOS_VERSION over $(< /VERSION): $updater, waiting for Install on the screen"
    LD_PRELOAD="$preload" "$updater" "$AGNOS_PY" "$MANIFEST" &
    pid=$!
    for i in $(seq 1 300); do
      kill -0 "$pid" 2>/dev/null || break
      if pgrep -f -- "$AGNOS_PY --swap" > /dev/null; then
        # flashing on the screen: the updater reboots when it's done, or shows the failure with a reboot button
        wait "$pid"
        sleep 30
        break
      fi
      sleep 1
    done
    kill "$pid" 2>/dev/null
    # never two flashes at once: one the updater left behind would write the same slot
    pkill -f -- "$AGNOS_PY --swap"
    sleep 2
  fi
  tici_agnos_flash
}

function agnos_init {
  # TODO: move this to agnos
  sudo rm -f /data/etc/NetworkManager/system-connections/*.nmmeta
  # TOP: left from tici_back_to_setup, this boot got past it
  rm -f /data/tici_agnos_refused /data/continue.sh.refused

  # set success flag for current boot slot
  sudo abctl --set_success

  # TODO: do this without udev in AGNOS
  # udev does this, but sometimes we startup faster
  sudo chgrp gpu /dev/adsprpc-smd /dev/ion /dev/kgsl-3d0
  sudo chmod 660 /dev/adsprpc-smd /dev/ion /dev/kgsl-3d0

  # Check if AGNOS update is required
  if [ $(< /VERSION) != "$AGNOS_VERSION" ]; then
    AGNOS_PY="$DIR/system/hardware/tici/agnos.py"
    MANIFEST="$DIR/system/hardware/tici/agnos.json"
    if $AGNOS_PY --verify $MANIFEST; then
      sudo reboot
    fi
    # TOP: a comma three changes AGNOS with the updater it can show, or without a screen (tici_agnos_update)
    if grep -q tici /sys/firmware/devicetree/base/model 2>/dev/null; then
      tici_agnos_update
    fi
    $DIR/system/hardware/tici/updater $AGNOS_PY $MANIFEST
  fi
}

function launch {
  # Remove orphaned git lock if it exists on boot
  [ -f "$DIR/.git/index.lock" ] && rm -f $DIR/.git/index.lock

  # Check to see if there's a valid overlay-based update available. Conditions
  # are as follows:
  #
  # 1. The DIR init file has to exist, with a newer modtime than anything in
  #    the DIR Git repo. This checks for local development work or the user
  #    switching branches/forks, which should not be overwritten.
  # 2. The FINALIZED consistent file has to exist, indicating there's an update
  #    that completed successfully and synced to disk.

  if [ -f "${DIR}/.overlay_init" ]; then
    find ${DIR}/.git -newer ${DIR}/.overlay_init | grep -q '.' 2> /dev/null
    if [ $? -eq 0 ]; then
      echo "${DIR} has been modified, skipping overlay update installation"
    else
      if [ -f "${STAGING_ROOT}/finalized/.overlay_consistent" ]; then
        if [ ! -d /data/safe_staging/old_openpilot ]; then
          echo "Valid overlay update found, installing"
          LAUNCHER_LOCATION="${BASH_SOURCE[0]}"

          mv $DIR /data/safe_staging/old_openpilot
          mv "${STAGING_ROOT}/finalized" $DIR
          cd $DIR

          echo "Restarting launch script ${LAUNCHER_LOCATION}"
          unset AGNOS_VERSION
          exec "${LAUNCHER_LOCATION}"
        else
          echo "openpilot backup found, not updating"
          # TODO: restore backup? This means the updater didn't start after swapping
        fi
      fi
    fi
  fi

  # handle pythonpath
  ln -sfn $(pwd) /data/pythonpath
  export PYTHONPATH="$PWD"

  # hardware specific init
  if [ -f /AGNOS ]; then
    agnos_init
  fi

  # write tmux scrollback to a file
  tmux capture-pane -pq -S-1000 > /tmp/launch_log

  python ./opendbc_repo/opendbc/car/fingerprints.py > /data/openpilot/selfdrive/car/top_tmp/AllCars

  python ./force_car_recognition.py

  cat /etc/resolv.conf
  echo "nameserver 8.8.8.8" | sudo tee /etc/resolv.conf
  echo "nameserver 8.8.4.4" | sudo tee -a /etc/resolv.conf
  sudo systemctl restart network-manager
  sudo apt update
  sudo $(which pip3) install --upgrade pip
  sudo $(which pip3) install flask
  sudo $(which pip3) install kaitaistruct

  # start manager
  cd system/manager
  if [ ! -f $DIR/prebuilt ]; then
    ./build.py
  fi
  ./manager.py

  # if broken, keep on screen error
  while true; do sleep 1; done
}

launch
