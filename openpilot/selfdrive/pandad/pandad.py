#!/usr/bin/env python3
# simple pandad wrapper that updates the panda first
import os
import signal
import subprocess
import time

from panda import Panda, PandaDFU
from openpilot.common.basedir import BASEDIR
from openpilot.common.gpio import gpio_init, gpio_set
from openpilot.common.params import Params
from openpilot.common.hardware import HARDWARE
from openpilot.common.hardware.comma.pins import GPIO
from openpilot.common.swaglog import cloudlog
from openpilot.common.utils import sudo_write


PANDA_WAIT_TIMEOUT = 5 if HARDWARE.get_device_type() == "tici" else 1

# TOP: the comma three's internal panda and modem sit behind a USB hub, 1-1 on this root hub
TICI_USB_ROOT = "/sys/bus/usb/devices/usb1"
TICI_USB_HUB = "/sys/bus/usb/devices/1-1"
TICI_USB_TIMEOUT = 10  # s, for the panda (or its DFU) to show up on USB after a hub reset, on entering DFU, on leaving it


def device_panda(serial: str, untyped: bool = False) -> bool:
  """TOP: one of the types a comma device has inside, not a panda on a cable. untyped: one in a bootstub from before
  August 2021 instead, which doesn't say its type: the first comma threes'"""
  try:
    with Panda(serial, cli=False) as p:
      return bool(p.is_untyped_bootstub() if untyped else p.is_internal())
  except Exception:
    cloudlog.exception(f"pandad: couldn't ask panda {serial} for its type")
    return False


def own_panda(serials: list[str]) -> str | None:
  """TOP: this device's panda of those there, the same one ./pandad takes (Panda::own)"""
  if len(serials) > 1:
    return next((s for untyped in (False, True) for s in serials if device_panda(s, untyped)), serials[0])
  return serials[0] if serials else None


def wait_for_own_panda(timeout: float) -> str | None:
  """TOP: the serial of this device's panda, None without it in timeout s. The comma 3X's and four's is on SPI, as
  upstream has it: Panda() takes one on USB first, and one plugged into their USB port was checked and flashed instead"""
  end = time.monotonic() + timeout
  while True:
    on_spi = HARDWARE.get_device_type() in ("tizi", "mici")
    serials = ([] if on_spi else Panda.usb_list()) or Panda.spi_list()
    if serials or time.monotonic() >= end:
      return own_panda(serials)
    time.sleep(0.1)


def wait_for_usb_panda(timeout: float) -> bool:
  """TOP: is there a panda on USB, within timeout s"""
  end = time.monotonic() + timeout
  while not Panda.usb_list():
    if time.monotonic() >= end:
      return False
    time.sleep(0.1)
  return True


def panda_ready() -> bool:
  """Is the panda up and running the firmware we ship?"""
  try:
    # a healthy panda answers on SPI within ~200ms of reset
    # TOP: the comma three's internal panda is on USB, which takes longer to enumerate after a reset
    serial = wait_for_own_panda(PANDA_WAIT_TIMEOUT)
    if serial is None:
      cloudlog.warning("no panda found")
      return False
    with Panda(serial, cli=False) as p:
      if p.bootstub:
        cloudlog.warning(f"panda stuck in bootstub, version {p.get_version()}")
        return False
      if not p.up_to_date():
        cloudlog.warning(f"panda firmware out of date, version {p.get_version()}")
        return False
      return True
  except Exception:
    # e.g. SPI protocol mismatch with old firmware
    cloudlog.exception("pandad.panda_check_failed")
    return False


def flash_usb_pandas(force: bool = False) -> bool:
  """TOP: update the comma three's USB pandas from their bootstub, the way pandad did before #39089.

  With the car on, the GPIOs don't put the comma three's dos panda (F4, on USB) in the ST bootloader: in READY,
  TOP01130 (AGNOS 20.8) and TOP01120 both failed every retry with "panda didn't enter DFU" (the relay clicking
  at each reset), with the car off the same panda entered DFU. Its app jumps to the bootstub on request instead, which
  worked in READY, and the bootstub writes the new app. A bootstub that can't start the new app switches to
  the ST bootloader itself to rewrite both, which may hit the same problem with the car on. False when there's
  no USB panda, e.g. it doesn't come up at all. force: flash an up-to-date panda too ("Flash Panda" in settings).
  Only this device's own: with another one on the USB-C port, that one was flashed too.
  """
  serial = own_panda(Panda.usb_list())
  if serial is None:
    return False
  with Panda(serial, cli=False) as p:
    if force or p.bootstub or not p.up_to_date():
      cloudlog.warning(f"flashing panda {serial} over USB, version {p.get_version()}")
      p.flash()
      if p.bootstub:
        cloudlog.warning(f"panda {serial} not booting after flashing, recovering from its bootstub")
        assert p.recover(), "panda didn't enter DFU from its bootstub"
  return True


def reset_usb_hub() -> bool:
  """TOP: without its USB hub a comma three has neither its panda nor the panda's DFU on USB (nor its modem): reset the hub,
  and keep the root hub awake, asleep it can miss the hub showing up (as sunnypilot does). False with the hub there"""
  if os.path.exists(TICI_USB_HUB):
    return False
  cloudlog.warning("USB hub not found, resetting it")
  if os.path.exists(TICI_USB_ROOT):
    sudo_write("on", f"{TICI_USB_ROOT}/power/control")
  gpio_init(GPIO.HUB_RST_N, True)
  gpio_set(GPIO.HUB_RST_N, False)
  time.sleep(0.2)
  gpio_set(GPIO.HUB_RST_N, True)
  return True


def wait_for_dfu() -> bool:
  """TOP: on a comma three, on USB alone first. ST's bootloader stays on the first interface it hears from: looking on SPI
  too before its USB is up (we did 0.5 s after entering DFU) keeps the dos panda's off USB, "panda didn't enter DFU" (found
  by sunnypilot, which waits 3 s). Then on SPI as well, in case the panda is there"""
  if HARDWARE.get_device_type() == "tici" and Panda.wait_for_dfu(None, timeout=TICI_USB_TIMEOUT, spi=False):
    return True
  return Panda.wait_for_dfu(None, timeout=5)


def flash_panda(force: bool = False) -> None:
  """Reflash bootstub + app from the ST bootloader. Works from any state the panda can be in."""
  cloudlog.warning("flashing panda")
  # TOP: keep through upstream merges, the comma three's dos panda can't enter DFU with the car on (see flash_usb_pandas)
  tici = HARDWARE.get_device_type() == "tici"
  if tici:
    flashed = flash_usb_pandas(force)
    if not flashed and reset_usb_hub() and wait_for_usb_panda(TICI_USB_TIMEOUT):
      flashed = flash_usb_pandas(force)
    if flashed:
      cloudlog.warning("done flashing panda")
      return
  HARDWARE.recover_internal_panda()
  assert wait_for_dfu(), "panda didn't enter DFU"
  with PandaDFU(None) as dfu:
    dfu.recover()

  serial = wait_for_own_panda(TICI_USB_TIMEOUT if tici else 5)
  assert serial is not None, "panda didn't boot into bootstub"
  with Panda(serial, cli=False) as p:
    p.flash()
  cloudlog.warning("done flashing panda")


# TOP: "Flash Panda" in settings (top/system/flash_panda.py) sets FLASH_REQUEST and stops ./pandad; this reflashes
# even an up-to-date panda and answers in FLASH_RESULT
FLASH_REQUEST = "PandaFlashRequest"  # TOP (B-67): the time.monotonic() by which to take it
FLASH_RESULT = "PandaFlashResult"
FLASH_TAKEN = "taken"  # FLASH_RESULT once taken, the button then waits for the answer


def panda_ignition() -> bool | None:
  """TOP (F-11): the car's ignition as the panda sees it (its line or CAN), None when it can't tell (no panda, or one
  in bootstub)"""
  try:
    serial = wait_for_own_panda(PANDA_WAIT_TIMEOUT)
    if serial is None:
      return None
    with Panda(serial, cli=False) as p:
      if p.bootstub:
        return None
      health = p.health()
      return bool(health["ignition_line"] or health["ignition_can"])
  except Exception:
    cloudlog.exception("pandad: couldn't read the panda's ignition")
    return None


def drop_stale_flash_request(params) -> None:
  """TOP (F-11): a request is only for the Flash Panda button waiting for its answer (flash_panda.py, 2 min). One left
  from before pandad.py started (it stopped, the device restarted) would flash at the next start, maybe with the car on"""
  if params.get(FLASH_REQUEST) is not None:
    cloudlog.warning("panda flash request from before pandad.py started: dropped")
    params.remove(FLASH_REQUEST)


def take_flash_request(params) -> bool:
  """TOP (B-67): True when there's a request the button still waits for, now taken (FLASH_TAKEN): the button waits for
  the answer then. One past its time is dropped: the button has said it failed. The button removed the request when
  its wait ran out, which raced with this having just read it: a flash after the button said it failed"""
  take_by = params.get(FLASH_REQUEST)
  if take_by is None:
    return False
  params.remove(FLASH_REQUEST)
  if isinstance(take_by, bool) or not isinstance(take_by, (int, float)) or time.monotonic() >= take_by:
    cloudlog.warning(f"panda flash request past its time: dropped ({take_by})")
    return False
  params.put(FLASH_RESULT, FLASH_TAKEN)
  return True


def forced_flash(params) -> bool:
  """True once flashed. Refused onroad (TOP, F-11): with ALKA steering openpilot isn't engaged, and the settings only
  looked at engaged. And refused with the car on: offroad alone isn't that (forced offroad, before onroad starts), and
  the car may have been started since the button was pressed. Raises when the flash fails."""
  params.remove(FLASH_REQUEST)  # once, even if it fails: the button asks again
  if not params.get_bool("IsOffroad"):
    cloudlog.warning("panda flash request refused: onroad")
    params.put(FLASH_RESULT, "refused: onroad")
    return False
  if panda_ignition():
    cloudlog.warning("panda flash request refused: ignition on")
    params.put(FLASH_RESULT, "refused: ignition on")
    return False
  try:
    flash_panda(force=True)
    assert panda_ready(), "panda not ready after flashing"
  except Exception as e:
    params.put(FLASH_RESULT, f"{type(e).__name__}: {e}")
    raise
  params.put(FLASH_RESULT, "ok")
  return True


def main() -> None:
  # signal pandad to close the relay and exit
  def signal_handler(signum, frame):
    cloudlog.info(f"Caught signal {signum}, exiting")
    nonlocal do_exit
    do_exit = True
    if process is not None:
      process.send_signal(signal.SIGINT)

  process = None
  do_exit = False
  signal.signal(signal.SIGINT, signal_handler)

  # check health for lost heartbeat
  try:
    for s in Panda.list():
      with Panda(s) as p:
        health = p.health()
        if p.is_internal() and health["heartbeat_lost"]:
          Params().put_bool("PandaHeartbeatLost", True, block=True)
          cloudlog.event("heartbeat lost", deviceState=health)
  except Exception:
    cloudlog.exception("pandad.uncaught_exception")

  params = Params()
  drop_stale_flash_request(params)
  count = 0
  while not do_exit:
    try:
      cloudlog.event("pandad.flash_and_connect", count=count)
      count += 1

      HARDWARE.reset_internal_panda()
      flashed = take_flash_request(params) and forced_flash(params)
      if not flashed and not panda_ready():
        flash_panda()
        assert panda_ready(), "panda not ready after flashing"

      # run real pandad
      os.environ['MANAGER_DAEMON'] = 'pandad'
      process = subprocess.Popen(["./pandad"], cwd=os.path.join(BASEDIR, "openpilot/selfdrive/pandad"))
      process.wait()
    except Exception:
      cloudlog.exception("pandad.uncaught_exception")


if __name__ == "__main__":
  main()
