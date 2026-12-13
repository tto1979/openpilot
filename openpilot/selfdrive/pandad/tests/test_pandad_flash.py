import inspect
import re
import unittest
from unittest import mock

from openpilot.selfdrive.pandad import pandad
from openpilot.top.system import flash_panda as flash_button


class FakePanda:
  def __init__(self, serial, bootstub=False, up_to_date=False, boots_after_flash=True, recovers=True):
    self.serial = serial
    self.bootstub = bootstub
    self._up_to_date = up_to_date
    self._boots_after_flash = boots_after_flash
    self._recovers = recovers
    self.flashed = 0
    self.recovered = 0

  def __enter__(self):
    return self

  def __exit__(self, *args):
    pass

  def get_version(self):
    return "bootstub" if self.bootstub else "DEV-0e1eb455-DEBUG"

  def up_to_date(self):
    return self._up_to_date

  def flash(self):
    self.flashed += 1
    self.bootstub = not self._boots_after_flash
    self._up_to_date = self._boots_after_flash

  def recover(self):
    self.recovered += 1
    if self._recovers:
      self.bootstub = False
      self._up_to_date = True
    return self._recovers


class TestFlashPanda(unittest.TestCase):
  """TOP: the comma three's dos panda (F4, USB) doesn't enter DFU from the GPIOs with the car on, so it's updated from its bootstub"""

  def _flash(self, device_type, pandas, force=False):
    by_serial = {p.serial: p for p in pandas}
    dfu_panda = FakePanda(None)

    def make_panda(serial=None, cli=True):
      assert cli is False
      return by_serial[serial] if serial is not None else dfu_panda

    with mock.patch.object(pandad, "HARDWARE") as hw, mock.patch.object(pandad, "Panda") as panda_cls, \
         mock.patch.object(pandad, "PandaDFU") as dfu_cls:
      hw.get_device_type.return_value = device_type
      panda_cls.side_effect = make_panda
      panda_cls.usb_list.return_value = list(by_serial)
      panda_cls.wait_for_dfu.return_value = True
      panda_cls.wait_for_panda.return_value = True
      try:
        pandad.flash_panda(force)
      finally:
        self.hw, self.panda_cls, self.dfu_cls, self.dfu_panda = hw, panda_cls, dfu_cls, dfu_panda

  def assert_no_dfu(self):
    self.hw.recover_internal_panda.assert_not_called()
    self.panda_cls.wait_for_dfu.assert_not_called()
    self.dfu_cls.assert_not_called()

  def assert_dfu(self):
    self.hw.recover_internal_panda.assert_called_once()
    self.dfu_cls.return_value.__enter__.return_value.recover.assert_called_once()
    self.assertEqual(self.dfu_panda.flashed, 1)

  def test_out_of_date_usb_panda_flashed_from_bootstub(self):
    # the reported case: TOP01120's firmware on a comma three running TOP01130
    p = FakePanda("dos")
    self._flash("tici", [p])
    self.assertEqual((p.flashed, p.recovered), (1, 0))
    self.assertFalse(p.bootstub)
    self.assert_no_dfu()

  def test_panda_in_bootstub_flashed(self):
    p = FakePanda("dos", bootstub=True)
    self._flash("tici", [p])
    self.assertEqual((p.flashed, p.recovered), (1, 0))
    self.assert_no_dfu()

  def test_app_not_booting_recovered_from_bootstub(self):
    p = FakePanda("dos", boots_after_flash=False)
    self._flash("tici", [p])
    self.assertEqual((p.flashed, p.recovered), (1, 1))
    self.assertFalse(p.bootstub)
    self.assert_no_dfu()

  def test_recover_failing_raises(self):
    p = FakePanda("dos", boots_after_flash=False, recovers=False)
    with self.assertRaises(AssertionError):
      self._flash("tici", [p])
    self.assert_no_dfu()

  def test_up_to_date_usb_panda_left_alone(self):
    p = FakePanda("dos", up_to_date=True)
    self._flash("tici", [p])
    self.assertEqual((p.flashed, p.recovered), (0, 0))
    self.assert_no_dfu()

  def test_forced_flash_reflashes_an_up_to_date_panda(self):
    # "Flash Panda" in settings
    p = FakePanda("dos", up_to_date=True)
    self._flash("tici", [p], force=True)
    self.assertEqual((p.flashed, p.recovered), (1, 0))
    self.assert_no_dfu()

  def test_each_out_of_date_usb_panda_flashed(self):
    # an aux panda on the USB-C port next to the internal one
    internal, aux = FakePanda("dos"), FakePanda("aux", up_to_date=True)
    self._flash("tici", [internal, aux])
    self.assertEqual((internal.flashed, aux.flashed), (1, 0))
    self.assert_no_dfu()

  def test_no_usb_panda_goes_through_dfu(self):
    # e.g. a panda that doesn't come up on USB at all
    self._flash("tici", [])
    self.assert_dfu()

  def test_other_devices_go_through_dfu(self):
    for device_type in ("tizi", "mici"):
      with self.subTest(device_type=device_type):
        p = FakePanda("usb")
        self._flash(device_type, [p])
        self.assertEqual(p.flashed, 0)
        self.panda_cls.usb_list.assert_not_called()
        self.assert_dfu()


class FakeParams:
  def __init__(self, offroad: bool = True):
    self.values = {"IsOffroad": offroad}

  def get(self, key, block=False):
    return self.values.get(key)

  def get_bool(self, key, block=False):
    return bool(self.values.get(key))

  def put(self, key, value, block=False):
    self.values[key] = value

  def put_bool(self, key, value, block=False):
    self.values[key] = value

  def remove(self, key):
    self.values.pop(key, None)


class TestFlashPandaButton(unittest.TestCase):
  """TOP: "Flash Panda" in settings (top/system/flash_panda.py) asks pandad.py to reflash and waits for its answer"""

  def _press(self, flash_error=None, ready=True):
    params = FakeParams()
    pandad_ran = []

    def pandad_loop():
      # ./pandad stopped: pandad.py's loop sees the request
      self.assertTrue(params.get_bool(pandad.FLASH_REQUEST))
      with mock.patch.object(pandad, "flash_panda", side_effect=flash_error) as flash, \
           mock.patch.object(pandad, "panda_ready", return_value=ready), mock.patch.object(pandad, "panda_ignition", return_value=False):
        try:
          pandad.forced_flash(params)
        except Exception:
          pass  # pandad.py logs it and loops
        flash.assert_called_once_with(force=True)
      pandad_ran.append(True)
      return True

    with mock.patch.object(flash_button, "stop_pandad", side_effect=pandad_loop):
      ok = flash_button.trigger_panda_flash(params, timeout=2.)
    self.assertEqual(pandad_ran, [True])
    self.assertFalse(params.get_bool(pandad.FLASH_REQUEST))  # taken once, even when flashing fails
    return ok, params.values.get(pandad.FLASH_RESULT)

  def test_reflashed(self):
    self.assertEqual(self._press(), (True, "ok"))

  def test_flashing_fails(self):
    ok, result = self._press(flash_error=AssertionError("panda didn't enter DFU"))
    self.assertFalse(ok)
    self.assertIn("didn't enter DFU", result)

  def test_not_ready_after_flashing(self):
    ok, result = self._press(ready=False)
    self.assertFalse(ok)
    self.assertIn("not ready", result)

  def test_no_answer(self):
    # the old button said "Flashed!" when it couldn't find pandad
    params = FakeParams()
    with mock.patch.object(flash_button, "stop_pandad", return_value=False):
      self.assertFalse(flash_button.trigger_panda_flash(params, timeout=0.6))
    self.assertFalse(params.get_bool(pandad.FLASH_REQUEST))  # withdrawn

  def test_forced_flash_returns_flashed(self):
    params = FakeParams()
    params.put_bool(pandad.FLASH_REQUEST, True)
    with mock.patch.object(pandad, "flash_panda") as flash, mock.patch.object(pandad, "panda_ready", return_value=True), \
         mock.patch.object(pandad, "panda_ignition", return_value=None):  # can't tell (bootstub): IsOffroad decides
      self.assertTrue(pandad.forced_flash(params))
    flash.assert_called_once_with(force=True)

  def test_refused_with_the_car_on(self):
    # TOP (F-11): offroad (forced, or before onroad starts) with the ignition on, or started since the button
    params = FakeParams()
    params.put_bool(pandad.FLASH_REQUEST, True)
    with mock.patch.object(pandad, "flash_panda") as flash, mock.patch.object(pandad, "panda_ignition", return_value=True):
      self.assertFalse(pandad.forced_flash(params))
    flash.assert_not_called()
    self.assertFalse(params.get_bool(pandad.FLASH_REQUEST))
    self.assertEqual(params.get(pandad.FLASH_RESULT), "refused: ignition on")

  def test_panda_ignition(self):
    def panda(bootstub=False, line=False, can=False):
      p = mock.MagicMock(bootstub=bootstub)
      p.__enter__.return_value = p
      p.health.return_value = {"ignition_line": line, "ignition_can": can}
      return p
    with mock.patch.object(pandad, "Panda") as panda_cls:
      panda_cls.wait_for_panda.return_value = True
      for kw, ignition in (({}, False), ({"line": True}, True), ({"can": True}, True), ({"bootstub": True}, None)):
        panda_cls.return_value = panda(**kw)
        self.assertEqual(pandad.panda_ignition(), ignition, kw)
      panda_cls.wait_for_panda.return_value = False
      self.assertIsNone(pandad.panda_ignition())
      panda_cls.wait_for_panda.side_effect = RuntimeError("usb")
      self.assertIsNone(pandad.panda_ignition())

  def test_stale_request_dropped_at_start(self):
    # TOP (F-11): a request left from before pandad.py started would flash at the next start, maybe with the car on
    params = FakeParams()
    params.put_bool(pandad.FLASH_REQUEST, True)
    pandad.drop_stale_flash_request(params)
    self.assertFalse(params.get_bool(pandad.FLASH_REQUEST))
    src = inspect.getsource(pandad.main)
    self.assertLess(src.index("drop_stale_flash_request(params)"), src.index("while not do_exit"))

  def test_button_needs_the_car_off(self):
    # TOP (F-11): offroad isn't the car off: forced offroad, or before onroad starts, it can be on, even driving
    assert flash_button.flash_allowed(offroad=True, ignition=False)
    assert not flash_button.flash_allowed(offroad=True, ignition=True)
    assert not flash_button.flash_allowed(offroad=False, ignition=False)
    assert not flash_button.flash_allowed(offroad=False, ignition=True)

  def test_refused_onroad(self):
    # TOP (F-11): with the car on (ALKA may be steering without openpilot engaged) the button doesn't stop ./pandad...
    params = FakeParams(offroad=False)
    with mock.patch.object(flash_button, "stop_pandad") as stop:
      self.assertFalse(flash_button.trigger_panda_flash(params, timeout=0.6))
    stop.assert_not_called()
    self.assertFalse(params.get_bool(pandad.FLASH_REQUEST))
    # ...and pandad.py doesn't flash on a request made some other way
    params.put_bool(pandad.FLASH_REQUEST, True)
    with mock.patch.object(pandad, "flash_panda") as flash:
      self.assertFalse(pandad.forced_flash(params))
    flash.assert_not_called()
    self.assertFalse(params.get_bool(pandad.FLASH_REQUEST))  # taken, not left for later
    self.assertEqual(params.get(pandad.FLASH_RESULT), "refused: onroad")

  def test_same_params_on_both_sides(self):
    self.assertEqual((flash_button.FLASH_REQUEST, flash_button.FLASH_RESULT), (pandad.FLASH_REQUEST, pandad.FLASH_RESULT))

  def test_stops_only_pandads_child(self):
    with mock.patch.object(flash_button.subprocess, "run") as run:
      run.return_value.returncode = 0
      self.assertTrue(flash_button.stop_pandad())
    pattern = run.call_args.args[0][-1]
    self.assertIsNotNone(re.search(pattern, "./pandad"))  # pandad.py starts it as ["./pandad"]
    for other in ("python3 -m openpilot.selfdrive.pandad.pandad", "openpilot.selfdrive.pandad.pandad", "./pandad_test"):
      self.assertIsNone(re.search(pattern, other), other)


if __name__ == "__main__":
  unittest.main()
