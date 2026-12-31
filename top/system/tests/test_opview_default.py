"""TOP: opview on by default, for once also where the old default was stored (top/system/opview_default.py)"""
import contextlib
import os
import unittest
from unittest import mock

from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.top.system import opview_default


class TestOpviewDefault(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    self.params = Params()
    self.params.clear_all()
    self.path = opview_default.on_once_path(self.params)
    self.addCleanup(self.forget)

  def forget(self) -> None:
    with contextlib.suppress(FileNotFoundError):
      os.remove(self.path)

  def start(self, opview: bool | None = None, pairing: bool | None = None) -> tuple[bool, bool]:
    """manager_init's part, with these stored before it"""
    for key, value in (("dp_dev_opview", opview), ("OpviewStreamPairing", pairing)):
      if value is not None:
        self.params.put_bool(key, value, block=True)
    opview_default.opview_on_once(self.params)
    for key in ("dp_dev_opview", "OpviewStreamPairing"):
      if self.params.get(key) is None:
        self.params.put(key, self.params.get_default_value(key), block=True)
    return self.params.get_bool("dp_dev_opview"), self.params.get_bool("OpviewStreamPairing")

  def test_a_new_device(self):
    self.assertEqual(self.start(), (True, True))

  def test_one_that_had_top_before(self):
    # the live view of one with the pairing code off as well isn't open to anyone on the Wi-Fi by this
    for pairing in (True, False):
      self.forget()
      self.assertEqual(self.start(opview=False, pairing=pairing), (True, True), pairing)

  def test_turned_off_after_that(self):
    self.start(opview=False)
    for _ in range(2):
      self.assertEqual(self.start(opview=False), (False, True))

  def test_the_params_are_gone(self):
    # another fork was on it meanwhile, which deletes the ones it doesn't know: new again, not off for good by an older default
    self.start(opview=False)
    self.params.clear_all()
    opview_default.opview_on_once(self.params)
    self.assertTrue(self.params.get_bool("dp_dev_opview"))

  def test_on_already(self):
    # as the driver has it, without the code too
    self.assertEqual(self.start(opview=True, pairing=False), (True, False))
    self.assertTrue(os.path.exists(self.path))

  def test_it_cant_be_noted(self):
    # manager goes on
    with mock.patch.object(opview_default, "on_once_path", return_value="/nonexistent/x"):
      self.assertEqual(self.start(opview=False), (True, True))

  def test_its_beside_the_params(self):
    # one the running version doesn't know is deleted in there at every start
    self.assertNotEqual(os.path.dirname(self.path), self.params.get_param_path().rstrip("/"))


if __name__ == "__main__":
  unittest.main()
