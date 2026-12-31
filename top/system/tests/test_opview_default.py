"""TOP: opview on by default, for once also where the old default was stored (top/system/opview_default.py)"""
import unittest

from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.top.system.opview_default import ON_ONCE, opview_on_once


class TestOpviewDefault(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    self.params = Params()
    self.params.clear_all()

  def stored(self) -> tuple[bool, bool]:
    return self.params.get_bool("dp_dev_opview"), self.params.get_bool("OpviewStreamPairing")

  def start(self, opview: bool | None = None, pairing: bool | None = None) -> None:
    """with what was stored before it, and the defaults, as manager_init has it"""
    for key, value in (("dp_dev_opview", opview), ("OpviewStreamPairing", pairing)):
      if value is not None:
        self.params.put_bool(key, value, block=True)
      elif self.params.get(key) is None:
        self.params.put(key, self.params.get_default_value(key), block=True)
    opview_on_once(self.params)

  def test_a_new_device(self):
    self.start()
    self.assertEqual(self.stored(), (True, True))

  def test_one_that_had_top_before(self):
    # the live view of one with the pairing code off as well isn't open to anyone on the Wi-Fi by this
    for pairing in (True, False):
      self.params.clear_all()
      self.start(opview=False, pairing=pairing)
      self.assertEqual(self.stored(), (True, True), pairing)

  def test_turned_off_after_that(self):
    self.start(opview=False)
    for _ in range(2):
      self.params.put_bool("dp_dev_opview", False, block=True)
      self.start()
      self.assertEqual(self.stored(), (False, True))

  def test_on_already(self):
    # as the driver has it, without the code too
    self.start(opview=True, pairing=False)
    self.assertEqual(self.stored(), (True, False))
    self.assertTrue(self.params.get_bool(ON_ONCE))


if __name__ == "__main__":
  unittest.main()
