"""TOP: the forced car model on the small (mici) settings panel"""
import inspect
from unittest import mock

from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.layouts.settings.top_common import CAR_MODEL_DESC, NOT_SELECTED
from openpilot.selfdrive.ui.mici.layouts.settings.top import AUTO_DETECT, TopLayoutMici


class FakeParams:
  def __init__(self, car):
    self.car = car

  def get(self, key, block=False, return_default=False):
    assert key == "CarModel"
    return self.car


def panel(car) -> TopLayoutMici:
  p = object.__new__(TopLayoutMici)  # just what _car_value reads, no UI
  vars(p).update(_params=FakeParams(car), _car_list_loading=False)
  return p


class TestMiciCarModel(OpenpilotTestCase):
  def test_automatic(self):
    # the opview app writes NOT_SELECTED for automatic detection, launch_env.sh reads it that way too
    for car in (None, "", NOT_SELECTED):
      assert panel(car)._selected_car() == "" and panel(car)._car_value() == AUTO_DETECT, car

  def test_forced(self):
    assert panel("TOYOTA_PRIUS_V")._selected_car() == "TOYOTA_PRIUS_V"
    # elide_value measures with the loaded font: no UI here
    with mock.patch("openpilot.selfdrive.ui.mici.layouts.settings.top.elide_value", side_effect=lambda s: s):
      assert panel("TOYOTA_PRIUS_V")._car_value() == "TOYOTA PRIUS V"

  def test_says_it_applies_after_a_restart(self):
    # TOP (F-14): launch_env.sh reads it when the device starts; the tici's settings said so, the mici's said nothing
    assert "description=tr(CAR_MODEL_DESC)" in inspect.getsource(TopLayoutMici.__init__)
    assert "Reboot the device to apply." in CAR_MODEL_DESC
