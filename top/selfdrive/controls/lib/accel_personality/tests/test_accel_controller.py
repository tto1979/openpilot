"""TOP: the Toyota drive mode button sets the acceleration personality on Toyotas only"""
from types import SimpleNamespace

from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.top.selfdrive.controls.lib.accel_personality.accel_controller import AccelController, AccelPersonality


class TestToyotaDriveMode(OpenpilotTestCase):
  def setup_method(self):
    self.params = Params()
    self.params.put_bool("ToyotaDriveMode", True)
    self.params.put("AccelPersonality", int(AccelPersonality.eco))

  def test_toyota_follows_the_button(self):
    controller = AccelController("toyota")
    controller.update(SimpleNamespace(accelProfile=int(AccelPersonality.sport)))
    assert controller.personality == AccelPersonality.sport
    assert self.params.get("AccelPersonality") == int(AccelPersonality.sport)

  def test_other_brands_keep_their_personality(self):
    # carStateTOP.accelProfile stays at its default, 0 (sport), where no carstate fills it
    controller = AccelController("honda")
    for _ in range(25):
      controller.update(SimpleNamespace(accelProfile=0))
    assert controller.personality == AccelPersonality.eco
    assert self.params.get("AccelPersonality") == int(AccelPersonality.eco)

  def test_toggle_off(self):
    self.params.put_bool("ToyotaDriveMode", False)
    controller = AccelController("toyota")
    for _ in range(25):
      controller.update(SimpleNamespace(accelProfile=int(AccelPersonality.sport)))
    assert controller.personality == AccelPersonality.eco
