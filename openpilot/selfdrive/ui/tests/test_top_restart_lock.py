"""TOP: toggles that restart openpilot can't be flipped while it steers, engaged or with ALKA alone (F-04, F-17)"""
from types import SimpleNamespace
from unittest import mock

from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.layouts.settings import top as tici_top
from openpilot.selfdrive.ui.layouts.settings.top_common import restart_locked
from openpilot.selfdrive.ui.mici.layouts.settings import top as mici_top

STATES = ((False, False), (True, False), (False, True), (True, True))  # (engaged, alka_active)


class FakeParams:
  def __init__(self):
    self.values: dict[str, bool] = {}

  def put_bool(self, key, value, block=False):
    self.values[key] = value


class FakeControl:
  """the tici toggle's action item, or a mici BigParamControl"""
  def __init__(self):
    self.enabled = None
    self.state = None

  def set_enabled(self, enabled):
    self.enabled = enabled

  def set_state(self, state):
    self.state = state

  set_checked = set_state

  def is_enabled(self) -> bool:
    return self.enabled() if callable(self.enabled) else bool(self.enabled)


class TestRestartLock(OpenpilotTestCase):
  def test_restart_locked(self):
    for engaged, alka in STATES:
      assert restart_locked(engaged, alka) == (engaged or alka)

  def test_steering(self):
    for module in (tici_top, mici_top):
      for engaged, alka in STATES:
        with mock.patch.object(module, "ui_state", SimpleNamespace(engaged=engaged, alka_active=alka)):
          assert module.steering() == (engaged or alka), (module.__name__, engaged, alka)

  def _check_lag(self, module, lock):
    """lock(nnff_on) locks the lag toggle; the lock has to follow steering live, and NNFF"""
    for nnff_on in (False, True):
      control = lock(nnff_on)
      for engaged, alka in STATES:
        with mock.patch.object(module, "ui_state", SimpleNamespace(engaged=engaged, alka_active=alka)):
          assert control.is_enabled() == (not nnff_on and not engaged and not alka), (module.__name__, nnff_on, engaged, alka)
      if nnff_on:
        assert control.state is True

  def test_tici_lag_toggle(self):
    def lock(nnff_on):
      page = object.__new__(tici_top.TopLayout)
      control = FakeControl()
      vars(page).update(_params=FakeParams(), _toggles={"DisableLateralLagLearning": SimpleNamespace(action_item=control)})
      page._lock_lag_toggle(nnff_on)
      return control
    self._check_lag(tici_top, lock)

  def test_mici_lag_toggle(self):
    def lock(nnff_on):
      page = object.__new__(mici_top.TopLayoutMici)
      control = FakeControl()
      vars(page).update(_params=FakeParams(), _toggles={"DisableLateralLagLearning": control})
      page._lock_lag_toggle(nnff_on)
      return control
    self._check_lag(mici_top, lock)
