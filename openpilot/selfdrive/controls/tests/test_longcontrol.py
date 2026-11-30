from opendbc.car.structs import car
from openpilot.common.params import Params
from openpilot.common.realtime import DT_CTRL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState, long_control_state_trans, \
                                                         START_STOP_CONFIRM_TIME, START_WINDOW_SPEED, START_WINDOW_TIME


class TestLongControlStateTransition(OpenpilotTestCase):

  def test_stay_stopped(self):
    active = True
    current_state = LongCtrlState.stopping
    next_state = long_control_state_trans(active, current_state,
                             should_stop=True, brake_pressed=False, cruise_standstill=False)
    assert next_state == LongCtrlState.stopping
    next_state = long_control_state_trans(active, current_state,
                             should_stop=False, brake_pressed=True, cruise_standstill=False)
    assert next_state == LongCtrlState.stopping
    next_state = long_control_state_trans(active, current_state,
                             should_stop=False, brake_pressed=False, cruise_standstill=True)
    assert next_state == LongCtrlState.stopping
    next_state = long_control_state_trans(active, current_state,
                             should_stop=False, brake_pressed=False, cruise_standstill=False)
    assert next_state == LongCtrlState.pid
    active = False
    next_state = long_control_state_trans(active, current_state,
                             should_stop=False, brake_pressed=False, cruise_standstill=False)
    assert next_state == LongCtrlState.off

  def test_engage(self):
    active = True
    current_state = LongCtrlState.off
    next_state = long_control_state_trans(active, current_state,
                             should_stop=True, brake_pressed=False, cruise_standstill=False)
    assert next_state == LongCtrlState.stopping
    next_state = long_control_state_trans(active, current_state,
                             should_stop=False, brake_pressed=True, cruise_standstill=False)
    assert next_state == LongCtrlState.stopping
    next_state = long_control_state_trans(active, current_state,
                             should_stop=False, brake_pressed=False, cruise_standstill=True)
    assert next_state == LongCtrlState.stopping
    next_state = long_control_state_trans(active, current_state,
                             should_stop=False, brake_pressed=False, cruise_standstill=False)
    assert next_state == LongCtrlState.pid


class TestStartDebounce(OpenpilotTestCase):
  """TOP: ToyotaTune start debounce -- a should_stop flicker right after leaving the hold must not re-enter it"""

  def _loc(self, toyota_tune=True, smooth=False):
    params = Params()
    params.put_bool("ToyotaTune", toyota_tune)
    params.put_bool("SmoothStops", smooth)
    CP = car.CarParams.new_message()
    CP.longitudinalTuning.kiBP = [0.]
    CP.longitudinalTuning.kiV = [0.]
    CP.stopAccel = -2.0
    return LongControl(CP)

  def _run(self, loc, should_stop, frames, a_target=0.2, v_ego=0.0):
    CS = car.CarState.new_message(vEgo=v_ego, aEgo=0., standstill=v_ego < 0.01)
    out = 0.
    for _ in range(frames):
      out = loc.update(True, CS, a_target, should_stop, (-3.5, 2.0))
    return out

  def _start(self, loc, release_frames=1):
    self._run(loc, True, 200)
    assert loc.long_control_state == LongCtrlState.stopping
    self._run(loc, False, release_frames)
    assert loc.long_control_state == LongCtrlState.pid

  def test_flicker_after_start_stays_in_pid(self):
    for smooth in (False, True):
      loc = self._loc(smooth=smooth)
      self._start(loc, release_frames=10 if smooth else 1)
      # Prius v rlog pattern: 0.3 s / 0.3 s / 0.2 s should_stop bursts between short releases
      for burst in (30, 29, 20, 5):
        out = self._run(loc, True, burst)
        assert loc.long_control_state == LongCtrlState.pid, smooth
        assert abs(out - 0.2) < 1e-6  # the plan's positive request survives the burst
        self._run(loc, False, 10)

  def test_persistent_stop_reenters_hold(self):
    loc = self._loc()
    self._start(loc)
    confirm = int(START_STOP_CONFIRM_TIME / DT_CTRL)
    self._run(loc, True, confirm - 1)
    assert loc.long_control_state == LongCtrlState.pid
    self._run(loc, True, 1)
    assert loc.long_control_state == LongCtrlState.stopping

  def test_no_debounce_without_toyota_tune(self):
    loc = self._loc(toyota_tune=False)
    self._start(loc)
    self._run(loc, True, 1)
    assert loc.long_control_state == LongCtrlState.stopping

  def test_window_ends_once_rolling(self):
    loc = self._loc()
    self._start(loc)
    self._run(loc, False, 1, v_ego=START_WINDOW_SPEED + 0.5)
    self._run(loc, True, 1, v_ego=START_WINDOW_SPEED + 0.5)
    assert loc.long_control_state == LongCtrlState.stopping

  def test_window_ends_after_timeout(self):
    loc = self._loc()
    self._start(loc)
    self._run(loc, False, int(START_WINDOW_TIME / DT_CTRL) + 1)
    self._run(loc, True, 1)
    assert loc.long_control_state == LongCtrlState.stopping
