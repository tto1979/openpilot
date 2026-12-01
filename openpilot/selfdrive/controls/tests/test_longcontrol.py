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


class TestSmoothStopsApproachGuard(OpenpilotTestCase):
  """TOP: Smooth Stops guards the stop margin on the approach, before should_stop arms the settle:
  a soft APPROACH_MARGIN capped at a speed-dependent comfortable decel, and a hard STOP_HARD_MARGIN floor"""

  def _loc(self, smooth=True):
    params = Params()
    params.put_bool("ToyotaTune", True)
    params.put_bool("SmoothStops", smooth)
    CP = car.CarParams.new_message()
    CP.longitudinalTuning.kiBP = [0.]
    CP.longitudinalTuning.kiV = [0.]
    CP.stopAccel = -2.0
    return LongControl(CP)

  def _step(self, loc, v_ego, a_target, lead_distance, has_lead=True, lead_speed=0.0, frames=1):
    CS = car.CarState.new_message(vEgo=v_ego, aEgo=a_target, standstill=False)
    out = 0.
    for _ in range(frames):
      out = loc.update(True, CS, a_target, False, (-3.5, 2.0), lead_distance, has_lead, lead_speed)
    return out

  def test_soft_margin_is_comfort_capped(self):
    # Prius v rlog, 0.6 s before the driver braked: 2.37 m/s at a 4.0 m gap, plan only asking -1.5.
    # The soft margin wants far more, but asks no more than the comfort cap at this speed (2.0 m/s^2).
    loc = self._loc()
    out = self._step(loc, 2.37, -1.5, 4.0, frames=100)
    assert loc.long_control_state == LongCtrlState.pid
    assert -2.0 - 1e-6 <= out < -1.95

  def test_hard_margin_brakes_as_hard_as_needed(self):
    loc = self._loc()
    out = self._step(loc, 2.37, -1.5, 2.0, frames=100)
    assert out < -3.4

  def test_gentle_near_standstill(self):
    # creeping at 0.45 m/s inside the soft margin (Prius v rlog 00000533--1): stop the creep, but gently
    loc = self._loc()
    out = self._step(loc, 0.45, -0.1, 2.9, frames=100)
    assert -0.61 < out < -0.55

  def test_guard_onset_is_rate_limited(self):
    loc = self._loc()
    self._step(loc, 2.37, -1.5, 30.0, frames=10)  # far lead: no guard yet
    out = self._step(loc, 2.37, -1.5, 4.0)  # lead suddenly close (e.g. radar glitch)
    assert -1.5 - 0.03 < out < -1.5

  def test_guard_release_is_rate_limited(self):
    loc = self._loc()
    braking = self._step(loc, 2.37, -1.5, 4.0, frames=100)
    assert braking < -1.95
    out = self._step(loc, 2.37, -1.5, 4.0, has_lead=False)  # lead lost (radar dropout)
    assert braking < out <= braking + 0.026
    out = self._step(loc, 2.37, -1.5, 4.0, has_lead=False, frames=100)
    assert abs(out - -1.5) < 1e-6  # back on the plan once released

  def test_guard_never_softer_than_plan(self):
    loc = self._loc()
    out = self._step(loc, 2.0, -3.0, 20.0, frames=50)
    assert abs(out - -3.0) < 1e-6

  def test_guard_inactive_cases(self):
    cases = [
      {'smooth': False, 'v_ego': 2.37, 'lead_distance': 4.0},                      # toggle off: stock
      {'smooth': True, 'v_ego': 2.37, 'lead_distance': 4.0, 'has_lead': False},    # no lead
      {'smooth': True, 'v_ego': 8.0, 'lead_distance': 10.0},                       # above the final-approach speed
      {'smooth': True, 'v_ego': 2.37, 'lead_distance': 4.0, 'lead_speed': 2.0},    # lead nearly as fast: room to match it
      {'smooth': True, 'v_ego': 2.0, 'lead_distance': 4.0, 'lead_speed': 2.5},     # lead pulling away
      {'smooth': True, 'v_ego': 2.0, 'lead_distance': 12.0},                       # plenty of room
    ]
    for c in cases:
      loc = self._loc(smooth=c.pop('smooth'))
      out = self._step(loc, c.pop('v_ego'), -1.0, c.pop('lead_distance'), frames=50, **c)
      assert abs(out - -1.0) < 1e-6, c
