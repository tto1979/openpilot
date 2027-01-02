"""TOP: more steering torque in low speed turns (turn_torque.py): only while the wheel is behind, never past what the model asks"""
import math
from typing import Any
from unittest import mock

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.realtime import DT_CTRL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls import controlsd
from openpilot.selfdrive.controls.tests.test_maneuver_plan import Messages
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.top.selfdrive.controls.lib import turn_torque as tt
from openpilot.top.selfdrive.controls.lib.turn_torque import TurnTorque, turn_torque_supported
from opendbc.car.car_helpers import interfaces
from opendbc.car.toyota.values import CAR as TOYOTA

V = 6.  # m/s, 22 km/h
TURN = 0.06  # 1/m


def model(curvature=TURN, ahead=None, v=V, lane_change=log.LaneChangeState.off):
  """asks for this curvature, its way goes on with another one (right positive)"""
  md: Any = messaging.new_message('modelV2').modelV2
  t = list(ModelConstants.T_IDXS)
  md.orientationRate.t = md.velocity.t = t
  md.orientationRate.z = [(curvature if ahead is None else ahead) * v] * len(t)
  md.velocity.x = [v] * len(t)
  md.action.desiredCurvature = curvature
  md.meta.laneChangeState = lane_change
  return md


def settle(md, v=V, curvature=0., desired=None, driver=0., active=True, secs=2., T=None):
  T = T or TurnTorque()
  desired = md.action.desiredCurvature if desired is None else desired
  for k in range(int(secs / DT_CTRL)):
    out = T.update(active, md, k % 5 == 0, v, curvature, desired, driver)
  return out


class TestTurnTorque(OpenpilotTestCase):
  def test_toward_the_turn(self):
    # the torque is left positive, the curvatures right positive
    right, left = settle(model(TURN)), settle(model(-TURN))
    assert right < -0.1 and left > 0.1 and math.isclose(right, -left)
    assert abs(right) <= tt.TORQUE_MAX

  def test_nothing_once_it_turns_as_asked(self):
    # nor with a way ahead that is tighter: the car never turns in further than the model asks now because of this
    for s in (1., -1.):
      for curvature in (TURN, TURN + 0.001, TURN + 0.05):
        for ahead in (TURN, TURN + 0.05):
          assert settle(model(s * TURN, s * ahead), curvature=s * curvature) == 0.
    # less and less as it gets there
    added = [abs(settle(model(ahead=TURN + 0.02), curvature=TURN - behind)) for behind in (0.03, 0.008, 0.004, 0.001, 0.)]
    assert added == sorted(added, reverse=True) and added[-1] == 0.

  def test_ahead(self):
    # a way ahead that's tighter adds to it, a wider one or one to the other side takes nothing away
    behind = TURN - 0.01
    usual = abs(settle(model(), curvature=behind))
    assert abs(settle(model(ahead=TURN + 0.01), curvature=behind)) > usual
    assert math.isclose(abs(settle(model(ahead=TURN + 0.2), curvature=behind)), abs(settle(model(ahead=TURN + tt.AHEAD_MAX), curvature=behind)), rel_tol=1e-5)
    for ahead in (0.02, 0., -TURN):
      assert math.isclose(abs(settle(model(ahead=ahead), curvature=behind)), usual, rel_tol=1e-5)

  def test_only_in_low_speed_turns(self):
    assert settle(model(0.011)) == 0. and settle(model(0.)) == 0.
    assert settle(model(v=9.8), v=9.8) == 0. and settle(model(v=20.), v=20.) == 0. and settle(model(v=1.), v=1.) == 0.
    assert abs(settle(model(v=9.), v=9.)) < abs(settle(model(v=8.), v=8.))

  def test_driver(self):
    for s in (1., -1.):  # s: right, the torques left positive
      md = model(s * TURN)
      usual = settle(md)
      assert settle(md, driver=s * tt.AGAINST_BP[1]) == 0.  # against the turn
      assert abs(settle(md, driver=s * 50.)) < abs(usual) and settle(md, driver=s * 15.) == usual
      assert settle(md, driver=-s * 300.) == usual  # helping it
      # let go of within a fifth of a second, from all of it
      T = TurnTorque()
      settle(md, T=T)
      assert settle(md, driver=s * 200., secs=0.2, T=T) == 0.

  def test_lane_change_and_not_steering(self):
    for state in ('preLaneChange', 'laneChangeStarting', 'laneChangeFinishing'):
      assert settle(model(lane_change=getattr(log.LaneChangeState, state))) == 0.
    T = TurnTorque()
    assert settle(model(), T=T) != 0. and T.update(False, model(), True, V, 0., TURN, 0.) == 0. and T.torque == 0.

  def test_steps(self):
    T, md, last = TurnTorque(), model(ahead=TURN + 0.02), 0.
    for k in range(300):
      out = T.update(True, md, k % 5 == 0, V, 0. if k < 100 else TURN, TURN if k < 200 else -TURN, 0.)
      # one way or the other, no more in a frame than these; a turn the other way starts from nothing
      assert abs(out) <= abs(last) + tt.RISE * DT_CTRL + 1e-9 and (out * last < 0. or abs(out) >= abs(last) - tt.FALL * DT_CTRL - 1e-9 or out == 0.)
      last = out

  def test_bad_input(self):
    nan, inf = float("nan"), float("inf")
    for bad in (nan, inf, -inf):
      for kwargs in ({'v': bad}, {'curvature': bad}, {'desired': bad}, {'driver': bad}):
        assert settle(model(), **kwargs) == 0., (bad, kwargs)
      assert math.isclose(settle(model(ahead=bad), curvature=TURN - 0.01), settle(model(), curvature=TURN - 0.01), rel_tol=1e-5)
    empty: Any = messaging.new_message('modelV2').modelV2
    empty.action.desiredCurvature = TURN
    assert abs(settle(empty)) > 0.1  # no way ahead: what it asks for now is enough
    T = TurnTorque()
    settle(model(), v=nan, T=T)
    assert settle(model(), T=T) == settle(model())  # nothing kept of it

  def test_model_read_once_a_message(self):
    T, md = TurnTorque(), model()
    T.update(True, md, True, V, 0., TURN, 0.)
    with mock.patch.object(tt.np, "interp", wraps=tt.np.interp) as interp:
      T.update(True, md, False, V, 0., TURN, 0.)
      without = interp.call_count
      T.update(True, md, True, V, 0., TURN, 0.)
    assert interp.call_count == 2 * without + 2


def controls(car, on: bool) -> controlsd.Controls:
  params = Params()
  CP = interfaces[car].get_non_essential_params(car)
  params.put("CarParams", CP.to_bytes(), block=True)
  params.put_bool(tt.PARAM, on, block=True)
  with mock.patch.object(controlsd.messaging, "SubMaster", Messages), mock.patch.object(controlsd.messaging, "PubMaster"):
    c = controlsd.Controls()
  sm: Any = c.sm
  sm['carState'].vEgo = V
  sm['selfdriveState'].enabled = sm['selfdriveState'].active = True
  sm['vehicleParameters'].stiffnessFactor, sm['vehicleParameters'].steerRatio = 1., CP.steerRatio
  # the wheel a little behind, so that the controller alone doesn't ask for all of the torque
  sm['modelV2'] = model(0.02, 0.03)
  sm['carState'].steeringAngleDeg = -math.degrees(c.VM.get_steer_from_curvature(0.016, V, 0.))
  return c


class TestControlsd(OpenpilotTestCase):
  def torque(self, c, frames=100) -> float:
    for _ in range(frames):
      CC, _ = c.state_control()
    assert CC.latActive
    return float(CC.actuators.torque)

  def test_cars(self):
    assert controls(TOYOTA.TOYOTA_PRIUS_V, True).turn_torque is not None
    assert controls(TOYOTA.TOYOTA_PRIUS_V, False).turn_torque is None
    assert controls(TOYOTA.TOYOTA_RAV4, True).turn_torque is None
    CP = interfaces[TOYOTA.TOYOTA_PRIUS_V].get_non_essential_params(TOYOTA.TOYOTA_PRIUS_V)
    CP.passive = True
    assert not turn_torque_supported(CP)

  def test_added(self):
    on, off = controls(TOYOTA.TOYOTA_PRIUS_V, True), controls(TOYOTA.TOYOTA_PRIUS_V, False)
    on_torque, off_torque = self.torque(on), self.torque(off)
    assert on.turn_torque is not None and on_torque < off_torque < 0.
    assert on_torque >= -1. and math.isclose(on_torque, max(off_torque + on.turn_torque.torque, -1.), abs_tol=1e-6)

  def test_a_controller_without_a_number(self):
    # min and max give 1, all of the torque, for a NaN: it has to stay the 0 controlsd makes of it
    c = controls(TOYOTA.TOYOTA_PRIUS_V, True)
    self.torque(c)
    for bad in (float("nan"), float("inf")):
      with mock.patch.object(c.LaC, "update", return_value=(bad, 0., log.ControlsState.LateralTorqueState.new_message())):
        assert self.torque(c, 1) == 0.

  def test_not_on_the_maneuver_tools_plan(self):
    c = controls(TOYOTA.TOYOTA_PRIUS_V, True)
    self.torque(c)
    assert c.turn_torque is not None and c.turn_torque.torque != 0.
    sm: Any = c.sm
    sm['lateralManeuverPlan'].desiredCurvature = 0.02
    sm.valid['lateralManeuverPlan'] = True
    self.torque(c, 1)
    assert c.turn_torque.torque == 0.
