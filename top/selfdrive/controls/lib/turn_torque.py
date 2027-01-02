"""TOP: more of the steering torque a car has, sooner, in low speed turns (TurnTorque).

The Prius v's EPS takes 1500 of torque and no more, and openpilot gets there at 15 a frame: a second from nothing. In
turns at junctions the steering controller asked for it late, when the wheel was already well behind what the model asked
for, so the driver had to help. This adds torque to the controller's while the wheel is behind:

  gap     what the model asks for now (controlsd's desired curvature) less what the car does (the steering angle's),
          toward the turn. Torque for it, on top of the controller's own
  ahead   what the model's own way has LOOKAHEAD_T from now, where that's tighter than what it asks for now (up to
          AHEAD_MAX): the torque is on its way a second, so it starts for the turn that is coming
  behind  how far the wheel is behind, 0..1 over BEHIND. Both parts are multiplied with it: nothing is added once the car
          turns as the model asks now, so the car never turns in further than the model's request because of this

Nothing is added on a road that is nearly straight (CURVATURE_BP), above 35 km/h (SPEED_BP), during a lane change, or
while the driver steers against the turn (AGAINST_BP). Helping the turn is no reason to stop: that is the driver making up
for what is missing. The torque then goes through everything the controller's own does: carcontroller's and panda's limits
(1500, 15 a frame, 350 over the EPS's own) are as they were. What looks at the controller's own output starts above these
speeds: the alert for a turn past the steering limit at 36 km/h, torqued at 54, lagd at 80.

Only for the cars in CARS: the numbers are from the Prius v's own rlogs (routes a2adabc3165216a5/00000014,
d668161d8865317a/00000071 and 0000007f). Closed loop on their 35 turns at 8-35 km/h, with this controller and NNFF, the
recorded modelV2 and a wheel model fitted on the same logs (the driver's help taken out): the wheel is 24 degrees behind
on average instead of 29, and half way in 0.26 s after the request instead of 0.35 s. All of the gap together is 8% less
(5-11%; 4% with the official torque controller), 5-10% with a wheel 25% stiffer or softer, 30% more friction, or 0.1 s more
delay, and the wheel isn't further over the request than without it. That is most of what there is: asking for all of 1500
whenever the wheel is behind gives 9%. The rest is the limit itself (49% of the gap) and the second it takes to get there
(34%). Over the whole drives (64 min of steering) it adds torque for 1 min. Not driven yet (2027-01-02).
"""
import math

import numpy as np

from openpilot.cereal import log
from openpilot.common.realtime import DT_CTRL
from opendbc.car.toyota.values import CAR as TOYOTA

LaneChangeState = log.LaneChangeState

PARAM = "TurnTorque"
CARS = (TOYOTA.TOYOTA_PRIUS_V, )

GAP_GAIN = 20.         # torque (1: all of it) per 1/m behind: 0.2 for 31 degrees of the wheel. About the controller's own again
AHEAD_GAIN = 50.       # torque per 1/m the way ahead is tighter
LOOKAHEAD_T = 1.0      # s
AHEAD_MAX = 0.02       # 1/m
BEHIND = 0.008         # 1/m (25 degrees of the wheel): all of it from here on
CURVATURE_BP, CURVATURE_V = [0.012, 0.02], [0., 1.]            # 1/m the model asks for: 37 to 62 degrees of the wheel
SPEED_BP, SPEED_V = [1.5, 2.5, 8.3, 9.7], [0., 1., 1., 0.]     # m/s: 9 to 30 km/h, off from 35
TORQUE_MAX = 0.6       # what is added at most
RISE, FALL = 2., 5.    # torque a second. The limits after it let 1 a second through on the way up
AGAINST_BP, AGAINST_V = [20., 80.], [1., 0.]   # driver torque against the turn: nothing is added from 80 (steeringPressed is 100)
MIN_PLAN_SPEED = 1.    # m/s, for the curvature of the way ahead


def turn_torque_supported(CP) -> bool:
  return CP.carFingerprint in CARS and not CP.passive


class TurnTorque:
  def __init__(self) -> None:
    self._plan_read = False
    self._ahead = 0.
    self.torque = 0.  # added, as actuators.torque: left positive

  def reset(self) -> None:
    self.torque = 0.

  def _read_ahead(self, model_v2, updated: bool) -> float:
    """curvature of the model's way LOOKAHEAD_T from now (right positive, as desiredCurvature), 0 if it has none"""
    if updated or not self._plan_read:
      self._plan_read = True
      self._ahead = 0.
      t, rate, speed = model_v2.orientationRate.t, model_v2.orientationRate.z, model_v2.velocity.x
      if len(t) > 1 and len(t) == len(rate) == len(speed):
        ahead = float(np.interp(LOOKAHEAD_T, t, rate)) / max(float(np.interp(LOOKAHEAD_T, t, speed)), MIN_PLAN_SPEED)
        self._ahead = ahead if math.isfinite(ahead) else 0.
    return self._ahead

  def _target(self, model_v2, updated: bool, v_ego: float, curvature: float, desired_curvature: float, driver_torque: float) -> float:
    ahead = self._read_ahead(model_v2, updated)
    if not all(math.isfinite(x) for x in (v_ego, curvature, desired_curvature, driver_torque)) or desired_curvature == 0.:
      return 0.
    if model_v2.meta.laneChangeState != LaneChangeState.off:
      return 0.
    turn = math.copysign(1., desired_curvature)  # right positive
    asked = abs(desired_curvature)
    gap = asked - turn * curvature
    weight = float(np.interp(asked, CURVATURE_BP, CURVATURE_V) * np.interp(v_ego, SPEED_BP, SPEED_V)) * min(max(gap / BEHIND, 0.), 1.)
    weight *= float(np.interp(turn * driver_torque, AGAINST_BP, AGAINST_V))  # the torques are left positive: over 0 it's against
    if weight <= 0.:
      return 0.
    tighter = min(max(turn * ahead - asked, 0.), AHEAD_MAX)
    return -turn * weight * min(GAP_GAIN * gap + AHEAD_GAIN * tighter, TORQUE_MAX)

  def update(self, active: bool, model_v2, model_updated: bool, v_ego: float, curvature: float, desired_curvature: float,
             driver_torque: float) -> float:
    """Torque to add to the controller's (-1..1, left positive). curvature: the car's, from the steering angle. Both
    curvatures right positive. Every frame, also while openpilot doesn't steer"""
    if not active:
      self.reset()
      self._read_ahead(model_v2, model_updated)
      return 0.
    target = self._target(model_v2, model_updated, v_ego, curvature, desired_curvature, driver_torque)
    if target * self.torque < 0.:  # the turn went the other way: from nothing
      self.torque = 0.
    step = (RISE if abs(target) > abs(self.torque) else FALL) * DT_CTRL
    self.torque += min(max(target - self.torque, -step), step)
    return self.torque
