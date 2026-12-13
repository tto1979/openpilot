"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
from types import SimpleNamespace
from typing import Any

import numpy as np

import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom, log
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.car.cruise import V_CRUISE_UNSET
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.top.selfdrive.controls.lib.smart_cruise_control.vision_controller import SmartCruiseControlVision, _A_LAT_REG_MAX, \
  _MAX_PRED_LAT_ACC
from openpilot.common.test import OpenpilotTestCase

VisionState = custom.LongitudinalPlanTOP.SmartCruiseControl.VisionState


def generate_modelV2():
  model = messaging.new_message('modelV2')
  position = log.XYZTData.new_message()
  speed = 30
  position.x = [float(x) for x in (speed + 0.5) * np.array(ModelConstants.T_IDXS)]
  model.modelV2.position = position
  orientation = log.XYZTData.new_message()
  curvature = 0.05
  orientation.x = [float(curvature) for _ in ModelConstants.T_IDXS]
  orientation.y = [0.0 for _ in ModelConstants.T_IDXS]
  model.modelV2.orientation = orientation
  orientationRate = log.XYZTData.new_message()
  orientationRate.z = [float(z) for z in ModelConstants.T_IDXS]
  model.modelV2.orientationRate = orientationRate
  velocity = log.XYZTData.new_message()
  velocity.x = [float(x) for x in (speed + 0.5) * np.ones_like(ModelConstants.T_IDXS)]
  velocity.x[0] = float(speed)  # always start at current speed
  model.modelV2.velocity = velocity
  acceleration = log.XYZTData.new_message()
  acceleration.x = [float(x) for x in np.zeros_like(ModelConstants.T_IDXS)]
  acceleration.y = [float(y) for y in np.zeros_like(ModelConstants.T_IDXS)]
  model.modelV2.acceleration = acceleration

  return model


def generate_carState():
  car_state = messaging.new_message('carState')
  speed = 30
  v_cruise = 50
  car_state.carState.vEgo = float(speed)
  car_state.carState.standstill = False
  car_state.carState.vCruise = float(v_cruise * 3.6)

  return car_state


def generate_controlsState():
  controls_state = messaging.new_message('controlsState')
  controls_state.controlsState.curvature = 0.05

  return controls_state


class TestSmartCruiseControlVision(OpenpilotTestCase):

  def setup_method(self):
    self.params = Params()
    self.reset_params()
    self.scc_v = SmartCruiseControlVision()

    mdl = generate_modelV2()
    cs = generate_carState()
    controls_state = generate_controlsState()
    self.sm: Any = {'modelV2': mdl.modelV2, 'carState': cs.carState, 'controlsState': controls_state.controlsState}

  def reset_params(self):
    self.params.put_bool("SmartCruiseControlVision", True, block=True)

  def test_initial_state(self):
    assert self.scc_v.state == VisionState.disabled
    assert not self.scc_v.is_active
    assert self.scc_v.output_v_target == V_CRUISE_UNSET
    assert self.scc_v.output_a_target == 0.

  def test_system_disabled(self):
    self.params.put_bool("SmartCruiseControlVision", False, block=True)
    self.scc_v.enabled = self.params.get_bool("SmartCruiseControlVision")

    for _ in range(int(10. / DT_MDL)):
      self.scc_v.update(self.sm, True, False, 0., 0., 0.)
    assert self.scc_v.state == VisionState.disabled
    assert not self.scc_v.is_active

  def test_disabled(self):
    for _ in range(int(10. / DT_MDL)):
      self.scc_v.update(self.sm, False, False, 0., 0., 0.)
    assert self.scc_v.state == VisionState.disabled

  def test_transition_disabled_to_enabled(self):
    for _ in range(int(10. / DT_MDL)):
      self.scc_v.update(self.sm, True, False, 0., 0., 0.)
    assert self.scc_v.state == VisionState.enabled

  # TODO-TOP: mock modelV2 data to test other states


class TestVisionPlanValues(OpenpilotTestCase):
  """TOP (F-16): what the model's plan holds doesn't make v_target NaN or inf, nor raise in plannerd"""

  def _calc(self, z, x, v_ego=20.):
    scc_v = SmartCruiseControlVision()
    scc_v.long_enabled = True
    scc_v.v_ego = v_ego
    sm: Any = {'modelV2': SimpleNamespace(orientationRate=SimpleNamespace(z=list(z)), velocity=SimpleNamespace(x=list(x)))}
    scc_v._update_calculations(sm)
    return scc_v

  def test_curve(self):
    scc_v = self._calc([0.1] * 33, [20.] * 33)
    assert abs(scc_v.max_pred_lat_acc - 2.) < 1e-9 and abs(scc_v.current_lat_acc - 2.) < 1e-9
    assert abs(scc_v.v_target - 20.) < 1e-9  # 2 m/s^2 at 20 m/s: the limit itself

  def test_straight_road_is_no_target(self):
    scc_v = self._calc([0.] * 33, [20.] * 33)
    assert scc_v.v_target == V_CRUISE_UNSET and scc_v.max_pred_lat_acc == 0.  # it was inf

  def test_values_that_arent_speeds_or_rates(self):
    for z, x in (([math.nan] * 33, [20.] * 33), ([0.1] * 33, [math.nan] * 33), ([0.1] * 33, [-5.] * 33),
                 ([math.inf] * 33, [20.] * 33), ([0.1, math.nan] + [0.1] * 31, [20.] * 33)):
      scc_v = self._calc(z, x)
      for value in (scc_v.v_target, scc_v.max_pred_lat_acc, scc_v.current_lat_acc):
        assert math.isfinite(value) and value >= 0., (z[:2], x[:2], value)

  def test_empty_or_uneven_plan(self):
    for z, x in (([], []), ([0.1] * 33, []), ([], [20.] * 33)):
      scc_v = self._calc(z, x)
      assert (scc_v.v_target, scc_v.max_pred_lat_acc, scc_v.current_lat_acc) == (V_CRUISE_UNSET, 0., 0.), (len(z), len(x))
    scc_v = self._calc([0.1] * 33, [20.] * 10)  # the shorter one sets the length
    assert abs(scc_v.v_target - 20.) < 1e-9

  def test_prediction_past_what_tyres_hold(self):
    # a model output past ~10 m/s^2 (garbage) slowed the car as far as MIN_V; a real curve is under it
    scc_v = self._calc([1e30] * 33, [20.] * 33)
    assert scc_v.max_pred_lat_acc == _MAX_PRED_LAT_ACC
    assert abs(scc_v.v_target - 20. * (_A_LAT_REG_MAX / _MAX_PRED_LAT_ACC) ** 0.5) < 1e-9
    scc_v = self._calc([0.4] * 33, [20.] * 33)  # 8 m/s^2: counted as it is
    assert abs(scc_v.max_pred_lat_acc - 8.) < 1e-9
