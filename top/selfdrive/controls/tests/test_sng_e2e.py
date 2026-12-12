import time
from unittest import mock

import numpy as np

import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.modeld.constants import ModelConstants


def make_sm(v_ego: float, standstill: bool, experimental_mode: bool, lead_d: float = 3.0):
  msgs = {s: messaging.new_message(s) for s in ('radarState', 'carState', 'carControl', 'controlsState', 'selfdriveState',
                                                 'vehicleParameters', 'modelV2', 'carStateTOP', 'liveMapDataTOP', 'gpsLocation')}
  lead = msgs['radarState'].radarState.leadOne
  lead.present = True
  lead.dRel = lead_d
  lead.vRel = -v_ego
  lead.modelProb = 1.0
  msgs['modelV2'].modelV2.position.x = [float(x) for x in max(v_ego, 0.1) * np.array(ModelConstants.T_IDXS)]
  msgs['modelV2'].modelV2.position.t = [float(t) for t in ModelConstants.T_IDXS]
  msgs['modelV2'].modelV2.meta.disengagePredictions.gasPressProbs = [1.0] * 6
  msgs['carState'].carState.vEgo = v_ego
  msgs['carState'].carState.standstill = standstill
  msgs['carState'].carState.vCruise = 50.
  msgs['controlsState'].controlsState.longControlState = LongCtrlState.pid
  msgs['selfdriveState'].selfdriveState.experimentalMode = experimental_mode
  msgs['selfdriveState'].selfdriveState.enabled = True
  return {s: getattr(m, s) for s, m in msgs.items()}


class TestSngE2E(OpenpilotTestCase):
  def _drive_stop_and_go(self, planner: LongitudinalPlanner, experimental_param: bool = False) -> list[bool]:
    """approach a stopped lead, stand still behind it, drive off; the planner's sng experimental mode at each phase end"""
    states = []
    for v_ego, standstill in ((5.0, False), (0.0, True), (2.0, False)):
      for _ in range(2 * planner.STANDSTILL_TRANSIT_FRAMES):
        planner.update(make_sm(v_ego, standstill, experimental_param))
      states.append(planner.sng_experimental)
    return states

  def _planner(self, experimental_mode: bool) -> LongitudinalPlanner:
    from opendbc.car.toyota.interface import CarInterface
    from opendbc.car.toyota.values import CAR
    params = Params()
    params.put_bool("sng_e2e", True, block=True)
    params.put_bool("ExperimentalMode", experimental_mode, block=True)
    return LongitudinalPlanner(CarInterface.get_non_essential_params(CAR.TOYOTA_PRIUS_V))

  def test_temporary_experimental_mode_from_chill(self):
    # TOP drives in chill by default: sng_e2e plans in experimental mode at a standstill and goes back after
    assert self._drive_stop_and_go(self._planner(False)) == [False, True, False]

  def test_experimental_mode_param_untouched(self):
    # TOP: the driver's ExperimentalMode stays as it is: sng_e2e doesn't turn it on (it stayed on after a plannerd
    # restart), nor off when the driver had it on
    for experimental in (False, True):
      self._drive_stop_and_go(self._planner(experimental), experimental)
      time.sleep(0.2)  # a non-blocking write would land by now
      assert Params().get_bool("ExperimentalMode") == experimental

  def test_plans_in_experimental_mode(self):
    # the model's accel (with upstream's boost) is a candidate only in experimental mode: also while sng_e2e's is on
    planner = self._planner(False)
    for sng_experimental in (False, True):
      planner.sng_experimental = sng_experimental
      with mock.patch.object(planner.accel_boost, "update", wraps=planner.accel_boost.update) as boost:
        planner.update(make_sm(5.0, False, False, lead_d=50.))
      assert boost.called == sng_experimental
