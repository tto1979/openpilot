from unittest import mock

import numpy as np

import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib import longitudinal_planner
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


class BlockingParams(Params):
  """the planner writes ExperimentalMode/SngExperimental without blocking (plannerd shouldn't wait on the disk); read
  back right after, a write may not have landed yet (CI, loaded: a 0.2 s wait wasn't always enough), so the tests'
  planner writes blocking"""
  def put_bool(self, key, val, block=False):
    super().put_bool(key, val, block=True)


class TestSngE2E(OpenpilotTestCase):
  def _drive_stop_and_go(self, planner: LongitudinalPlanner, experimental_param: bool = False) -> list[bool]:
    """approach a stopped lead, stand still behind it, drive off; the planner's sng experimental mode at each phase end"""
    return [planner_state for planner_state, _ in self._drive_stop_and_go_with_param(planner, experimental_param)]

  def _drive_stop_and_go_with_param(self, planner: LongitudinalPlanner, experimental_param: bool = False) -> list[tuple[bool, bool]]:
    """as _drive_stop_and_go, with the ExperimentalMode param at each phase end (selfdrived's view: read back)"""
    params = Params()
    states = []
    for v_ego, standstill in ((5.0, False), (0.0, True), (2.0, False)):
      for _ in range(2 * planner.STANDSTILL_TRANSIT_FRAMES):
        planner.update(make_sm(v_ego, standstill, params.get_bool("ExperimentalMode")))
      states.append((planner.sng_experimental, params.get_bool("ExperimentalMode")))
    return states

  def _planner(self, experimental_mode: bool) -> LongitudinalPlanner:
    from opendbc.car.toyota.interface import CarInterface
    from opendbc.car.toyota.values import CAR
    params = Params()
    params.put_bool("sng_e2e", True, block=True)
    params.put_bool("ExperimentalMode", experimental_mode, block=True)
    with mock.patch.object(longitudinal_planner, "Params", BlockingParams):  # its writes at the start too
      return LongitudinalPlanner(CarInterface.get_non_essential_params(CAR.TOYOTA_PRIUS_V))

  def test_temporary_experimental_mode_from_chill(self):
    # TOP drives in chill by default: sng_e2e plans in experimental mode at a standstill and goes back after
    assert self._drive_stop_and_go(self._planner(False)) == [False, True, False]

  def test_experimental_mode_shows_from_chill(self):
    # TOP: sng_e2e turns ExperimentalMode on at the standstill and back off when it leaves, as in TOP01130: it shows,
    # and selfdrived takes it as experimental mode (12/12 kept it in the planner: nothing else saw it)
    states = self._drive_stop_and_go_with_param(self._planner(False))
    assert states == [(False, False), (True, True), (False, False)]
    assert not Params().get_bool("SngExperimental")

  def test_on_from_before_is_off_after_the_standstill(self):
    # ExperimentalMode already on (00000019--86382eabe2: on from the start of the drive): the drive after the standstill
    # is in ACC, as in TOP01130. 12/12 left it on, and the whole drive was in experimental mode
    states = self._drive_stop_and_go_with_param(self._planner(True), True)
    assert [param for _, param in states] == [True, True, False]
    assert not Params().get_bool("SngExperimental")

  def test_left_on_goes_back_off(self):
    # one sng_e2e left on (plannerd restarted, or the power went with it on) is off again when the planner starts;
    # one not marked as sng's stays until sng_e2e's next standstill ends
    params = Params()
    for marked in (True, False):
      params.put_bool("SngExperimental", marked, block=True)
      self._planner(True)
      assert params.get_bool("ExperimentalMode") == (not marked) and not params.get_bool("SngExperimental")

  def test_plans_in_experimental_mode(self):
    # the model's accel (with upstream's boost) is a candidate only in experimental mode: also while sng_e2e's is on
    planner = self._planner(False)
    for sng_experimental in (False, True):
      planner.sng_experimental = sng_experimental
      with mock.patch.object(planner.accel_boost, "update", wraps=planner.accel_boost.update) as boost:
        planner.update(make_sm(5.0, False, False, lead_d=50.))
      assert boost.called == sng_experimental
