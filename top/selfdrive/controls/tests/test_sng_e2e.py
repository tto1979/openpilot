from unittest import mock

import numpy as np

import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib import longitudinal_planner
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.modeld.constants import ModelConstants


def make_sm(v_ego: float, standstill: bool, experimental_mode: bool, lead_d: float = 3.0, lead: bool = True,
            lead_v: float = 0.0, path: float | None = None):
  """lead_v: the lead's own speed; path: how far the model's path goes (at a standstill 1 m: a red light)"""
  msgs = {s: messaging.new_message(s) for s in ('radarState', 'carState', 'carControl', 'controlsState', 'selfdriveState',
                                                 'vehicleParameters', 'modelV2', 'carStateTOP', 'liveMapDataTOP', 'gpsLocation')}
  lead_one = msgs['radarState'].radarState.leadOne
  lead_one.present = lead
  if lead:
    lead_one.dRel = lead_d
    lead_one.vRel = lead_v - v_ego
    lead_one.vLead = lead_v
    lead_one.modelProb = 1.0
  t_idxs = np.array(ModelConstants.T_IDXS)
  xs = max(v_ego, 0.1) * t_idxs if path is None else path * t_idxs / t_idxs[-1]
  msgs['modelV2'].modelV2.position.x = [float(x) for x in xs]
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

  def stand(self, planner: LongitudinalPlanner, **kwargs) -> None:
    for _ in range(2 * planner.STANDSTILL_TRANSIT_FRAMES):
      planner.update(make_sm(0.0, True, Params().get_bool("ExperimentalMode"), **kwargs))

  def test_scooter_ahead_of_the_lead_keeps_it(self):
    # standing behind a lead, a scooter rides past up to the waiting box (8-12 m, 15 km/h): until 12/17 a lead
    # driving off, back to ACC, which drove up behind it at the red light. The model decides when to go now
    planner = self._planner(False)
    self.stand(planner)
    assert planner.sng_experimental
    for d in (8., 10., 12.):
      self.stand(planner, lead_d=d, lead_v=15. / 3.6)
      assert planner.sng_experimental and Params().get_bool("ExperimentalMode"), d
    # the lead itself driving off doesn't end it at the standstill either: driving off does
    self.stand(planner, lead_d=6., lead_v=10. / 3.6)
    assert planner.sng_experimental
    for _ in range(2 * planner.STANDSTILL_TRANSIT_FRAMES):
      planner.update(make_sm(2.0, False, True, lead_d=8., lead_v=3.))
    assert not planner.sng_experimental and not Params().get_bool("ExperimentalMode")

  def test_red_light_kept_until_driving_off(self):
    # first at a red light (no lead, the model's path 1 m): a scooter riding into the path (until 12/17 the red light
    # was put out), or the path going long (a green light by its length): on until the car drives off
    planner = self._planner(False)
    self.stand(planner, lead=False)
    assert planner.sng_experimental and planner.experimental_mode_active_by_traffic_light
    self.stand(planner, lead_d=7., lead_v=15. / 3.6, path=20.)
    assert planner.sng_experimental
    self.stand(planner, lead=False, path=60.)
    assert planner.sng_experimental and Params().get_bool("ExperimentalMode")
    for _ in range(2 * planner.STANDSTILL_TRANSIT_FRAMES):
      planner.update(make_sm(2.0, False, True, lead=False))
    assert not planner.sng_experimental and not Params().get_bool("ExperimentalMode")

  def test_plans_in_experimental_mode(self):
    # the model's accel (with upstream's boost) is a candidate only in experimental mode: also while sng_e2e's is on
    planner = self._planner(False)
    for sng_experimental in (False, True):
      planner.sng_experimental = sng_experimental
      with mock.patch.object(planner.accel_boost, "update", wraps=planner.accel_boost.update) as boost:
        planner.update(make_sm(5.0, False, False, lead_d=50.))
      assert boost.called == sng_experimental
