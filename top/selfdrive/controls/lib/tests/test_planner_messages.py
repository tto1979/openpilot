"""TOP: the longitudinal maneuver tests (selfdrive/test/longitudinal_maneuvers, CI only: they need acados) hand the planner
a dict of messages, not a SubMaster. LongitudinalPlannerTOP takes the same dict here, without acados: a SubMaster-only
use on its path (sm.alive, sm.valid) broke all those tests once (122f4c3, F-15). Also with what they never send: a car
speed limit, a GPS fix with map limits."""
import ast
import importlib.util
import math
import time
from typing import Any

from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR
from opendbc.car.structs import car
from openpilot.cereal import custom, log
from openpilot.common.test import OpenpilotTestCase
from openpilot.top.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerTOP

SpeedLimitSource = custom.LongitudinalPlanTOP.SpeedLimit.Source
MANEUVER = "openpilot.selfdrive.test.longitudinal_maneuvers.maneuver"


def maneuver_services() -> set[str]:
  """The services the maneuver tests' _make_messages() returns, read from its source (importing it needs acados)"""
  spec = importlib.util.find_spec(MANEUVER)
  assert spec is not None and spec.origin is not None
  tree = ast.parse(open(spec.origin).read())
  make = next(node for node in ast.walk(tree) if isinstance(node, ast.FunctionDef) and node.name == "_make_messages")
  returned = next(node.value for node in ast.walk(make) if isinstance(node, ast.Return) and isinstance(node.value, ast.Dict))
  return {key.value for key in returned.keys if isinstance(key, ast.Constant) and isinstance(key.value, str)}


def messages(car_limit: float = 0., fix: bool = False, map_limit: float = 0., enabled: bool = False) -> dict:
  """As the maneuver tests make them, but for the limits and the fix"""
  gps = log.GpsLocationData(hasFix=fix, unixTimestampMillis=int(time.time() * 1e3) if fix else 0)  # noqa: TID251 - GPS time
  return {
    'radarState': log.RadarState(),
    'modelV2': log.ModelDataV2(),
    'carState': car.CarState(vEgo=20., vCruise=100.),
    'controlsState': log.ControlsState(),
    'selfdriveState': log.SelfdriveState(),
    'vehicleParameters': log.VehicleParameters(),
    'carControl': car.CarControl(enabled=enabled, orientationNED=[0., 0., 0.]),
    'carStateTOP': custom.CarStateTOP(speedLimit=car_limit),
    'liveMapDataTOP': custom.LiveMapDataTOP(speedLimit=map_limit, speedLimitValid=map_limit > 0.),
    'gpsLocation': gps,
    'gpsLocationExternal': gps,
  }


class TestPlannerMessages(OpenpilotTestCase):
  def test_same_services_as_the_maneuver_tests(self):
    assert set(messages()) == maneuver_services()

  def test_dict_of_messages(self):
    CP = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)  # as the maneuver tests
    cases = ((0., False, 0.), (25., False, 0.), (float("nan"), False, 0.), (0., True, 20.), (25., True, 20.))
    for car_limit, fix, map_limit in cases:
      for enabled in (False, True):
        planner = LongitudinalPlannerTOP(CP)
        sm: Any = messages(car_limit, fix, map_limit, enabled)  # a dict where a SubMaster is declared, as the maneuver tests do
        for _ in range(3):
          v_target, a_target = planner.update_targets(sm, 20., 0., 30.)
        case = (car_limit, fix, map_limit, enabled)
        assert math.isfinite(v_target) and math.isfinite(a_target), case
        assert planner.resolver.limit_solutions[SpeedLimitSource.car] == (car_limit if car_limit > 0. else 0.), case
        assert planner.resolver.limit_solutions[SpeedLimitSource.map] == map_limit, case

  def test_engage_forgets_the_last_limit(self):
    # TOP (F-06): a limit seen before openpilot engaged isn't kept into the engagement; one lost while engaged is
    planner = LongitudinalPlannerTOP(CarInterface.get_non_essential_params(CAR.HONDA_CIVIC))

    def update(car_limit: float, enabled: bool) -> float:
      sm: Any = messages(car_limit=car_limit, enabled=enabled)
      planner.update_targets(sm, 20., 0., 30.)
      return planner.resolver.speed_limit_last

    assert update(25., False) == 25.  # disengaged, a limit
    assert update(0., False) == 25.   # kept while disengaged too (up to LIMIT_LAST_MAX_DISTANCE)
    assert update(0., True) == 0.     # engaged: not the one from before
    assert update(30., True) == 30.
    assert update(0., True) == 30.    # lost while engaged: kept
