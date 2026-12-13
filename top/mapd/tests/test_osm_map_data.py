"""TOP: mapd gets the car's position only while it's current, and old speed limits aren't published as valid"""
import json
import math
from types import SimpleNamespace
from typing import Any
from unittest import mock

from openpilot.cereal import log
from openpilot.common.test import OpenpilotTestCase
from openpilot.top.mapd.live_map_data import osm_map_data
from openpilot.top.mapd.live_map_data.osm_map_data import POSITION_STALE_S, OsmMapData


class FakeMemParams:
  def __init__(self, speed_limit: float = 13.9):
    self.values: dict[str, Any] = {"MapSpeedLimit": speed_limit}
    self.puts: list[bytes] = []

  def get(self, key, **kw):
    return self.values.get(key)

  def put(self, key, value, block=False):
    if key == "LastGPSPosition":
      self.puts.append(value)
    self.values[key] = value


def location(valid: bool, lat: float = 25.03, lon: float = 121.56, yaw: float = 0.5):
  status = log.LiveLocationKalman.Status.valid if valid else log.LiveLocationKalman.Status.uninitialized
  return SimpleNamespace(status=status, gpsOK=valid,
                         positionGeodetic=SimpleNamespace(valid=valid, value=[lat, lon, 0.]),
                         calibratedOrientationNED=SimpleNamespace(value=[0., 0., yaw]))


class FakeSM(dict):
  def __init__(self, llk, alive: bool = True, mapd: bool = True):
    processes = [SimpleNamespace(name="mapd_manager", running=True), SimpleNamespace(name="mapd", running=mapd)]
    super().__init__(liveLocationKalman=llk, managerState=SimpleNamespace(processes=processes))
    self.alive = {'liveLocationKalman': alive, 'managerState': True}


class TestOsmMapData(OpenpilotTestCase):
  def _data(self):
    data = OsmMapData()
    self.mem = FakeMemParams()
    self.pm = mock.MagicMock()
    vars(data).update(mem_params=self.mem, pm=self.pm)
    return data

  def _tick(self, data, t: float, valid: bool, alive: bool = True, mapd: bool = True, **llk):
    vars(data).update(sm=FakeSM(location(valid, **llk), alive, mapd))
    with mock.patch.object(osm_map_data.time, "monotonic", return_value=t):
      data.update_location()
    data.publish()
    return self.pm.send.call_args[0][1]

  def test_position_and_limit_only_while_current(self):
    data = self._data()
    msg = self._tick(data, 100., True)
    assert len(self.mem.puts) == 1 and msg.valid and msg.liveMapDataTOP.speedLimitValid
    # a short loss: still the position from a moment ago
    msg = self._tick(data, 100. + POSITION_STALE_S - 1., False)
    assert len(self.mem.puts) == 2 and msg.liveMapDataTOP.speedLimitValid
    # lost for longer: not written for mapd, its speed limit not valid
    for t in (100. + POSITION_STALE_S + 0.1, 200.):
      msg = self._tick(data, t, False)
      assert len(self.mem.puts) == 2 and not msg.valid and not msg.liveMapDataTOP.speedLimitValid
    # back
    msg = self._tick(data, 201., True)
    assert len(self.mem.puts) == 3 and msg.liveMapDataTOP.speedLimitValid

  def test_only_while_mapd_runs(self):
    # TOP (F-06, F-08): mapd's limits are params it leaves as they were when it stops or crashes: not valid then
    data = self._data()
    for mapd in (True, False, True):
      msg = self._tick(data, 100., True, mapd=mapd)
      assert msg.valid == mapd and msg.liveMapDataTOP.speedLimitValid == mapd, mapd
    sm = FakeSM(location(True))
    sm["managerState"] = SimpleNamespace(processes=[])  # none received yet: not known to run
    vars(data).update(sm=sm)
    data.publish()
    assert not self.pm.send.call_args[0][1].valid

  def test_saved_position_isnt_current(self):
    # the position saved from an earlier drive isn't where the car is
    data = self._data()
    data.last_position = osm_map_data.Coordinate(25.0, 121.5)
    msg = self._tick(data, 100., False)
    assert self.mem.puts == [] and not msg.liveMapDataTOP.speedLimitValid

  def test_localizer_not_sending(self):
    # TOP (F-39): SubMaster keeps the last message once the localizer stops: its valid position isn't current
    data = self._data()
    self._tick(data, 100., True)
    for t in (100. + POSITION_STALE_S + 0.1, 200.):
      msg = self._tick(data, t, True, alive=False)
      assert len(self.mem.puts) == 1 and not msg.valid and not msg.liveMapDataTOP.speedLimitValid, t

  def test_position_that_isnt_a_place(self):
    data = self._data()
    for lat, lon in ((math.nan, 121.56), (25.03, math.inf), (91., 121.56), (25.03, -181.)):
      msg = self._tick(data, 100., True, lat=lat, lon=lon)
      assert self.mem.puts == [] and not msg.liveMapDataTOP.speedLimitValid, (lat, lon)
    # a heading that isn't a number, or isn't one in degrees (inf after the conversion), is left out; the position still goes
    for t, yaw in ((101., math.nan), (101.5, 1e308)):
      self._tick(data, t, True, yaw=yaw)
      assert json.loads(self.mem.puts[-1]) == {"latitude": 25.03, "longitude": 121.56}, yaw
    self._tick(data, 102., True)
    assert abs(json.loads(self.mem.puts[-1])["bearing"] - math.degrees(0.5)) < 1e-9

  def test_limit_ahead_from_mapd(self):
    # TOP (F-44): whatever mapd left in NextMapSpeedLimit: what isn't a limit at a place is none, not a crash
    data = self._data()
    data.last_position = osm_map_data.Coordinate(25.03, 121.56)
    for section in (None, [], "x", 5, {}, {"speedlimit": "x", "latitude": 25.04, "longitude": 121.56},
                    {"speedlimit": True, "latitude": 25.04, "longitude": 121.56}, {"speedlimit": 22.2},
                    {"speedlimit": 22.2, "latitude": 0, "longitude": 0}, {"speedlimit": 22.2, "latitude": "25", "longitude": 121.56},
                    {"speedlimit": math.nan, "latitude": 25.04, "longitude": 121.56}, {"speedlimit": -5, "latitude": 25.04, "longitude": 121.56},
                    {"speedlimit": 22.2, "latitude": 95., "longitude": 121.56}):
      self.mem.values["NextMapSpeedLimit"] = section
      assert data.get_next_speed_limit_and_distance() == (0., 0.), section
      data.publish()  # and the message goes out
    self.mem.values["NextMapSpeedLimit"] = {"speedlimit": 22.2, "latitude": 25.04, "longitude": 121.56}
    limit, distance = data.get_next_speed_limit_and_distance()
    assert limit == 22.2 and 1100. < distance < 1125., distance  # 0.01 degrees of latitude
    data.last_position = None  # no position: nothing to measure from
    assert data.get_next_speed_limit_and_distance() == (0., 0.)
    # one coordinate 0 is a place: on the equator, on the prime meridian
    data.last_position = osm_map_data.Coordinate(0.01, 32.5)
    self.mem.values["NextMapSpeedLimit"] = {"speedlimit": 22.2, "latitude": 0., "longitude": 32.5}
    limit, distance = data.get_next_speed_limit_and_distance()
    assert limit == 22.2 and 1100. < distance < 1125., distance
    data.last_position = osm_map_data.Coordinate(51.47, 0.01)
    self.mem.values["NextMapSpeedLimit"] = {"speedlimit": 13.9, "latitude": 51.48, "longitude": 0}
    assert data.get_next_speed_limit_and_distance()[0] == 13.9

  def test_limit_past_any_posted_one(self):
    # TOP (F-51): 255 km/h let a unit mistake through (km/h read as mph); posted limits reach 150 km/h
    data = self._data()
    for kph, valid in ((130., True), (150., True), (93. * 1.609344, True), (152., False), (100. * 1.609344, False),
                       (255., False)):
      self.mem.values["MapSpeedLimit"] = kph / 3.6
      msg = self._tick(data, 100., True)
      assert msg.liveMapDataTOP.speedLimitValid == valid, kph
