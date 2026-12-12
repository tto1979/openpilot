"""TOP: mapd gets the car's position only while it's current, and old speed limits aren't published as valid"""
from types import SimpleNamespace
from unittest import mock

from openpilot.cereal import log
from openpilot.common.test import OpenpilotTestCase
from openpilot.top.mapd.live_map_data import osm_map_data
from openpilot.top.mapd.live_map_data.osm_map_data import POSITION_STALE_S, OsmMapData


class FakeMemParams:
  def __init__(self, speed_limit: float = 13.9):
    self.values = {"MapSpeedLimit": speed_limit}
    self.puts: list[bytes] = []

  def get(self, key, **kw):
    return self.values.get(key)

  def put(self, key, value, block=False):
    if key == "LastGPSPosition":
      self.puts.append(value)
    self.values[key] = value


def location(valid: bool, lat: float = 25.03, lon: float = 121.56):
  status = log.LiveLocationKalman.Status.valid if valid else log.LiveLocationKalman.Status.uninitialized
  return SimpleNamespace(status=status, gpsOK=valid,
                         positionGeodetic=SimpleNamespace(valid=valid, value=[lat, lon, 0.]),
                         calibratedOrientationNED=SimpleNamespace(value=[0., 0., 0.5]))


class TestOsmMapData(OpenpilotTestCase):
  def _data(self):
    data = OsmMapData()
    self.mem = FakeMemParams()
    self.pm = mock.MagicMock()
    vars(data).update(mem_params=self.mem, pm=self.pm)
    return data

  def _tick(self, data, t: float, valid: bool):
    vars(data).update(sm={'liveLocationKalman': location(valid)})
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

  def test_saved_position_isnt_current(self):
    # the position saved from an earlier drive isn't where the car is
    data = self._data()
    data.last_position = osm_map_data.Coordinate(25.0, 121.5)
    msg = self._tick(data, 100., False)
    assert self.mem.puts == [] and not msg.liveMapDataTOP.speedLimitValid
