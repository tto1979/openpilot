"""TOP: liveMapDataTOP from mapd (v2)'s mapdOut, and only while it's the car's current position's"""
import math
from types import SimpleNamespace
from unittest import mock

from openpilot.cereal import log
from openpilot.common.test import OpenpilotTestCase
from openpilot.top.mapd.live_map_data import osm_map_data
from openpilot.top.mapd.live_map_data.osm_map_data import OUTPUTS_SETTLE_S, POSITION_STALE_S, OsmMapData


def location(valid: bool, lat: float = 25.03, lon: float = 121.56, gps_ok: bool | None = None, speed: float | None = None,
             speed_valid: bool = True):
  status = log.LiveLocationKalman.Status.valid if valid else log.LiveLocationKalman.Status.uninitialized
  llk = SimpleNamespace(status=status, gpsOK=valid if gps_ok is None else gps_ok,
                        positionGeodetic=SimpleNamespace(valid=valid, value=[lat, lon, 0.]),
                        calibratedOrientationNED=SimpleNamespace(valid=valid, value=[0., 0., 0.5]))
  if speed is not None:
    llk.velocityDevice = SimpleNamespace(valid=speed_valid, value=[speed, 0., 0.])
  return llk


def mapd_out(speed_limit: float = 13.9, road_name: str = "Zhongshan Rd", next_limit: float = 0., next_distance: float = 0.):
  return SimpleNamespace(speedLimit=speed_limit, roadName=road_name, nextSpeedLimit=next_limit,
                         nextSpeedLimitDistance=next_distance, tileLoaded=True, wayId=123456, waySelectionType="current")


class FakeSM(dict):
  def __init__(self, llk, alive: bool = True, mapd: bool = True, pid: int = 4321, out=None, out_alive: bool = True,
               out_valid: bool = True):
    processes = [SimpleNamespace(name="mapd_manager", running=True, pid=1234), SimpleNamespace(name="mapd", running=mapd, pid=pid)]
    super().__init__(liveLocationKalman=llk, managerState=SimpleNamespace(processes=processes),
                     mapdOut=mapd_out() if out is None else out)
    self.alive = {'liveLocationKalman': alive, 'managerState': True, 'mapdOut': out_alive}
    self.valid = {'mapdOut': out_valid}


class TestOsmMapData(OpenpilotTestCase):
  def _data(self):
    data = OsmMapData()
    self.pm = mock.MagicMock()
    vars(data).update(pm=self.pm)
    self.out = mapd_out()
    return data

  def _tick(self, data, t: float, valid: bool, alive: bool = True, mapd: bool = True, pid: int = 4321, out_alive: bool = True,
            out_valid: bool = True, **llk):
    vars(data).update(sm=FakeSM(location(valid, **llk), alive, mapd, pid, self.out, out_alive and mapd, out_valid))
    with mock.patch.object(osm_map_data.time, "monotonic", return_value=t):
      data.update_location()
    data.publish()
    return self.pm.send.call_args[0][1]

  def _ready(self, data, t: float, **kw):
    """from a reset (mapd started, the position back) at t - OUTPUTS_SETTLE_S: current once that's passed"""
    for dt, current in ((OUTPUTS_SETTLE_S, False), (0.1, False), (0., True)):
      msg = self._tick(data, t - dt, True, **kw)
      assert msg.liveMapDataTOP.speedLimitValid == current, dt
    return msg

  def _settled(self, data, t: float, **kw):
    """as _ready, without its check that a limit's then valid"""
    for dt in (OUTPUTS_SETTLE_S, 0.1, 0.):
      msg = self._tick(data, t - dt, True, **kw)
    return msg

  def test_limit_and_name_from_mapd_out(self):
    data = self._data()
    msg = self._ready(data, 100.)
    lmd = msg.liveMapDataTOP
    assert msg.valid and lmd.speedLimitValid and abs(lmd.speedLimit - 13.9) < 1e-6 and lmd.roadName == "Zhongshan Rd"
    self.out.speedLimit = 0.  # a road without one
    msg = self._tick(data, 101., True)
    assert msg.valid and not msg.liveMapDataTOP.speedLimitValid and msg.liveMapDataTOP.roadName == "Zhongshan Rd"

  def test_only_while_position_current(self):
    data = self._data()
    self._ready(data, 100.)
    # a short loss: still the position from a moment ago
    assert self._tick(data, 100. + POSITION_STALE_S - 1., False).liveMapDataTOP.speedLimitValid
    # lost for longer: not valid
    for t in (100. + POSITION_STALE_S + 0.1, 200.):
      msg = self._tick(data, t, False)
      assert not msg.valid and not msg.liveMapDataTOP.speedLimitValid, t
    # back: mapd still has the old road until it read the GPS again, current again after OUTPUTS_SETTLE_S
    assert self._ready(data, 203.).liveMapDataTOP.speedLimitValid

  def test_only_while_mapd_runs(self):
    # TOP (F-06, F-08): SubMaster keeps mapd's last message when it stops or crashes: not valid then
    data = self._data()
    self._ready(data, 100.)
    msg = self._tick(data, 101., True, mapd=False)
    assert not msg.valid and not msg.liveMapDataTOP.speedLimitValid
    self._ready(data, 104.)
    sm = FakeSM(location(True), out=self.out)
    sm["managerState"] = SimpleNamespace(processes=[])  # none received yet: not known to run
    vars(data).update(sm=sm)
    data.publish()
    assert not self.pm.send.call_args[0][1].valid

  def test_mapd_not_sending(self):
    # running, but no mapdOut for a while (SubMaster's alive) or one it says isn't valid: not current
    data = self._data()
    self._ready(data, 100.)
    for kw in ({"out_alive": False}, {"out_valid": False}):
      msg = self._tick(data, 101., True, **kw)
      assert not msg.valid and not msg.liveMapDataTOP.speedLimitValid and msg.liveMapDataTOP.roadName == "", kw
    assert self._tick(data, 102., True).liveMapDataTOP.speedLimitValid

  def test_new_mapd_settles(self):
    # TOP (B-08): another mapd (another pid, also restarted between two ticks): its first messages, or the last of the
    # one before (SubMaster), aren't the position's yet
    data = self._data()
    self._ready(data, 100.)
    self._ready(data, 103., pid=5555)
    for t, valid in ((104., False), (104.5, False), (105., True)):
      assert self._tick(data, t, True, pid=6666).liveMapDataTOP.speedLimitValid == valid, t
    # a new drive: the position comes back after it was stale, the same mapd
    for t in (200., 300.):
      self._tick(data, t, False, pid=6666)
    assert self._ready(data, 302., pid=6666).liveMapDataTOP.speedLimitValid

  def test_saved_position_isnt_current(self):
    data = self._data()
    data.last_position = osm_map_data.Coordinate(25.0, 121.5)
    assert not self._tick(data, 100., False).liveMapDataTOP.speedLimitValid

  def test_localizer_not_sending(self):
    # TOP (F-39): SubMaster keeps the last message once the localizer stops: its valid position isn't current
    data = self._data()
    self._ready(data, 100.)
    for t in (100. + POSITION_STALE_S + 0.1, 200.):
      msg = self._tick(data, t, True, alive=False)
      assert not msg.valid and not msg.liveMapDataTOP.speedLimitValid, t

  def test_manager_not_sending(self):
    # TOP (B-30): SubMaster keeps the last managerState: a hung manager's mapd looked running forever
    data = self._data()
    self._ready(data, 100.)
    vars(data).update(sm=FakeSM(location(True), out=self.out))
    data.sm.alive['managerState'] = False
    data.publish()
    msg = self.pm.send.call_args[0][1]
    assert not msg.valid and not msg.liveMapDataTOP.speedLimitValid

  def test_road_name_only_while_current(self):
    # TOP (B-31): as the limits: with the GPS lost, mapd still has the last road, and it stayed on the HUD
    data = self._data()
    assert self._ready(data, 100.).liveMapDataTOP.roadName == "Zhongshan Rd"
    for t in (101., 103., 100. + POSITION_STALE_S - 0.1):
      assert self._tick(data, t, False).liveMapDataTOP.roadName == "Zhongshan Rd", t
    for t in (100. + POSITION_STALE_S + 0.1, 120.):
      assert self._tick(data, t, False).liveMapDataTOP.roadName == "", t

  def test_speed_limit_not_a_number(self):
    # TOP (B-33): what isn't a finite number is none
    data = self._data()
    self._ready(data, 100.)
    for value in (math.nan, math.inf, -math.inf, -5.):
      self.out.speedLimit = value
      msg = self._tick(data, 101., True)
      assert msg.liveMapDataTOP.speedLimit == 0. and not msg.liveMapDataTOP.speedLimitValid, value
    assert osm_map_data.finite_number(10 ** 400) is None and osm_map_data.finite_number(25) == 25.
    assert osm_map_data.finite_number(True) is None

  def test_needs_gps(self):
    # TOP (B-38): a position locationd calls valid but has no recent fix for (dead reckoning) isn't current
    data = self._data()
    for t in (100., 100. + OUTPUTS_SETTLE_S, 100. + POSITION_STALE_S + 0.1):
      assert not self._tick(data, t, True, gps_ok=False).liveMapDataTOP.speedLimitValid, t

  def test_position_that_isnt_a_place(self):
    data = self._data()
    for lat, lon in ((math.nan, 121.56), (25.03, math.inf), (91., 121.56), (25.03, -181.)):
      for t in (100., 100. + OUTPUTS_SETTLE_S):
        assert not self._tick(data, t, True, lat=lat, lon=lon).liveMapDataTOP.speedLimitValid, (lat, lon)

  def test_limit_ahead_from_mapd(self):
    # TOP (F-44): what isn't a limit at a distance ahead is none, not a crash nor a limit starting here
    data = self._data()
    for limit, distance in ((0., 300.), (-5., 300.), (math.nan, 300.), (math.inf, 300.), (22.2, 0.), (22.2, -10.),
                            (22.2, math.nan), (22.2, math.inf)):
      self.out.nextSpeedLimit, self.out.nextSpeedLimitDistance = limit, distance
      vars(data).update(sm=FakeSM(location(True), out=self.out))
      assert data.get_next_speed_limit_and_distance() == (0., 0.), (limit, distance)
      data.publish()  # and the message goes out
    self.out.nextSpeedLimit, self.out.nextSpeedLimitDistance = 22.2, 450.
    msg = self._ready(data, 100.)
    assert data.get_next_speed_limit_and_distance() == (22.2, 450.)
    assert msg.liveMapDataTOP.speedLimitAheadValid and msg.liveMapDataTOP.speedLimitAheadDistance == 450.
    msg = self._tick(data, 100. + POSITION_STALE_S + 0.1, False)
    assert not msg.liveMapDataTOP.speedLimitAheadValid

  def test_limit_past_any_posted_one(self):
    # TOP (F-51): 255 km/h let a unit mistake through (km/h read as mph); posted limits reach 150 km/h
    data = self._data()
    self._ready(data, 100.)
    for kph, valid in ((130., True), (150., True), (93. * 1.609344, True), (152., False), (100. * 1.609344, False),
                       (255., False)):
      self.out.speedLimit = kph / 3.6
      assert self._tick(data, 101., True).liveMapDataTOP.speedLimitValid == valid, kph

  def test_writes_no_params(self):
    # mapd v1 read the position from LastGPSPosition (/dev/shm/params), written here; v2 reads the GPS itself
    data = self._data()
    with mock.patch.object(data, "params") as params:
      self._ready(data, 100.)
    params.put.assert_not_called()
    assert not hasattr(data, "mem_params")

  def test_held_while_stopped(self):
    # TOP (B-43 for mapd v2): stopped or creeping, mapd's way and direction come from the GPS bearing, noise then (the
    # road crossing's limit at a junction's light). Held at the last ones from moving, until it moves on or creeps
    # HOLD_MAX_DISTANCE
    data = self._data()
    self.out = mapd_out(15., "中豐路", 60 / 3.6, 120.)
    self._ready(data, 100., speed=10.)
    self.out = mapd_out(25., "民族路", 0., 0.)  # stopped at the light: mapd took the road crossing
    msg = self._tick(data, 100.1, True, speed=0.3)
    assert (msg.liveMapDataTOP.speedLimit, msg.liveMapDataTOP.roadName) == (15., "中豐路")
    assert abs(msg.liveMapDataTOP.speedLimitAhead - 60 / 3.6) < 1e-4  # a Float32 in the message
    for n in range(100):  # 10 s creeping at 0.3 m/s: 3 m
      msg = self._tick(data, 100.2 + 0.1 * n, True, speed=0.3)
    assert msg.liveMapDataTOP.speedLimit == 15.
    msg = self._tick(data, 110.3, True, speed=5.)  # moving on: mapd's own
    assert (msg.liveMapDataTOP.speedLimit, msg.liveMapDataTOP.roadName) == (25., "民族路")
    # a queue: past HOLD_MAX_DISTANCE crept, mapd's own again
    msg = self._tick(data, 110.4, True, speed=1.5)
    self.out = mapd_out(15., "中豐路")
    assert self._tick(data, 110.5, True, speed=1.5).liveMapDataTOP.speedLimit == 25.
    for n in range(int(osm_map_data.HOLD_MAX_DISTANCE / 0.15) + 1):
      msg = self._tick(data, 110.6 + 0.1 * n, True, speed=1.5)
    assert msg.liveMapDataTOP.speedLimit == 15.
    # no speed from the localizer: mapd's own
    data = self._data()
    self._ready(data, 300., speed=10.)
    self.out = mapd_out(15., "中豐路")
    assert self._tick(data, 300.1, True).liveMapDataTOP.speedLimit == 15.

  def test_none_until_moving_at_a_start(self):
    # a drive starting stopped (or the GPS back after a tunnel): mapd's first road is the stopped GPS bearing's, noise
    # (0000005d: the opposite carriageway, 12 s). None of it until moving, or HOLD_MAX_DISTANCE crept
    data = self._data()
    self.out = mapd_out(25., "羅斯福路六段", 40 / 3.6, 80.)
    msg = self._settled(data, 200., speed=0.)
    live = msg.liveMapDataTOP
    assert (live.speedLimit, live.speedLimitValid, live.roadName, live.roadKnown) == (0., False, "", False)
    assert (live.speedLimitAhead, live.speedLimitAheadValid) == (0., False)
    for n in range(50):  # 5 s creeping at 0.5 m/s: 2.5 m
      assert self._tick(data, 200.1 + 0.1 * n, True, speed=0.5).liveMapDataTOP.speedLimit == 0.
    live = self._tick(data, 205.2, True, speed=4.).liveMapDataTOP  # moving: mapd's, its bearing now the car's
    assert (live.speedLimit, live.roadName, live.roadKnown) == (25., "羅斯福路六段", True)
    assert abs(live.speedLimitAhead - 40 / 3.6) < 1e-4
    # a queue from the start: past HOLD_MAX_DISTANCE crept, mapd's
    data = self._data()
    self.out = mapd_out(25., "羅斯福路六段")
    assert self._settled(data, 300., speed=1.5).liveMapDataTOP.speedLimit == 0.
    t = 300.
    while data.slow_distance < osm_map_data.HOLD_MAX_DISTANCE:
      t += 0.1
      msg = self._tick(data, t, True, speed=1.5)
    assert msg.liveMapDataTOP.speedLimit == 25.
    # the GPS lost (a tunnel) and back stopped: nothing held from before it, none until moving
    data = self._data()
    self._ready(data, 400., speed=10.)
    self._tick(data, 401., False, speed=0.)
    assert data.held is not None
    self._tick(data, 401. + osm_map_data.POSITION_STALE_S + 0.1, False, speed=0.)
    assert data.held is None
    msg = self._settled(data, 410., speed=0.)
    assert (msg.liveMapDataTOP.speedLimit, msg.liveMapDataTOP.roadKnown) == (0., False)

  def test_held_at_mapd_managers_rate(self):
    # mapd_manager ticks 5 times a second
    data = self._data()
    self.out = mapd_out(15., "中豐路")
    self._ready(data, 100., speed=10.)
    self.out = mapd_out(25., "民族路")
    limits = [self._tick(data, 100. + 0.2 * n, True, speed=1.5).liveMapDataTOP.speedLimit for n in range(1, 80)]
    assert abs(limits.index(25.) - osm_map_data.HOLD_MAX_DISTANCE / 1.5 / 0.2) <= 1.5
    # ticks a second apart and later are counted too (0 < dt < 1 skipped them: never released)
    data = self._data()
    self.out = mapd_out(15., "中豐路")
    self._ready(data, 100., speed=10.)
    self.out = mapd_out(25., "民族路")
    t, msgs = 100., []
    for _ in range(int(osm_map_data.HOLD_MAX_DISTANCE / 1.5) + 2):  # 1.5 m/s, a tick a second (one 1.6 s late)
      t += 1.6 if not msgs else 1.0
      msgs.append(self._tick(data, t, True, speed=1.5).liveMapDataTOP.speedLimit)
    released = math.ceil((osm_map_data.HOLD_MAX_DISTANCE - 1.5 * 1.6) / 1.5)  # the tick the crept distance passes it
    assert msgs.index(25.) == released and set(msgs[:released]) == {15.} and set(msgs[released:]) == {25.}
    # a speed that isn't valid, or none: mapd's own meanwhile, what's held kept (not mapd's then) and the creeping too
    data = self._data()
    self.out = mapd_out(15., "中豐路")
    self._ready(data, 200., speed=10.)
    self._tick(data, 201., True, speed=0.5)
    self.out = mapd_out(25., "民族路")
    assert self._tick(data, 202., True, speed=0.5).liveMapDataTOP.speedLimit == 15.
    assert self._tick(data, 203., True, speed=10., speed_valid=False).liveMapDataTOP.speedLimit == 25.
    assert self._tick(data, 204., True).liveMapDataTOP.speedLimit == 25.
    assert self._tick(data, 205., True, speed=0.5).liveMapDataTOP.speedLimit == 15.  # held as before, 1 m crept
    # nor is what was crept reset: past HOLD_MAX_DISTANCE with it, released
    t = 205.
    while data.slow_distance < osm_map_data.HOLD_MAX_DISTANCE - 1.:
      t += 1.
      assert self._tick(data, t, True, speed=1.5).liveMapDataTOP.speedLimit == 15.
    self._tick(data, t + 1., True)
    assert self._tick(data, t + 2., True, speed=1.5).liveMapDataTOP.speedLimit == 25.

  def test_road_known(self):
    # mapd has the car on a road, with a limit or without one (the resolver drops the map's last limit on another road)
    data = self._data()
    assert self._ready(data, 100.).liveMapDataTOP.roadKnown
    self.out.speedLimit = 0.
    assert self._tick(data, 101., True).liveMapDataTOP.roadKnown
    for field, value in (("tileLoaded", False), ("wayId", 0), ("waySelectionType", "fail")):
      setattr(self.out, field, value)
      assert not self._tick(data, 102., True).liveMapDataTOP.roadKnown, field
      self.out = mapd_out(speed_limit=0.)
    for kw in ({"out_alive": False}, {"out_valid": False}, {"mapd": False}):  # not current: none
      assert not self._tick(data, 103., True, **kw).liveMapDataTOP.roadKnown, kw
    assert not self._tick(data, 103. + POSITION_STALE_S + 0.1, False).liveMapDataTOP.roadKnown
