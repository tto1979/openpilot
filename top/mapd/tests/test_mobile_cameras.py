"""TOP: the places of mobile speed cameras (top/mapd/tw_limits/mobile.py, mobile_cameras.csv): what's in the file, and warned of on the
road it says, the way it says"""
import math
import tempfile
from unittest import mock

import numpy as np

from openpilot.common.test import OpenpilotTestCase
from openpilot.top.mapd.tw_limits import SHIPPED_PATH, limits, mobile, read_data
from openpilot.top.mapd.tw_limits.build import BOTH_WAYS, BOTH_WAYS_UNKNOWN
from openpilot.top.mapd.tw_limits.cameras import CameraWatch
from openpilot.top.mapd.tw_limits.check import M_PER_DEG, in_taiwan
from openpilot.top.mapd.tw_limits.limits import TwLimits, Way

HEADER = "city,road,metres,way,limit,lat,lon,heading,street,place\n"
SPEED = 80 / 3.6


def shipped(places=mobile.mobile_places) -> TwLimits:
  found = TwLimits()
  with mock.patch.object(limits, "mobile_places", places):
    found.load(read_data(SHIPPED_PATH) or {})
  return found


def at(road: limits.Road, m: float, up: bool) -> tuple[float, float, float]:
  """(lat, lon, the way the cars go) at a road's kilometre"""
  i = int(np.flatnonzero((road.m0 <= m) & (m <= road.m0 + road.dm))[0])
  t = (m - road.m0[i]) / road.dm[i]
  heading = math.degrees(math.atan2(road.dlon[i] * math.cos(math.radians(road.lat0[i])), road.dlat[i]))
  return float(road.lat0[i] + t * road.dlat[i]), float(road.lon0[i] + t * road.dlon[i]), (heading if up else heading + 180.) % 360.


class TestFile(OpenpilotTestCase):
  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    cls.places, cls.tw = mobile.mobile_places(), shipped()

  def test_places(self):
    assert len(self.places) > 300 and len(set(self.places)) == len(self.places)
    for place in self.places:
      assert place.limit in (0, *range(20, 100, 10)), place
      if place.road:
        road = self.tw.roads[place.road]
        assert any(low <= place.m <= high for low, high in road.pieces) and place.ways and not place.street, place
      else:
        assert in_taiwan(place.lat, place.lon) and len(place.street) >= 2 and not place.ways, place
        assert place.heading == BOTH_WAYS_UNKNOWN or 0 <= place.heading % BOTH_WAYS < 360, place

  def test_all_on_the_roads(self):
    # each of them is warned of from where it's looked at
    put = sum(spot.mobile for road in self.tw.roads.values() for ways in road.spots.values() for _, spot in ways)
    assert put == sum(len(place.ways) for place in self.places)
    streets = [camera for cell in self.tw.cells.values() for camera in cell if camera.spot.mobile]
    assert len(streets) == sum(not place.road for place in self.places)
    for camera in streets:
      heading = 0. if camera.heading < 0 else camera.heading % BOTH_WAYS
      lat = camera.lat - 200. * math.cos(math.radians(heading)) / M_PER_DEG
      lon = camera.lon - 200. * math.sin(math.radians(heading)) / M_PER_DEG / math.cos(math.radians(camera.lat))
      found = {f.spot.id: f for f in self.tw.cameras(lat, lon, float(heading), Way("", "secondary", camera.address))}
      assert camera.spot.id in found and abs(found[camera.spot.id].distance - 200.) < 2., camera
    ids = [spot.id for road in self.tw.roads.values() for ways in road.spots.values() for _, spot in ways if spot.mobile]
    assert len(set(ids)) == len(ids) and not set(ids) & {camera.spot.id for cell in self.tw.cells.values() for camera in cell}

  def test_no_limit_of_a_road(self):
    without = shipped(list)
    for name, road in self.tw.roads.items():
      assert road.segments == without.roads[name].segments, name
    for camera in (c for cell in self.tw.cells.values() for c in cell if c.spot.mobile):
      assert camera.warn_only

  def test_a_file_that_cant_be_read(self):
    assert mobile.mobile_places("/nowhere/mobile_cameras.csv") == []
    for row in ("新北市,台64,x,down,0,,,,,\n", "新北市,台64,100,left,0,,,,,\n", "新北市,,,,0,,,,某街,\n"):
      with tempfile.NamedTemporaryFile("w", suffix=".csv", encoding="utf-8") as f:
        f.write(HEADER + "新北市,台64,20100,down,0,,,,,\n" + row)
        f.flush()
        assert mobile.mobile_places(f.name) == [], row


class TestWarned(OpenpilotTestCase):
  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    cls.tw = shipped()

  def _drive(self, name: str, highway: str, start: float, end: float, on: bool = True) -> list[tuple[float, float, int, bool]]:
    """along a road from one kilometre to another: [(where it was, m to it, its limit, mobile)] of each camera warned of"""
    self.tw.reset()
    watch, told, m, t, up = CameraWatch(), [], start, 0., end > start
    while (m < end) == up:
      place = at(self.tw.roads[name], m, up)
      way = Way(name[1:], highway)
      self.tw.update(t, *place, SPEED * 0.2, way)
      watch.update(0.2, SPEED, self.tw.cameras(*place, way, on))
      if watch.ahead is not None and (not told or told[-1][0] != watch.ahead.spot.id):
        told.append((watch.ahead.spot.id, m, watch.ahead.distance, watch.ahead.spot.limit, watch.ahead.spot.mobile))
      m += (SPEED if up else -SPEED) * 0.2
      t += 0.2
    return [(m, distance, limit, is_mobile) for _, m, distance, limit, is_mobile in told]

  def test_where_it_was_missed(self):
    # 台64 at 20.1 K to 八里, in 板橋: the police's list has it, 警政署's of the fixed ones doesn't
    to_bali = self._drive("台64", "trunk", 21900., 19900.)
    here = [(m - distance, limit) for m, distance, limit, is_mobile in to_bali if is_mobile]
    assert len(here) == 1 and abs(here[0][0] - 20100.) < 5. and here[0][1] == 60
    assert all(distance > 1000. for m, distance, *_ in to_bali if abs(m - distance - 20100.) < 5.)
    # not for the other way, nor turned off
    assert not any(is_mobile for *_, is_mobile in self._drive("台64", "trunk", 18300., 20400.))
    assert not any(is_mobile for *_, is_mobile in self._drive("台64", "trunk", 21900., 19900., on=False))

  def test_the_limit(self):
    # the list's, or the road's own there
    road = self.tw.roads["台64"]
    (s, spot), = [(s, spot) for s, spot in road.spots[False] if spot.mobile and s == -20100.]
    segment, _ = road.at(s, False)
    assert segment is not None and spot.limit == segment.limit
    assert {spot.limit for _, spot in self.tw.roads["台8"].spots[True] if spot.mobile} == {30, 40, 50, 60}

  def test_a_street(self):
    place = next(p for p in mobile.mobile_places() if p.street == "溪城路")
    lat, lon = place.lat, place.lon
    k = math.cos(math.radians(lat)) * M_PER_DEG
    heading = float(place.heading)
    before = lat - 300. * math.cos(math.radians(heading)) / M_PER_DEG, lon - 300. * math.sin(math.radians(heading)) / k
    on = Way("", "secondary", "溪城路")
    found = [f for f in self.tw.cameras(*before, heading, on) if f.spot.mobile]
    assert [round(f.distance) for f in found] == [300] and found[0].spot.limit == 0
    after = lat + 300. * math.cos(math.radians(heading)) / M_PER_DEG, lon + 300. * math.sin(math.radians(heading)) / k
    for other in ((*before, heading, Way("", "secondary", "大觀路")), (*after, (heading + 180.) % 360., on)):
      assert not [f for f in self.tw.cameras(*other) if f.spot.mobile]
    assert not [f for f in self.tw.cameras(*before, heading, on, mobile=False) if f.spot.mobile]
    # and it doesn't correct the street's limit
    assert self.tw.update(1., *before, heading, 5., on).source != "camera"

  def test_ways(self):
    # 往 is one way of the road: the file's up or down is the cars' that go there
    for road, m, up, to in (("台2", 34800., False, (25.168, 121.445)), ("台9", 23100., True, (24.757, 121.753)), ("台65", 7000., False, (25.036, 121.45)),
                            ("台61", 18100., True, (24.8, 121.0)), ("台62", 13300., True, (25.109, 121.806)), ("台2甲", 3400., True, (25.047, 121.517))):
      assert any(spot.mobile and abs(abs(s) - m) < 1. for s, spot in self.tw.roads[road].spots[up]), (road, m)
      here, further = at(self.tw.roads[road], m, up), at(self.tw.roads[road], m + (3000. if up else -3000.), up)
      away = [math.hypot(p[0] - to[0], (p[1] - to[1]) * 0.9) for p in (here, further)]
      assert away[1] < away[0], (road, m)
