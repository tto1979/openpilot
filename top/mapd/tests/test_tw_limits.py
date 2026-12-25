"""TOP: Taiwan's limit where the car is and the one ahead: along a road by its kilometres and direction, by a street's
camera or name, and not where the data doesn't know"""
import gzip
import itertools
import json
import math
import os
import random
import tempfile
from pathlib import Path
from unittest import mock

from openpilot.common.test import OpenpilotTestCase
from openpilot.top.mapd import tw_limits
from openpilot.top.mapd.tw_limits import build, limits
from openpilot.top.mapd.tw_limits.build import BOTH_WAYS, BOTH_WAYS_UNKNOWN, M_PER_DEG
from openpilot.top.mapd.tw_limits.limits import KPH, TwLimits, Way, refs

LAT, LON = 23., 120.5
M_PER_DEG_LON = M_PER_DEG * 0.92050485  # at LAT
NORTH, EAST, SOUTH, WEST = 0., 90., 180., 270.


def at(m: float, aside: float = 0.) -> tuple[float, float]:
  """m north along the road from LAT, LON, and m east of it"""
  return LAT + m / M_PER_DEG, LON + aside / M_PER_DEG_LON


def point(m, aside=0., place=None):
  lat, lon = at(m if place is None else place, aside)
  return [m, round(lat * 1e6), round(lon * 1e6)]


def road(up=(), down=(), line=None, length=20000, aside=0.):
  return {"line": line or [[point(0, aside), point(length, aside)]], "up": [list(s) for s in up], "down": [list(s) for s in down]}


def data(provincial=None, freeway=None, cameras=(), streets=None, built="2026-12-23", more=()):
  groups = {"provincial": {"routes": provincial or {}}, "freeway": {"routes": freeway or {}},
            "cameras": {"list": [list(c) for c in cameras], "more": [list(c) for c in more]},
            "taipei": {"streets": streets or {}}}
  return {"version": tw_limits.VERSION, "built": built} | {g: contents | {"date": built} for g, contents in groups.items()}


def camera(m, limit, heading, route="", ends=(0, 0), address="", aside=0.):
  lat, lon = at(m, aside)
  return round(lat * 1e6), round(lon * 1e6), limit, heading, route, *ends, address


class Drive:
  def __init__(self, contents):
    self.limits = TwLimits()
    self.limits.load(contents)
    self.t = 100.

  def at(self, m, heading=NORTH, way: Way | None = None, moved=4., aside=0., dt=0.2):
    self.t += dt
    found = self.limits.update(self.t, *at(m, aside), heading, moved, way or Way("3", "primary"))
    return round(found.limit / KPH), round(found.ahead / KPH), round(found.ahead_distance), found.source

  def cameras(self, m, heading=NORTH, way: Way | None = None, aside=0.):
    """[(limit, m to it, 區間測速, its length)] of the cameras to warn of from there, those ahead"""
    way = way or Way("3", "primary")
    self.at(m, heading, way, aside=aside)
    found = self.limits.cameras(*at(m, aside), heading, way)
    return sorted([(f.spot.limit, round(f.distance), f.spot.section, round(f.spot.length)) for f in found if f.distance > 0.], key=lambda f: f[1])


class TestRefs(OpenpilotTestCase):
  def test_refs(self):
    for ref, highway, roads in (("1", "motorway", ["國1"]), ("3甲", "motorway", ["國3甲"]), ("1甲", "motorway", ["國1"]), ("國道1號", "motorway", ["國1"]),
                                ("61", "trunk", ["台61"]), ("台61", "trunk", ["台61"]), ("台61線", "primary", ["台61"]), ("臺9丁", "trunk", ["台9丁"]),
                                ("1;3", "primary", ["台1", "台3"]), ("台1;110", "primary", ["台1"]), ("1", "unknown", ["國1", "台1"]),
                                ("台9", "secondary", ["台9"]),
                                # another road's number
                                ("1", "secondary", []), ("110", "primary", []), ("桃59", "tertiary", []), ("110乙", "secondary", []), ("", "trunk", []),
                                # a ramp's limit isn't the road's
                                ("1", "motorwayLink", []), ("台61", "trunkLink", [])):
      assert refs(ref, highway) == roads, (ref, highway)


class TestAlongARoad(OpenpilotTestCase):
  def test_both_ways(self):
    drive = Drive(data({"台3": road(up=[(1000, 60, 0), (5000, 50, 0)], down=[(8000, 70, 0), (3000, 40, 0)])}))
    assert drive.at(500) == (0, 60, 500, "none")  # before the first sign
    assert drive.at(990) == (0, 60, 10, "none")
    assert drive.at(1001) == (60, 0, 0, "sign")
    assert drive.at(4000) == (60, 50, 1000, "sign")
    assert drive.at(5001) == (50, 0, 0, "sign")
    for m, want in ((8500, (0, 70, 500, "none")), (7999, (70, 0, 0, "sign")), (4000, (70, 40, 1000, "sign")), (2999, (40, 0, 0, "sign"))):
      drive.limits.reset()
      assert drive.at(m, SOUTH) == want, m

  def test_same_limit_ahead(self):
    # the next sign with another limit, not the next one
    drive = Drive(data({"台3": road(up=[(1000, 60, 0), (2000, 60, 0), (2500, 50, 0)])}))
    assert drive.at(1500) == (60, 50, 1000, "sign")

  def test_reach(self):
    # no sign for longer than they're ever apart: not known, not the last one's forever
    drive = Drive(data({"台3": road(up=[(1000, 60, 0)]), "台61": road(up=[(1000, 90, 0)]), "台5": road(up=[(1000, 60, 0), (7000, 40, 0)])},
                       {"國1": road(up=[(0, 100, 0)], length=300000)}))
    assert drive.at(5990)[0] == 60 and drive.at(6010)[0] == 0
    assert drive.at(10990, way=Way("61", "trunk"))[0] == 90 and drive.at(11010, way=Way("61", "trunk"))[0] == 0
    assert drive.at(200000, way=Way("1", "motorway"))[0] == 100
    assert drive.at(5000, way=Way("5", "primary")) == (60, 0, 0, "sign")  # nothing known between: no limit ahead over it
    assert drive.at(6500, way=Way("5", "primary")) == (0, 40, 500, "none")

  def test_gap_in_the_road(self):
    # a city's part, without posts: the sign before it says nothing about it
    drive = Drive(data({"台3": road(up=[(1000, 60, 0), (6000, 50, 0)], line=[[point(0), point(3000)], [point(5800), point(9000)]])}))
    assert drive.at(2990)[0] == 60
    assert drive.at(3100)[0] == 0 and drive.at(4400) == (0, 0, 0, "none")
    assert drive.at(5790) == (0, 50, 200, "none") and drive.at(6010)[0] == 50

  def test_not_on_it(self):
    drive = Drive(data({"台3": road(up=[(0, 60, 0)])}))
    assert drive.at(1000, aside=250)[0] == 60  # the line is straight between its posts, the road isn't
    assert drive.at(1000, aside=350)[0] == 0
    assert drive.at(1000, way=Way("4", "primary"))[0] == 0
    assert drive.at(1000, way=Way("3", "secondary"))[0] == 0
    assert drive.at(1000, way=Way())[0] == 0
    found = drive.limits.update(drive.t, 35., 135., NORTH, 4., Way("3", "primary"))
    assert found == limits.NO_LIMIT  # not Taiwan

  def test_turned_onto(self):
    # crossing it or turning: not known which way yet
    drive = Drive(data({"台3": road(up=[(0, 60, 0)], down=[(20000, 50, 0)])}))
    assert drive.at(1000, EAST)[0] == 0
    assert drive.at(1000, 65.)[0] == 0
    assert drive.at(1004, 50.)[0] == 60

  def test_heading_off_for_a_moment(self):
    # a bend the road's line cuts, a noisy heading: not another direction. A U-turn is, after TURN_BACK_M
    drive = Drive(data({"台3": road(up=[(0, 60, 0)], down=[(4000, 50, 0)])}))
    drive.at(1000)
    for n in range(10):
      assert drive.at(1000 + 4 * n, SOUTH)[0] == 60
    drive.at(1050)
    m, limit = 1050, 60
    while limit == 60:
      m -= 4
      limit = drive.at(m, SOUTH)[0]
    assert limit == 50 and 1050 - m <= limits.TURN_BACK_M + 4
    # and on it stays, a moment the other way again
    assert [drive.at(m - 4 * n, NORTH)[0] for n in range(10)] == [50] * 10
    # not seen on it for a while: the way it goes now
    assert drive.at(m, NORTH, dt=limits.TRACK_S + 1)[0] == 60

  def test_two_roads_in_one(self):
    # 1;3: the one it was on; and by itself, the nearer
    both = data({"台1": road(up=[(0, 60, 0)]), "台3": road(up=[(0, 50, 0)], aside=30.)})
    drive = Drive(both)
    assert drive.at(1000, way=Way("1;3", "primary"))[0] == 60
    assert drive.at(1000, way=Way("1;3", "primary"), aside=25.)[0] == 60
    assert drive.at(1004, way=Way("3", "primary"), aside=25.)[0] == 50
    assert drive.at(1008, way=Way("1;3", "primary"), aside=0.)[0] == 50
    assert drive.at(1012, way=Way("1;3", "primary"), aside=0., dt=limits.TRACK_S + 1)[0] == 60

  def test_number_without_a_class(self):
    # maps from before mapd's classes: 國道 or 省道 of that number, the nearer
    drive = Drive(data({"台1": road(up=[(0, 60, 0)], aside=200.)}, {"國1": road(up=[(0, 100, 0)])}))
    assert drive.at(1000, way=Way("1", "unknown")) == (100, 0, 0, "freeway")
    drive.limits.reset()
    assert drive.at(1000, way=Way("1", "unknown"), aside=200.) == (60, 0, 0, "sign")

  def test_the_next_turn_of_the_road(self):
    # a mountain road doubling back 60 m away, 3 km on: the kilometre goes on from the last one
    line = [[point(0), point(1500), point(1560, 60., 1500), point(3000, 60., 60)]]
    drive = Drive(data({"台3": road(up=[(0, 40, 0), (2000, 30, 0)], line=line)}))
    drive.at(96)
    for m in range(100, 1200, 4):
      assert drive.at(m, aside=35.)[0] == 40, m  # nearer to the other turn

  def test_other(self):
    # a sign that may be a ramp's: the expressway's limit, unless OSM has the sign's there too
    drive = Drive(data({"台64": road(up=[(0, 80, 0), (3000, 80, 40), (4000, 80, 0)])}))
    for osm, want in ((0., 80), (80., 80), (70., 80), (60., 80), (50., 40), (40., 40), (30., 40)):  # the nearer to OSM's
      assert drive.at(3500, way=Way("64", "trunk", limit=osm * KPH))[0] == want, osm
    assert drive.at(2500, way=Way("64", "trunk", limit=40 * KPH)) == (80, 0, 0, "sign")

  def test_side_road_of_an_expressway(self):
    drive = Drive(data({"台61": road(up=[(0, 90, 0), (5000, 70, 0)])}))
    for highway, want in (("trunk", 90), ("motorway", 90), ("unknown", 90), ("primary", 0)):
      assert drive.at(1000, way=Way("61" if highway != "motorway" else "台61", highway))[0] == want, highway
    assert drive.at(6000, way=Way("61", "primary"))[0] == 70

  def test_freeway(self):
    ranges = build.freeway_ranges("X(155K)以北", 100) + build.freeway_ranges("X(155K)以南", 110)
    drive = Drive(data(None, {"國1": road(up=build.range_signs(ranges, True), down=build.range_signs(ranges, False), length=374000)}))
    way = Way("1", "motorway")
    assert drive.at(154000, way=way) == (100, 110, 1000, "freeway") and drive.at(155010, way=way) == (110, 0, 0, "freeway")
    drive.limits.reset()
    assert drive.at(300000, SOUTH, way) == (110, 0, 0, "freeway") and drive.at(156000, SOUTH, way) == (110, 100, 1000, "freeway")
    assert drive.at(154900, SOUTH, way) == (100, 0, 0, "freeway")
    # a part of it the table says nothing about
    ranges = build.freeway_ranges("X(10K)至Y(20K)", 100) + build.freeway_ranges("Z(30K)以南", 110)
    drive = Drive(data(None, {"國1": road(up=build.range_signs(ranges, True), down=[], length=40000)}))
    assert drive.at(5000, way=way) == (0, 0, 0, "none") and drive.at(25000, way=way) == (0, 0, 0, "none")
    assert drive.at(19000, way=way) == (100, 0, 0, "freeway") and drive.at(29000, way=way) == (0, 110, 1000, "none")

  def test_noise(self):
    rng = random.Random(3)
    drive = Drive(data({"台3": road(up=[(m, 50 + 10 * (m // 1000 % 3), 0) for m in range(0, 20000, 1000)])}))
    for m in range(20, 19000, 4):
      if 20 < m % 1000 < 980:
        assert drive.at(m + rng.gauss(0, 4), rng.gauss(0, 5) % 360, aside=rng.gauss(0, 8))[0] == 50 + 10 * (m // 1000 % 3), m


class TestCameras(OpenpilotTestCase):
  def test_on_a_road(self):
    signs = road(up=[(0, 60, 0), (4000, 60, 0), (7000, 60, 0), (10000, 50, 0)], down=[(8000, 60, 0)])
    # lower than the signs' (one that isn't there any more): a km each way. Higher: 300 m
    drive = Drive(data({"台3": signs}, cameras=[camera(5500, 50, 0, "台3")]))
    assert [drive.at(m)[0] for m in (4490, 4510, 5500, 6490, 6510)] == [60, 50, 50, 50, 60]
    assert drive.at(3500) == (60, 50, 1000, "sign") and drive.at(5000) == (50, 60, 1500, "camera")
    drive.limits.reset()
    assert drive.at(5000, SOUTH)[0] == 60  # the way it looks at only
    # the same as the signs': theirs. Where they say nothing: 300 m
    drive = Drive(data({"台3": road(up=[(0, 60, 0)])}, cameras=[camera(2000, 60, 0, "台3"), camera(8000, 50, 0, "台3")]))
    assert drive.at(2000) == (60, 0, 0, "sign")
    assert [drive.at(m)[0] for m in (7690, 7710, 8290, 8310)] == [0, 50, 50, 0]
    drive = Drive(data({"台3": signs}, cameras=[camera(5000, 70, BOTH_WAYS, "台3")]))
    assert [drive.at(m)[0] for m in (4690, 4710, 5290, 5310)] == [60, 70, 70, 60]
    # within its sign's part, and not where it's another road's
    drive = Drive(data({"台3": signs}, cameras=[camera(9500, 50, 0, "台3"), camera(10300, 40, 0, "台3"), camera(3000, 110, 0, "台3"),
                                               camera(1000, 50, 0, "台3", aside=60.)]))
    assert [drive.at(m)[0] for m in (1000, 3000, 9990, 10010)] == [60, 60, 50, 40]

  def test_stretch(self):
    drive = Drive(data({"台3": road(up=[(0, 60, 0), (6000, 70, 0)])}, cameras=[camera(5000, 40, BOTH_WAYS, "台3", (5000, 8000))]))
    assert [drive.at(m)[0] for m in (4990, 5010, 6500, 7990, 8010)] == [60, 40, 40, 40, 70]
    # its address by other kilometres than the road's: just the camera's place
    drive = Drive(data({"台3": road(up=[(0, 60, 0)])}, cameras=[camera(1500, 50, 0, "台3", (4000, 5000))]))
    assert [drive.at(m)[0] for m in (1500, 4500)] == [50, 60]

  def test_stretch_and_the_signs(self):
    # a ramp's lower sign in the stretch: not the road's, nor just before it, or after it to the next one
    way = Way("3", "trunk")
    signs = [(0, 90, 0), (4800, 60, 0), (6000, 90, 0), (7500, 60, 0), (8600, 90, 0)]
    row = [camera(5000, 80, 0, "台3", (5000, 8000), "台3線5K至8K(區間測速)")]
    drive = Drive(data({"台3": road(up=signs)}, cameras=row))
    assert [drive.at(m, way=way)[0] for m in (4790, 4810, 5010, 7600, 8010, 8590, 8610)] == [90, 80, 80, 80, 80, 80, 90]
    # a lower sign from long before it is the road's until there; and a higher one, right before it and after it, too
    drive = Drive(data({"台3": road(up=[(0, 90, 0), (4000, 60, 0), (9000, 90, 0)])}, cameras=row))
    assert [drive.at(m, way=way)[0] for m in (3990, 4010, 4990, 5010)] == [90, 60, 60, 80]
    drive = Drive(data({"台3": road(up=[(0, 60, 0), (4800, 90, 0)])}, cameras=row))
    assert [drive.at(m, way=way)[0] for m in (4790, 4810, 4990, 5010, 8010)] == [60, 90, 90, 80, 90]
    # an address' other stretch, as if there were two rows
    address = "台3線5K至6K及8K至9K(區間測速)"
    drive = Drive(data({"台3": road(up=[(0, 60, 0), (4000, 60, 0), (7000, 60, 0)])}, cameras=[camera(5000, 40, 0, "台3", (5000, 6000), address)],
                       more=[camera(5000, 40, 0, "台3", (8000, 9000), address)]))
    assert [drive.at(m)[0] for m in (4990, 5010, 6010, 7990, 8010, 8990, 9010)] == [60, 40, 60, 60, 40, 40, 60]

  def test_on_a_street(self):
    drive = Drive(data(cameras=[camera(1000, 60, 0, address="大溪區介壽路941號前")]))
    way = Way("", "secondary", "介壽路二段", 50 * KPH)
    assert drive.at(740, way=way)[0] == 0
    assert drive.at(760, way=way) == (60, 0, 0, "camera")
    for m in range(764, 2000, 4):  # past it, while the street is the same and OSM still says what the camera doesn't
      assert drive.at(m, way=way)[0] == 60, m
    assert drive.at(2100, way=way, moved=100.)[0] == 0
    drive.at(1000, way=way)
    assert drive.at(1500, way=Way("", "secondary", "介壽路一段", 50 * KPH))[0] == 60
    assert drive.at(1500, way=Way("", "secondary", "介壽路一段", 40 * KPH))[0] == 0  # another part of it in OSM
    drive.at(1000, way=way)
    assert drive.at(1100, way=Way("", "secondary", "中正路", 50 * KPH))[0] == 0
    assert drive.at(1104, way=way)[0] == 0

  def test_not_this_car(self):
    way = Way("", "secondary", "介壽路")
    for heading, address, going, aside, want in ((0, "介壽路941號前", SOUTH, 0., 0), (0, "介壽路941號前", 70., 0., 0), (0, "介壽路941號前", NORTH, 30., 0),
                                                 (0, "復興路", NORTH, 0., 0), (0, "三民路與介壽路口", 40., 0., 0), (0, "三民路與介壽路口", 20., 0., 60),
                                                 (0, "介壽路與三民路口", 40., 0., 60),
                                                 (BOTH_WAYS, "介壽路與三民路口", SOUTH, 0., 60), (BOTH_WAYS + 90, "介壽路與三民路口", NORTH, 0., 0),
                                                 (BOTH_WAYS_UNKNOWN, "介壽路與三民路口", SOUTH, 0., 60), (BOTH_WAYS_UNKNOWN, "三民路與介壽路口", SOUTH, 0., 0)):
      drive = Drive(data(cameras=[camera(1000, 60, heading, address=address)]))
      assert drive.at(1000, going, way, aside=aside)[0] == want, (heading, address, going, aside)
    assert Drive(data(cameras=[camera(1000, 60, 0, address="介壽路")])).at(1000, way=Way())[0] == 0  # a street without a name

  def test_the_road_first(self):
    # a 省道's own limit over a street camera's; the road's next limit still ahead where it has none
    drive = Drive(data({"台3": road(up=[(1500, 70, 0)])}, cameras=[camera(1000, 50, 0, address="中正路")]))
    way = Way("3", "primary", "中正路")
    assert drive.at(1000, way=way) == (50, 70, 500, "camera") and drive.at(1510, way=way) == (70, 0, 0, "sign")
    assert drive.at(1514, way=Way("", "secondary", "中正路"))[0] == 0  # nor the camera's again after it


class TestTaipei(OpenpilotTestCase):
  def test_streets(self):
    found = TwLimits()
    found.load(data(streets={"仰德大道": 40, "承德路五段": 60, "建國高架道路": 70}))
    for lat, name, osm, want in ((25.1, "仰德大道", 0, 40), (25.1, "仰德大道二段", 50, 40), (25.1, "承德路五段", 0, 60), (25.1, "承德路四段", 0, 0),
                                 (25.1, "建國快速道路", 0, 70), (25.1, "建國快速道路", 50, 50), (25.1, "", 0, 0), (24.9, "仰德大道", 0, 0)):
      limit = found.update(100., lat, 121.54, NORTH, 4., Way("", "secondary", name, osm * KPH))
      assert round(limit.limit / KPH) == want and limit.source == ("taipei" if want else "none"), (lat, name)

  def test_the_city(self):
    for name, lat, lon, inside in (("臺北車站", 25.0478, 121.5170, True), ("關渡", 25.1255, 121.4670, True), ("陽明山", 25.1667, 121.5500, True),
                                   ("木柵", 24.9880, 121.5700, True), ("南港", 25.0520, 121.6060, True), ("公館", 25.0140, 121.5370, True),
                                   ("板橋", 25.0140, 121.4640, False), ("三重", 25.0620, 121.4880, False), ("永和", 25.0080, 121.5150, False),
                                   ("中和", 24.9990, 121.4930, False), ("新店", 24.9570, 121.5380, False),
                                   ("蘆洲", 25.0850, 121.4720, False), ("淡水", 25.1680, 121.4450, False), ("桃園", 24.9890, 121.3140, False)):
      assert limits.in_taipei(lat, lon) == inside, name


class TestFiles(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    folder = tempfile.TemporaryDirectory()
    self.addCleanup(folder.cleanup)
    self.installed, self.shipped = (os.path.join(folder.name, n) for n in ("installed.json.gz", "shipped.json.gz"))
    for target, path in ((tw_limits, "SHIPPED_PATH"), (limits, "SHIPPED_PATH")):
      patch = mock.patch.object(target, path, self.shipped)
      patch.start()
      self.addCleanup(patch.stop)
    for target in (tw_limits, limits):
      patch = mock.patch.object(target, "installed_path", lambda: self.installed)
      patch.start()
      self.addCleanup(patch.stop)

  def test_newest(self):
    found = TwLimits()
    found.refresh()
    assert tw_limits.newest_data() is None and found.built == "" and not found.roads
    tw_limits.write_data(data(built="2026-12-01"), self.shipped)
    found.refresh()
    assert found.built == "2026-12-01"
    tw_limits.write_data(data({"台3": road()}, built="2026-12-20"), self.installed)
    found.refresh()
    assert found.built == "2026-12-20" and "台3" in found.roads
    tw_limits.write_data(data({"台9": road()}, built="2027-01-05"), self.shipped)  # the branch updated since
    found.refresh()
    assert found.built == "2027-01-05"
    assert set(found.roads) == {"台9"}
    assert sorted(os.listdir(os.path.dirname(self.shipped))) == ["installed.json.gz", "shipped.json.gz"]

  def test_newest_of_each_group(self):
    # the shipped data has no 國道 nor 臺北市 (none before the first update): a newer one doesn't take the update's away
    updated = data({"台3": road([(0, 60, 0)])}, {"國1": road([(0, 110, 0)])}, streets={"市民大道": 60}, built="2026-12-20")
    updated["cameras"]["date"] = "2027-01-01"  # as after an update that had only these
    tw_limits.write_data(updated, self.installed)
    shipped = data({"台3": road([(0, 70, 0)])}, built="2026-12-30") | {"freeway": {"count": 0}, "taipei": {"count": 0}}
    tw_limits.write_data(shipped, self.shipped)
    found = tw_limits.newest_data()
    assert found == {"version": tw_limits.VERSION, "built": "2026-12-30", "provincial": shipped["provincial"], "freeway": updated["freeway"],
                     "cameras": updated["cameras"], "taipei": updated["taipei"]}
    drive = TwLimits()
    drive.refresh()
    assert set(drive.roads) == {"台3", "國1"} and drive.streets == {"市民大道": 60} and drive.built == "2026-12-30"

  def test_an_empty_group_isnt_newer(self):
    # an update that left one with nothing in it, but a date: the shipped one's limits stayed away
    shipped = data({"台3": road([(0, 60, 0)])}, built="2026-12-01")
    tw_limits.write_data(shipped, self.shipped)
    for empty in ({"count": 11524, "date": "2026-12-20", "routes": {}}, {"count": 0, "date": "2099-01-01"}, {"count": 0}):
      tw_limits.write_data(data(built="2026-12-20") | {"provincial": empty}, self.installed)
      assert (tw_limits.newest_data() or {})["provincial"] == shipped["provincial"], empty

  def test_only_when_changed(self):
    tw_limits.write_data(data(), self.shipped)
    found = TwLimits()
    found.refresh()
    with mock.patch.object(limits, "newest_data") as read:
      found.refresh()
    read.assert_not_called()

  def test_cameras_read_anew(self):
    # the shipped cameras say more than the ones an older version made of a newer file; not when that's what this one made
    shipped, updated = data(cameras=[camera(1, 50, 0)], built="2026-12-01"), data(cameras=[camera(2, 50, 0)], built="2027-01-01")
    shipped["cameras"]["form"] = 2
    tw_limits.write_data(shipped, self.shipped)
    for form, newest in ((None, 1), (1, 1), (2, 2), ("2", 1), (True, 1)):
      updated["cameras"].pop("form", None)
      if form is not None:
        updated["cameras"]["form"] = form
      tw_limits.write_data(updated, self.installed)
      found = tw_limits.newest_data() or {}
      assert found["cameras"]["list"] == [list(camera(newest, 50, 0))] and found["taipei"]["date"] == "2027-01-01", form

  def test_bad_files(self):
    # cut short, another version's, not the data, or with something in it that can't be used: the shipped one, or none
    tw_limits.write_data(data(built="2026-12-01"), self.shipped)
    good = gzip.compress(json.dumps(data(built="2027-01-01")).encode())
    for raw in (b"", b"<html>", good[:len(good) // 2], gzip.compress(b"[]"), gzip.compress(json.dumps(data() | {"version": 99}).encode()),
                gzip.compress(json.dumps(data() | {"cameras": None}).encode())):
      Path(self.installed).write_bytes(raw)
      assert (tw_limits.newest_data() or {}).get("built") == "2026-12-01", raw[:20]
    broken = data({"台3": {"line": [[[0, "x", 1]]], "up": [], "down": []}}, built="2027-01-01")
    tw_limits.write_data(broken, self.installed)
    found = TwLimits()
    found.refresh()
    assert found.built == "" and found.update(1., LAT, LON, NORTH, 4., Way("3", "primary")) == limits.NO_LIMIT


class TestWarnings(OpenpilotTestCase):
  """the cameras to warn of, whatever the limits are"""
  def test_on_a_road(self):
    # the same limit as the sign's, on its own way or both, with what's known of a stretch
    cameras = [camera(5000, 60, 0, "台3"), camera(8000, 60, BOTH_WAYS, "台3"),
               camera(12000, 50, BOTH_WAYS_UNKNOWN, "台3", (12000, 14000), "台3線12K至14K(區間測速)")]
    drive = Drive(data({"台3": road(up=[(0, 60, 0)], down=[(20000, 60, 0)])}, cameras=cameras))
    assert drive.cameras(4000) == [(60, 1000, False, 0)]
    assert drive.cameras(3010) == [(60, 1990, False, 0)] and drive.cameras(2990) == [] and drive.cameras(5010) == []
    assert drive.cameras(7400) == [(60, 600, False, 0)] and drive.cameras(11500) == [(50, 500, True, 2000)]
    drive.limits.reset()  # southwards: the stretch starts at its other end
    assert drive.cameras(14500, SOUTH) == [(50, 500, True, 2000)] and drive.cameras(12500, SOUTH) == []
    assert drive.cameras(8300, SOUTH) == [(60, 300, False, 0)] and drive.cameras(5500, SOUTH) == []

  def test_whose_it_is(self):
    three = {"台3": road(up=[(0, 60, 0)])}
    # a mountain road's line is straight between its posts, but a camera far from it is another road's
    assert Drive(data(three, cameras=[camera(5000, 60, 0, "台3", aside=120.)])).cameras(4800) == [(60, 200, False, 0)]
    assert Drive(data(three, cameras=[camera(5000, 60, 0, "台3", aside=160.)])).cameras(4800) == []
    # a crossing named after another street: that one's, unless it looks along this road
    for heading, warned in ((0, True), (BOTH_WAYS, True), (40, False), (90, False), (BOTH_WAYS + 90, False), (BOTH_WAYS_UNKNOWN, False)):
      drive = Drive(data(three, cameras=[camera(5000, 50, heading, "台3", address="中正路與台3線路口")]))
      assert bool(drive.cameras(4800)) == warned, heading
      drive = Drive(data(three, cameras=[camera(5000, 50, heading, "台3", address="台3線與中正路口")]))
      assert bool(drive.cameras(4800)) == (heading not in (90,)), heading
    # and on its own street it's that street's camera
    drive = Drive(data(three, cameras=[camera(5000, 50, BOTH_WAYS, "台3", address="中正路與台3線路口", aside=160.)]))
    assert drive.cameras(4800, way=Way("", "secondary", "中正路"), aside=160.) == [(50, 200, False, 0)]
    assert drive.at(4900, way=Way("", "secondary", "中正路"), aside=160.)[0] == 0  # its limit may be the road's: only warned of
    # its kilometres aren't this road's: just its own place, of a stretch whose end isn't known
    drive = Drive(data(three, cameras=[camera(5000, 50, 0, "台3", (9000, 11000), "台3線9K至11K(區間測速)")]))
    assert drive.cameras(4800) == [(50, 200, True, 0)] and drive.cameras(8800) == []

  def test_two_rows(self):
    # each way's row of a stretch, both saying both ways: one camera each way
    rows = [camera(m, 60, BOTH_WAYS_UNKNOWN, "台3", (6000, 9000), f"台3線{n}(區間測速)") for m, n in ((6000, "6K至9K"), (9000, "9K至6K"))]
    drive = Drive(data({"台3": road(up=[(0, 60, 0)], down=[(20000, 60, 0)])}, cameras=rows))
    assert drive.cameras(5500) == [(60, 500, True, 3000)]
    drive.limits.reset()
    assert drive.cameras(9500, SOUTH) == [(60, 500, True, 3000)]

  def test_side_road(self):
    # as the limits: an expressway's isn't its side road's
    drive = Drive(data({"台61": road(up=[(0, 90, 0)])}, cameras=[camera(5000, 90, 0, "台61")]))
    assert drive.cameras(4500, way=Way("61", "trunk")) == [(90, 500, False, 0)] and drive.cameras(4500, way=Way("61", "primary")) == []
    assert drive.cameras(4500, way=Way("61", "trunkLink")) == []

  def test_freeway(self):
    # 國道's, with and without its lines (there are none before the first update); the elevated 國道1號's is on that road alone
    more = [camera(5000, 100, 0, "國1", address="國道一號北向41公里"), camera(5200, 90, 0, "國1", address="國道一號五楊高架北向41公里", aside=20.)]
    for freeway in (None, {"國1": road(up=[(0, 100, 0)], length=300000)}):
      drive = Drive(data(None, freeway, more=more))
      assert drive.cameras(4600, way=Way("1", "motorway")) == [(100, 400, False, 0)], freeway
      assert drive.cameras(4800, way=Way("1甲", "motorway"), aside=15.) == [(90, 400, False, 0)], freeway
      assert drive.cameras(4600, way=Way("3", "motorway")) == [] and drive.cameras(4600, way=Way("1", "primary")) == [], freeway
      drive.limits.reset()
      assert drive.cameras(5400, SOUTH, way=Way("1", "motorway")) == [], freeway

  def test_on_a_street(self):
    way = Way("", "secondary", "中正路一段", 50 * KPH)
    drive = Drive(data(cameras=[camera(1000, 50, 0, address="中正路一段100號前"), camera(1400, 50, 180, address="中正路300號前"),
                                camera(1500, 60, 0, address="中山路20號前", aside=5.), camera(1600, 50, 0, address="自強路(區間測速)")]))
    assert drive.cameras(700, way=way) == [(50, 300, False, 0)]
    # as far as it goes from any place in the grid the cameras are kept in, and no further
    east_deg = 1 / (M_PER_DEG * math.cos(math.radians(24.9)))
    for east, north, heading, (m, there) in itertools.product(range(0, 500, 100), range(0, 600, 100), range(0, 360, 90), ((790., True), (810., False))):
      lat, lon = 24.9 + north / M_PER_DEG, 121.2 + east * east_deg
      x, y = m * math.sin(math.radians(heading)), m * math.cos(math.radians(heading))
      found = TwLimits()
      found.load(data(cameras=[(round((lat + y / M_PER_DEG) * 1e6), round((lon + x * east_deg) * 1e6), 50, heading, "", 0, 0, "中正路9號前")]))
      assert bool(found.cameras(lat, lon, heading, way)) == there, (east, north, heading, m)
    assert drive.cameras(700, way=way, aside=50.) == [(50, 300, False, 0)] and drive.cameras(900, way=way, aside=50.) == []  # the street may bend
    assert drive.cameras(1200, way=way) == [] and drive.cameras(1200, way=Way("", "secondary", "中山路")) == [(60, 300, False, 0)]
    assert drive.cameras(1300, way=Way("", "secondary", "自強路")) == [(50, 300, True, 0)]
    # a 省道's street in a town: the camera's address has the street's name
    drive = Drive(data({"台3": road(up=[(0, 50, 0)])}, cameras=[camera(1000, 50, 0, address="中豐路5號前")]))
    assert drive.cameras(700, way=Way("3", "primary", "中豐路")) == [(50, 300, False, 0)] and drive.cameras(700) == []

  def test_no_cameras(self):
    drive = Drive(data({"台3": road(up=[(0, 60, 0)])}))
    assert drive.cameras(1000) == [] and not drive.limits.has_cameras
    assert drive.limits.cameras(*at(1000), NORTH, Way()) == []


class TestShipped(OpenpilotTestCase):
  """the data that comes with this branch"""
  def test_cameras(self):
    shipped = tw_limits.read_data(tw_limits.SHIPPED_PATH) or {}
    assert shipped["cameras"]["form"] == build.CAMERAS_FORM and len(shipped["cameras"]["more"]) > 150
    found = TwLimits()
    found.load(shipped)
    assert found.has_cameras
    spots = [spot for r in found.roads.values() for up in (True, False) for _, spot in r.spots[up]] + [c.spot for cell in found.cells.values() for c in cell]
    ids = [spot.id for spot in spots]
    assert len(spots) > 2000 and len(set(ids)) == len(ids) and min(ids) > 0
    stretches = [spot for spot in spots if spot.length]
    assert len(stretches) >= 50 and all(spot.section and 500 <= spot.length <= 13000 for spot in stretches)
    # 台64: eastwards the cameras at 10.4K and 20.2K, and the stretches from 21.4K and 25.2K; westwards the ones from 28.2K and 5.4K
    expressway = found.roads["台64"].spots
    for up, there in ((True, [(10400, 80, 0), (20200, 60, 0), (21400, 70, 1800), (25200, 70, 3000)]),
                      (False, [(-28200, 70, 3000), (-23000, 70, 0), (-9500, 80, 0), (-5400, 80, 3800)])):
      assert [(round(s, -2), spot.limit, spot.length) for s, spot in expressway[up]] == there

  def test_shipped(self):
    shipped = tw_limits.read_data(tw_limits.SHIPPED_PATH)
    assert shipped is not None
    assert len(shipped["provincial"]["routes"]) >= build.MIN_COUNTS["roads"] and shipped["provincial"]["count"] >= build.MIN_COUNTS["signs"]
    assert shipped["cameras"]["count"] == len(shipped["cameras"]["list"]) >= build.MIN_COUNTS["cameras"]
    found = TwLimits()
    found.load(shipped)
    segments = [s for r in found.roads.values() for up in (True, False) for s in r.segments[up]]
    assert len(segments) > 8000 and all(s.limit in build.LIMITS and s.start < s.end for s in segments)
    for r in found.roads.values():
      for up in (True, False):
        ends = [(s.start, s.end) for s in r.segments[up]]
        assert all(a[1] <= b[0] + 1e-6 for a, b in itertools.pairwise(ends)), r.name

  def test_places(self):
    # 台61 at 觀音 (90), 台64 at 八里 (80), the 台3's 60 and 台7乙's 40 (區間測速) in 桃園 and 三峽
    found = TwLimits()
    found.load(tw_limits.read_data(tw_limits.SHIPPED_PATH) or {})
    for route, m, highway, limit in (("台61", 40000, "trunk", 90), ("台64", 5000, "trunk", 80), ("台7乙", 6000, "primary", 40)):
      place = found.roads[route]
      i = max(n for n in range(len(place.m0)) if place.m0[n] <= m)
      t = (m - place.m0[i]) / place.dm[i]
      lat, lon = place.lat0[i] + t * place.dlat[i], place.lon0[i] + t * place.dlon[i]
      _, _, heading = place.locate(lat, lon)
      found.reset()
      assert round(found.update(100., lat, lon, heading, 4., Way(route, highway)).limit / KPH) == limit, route
