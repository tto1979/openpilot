#!/usr/bin/env python3
"""TOP: the mapd just built, run on the arm64 runner as TOP runs it, over msgq at TOP's commit:
- queues of TOP's sizes (services.py) and readers (msgq.h, found where mapd looks for it), USE_MSGQ_PREFIX=true
- a download asked as TOP asks it (mapdIn download "nation.TW"), followed on mapdExtendedOut.downloadProgress to the end
- a GPS fix on a road of the maps it downloaded (found in them), and mapdOut must give that road's limit and name
Exits non-zero on anything else."""
import argparse
import json
import math
import os
import random
from types import SimpleNamespace
import re
import subprocess
import sys
import time
from pathlib import Path

import capnp
import msgq

SMALL, MEDIUM, BIG = 250 * 1024, 2 * 1024 * 1024, 10 * 1024 * 1024
# TOP's openpilot/cereal/services.py, which mapd's table (settings/const.go) must match: msgq sizes a queue's file
# to whoever opens it, and two sizes for one queue is a reader past its end
SIZES = {"gpsLocationExternal": SMALL, "gpsLocation": SMALL, "carState": SMALL, "selfdriveState": SMALL,
         "modelV2": BIG, "mapdIn": MEDIUM, "mapdOut": MEDIUM, "mapdExtendedOut": MEDIUM}
LOCATION = "nation.TW"
OSM = Path("/data/media/0/osm")


def fail(msg: str) -> None:
  print(f"FAIL: {msg}", flush=True)
  sys.exit(1)


class Bus:
  def __init__(self, log):
    self.log = log
    self.pubs = {s: msgq.pub_sock(s, SIZES[s]) for s in ("gpsLocationExternal", "carState", "mapdIn")}
    self.subs = {s: msgq.sub_sock(s, conflate=True, segment_size=SIZES[s]) for s in ("mapdOut", "mapdExtendedOut")}

  def send(self, which: str, fill) -> None:
    event = self.log.Event.new_message()
    event.logMonoTime = time.monotonic_ns()
    event.valid = True
    fill(event.init(which))
    self.pubs[which].send(event.to_bytes())

  def latest(self, which: str):
    data = self.subs[which].receive(non_blocking=True)
    if data is None:
      return None
    with self.log.Event.from_bytes(data, traversal_limit_in_words=2**63) as event:
      return getattr(event, which).to_dict()


def wait_for(what: str, timeout: float, check, every=None) -> object:
  end = time.monotonic() + timeout
  while time.monotonic() < end:
    if every is not None:
      every()
    if (result := check()) is not None:
      return result
    time.sleep(0.05)
  fail(f"timed out waiting for {what}")


def download(bus: Bus) -> dict:
  def ask(field):
    field.type = "download"
    field.str = LOCATION
  last_ask = [0.]
  def ask_until_started():
    if time.monotonic() - last_ask[0] > 5.:  # lost if mapd's mapdIn reader wasn't there yet: asked again
      bus.send("mapdIn", ask)
      last_ask[0] = time.monotonic()
  def started():
    out = bus.latest("mapdExtendedOut")
    p = out and out.get("downloadProgress", {})
    return p if p and p.get("locations") == [LOCATION] else None
  progress = wait_for("the download to start", 60., started, ask_until_started)
  print(f"download started: {progress}", flush=True)
  seen = [progress]
  def finished():
    out = bus.latest("mapdExtendedOut")
    if not out:
      return None
    p = out.get("downloadProgress", {})
    if p != seen[-1]:
      print(f"  {p.get('downloadedFiles', 0)}/{p.get('totalFiles', 0)} active={p.get('active', False)}", flush=True)
      seen.append(p)
    return p if not p.get("active", False) else None
  progress = wait_for("the download to finish", 1500., finished)
  total, done = progress.get("totalFiles", 0), progress.get("downloadedFiles", 0)
  if progress.get("cancelled", False) or total == 0 or done != total:
    fail(f"download didn't finish whole: {progress}")
  return progress


def bearing(a, b) -> float:
  lat1, lat2 = math.radians(a.latitude), math.radians(b.latitude)
  dlon = math.radians(b.longitude - a.longitude)
  y = math.sin(dlon) * math.cos(lat2)
  x = math.cos(lat1) * math.sin(lat2) - math.sin(lat1) * math.cos(lat2) * math.cos(dlon)
  return (math.degrees(math.atan2(y, x)) + 360.) % 360.


def roads(offline_schema) -> list[tuple[float, float, float, float, str]]:
  """(lat, lon, bearing, limit m/s, name) at the middle of a long straight-ish segment of named ways with a limit, in
  the maps mapd downloaded"""
  found = []
  tiles = sorted(p for p in (OSM / "offline").rglob("*") if p.is_file() and not p.name.endswith(".part"))
  if not tiles:
    fail(f"no map tiles in {OSM / 'offline'}")
  print(f"{len(tiles)} tile files, {sum(t.stat().st_size for t in tiles) / 1e6:.1f} MB", flush=True)
  stats = {"ways": 0, "limit": 0, "named": 0, "advisory": 0, "conditional": 0, "hazard": 0, "named_no_limit": 0}
  hazards: dict[str, int] = {}
  classes: dict[str, list[int]] = {}
  for tile in sorted(tiles, key=lambda t: t.stat().st_size, reverse=True)[:20]:
    data = offline_schema.Offline.from_bytes_packed(tile.read_bytes(), traversal_limit_in_words=2**63)
    for way in data.ways:
      stats["ways"] += 1
      stats["limit"] += way.maxSpeed > 0
      stats["named"] += bool(way.name)
      stats["advisory"] += way.advisorySpeed > 0
      stats["conditional"] += bool(way.maxSpeedConditional or way.maxSpeedForwardConditional or way.maxSpeedBackwardConditional)
      stats["named_no_limit"] += bool(way.name) and way.maxSpeed <= 0 and way.maxSpeedForward <= 0
      if way.hazard:
        stats["hazard"] += 1
        hazards[way.hazard] = hazards.get(way.hazard, 0) + 1
      c = classes.setdefault(str(way.highwayClass), [0, 0])
      c[0] += 1
      c[1] += way.maxSpeed > 0 or way.maxSpeedForward > 0
      if (way.maxSpeed <= 0 or not way.name or way.maxSpeedForward or way.maxSpeedBackward or len(way.nodes) < 2
          or way.maxSpeedConditional or way.maxSpeedForwardConditional or way.maxSpeedBackwardConditional):
        continue
      nodes = list(way.nodes)
      for a, b in zip(nodes, nodes[1:], strict=False):
        dy = (b.latitude - a.latitude) * 111_000
        dx = (b.longitude - a.longitude) * 111_000 * math.cos(math.radians(a.latitude))
        if math.hypot(dx, dy) > 150:
          found.append(((a.latitude + b.latitude) / 2, (a.longitude + b.longitude) / 2, bearing(a, b), way.maxSpeed, way.name))
          break
  print(f"in the 20 largest tiles: {stats}, {len(found)} road segments to try", flush=True)
  print(f"hazards: {sorted(hazards.items(), key=lambda kv: -kv[1])[:25]}", flush=True)
  print(f"ways (with a limit) by class: {classes}", flush=True)
  return found


def drive(bus: Bus, road) -> dict | None:
  lat, lon, heading, limit, name = road
  def gps(g):
    g.latitude, g.longitude, g.bearingDeg, g.speed = lat, lon, heading, 15.
    g.altitude, g.horizontalAccuracy, g.bearingAccuracyDeg, g.speedAccuracy = 10., 3., 2., 0.5
    g.hasFix, g.flags, g.source = True, 1, "ublox"
    g.unixTimestampMillis = int(time.time() * 1000)
  def car(c):
    c.vEgo, c.aEgo = 15., 0.
  def tick():
    bus.send("carState", car)
    bus.send("gpsLocationExternal", gps)
  def on_road():
    out = bus.latest("mapdOut")
    return out if out and out.get("roadName") == name and abs(out.get("speedLimit", 0.) - limit) < 0.01 else None
  end = time.monotonic() + 8.
  while time.monotonic() < end:
    tick()
    if (out := on_road()) is not None:
      return out
    time.sleep(0.1)
  return None


def loop_ramps(offline_schema) -> list[tuple[int, list[tuple[float, float]]]]:
  """interchange ramps (motorwayLink) that turn 200 degrees or more within 700 m: loop ramps, their way ids and nodes"""
  found = []
  for tile in sorted((OSM / "offline").rglob("*")):
    if not tile.is_file() or tile.name.endswith(".part"):
      continue
    data = offline_schema.Offline.from_bytes_packed(tile.read_bytes(), traversal_limit_in_words=2**63)
    for way in data.ways:
      if str(way.highwayClass) != "motorwayLink" or len(way.nodes) < 8:
        continue
      nodes = [(n.latitude, n.longitude) for n in way.nodes]
      turn, length, prev = 0., 0., None
      for a, b in zip(nodes, nodes[1:], strict=False):
        h = bearing(SimpleNamespace(latitude=a[0], longitude=a[1]), SimpleNamespace(latitude=b[0], longitude=b[1]))
        if prev is not None:
          turn += abs((h - prev + 180.) % 360. - 180.)
        prev = h
        length += math.hypot((b[0] - a[0]) * 111_000, (b[1] - a[1]) * 111_000 * math.cos(math.radians(a[0])))
      if turn >= 200. and length < 700.:
        found.append((way.id, nodes))
    if len(found) >= 5:
      break
  return found


def drive_loop(bus: Bus, nodes, v: float = 16.) -> tuple[list[float], list[tuple[int, str]]]:
  """along a loop ramp at v from its start, GPS ten times a second: mapd's curve speeds on the way, and the road (its way
  id, how it was taken) it had the car on"""
  speeds: list[float] = []
  on: list[tuple[int, str]] = []
  seg = [(a, b, math.hypot((b[0] - a[0]) * 111_000, (b[1] - a[1]) * 111_000 * math.cos(math.radians(a[0])))) for a, b in zip(nodes, nodes[1:], strict=False)]
  s_total = sum(d for _, _, d in seg)
  s_now = 0.
  while s_now < min(s_total, 300.):
    rest, k = s_now, 0
    while k < len(seg) - 1 and rest > seg[k][2]:
      rest -= seg[k][2]
      k += 1
    a, b, d = seg[k]
    f = min(rest / d, 1.) if d > 0 else 0.
    lat, lon = a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])
    heading = bearing(SimpleNamespace(latitude=a[0], longitude=a[1]), SimpleNamespace(latitude=b[0], longitude=b[1]))
    def gps(g, lat=lat, lon=lon, heading=heading):
      g.latitude, g.longitude, g.bearingDeg, g.speed = lat, lon, heading, v
      g.hasFix, g.flags, g.source = True, 1, "ublox"
      g.unixTimestampMillis = int(time.time() * 1000)
    def car(c):
      c.vEgo, c.aEgo = v, 0.
    for _ in range(2):
      bus.send("carState", car)
      time.sleep(0.05)
    bus.send("gpsLocationExternal", gps)
    if (o := bus.latest("mapdOut")) is not None:
      speeds.append(round(o.get("mapCurveSpeed", 0.), 1))
      on.append((o.get("wayId", 0), str(o.get("waySelectionType"))))
    s_now += v * 0.1
  return speeds, on


def lat_a(ext: dict) -> dict:
  return {p: v.get("map_curve_target_lat_a") for p, v in json.loads(ext.get("settings") or "{}").get("personalities", {}).items()}


def settings(bus: Bus, ext: dict) -> None:
  """as TOP's mapd_manager: mapd saved its own settings (none were there), TOP's curve lateral acceleration written over
  them (2.0 for every personality, the rest kept), mapd asked to read them again (mapdIn reloadSettings)"""
  print(f"curve lateral acceleration mapd runs with: {lat_a(ext)}", flush=True)
  path = Path("/data/params/d/MapdSettings")
  saved = json.loads(path.read_text())  # mapd saves them all once it waited for them
  for p in ("relaxed", "standard", "aggressive"):
    saved.setdefault("personalities", {}).setdefault(p, {})["map_curve_target_lat_a"] = 2.0
  tmp = path.with_suffix(".tmp")
  tmp.write_text(json.dumps(saved))
  tmp.replace(path)
  def reload(field):
    field.type = "reloadSettings"
  bus.send("mapdIn", reload)
  def applied():
    out = bus.latest("mapdExtendedOut")
    return out if out and lat_a(out) == {"relaxed": 2.0, "standard": 2.0, "aggressive": 2.0} else None
  out = wait_for("mapd to run with TOP's curve settings", 10., applied)
  print(f"after reloadSettings: {lat_a(out)}", flush=True)


def keep_driving(bus: Bus, road, seconds: float) -> dict:
  """GPS on the road for a while; mapd's last mapdExtendedOut with a path then, or the last one"""
  lat, lon, heading, _, _ = road
  last: dict = {}
  end = time.monotonic() + seconds
  while time.monotonic() < end:
    def gps(g):
      g.latitude, g.longitude, g.bearingDeg, g.speed = lat, lon, heading, 15.
      g.hasFix, g.flags, g.source = True, 1, "ublox"
      g.unixTimestampMillis = int(time.time() * 1000)
    bus.send("gpsLocationExternal", gps)
    if (o := bus.latest("mapdOut")) is not None and o.get("mapCurveSpeed", 0.) > 0.:
      print(f"  mapCurveSpeed {o['mapCurveSpeed']:.1f} m/s", flush=True)
    if (out := bus.latest("mapdExtendedOut")) is not None:
      last = out
      if out.get("path"):
        return out
    time.sleep(0.1)
  print(f"mapdExtendedOut without a path: { {k: v for k, v in last.items() if k != 'settings'} }", flush=True)
  return last


FAST = ("motorway", "trunk")
STREETS = ("primary", "secondary", "tertiary", "unclassified")


def viaducts(offline_schema) -> list[tuple]:
  """(the expressway's way, the street's, the driven line's nodes): two roads 3 to 25 m apart the same way for 350 m,
  without a node of both: one's over the other, or beside it"""
  found = []
  tiles = sorted((p for p in (OSM / "offline").rglob("*") if p.is_file() and not p.name.endswith(".part")), key=lambda t: -t.stat().st_size)
  for tile in tiles[:20]:
    data = offline_schema.Offline.from_bytes_packed(tile.read_bytes(), traversal_limit_in_words=2**63)
    ways = [(w.id, str(w.highwayClass), w.oneWay, [(n.latitude, n.longitude) for n in w.nodes]) for w in data.ways
            if str(w.highwayClass) in FAST + STREETS]
    cells: dict[tuple[int, int], list] = {}
    for way in ways:
      if way[1] in STREETS:
        for a, b in zip(way[3], way[3][1:], strict=False):
          steps = max(int(max(abs(a[0] - b[0]), abs(a[1] - b[1])) / 0.0005), 1)
          for i in range(steps + 1):
            cell = (round((a[0] + (b[0] - a[0]) * i / steps) / 0.001), round((a[1] + (b[1] - a[1]) * i / steps) / 0.001))
            if way not in cells.setdefault(cell, []):
              cells[cell].append(way)
    for way in ways:
      if way[1] not in FAST or not way[2]:
        continue
      kx = 111_195 * math.cos(math.radians(way[3][0][0]))
      line = [(n[1] * kx, n[0] * 111_195) for n in way[3]]
      if sum(math.dist(a, b) for a, b in zip(line, line[1:], strict=False)) < 350.:
        continue
      near = {}
      for lat, lon in way[3]:
        for street in cells.get((round(lat / 0.001), round(lon / 0.001)), []):
          near[street[0]] = street
      for street in near.values():
        if set(way[3]) & set(street[3]):
          continue
        other = [(n[1] * kx, n[0] * 111_195) for n in street[3]]
        away = []
        for x, y in line:
          d = min(_off(x, y, a, b) for a, b in zip(other, other[1:], strict=False))
          away.append(d)
        if len(away) > 2 and min(away) >= 3. and max(away) <= 25.:
          found.append((way[0], street[0], way[3]))
          break
  return found


def _off(x: float, y: float, a: tuple[float, float], b: tuple[float, float]) -> float:
  dx, dy = b[0] - a[0], b[1] - a[1]
  t = min(max(((x - a[0]) * dx + (y - a[1]) * dy) / max(dx * dx + dy * dy, 1e-9), 0.), 1.)
  return math.hypot(x - a[0] - t * dx, y - a[1] - t * dy)


def choose_level(bus: Bus, way: int, street: int, nodes) -> bool:
  """along the expressway as mapd has it, the driver says surface: the street at once, kept, and back by elevated"""
  kx = 111_195 * math.cos(math.radians(nodes[0][0]))
  v, told, seen, at = 16., [], [], 0.
  legs = [(a, b, math.hypot((b[1] - a[1]) * kx, (b[0] - a[0]) * 111_195)) for a, b in zip(nodes, nodes[1:], strict=False)]
  length = sum(leg[2] for leg in legs)
  span = min(length - 30., 480.)
  while at < span:
    left = at
    for a, b, d in legs:  # noqa: B007
      if left <= d:
        break
      left -= d
    heading = math.degrees(math.atan2((b[1] - a[1]) * kx, (b[0] - a[0]) * 111_195)) % 360.
    lat, lon = a[0] + (b[0] - a[0]) * left / d, a[1] + (b[1] - a[1]) * left / d
    def gps(g, lat=lat, lon=lon, heading=heading):
      g.latitude, g.longitude, g.bearingDeg, g.speed = lat, lon, heading, v
      g.horizontalAccuracy, g.hasFix, g.flags, g.source = 2., True, 1, "ublox"
      g.unixTimestampMillis = int(time.time() * 1000)
    def car(c):
      c.vEgo, c.aEgo = v, 0.
    bus.send("carState", car)
    bus.send("gpsLocationExternal", gps)
    out = bus.latest("mapdOut")
    if out is not None:
      seen.append((round(at), out.get("wayId"), out.get("roadLevel"), out.get("roadLevelChosen")))
    for when, level in ((.35 * span, "surface"), (.7 * span, "elevated")):
      if at >= when and level not in told:
        def ask(m, level=level):
          m.type, m.str = "setRoadLevel", level
        bus.send("mapdIn", ask)
        told.append(level)
    time.sleep(0.1)
    at += v * 0.1
  def on(start: float, end: float) -> set:
    return {s[1:] for s in seen if start <= s[0] < end}
  first, chosen, back = on(.22 * span, .34 * span), on(.35 * span + 8., .69 * span), on(.7 * span + 8., span)
  print(f"  {way} over {street}: {first} -> surface {chosen} -> elevated {back}", flush=True)
  # the last pair's choice is still on at first, mostly: the car is put here within choiceKeep of it
  return ({s[:2] for s in first} == {(way, "elevated")} and {s[1:] for s in chosen} == {("surface", True)}
          and way not in {s[0] for s in chosen} and {s[1:] for s in back} == {("elevated", True)} and way in {s[0] for s in back})


def main() -> None:
  parser = argparse.ArgumentParser()
  parser.add_argument("--mapd", required=True)
  parser.add_argument("--schema", required=True, help="mapd's cereal folder")
  parser.add_argument("--go-capnp", required=True, help="the folder of go.capnp")
  parser.add_argument("--msgq-header", required=True, help="msgq.h at TOP's msgq commit")
  args = parser.parse_args()

  capnp.remove_import_hook()
  log = capnp.load(os.path.join(args.schema, "log", "log.capnp"), imports=[args.go_capnp])
  offline_schema = capnp.load(os.path.join(args.schema, "offline", "offline.capnp"), imports=[args.go_capnp])

  # as TOP launches it (top/mapd/__init__.py, mapd_command): msgq's file names, and its reader slots from msgq.h
  readers = re.search(r"^\s*#\s*define\s+NUM_READERS\s+([0-9]+)\b", Path(args.msgq_header).read_text(), re.MULTILINE)
  if readers is None:
    fail(f"no NUM_READERS in {args.msgq_header}")
  env = dict(os.environ, USE_MSGQ_PREFIX="true", MAPD_MSGQ_QUEUE_SIZE=readers.group(1))
  with open("mapd.log", "w") as out:
    mapd = subprocess.Popen([args.mapd], env=env, stdout=out, stderr=subprocess.STDOUT)
  try:
    bus = Bus(log)
    first = wait_for("mapdOut", 30., lambda: bus.latest("mapdOut"))
    print(f"mapdOut: {first}", flush=True)
    time.sleep(1.)
    progress = download(bus)
    print(f"downloaded: {progress}", flush=True)

    candidates = roads(offline_schema)
    if not candidates:
      fail("no named road with a limit in the maps")
    random.Random(0).shuffle(candidates)
    hits, last_ok = 0, None
    for road in candidates[:12]:
      out = drive(bus, road)
      got = out and {k: out.get(k) for k in ('roadName', 'speedLimit', 'wayId', 'tileLoaded')}
      print(f"{'OK ' if out else 'no '} {road} -> {got}", flush=True)
      hits += out is not None
      if out is not None:
        last_ok = road
      if hits >= 3:
        break
    if hits < 3:
      fail(f"mapd gave the road's limit and name on {hits} of the roads tried")
    # the path (M-TSC's curve speeds), while driving on the last road found: mapdExtendedOut is rebuilt once a second
    ext = keep_driving(bus, last_ok, 8.)
    path = ext.get("path", [])
    speeds = [p["targetVelocity"] for p in path if p.get("targetVelocity", 0.) > 0.]
    print(f"path points: {len(path)}, with a target velocity: {len(speeds)} (min {min(speeds, default=0):.1f} m/s), "
          f"position {ext.get('position')}", flush=True)
    if not path:
      fail("mapdExtendedOut has no path")
    settings(bus, ext)
    # M-TSC's curve speed (mapdOut.mapCurveSpeed) on loop ramps, at TOP's 2.0 m/s^2: under the speed driven onto them
    ramps = loop_ramps(offline_schema)
    print(f"{len(ramps)} loop ramps found", flush=True)
    slowed = 0
    for ramp, nodes in ramps[:5]:
      speeds, on = drive_loop(bus, nodes)
      print(f"  loop ramp {ramp} at {nodes[0]}: mapCurveSpeed {speeds}", flush=True)
      runs: list[list] = []  # [road, taken how, fixes]
      for road in on:
        if runs and runs[-1][0] == road[0]:
          runs[-1][2] += 1
        else:
          runs.append([*road, 1])
      print(f"    on the ramp {sum(w == ramp for w, _ in on)} of {len(on)} fixes; the roads in turn: {runs}", flush=True)
      slowed += any(0. < v < 16. for v in speeds)
    if ramps and slowed == 0:
      fail("no curve speed under the speed on any loop ramp")
    # TOP's patch 0002: the driver's choice of the road over or under the other one (mapdIn setRoadLevel)
    pairs = viaducts(offline_schema)
    print(f"{len(pairs)} expressways over or beside a street", flush=True)
    random.Random(0).shuffle(pairs)
    chosen = [choose_level(bus, *pair) for pair in pairs[:10]]
    if len(chosen) == 10 and sum(chosen) < 7:
      fail(f"the driver's choice was taken and kept on {sum(chosen)} of {len(chosen)}")
    if mapd.poll() is not None:
      fail(f"mapd exited: {mapd.returncode}")
    print("PASS", flush=True)
  finally:
    mapd.terminate()
    try:
      mapd.wait(5)
    except subprocess.TimeoutExpired:
      mapd.kill()
    print(Path("mapd.log").read_text()[-4000:], flush=True)


if __name__ == "__main__":
  main()
