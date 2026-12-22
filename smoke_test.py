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
