"""tw branch only: Taiwan's OSM maps as mapd has them, against the government's data: how the roads' numbers are written,
how far the ways are from the data's lines, and where the two limits differ"""
import collections
import io
import math
import sys
import tarfile
import tempfile
from pathlib import Path

import capnp
import numpy as np
import requests

from openpilot.top.mapd.tw_limits import newest_data
from openpilot.top.mapd.tw_limits.limits import _SECTION, KPH, SHIPPED_PATH, TAIPEI_ALIASES, TwLimits, Way, in_taipei, refs, street

SCHEMA = """@0xda3a0d9284ca402f;
enum HighwayClass { unknown @0; motorway @1; motorwayLink @2; trunk @3; trunkLink @4; primary @5; primaryLink @6; secondary @7; secondaryLink @8;
  tertiary @9; tertiaryLink @10; unclassified @11; residential @12; livingStreet @13; }
struct Way { name @0 :Text; ref @1 :Text; maxSpeed @2 :Float64; minLat @3 :Float64; minLon @4 :Float64; maxLat @5 :Float64; maxLon @6 :Float64;
  nodes @7 :List(Coordinates); lanes @8 :UInt8; advisorySpeed @9 :Float64; hazard @10 :Text; oneWay @11 :Bool; maxSpeedForward @12 :Float64;
  maxSpeedBackward @13 :Float64; id @14 :Int64; highwayClass @15 :HighwayClass; maxSpeedConditional @16 :Text;
  maxSpeedForwardConditional @17 :Text; maxSpeedBackwardConditional @18 :Text; }
struct Coordinates { latitude @0 :Float64; longitude @1 :Float64; }
struct Offline { minLat @0 :Float64; minLon @1 :Float64; maxLat @2 :Float64; maxLon @3 :Float64; ways @4 :List(Way); overlap @5 :Float64; }
"""


def boxes(folder: str):
  if folder:
    yield from (p.read_bytes() for p in Path(folder).rglob("*") if p.is_file())
    return
  for lat in (20, 22, 24):
    reply = requests.get(f"https://map-data.pfeifer.dev/offline/{lat}/120.tar.gz", headers={"User-Agent": "mapd"}, timeout=300)
    print(lat, reply.status_code, len(reply.content), flush=True)
    reply.raise_for_status()
    with tarfile.open(fileobj=io.BytesIO(reply.content)) as tar:
      for member in tar:
        if member.isfile():
          yield tar.extractfile(member).read()


def ways(folder: str):
  with tempfile.TemporaryDirectory() as tmp:
    schema = Path(tmp, "offline.capnp")
    schema.write_text(SCHEMA)
    offline = capnp.load(str(schema))
    seen = set()
    for raw in boxes(folder):
      for w in offline.Offline.from_bytes_packed(raw, traversal_limit_in_words=2 ** 60).ways:
        if w.id in seen:
          continue
        seen.add(w.id)
        yield (w.id, w.name, w.ref, str(w.highwayClass), w.oneWay, w.maxSpeed, w.maxSpeedForward, w.maxSpeedBackward,
               np.array([(n.latitude, n.longitude) for n in w.nodes]))


def main() -> None:
  found = TwLimits()
  print("data", SHIPPED_PATH)
  found.load(newest_data() or {})
  written: dict[str, collections.Counter] = collections.defaultdict(collections.Counter)
  taken, missed = collections.Counter(), collections.Counter()
  offsets: dict[str, list[float]] = collections.defaultdict(list)
  compared: dict[str, collections.Counter] = collections.defaultdict(collections.Counter)
  differ: dict[str, collections.Counter] = collections.defaultdict(collections.Counter)
  names, camera_ways = collections.Counter(), 0
  taipei_named: dict[str, collections.Counter] = collections.defaultdict(collections.Counter)
  examples = []
  km = collections.Counter()
  for number, name, ref, highway, one_way, both, forward, backward, nodes in ways(sys.argv[1] if len(sys.argv) > 1 else ""):
    if len(nodes) < 2:
      continue
    names[street(name)] += 1
    if ref and highway in ("motorway", "trunk", "primary", "secondary", "unknown", "motorwayLink", "trunkLink", "primaryLink"):
      written[highway][ref] += 1
    dy = np.diff(nodes[:, 0]) * 111320
    dx = np.diff(nodes[:, 1]) * 111320 * math.cos(math.radians(nodes[0, 0]))
    length = np.hypot(dx, dy)
    i = int(np.searchsorted(np.cumsum(length), length.sum() / 2))
    i = min(i, len(length) - 1)
    lat, lon = (float(v) for v in nodes[i:i + 2].mean(axis=0))
    heading = math.degrees(math.atan2(dx[i], dy[i])) % 360
    roads = [r for r in refs(ref, highway) if r in found.roads]
    if 24.95 <= lat <= 25.22 and 121.44 <= lon <= 121.68:
      base = _SECTION.sub("", TAIPEI_ALIASES.get(street(name), street(name)))
      if street(name) in found.streets or base in found.streets:
        taipei_named["inside" if in_taipei(lat, lon) else "outside"][f"{street(name)} {lat:.2f},{lon:.2f}"] += 1
    if ref and highway in ("motorway", "trunk", "primary"):
      (taken if roads else missed)[f"{highway} {ref}"] += 1
    if roads:
      offsets[highway].append(min(found.roads[r].locate(lat, lon)[1] for r in roads))
    for way_heading, own in ((heading, forward or both), (heading + 180., backward or both))[:1 if one_way else 2]:
      osm = round(own / KPH)
      found.reset()
      limit = found.update(100., lat, lon, way_heading % 360., 4., Way(ref, highway, name, own))
      kph = round(limit.limit / KPH)
      kind = "國道" if highway == "motorway" else "快速公路" if highway == "trunk" else "省道" if roads else "street"
      if not roads and not kph:
        continue
      if limit.source in ("camera", "taipei") and not roads:
        camera_ways += 1
      result = "no government" if not kph else "no OSM" if not osm else "same" if osm == kph else "OSM higher" if osm > kph else "OSM lower"
      compared[kind][result] += 1
      km[kind, result] += length.sum() / 1000
      if kph and osm and osm != kph:
        differ[kind][osm, kph] += 1
        if len(examples) < 90 and abs(osm - kph) >= 30:
          examples.append((number, name, ref, highway, osm, kph, limit.source, round(lat, 5), round(lon, 5)))
  for highway, counter in written.items():
    print("==", highway, len(counter), "numbers:", counter.most_common(45))
  print("== of the data:", sum(taken.values()), "ways; not:", sum(missed.values()), missed.most_common(60))
  print("== roads of the data no way has:", sorted(set(found.roads) - {r for key in taken for r in refs(*reversed(key.split(" ", 1)))}))
  for highway, values in offsets.items():
    q = np.quantile(values, [.5, .9, .99, .999, 1])
    print("== m from the line,", highway, len(values), q.round(0).tolist(), "over 300 m:", int((np.array(values) > 300).sum()))
  for kind, counter in compared.items():
    print("==", kind, "ways", dict(counter), "km", {r: round(v) for (k, r), v in km.items() if k == kind})
    print("   (OSM, government):", differ[kind].most_common(20))
  print("== streets with a camera's or Taipei's limit:", camera_ways)
  for where, counter in taipei_named.items():
    print("== Taipei's streets", where, len(counter), dict(counter.most_common(70)))
  print("== 30 km/h and more apart:", *examples, sep="\n   ")


if __name__ == "__main__":
  main()
