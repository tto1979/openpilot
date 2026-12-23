"""tw branch only: Taiwan's roads one over the other (a viaduct and the road under it), in mapd's maps, which have no
bridge nor layer: can the road's class and name tell the higher one? OSM's own tags (Geofabrik's file) say which is right.
Only sums and names are printed"""
import collections
import itertools
import math
import re
import sys
from pathlib import Path

import numpy as np
import osmium

sys.path.insert(0, str(Path(__file__).parents[1] / "tw_check"))
import osm

STEP, NEAR, TURN, CELL = 60., 30., 20., 0.0005
ELEVATED = re.compile(r"高架")
FAST = re.compile(r"快速|高速")


class Tags(osmium.SimpleHandler):
  def __init__(self):
    super().__init__()
    self.ways = {}

  def way(self, w):
    if "highway" in w.tags:
      bridge, tunnel = w.tags.get("bridge", "no") != "no", w.tags.get("tunnel", "no") != "no"
      try:
        layer = int(w.tags.get("layer", ""))
      except ValueError:
        layer = 1 if bridge else -1 if tunnel else 0
      self.ways[w.id] = (layer, bridge, tunnel, w.tags["highway"], w.tags.get("name", ""), w.tags.get("ref", ""))


def rank(name: str, highway: str) -> int:
  """higher: more likely the one above"""
  if ELEVATED.search(name):
    return 3
  if highway.startswith(("motorway", "trunk")) or FAST.search(name):
    return 2
  return 1


def main() -> None:
  tags = Tags()
  tags.apply_file(sys.argv[1])
  roads = [w for w in osm.ways("") if len(w[8]) > 1 and w[3] != "unknown"]
  print("ways", len(roads), "without tags", sum(w[0] not in tags.ways for w in roads))
  segments, cells = [], collections.defaultdict(list)
  for i, w in enumerate(roads):
    nodes = w[8]
    kx = 111320 * math.cos(math.radians(nodes[0, 0]))
    for a, b in itertools.pairwise(nodes):
      dy, dx = (b[0] - a[0]) * 111320, (b[1] - a[1]) * kx
      length = math.hypot(dx, dy)
      if length < 1.:
        continue
      k = len(segments)
      segments.append((i, a[0], a[1], dx, dy, length, math.degrees(math.atan2(dx, dy)) % 360))
      for t in np.arange(0, length + 25., 25.):
        s = min(t / length, 1.)
        cells[int((a[0] + s * (b[0] - a[0])) / CELL), int((a[1] + s * (b[1] - a[1])) / CELL)].append(k)
  shared = [{(round(n[0], 6), round(n[1], 6)) for n in w[8]} for w in roads]

  km = collections.Counter()  # of roads with another over or under them
  pairs, wrong, same = collections.Counter(), collections.Counter(), collections.Counter()
  verdict = collections.Counter()
  apart = collections.defaultdict(list)
  beside = collections.Counter()
  for i, w in enumerate(roads):
    nodes, one_way = w[8], w[4]
    layer = tags.ways.get(w[0], (0,))[0]
    kx = 111320 * math.cos(math.radians(nodes[0, 0]))
    steps = np.hypot(np.diff(nodes[:, 0]) * 111320, np.diff(nodes[:, 1]) * kx)
    along = np.concatenate([[0], np.cumsum(steps)])
    total = along[-1]
    for at in np.arange(STEP / 2, max(total, STEP / 2 + 1), STEP):
      at = min(at, total / 2) if total < STEP else at
      j = min(int(np.searchsorted(along, at, "right")) - 1, len(steps) - 1)
      if steps[j] < 1.:
        continue
      s = (at - along[j]) / steps[j]
      lat, lon = nodes[j] + s * (nodes[j + 1] - nodes[j])
      heading = math.degrees(math.atan2((nodes[j + 1, 1] - nodes[j, 1]) * kx, (nodes[j + 1, 0] - nodes[j, 0]) * 111320)) % 360
      best = {}
      row, col = int(lat / CELL), int(lon / CELL)
      for k in {k for y in (-1, 0, 1) for x in (-1, 0, 1) for k in cells.get((row + y, col + x), ())}:
        o, la, lo, dx, dy, length, other = segments[k]
        if o == i:
          continue
        off = abs((other - heading + 180) % 360 - 180)
        if off > 90 and not (one_way and roads[o][4]):
          off = 180 - off
        if off > TURN:
          continue
        px, py = (lon - lo) * kx, (lat - la) * 111320
        t = min(max((px * dx + py * dy) / length ** 2, 0), 1)
        d = math.hypot(px - t * dx, py - t * dy)
        if d <= NEAR and d < best.get(o, (99,))[0]:
          best[o] = (d,)
      length_km = min(STEP, total) / 1000
      km["all"] += length_km
      others = [(d, o) for o, (d,) in best.items() if not shared[i] & shared[o]]
      levels = [(d, o) for d, o in others if tags.ways.get(roads[o][0], (0,))[0] != layer]
      if others:
        km["another beside or over"] += length_km
      if not levels:
        for _, o in others[:1]:
          ra, rb = rank(w[1], w[3]), rank(roads[o][1], roads[o][3])
          beside["same rank" if ra == rb else "other rank"] += length_km
        continue
      km["another level"] += length_km
      d, o = min(levels)
      other = roads[o]
      above = layer > tags.ways.get(other[0], (0,))[0]
      if not above:
        continue  # once for each pair, from the higher one
      ra, rb = rank(w[1], w[3]), rank(other[1], other[3])
      result = "right" if ra > rb else "same rank" if ra == rb else "wrong"
      verdict[result] += length_km
      key = (w[3], other[3])
      pairs[key + (result,)] += length_km
      apart[result].append(d)
      label = f"{w[1] or '-'}[{w[2]}]{w[3]} over {other[1] or '-'}[{other[2]}]{other[3]}"
      if result == "same rank":
        same[label] += length_km
      elif result == "wrong":
        wrong[label] += length_km
      else:
        pairs[label] += length_km
  print("== km", {k: round(v, 1) for k, v in km.items()})
  print("== the higher one by class and name, km:", {k: round(v, 1) for k, v in verdict.items()})
  print("== no other level, another road beside:", {k: round(v, 1) for k, v in beside.items()})
  for k, v in apart.items():
    print("== m between them,", k, np.quantile(v, [.1, .5, .9]).round(1).tolist())
  print("== by class:", *(f"{k} {v:.1f}" for k, v in sorted(((k, v) for k, v in pairs.items() if isinstance(k, tuple)), key=lambda p: -p[1])[:40]), sep="\n   ")
  for title, counter in (("right", {k: v for k, v in pairs.items() if isinstance(k, str)}), ("same rank", same), ("wrong", wrong)):
    print(f"== {title}:", *(f"{v:.1f} {k}" for k, v in sorted(counter.items(), key=lambda p: -p[1])[:45]), sep="\n   ")
  names = collections.Counter()
  for w in roads:
    if w[3].startswith(("motorway", "trunk")):
      n = w[8]
      names[f"{w[1] or '-'}[{w[2]}]{w[3]}"] += float(np.hypot(np.diff(n[:, 0]) * 111320, np.diff(n[:, 1]) * 101000).sum()) / 1000
  print("== motorways and trunks, km:", *(f"{v:.0f} {k}" for k, v in names.most_common(90)), sep="\n   ")


if __name__ == "__main__":
  main()
