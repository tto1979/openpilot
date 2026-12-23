"""tw branch only: which reading of the signs fits OSM's limits best, where OSM has them (made by others, on their own).
Only the counts are printed"""
import collections
import math
import sys
from pathlib import Path

import numpy as np

from openpilot.top.mapd.tw_limits import build
from openpilot.top.mapd.tw_limits.limits import KPH, Road, TwLimits, refs

sys.path.insert(0, str(Path(__file__).parent))
import osm

FILES = Path(sys.argv[1])


def places(signs, up):
  out = []
  for m, limit in sorted(signs, key=lambda s: (s[0] if up else -s[0], s[1])):
    if out and abs(m - out[-1][0]) <= build.SAME_PLACE_M:
      out[-1][1], out[-1][2] = max(out[-1][1], limit), min(out[-1][2], limit)
    else:
      out.append([m, limit, limit])
  return out


def variant(drop: int, run: bool, low: int, high: int, span: float, keep_road: bool):
  """drop: an expressway's sign this much lower is doubted too. run: past the low signs to the next higher one"""
  def one_way(signs, up, expressway):
    found, out, road = places(signs, up), [], 0
    for i, (m, limit, lowest) in enumerate(found):
      if expressway:
        if (limit <= 50 and (road >= 60 or not road)) or (drop and road - limit > drop):
          if road:
            out.append([m, road, limit])
          continue
        out.append([m, limit, 0])
      else:
        after = next((p for p in found[i + 1:] if p[1] > low), None) if run else found[i + 1] if i + 1 < len(found) else None
        if limit <= low and road >= high and after is not None and after[1] >= high and abs(after[0] - m) <= span:
          out.append([m, road, limit] if keep_road else [m, limit, road])
          continue
        out.append([m, limit, lowest if lowest != limit else 0])
      road = limit
    return out
  return one_way


def main() -> None:
  signs, posts = (FILES / "signs").read_bytes(), (FILES / "posts").read_bytes()
  sections = []  # OSM's: its road, m, up, limit, length
  located: dict[str, Road] = {}
  base = TwLimits()
  base.load({"provincial": build.provincial(signs, posts)})
  located = base.roads
  for _, _, ref, highway, one_way, both, forward, backward, nodes in osm.ways(""):
    names = [r for r in refs(ref, highway) if r in located]
    if len(nodes) < 2 or not names:
      continue
    dy, dx = np.diff(nodes[:, 0]) * 111320, np.diff(nodes[:, 1]) * 111320 * math.cos(math.radians(nodes[0, 0]))
    length = np.hypot(dx, dy)
    i = min(int(np.searchsorted(np.cumsum(length), length.sum() / 2)), len(length) - 1)
    lat, lon = nodes[i:i + 2].mean(axis=0)
    name, (m, offset, line) = min(((r, located[r].locate(lat, lon)) for r in names), key=lambda f: f[1][1])
    if offset > 300:
      continue
    along = math.cos(math.atan2(dx[i], dy[i]) - math.radians(line)) > 0
    for up, own in ((along, forward or both), (not along, backward or both))[:1 if one_way else 2]:
      if own:
        sections.append((name, m, up, round(own / KPH), length.sum() / 1000))
  print("sections with OSM's limit", len(sections), "km", round(sum(s[4] for s in sections)))

  build_signs = build.one_way_signs
  options = {"now": build_signs, "drop 20": variant(20, False, 40, 60, 1e9, False)}
  for low, high in ((40, 60), (40, 50), (50, 60), (30, 50)):
    for span in (1e9, 3000., 1000.):
      for keep in (False, True):
        options[f"run <={low} in >={high} span {span:.0f} {'road' if keep else 'sign'}"] = variant(20, True, low, high, span, keep)
  for title, one_way in options.items():
    build.one_way_signs = one_way
    try:
      data = TwLimits()
      data.load({"provincial": build.provincial(signs, posts)})
    finally:
      build.one_way_signs = build_signs
    total, doubt = collections.Counter(), collections.Counter()
    for name, m, up, limit, km in sections:
      segment, _ = data.roads[name].at(m if up else -m, up)
      if segment is None:
        continue
      kind = "E" if build.is_expressway(name) else "N"
      total[kind + ("=" if segment.limit == limit else ">" if segment.limit > limit else "<")] += km
      if segment.other:
        s = m if up else -m
        far = "<500m" if s - segment.start < 500 else ">500m"
        doubt[kind, far, "limit" if segment.limit == limit else "other" if segment.other == limit else "neither"] += km
    print(f"{title:36}", {k: round(v) for k, v in sorted(total.items())}, "doubted", {" ".join(k): round(v, 1) for k, v in sorted(doubt.items())})


if __name__ == "__main__":
  main()
