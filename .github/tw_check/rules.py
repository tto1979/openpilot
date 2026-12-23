"""tw branch only: low signs between higher ones on 省道, by where they stand (設置位置): the slow lane's, or the road's? By
OSM's limits, where OSM has them (made by others, on their own). Only the kilometres are printed"""
import collections
import math
import sys
from pathlib import Path

import numpy as np

from openpilot.top.mapd.tw_limits import build
from openpilot.top.mapd.tw_limits.limits import KPH, TwLimits, refs

sys.path.insert(0, str(Path(__file__).parent))
import osm

FILES = Path(sys.argv[1])


def main() -> None:
  signs, posts = (FILES / "signs").read_bytes(), (FILES / "posts").read_bytes()
  base = TwLimits()
  base.load({"provincial": build.provincial(signs, posts)})
  sections = collections.defaultdict(list)  # OSM's limits: (road, up): (s, limit, km)
  for _, _, ref, highway, one_way, both, forward, backward, nodes in osm.ways(""):
    names = [r for r in refs(ref, highway) if r in base.roads and not build.is_expressway(r)]
    if len(nodes) < 2 or not names:
      continue
    dy, dx = np.diff(nodes[:, 0]) * 111320, np.diff(nodes[:, 1]) * 111320 * math.cos(math.radians(nodes[0, 0]))
    length = np.hypot(dx, dy)
    i = min(int(np.searchsorted(np.cumsum(length), length.sum() / 2)), len(length) - 1)
    lat, lon = nodes[i:i + 2].mean(axis=0)
    name, (m, offset, line) = min(((r, base.roads[r].locate(lat, lon)) for r in names), key=lambda f: f[1][1])
    along = math.cos(math.atan2(dx[i], dy[i]) - math.radians(line)) > 0
    for up, own in ((along, forward or both), (not along, backward or both))[:1 if one_way else 2]:
      if own and offset <= 300:
        sections[name, up].append((m if up else -m, round(own / KPH), length.sum() / 1000))

  placed = collections.defaultdict(list)
  for row in build.read_csv(signs, ("公路編號",)):
    route, m, limit = build.provincial_route(row["公路編號"]), build.kilometre(row["起點樁號"]), build.limit_in(row["牌面內容"])
    if route is None or m is None or not limit or build.is_expressway(route) or not build.for_a_car(row["備註"]):
      continue
    for up in {"順向": (True,), "逆向": (False,), "雙向": (True, False)}.get(row["牌面方向"], ()):
      placed[route, up].append((m if up else -m, limit, row["設置位置"] == "中央"))

  tables = {n: collections.defaultdict(collections.Counter) for n in ("low", "all")}
  for key, found in placed.items():
    found.sort()
    ways = sorted(sections[key])
    for i, (s, limit, central) in enumerate(found):
      end = found[i + 1][0] if i + 1 < len(found) else s + 5000
      own = [(w, km) for at, w, km in ways if s + 20 <= at < min(end, s + 5000)]
      for w, km in own:
        tables["all"]["central" if central else "side"]["same" if w == limit else "OSM higher" if w > limit else "OSM lower"] += km
      before = next((p for p in reversed(found[:i]) if p[1] >= limit + 20), None)
      after = next((p for p in found[i + 1:] if p[1] >= limit + 20), None)
      lower = [p for p in found if before and after and before[0] < p[0] < after[0] and p[1] < limit]
      if before is None or after is None or limit > 50 or after[0] - before[0] > 6000 or lower:
        continue
      evidence = "sign central" if central else "both central" if before[2] and after[2] else "one central" if before[2] or after[2] else "none central"
      for w, km in own:
        group = f"{limit} between {min(before[1], after[1])}"
        tables["low"][evidence, group]["the sign's" if w == limit else "the road's" if w in (before[1], after[1]) else "another"] += km
  for title, table in tables.items():
    print("==", title)
    for group, counter in sorted(table.items(), key=str):
      print("  ", group, {k: round(v, 1) for k, v in counter.most_common()})


if __name__ == "__main__":
  main()
