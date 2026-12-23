"""tw branch only: 國道's table of limits against the speed limit signs of 高公局's own signs file, by the kilometre they stand at"""
import collections
import sys
from pathlib import Path

from openpilot.top.mapd.tw_limits import build
from openpilot.top.mapd.tw_limits.limits import TwLimits

FILES = Path(sys.argv[1])


def main() -> None:
  posts = (FILES / "freeway_posts").read_bytes()
  data = TwLimits()
  data.load({"freeway": build.freeway((FILES / "freeway_limits").read_bytes(), posts)})
  rows = build.read_csv(posts, ("國道編號",))
  print("== roads", collections.Counter(r["國道編號"] for r in rows if r["性質"] == "指45"))
  print("== ways", collections.Counter(r["方向與備註"][:6] for r in rows if r["性質"] == "限5").most_common(30))
  table: dict[str, collections.Counter] = collections.defaultdict(collections.Counter)
  apart: dict[str, list] = collections.defaultdict(list)
  for r in rows:
    route, limit, pos = build.freeway_route(r["國道編號"]), build.limit_in(r["牌面內容"]), build.position(r["坐標Y-WGS84"], r["坐標X-WGS84"])
    way = r["方向與備註"][:1]
    if r["性質"] != "限5" or route not in data.roads or not limit or pos is None or way not in ("南", "北", "東", "西"):
      continue
    up = way in ("南", "東")
    m, offset, _ = data.roads[route].locate(*pos)
    segment, _ = data.roads[route].at(m if up else -m, up)
    ours = segment.limit if segment is not None else 0
    table[route][ours, limit] += 1
    if limit != ours and limit >= 60:
      apart[route].append((round(m / 1000, 1), way, limit, ours, r["方向與備註"][:14], round(offset)))
  for route, counter in table.items():
    line = data.roads[route]
    print("==", route, line.pieces, "(table, sign):", counter.most_common(14))
    print("   ", sorted(apart[route])[:45])


if __name__ == "__main__":
  main()
