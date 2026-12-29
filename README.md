# mapd build (TOP)

Builds pfeiferj's mapd (MIT, https://github.com/pfeiferj/mapd) at the tag in `MAPD_VERSION` for linux-arm64 (static),
on GitHub Actions (`.github/workflows/mapd_build.yml`), and commits `mapd` and `manifest.json` (version, source commit,
Go version, sha256) back here. TOP copies them into `third_party/mapd_pfeiferj`.

## TOP's patches

`patches/*.patch` are applied to the source before it's built. When `MAPD_VERSION` changes and one no longer applies, the
build stops: make it again on the new source.

- `0001-way-selector.patch`: which road the car is on. mapd took one by its distance alone and the next by its rank (from
  English names and US refs), so an old road's limit stayed after a turn (for 30 m with four lanes), on a ramp and on a
  road alongside. `WaySelector` (`way_select.go`) leaves a road by the heading, at its end, or once the car moved over to
  a road alongside: how far it went sideways by its heading, and where the GPS has it. Without knowing the road the car
  came from (a start, after a tunnel) it gives none, and no limit, while roads with other limits fit too. Only `main.go`
  and `state.go` change besides (3 lines); `GetCurrentWay` stays, for comparison.
  `way_select_test.go` has its tests. `way_select_routes_test.go` drives random routes over real maps (`MAPD_ROUTES`, a
  folder of them) with both, and fails if `WaySelector` has a wrong limit for longer; the build runs it on Taiwan's.
- `0002-road-level.patch`: a viaduct and the road under it, or an expressway and its side road (`way_level.go`). The GPS
  can't tell them apart; mapd says that there are two and which one it took (`MapdOut.roadLevel`), and takes the driver's
  word for it (`MapdIn` `setRoadLevel`, `elevated` or `surface`; `MapdOut.roadLevelChosen`). The choice is kept against the
  GPS wandering, and ends on a ramp, on the other level by itself, or 15 s after there's only one road. The maps have no
  bridges nor layers: the class and the name tell the higher one (right on 1210 km, wrong on 17, not told on 470 of
  Taiwan's 1700 km of such roads, by OSM's layers). `custom.capnp` has the two fields, the enum and the input type more:
  TOP's copies of it have to be this one. In `way_select.go` besides: roads that end at one node don't take turns past it
  until the one that goes on fits. `way_level_test.go`, and `way_level_routes_test.go` as `way_select_routes_test.go`,
  with a driver who sees the button.
- `0003-ways-near.patch`: the same roads found, without going over all of a tile's (`maps/near.go`). mapd looked at each of
  them for every road along the 500 m ahead, and `WaySelector` for the ones near the car, 10 times a second with u-blox:
  17000 in Taipei's tile, 24 to 60 % of a core on a comma 3 along 羅斯福路 (its short ways make many ahead), 10 % in the
  next tile. The ways that end at a node are indexed once per tile, those near the car looked for again every 400 m.
  7849 fixes of two drives: the same road, roads ahead and curvatures at each, 4.4 ms a fix at the worst before, 0.1 now
  (on a PC). `maps/near_test.go` compares both with going over all of them.
