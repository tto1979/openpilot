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
