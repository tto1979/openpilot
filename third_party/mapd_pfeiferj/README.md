# mapd by pfeiferj

https://github.com/pfeiferj/mapd (MIT, `LICENSE`)

## TOP: which mapd this is

- `mapd` here is pfeiferj's v2.5.0 (tag `v2.5.0`, commit `427675e50cf69574bd6ed5697a2cc1d03c1496a9`), built from that
  source for linux-arm64 (static, its Makefile's `build`) by TOP's `mapd build` workflow, on the `mapd-build` branch of
  tto1979/openpilot (`.github/workflows/mapd_build.yml` there): pfeiferj publishes no v2 binaries. Before the binary
  is committed there, its `smoke_test.py` runs it on the arm64 runner as TOP does: over msgq at TOP's commit, a map
  download (`nation.TW`), and a road's limit and name from `mapdOut`. That branch's `manifest.json` has the version,
  source commit, Go version and sha256.
- sha256 `d343e906c7c8a36493ded236e21c68dd54ab32c0e12e71f356dc1f89d537ee5a`, pinned in two places: `top/mapd/tests/mapd_hash` (checked by
  `top/mapd/tests/test_mapd_version.py`) and `MAPD_SHA256` in `top/mapd/mapd_installer.py`. The settings page shows
  the mapd version only while the binary has this hash.
- Nothing downloads mapd: it comes with the branch.

## TOP: how TOP talks to it (v2)

v1 used params (`/dev/shm/params`); v2 uses msgq:

- `mapdOut` (20 Hz): speed limits, the next one and how far, road name. `top/mapd/live_map_data/osm_map_data.py`
  publishes them as `liveMapDataTOP`. And `mapCurveSpeed`, the curve speed ahead measured along the road, which M-TSC
  takes (`top/selfdrive/controls/lib/smart_cruise_control/map_controller.py`).
- `mapdExtendedOut` (1 Hz): download progress (and the path ahead with its curve speeds).
- `mapdIn`: downloads, `<menu>.<key>` of its download menu (`download_menu.json` here: `nation.TW`, `us_state.CA`),
  sent by `top/mapd/mapd_manager.py`, which mirrors the progress to the params the settings show.
- mapd reads the GPS (`gpsLocation`/`gpsLocationExternal`), `carState`, `modelV2` and `selfdriveState` itself.
- Its settings (`MapdSettings` in `/data/params/d`, JSON over its `settings/defaults.json`) are written by
  `top/mapd/mapd_manager.py` (`MAPD_SETTINGS`): the curves' lateral acceleration 2.0 m/s² for every personality, as v1.12.0
  had it (v2: 1.9/2.2/2.4). mapd's own controls (its speed limit control, curve speeds, suggested speed) stay off: TOP's
  SLA, V-TSC and M-TSC do that.

The messages are mapd's own: `openpilot/cereal/custom.capnp` has them as in `cereal/custom.capnp` here (mapd's
`cereal/custom/custom.capnp`), at `log.capnp`'s `mapdExtendedOut`/`mapdIn`/`mapdOut` (@143–145, where mapd has them).
The queues are opened at the sizes mapd uses (`openpilot/cereal/services.py`), and manager runs it with
`USE_MSGQ_PREFIX=true` and msgq's reader slots (`top/mapd/__init__.py`, `mapd_command`): two sizes or two headers for
one queue break it. `top/mapd/tests/test_mapd_cereal.py` checks all of it.

## TOP: updating it

1. Change `MAPD_VERSION` on the `mapd-build` branch (and `MSGQ_COMMIT` if TOP's msgq moved); its workflow builds,
   smoke-tests and commits `mapd`.
2. Put that `mapd` here, then run `python top/mapd/update_version.py --new_ver vX.Y.Z`: it writes the version and both
   hashes. Update the version, commit and hash above too.
3. Copy the new release's `cereal/custom/custom.capnp`, `cereal/offline/offline.capnp` and
   `settings/download_menu.json` here (`cereal/`, `download_menu.json`). If `custom.capnp` changed, change
   `openpilot/cereal/custom.capnp` the same way (`test_mapd_cereal.py` fails until then), and check mapd's
   `log.capnp` still has its messages at @143–145 and `settings/const.go`'s queue sizes.

Navigation reads mapd's offline maps itself (`top/selfdrive/navigation/mapd_offline.py`, by the field layout of
`cereal/offline.capnp`, the list's own element size): when updating, check that the fields it reads (`maxSpeed`, the
bounds, `nodes`, `lanes`, `ref`) and the file names (`GenerateBoundsFileName`) didn't move, else update
`mapd_offline.py` and its test.
