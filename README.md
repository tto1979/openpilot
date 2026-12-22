# mapd build (TOP)

Builds pfeiferj's mapd (MIT, https://github.com/pfeiferj/mapd) at the tag in `MAPD_VERSION` for linux-arm64 (static),
on GitHub Actions (`.github/workflows/mapd_build.yml`), and commits `mapd` and `manifest.json` (version, source commit,
Go version, sha256) back here. TOP copies them into `third_party/mapd_pfeiferj`.
