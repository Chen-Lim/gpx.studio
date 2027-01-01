# Changelog

All notable changes to this repository are recorded here. The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/).

## [Unreleased]

### Added

- `rust-toolchain.toml` pinning Rust 1.89 with `rustfmt` and `clippy`.
- `CONTRIBUTING.md`, `CHANGELOG.md`, and `SECURITY.md`.
- `gpx-cli smooth` writes back the engine's windowed elevation smoothing.
- `gpx-cli insert-anchor` exposes `gpx-engine`'s `insert_anchor` command.
- `gpx-cli export --output-format geojson` writes a GeoJSON FeatureCollection with distance, elevation, RFC3339 time, sensors, and OSM tags. GPX remains the default export format. Pipeline `export` steps accept `"format": "geojson"`.
- `gpx-cli batch --in-dir <dir> --out-dir <dir> -- <command>` repeats one single-file command or pipeline across top-level GPX files, keeps original output names, continues after a file failure, and exits `1` if any file failed.
- `gpx-cli crs --from <crs> --to <crs>` converts WGS84, GCJ-02 and BD-09. GCJ-02 uses a local iterative inverse. BD-09 uses Baidu geoconv; BD-09 to WGS84 then applies the local inverse. Hong Kong, Macau and Taiwan stay unchanged unless `--force-mask`. Pipeline `crs` steps and `batch -- crs` are supported.

### Fixed

- GPX points with missing, non-numeric, or out-of-range `lat`/`lon` are rejected instead of being loaded as `0` or accepted past `[-90, 90]` / `[-180, 180]`.
- Default `crs` exclusions leave Shenzhen Luohu, Huanggang and Zhuhai convertible, keep Hong Kong Lo Wu, Macau and Taiwan as WGS84, and allow a WGS84↔GCJ-02 round trip without mixed coordinates.
- `loop-start` rejects tracks whose first and last points do not share coordinates, instead of silently closing them.
- `crop` without `--track` / `--segment` / `--route` applies `--start`/`--end` to each track and route, and keeps the other tracks.
- `waypoint add`, `edit` and `move` leave elevation unset when `--ele` is omitted, instead of writing `<ele>0</ele>`.
- `stats --points` and `waypoint list` report missing elevation as `null`, and keep a real `0`. `stats --slice` uses the bounding box of the sliced points.
- Default `crs` exclusions no longer skip mainland points at Futian or Gongbei. `--mask-bbox` drops the default Hong Kong / Macau / Taiwan exclusions, and `--force-mask` still honors `--exclude-bbox`.
- Baidu geoconv errors no longer include the AK.
- GeoJSON export writes waypoints without elevation as 2D Points and omits `ele`, and keeps a real `0` elevation.
- GeoJSON `distance_km` is the distance along each Feature, starting at `0`, instead of the whole-file cumulative distance.
- GPX input whose root element is not `gpx` is rejected instead of being loaded as an empty file. `export` and `batch` now fail on such files rather than writing an empty GPX or GeoJSON FeatureCollection.

### Changed

- Workspace MSRV raised from 1.88 to 1.89 so `rusqlite` 0.44 (bundled SQLite 3.54+) can be used.
- `rusqlite` upgraded from 0.32.1 to 0.44.0, which clears `RUSTSEC-2026-0459`.
- Engine comments and `.vscode` settings no longer describe the removed web / wasm / Tauri editor.
- README states that an older default toolchain cannot build edition 2024, and that this workspace currently needs Rust 1.89.

### Fixed

- `gpx-cli batch` refuses `--in-dir` and `--out-dir` that resolve to the same directory, and refuses any output path that would overwrite its source GPX.
- A failed `batch` no longer writes `"ok": true` on stdout; the structured summary is attached to the stderr error envelope.
- `gpx-cli batch` records non-UTF-8 `.gpx` names and broken `.gpx` symlinks as failures instead of skipping them.

### Security

- Removed the `deny.toml` ignore for `RUSTSEC-2026-0459` after the `rusqlite` upgrade.

## [0.1.0] - unreleased

Initial CLI workspace extracted from the former gpx.studio web editor: `gpx-engine` plus `gpx-cli` 0.1.0. No version tag has been published yet.
