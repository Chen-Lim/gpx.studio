# `gpx-cli`

[![CI](https://github.com/Chen-Lim/gpx.studio/actions/workflows/ci.yml/badge.svg)](https://github.com/Chen-Lim/gpx.studio/actions/workflows/ci.yml)
[![Release](https://github.com/Chen-Lim/gpx.studio/actions/workflows/release.yml/badge.svg)](https://github.com/Chen-Lim/gpx.studio/actions/workflows/release.yml)
[![License: MITNC-1.0](https://img.shields.io/badge/License-MITNC--1.0-red.svg)](LICENSE)

A pure-Rust, single-binary GIS command-line tool wrapping [`gpx-engine`](gpx-rs/) — designed for both **AI Agents** (structured JSON output, semantic exit codes, stateless in-memory pipelines) and humans.

## Features

- **Full `gpx-engine` GPX 1.1 toolkit**: inspect, compute elevation/slope/sensor/OSM statistics, simplify (`reduce`), clip (`clean`), crop, split, merge, extract, reverse, round-trip, loop-start, convert tracks/routes, shift/synthesize timestamps, manage waypoints, edit metadata/styles, smooth elevation, insert routing anchors, selectively strip extensions, and export GeoJSON with track properties.
- **Dual-mode Routing (`route`)**:
  - **Offline**: Pure-Rust A* router on compact binary `RoadGraph` packs (`roads.bin`) with 8 activity profiles (`foot`, `bike`, `racing-bike`, `gravel-bike`, `mountain-bike`, `motorcycle`, `water`, `railway`).
  - **Online**: GraphHopper (`foot`, `bike`, `racing-bike`, `gravel-bike`, `mountain-bike`, `motorcycle`) and BRouter (`water`, `railway`), matching `gpx.studio` defaults.
  - **Straight-line (`--no-routing`)**: 50 m interpolation with optional DEM elevation draping.
- **HMM Viterbi Map Matching (`match`)**:
  - Newson & Krumm (2009) log-space Viterbi matcher snapping noisy GPS watch tracks onto OSM trails/roads.
  - **Full sensor preservation**: projects timestamps (`<time>`), heart rate (`<gpxtpx:hr>`), cadence (`<gpxtpx:cad>`), temperature (`<gpxtpx:atemp>`), and power (`<gpxpx:PowerInWatts>`) onto the matched geometry alongside OSM `highway`, `surface`, `sac_scale`, and `mtb_scale` tags.
  - Configurable gap handling (`--gap-strategy keep|route|strict`) and rich diagnostics (`matched_ratio`, `mean_error_m`, `max_error_m`, `unmatched_segments`).
- **Terrarium DEM Elevation Engine (`elevation`)**:
  - Bilinear interpolation on WebP/PNG Terrarium tiles from local SQLite region packs (`dem.sqlite`) or on-demand HTTPS (strictly in-memory; never writes ad-hoc tiles to disk).
- **Offline Region Packs (`region`)**:
  - Manage named offline packs (`manifest.json`, `dem.sqlite`, `roads.bin`) via Overpass/DEM tile download or local `.osm.pbf` import, with manual ETag/Last-Modified updates.
- **Stateless In-Memory Pipelines (`pipeline`)**:
  - Chain `match`, `calibrate_elevation`, `simplify`, `smooth`, `clip`, `insert_anchor`, `time`, `metadata`, `waypoint_add`, `crs`, `export`, etc. in one pass without intermediate files.
- **Directory Batch Processing (`batch`)**:
  - Repeat one single-file command or one pipeline spec across every top-level GPX in `--in-dir`, writing original file names into `--out-dir`.
- **Coordinate conversion (`crs`)**:
  - Explicit `--from` / `--to` among `wgs84`, `gcj02` and `bd09`. Load and export never convert automatically.
  - WGS84 ↔ GCJ-02 uses the community formula locally; GCJ-02 → WGS84 uses an iterative inverse.
  - BD-09 goes through Baidu geoconv. Baidu cannot convert to GPS, so BD-09 → WGS84 is Baidu to GCJ-02, then the local iterative inverse.
  - Default mask converts mainland China only. Hong Kong, Macau and Taiwan stay unchanged unless `--force-mask`. `--mask-bbox` replaces the default rectangle and drops those default exclusions; add `--exclude-bbox` to keep a Hong Kong or Macau strip unchanged.

## Install & Build

### Prebuilt Binaries

Prebuilt standalone binaries are published on [GitHub Releases](https://github.com/Chen-Lim/gpx.studio/releases) for every `vX.Y.Z` tag across 5 targets (including 100% static `musl` Linux builds with bundled SQLite and pure-Rust TLS):

| Platform | Target Triple | Archive |
| :--- | :--- | :--- |
| Linux (x86_64, static `musl`) | `x86_64-unknown-linux-musl` | `gpx-cli-<tag>-x86_64-unknown-linux-musl.tar.gz` |
| Linux (ARM64, static `musl`) | `aarch64-unknown-linux-musl` | `gpx-cli-<tag>-aarch64-unknown-linux-musl.tar.gz` |
| macOS (Apple Silicon) | `aarch64-apple-darwin` | `gpx-cli-<tag>-aarch64-apple-darwin.tar.gz` |
| macOS (Intel x86_64) | `x86_64-apple-darwin` | `gpx-cli-<tag>-x86_64-apple-darwin.tar.gz` |
| Windows (x86_64 MSVC) | `x86_64-pc-windows-msvc` | `gpx-cli-<tag>-x86_64-pc-windows-msvc.zip` |

#### Download & Verify (`SHA256SUMS` + Build Provenance)

**Linux / macOS:**

```bash
TAG="v0.1.0"
TARGET="x86_64-unknown-linux-musl" # or aarch64-unknown-linux-musl, aarch64-apple-darwin, x86_64-apple-darwin
ARCHIVE="gpx-cli-${TAG}-${TARGET}.tar.gz"
BASE_URL="https://github.com/Chen-Lim/gpx.studio/releases/download/${TAG}"

# 1. Download archive and consolidated checksums
curl -fsSLO "${BASE_URL}/${ARCHIVE}"
curl -fsSLO "${BASE_URL}/SHA256SUMS"

# 2. Verify SHA-256 checksum (Linux `sha256sum` or macOS `shasum`)
if command -v sha256sum >/dev/null 2>&1; then
  grep "  ${ARCHIVE}\$" SHA256SUMS | sha256sum -c -
else
  grep "  ${ARCHIVE}\$" SHA256SUMS | shasum -a 256 -c -
fi

# (Optional) Verify GitHub SLSA build provenance attestation via GitHub CLI
gh attestation verify "${ARCHIVE}" -R Chen-Lim/gpx.studio

# 3. Extract and install
tar -xzf "${ARCHIVE}" gpx-cli
sudo install -m 0755 gpx-cli /usr/local/bin/gpx-cli
gpx-cli --version
```

**Windows (PowerShell):**

```powershell
$Tag = "v0.1.0"
$Archive = "gpx-cli-$Tag-x86_64-pc-windows-msvc.zip"
$BaseUrl = "https://github.com/Chen-Lim/gpx.studio/releases/download/$Tag"

Invoke-WebRequest -Uri "$BaseUrl/$Archive" -OutFile $Archive
Invoke-WebRequest -Uri "$BaseUrl/SHA256SUMS" -OutFile SHA256SUMS

$Expected = (Select-String -Path SHA256SUMS -Pattern "  $([regex]::Escape($Archive))$").Line.Split(" ")[0]
$Actual = (Get-FileHash -Algorithm SHA256 $Archive).Hash.ToLower()
if ($Actual -ne $Expected) { throw "SHA-256 mismatch: expected $Expected, got $Actual" }

Expand-Archive -Path $Archive -DestinationPath .\gpx-cli-bin -Force
.\gpx-cli-bin\gpx-cli.exe --version
```

### Build from Source

Requires **Rust 1.89+**. The crates use edition 2024, so an older default toolchain (for example Rust 1.83 on some Linux distributions) cannot compile this repository. `rust-toolchain.toml` pins 1.89; with rustup, that file is enough to select a usable toolchain.

The workspace MSRV is 1.89 because `gpx-cli` depends on `rusqlite` 0.44, which declares Rust 1.89.

```bash
# Build release binary
cargo build --release -p gpx-cli

# Binary location
./target/release/gpx-cli --help

# Or install into ~/.cargo/bin
cargo install --path gpx-cli
```

## Quickstart Examples

### Scenario 1: Offline Hiking Route Planning + DEM Elevation Calibration

```bash
# 1. Download an offline region pack (DEM tiles + OSM road/trail graph)
gpx-cli region fetch chamonix --center 45.9237,6.8694 --radius 10km

# 2. Plan a hiking route offline, drape DEM elevations, and export GPX
gpx-cli route \
  --profile foot \
  --offline \
  --via 45.9237,6.8694 \
  --via 45.9360,6.8950 \
  --calibrate-elevation \
  --name "Chamonix Valley Hike" \
  -o hike.gpx

# 3. Inspect structured statistics (JSON when piped or with --json)
gpx-cli --json stats hike.gpx
```

### Scenario 2: Noisy Watch GPX Map Matching + Sensor Preservation + DEM Calibration

```bash
# Snap drifting watch GPS track to OSM trails while preserving HR, cadence, temp, power, and timestamps
gpx-cli --json match raw_watch.gpx \
  --profile foot \
  --radius 50 \
  --gps-accuracy 15 \
  --gap-strategy keep \
  --calibrate-elevation \
  -o cleaned_watch.gpx
```

### Multi-Step In-Memory Pipeline

```bash
cat <<'EOF' | gpx-cli --json pipeline --spec -
{
  "input": "raw_watch.gpx",
  "output": "final.gpx",
  "steps": [
    { "op": "match", "profile": "foot", "mode": "auto", "radius": 50.0 },
    { "op": "calibrate_elevation", "mode": "auto" },
    { "op": "simplify", "tolerance": 5.0 },
    { "op": "metadata", "name": "Cleaned Trail Run" },
    { "op": "export", "time": true, "hr": true, "osm": true }
  ]
}
EOF
```

### GeoJSON Export

```bash
# GPX remains the default export format
gpx-cli export track.gpx -o track.gpx

# Write GeoJSON with distance, elevation, time, sensors, and OSM tags
gpx-cli export track.gpx --output-format geojson -o track.geojson
gpx-cli export track.gpx --output-format geojson --no-hr -o -

# Pipeline export can declare the same format
# { "op": "export", "format": "geojson", "time": true, "hr": true }
```

`--output-format geojson` cannot be combined with `--in-place`. A `.geojson` output path without `--output-format` still writes GPX.

Each track segment, route, and waypoint is its own Feature. Coordinates are `[lon, lat]`, or `[lon, lat, ele]` when that geometry has a real elevation on every point. A waypoint without `<ele>` is written as a 2D Point and has no `ele` property; a real `<ele>0</ele>` stays `0`. `distance_km` is the distance along that Feature and starts at `0` on its first point.

Input must be a GPX document whose root element is `gpx`. HTML, other XML, or a file with no GPX root fails with exit code `2` instead of being treated as an empty track.

### Directory Batch Processing

```bash
gpx-cli batch --in-dir ./week --out-dir ./week-out -- simplify --tolerance 10
gpx-cli batch --in-dir ./week --out-dir ./out -- export --output-format geojson --no-hr
gpx-cli batch --in-dir ./week --out-dir ./out -- pipeline --spec clean.json
gpx-cli batch --in-dir ./week --out-dir ./out -- info
```

`--in-dir` and `--out-dir` are required. Put the inner command after `--`. Batch injects each file path and writes `--out-dir/<original-name>`. GeoJSON runs write `<stem>.geojson`; `info` / `stats` write `<stem>.info.json` / `<stem>.stats.json`.

Only the top level of `--in-dir` is scanned, and only `.gpx` files (extension case-insensitive) are processed. `--in-dir` and `--out-dir` must resolve to different directories; batch also refuses any output path that is the corresponding source file, and exits `2` in those cases. Inner commands must not pass an input path, `-o`/`--output`, `--in-place`, or pipeline `-i`. `merge`, `split`, `extract`, `route`, `region`, `config`, `elevation sample`, and nested `batch` are rejected. A file failure is recorded and the rest of the directory still runs; any failure makes the process exit `1` and writes the error envelope, including the run summary, to stderr. Non-UTF-8 `.gpx` names and broken `.gpx` symlinks are recorded as failures. An empty GPX directory exits `2`.

## Command Reference

| Command | Aliases | Description |
| :--- | :--- | :--- |
| `route` | | Plan point-to-point / multi-waypoint routes (`--profile`, `--via`, `--via-file`, `--snap-radius`, `--no-routing`, `--back-to-start`, `--round-trip`, `--calibrate-elevation`) |
| `match` | | HMM Viterbi map matching with sensor projection and optional DEM calibration |
| `elevation calibrate` | `drape` | Drape DEM elevations onto a GPX file |
| `elevation sample` | | Sample DEM elevation (meters) at one or more `--at lat,lon` points |
| `region fetch\|import\|update\|list\|info\|verify\|remove` | | Manage named offline region packs (`dem.sqlite` + `roads.bin`) |
| `info` | | Inspect file structure, track/route/segment/waypoint counts, bbox, and extensions |
| `stats` | | Full statistics (`--slice`, `--points`, `--slope-segments`, sensors, OSM categories) |
| `simplify` | `reduce` | Douglas-Peucker simplification (`--tolerance <m>` or `--max-points <n>`) |
| `clip` | `clean` | Remove trackpoints/waypoints inside (or `--invert` / `--outside`) `--bbox` |
| `crop` | | Keep trackpoints in inclusive index range `--start .. --end`. Without `--track`, the range is applied to each track and route |
| `split` | | Split at index `--at` (`--level file\|route\|track\|segment`) |
| `merge` | | Merge multiple GPX files or tracks/segments (`--kind traces\|tracks`, `--remove-gaps`) |
| `extract` | | Extract tracks/segments into separate GPX files |
| `reverse` | | Reverse track/segment direction |
| `round-trip` | | Append reversed copy to form an out-and-back track |
| `loop-start` | | Rotate closed loop start to `--index` |
| `convert` | | Convert tracks/segments to routes or routes to tracks |
| `time` | | Shift/scale timestamps or generate `--artificial` timestamps |
| `waypoint list\|add\|edit\|move\|remove` | | Waypoint CRUD (0-based index or UUID) |
| `metadata` | | Set track/file `--name` and `--desc` |
| `style` | | Set display `--color`, `--opacity`, `--width` |
| `smooth` | | Write back window-smoothed elevations (`--window` meters, default 100) |
| `insert-anchor` | | Insert or mark a routing anchor at `--at lat,lon` |
| `export` | | Export GPX (default) or GeoJSON (`--output-format geojson`) with selective stripping (`--no-time`, `--no-hr`, `--no-cad`, `--no-atemp`, `--no-power`, `--no-osm`) |
| `crs` | | Convert coordinates with `--from` / `--to` (`wgs84`, `gcj02`, `bd09`). Does not run on load or export. |
| `pipeline` | | Run a JSON multi-step pipeline in memory |
| `batch` | | Repeat one single-file command or pipeline across top-level GPX files in `--in-dir` |
| `config show\|init\|path` | | Show, initialize, or locate configuration and data directories |

## Offline Region Packs & Data Modes

Each named region lives under `<data_dir>/regions/<name>/`:

- `manifest.json` — region bounding box, layer flags, tile/node/edge counts, timestamps.
- `dem.sqlite` — SQLite Terrarium tile store with HTTP `ETag` / `Last-Modified` validators.
- `roads.bin` — compact `postcard`-serialized OSM `RoadGraph`.

Data modes (`--mode auto|offline|online`, or shorthand `--offline` / `--online`):

- **`auto` (default)**: Uses matching local region packs first; falls back to in-memory HTTPS (never writes on-demand network tiles or Overpass graphs to disk).
- **`offline`**: Strictly local only — never hits the network and exits with code `4` if no covering region pack is installed.
- **`online`**: Bypasses local regions and queries remote endpoints in memory.

> **Note on region updates**: `gpx-cli region update` is strictly manual (no background daemon or built-in scheduler). If you want periodic refreshes, invoke `gpx-cli region update --all` from an external hook such as `cron`, `systemd` timers, or an agent workflow.

## Configuration & Environment Variables

Default XDG locations:
- Config file: `~/.config/gpx-cli/config.toml` (override via `--config` or `GPX_CLI_CONFIG`)
- Data directory: `~/.local/share/gpx-cli` (override via `--data-dir` or `GPX_CLI_DATA_DIR`)

Generate a default config with `gpx-cli config init`. Supported environment overrides:

| Variable | Default |
| :--- | :--- |
| `GPX_CLI_CONFIG` | `~/.config/gpx-cli/config.toml` |
| `GPX_CLI_DATA_DIR` | `~/.local/share/gpx-cli` |
| `GPX_CLI_DEM_URL` | `https://tiles.gpx.studio/mapterhorn/{z}/{x}/{y}.webp` |
| `GPX_CLI_GRAPHHOPPER_URL` | `https://graphhopper.gpx.studio/route` |
| `GPX_CLI_BROUTER_URL` | `https://brouter.de/brouter` |
| `GPX_CLI_OVERPASS_URL` | `https://overpass.gpx.studio/api/interpreter` |
| `GPX_CLI_REMOTE_MATCH_URL` | *(unset — uses Overpass corridor + built-in Rust HMM)* |
| `GPX_CLI_BAIDU_AK` | *(unset — required for `crs` when `--from` or `--to` is `bd09`)* |
| `GPX_CLI_BAIDU_GEOCONV_URL` | `https://api.map.baidu.com/geoconv/v2/` |

## Coordinate Conventions (WGS-84)

- **Points (`--via`, `--at`, `--center`)**: `"lat,lon"` (e.g. `46.5197,6.6323`). JSON objects always use named `{ "lat": ..., "lon": ... }`.
- **Bounding boxes (`--bbox`)**: GIS/GDAL order `"west,south,east,north"` (e.g. `6.50,46.45,6.75,46.60`).
- **Working CRS**: OSM matching, DEM elevation, routing and `clip --bbox` assume WGS84. GPX files do not record a CRS. Convert mainland GCJ-02 or BD-09 files with `crs` before `match`.
- **GCJ-02**: Local conversion uses the widely implemented community formula, not a published official algorithm. The inverse is iterative. Results are consistent with that formula, not a surveyed ground truth.
- **Hong Kong, Macau, Taiwan**: treated as WGS84 by default. The Hong Kong exclusion covers the SAR including Lo Wu, and leaves Shenzhen Luohu, Huanggang and Futian on the mainland side. The Macau exclusion stays south of Gongbei. Default rectangles also leave room for the GCJ-02 southward shift so a WGS84↔GCJ-02 round trip does not skip those mainland points. Sha Tau Kok, Kinmen and Matsu sit on fuzzy borders; use `--mask-bbox` and `--exclude-bbox`. `--mask-bbox` drops the default HMT exclusions. `--force-mask` ignores the default mainland rectangle and default HMT exclusions, but still honors `--mask-bbox` and `--exclude-bbox`. The GCJ-02 formula remains the identity outside the community China rectangle.
- **BD-09**: requires a Baidu AK (`baidu_ak` or `GPX_CLI_BAIDU_AK`). `--offline` refuses BD-09. Baidu's service does not convert to GPS. Each request sends at most 100 points, so a long track or `batch -- crs --from bd09` multiplies request count. Selected coordinates are sent to Baidu.
- **Legal**: surveying law and GB 20263 constrain surveying work and public map publication. `crs` only rewrites local file numbers, and BD-09 conversion calls Baidu. Follow the laws and Baidu terms that apply to your use.

```bash
# Mainland GCJ-02 track → WGS84, then match
gpx-cli crs track.gpx --from gcj02 --to wgs84 -o track-wgs84.gpx
gpx-cli match track-wgs84.gpx -o matched.gpx
```

## Output Format & Semantic Exit Codes

- `--format auto|json|text` (global; default `auto` emits JSON when stdout is not a TTY and human text on a TTY; `--json` is shorthand for `--format json`).
- When a mutating command writes GPX to stdout (`-o -` or omitted `-o`), stdout contains **pure GPX XML** so commands can be piped cleanly. `export --output-format geojson` writes **pure GeoJSON** to stdout the same way.
- JSON envelopes:
  - Success (stdout): `{ "ok": true, "data": { ... } }`
  - Error (stderr): `{ "ok": false, "error": { "code": "...", "message": "...", "exit_code": N } }`. A failed `batch` also includes the run summary in `data`.

| Exit Code | Meaning |
| :---: | :--- |
| `0` | Success |
| `1` | General / internal error |
| `2` | Invalid input or CLI usage error |
| `3` | File / I/O error |
| `4` | Offline data missing (`--offline` with no covering region pack) |
| `5` | Network / upstream API error |
| `6` | Routing or map-matching failure |

## Acknowledgements

This repository is maintained as an independent project decoupled from upstream. Its [`gpx-engine`](gpx-rs/) core originates from [`gpxstudio/gpx.studio`](https://github.com/gpxstudio/gpx.studio) under the MIT License.

## License

This repository is licensed under MIT-NC (`MIT + NO CLAUDE License`, `MITNC-1.0`) — see [LICENSE](LICENSE).

[`gpx-engine`](gpx-rs/) originates from [`gpxstudio/gpx.studio`](https://github.com/gpxstudio/gpx.studio), which was published under the MIT License. The upstream MIT grant still covers that original engine code: redistributors must keep the MIT copyright and permission notice for those portions. MITNC-1.0 is the license of this repository as a maintained whole, including later CLI work. It adds a No Claude exclusion on top of MIT-style permissions. MITNC-1.0 does not erase the upstream MIT notice, and the upstream MIT license does not cancel the MITNC-1.0 terms that apply to this repository.

See also [CONTRIBUTING.md](CONTRIBUTING.md) and [SECURITY.md](SECURITY.md).
