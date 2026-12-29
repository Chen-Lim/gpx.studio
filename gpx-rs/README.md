# gpx-rs

The GPX engine (`gpx-engine`): plain Rust, no knowledge of who uses it. Tested natively with `cargo test` (from
here or from the root). The current host in this workspace is [`gpx-cli`](../gpx-cli).

- `src/core`, `src/engine`, `src/storage`: the engine itself. `storage` keeps files and settings between sessions through a host-provided backend; the CLI does not use it on its main path, and the crate tests still cover it.
- `src/api`: the high-level interface to the engine used by workspace crates (such as [`gpx-cli`](../gpx-cli)).
  Each function takes the engine and typed arguments, and gives plain data (`api::dto`, serde types,
  or slices for the numeric buffers). A caller only converts what crosses the boundary: IDs from
  strings or bytes, results to structured types or JSON, slices to buffers or raw bytes.

The engine code originates from [gpxstudio/gpx.studio](https://github.com/gpxstudio/gpx.studio) under the MIT License. This repository is licensed under MITNC-1.0; see the root [README](../README.md) for how the two licenses sit together.
