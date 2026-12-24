# gpx-rs

The GPX engine: plain Rust, no knowledge of who uses it. Tested natively with `cargo test` (from
here or from the root).

- `src/core`, `src/engine`, `src/storage`: the engine itself.
- `src/api`: the high-level interface to the engine used by workspace crates (such as [`gpx-cli`](../gpx-cli)).
  Each function takes the engine and typed arguments, and gives plain data (`api::dto`, serde types,
  or slices for the numeric buffers). A caller only converts what crosses the boundary: IDs from
  strings or bytes, results to structured types or JSON, slices to buffers or raw bytes.
