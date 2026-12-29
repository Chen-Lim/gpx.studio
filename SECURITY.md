# Security

## Supported versions

The current `main` branch is the supported line. There is no published version tag yet.

## Reporting a vulnerability

Report security issues privately to the repository maintainers. Do not open a public issue, pull request, or discussion for an unfixed vulnerability.

Include:

- the affected crate or command
- the impact
- steps to reproduce
- any suggested fix

## Dependency policy

Supply-chain checks run with [`cargo-deny`](deny.toml):

- advisories from the RustSec database
- a ban on OpenSSL (`gpx-cli` uses rustls)
- crates.io as the only allowed registry

`chrono` remains on an unmaintained notice (`RUSTSEC-2026-0543`) because the engine public API uses `chrono` timestamps and there is no drop-in replacement.

`gpx-cli` opens local `dem.sqlite` region packs through `rusqlite` with the `bundled` feature. Keep `rusqlite` on a release whose bundled SQLite includes the fix for `RUSTSEC-2026-0459` (CVE-2026-119375).

## Network use

By default the CLI may contact third-party services for DEM tiles, routing, and Overpass data. `--offline` / `--mode offline` keeps processing on local region packs and never hits the network.

## License and redistribution

This repository is licensed under MITNC-1.0. `gpx-engine` includes code that originated under the upstream MIT License. See [README.md](README.md) and [CONTRIBUTING.md](CONTRIBUTING.md).
