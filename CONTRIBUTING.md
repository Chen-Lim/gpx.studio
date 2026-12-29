# Contributing

This repository is a Cargo workspace with two crates:

- [`gpx-engine`](gpx-rs/) (`gpx-rs/`): GPX 1.1 parse/write, statistics, and editing commands.
- [`gpx-cli`](gpx-cli/): the `gpx-cli` binary and library.

The canonical source of truth is Origin: <https://origin.cursor.com/carlim/gpx.studio>. Open branches and pull requests there.

## Toolchain

The workspace needs **Rust 1.89 or newer**. Edition 2024 is required, so an older default toolchain (for example the Rust 1.83 that some Linux distributions still ship) cannot compile this repository.

`rust-toolchain.toml` pins 1.89 with `rustfmt` and `clippy`. With [rustup](https://rustup.rs/), entering the repository is enough for rustup to select that toolchain.

```bash
rustc --version   # must print 1.89.0 or newer
cargo build --release -p gpx-cli
```

## Checks

Run the same commands as CI before opening a pull request:

```bash
cargo fmt --all -- --check
cargo clippy --workspace --all-targets --all-features --locked -- -D warnings
RUSTDOCFLAGS="-D warnings" cargo doc --workspace --no-deps --document-private-items --locked
cargo test --workspace --all-targets --locked
```

`gpx-cli` end-to-end tests use synthetic region packs and local mock HTTP. Do not add live network tests that run by default.

## License

See [LICENSE](LICENSE) and the license section of [README.md](README.md). In short:

- `gpx-engine` originates from [gpxstudio/gpx.studio](https://github.com/gpxstudio/gpx.studio), which was published under the MIT License.
- This repository as a whole is licensed under **MITNC-1.0** (MIT plus a No Claude exclusion). Redistributions must keep the upstream MIT notice for the engine code that came from upstream, and must also keep the MITNC-1.0 terms that apply to this repository.

Do not submit changes that relicense upstream MIT code as if the original MIT grant had disappeared. Keep both notices.

## Security

Report vulnerabilities as described in [SECURITY.md](SECURITY.md). Do not open a public issue for an unfixed security problem.
