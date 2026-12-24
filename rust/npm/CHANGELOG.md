# Changelog of @danielsimonjr/chronojs

The version is the version of the Rust crate in `rust/Cargo.toml`. `sh rust/package.sh --runtime` copies it into
`package.json`, and a test fails when the two differ.

## Version policy

- Releases stay at `0.x` while the audits of `rust/audits` list open entries (see `rust/PARITY.md`).
- In `0.x`, a minor version (`0.2.0`) can remove or change a public export. A patch version (`0.1.1`) only adds
  exports and fixes defects.
- `1.0.0` comes when no audit entry is open. From then on the package follows semantic versioning.
- Public exports are the exports of the entry points in the `exports` map of `package.json`. The exports of the
  WebAssembly module are internal and can change in any version.

## 0.1.0 (unreleased)

- First package of the WebAssembly runtime: `chrono_rs.wasm` and its JavaScript modules.
- `load()` finds and compiles `chrono_rs.wasm` in Node.js, in a browser and in a worker.
- Entry points `.`, `./net`, `./render`, `./render-gpu`, `./controls`, `./ray-tracer`, `./sph-gpu`, `./scm-gpu`
  and `./chrono_rs.wasm`, each with TypeScript declarations.
- License expression `Apache-2.0 AND BSD-3-Clause AND MIT AND MPL-2.0 AND Zlib`, with every notice in `LICENSE`.
