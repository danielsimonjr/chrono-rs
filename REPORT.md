# Report of the lane npm-package (branch rust-npm-package)

`sh rust/package.sh --runtime` now writes the complete npm package `@danielsimonjr/chronojs`, and the lane added tests
for the packed tarball. Nothing is published. No job publishes, and no job has `id-token: write`. No file of
rust/src or rust/web was changed.

Last pushed commit of the work: 9e13d944 (branch rust-npm-package).

## Items of issue 323

| Item | State |
| --- | --- |
| package.json: type module, exports, files, engines, sideEffects, repository, license, publishConfig.access public | done (`rust/npm/package.template.json`, written by `rust/npm/assemble.mjs`) |
| Entry points `.`, `./net`, `./render`, `./controls`, `./ray-tracer`, `./chrono_rs.wasm` | done, plus `./render-gpu`, `./sph-gpu`, `./scm-gpu`, `./package.json` (see correction) |
| package.sh --runtime writes the package; one version source; test fails when they differ | done (`rust/npm/tests/package.mjs`; seen red without package.json and with version 0.1.1) |
| Loader for Node.js, browser and worker | done: `load()`, `wasmUrl` in `rust/npm/load.mjs`, re-exported by `index.mjs` |
| Decide the public exports | done (rule below) |
| .d.ts for the public exports; test fails for an export without one | done (`rust/npm/types.mjs`, `tests/types.mjs`, `tests/consumer.ts`; seen red with one declaration removed) |
| README for the npm page | done (`rust/npm/README.md`; audit totals filled in when packing) |
| Statement that the package is an independent port | done |
| Keep the license notices | done, and four groups of missing notices added (defects below) |
| SPDX expression; no packed file from an incompatible source | done: `Apache-2.0 AND BSD-3-Clause AND MIT AND MPL-2.0 AND Zlib`; `rust/npm/licenses.tsv`, `tests/licenses.mjs` |
| wasm-opt -O3 and -Oz | measured, not kept (numbers below) |
| Size limit of the tarball in CI | done: `rust/npm/size-limit.json`, limit 7,909,317 bytes = 1.1 x 7,190,288 measured; seen red |
| One module or several | left: needs cargo features that split the crate; one module for 0.x |
| npm pack, install into an empty folder, runtime.mjs and suites against the installed package | done (`rust/npm/tests/tarball.sh`) |
| Node.js versions | done: 20.20.2, 22.24.0 and 24.24.0 locally; CI job `npm-package` runs a 20/22/24 matrix |
| Chromium | done: page and module worker (`rust/npm/tests/browser.cjs`); CI runs it on Node 22 with Chrome |
| Firefox, WebKit, Vite, webpack | left (they need downloads; commands below; not run) |
| WebGPU modules load on demand; package works without a GPU | done: the Chromium test checks that no GPU module is fetched; a Node check expects the WebGPU error and runs the Wasm back-end |
| Release workflow on a v* tag with provenance | left: the brief forbids it; the owner publishes by hand |
| Changelog and version policy (0.x while rows are open) | done (`rust/npm/CHANGELOG.md`; `tests/readme.mjs` fails on 1.x while audit entries are open) |
| Publish 0.1.0 and verify it from the registry | left for the owner (commands below) |

## Files

- New in `rust/npm`: package.template.json, assemble.mjs, index.mjs, load.mjs, load.d.ts, types.mjs,
  overrides.d.ts.txt, licenses.tsv, size-limit.json, README.md and CHANGELOG.md.
- New in `rust/npm/tests`: common.mjs, package.mjs, load.mjs, types.mjs, consumer.ts, licenses.mjs, readme.mjs,
  tarball.sh, use-installed.mjs, installed-hooks.mjs and browser.cjs.
- New notices: `rust/zlib-NOTICES`, `rust/tinyobjloader-LICENSE`, `rust/thirdparty-NOTICES` and
  `rust/Apache-2.0.txt`.
- Changed files:
  - `rust/package.sh`: calls assemble.mjs and appends the new notices before the MPL part, so LICENSE still ends
    with ordered.rs.
  - `rust/tests/runtime.mjs`: the file listing and the notice checks.
  - `rust/LICENSES.md`.
  - `rust/fmi2/package.py`: puts the new notices into the FMU documentation. It is only parsed; no FMU was built.
  - `rust/README.md:54`: it said "twenty files". It now says twenty-two and names the npm folder.
  - `.github/workflows/rust.yml`: the new job `npm-package`.
- Reused:
  - the runtime folder of package.sh;
  - the convention that every create function takes a Module or bytes;
  - the browser test pattern and the independent spring integration of `rust/tests/runtime-browser.cjs`.
- Removed: nothing.

## Decisions

- **Public exports.** Every export of an entry point in the `exports` map is public and has a declaration.
  - Files outside the map are internal. Node.js refuses them with `ERR_PACKAGE_PATH_NOT_EXPORTED` (tested).
  - The exports of the WebAssembly module are internal and can change in any version. A test checks that no entry
    exports an Instance or a Memory.
- **Correction of the brief.** The six subpaths hid functions that rust/README.md tells users to import:
  `createRenderer` (render-gpu.mjs), `gpuSph` and `gpuSphBoundary` (sph-gpu.mjs), and `gpuSoilContact`
  (scm-gpu.mjs). They are public subpaths now. dem-gpu.mjs and matrix-gpu.mjs stay internal, because chrono.mjs
  loads them itself.
- **Entry `.`** is `index.mjs`: `export * from "./chrono.mjs"` plus `load` and `wasmUrl`. chrono.mjs is unchanged.
- **load()** returns a cached `WebAssembly.Module`; every create function takes a Module or bytes.
  - Node.js reads a file: URL with node:fs, because Node 20 cannot fetch file: URLs.
  - A browser or a worker fetches the module. It streams with application/wasm and buffers without it.
  - An explicit URL is not cached, and neither is a failed load.
  - A relative URL resolves against the page in a browser and against the package folder elsewhere.
- **Declarations are generated when packing**, from the exports of the modules.
  - They carry parameter names, optional parameters, option keys, default types and the leading comments as
    JSDoc. Most types are `any`.
  - Hand-written declarations go in `overrides.d.ts.txt`; it now holds `Vec3` and `createSystem`. The generator
    stops on an override without an export.
  - So a new export of another lane is declared in the next package, and that lane's push does not break. The
    test catches any export form that the generator cannot declare.
  - tsc 5.9.3 --strict compiles a consumer with node16 and with bundler resolution. Its `@ts-expect-error` lines
    prove that the hand-written types are used.
- **README totals** come from `node rust/check-parity.mjs` when packing. A committed number would go stale.
- **Version** comes only from `[package] version` of rust/Cargo.toml (0.1.0).

## Measured sizes (Rust 1.100.0, branch head)

| File | Raw | gzip -9 | brotli 11 |
| --- | ---: | ---: | ---: |
| chrono_rs.wasm | 19,349,960 | 6,549,697 | 4,615,561 |
| chrono_rs.wasm after wasm-opt -O3 | 16,326,157 | 6,199,848 | 4,454,294 |
| chrono_rs.wasm after wasm-opt -Oz | 16,237,708 | 6,203,075 | 4,462,066 |
| chrono.mjs | 1,998,550 | 473,150 | 369,060 |
| index.d.ts | 193,062 | 59,335 | 50,487 |
| npm tarball, 36 files | 7,190,288 packed | | 21,984,186 unpacked |

How wasm-opt was measured:
- Binaryen version 134 came from the npm package `binaryen`; nothing was installed on the system.
- Features: bulk-memory, bulk-memory-opt, nontrapping-float-to-int, sign-ext, mutable-globals, reference-types
  and multivalue. Each run took about 6.5 minutes.

Results on the -Oz module:
- Of the 911 suites in rust/tests (914 files without runtime, checkpoint and grains), 908 passed and 3 failed.
  rust/web/test.mjs and boundary_fuzz.mjs passed.
- The 3 failures give the same values on the unoptimized module. They predate the lane (see below).

Decision: the package keeps the unoptimized module.
- The rule "keep only when the whole suite passes" is not met.
- The gain on the shipped gzip tarball is only 5.3 percent.
- -O3 was measured for size only.

## Defects found and fixed (own commits; the failing check came first in rust/tests/runtime.mjs)

- **Bullet, Stan Melax hull and ODE box-box (zlib).** These files adapt that code under zlib, with an Elsevier
  credit that the licence requires to be included:
  `rust/src/geometry/{box_detector,hull,intersection,manifold,primitive_ray,ray,scalar,separated,simplex,wireframe}.rs`
  and `rust/src/geometry/mesh/{epa,epa/raw,rounded}.rs`.
  The runtime LICENSE, the FMU documentation and rust/LICENSES.md lacked the notices. Fixed by
  `rust/zlib-NOTICES` (57892df2).
- **tinyobjloader (MIT).** `rust/src/surface/import.rs:1` adapts it, and its licence says "shall be included in
  all copies". Same gap. Fixed by `rust/tinyobjloader-LICENSE` (b7aa31fc).
- **Bundled libraries that the port follows line by line.** These files carry no notice in their own text:
  - `rust/src/collision/vhacd*` (V-HACD, BSD-3-Clause);
  - `rust/src/collision/hacd*` (HACDv2, MIT; Newton Game Dynamics mesh code, zlib);
  - `rust/src/chrono_serialization/rapidxml.rs` (RapidXml, MIT alternative);
  - `zlib_compress` in `rust/src/sensor/save.rs:77` (stb, MIT alternative);
  - `rust/src/synchrono/fb.rs` (FlatBuffers, Apache-2.0).

  Fixed by `rust/thirdparty-NOTICES` and `rust/Apache-2.0.txt` (6e31eba6). The Apache text comes from the Rust
  toolchain, because the flatbuffers submodule is not checked out. The "Copyright Google Inc." line was not
  checked against the submodule.
- **Not adaptations.** These name a library but take no code from it: `rust/src/mbs_yaml/syntax.rs` (own reader
  with yaml-cpp conversion rules), `rust/src/fea/lu.rs` (port of ChUtilsFEA.h, which is Chrono's BSD code),
  `rust/src/modal_eigen/{lanczos,dense}.rs` (own Lanczos and dense kernels, said to replace Spectra and LAPACK),
  and the Ericson references in `rust/src/collision/prims.rs` and `rust/web/dem-shader.mjs` (algorithm
  citations).
- **README and docs.**
  - `rust/README.md:54` said "Deploy the twenty files". The runtime has twenty-two.
  - A first README edit broke `cargo doc -D warnings`, because rustdoc read `[npm](npm)` as an intra-doc link.
    Fixed in 039097a1.

## Defects for other lanes (they fail at the start commit 0f4e8162, identically with and without wasm-opt; Node 22)

- `rust/tests/terrain_fea.mjs:62` (terrain-rest, listed as "terrain_fea step" of stack-green).
  - Input: the committed table.
  - Result: the check "scene 2 step 2 node 13" fails. The right result is that every node is within the bound
    of the test.
- `rust/tests/vehicle_cosim_granular_omp.mjs:271` (cosim5).
  - Input: the OneStep case.
  - Result: Wasm memory is 57,933,824 bytes before the first step and 59,703,296 bytes after it. The right
    result is no growth after the first step.
- `rust/tests/vehicle_cosim_wheeled.mjs:170` (review-models-cars1 / motors-fix).
  - Input: case 1.
  - Result: the speed error is 0.02858048624959891, above 0.013. The right result is below 0.013.
  - The lead notes quote 2.23e-1 above 2.1e-1 for the native test. This is the Wasm replay, with its own numbers.
- **Consequence for CI.** `npm-package` needs `test`. The step "Build and test the application runtime" in
  `test` runs check-wasm.sh, which stops at the first failing suite and then uploads no artifact. If these three
  fail in CI as they do here, the new job does not run until they are fixed. That job has not run in CI yet.

## Gates

- `node rust/check-parity.mjs`: passed (7034 open, 3602 not applicable, 20229 closed). The lane ports no header,
  so the open rows are the same before and after.
- `bash rust/check-portable.sh`: passed twice, the last time at ae046e54 ("Offline native and Wasm builds passed,
  with no Cargo dependencies or Wasm imports").
- Every command of "Prepare standalone package": passed (rc 0). Output paths were moved to /tmp so that the clone
  stays clean, and the native checkpoint step that it needs ran first.
- `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps`: passed after 039097a1.
- `sh rust/npm/tests/tarball.sh` at 9e13d944: passed on Node 20.20.2, 22.24.0 and 24.24.0.
  `rust/npm/tests/browser.cjs` in Chromium: passed.
  `rust/tests/runtime-browser.cjs` on the new runtime folder: passed.
- Seen red: the version check, a missing declaration, a size limit below the size, a stray file in the folder, a
  file without a license row, and a source tree outside node_modules (the resolve hook).
- Not run:
  - cargo clippy, cargo test and rustfmt (no Rust file changed);
  - Vite, webpack, Firefox and WebKit;
  - an FMU build with the new notices.
- Last-gate merge of origin/port-chain: no new commit. Its head 0f4e8162 is an ancestor of the branch.

## Left, with the commands for a later lane (not run)

- **Firefox and WebKit.** They need the Playwright browser downloads.
  1. Run `npx playwright install firefox webkit`.
  2. Run `sh rust/npm/tests/tarball.sh dist-runtime /tmp/npm`.
  3. Run `BROWSER=firefox node rust/npm/tests/browser.cjs /tmp/npm/app`.
  4. Run `BROWSER=webkit node rust/npm/tests/browser.cjs /tmp/npm/app`.
- **Vite.**
  1. Run `npm create vite@latest /tmp/vite -- --template vanilla`.
  2. In /tmp/vite, run `npm install /tmp/npm/danielsimonjr-chronojs-0.1.0.tgz`.
  3. Write main.js: import `load` and `createSystem` from `@danielsimonjr/chronojs`, step a 2 kg body once by
     0.01 s and log its position.
  4. Set `build.target: "es2022"`, which top-level await needs.
  5. Run `npx vite build`. It must emit `dist/assets/chrono_rs-*.wasm`.
  6. Run `npx vite preview` and check the page as browser.cjs does. Expected position: `[0, -0.000981, 0]`.
- **webpack 5.**
  1. Run `npm install -D webpack webpack-cli` and install the tarball.
  2. Configure `experiments: { topLevelAwait: true }` and `output.publicPath: "auto"`.
  3. Run `npx webpack --mode production`. It must emit the .wasm asset from `new URL(..., import.meta.url)`.
     `/* webpackIgnore: true */` keeps the node:fs import out of the bundle.
- **One module or several.** Split rust/src behind cargo features (core, vehicle, sensors, fluids), build each
  part and measure it.
- **Size limit.** It trips when merged lanes grow the module.
  1. Run `sh rust/package.sh --runtime OUT`.
  2. Run `cd OUT && npm pack --dry-run --json`.
  3. Take its `size`, put it in `measuredBytes` and put ceil(1.1 x size) in `tarballBytes` of
     rust/npm/size-limit.json. Make that its own commit and give the reason.
- **Release workflow** on a `v*` tag with provenance: not written (the brief forbids it).

## Publish 0.1.0 by hand from a clean checkout

Before publishing, change the heading `## 0.1.0 (unreleased)` of rust/npm/CHANGELOG.md to the release date, in a
commit. Then:

```sh
git clone https://github.com/danielsimonjr/chrono-rs.git && cd chrono-rs
git checkout <release commit>             # CI of that commit green, including the npm-package job
rustup show                               # installs Rust 1.100.0 with wasm32-unknown-unknown (rust-toolchain.toml)
sh rust/package.sh --runtime /tmp/chronojs
sh rust/npm/tests/tarball.sh /tmp/chronojs /tmp/chronojs-test
tar -tzf /tmp/chronojs-test/danielsimonjr-chronojs-0.1.0.tgz | wc -l     # 36 files
npm login                                 # the account that owns the scope @danielsimonjr
npm publish /tmp/chronojs-test/danielsimonjr-chronojs-0.1.0.tgz --access public   # the tarball that was tested
# Registry checks
npm view @danielsimonjr/chronojs@0.1.0 version license dist.integrity dist.tarball
node -e 'const c=require("crypto"),f=require("fs");console.log("sha512-"+c.createHash("sha512").update(f.readFileSync(process.argv[1])).digest("base64"))' \
    /tmp/chronojs-test/danielsimonjr-chronojs-0.1.0.tgz                  # must equal dist.integrity
mkdir /tmp/chronojs-check && cd /tmp/chronojs-check
printf '{ "type": "module", "private": true }\n' > package.json
npm install @danielsimonjr/chronojs@0.1.0
node --input-type=module -e 'const { load, createSystem } = await import("@danielsimonjr/chronojs"); const s = await createSystem(await load(), [0, -9.81, 0]); const b = s.addBody({ mass: 2 }); s.step(0.01); console.log(s.state(b).position)'
# prints [ 0, -0.000981, 0 ] (checked against the installed tarball)
# browser check of the registry copy (needs Playwright and Chromium):
node /path/to/chrono-rs/rust/npm/tests/browser.cjs /tmp/chronojs-check
```
