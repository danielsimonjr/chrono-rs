# Lane fea-ffrf: report

Branch `rust-fea-ffrf`, built on `port-chain` with `rust-fea-elements` merged. Every commit was pushed right after it was made. The C++ reference is the compiled tree of this repository (`/tmp/ref`, generators in `src/tests/rust/fea-ffrf-*.sh`).

## Classes ported, with their fixtures

| Header and items | Fixture (rows × columns) | Largest error, native / Wasm (declared bound) |
|---|---|---|
| ChFfrfTolerances (MeasuredLimit, ScaleOperator) and ChFfrfSurface (SurfaceBuilder: AddSolidFace, AddTriangle, Build) | fea-ffrf-surface 13 × 41–209 | exact triangles; scaled values within 1e-15 (bound 1e-15) / same |
| ChFfrfReduction from matrices (Craig–Bampton, mean axes, inertia invariants M0/C/H, Rayleigh and modal damping, gravity shapes, Recover of nodes and solids) | fea-ffrf-reduction 106 × 4–1600, 5 cases plus the refusals of fea-ffrf-reduction.txt | 1.33e-13 relative (bound 1e-12) / 1.33e-13 |
| ChFfrfNastranLoader (BDF, OP4, F06: Load and LoadModel) | fea-ffrf-nastran 7 × 4–677 with .bdf/.op4/.f06 and 10 refusals | exact (copies of the file numbers) / exact |
| ChFfrfReductionResult::WriteFile / ReadFile (component JSON, RapidJSON layout with Grisu2 digits), BeamRecovery::Recover with RecoveredBeam::Section and SectionRotation, WriteVTK | fea-ffrf-component 8 × 7–56, plus .json/.vtk/.txt; 33 outcomes (28 variants, 5 refusals) | 1.25e-15 relative (bound 1e-13) / 1.25e-15; the JSON and the VTK text byte for byte |
| ChFfrfBody (Initialize, SetState, Evaluate with the state cache, counters and modified-Newton tangent, the Int*/Load*/Inject* state of the C++ as an `Integrable` of the implicit timesteppers) | fea-ffrf-body 78 × 5–580: a tetrahedron body (xyz boundary) and a six-Euler-beam body (xyzrot boundary), Evaluate(true) after Initialize, 20 EULER_IMPLICIT_LINEARIZED steps of 1 ms each, each restarted from the compiled state of the row before; 19 compiled refusals | evaluation 1.8e-13 (bound 1e-12); steps 4.55e-12 (bound 1e-11) / 4.55e-12 |
| ChFfrfHistoryWriter (returns the CSV text: no file system in WebAssembly) | fea-ffrf-body-history.txt (steps 0, 10, 20 of the beam body) | text byte for byte / same |

Notes on the bounds:

- The body step bound of 1e-11 comes from the dense saddle-point solve of the body replacing the compiled ChSolverSparseLU. The measured value is 4.55e-12.
- In the body, q (a difference of boundary positions) is compared against the scale of the boundary positions. The reactions are compared against the largest generalized force: the reactions of the xyz model are about 1.5e-7, which is roundoff of the C++ mean-axis solve. Both choices are explained in the doc comment of `rust/tests/fea_ffrf_body.rs`.
- Both compiled body models (about 300 KB of real numbers) are read and written again byte for byte. This checks the Grisu2 port in `rust/src/ffrf/dtoa.rs` on real data.

Wasm limits, each tested at the largest accepted input and one above, with `memory.buffer.byteLength` read:

- Component document of 4 MiB: 70 MiB of memory.
- Surface of 2^18 nodes, 2^18 faces and an operator of 2^18 rows and entries: 42 MiB.
- Reduction and recovery buffers: under 3·2^20 values.

The state is checked after each rejection.

Mutation checks: one number changed by 1e-9 relative makes the replay fail in every case below. Each fixture was restored and checked with cmp.

- fea-ffrf-reduction.csv and fea-ffrf-nastran.csv, native and Wasm.
- fea-ffrf-component.csv and .vtk, native and Wasm.
- fea-ffrf-body.csv: native, both the step and the stiffness rows; Wasm.
- fea-ffrf-body-history.txt, native and Wasm.
- The beam end loads of `render/plugins.rs`, native.

## C++ defects (file:line, failing input)

- `src/chrono/fea/ChFfrfReduction.cpp:103-106` and `:767` (SimplicialLDLT on Kii, accepted when every pivot of vectorD is positive): with three collinear xyz boundary nodes, Kii keeps a rigid rotation about the line. The outcome then depends on roundoff: the compiled LDLT finds a nonpositive pivot and refuses, while a dense Cholesky finds a tiny positive one. The port uses a pivot test relative to the largest diagonal entry. It refuses the singular case, as the documented behaviour asks, and matches the compiled refusal of the fixture (case collinear_boundary).
- `src/chrono/fea/ChFfrfNastranLoader.cpp:164`: `ChVector3d x(Real(fields[3]), Real(fields[4]), Real(fields[5]))` evaluates its arguments in an unspecified order. GCC goes right to left, so a GRID card with two bad reals names field 5 in the message, not field 3. The port follows the compiled (GCC) order, because the fixture holds that message.
- `src/chrono/fea/ChFfrfReduction.cpp:167` (BeamRecovery::Recover): `theta.norm() > CH_PI - 1e-6` is false for NaN, so a nonfinite elastic rotation passes and NaN loads come out. The port refuses NaN with the chart-cut message.
- `src/chrono/fea/ChFfrfComponentFile.cpp:289`: `Parse<kParseFullPrecisionFlag>` does not validate the encoding, so a component file with invalid UTF-8 inside a string is accepted. The port refuses it as invalid JSON (documented divergence; the reader of a `&[u8]` needs valid text).
- `ChFfrfBody.h:86-90`: the timing fields are wall-clock seconds and are not reproducible. They are not ported (see below).

## What remains, and why

Open rows, counted from the audit TSVs:

| Header | Before | After |
|---|---|---|
| ChFfrfBody.h | 66 | 15 |
| ChFfrfReduction.h | 53 | 6 |
| ChFfrfNastranLoader.h | 10 | 0 |
| ChFfrfSurface.h | 7 | 0 |
| ChFfrfHistoryWriter.h | 4 | 0 |
| ChFfrfTolerances.h | 3 | 0 |
| **Total** | **143** | **21** |

- **ChFfrfReduction::Build and BuildWithRotations on a ChMesh, and gravity_shapes (6 rows):** the reduction from matrices is complete. The mesh paths need a mesh input that carries element K and M (tetrahedra and Euler beams) from `rust/src/fea` (lane fea-step3) into `build_from_matrices`. The fixtures build their models with the compiled Build, so these paths are exercised in C++ but not ported. This is the next step.
- **ChFfrfBody: AddContactNodeCloud, GetTotalAABB, Add/Remove/SyncCollisionModels (5 rows):** these need the FEA contact surfaces of the collision port.
- **ChFfrfBody: SupportsCheckpoint, Save/LoadInternalState (3 rows):** waiting for the checkpoint port.
- **ChFfrfBody: the timing fields lookup, mapping, invariants, projection and tangent (5 rows):** wall-clock timing. The counters are ported.
- **ChFfrfBody: IntLoadResidual_F_applied (1 row):** the body takes no applied loads yet.
- **ChFfrfBody: IntStateGetIncrement (1 row):** no Rust timestepper asks for it.
- **The body is standalone.** `ffrf::body::Body` is an `Integrable` of its own, with the dense saddle-point solve of its 6 mean-axis rows. It cannot yet be coupled to joints, loads or other items of a `physics::System`.
- **Untested refusal messages:**
  - the chart-cut message of `Initialize` (a rotation of a boundary node reaching π) and the one of `Evaluate`: the compiled mean-axis check comes first for every input tried;
  - the size and nonfinite refusals of the model in the Wasm replay: the component reader refuses them first, with its own compiled messages. Native replays cover all nine.

## Reused, removed, added

- **Reused:**
  - `crate::timestepper` (Integrable, Timestepper with the recovery-speed clamp) for the body steps;
  - `crate::cms::matrix` (dense LU and Cholesky). The one change there is `mod matrix` → `pub(crate) mod matrix` in `rust/src/cms.rs`, a file of the modal-rest lane; this is its only edit;
  - `crate::cxx_text::general` for %.17g;
  - `ffrf::rotation` and the existing `ffrf::Model::evaluate` (now with the B map and z) for the body.
  - The reduction is the only one: `rust/src/ffrf/reduction.rs`.
- **Removed:** the separate beam end-load formula in `rust/src/render/plugins.rs` (`BeamData::end_loads`, no lane). It now calls `ffrf::reduction::BeamRecovery::recover`. The test `vsg_plugins` (native and Wasm) still passes and fails under mutation.
- **Added:**
  - `rust/src/ffrf/{surface,tolerances,reduction,nastran,component,dtoa,body}.rs`;
  - `rust/src/wasm/ffrf/{reduction,body}.rs` and the surface and tolerance exports in `rust/src/wasm/ffrf.rs`;
  - in `rust/web/chrono.mjs`: `createFfrfReduction`, `readFfrfComponent`, `loadFfrfNastran`, `createFfrfBody` and the surface and tolerance functions;
  - six generators, the fixtures, the tests, the audits, PARITY rows, README sections and regen-map lines.
- **Commits:** the reduction and the Nastran loader went in one commit (39483fd9), against "one commit per header group", because the loader's test builds its reduction.

## Last pushed commit

`c547dba4` ("Correct the Grisu2 example in the dtoa test comment") on `rust-fea-ffrf`, after the merge of the newest `port-chain` (`bb05a16e`).

## Gates

Run on the merged tree (`bb05a16e` plus the comment fix `c547dba4`):

- `cargo clippy --locked --all-targets -- -D warnings`, `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings`, `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps`, rustfmt of the changed files, and `node rust/check-parity.mjs`: pass.
- `cargo build --locked --release --target wasm32-unknown-unknown`, then the eight mjs replays this lane touches (fea_ffrf_body, _component, _reduction, _nastran, _surface, _rotation, modal_ffrf, vsg_plugins): pass.
- `node rust/web/test.mjs`: pass. `node rust/tests/boundary_fuzz.mjs`: 0 defects. `bash rust/check-portable.sh`: pass.
- Every command of "Prepare standalone package" in `.github/workflows/rust.yml`, run in an exported copy of the tree in a scratch folder (the step writes beside `dist/`), after the "Verify native and WebAssembly checkpoint exchange" step whose `target/wasm.bin` it compares: pass.
- **Full `cargo test --locked --no-fail-fast`: 2 of 1032 test targets fail, neither in this lane.** This branch changes no driveline, shaft, physics or vehicle code.
  - `driveline_locks` (locks_and_torques_match_cpp, `rust/tests/driveline_locks.rs:167`): "variant 0, step 0: speed 6.160849608249919e-11", above its bound.
  - `wheeled_relocate` (relocation_matches_the_compiled_vehicle, `rust/tests/wheeled_relocate.rs:161`): "column 15 at 340: -0.18616312918920894 vs -0.19986711878129698".
  - The two tests the lead notes name as known, `wheeled_sync` and `vehicle_cosim_wheeled`, pass on this tree (9/9 and 6/6).
- Not run: the other jobs of the workflow (the .NET tables, the runtime package with `check-wasm.sh`, the YAML replays).

## Defects for other lanes

- `rust/src/torque_functors.rs:260` (`rapidjson_double`): the doc says "Grisu shortest digits", but the function prints Rust's shortest round-trip digits. RapidJSON's Grisu2 does not always give those digits: the double that Rust prints as −0.34830635403496996 comes out of RapidJSON as −0.34830635403496998 (in the compiled `rust/tests/fea-ffrf-component.json`). A JSON text written by the C++ therefore differs from `rapidjson_double` in such numbers. `rust/src/ffrf/dtoa.rs` (`rapidjson_dtoa`) is a port of `rapidjson/internal/dtoa.h` that the owning lane can reuse.
- `rust/tests/driveline_locks.rs:167` and `rust/tests/wheeled_relocate.rs:161` fail at the merged head of `port-chain` (see Gates). The recent port-chain commits touching them are lane motors-fix2 (driveline IDs of a restored system) and the vehicle relocation and powertrain commits.
- The known failures of the lead notes, `wheeled_sync` (motors-fix) and `vehicle_cosim_wheeled` (review-models-cars1), pass on this tree.
