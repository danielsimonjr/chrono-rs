# Review of the lane models-tracked (branch rust-models-tracked)

Base `7d34a1e45dbc97ce2cb364eac6b8c8b0b1512889`. The author's head was `455c3bc32e`. origin/main (`322f2e8c57`) and origin/port-chain (`886b7eb146`) were already in the branch, so no merge was needed. The launch message named no merge-queue line. The author's report (branch `report-rust-models-tracked`) is not on origin: I could not read it.

Reference build: the image's g++ with Eigen 3.4.0 from apt, `-DCH_ENABLE_MODULE_VEHICLE=ON`, target `Chrono_vehicle`, all other options as in the brief. To prove the build I ran the lane's generators and the earlier `models-tracked.sh`. Every table regenerates byte-identical: `tracked-visual.tsv`, `models-tracked-visual.csv`, `models-tracked-wrapper.csv` (the first seven cases), `models-tracked-wrapper-visual.csv`, `tracked.tsv`, `models-tracked.csv`, `models-tracked-shoes.csv` and `models-tracked-bodies.csv`.

## Defects (fixed, one commit each, pushed to rust-models-tracked)

| # | file:line (author's head) | input | wrong result | right result | commit |
|---|---|---|---|---|---|
| 1 | rust/README.md:4625 | reading the TrackedModel section | "`initialize` installs the chassis, both track assemblies, the driveline shafts and the powertrain" | It installs the chassis, the two track assemblies and their sprocket axle shafts. It names the driveline and the powertrain but does not install them. | de34a148ad |
| 2 | rust/audits/M113_SprocketDoublePin.h.tsv rows 83, 108, 120 and rust/audits/Marder_SprocketSinglePin.h.tsv rows 81, 105, 117 (GetMeshFile) | evidence text | "the file loads with the vertex and face counts of the compiled mesh" | data/vehicle does not hold Sprocket2_L/R.obj or Marder/Sprocket_L/R.obj. The MESH shape is the GearMesh that the class builds instead. | 84bd13eb16 |
| 3 | rust/tests/models_tracked_wrapper.rs and src/tests/rust/models-tracked-wrapper.sh | mutants M2, M4, M16 and M18 (see below) | all tests pass with the branch changed | The tests fail. Four new C++ cases (7 to 10) and four system columns (BB solver, iterations, gravity, recovery speed) are added. The seven old cases are byte-identical. | 37b64d1884 |
| 4 | rust/src/vehicle_models/tracked_model.rs:577 | code review | the literal 150 duplicates `VEHICLE_BB_ITERATIONS` of rig_dynamics.rs:19 | one source for the value | 515ed73e40 |
| 5 | rust/audits/M113.h.tsv:31 and Marder.h.tsv:20 `Initialize()`; M113.h.tsv:3 and Marder.h.tsv:3 JS cell | audit row | closed, but Initialize does not install the driveline, the brakes or the powertrain. The JS cell names `trackedModel`, which always builds its own system. | Reopened with the reason and what the row waits for. | b818e7d4fc |
| 6 | .github/workflows/rust.yml:5,7 | a change to data/vehicle/M113/meshes/*.obj or data/vehicle/Marder/*.obj | CI does not run, but the tracked visual tests read these files | both globs added to the `paths` lists (rust/Cargo.toml has no `include` list) | cdc1f733fa |

## Faults that no test caught (one line broken in a scratch copy at /tmp/lane/mut, then restored)

| mutant | change | before | after my commits |
|---|---|---|---|
| M1 | EngineSimple takes the shafts transmission | caught | caught |
| M2 | band shoes no longer ignore SetTrackBushings | NOT caught | caught (case 7) |
| M3 | fixed chassis loses its initial velocity | caught | caught |
| M4 | BB iterations 150 → 100 | NOT caught | caught (system columns) |
| M5 | M113 SIMPLE driveline → BDS | caught | caught |
| M8 | COLLISION shows nothing | caught | caught |
| M9 | idler shapes only for PRIMITIVES | caught | caught |
| M10 | unit-quaternion check of set_init_position removed | caught only by the .mjs (Frame::new normalizes natively) | caught natively too (struct literal) |
| M14 | assembly locations not shifted by the chassis COM | caught | caught |
| M16 | Marder EngineSimpleMap → EngineShafts | NOT caught | caught (case 8) |
| M17 | gyration mode dropped | caught | caught |
| M18 | recovery speed 0.6 → 4.0 | NOT caught | caught (system columns) |
| M19 | mesh name keeps the file extension | caught | caught |
| M20 | chassis accepts every visualization type | caught | caught |
| M21 | 64 ANCF elements refused | caught | caught |
| M22 | suspension bushings refused for the Marder too | not caught: equivalent mutant (the Marder setter returns false, so the flag cannot be set) | — |
| T1 | tracked.tsv M113_RoadWheelLeft mass 35.56 → 35.6 | caught | — |
| T2 | tracked.tsv Marder_SprocketSinglePinLeft separation 0.225 → 0.23 | caught | — |
| T3 | tracked.tsv M113_TrackShoeDoublePin connector mass 2 → 2.5 | caught | — |
| T4 | tracked-visual.tsv M113_IdlerWheelLeft side LEFT → RIGHT | caught | — |
| T5 | tracked-visual.tsv M113_Suspension_Left arm bushing damping 100 → 101 | caught | — |

I ran no mutants of the Wasm layer (`read_tracked`, `tracked_numbers`, `tracked_bodies`, `shape_json`, `part_info`). Only the .mjs tests cover them.

Tolerance: 1e-12 relative, declared before the comparison. The measured largest error is 3.7e-15 in Wasm. The tolerance was not changed after a failure.

## Audit sample (closed rows)

I checked 21 closed rows with a mutant that must make the named test fail. By folder: m113 root 12 (M113.h SetEngineType, SetBrakeType, SetChassisFixed, SetDrivelineType, SetGyrationMode, SetInitPosition, SetTrackBushings, SetIdlerVisualizationType; M113_RoadWheel GetMass; M113_IdlerWheel GetVehicleSide; M113_Suspension getArmBushingData; M113_Vehicle CreateTrack), marder 5 (Marder.h SetEngineType, SetTransmissionType; Marder_SprocketSinglePin GetSeparation, GetMeshFile; Marder_TrackShoeSinglePin GetType by reading), track_shoe 2 (M113_TrackShoeDoublePin connector mass, M113_TrackShoeBandBushing AddVisualizationAssets), sprocket 2 (M113_SprocketSinglePin AddVisualizationAssets, GetMeshFile). The driveline, powertrain and track_assembly folders: 0 rows by mutant. Their rows predate the lane, and I did not sample them. That is short of the 40 rows that were asked for.

Result: 4 patterns failed before my commits (M2 SetTrackBushings on band shoes, M4/M18 the system that Initialize makes, M16 Marder SetEngineType). They are fixed by new tests, so no row needed a reopen for them. I reopened 4 rows for other reasons (defect 5).

The n/a rows: 177 destructors (every row name starts with `~`) and 6 rows `SetCollisionSystemType` ("a handle of a replaced back-end", with the replacement named). All are valid. I reopened none.

Hand check of the tables against the C++ text: M113_RoadWheel.cpp (mass, inertia, radius, width, gap), M113_TrackShoeDoublePin.cpp (shoe mass, inertia, length, width, height, pin centre, connector mass, inertia, radius, length, width), Marder_RoadWheel.cpp (5 values) and Marder_SprocketSinglePin.cpp (gear mass, inertia, separation, backlash). All match tracked.tsv.

## Open audit rows

Base 222 (m113 138, marder 84). Author's head 54 (45 + 9). Now 58 (47 + 11), after the 4 reopens of defect 5.

- m113/M113.h (14): `M113(ChSystem*)` JS (needs an export of initialize_in); SetContactMethod (SMC contact of the track assemblies); SetChassisCollisionType (contact shapes of the chassis tables); SetANCFTrackShoeElementType, NumElements, CurvatureConstraints (ANCF band shoe, track-rest); SetSuspensionBushings (arm bushings in TrackAssembly::install, track-rest); Initialize (installing the driveline, brakes and powertrain, track-rest "tracked vehicle run"); SetChassisVisualizationType (boxes and mesh of M113_Chassis are not in the tables); SetTrackShoeVisualizationType (boxes, cylinders and mesh of the single-pin and double-pin shoe classes are not in the tables); Synchronize ×2, Advance, LogConstraintViolations (stepped ChTrackedVehicle, track-rest).
- m113/M113_Vehicle.h (3): M113_Vehicle_BandANCF ×2 and Create (ANCF band track).
- m113/sprocket/M113_SprocketDoublePin.h (1): AddVisualizationAssets (ChSprocket::CreateVisualizationMesh, ChSprocket.h:106, track-rest).
- m113/track_assembly/M113_TrackAssemblyBandANCF.h (5) and m113/track_shoe/M113_TrackShoeBandANCF.h (24): the ANCF band track (needs the ANCF band shoe of track-rest; the class needs Chrono::FEA for its table).
- marder/Marder.h (10): the same rows as M113.h without the M113-only setters.
- marder/Marder_SprocketSinglePin.h (1): AddVisualizationAssets (CreateVisualizationMesh, plus the texture that the class sets).

## C++ defects (each checked by me in the C++ text)

1. The track assemblies ignore `brake_type`. M113_TrackAssemblySinglePin.cpp:62,71, M113_TrackAssemblyDoublePin.cpp:63,72, M113_TrackAssemblyBandBushing.cpp:67,76 and M113_TrackAssemblyBandANCF.cpp:71,80 always make M113_BrakeSimple. Marder_TrackAssemblySinglePin.cpp:74,86 always makes Marder_BrakeShafts. Failing input: `M113 m; m.SetBrakeType(BrakeType::SHAFTS); m.Initialize();` gives ChTrackBrakeSimple (wrapper case 1: brake columns 0, 0). The default follows SetBrakeType. `compiled_quirks` gives the compiled brake. The test `documented_brakes_follow_set_brake_type` shows both.
2. ChTrackShoeDoublePin.cpp:356 `assert(track->GetBushingData())` is compiled out with NDEBUG. ChJoint.cpp:34 then makes a kinematic link for null bushing data. Failing input: `M113 m; m.SetTrackShoeType(DOUBLE_PIN); m.SetDoublePinTrackShoeType(TWO_CONNECTORS); m.Initialize();` without SetTrackBushings. The assert documents that two connectors need bushings, but a release build makes a kinematic two-connector chain. I did not run this input in C++. The port refuses it (TrackedModelError::Unsupported), which is the documented behaviour. No `compiled_quirks` route builds the compiled chain: see "Not ported".
3. M113_TrackShoeDoublePin.cpp:115 names `M113/meshes/TrackShoeDoublePin.obj`, which data/vehicle does not hold (I checked with ls). The crash with MESH is the author's claim (comment in models-tracked-visual.sh); I did not run it.

## Not ported (one list)

ANCF band track (M113_TrackShoeBandANCF, M113_TrackAssemblyBandANCF, M113_Vehicle_BandANCF, the SetANCF* setters store their values only); SMC contact; chassis contact shapes; installing the suspension arm bushings; installing the driveline, brakes and powertrain in Initialize; Synchronize, Advance and LogConstraintViolations; the chassis shapes; the single-pin and double-pin shoe shapes; the procedural gear mesh of ChSprocket::CreateVisualizationMesh and the sprocket texture of Marder_SprocketSinglePin.cpp:74; the compiled route of two double-pin connectors without bushings (C++ defect 2); the Wasm export of `initialize_in` (a given system); the four system columns are not in the `trackedModel` result, so the .mjs does not compare them.

## Defects for other lanes

- rust/src/driveline/track/double_pin/assembly.rs:132 `joints` (no open branch changes it, but the route needs a compiled_quirks flag through TrackAssembly::install). Input: TwoConnectors with `bushings == false`. Result: None. Compiled C++ (NDEBUG): `[Revolute; 2]` kinematic joints. The default stays as it is; only the quirk route is missing.
- rust/src/vehicle_models/wrapper.rs:468-477 (models-cars1): a third copy of the ChVehicle system setup with the literal 150. Use `VEHICLE_BB_ITERATIONS`.
- Merge note for the lead: the lane moved the option parser of `read_model` (rust/src/wasm/vehicle_models.rs:216) into `read_options`. The branches models-cars1, models-cars2 and models-trucks still change the old body, so expect a conflict. The new parser also refuses more than four numbers in one option, which no wheeled option needs today (`wheelSpeeds` has 4).

## Claims of the author that were wrong

- README: the wrapper installs "the driveline shafts and the powertrain" (defect 1).
- Audits: the six GetMeshFile rows say that the mesh file of the gear-mesh sprockets loads (defect 2).
- Audits: `Initialize()` closed, and the JS cell of the system constructor closed (defect 5).
- Not wrong, but weak: the .mjs case with 40 options `x=1` trips the duplicate-key rule, not the 32-option limit. With 21 keys plus 8 visual keys, the 32-option limit cannot be reached by valid keys.

## Bad input to the new Wasm exports

Checked with /tmp/lane/memprobe.mjs on the release build. `vehicle_model_tracked_visuals` with every subsystem PRIMITIVES on the band-bushing M113 returns 764,852 bytes of JSON. Memory grows from 8.3 to 17.3 MiB over the first 4 calls and then stays at 17.3 MiB for 25 calls. `vehicle_model_tracked` stays at 17.3 MiB. An unknown class and an unknown type in `trackedPartVisuals` throw RangeError. A position list of 2^20 numbers is refused before it is collected (existing .mjs). An init speed of 1e308 with drag is accepted, and the drag force is then not finite (`drag_force` returns None, `dragForce` 0); this is not tested.

## Duplicate work

The system setup of ChVehicle exists three times (rig_dynamics.rs:91-104, tracked_model.rs:575-588, wrapper.rs:468-477). The constant is now shared; the functions are not merged. The lane writes no wheeled wrapper and nothing of wheeled-powertrain. The lane adds no free run: TrackedModel stops at Initialize.

## Gate results

(see the section "Results of the last run" at the end)

## What I did not read or run

- The author's report (branch absent on origin).
- The body of src/tests/rust/models-tracked.sh (about 1000 lines): I compared only its output, byte by byte.
- rust/tests/models_tracked_visual.mjs: I read part of it and ran it.
- Wasm-layer mutants.
- The 40-row sample: 21 rows by mutant; no row of the driveline, powertrain or track_assembly folders.
- The C++ run of defects 2 and 3.

## Results of the last run (at commit cdc1f733fa, after all fixes; no new merge was needed: origin/main and port-chain were in the branch)

- `cargo clippy --locked --all-targets -- -D warnings`: passed.
- `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings`: passed.
- `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps`: passed.
- `cargo build --locked --release --target wasm32-unknown-unknown`: passed. `node` of models_tracked_wrapper.mjs (11 cases, 409 bodies, 818 visual shapes, largest error 3.664e-15), models_tracked_visual.mjs, models_tracked.mjs, models_wrapper.mjs and models_vehicles.mjs: passed.
- `rustfmt --edition 2021` of the changed test and source files, and `node rust/check-parity.mjs`: passed.
- `CARGO_PROFILE_DEV_DEBUG=0 cargo test --locked --no-fail-fast`: 962 test binaries passed, 2 failed:
  - `vehicle_cosim_wheeled` the_node_runs_as_the_compiled_node_through_its_messages: "case 1 before braking: error 2.2300670203132844e-1 above 2.1e-1". LEAD.md names it as known (review-models-cars1).
  - `driveline_locks` locks_and_torques_match_cpp (rust/tests/driveline_locks.rs:169): "variant 3, step 125: 0.6757436017360973 0.6757449905130596". The lane does not touch the driveline locks. The lane wheeled-powertrain owns "removal of the duplicate driveline locks". I did not find out which side is right.
  - `wheeled_sync` passed in this run.
- `sh rust/package.sh --runtime && sh rust/check-wasm.sh dist-runtime`: FAILED. rust/tests/boundary_fuzz.mjs reports "DEFECT trap: trap unreachable" (smallest call list `wasm.trap_nan(NaN)`, scene system) and "DEFECT hang" (repro `node rust/tests/boundary_fuzz.mjs <wasm> --repro 1:1:sweep`). No export of this lane is named. I did not look for the cause.
- The lines of "Prepare standalone package": they ran up to the last line. `cmp ../target/wasm.bin ../target/replay.bin` failed because target/wasm.bin comes from an earlier workflow step that I did not run. No script of this step uses a module of the lane.
- `bash rust/check-portable.sh`: still running when I wrote this report. No result.
