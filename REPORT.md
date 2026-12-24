# Lane models-tracked: report

Scope: the audit rows of `src/chrono_models/vehicle/m113` and `src/chrono_models/vehicle/marder`, with their subfolders.

## Open rows

| Folder | Before | After |
| --- | ---: | ---: |
| m113 (with its subfolders) | 138 | 47 |
| marder (with its subfolders) | 84 | 11 |

The counts are those of the lane branch at cdc1f733. After 455c3bc3, a review on the lane branch added six commits (de34a148 to cdc1f733):

- It corrected the README: `Initialize` installs the chassis, both track assemblies and their sprocket axle shafts. It names the driveline, brakes and powertrain classes but does not install them.
- It reopened the `Initialize` rows of both wrappers, and the JS cell of the constructor that takes a system.
- It added four replay cases and the system settings.
- It took the solver iterations from `VEHICLE_BB_ITERATIONS`.

With those, 45 and 9 open rows became 47 and 11.

## What was ported, with fixtures

| Item | Fixture (generator) | Samples | Largest error, native / Wasm |
| --- | --- | --- | --- |
| Destructors of the 59 M113 and Marder classes | n/a: destructor | — | — |
| `vehicle_models::tracked`: `vehicle_side`, `mesh_file`, `guide_pin_type`, `tread_mesh_name`, `arm_bushing_data`, `part_visuals` (GetVehicleSide, GetMeshFile, GetType, GetTreadVisualizationMeshName, getArmBushingData, AddVisualizationAssets of the sprockets, idler and road wheels, rollers, band shoes); Wasm `vehicle_model_get` kinds 8 to 12; JS `trackedPart`, `trackedPartVisuals` | `models-tracked-visual.csv` (`models-tracked-visual.sh`, which also writes `vehicle_models/tracked-visual.tsv`) | 128 rows: 92 shapes, 24 mesh files, 4 gear meshes | radii within 1e-15 (exact) / exact; counts, types, names exact |
| `vehicle_models::tracked_model::TrackedModel` (the wrappers `m113::M113` and `marder::Marder`: constructors, every setter, `CreateTrack`, `Initialize` up to the chassis and track assemblies (reopened, see above), `GetSystem`, `GetVehicle`, `GetChassis`, `GetChassisBody`, `GetDriveline`; `CreateTrack` of `M113_Vehicle` and `Marder_Vehicle`); Wasm `vehicle_model_tracked`; JS `trackedModel` | `models-tracked-wrapper.csv` (`models-tracked-wrapper.sh`) | 266 rows: 7 option cases, 259 bodies | 2.9e-15 / 3.7e-15 (relative); classes, counts and flags exact |
| `InstalledTracked::set_*_visualization_type` and `visual_shapes` (the eight `Set*VisualizationType` of each wrapper); Wasm `vehicle_model_tracked_visuals`; JS `trackedModelVisuals` | `models-tracked-wrapper-visual.csv` (`models-tracked-wrapper.sh`) | 928 rows: 818 shapes in 12 runs | sizes within 1e-12, counts and types exact (native and Wasm) |

The replays fail when the code is changed: the replays were checked against a reversed initial velocity, a scaled assembly location and a visualization type given to the wrong subsystem.

## C++ defects (not fixed here: chrono_models classes)

1. The M113 and Marder track assemblies ignore `BrakeType`. `M113_TrackAssemblySinglePin.cpp:62,71` (and the double-pin and band-bushing assemblies) always build `M113_BrakeSimple`. `Marder_TrackAssemblySinglePin.cpp:74,86` always build `Marder_BrakeShafts`. Input: `M113` with `SetBrakeType(BrakeType::SHAFTS)` (case 1 of models-tracked-wrapper.sh) gets `ChTrackBrakeSimple` brakes, and `Marder` with `SetBrakeType(BrakeType::SIMPLE)` (case 6) gets `ChTrackBrakeShafts`. The right result is the brake that was asked for. The port follows the setter by default; `set_compiled_quirks(true)` gives the compiled brake.
2. `M113_TrackShoeDoublePin.cpp:115` names `M113/meshes/TrackShoeDoublePin.obj`, which `data/vehicle` does not hold. `M113` with `SetTrackShoeType(DOUBLE_PIN)`, then `Initialize` and `SetTrackShoeVisualizationType(MESH)`, crashes with a segmentation fault. The right result is a missing-file message and no mesh shape.
3. `M113_SprocketDoublePin.cpp:52-53` and `Marder_SprocketSinglePin.cpp:50-51` name mesh files that `data/vehicle` does not hold (`M113/meshes/Sprocket2_L.obj`, `_R.obj`; `Marder/Sprocket_L.obj`, `_R.obj`). `GetMeshFile` returns these paths, while `AddVisualizationAssets(MESH)` builds `ChSprocket::CreateVisualizationMesh(0.15, 0.03, 0.02)` instead. `part_visuals` reports that mesh as `ModelShape::GearMesh`.
4. `M113.h:84,92-98` and `Marder.h` (`GetSystem`, the `Set*VisualizationType` methods) dereference `m_vehicle`, which is null before `Initialize`. Found by reading the code; not run. The port puts these setters on the initialized vehicle (`InstalledTracked`).

## Defects in other lanes' code

- track-rest, `rust/src/driveline/track/assembly.rs:212`: `TrackAssembly::install` places the assembly in the frame of the chassis centre of mass, not in the chassis reference frame. Input: the M113 chassis, whose centre of mass is offset from its reference frame. The assembly locations are then shifted by that offset. The right result uses `ChChassis::GetTransform` (the reference frame). `TrackedModel::initialize_in` works around it by passing `chassis.reference.transform_point(location)`.
- track-rest: `ChSprocket::CreateVisualizationMesh` (ChSprocket.h:106) is not ported. Until it is, `AddVisualizationAssets` of `M113_SprocketDoublePin` and `Marder_SprocketSinglePin` stays open.
- track-rest: `BushingData::from_object` is `pub(super)`, so `vehicle_models::tracked` parses the four bushing keys again.
- `rust/tests/solver_newton.rs` is not rustfmt-clean (last changed by b345abca); `cargo fmt --check` reports it.
- Merge commit d0dcd9e3 of this branch dropped the closing brace of `visuals` in `rust/src/wasm/vehicle_models.rs`, so it does not compile for wasm32. 37fd031b restores the brace.

## What remains open, and why

m113, 45 rows:
- `M113.h`, 14 rows:
  - `Initialize` and the JS cell of `M113(ChSystem*)`: the driveline, brakes and powertrain are not installed (review commit b818e7d4).
  - `Synchronize` (×2), `Advance` and `LogConstraintViolations` wait for a stepped `ChTrackedVehicle` (track-rest: free runs need the compound contacts of the shoes).
  - `SetContactMethod`, `SetChassisCollisionType` and `SetSuspensionBushings` store their option, but `initialize` refuses all but the default (NSC only; no chassis contact shapes in the tables; revolute arms only). These rows are recorded as the wheeled wrapper records them.
  - The three `SetANCF*` setters: the ANCF band track is not built.
  - `SetChassisVisualizationType` and `SetTrackShoeVisualizationType` accept NONE only for the chassis and the single-pin and double-pin shoes. Their class geometry (boxes, cylinders, mesh files of `M113_Chassis` and the segmented shoe classes) is not in the tables. `models-tracked-visual.sh` could export it.
- `M113_Vehicle.h`, 3 rows (`M113_Vehicle_BandANCF`, `Create`); `M113_TrackAssemblyBandANCF.h`, 5 rows; `M113_TrackShoeBandANCF.h`, 24 rows: the port has no ANCF band track (no `ChTrackShoeBandANCF` or `ChTrackAssemblyBandANCF` template).
- `M113_SprocketDoublePin.h` `AddVisualizationAssets`: needs `ChSprocket::CreateVisualizationMesh`.

marder, 9 rows:
- `Marder.h`, 10 rows: `Initialize` and the JS cell of `Marder(ChSystem*)` (as for the M113), `Synchronize` (×2), `Advance`, `LogConstraintViolations`, `SetContactMethod`, `SetChassisCollisionType`, and the chassis and track shoe visualization setters, for the reasons above.
- `Marder_SprocketSinglePin.h` `AddVisualizationAssets`: needs `ChSprocket::CreateVisualizationMesh`.

Item 1 of the lane is done up to the installed chassis and track assemblies only. The installation of the driveline, brakes and powertrain is still to do. The run of each wrapper (settle, throttle, steering) waits for a stepped `ChTrackedVehicle`. No such vehicle exists in port-chain, in rust-track-rest or on this branch.

## Reused, removed, new

- Reused:
  - track-rest: `TrackedVehicleDescription`, `TrackAssemblyDescription::load`, `TrackAssembly::install` and `TrackAssembly::visuals`, `TrackDriveline`, `BandShoe` and `TrackWheel` shapes.
  - Chassis: `ChassisSpec::install_without_contact` and the chassis drag force.
  - `vehicle_models::tracked_json` for the brakes.
  - cars1 wrapper: `EngineKind`, `TransmissionKind`, `ChassisCollision`, `BrakeType`.
  - `ObjReport` for the mesh counts.
- Removed (merged into shared code):
  - The option parser inside `read_model` (`vehicle_model_add`) is now the shared `read_options` and `pick`, used by both wrappers. It also refuses an option with more than four numbers before collecting them, so a large INPUT cannot allocate past the Wasm memory limit.
  - The shape closure of the visuals export is now `shape_json`, shared by the part and wrapper exports.
- New:
  - Modules `vehicle_models::tracked` and `vehicle_models::tracked_model`.
  - Wasm exports `vehicle_model_tracked` and `vehicle_model_tracked_visuals`, and kinds 8 to 12 of `vehicle_model_get`.
  - JS methods `trackedPart`, `trackedPartVisuals`, `trackedModel` and `trackedModelVisuals` of `createVehicleModels`.
  - Generators `models-tracked-visual.sh` and `models-tracked-wrapper.sh`, the table `tracked-visual.tsv` and three fixtures.

## Commits

c49def4d, a2def0f9, d0dcd9e3 (merge of rust-models-cars1), 37fd031b, 455c3bc3. Last commit of this lane: 455c3bc3. The lane branch head is cdc1f733, the review commits.

## Gates

Run before the last push (455c3bc3; origin/port-chain had no commits newer than the branch, so the merge was empty):

- Passed:
  - `cargo clippy --locked --all-targets -- -D warnings`
  - `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings`
  - `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps`
  - rustfmt of the changed files
  - `node rust/check-parity.mjs`
  - `cargo test --locked --lib vehicle_models::`
  - The tests `models_tracked`, `models_tracked_visual`, `models_tracked_wrapper` and `models_wrapper`, natively and through the release Wasm
  - `node rust/web/test.mjs` and `node rust/tests/boundary_fuzz.mjs` (0 defects)
  - `bash rust/check-portable.sh`
  - The regeneration of `models-tracked-wrapper.csv` with the committed generator, which is byte-identical
- Full `cargo test --locked --no-fail-fast`: 962 test targets, 2 failing. Both fail with the same numbers on a clean export of origin/port-chain, so they predate this branch:
  - `driveline_locks` `locks_and_torques_match_cpp`: variant 3, step 125, 0.6757436017360973 against 0.6757449905130596, at rust/tests/driveline_locks.rs:169. The bound was tightened by 4da17d0c.
  - `vehicle_cosim_wheeled` `the_node_runs_as_the_compiled_node_through_its_messages`: case 1 before braking, error 0.2230 above 2.1e-1, at rust/tests/vehicle_cosim_wheeled.rs:417.
- "Prepare standalone package" step of rust.yml: every command passed in an export of HEAD (`git archive`, with the clone's target directory), so the outputs at the repository root do not land in the clone. Its last `cmp ../target/wasm.bin ../target/replay.bin` needs `target/wasm.bin` from the earlier "Verify native and WebAssembly checkpoint exchange" step. After that step ran in the same export, the cmp passed.
- `cargo fmt --check` reports `rust/tests/solver_newton.rs` only, which is not a file of this lane.
