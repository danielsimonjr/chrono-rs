# Report of the models-trucks lane

Branch `rust-models-trucks`. The last commit pushed is listed at the end.

## Classes ported, with fixtures

All fixtures come from `src/tests/rust/models-trucks.sh` or `src/tests/rust/models-wishbones.sh trucks`. Each is replayed in `rust/tests/models_trucks.rs` (native) and in `rust/tests/models_trucks.mjs` (Wasm).

| Item | Fixture | Samples | Largest error, native | Largest error, Wasm | Bound |
| --- | --- | ---: | --- | --- | --- |
| Roll stabilizer of `Duro_Vehicle::Initialize` (`trucks::RollStabilizer`, `install_duro`, `dedion_connectors`; 2 rockers of 25 kg, 4 rods of 10 kg, 2 revolute and 8 spherical joints) | models-trucks-stabilizer.csv | 16 rows | 7.1e-16 | 7.1e-16 | positions 1e-12 m, rotations 1e-15 |
| `GetSpring*`/`GetShock*` getters of Duro_Vehicle, U401_Vehicle, Kraz_tractor, Kraz_trailer and MTV_Vehicle (walking beam) (`trucks::spring_query`, `shock_query`; JS `addTruckVehicle(...).suspension`) | models-trucks-springs.csv | 26 rows × 6 | 9.46e-11 N (forces of about 1e4 N), lengths below 1e-12 m | 9.46e-11 N | lengths 1e-12 m, forces 1e-9 N |
| `mrole_DoubleWishboneFront` and `Rear` (table `trucks.tsv`, 96 rows) | models-trucks-wishbones.csv | 2 × 88 values | 0 (exact) | 0 | exact |
| mrole spring and degressive shock laws | models-trucks-wishbones-forces.csv | 120 samples | 0 | 0 | 1e-12 relative |
| `mrole_Driveline6WD::GetCentralDifferentialBoxInertia` | models-drivelines.csv (variant 29) | 1 | 0 | 0 | exact |
| `duro::Duro` and `unimog::U401` as data of the shared wrapper (`trucks::WRAPPERS`): the constructor defaults and the engine, transmission, tire and brake classes chosen by 16 option sets | models-trucks-defaults.csv, models-trucks-configs.csv | 2 + 32 rows | exact | refusal only (see below) | exact |

Wasm: `truck_vehicle_add` installs model 0 Duro_Vehicle with its stabilizer, 1 U401_Vehicle, 2 Kraz_tractor with Kraz_trailer (both or neither, on copies of the three systems), or 3 MTV_Vehicle. `truck_suspension_query` gives the getters. JS: `addTruckVehicle("Duro_Vehicle" | "U401_Vehicle" | "Kraz" | "MTV_Vehicle", options)`.

Rejection tests: an axle or side out of range; an unknown model; a NaN pose (the world is unchanged); a stabilizer without De Dion axles (scene unchanged); Duro or U401 Initialize through the shared wrapper (system unchanged, native and Wasm).

## Shared wrapper (owned by models-cars1)

- The truck wrappers are data in `rust/src/vehicle_models/trucks.rs` (`WRAPPERS`), so this lane never edits the model list of `wrapper.rs`.
- The one change in `wrapper.rs` is the entry `&super::trucks::WRAPPERS` in `FAMILIES`. It was first a chained lookup (commit 921259a3); after cars1 added `FAMILIES`, the merge 1b91f728 reduced it to this one entry.
- What the wrapper lacks, and so is not added: `initialize_in` builds only `wheeled::VehicleSpec` (hub brakes, two axles). It refuses Duro_Vehicle and U401_Vehicle, whose classes always build BrakeShafts. The Duro, U401, Kraz, LMTV, MTV, MAN and mrole_Full wrappers therefore cannot Initialize. Their Initialize, Synchronize, Advance, GetVehicle and similar rows stay open.
- Kraz (a tractor with a trailer), LMTV and MTV (a rear chassis), MAN 7t and 10t (more than two axles) and the MAN vehicles (no suspension tables) are not listed in the wrapper at all.

## C++ defects (file:line, failing input)

- Duro_Vehicle.cpp:269-289, U401_Vehicle.cpp:135-158, LMTV_Vehicle.cpp:153-175, MTV_Vehicle.cpp:179-202: `GetSpring*`/`GetShock*` static-cast every axle's suspension to the toe-bar class of the front axle. The rear axle is a different class, so this is undefined behaviour: Duro `GetSpringForce(1, LEFT)` crashed in the generator. The port reads each axle through its own template, and the generator reads the rear axles through their classes.
- Duro.cpp Initialize: the SIMPLE_MAP and SIMPLE engine and AUTOMATIC_SIMPLE_MAP transmission cases are commented out. The constructor defaults (SIMPLE_MAP and AUTOMATIC_SIMPLE_MAP) therefore build no powertrain (models-trucks-configs.csv, option set 0). U401.cpp likewise builds only the SIMPLE_MAP pair. Kraz.cpp builds only SIMPLE_MAP and AUTOMATIC_SIMPLE_MAP.
- Duro.cpp: a tire type other than RIGID, RIGID_MESH, TMEASY or TMSIMPLE prints "Unsupported" and falls through to TMsimple (FIALA → Duro_TMsimpleTire, option set 3). U401.cpp does the same for types other than its four.
- Duro_Vehicle.cpp:84-88 and U401_Vehicle.cpp:87-91: BrakeType::SIMPLE falls through to BrakeShafts (every option set gives brake template 2).
- Duro and U401 ignore SetSteeringType: the vehicle always builds the rotary arm.
- MTV.cpp and LMTV.cpp Initialize: an unsupported tire type creates no tires. The later loop then calls SetCollisionType on a null tire and crashes.
- Kraz_tractor getters return -1 for an axle index out of range, instead of failing.
- ChShaftsDriveline6WD never reads the central differential box inertia that mrole_Driveline6WD sets.
- `ChVehicle::GetMass` of Duro excludes the tires and the stabilizer bodies until `InitializeInertiaProperties`.

## Defects for other lanes

- rust/src/axle/logs.rs (`SuspensionSpec::hardpoint_locations`, suspension-rest): the doc says only the leaf spring, multi-link, semi-trailing, single wishbone and three-link templates have LogHardpointLocations. C++ also has it for DeDion, ToeBarDeDion, PushPipe, ToeBarPushPipe, RigidPanhard, SolidThreeLink, SolidBellcrank, SolidAxle, DoubleWishbone, MacPherson, PRIMAXX and the SAE axles. Input: `Duro_DeDionAxle`; right result: the hardpoint list of ChDeDionAxle::LogHardpointLocations. This blocks 11 LogHardpointLocations rows of the truck suspensions.
- rust/src/tsda.rs `Response` plus its checkpoint tag in rust/src/physics/checkpoint.rs (core-system2): there is no quadratic spring term. MAN_5t/7t/10t springs are `scale*(d*k1 + d*|d|*k2)` plus a bump curve (10 points up to 0.05 m, 12500 N). Input: MAN_5t_Solid3LinkAxle spring at a deformation of -0.05 m; right result: the compiled `evaluate`. This blocks the MAN suspensions (114 rows) and the MAN vehicles.
- rust/src/wheeled/sync.rs `WheeledVehicle` (vehicle-rest): no shaft brakes, no SimpleMap powertrain, no driven indexes [1, 1]. Input: `VehicleSpec::from_json(Duro_Vehicle)` returns None. This blocks the wrapper Initialize of every truck and the replay of models-vehicles-run.csv.
- rust/src/wheeled/json.rs (vehicle-rest): there is no reader for LMTV_Vehicle (a rear chassis on a torsion connector, with a steering subsystem and two plain axles) or for MTV_Vehicle with leaf springs (`use_walking_beam = false`).
- Tire visualization and plots (`GetVisualizationWidth`, `AddVisualizationAssets`, `GenerateCharacteristicPlots`; 35 truck rows) waited for the vehicle-rest code (wheel/visual.rs, plots.rs). It reached port-chain only in the last merge of this lane, so these rows were not reworked here.

## What remains and why

Every remaining truck row is in one of these groups:

- The wrapper rows of Duro, U401, Kraz, LMTV, MTV, MAN_5t/7t/10t and mrole: blocked on `WheeledVehicle` (above).
- The MAN suspensions and vehicles: blocked on the quadratic spring.
- The LMTV and leaf-spring MTV vehicles: no reader.
- Visualization, plots, LogHardpointLocations and DebugLog: other lanes' files.
- The mrole_VehicleFull, mrole_Full and mrole_Reduced classes.

## Reused, removed, new

- Reused: `ShaftVehicleSpec`, `MultiAxleSpec`, `TrailerSpec`, `WalkingBeamSpec`, `Axle::spring_query`/`shock_query`, `axle::DoubleSpec`, `tsda::Response::Degressive`, the wishbone generator and `models-tsda.h`, the shared wrapper `VehicleModel` and `ModelClasses`.
- New: `rust/src/vehicle_models/trucks.rs`, `rust/src/vehicle_models/trucks.tsv`, `rust/src/wasm/trucks.rs`, JS `addTruckVehicle`, `src/tests/rust/models-trucks.sh`, the `trucks` option of `models-wishbones.sh`, the degressive damper in `models-tsda.h`, and six fixtures.
- Removed: nothing.

## Open audit rows of the lane folders (evidence column open)

| Folder | Start | Now |
| --- | ---: | ---: |
| man (with suspension, tire) | 258 | 247 |
| mtv | 104 | 95 |
| mrole (with driveline) | 120 | 69 |
| kraz | 47 | 34 |
| duro | 53 | 41 |
| unimog | 55 | 43 |
| total | 637 | 529 |

In addition, ten setter and constructor rows of Duro.h and U401.h have their Rust column filled, with partial evidence. Their JS column stays open because the wrapper refuses to initialize these vehicles.

Whole audit (after the merges of the newest port-chain and rust-models-cars1): 9819 open, 2887 not applicable, 17641 closed.

## Gates

The last pushed commit is 5744e57a (a merge of the newest origin/port-chain). Every gate below ran on that commit.

| Gate | Result |
| --- | --- |
| `cargo clippy --locked --all-targets -- -D warnings` | passed |
| `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings` | passed |
| `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps` | passed |
| `rustfmt --edition 2021 --check rust/src/lib.rs` and the test files | passed |
| `node rust/check-parity.mjs` | passed (9819 open, 2887 not applicable, 17641 closed) |
| `node rust/tests/models_trucks.mjs`, `models_wrapper.mjs`, `models_vehicles.mjs` and the eleven `wheeled_*`/wrapper .mjs tests that use addSyncedWheeledVehicle or addVehicleModel | passed |
| `cargo test --locked --no-fail-fast` | 963 test targets; 961 passed and 2 failed: `driveline_locks` (`locks_and_torques_match_cpp`: variant 3, step 125, 0.6757436017360973 against 0.6757449905130596) and `vehicle_cosim_wheeled` (`the_node_runs_as_the_compiled_node_through_its_messages`: case 1 before braking, error 2.23e-1 above 2.1e-1). Both failures were reproduced on clean copies of origin/port-chain made with `git archive`: driveline_locks on the newest head, and vehicle_cosim_wheeled on the previous head, with the same values. Neither comes from this lane. |
| `node rust/web/test.mjs` | passed ("WebAssembly simulation checks passed") |
| `node rust/tests/boundary_fuzz.mjs` | passed (0 defects) |
| `bash rust/check-portable.sh` | passed ("Offline native and Wasm builds passed, with no Cargo dependencies or Wasm imports") |
| "Prepare standalone package" of rust.yml | passed: every command of the step (package.sh, test.mjs, every node script and its cargo example comparison, and the cmp lines). It ran with the output directory in /tmp/lane/pkg instead of dist/ in the clone, and with the checkpoint `wasm.bin` of the earlier CI step made there first. |

Generators rerun on the C++ reference build: models-trucks.sh (springs.csv and stabilizer.csv byte-identical) and models-wishbones.sh with and without `trucks` (all tables byte-identical after the merge with the ARTcar changes of models-cars1).
