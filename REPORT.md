# Report of lane models-cars1

Branch `rust-models-cars1`, based on `origin/port-chain` (up to date with b3db9f11 at the last gate).

## Open audit rows

| Family | Start | End |
|---|---|---|
| generic (+ subfolders) | 218 | 137 |
| hmmwv (+ subfolders) | 90 | 49 |
| feda | 154 | 127 |
| artcar | 120 | 61 |
| sedan | 78 | 66 |
| **total** | **660** | **440** |

Whole repository after the last commit: 10906 open, 2706 not applicable, 16735 closed (`node rust/check-parity.mjs`).

## Commits

1. af34148d Mark the destructors of the Generic, HMMWV, FEDA, ARTcar and Sedan models not applicable (38 rows).
2. 586e7e92 Port the ARTcar double wishbones with their products of inertia.
3. c511777b Port FEDA_Pac02Tire and its TIR file choice by pressure.
4. 0ec21fdd Add the shared wrapper of the vehicle model classes with the HMMWV (the lead's order for this wrapper).
5. b011abf6 Replay the HMMWV_Reduced wrapper and apply the tire force lag in it.
6. 1b269636 Port the Generic reduced double wishbones.
7. f9378857 Port the Generic shaft powertrain and the Generic and FEDA anti-roll bars.

Last pushed commit before this report: f9378857.

## Classes ported, fixtures and errors

| Item | Fixture (generator) | Samples | Largest error native | Largest error Wasm |
|---|---|---|---|---|
| ARTcar_DoubleWishbone front/rear, products of inertia of arms and uprights | models-wishbones (+ `-bodies.csv`, 74 bodies; forces 698 rows) | 9 × 89, 74 × 11, 698 × 6 | 1.4e-15 (body tensors), 2.8e-16 (forces) | 8.9e-16 |
| FEDA_Pac02Tire, TIR file choice by pressure | models-feda-tire (`sweep.csv`, `pressure.csv`) | 519 × 26, 16 × 2 | 1.2e-14 | 2.7e-14 |
| Shared wrapper `vehicle_models::wrapper::VehicleModel`: HMMWV_Full, TMeasy tires, settle + throttle + steer, 1.5 s | models-wrapper (variants 0/1) | 76 rows × 19 | position 9.6e-3 m, z 4.0e-4 m, rotation 1.3e-3, spindle omegas 0.26 rad/s after 1.5 s (bounds of wheeled_sync) | same within 0.05 |
| Same, HMMWV_Reduced | models-wrapper (variants 2/3) | 76 rows × 19 | 7.5e-4 m, z 1.2e-5 m, rotation 1.6e-4, omegas 0.013 rad/s | same |
| Generic_DoubleWishboneReducedFront/Rear | models-reduced | 2 × 55 | exact | exact |
| Generic_EngineShafts, Generic_AutomaticTransmissionShafts, Generic_ManualTransmissionShafts | models-powertrain (`shafts.csv` rows 5 to 7) | 3 rows | < 1e-12 (exact in practice) | < 1e-12 |
| Generic_AntirollBarRSD, FEDA_AntirollBarRSD | models-subsystems | 2 × 19 | exact | 1.8e-16 |

The wrapper: one Rust type that takes the model name, setters for every shared option, `parts`, `initialize` (own system, configured as ChVehicle) and `initialize_in` (given system, clone then commit), `ModelVehicle` with `synchronize`, `advance`, `ref_frame`, `chassis_body`, `lock_axle_differential`, `lock_central_differential`, `mass`. One Wasm export (`vehicle_model_add`) and one JavaScript factory (`addVehicleModel` on `createShaftCoupledSystem`). It reuses the handle of `addSyncedWheeledVehicle`, which is now a shared helper (`syncedVehicle` in chrono.mjs, `wheeled_sync::install` in Rust). Each model family adds its own list to `FAMILIES` in wrapper.rs.

The wrapper refuses, and leaves the system unchanged for: chassis contact shapes, SMC, rigid/Fiala/deformable tires on a vehicle, a separate tire step, initial wheel speeds, brake locking, and simple-map/CVT powertrains. Their audit rows stay open and name the blocker.

## C++ defects found (reference not edited)

- `src/chrono_vehicle/wheeled_vehicle/tire/ChPac02Tire.cpp:256-269`: the friction ellipsis divides 0 by 0 at zero combined slip and gives a NaN force. Input: the standstill rows of the FEDA sweep (rows 7 to 21 and 61 of each file).
- `ChPac02Tire.cpp:1451-1478` (LoadVerticalTable): `std::stod` throws on the blank last line of `[DEFLECTION_LOAD_CURVE]` in the 70 psi TIR file (CRLF). As a result, `FEDA_Pac02Tire` cannot be built between 65 and 82.5 psi (e.g. 482633.2 Pa). The documented behaviour would skip the line.
- `FEDA_Pac02Tire`: the constructor argument `pressure_level` is never used.
- `ChDoubleWishbone`: the upright products of inertia are not mirrored on the right side (the port matches the compiled class).

## Defects for other lanes

- `rust/src/wheel/pac02.rs` (around lines 794-800) uses std `hypot`; the vehicle-rest branch has the portable fix ("Use the portable hypot").
- `rust/src/wheel/pac02.rs` `table()` (around lines 299-319) refuses the blank line of the 70 psi FEDA TIR file, as C++ does. The documented behaviour would skip it. Owner: vehicle-rest.
- `rust/tests/vehicle_cosim_wheeled.rs:417`: with the current port-chain, the first-case bound `BEFORE_BRAKING` for position and spindle is 2.1e-1, but the run gives 2.23e-1 (debug profile, `CARGO_PROFILE_DEV_DEBUG=0`, Linux x86_64). Owner: the vehicle co-simulation lane.
- `rust/tests/models_vehicles.rs:626`: stale comment "no ChWheeledVehicle step yet" (models-trucks).
- `wheeled::WheeledVehicle` has no simple-map powertrain, no initial wheel speeds and no brake locking on port-chain. This blocks the FEDA, ARTcar and Sedan wrapper runs, and the reopened wrapper rows.

## What remains, and what it needs

- **FEDA_DoubleWishbone (58 rows):** needs the air spring with bistops and the stateful shock in `tsda`. FEDA_Vehicle, ARTcar_Vehicle and Sedan_Vehicle need these too.
- **Runs of the FEDA, ARTcar and Sedan wrappers (FEDA.h 39, ARTcar.h 32, Sedan.h 30):** need the simple-map engine and transmission in `WheeledVehicle`. Their vehicle and part tables exist, so each family then adds its list to wrapper.rs.
- **WheeledVehicle.h:36, :44, :54, :55:** not done. These are manifests with a Powertrain key or a tire key.
- **Generic suspensions without a table:** SolidAxle (37), HendricksonPRIMAXX (28, no port template), MacPhersonStrut (22, `StrutSpec` exists), RigidPinnedAxle (13), RigidSuspension (8). Generic_Vehicle (11) depends on them. Each needs a generator writing a template Doc from its getters (models-doc.h), plus a body comparison like models-wishbones.
- **Tire, wheel and part visualization rows** (GetVisualizationWidth, Add/RemoveVisualizationAssets, GenerateCharacteristicPlots, Set*VisualizationType): they wait for wheel/visual.rs, plots.rs and queries.rs of origin/rust-vehicle-rest to land in port-chain. They were not marked n/a.
- **HMMWV.h:** SetCollisionSystemType (whether it is n/a as a replaced back-end is for the lead to decide), SetTireCollisionType, SetTireContactSurfaceType, SetChassisCollisionGeometry, SetRigidSteeringColumn, UseTierodBodies, LogHardpointLocations, DebugLog.
- **Sedan_BrakeShafts and Sedan_AIDriver:** not started.

## Reused, removed, new

- **Reused:** WheeledVehicle (sync.rs), the system tire fits, `ReducedSpec`, `ShaftPowertrainSpec`, `AntirollBarSpec`, the existing generators (models-wishbones, -reduced, -powertrain, -subsystems; their old outputs are byte-identical).
- **New files:** wrapper.rs, feda.rs, artcar.tsv, feda.tsv, generic-reduced.tsv, generic-powertrain.tsv, generic-subsystems.tsv, feda-subsystems.tsv; generators models-feda-tire.sh and models-wrapper.sh; tests models_feda_tire.{rs,mjs} and models_wrapper.{rs,mjs}.
- **Removed:** nothing.
- **Kept but now overlapping:** `rust/src/hmmwv.rs` (HmmwvFull/HmmwvReduced, fixed configuration with Fiala tires). The HMMWV.h constructor and Initialize rows now point at the wrapper. A later lane can retire hmmwv.rs once the wrapper takes Fiala tires.

## Gates

Before each push: clippy (all targets and wasm32) clean, rustdoc clean, the touched tests and their Wasm replays passing, rustfmt, check-parity. Before the wrapper push: web/test.mjs passed and boundary_fuzz had 0 defects. check-portable passed at the Generic reduced commit.

Last gate (HEAD f9378857, port-chain b3db9f11 already merged):

- `cargo test --locked`: 2032 lib tests and 912 test targets ran, and one failed: `rust/tests/vehicle_cosim_wheeled.rs:417`, `the_node_runs_as_the_compiled_node_through_its_messages`, "case 1 before braking: error 2.2300670203132844e-1 above 2.1e-1". This lane changed no native code that the test uses (the rust/src diff is limited to vehicle_models tables, wrapper.rs, feda.rs and two Wasm-only files), so I report it under "Defects for other lanes" without having confirmed it on bare port-chain. Cargo stops at the first failing target, so I ran the 33 targets after it with `--no-fail-fast`: all pass. Doctests pass.
- `bash rust/check-portable.sh`: passed.
- Every command of "Prepare standalone package", run on a `git archive HEAD` copy under /tmp/lane, after `package.sh --runtime` and the checkpoint save that its last lines need: all 198 commands passed (rc 0).
- `node rust/tests/boundary_fuzz.mjs`: 0 defects. `node rust/web/test.mjs` passed (inside the package step and before the wrapper push).
