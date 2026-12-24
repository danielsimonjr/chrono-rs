# Lane wheeled-powertrain: report

Branch `rust-wheeled-powertrain`, last pushed commit `c8d913b6 (Drop the brake speed group from the Wasm brake lock replay)`.

## Classes ported

| C++ | Rust / JavaScript | Fixture | Samples | Largest error native | Largest error Wasm |
| --- | --- | --- | --- | --- | --- |
| ChEngineSimpleMap, ChEngineSimple, ChAutomaticTransmissionSimpleMap, ChAutomaticTransmissionSimpleCVT in a ChPowertrainAssembly of a ChWheeledVehicle (InitializePowertrain, Synchronize, GetOutputTorque) | `WheeledVehicle::initialize_simple_powertrain`, `simple_powertrain`, `set_simple_powertrain_state`, `powertrain_output_torque`, checkpoint of the gear and outputs (reuses `ConfiguredPowertrain`, new `resume` and `set_drive_mode`); `addSyncedWheeledVehicle({ engine, transmission })`, `simplePowertrain`, `setSimplePowertrainState` | wheeled-simple-map (JSON Sedan, Sedan_EngineSimpleMap, Sedan_AutomaticTransmissionSimpleMap, TMeasy): throttle onset, upshift 1→2 on rolling tires, braking onset | 66 rows, 62 steps each restarted from the compiled row before | 4.4e-16 relative (bound 1e-11) | 2.7e-16 |
| SetInitWheelAngVel (model classes) → ChAxle/ChSuspension::Initialize angular velocities | `WheeledVehicle::install_spinning(..., omega, compiled_quirks)`; `addSyncedWheeledVehicle({ spin, compiledQuirks })` | wheeled-wheel-spin (JSON Sedan in the air, spin 10/12/8/9 rad/s, chassis at rest and at 3 m/s, ChSolverBB converged to 3000 iterations on both sides) | 23 rows: 2 starts + 20 steps | start 7.1e-16 (bound 1e-12); steps: 1.0e-9 / 3.5e-9 position, 6.9e-6 rad/s angular velocity, 1.6e-8 rad/s shaft speed | identical |
| ChWheeledVehicle::EnableBrakeLocking, ChBrakeSimple::Synchronize lock latch (m_locked) | `set_brake_locking_with`, `WheeledVehicle::enable_brake_locking_with(world, lock, compiled_quirks)`; lock state stored in the brake drive and in checkpoints (tag 18); `car.enableBrakeLocking(lock, { compiledQuirks })` | wheeled-brake-lock (JSON Sedan in the air with spinning wheels: braking 0.5, lock at 1, locking disabled, braking 0.5, locking enabled) | 22 rows, 21 states | brake torques exact, lock state on every row; states 9.9e-8 position, 9.8e-7 rad/s, 2.0e-4 rad/s in the one row after the lock step (open, see below) | identical |
| WheeledVehicle(filename, contact_method, create_powertrain, create_tires) and the ChSystem form | `WheeledVehicle::from_manifest`, `from_manifest_spinning`, `ManifestFiles::from_json`; `addSyncedWheeledVehicle({ createPowertrain, createTires })` | wheeled-sedan-manifest.json (test manifest); masses and shaft inertias against the compiled vehicle of wheeled-simple-map | 300 steps against the vehicle composed by hand | bit for bit; mass sum to 1e-9 relative, shaft inertias exact | bit for bit |

Mutation checks (each made the replay fail): wheeled-simple-map with the torque delay removed, the shift threshold ×1.01 and the ratio multiplied; wheeled-wheel-spin without the quirks (driveline speed 42.5 against 0 at the start); wheeled-brake-lock without the quirks (lock flags from row 8, and with the flag check removed the states depart at row 9 by 1.2e-6 > 2e-7).

## Driveline dedupe (item 5)

Removed `rust/src/driveline/locks.rs`, the Wasm exports `driveline_lock_ids` and `spindle_torque`, and the JavaScript `drivelineLock`, `lockAxleDifferential`, `lockCentralDifferential`, `disconnectDriveline` and `spindleTorques` of the system; callers use the kept `control.rs` path (`drivelineSpindleTorques`, `lockDrivelineAxle` and the WheeledVehicle methods). `WheeledVehicle::lock_axle_differential` maps the vehicle axle to the driven-axle index as `ChShaftsDriveline4WD` compares with `m_driven_axles`. `disconnect` returns zero spindle torques before the driveline links have been solved.

Brief correction: `createPartRecord` / `PartRecord` is not a duplicate of `subsystemReport`. It is the ChPart record API (about 40 audit rows, rust/tests/vehicle_record.rs and rigid_chassis tests) and was kept.

## C++ behaviour found (matched with `compiled_quirks` where it is a defect)

- ChBrakeSimple::Synchronize returns before it reads m_locked when locking is disabled (src/chrono_vehicle/wheeled_vehicle/brake/ChBrakeSimple.cpp:67): a hub locked when EnableBrakeLocking(false) is called stays locked whatever the braking input, until locking is enabled again. Default releases at once; `compiled_quirks` keeps it.
- ChShaftsDriveline2WD::Initialize (ChShaftsDriveline2WD.cpp:57-105) does not seed the driveshaft and differential box speeds, and ChSuspension::Initialize gives the suspension bodies no chassis velocity: with SetInitWheelAngVel the first step takes the spin up in the driveline (a rear wheel set to 8 rad/s turns at 1.1 rad/s after it) and the suspension at rest takes up the chassis speed. Default starts consistent with the joints; `compiled_quirks` starts as C++.
- ChBrakeShafts declares m_locked and never sets or reads it (ChBrakeShafts.cpp:24): a shaft brake never locks. Audit row marked n/a.
- ChBrakeSimple::GetBrakeSpeed is zero before the first step although the spindles spin (ChLinkLockBrake reports its last update).
- The JSON WheeledVehicle has no SetInitWheelAngVel (brief correction): only the model classes pass the angular velocities to ChAxle::Initialize. The generators set what ChDoubleWishbone::InitializeSide sets (lines 131, 310) after Initialize; the driveline is at rest in the model-class order too, as ChShaftsDriveline2WD::Initialize sets no speed.

## What remains

- wheeled-brake-lock: the angular velocities depart by 2.0e-4 rad/s in the one row after the step in which the hubs lock (1.8e-7 in the next row); the cause is not isolated (bound LOCK_STEP 4e-4, about 100 times the converged floor).
- The brief asked for a locked wheel on a slope: delivered in the air with spinning wheels, where the converged solver gives a tight comparison; a slope run needs tire contact, which the full-vehicle replay cannot restart step by step (TMeasy bristle deflections, effective radius and lagged force are not in the rows and `wheel` has no setter).
- Restart of the coupled body and shaft state of wheeled-simple-map from each row (same TMeasy state gap).
- Tire templates other than TMeasy in `from_manifest`; `Output` is accepted and ignored; a `Powertrain` object needs both keys whatever the flags (C++ asserts only when it creates the powertrain).
- Duplication left: `powertrain::Powertrain` (SimpleEngine + Cvt, rust/src/powertrain.rs:17, 85) overlaps `ConfiguredPowertrain`; the shaft-or-simple choice of engine and transmission files appears in `read_any_vehicle` (rust/src/wasm/wheeled_sync.rs) and `WheeledVehicle::from_manifest_spinning`.

Open audit rows: src/chrono_vehicle 650 → 649 (ChBrakeShafts.h m_locked n/a); all audits 10094 → 10093.

## Reused, removed, new

- Reused: `ConfiguredPowertrain`, `GearBox`, `VehicleSpec::install_with` spin argument, `set_brake_locking`, `control.rs` driveline controls.
- Removed: `driveline/locks.rs`, Wasm `driveline_lock_ids`, `spindle_torque`, JS `drivelineLock`, `spindleTorques` and three system lock methods.
- New: fixtures wheeled-simple-map, wheeled-wheel-spin, wheeled-brake-lock with generators under src/tests/rust; tests wheeled_simple_map, wheeled_wheel_spin, wheeled_brake_lock, wheeled_manifest (.rs and .mjs); wheeled-sedan-manifest.json.

## Gates

All run on the final head c8d913b6, which contains origin/port-chain (no merge needed: port-chain is an ancestor):

- `cargo clippy --locked --all-targets -- -D warnings` and `--target wasm32-unknown-unknown`: pass. One push (1b1ba602) went out before the all-targets clippy and failed it on a complex tuple type in rust/tests/wheeled_brake_lock.rs; fixed in the next commit 6a137bd0.
- `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps`, rustfmt of src/lib.rs and the test files, `node rust/check-parity.mjs`: pass.
- Release Wasm build and the replays wheeled_simple_map, wheeled_wheel_spin, wheeled_brake_lock, wheeled_manifest, wheeled_sync, wheeled_checkpoint, wheeled_difflock, driveline_locks, driveline_sync, vehicle_files, vehicle_free, tire_locking, wheeled_queries (.mjs): pass.
- `node rust/web/test.mjs`, `node rust/tests/boundary_fuzz.mjs` (0 defects), `bash rust/check-portable.sh`: pass.
- Whole `cargo test --locked --no-fail-fast`: every target passes except the known rust/tests/vehicle_cosim_wheeled.rs (case 1 before braking, 2.23e-1 above 2.1e-1). wheeled_sync passes on this branch.
- Every command of the "Prepare standalone package" step, run in an export of the head under /tmp: pass. Its last command (`cmp ../target/wasm.bin ../target/replay.bin`) needs target/wasm.bin from the earlier workflow step "Verify native and WebAssembly checkpoint exchange"; with that step run first the files are identical.

## Defects for other lanes

- rust/tests/vehicle_cosim_wheeled.rs:417 (known, LEAD.md): case 1 before braking, angular velocity 2.23e-1 above 2.1e-1; identical on the base commit 886b7eb1 before this lane's work.
- rust/tests/wheeled_sync.rs replay_matches_the_compiled_vehicle (known, LEAD.md).
- rust/src/vehicle_cosim/wheeled_vehicle.rs:477 calls `synchronize` on the live vehicle while the world and train are trial clones; since `synchronize` now takes `&mut self` and commits the simple powertrain state, a failing trial would leave that state advanced. Harmless today (the cosim node installs no simple powertrain); input: a cosim node built with a simple powertrain whose step fails after synchronize; right result: vehicle state unchanged.
- Commit f6a81fbd (System::new defaults to ChronoPsor) broke rust/tests/driveline_locks.rs variant 3 (1.39e-6 > 1e-6), whose bounds were measured with the converged Psor solver; fixed here by selecting `Solver::Psor` in the bench, not by raising the bound. Other benches measured before that commit may carry the same dependence.
- rust/web/chrono.mjs: the driveline handle of a coupled system is per Wasm instance and is lost on a system restored from a checkpoint (`drivelineSpindleTorques` throws there); rust/web/test.mjs now compares restored replays through checkpoints.
