READY: 9f7e7f32969903e18c06a482444b5dab24a8aa86

# Report of lane models-wrappers

Branch `rust-models-wrappers`, last pushed commit 9f7e7f32969903e18c06a482444b5dab24a8aa86. origin/main had no commit that the branch lacks at the last gate, so there was nothing to merge.

## Last gate

Run in a clean clone at 8af56be3. The commits after it change three test files and the audit documents only; no source, Wasm or JavaScript file.

| Step | Result |
|---|---|
| 1 cargo fmt --check | pass, also at the last commit |
| 2 cargo doc, warnings refused | pass |
| 3 clippy, all targets | pass, also at the last commit |
| 4 cargo test --locked --no-fail-fast | 7556 passed, 3 failed, 1 ignored (81 minutes) |
| 5 clippy wasm32 | pass |
| 6 package.sh --runtime and check-wasm.sh | pass: web/test.mjs, the boundary fuzz and every .mjs replay |
| 7 checkpoint exchange and "Prepare standalone package" | pass |
| 8 check-portable.sh | pass |

The three failures of step 4 were stale tests of this lane: `model_shaft_powertrains_match_cpp`, `tracked_shaft_powertrains_match_cpp` (the new axis of the motor block stood in the list of numbers) and `duro_and_u401_wrappers_choose_the_compiled_classes` (a rigid mesh tire now names its missing file). Commit 9f7e7f32 repairs them without a change of a tolerance or a reference value. The three files pass at the last commit in the default profile (5, 3 and 7 tests). The whole suite was not run a second time after that commit.

Not run: the CI steps that are not in the list of the last gate (Python and C# bindings, browser). wheeled_sync, vehicle_cosim_wheeled and shell_reissner pass here on Linux.

The largest denoised camera frame uses 95.2 of the 96 MiB of rust/tests/camera_denoise.mjs: the next lanes have 0.8 MiB left there.

## Physics files

A trial of the ODE springs changed physics.rs, physics/{applied,checkpoint,remove}.rs and links/tsda.rs in the working tree of the lane before the question was asked. It was never committed or pushed and was taken out before the first commit after it. The branch does not touch these files.

## Open audit rows

| Folder | Start | End |
|---|---:|---:|
| src/chrono_models (all folders) and the headers below | about 530 | 72 |
| of these: src/chrono_models | | 57 |
| of these: src/chrono_vehicle/wheeled_vehicle/tire | | 12 |
| of these: src/chrono_vehicle/wheeled_vehicle/test_rig | | 2 |
| of these: src/chrono_vehicle (direct headers) | | 1 |
| of these: src/chrono_vehicle/chassis | | 0 |

Whole tree at the last commit: 388 open, 4608 not applicable, 26165 closed. The start count comes from the lane text.

## Classes, fixtures and errors

Every replay below restarts from the compiled state in windows of 20 steps of 1 ms. The error columns hold the larger of the native and the Wasm error, over all windows: position (m), quaternion, velocity (m/s), angular velocity (rad/s). They are the numbers of rust/tests/models-fleet-wrappers-measured.tsv; the bound of a value is a factor over them.

models-fleet-wrappers, 396 rows, 44 variants:

| Wrapper (variants) | Position | Quaternion | Velocity | Angular velocity |
|---|---|---|---|---|
| Sedan (0, 1) | 3.0e-13 | 1.1e-12 | 1.3e-11 | 9.1e-11 |
| BMW_E90 (2, 3) | 1.8e-8 | 1.2e-7 | 3.6e-5 | 4.3e-4 |
| ARTcar (4, 5, 41 with motor and tire options) | 6.5e-13 | 5.2e-11 | 1.4e-10 | 2.3e-8 |
| G500 (6, 7) | 5.3e-8 | 1.2e-6 | 1.2e-6 | 5.3e-5 |
| Gator (8, 9) | 6.9e-12 | 3.4e-11 | 7.5e-9 | 6.3e-8 |
| CityBus (10, 11) | 9.0e-10 | 1.9e-8 | 1.7e-7 | 5.5e-6 |
| Cherokee (12, 13), ChSolverPSOR | 6.8e-6 | 1.5e-5 | 2.4e-4 | 1.9e-3 |
| U401 (14, 15) | 1.9e-10 | 1.7e-7 | 6.0e-9 | 2.2e-5 |
| UAZBUS (16, 17) | 5.2e-9 | 1.2e-7 | 1.1e-6 | 6.8e-5 |
| UAZBUS_SAE (18, 19) | 2.0e-13 | 5.5e-13 | 1.3e-10 | 6.7e-10 |
| Duro (20, 21) | 2.1e-7 | 5.5e-7 | 1.7e-4 | 3.1e-4 |
| LMTV (22, 23) | 1.7e-11 | 8.0e-12 | 7.0e-10 | 8.4e-10 |
| mrole_Reduced (24, 25, 28 to 30) | 9.7e-12 | 3.5e-11 | 3.4e-10 | 3.1e-9 |
| mrole_Full (26, 27, 31 to 36) | 2.6e-13 | 9.3e-13 | 2.2e-10 | 1.6e-9 |
| MTV, leaf springs and walking beams (37 to 40) | 8.2e-12 | 4.0e-12 | 3.4e-10 | 6.5e-10 |
| Kraz with its trailer (42, 43) | 1.8e-12 | 9.7e-13 | 5.1e-11 | 2.9e-10 |

The Cherokee, BMW, G500 and Duro are the weak ones: their solver does not converge to the rounding in 20000 iterations, and the difference is that of the iterations.

| Other fixture | Rows | Largest difference |
|---|---:|---|
| models-wrapper-shapes: shapes of 21 wrappers for every visualization type, contact shapes of 104 chassis cases | 2604 | visual 5.4e-15 m native, 5.3e-15 m Wasm; contact 0 |
| models-wrapper-rigid: spindles with RIGID, RIGID_MESH and TMEASY tires | 224 | 6.4e-16 relative native, 0 Wasm |
| models-truck-wrappers-defaults and -choices | 7 and 89 | equal |
| models-car-wrappers-defaults and -choices | 14 and 85 | equal |
| models-car-wrappers-fixed: SetChassisFixed; the compiled Kraz moves | 15 | Kraz 1.1e-9 m native, 1.4e-9 m Wasm; the others to the rounding of the pose |
| connector-articulated: ChassisConnectorArticulated, 2 × 1000 steps | 45 | native and Wasm: angle 8.9e-12 rad, position 9.2e-12 m, quaternion 3.6e-12, velocity 9.0e-9 m/s, angular velocity 1.0e-8 rad/s |

Planted faults: each of the 15 faults of the last three groups (sign, factor, branch, order) made a test fail: 6 for the MTV and mrole group, 7 for the Kraz and ARTcar group, 2 for the connector.

## Items of the lane text

- `the_braking_window_needs_the_brake_lag` was already in main (rust/tests/wheeled_sync.rs:1125) and passes with 5.4e-9 m/s and 5.1e-7 rad/s, against 5.0e-3 and 0.327 without the lag. There was nothing to port.
- The compiled `mrole_Reduced::Initialize` crashes (issue 370). The default stays and there is no quirk; the reference initializes it through src/tests/rust/models-initialize.h.
- `System` does not detect the contacts of the chassis shapes. `chassis_collision_models` gives them and the caller gives the contacts, as the lead decided.
- `System::checkpoint` and the physics files are unchanged by this branch.

## Reused, replaced, new

- Reused: `VehicleModel` for every wrapper, `WheeledVehicle`, `collision::CollisionModel`, the readers of `vehicle_json`.
- Replaced: the shape table and the test of the MAN wrappers alone (now models-wrapper-shapes); the refusals of wrapper.rs for the options of G500, CityBus, UAZBUS, UAZBUS_SAE, Duro, LMTV, MTV, Kraz and mrole.
- New: `WheeledVehicle::attach_trailer` and `trailer`, wrapper/contact.rs, wrapper/visual.rs, the export `wheeled_sync_trailer`, the JS options of `addVehicleModel`.
- No new bit of `system_set_compiled_quirks`.

## What stays open, and why

- FEDA, 49 rows (FEDA.h 38, FEDA_DoubleWishbone.h 8, FEDA_Vehicle.h 3): the default shocks (damper mode 1) need the ODE springs in System, which core-system-rest adds. The item is not in main. `feda::FedaVehicle` has the modes 2 and 3; the entry of the wrapper is not written for them either.
- HMMWV.h 63, 71 and 149: deformable tires on the wheels of a vehicle; the chassis geometry of the caller; a Pitman arm with a column of shafts in `WheeledVehicle`.
- HMMWV_ANCF4LumpedTire.h 50 and 72, HMMWV_ANCFTire.h 62, HMMWV_ReissnerTire.h 58: JavaScript gives no contact material of the tire.
- Generic_Vehicle.h 81: a powertrain that joins a shaft engine and a simple transmission, or the reverse.
- ChSolidFEATire.h, 7 rows: the tetrahedral tire. ChFEATire.h 53, 79 and 82: the visual shapes of the mesh. ChDeformableTire.h 82 and 87: the checkpoint of a running mesh.
- ChWheelTestRig.h 316 (display shapes) and 378 (no CRM run).
- ChChassis.h 179 `m_name` of ExternalForceTorque: public and written by the constructor, but no C++ code reads it. No accepted reason covers it.

These are later headers of the order of work; the lane stopped at a header boundary for the last gate.

## Differences from the compiled code that have no switch

- The motor of ChassisConnectorArticulated follows a new input one step late in a step without contacts (ChLinkMotorRotationAngle::Update). The port uses the input of the step, and README.md says so.

## C++ defects

File, line and failing input:

- ChMultiLink.cpp:353: `m_mass` counts the upper arm twice and leaves out the lateral arm.
- ChSolidThreeLinkAxle.cpp:161-162: both springs on the left beam; :250: the universal joint along world Y, wrong for a turned vehicle.
- ChBalancer.cpp:58 and 84: the hinge is turned twice, wrong for a turned vehicle.
- Reported mass (GetMass) that is not the mass of the bodies: ChSolidAxle.cpp:432 (no track bar); ChPushPipeAxle.cpp:234 and ChToeBarPushPipeAxle.cpp:376 (no Panhard rod); ChToeBarDeDionAxle.cpp:428 (no Watt links); ChDeDionAxle.cpp:288 (the Watt links twice).
- ChRigidPinnedAxle.cpp:209-211: the cylinder of the pin ends at the origin of the axle frame and not at the pin, wrong for a pin away from it.
- DeDionAxle.cpp:88: the stabilizer location of the file is not read, since the line that reads it is a comment.
- ChWheel.cpp:60-65: the collision family is set before the first shape exists, so rims have the family 0.
- ChRigidTire: the contact cylinder is offset along Z instead of Y.
- LMTV_Vehicle.cpp:65 and MTV_Vehicle.cpp:69: the rear chassis gets no collision type.
- MTV_Vehicle: the spring and shock getters cast the rear axles to ChToeBarLeafspringAxle.
- mrole_Chassis.cpp:97 and Duro_Chassis.cpp:74: boxes for CollisionType::NONE; Kraz_trailer_Chassis: a box for every type.
- Kraz_tractor_Chassis.cpp:39-40: the argument `fixed` is dropped, so Kraz::SetChassisFixed(true) has no effect; Kraz.cpp:93: SetInitWheelAngVel has no effect.
- ChChassis.cpp:294-330: a rear chassis or trailer starts at rest behind a moving vehicle (SetInitFwdVel above 0).
- ChWheeledTrailer.cpp, Synchronize: each axle is synchronized once per wheel.
- mrole.cpp:158, 202, 228, 254: crash in Initialize; mrole_VehicleFull.cpp:168-175 (wheel speeds) and :182-187 (RWD drives the second steered axle); mrole_Vehicle.h:43; the rigid column option is unused.
- Gator.cpp:162-168: null tires for the unsupported types; the custom driveline has no locks.
- G500.cpp:55, CityBus.cpp:55, ARTcar.cpp:52-67: the constructor with a ChSystem sets other defaults or leaves m_rolling_friction_coeff uninitialized; the G500 steering type is unused.
- Sedan_RigidTire.cpp:44: the file sedan/tire.obj does not exist; Sedan_TMsimpleTire.cpp:43 writes sedan.plt.
- UAZBUS: the front brakes stand on the rear axle. ARTcar and BMW rigid tires ignore use_mesh. Six vehicle classes pass the driven axles [1, 1].
- Duro_Vehicle.cpp:150: the rocker pin along world Y. FEDA_Vehicle::SetRideHeight has no effect.
- Collision files with triangles without area: HMMWV, Gator, U401, MAN_10t, Cherokee, FEDA.

Port defects fixed here: `LockCentralDifferential` ignored the number of the clutch; the chassis loads acted in the principal axes; a tire that leaves the terrain kept its lagged force.

## For core-system-rest

The folder spring-ode of this branch holds a compiled reference (spring-ode.csv, spring-ode.sh: 400 steps) and a trial patch that follows it within 7.6e-13 natively. No lane branch holds the patch.
