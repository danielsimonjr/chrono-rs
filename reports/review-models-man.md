READY: a136bc85c0b26da25364d35ec7374e0c850e0ab0


# Review of the lane models-man

Branch `rust-models-man`. The reviewed state of the author is 6db428b93a. Main (7e74325c96) is merged.

## Defects fixed

| Place | Input | Wrong | Right | Commit |
| --- | --- | --- | --- | --- |
| rust/src/wasm.rs `install_world`, rust/src/wasm/wheeled_sync.rs `install` (older than the lane, on main also) | vehicle, `reset`, vehicle again in one Wasm module, by the raw exports. `createShaftCoupledSystem` of chrono.mjs hides `reset`, so its users do not meet this | The new vehicle was joined to the shafts and couplings of the old one. MAN_5t after MAN_5t: speed 4.997950 m/s after 20 steps. MAN_5t after MAN_7t: `wheeled_sync_advance` returns 0. `model_car_add` has the same defect. 900 vehicles in turn: 3.0 to 29.2 MiB | The motion of a new module, bit for bit (4.996793 m/s); 200 vehicles in turn stay at one memory size. My first repair (c4576ef874) also dropped the vehicle that `checkpoint_load` continues, so a checkpoint could not be restored after a reset, which main can. a136bc85c0 corrects this, and the test covers it | c4576ef874, a136bc85c0 |
| rust/src/wheeled/sync.rs | steering or drag in a system without contacts, compiled quirks | input of the same step | input of the step before (ChSystem.cpp:1661-1672, ChChassis.cpp:274-288, ChRackPinion::Synchronize). New switches `set_steering_lag` and `set_load_lag`; the compiled quirks of the wrapper set all four lags. New C++ table wheeled-input-lag, 62 rows, largest error 5.2e-10, bound 1e-9 | 26251e3827 |
| rust/tests/models_man_visual.mjs | a rigid tire with another inertia, friction or vehicle mass | the Wasm replay passed | it compares every column; new `world.material(body)`. Each column was changed once and the test failed. The old axis check also missed a small tilt | caf58d06a0 |
| rust/src/vehicle_models, `characteristic_plot` | - | a second implementation of the tire plot files | one implementation, `plots::characteristic_plots` | 0d829b6d05 |
| rust/audits/MAN_5t.h.tsv, MAN_7t.h.tsv, MAN_10t.h.tsv, `SetTireType` | RIGID_MESH | closed, but the wrapper refuses this value | open (3 rows) | 95281e3970 |
| rust/src/vehicle_models/man.rs, doc of the driveline | - | wrong axles for the 4WD driveline of the MAN_7t | axles 0 and 1 (MAN_7t_Vehicle.cpp:158-161) | bb03f41fff |
| rust/src/wheeled/sync.rs:270 and README.md, doc of `install_spinning` | a start with wheel speeds, default behaviour | said that the powertrain shafts take the speeds of the axle shafts | the powertrain and brake shafts start at rest with and without the quirks; only the driveline shafts take these speeds | 1ef3f7841b, 9928869be8 |

## The errors of the wrapper replay

The cause is the solver, which stops at 4096 iterations. I built the C++ generator with 65,536 iterations in the 20-step windows and gave the port the same number in a scratch copy. MAN_5t (variant 0), the largest error over eight of its nine windows (from steps 0, 295, 550, 790, 1140, 1190, 1290 and 1350):

| Iterations | Position m | Speed m/s | Wheels rad/s | Driveshaft N·m |
| --- | ---: | ---: | ---: | ---: |
| 4096 | 4.0e-7 | 9.8e-5 | 1.8e-2 | 0.87 |
| 65,536 | 2.8e-12 | 1.3e-10 | 2.9e-8 | 5.2e-7 |

MAN_10t with eight driven wheels (variant 4), the windows from steps 0, 295, 550, 1140 and 1290: at most 1.3e-14 m and 1.5e-12 rad/s at the wheels. The limit of the port is 4096 (physics.rs:2317), so the converged tables are not in the tests. No bound was changed.

## Two-axle vehicles keep their bits

`WheeledVehicle::advance` printed a hash of all body and shaft states in a tree of main and in a tree of this branch, both with the tests of main (models_two_axle.rs from the branch, since `fit_tires` takes a slice now). 12 test files, 11 of them with steps of this function, 37,496 steps, no difference. rust/src/wheeled/sync.rs of that tree has the code of 26251e3827; it differs from the final file in comments and line breaks only. The later change of `install_world` acts on a reset only.

## Can the tests fail

I broke 38 places in the functions of the lane, one at a time (a scratch copy, one switch for each place).

- No test failed for 7 of them: the saved driveshaft speed of the analytical driveline, the refusal of `lock_axle_differential` on it, its `Disconnect`, the wheel offset and the outer wheels of twin wheels on further axles, `SetWheelCollide` beyond the second axle, and `start_as_compiled` without its loop over the shafts. For the first 6 there are new tests (966d5c3114), and each of them fails on its broken place.
- The seventh is no fault: the shafts of the powertrain and of the shaft brakes have the speed zero already, so the loop in rust/src/wheeled/sync.rs `start_as_compiled` changes nothing. The doc said that the powertrain shafts turn without the quirks. That was false and is corrected.
- The switch that turns the visualization quirk of the suspensions changes nothing for the wrappers: it acts on pinned and De Dion axles only, and no wrapper has one.
- Each of the other 30 places fails at least one test. The quick tests missed many of them; the replays, wheeled_chassis_loads, models_wrapper and wheeled_input_lag found them.
- Rows of the tables: 60 of 576 rows of man.tsv and man-vehicles.tsv, chosen at random. 58 are caught. Two are not: the `Name` of MAN_5t_Solid3LinkAxle and of MAN_7t_Solid3LinkAxle. No C++ table holds these names. No test was added.

## Audit rows

Sample of 40 closed rows, `random.seed(20261226)`: 26 of the MAN folders, 14 of the others. Every Rust item and JavaScript item exists. No row of the sample failed; the 3 SetTireType rows were found outside of it. 11 of the 38 broken places are functions of sampled rows, and the data rows of the classes were broken with the table rows above. I did not map 15 breaks to 15 rows one by one, so there is no failing count by folder. All n/a rows of the MAN files are destructors or `SetCollisionSystemType` (replaced back-end): valid.

| Folder | Open on main | Open now |
| --- | ---: | ---: |
| man | 128 | 9 |
| man/suspension | 114 | 0 |
| man/tire | 8 | 0 |
| artcar | 61 | 32 |
| bmw | 65 | 32 |
| citybus | 46 | 30 |
| gator | 55 | 33 |
| gclass | 60 | 35 |
| hmmwv | 28 | 14 |
| hmmwv/tire | 21 | 4 |
| jeep | 50 | 33 |
| sedan | 66 | 38 |

The open rows of the MAN folders:

- `SetChassisCollisionType` (MAN_5t.h:59, MAN_7t.h:59, MAN_10t.h:60) and the constructors of the three chassis classes (line 39): wait for several offset contact shapes and convex hulls on one body of `physics::System`.
- `SetTireType` (MAN_5t.h:64, MAN_7t.h:65, MAN_10t.h:66): waits for a tire description that names MAN_tire_collision_mesh.obj with a margin of 5 mm (MAN_RigidTire.cpp:38-42) and for the mesh text. `rust-models-trucks3` has `mesh_tire_json` in rust/src/vehicle_models/tire_output.rs.

The open rows of the other folders are the wrapper classes, which other lanes port.

## Tables

I built Chrono again and ran each generator. These files are equal to the committed ones, byte for byte: models-man-{debug-log, hardpoints, suspensions-forces, suspensions, vehicles, rigid, visual, wrapper}.csv, models-cars3-{vehicles, visual}.csv, models-cars3-plots.txt, suspension-logs.csv, suspension-queries.csv, man.tsv, man-vehicles.tsv, man-visual.tsv, cars3-vehicles.tsv, cars3-visual.tsv.

## Bad input to the Wasm exports

About 30,000 random calls of the 12 new or changed exports with limit values, NaN and infinity, without a vehicle and with four vehicles, then a step: no trap, at most 3.0 MiB. An input of 10 MB: refused, 13.3 MiB. The spindle and suspension exports accept the axles 0 to 3 of the MAN_10t and refuse 4 and more. 43 refused calls with a MAN_10t in the world leave its checkpoint equal, byte for byte. The tire plots take a directory and a part name of 1024 bytes and refuse 1025.

## C++ defects, each read in the source

- ChSystem.cpp:1661-1672: inputs act one step late in a system without contacts.
- MAN_7t_Vehicle.cpp:195, MAN_10t_Vehicle.cpp:217: DebugLog writes axles 0 and 1 only and calls axle 1 "Rear".
- mrole_Chassis.cpp:97, Duro_Chassis.cpp:74: NONE falls under `default` and makes contact boxes.
- MAN_5t.cpp:243, MAN_7t.cpp:262, MAN_10t.cpp:281: null tire for a type without a case (FIALA).
- MAN_TMsimpleTire.cpp:69: no separator in the plot path.
- ChTMeasyTire.cpp:483: WritePlots writes an empty file.
- ChTire.cpp:40: tire step of 1 ms at each system step.
- ChSolidThreeLinkAxle.cpp:352, ChSolidBellcrankThreeLinkAxle.cpp:510: RemoveVisualizationAssets leaves shapes.
- ChSimpleDrivelineXWD.cpp:137: Disconnect keeps the last loads.
- Sedan_Vehicle.cpp:130, BMW_E90_Vehicle.cpp:159, G500_Vehicle.cpp:138 and 173, Gator_Vehicle.cpp:141, CityBus_Vehicle.cpp:138: wrong casts.
- G500_Vehicle.cpp:127-128: the driveline gets axle 1 twice. The author did not list it, but the port has both results.
- ChSingleWishbone.cpp:145-147: axes that are not unit vectors.

## Wrong or incomplete claims of the author

- "6 open rows": 9, see `SetTireType`.
- The lag of the rack and of the drag was "neither checked nor fixed": it is real and is now ported.
- The list of C++ defects has neither the G500 driveline nor the wrong casts nor the axes of ChSingleWishbone.
- The cause of the replay errors was stated but not proven. It is right.

## Defects for other lanes

- rust/audits/HMMWV.h.tsv:12 `SetTireType` (cars lane): closed, but RIGID_MESH is refused by rust/src/vehicle_models/wrapper.rs. Right: open, or build it.
- rust/audits/U401.h.tsv:12 and the other rows of U401 that say "refuses to Initialize U401" (trucks3 lane): the shared wrapper builds U401 now, so the text is false. Duro is still refused, but for its roll stabilizer, not for its shaft brakes (Duro.h.tsv:12).
- trucks3 lane: when it builds the contact shapes of Duro and mrole, `CollisionType::NONE` needs a compiled quirk for the boxes.

## Merge conflicts

Measured with `git merge-tree` against the present heads.

- `rust-models-cars3` (3cbe623108): PARITY.md, README.md, audits/HMMWV.h.tsv, audits/README.md, axle/logs.rs, steering/report.rs, vehicle_models.rs, vehicle_models/plots.rs, vehicle_models/wrapper.rs, wasm/vehicle_models.rs, tests models_cars2.rs, models_cars3_visual.mjs, models_trucks.{rs,mjs}, models_wrapper.mjs, suspension_queries.{rs,mjs}, web/chrono.mjs, src/tests/rust/models-cars3-visual.sh. The cause is the shared commit 6d28d22585 and later edits on both sides. Keep `plots::characteristic_plots`.
- `rust-models-trucks3` (d96c075991): PARITY.md, audits/README.md, vehicle_models.rs, vehicle_models/plots.rs, vehicle_models/trucks.rs, vehicle_models/wrapper.rs, wasm/vehicle_models.rs, wheeled/json.rs, web/chrono.mjs.

## Not ported

Chassis contact shapes; RIGID_MESH tires; deformable tires.

## Main moved during the gate

Main is at 91857821ea now (pull request 394, trucks3). It was 7e74325c96 when the gate started, so it is not merged again. `git merge-tree` gives the nine files that the section "Merge conflicts" names for trucks3. How to solve them:

- vehicle_models.rs: keep the tables of both sides. `TABLES` had 30 entries at the merge base; this branch adds 5 and main adds 2 others, so it has 37. The number of names in the test was 398, this branch adds 29 and main adds 6: 433 if no name is in both. The test shows the count.
- vehicle_models/trucks.rs: keep the 7 wrappers of main. Its doc says that `WheeledVehicle` has neither shaft brakes nor four axles; this branch adds both, so the refusals of U401, UAZBUS, UAZBUS_SAE and mrole_Full must be tried again.
- vehicle_models/wrapper.rs: the transmission needs both `man::own_transmission` and `trucks::own_transmission`; the tire needs `operation.tire_class`; drop the `VehicleSpec::from_json` refusal of main, since `install` of this branch reads the other kinds.
- wasm/vehicle_models.rs and web/chrono.mjs: keep the exports of both sides and both option lists (`operation` of main; `contact`, `tireCollision` and `quirks` of this branch).
- wheeled/json.rs: keep both.
- PARITY.md and audits/README.md: take both rows, then `node rust/check-parity.mjs --write`.

## Edits outside the files of the lane

- rust/src/wasm.rs, `install_world`: one new line, `wheeled_sync::leave_world();`. rust-system-mesh, rust-vehicle-tracked2 and rust-vehicle-cosim change other lines of this file.
- rust/src/wasm/assembly.rs: new export `body_material_state`. rust/src/drive.rs: `forget_rack_input`.
- rust/src/physics.rs: not changed by this review.

## Last gate

All on a136bc85c0 if not stated.

| Step | Result |
| --- | --- |
| `cargo fmt --check` | passes |
| `cargo doc` with `-D warnings` | passes |
| `cargo clippy --all-targets` with `-D warnings` | passes |
| `cargo test --locked --no-fail-fast` | 1140 of 1140 test files, the library tests and the doc tests pass, not in one command: see below |
| clippy for wasm32 | passes |
| `sh rust/package.sh --runtime` | passes |
| `sh rust/check-wasm.sh dist-runtime` | passes, every file of the loop |
| Step "checkpoint exchange" | passes |
| Step "Prepare standalone package" | passes |
| `bash rust/check-portable.sh` | passes |

How the whole test suite ran:

- `cargo test --locked --no-fail-fast` ran the library tests and 820 test files, then I stopped it. The same built executables ran at the same time from the end of the list, 322 files, one process each. Every file of the list has a result in at least one of the two. The one that cargo ran when I stopped it had passed in the other.
- That build is older than the last three commits. They change README.md, comments of sync.rs and models_man_wrapper.rs, a Wasm test, and rust/src/wasm/wheeled_sync.rs, which a native build does not compile. models_man_wrapper and the doc tests ran again on a136bc85c0.
- A first run of `check-wasm.sh` on 9928869be8 failed in models_man_wrapper.mjs. I had added the restore test to the working tree while it ran on the build before the repair. The row above is a new run on the repaired build.

## Not read or not run

- 516 of the 576 table rows of man.tsv and man-vehicles.tsv were not broken one by one. Their generators give equal files.
- Seven of the nine wrapper variants, the window from step 95 of variant 0 and four windows of variant 4 were not run with converged solvers.
- The claims of README.md and PARITY.md were compared with the code where this lane or this review changed them. The rest was not read.
- The audit rows of the car folders were sampled (14 rows), not read in full.
- The input of the plots export was tried at its limits only, not at random.
- The conflicts with other branches were measured, not solved. The gate did not run on a merge with main at 91857821ea.
