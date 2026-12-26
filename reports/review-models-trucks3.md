READY: 880a432e4202253d2c69c481c5428777f4e08ece

# Review of rust-models-trucks3

Base: `git diff origin/main...HEAD`. origin/main was merged first (26cd7ddc) and again before the last gate (a96f7b3e, main f4603415 with the FEDA/Generic and robot lanes, 76 commits).

## 1. Defects found and fixed

| Commit | Where | Input and wrong result | Right result |
| --- | --- | --- | --- |
| 423973bb | rust/web/chrono.mjs (createVehicleModels, meshTireJson), rust/src/wasm/vehicle_models.rs | Two doc comments stood above another function; the doc of `vehicle_model_add` had "operation" inside the position list | Each comment above its function |
| e1f9d9f3 | 94 files of rust/audits, rust/PARITY.md | 93 destructor rows were closed by an item "drop" that does not exist; mrole `SetBrakeType` and `CreateVehicle` were closed although `mrole_Reduced` refuses shaft brakes; open rows named no item to wait for | Destructors `n/a: destructor`; the two mrole rows open; each open row names what it waits for |
| 771d7eac | rust/src/wheeled/torsion.rs:40-62, rust/src/wheeled/json.rs:664-733 | No test failed with the layout conditions or the manifest checks removed | 4 unit tests |
| b080477b | rust/src/vehicle_models/truck_vehicle.rs `hardpoints` | Second copy of `SuspensionSpec::hardpoint_locations` (rust/src/axle/logs.rs:286) for the leaf spring axle. Same output, so no failing test is possible | The function of main is used |
| 6fec8570 | rust/tests/models_truck_wrappers.mjs | The memory loop ran only refused calls | 14 raw calls, accepted and refused, 101 rounds, plot name of 1024 (accepted) and 1025 (refused): memory constant, 2,752,512 bytes |
| 233a227d | rust/tests/models_truck_logs.rs, doc of `install` | No test failed with the two Kraz chassis exchanged or the trailer wheel speeds swapped; the doc did not say that C++ starts these wheels at rest | Test and doc |
| ba5f7829 | rust/tests/models_truck_wrappers.mjs | No test failed without the check that a truck belongs to the present world | Test: after `reset` the old truck answers -1 / 0 |

| 0a20c379 | rust/src/wheeled/torsion.rs tests | My test of 771d7eac also changed the "Chassis Index" of the steering, whose reader refused the input, so it did not test the rear chassis; no case had the rear axle before the front one through the pin | Both cases tested |
| 40ec80eb | rust/audits/Duro_Vehicle.h.tsv:9, U401_Vehicle.h.tsv:9, MTV_Vehicle.h.tsv:9; src/tests/rust/models-truck-logs.sh | The rows of `SetInitWheelAngVel` named models_vehicles, which starts every wheel at rest, so the test could not fail | The generator places the compiled Duro_Vehicle and U401_Vehicle with 1, 2, 3 and 4 rad/s; MTV_Vehicle was in the table. The port agrees. With the rear speeds swapped the test fails for each of the three (run) |
| 541ce171 | rust/README.md, rust/PARITY.md, src/tests/rust/models-truck-wrappers.sh | The record of the `mrole_Reduced` crash did not name mrole_VehicleReduced.cpp:75, and no program in the repository showed it | Both records name it; the generator with the argument `crash` calls the unmodified `Initialize` and ends with signal 11 (run) |
| a96f7b3e | rust/src/vehicle_models/tire_output.rs `tire_plots`, `TirePlots`, `MAX_PLOT_NAME`; rust/src/wasm/vehicle_models.rs; rust/web/chrono.mjs `tirePlots(name, directory, partName)` | Main brought `plots::characteristic_plots` with an export of the same name `vehicle_model_tire_plots`: two definitions of one function | The copy of this lane is removed. The table key "File Prefix" is now main's "File Name", written by the generator (run against the compiled classes: all three files equal). JavaScript calls are `tirePlots(name, { directory, part })` |
| 880a432e | rust/audits: 24 rows of ten vehicle headers, rust/README.md | The constructors and `Create` with a chassis collision type were closed, but the descriptions hold `CollisionType::NONE` only, MTV_Vehicle the walking beam only and the mrole vehicles `AWD` only. Main reopened the same rows of the FEDA and Generic models (25f71f26) | Rows open with the reason; README names what is left out |

Most of these repair missing tests, comments or audit rows. No wrong number was found in the ported code.

## 2. Faults planted in a scratch copy

- 44 native faults, one at a time. Caught by the tests of the author: 28. Not caught: 5 and 14 (Kraz speeds, Kraz chassis order), 23, 42 and 29-37 and 40 (torsion layout). 38 and 39: see below.
  Counts: faults 1-4, 6-13, 15-22, 24-28, 41, 43 and 44 caught.
- 5 and 14 fail with the new Kraz test (run). Of 29-40, nine fail with the new unit tests (run): 29, 30, 32, 34, 36-40. 31, 33 and 35 (wheel count of the driveline, steered front axle, anti-roll bar) have no effect: the later installation on the copies refuses the same input with the scene unchanged. They are second guards.
  I first planted 38 and 39 in the walking-beam reader (wheeled/json.rs:664) by mistake. The results are for `TorsionTruckSpec::from_json`; there I ran them only with the new tests, not with the tests of the author.
- 23, the brake default of UAZBUS_SAE: the table has "-" there because the class has no such member. No reference value exists.
- 42, install the tractor of the Kraz directly and not on a copy: no input was found that the tractor accepts and the trailer refuses. The copy is a guard without a test.
- 9 faults in the Wasm exports: 8 caught, 1 (check of the world) not. The new test catches it (run).
- 43 and 44 are caught only by the replays of `mrole_Reduced`.

## 3. Forty closed audit rows

Seed 20261225, `random.sample` of the sorted closed rows of the six folders after the audit fixes (1208 rows). Results: 34 rows broken through the class table, and the named test failed for all 34. By folder, failing rows: duro 1 (Duro_Vehicle SetInitWheelAngVel), uaz 0, mtv 0, mrole 0, unimog 0, kraz 0. The same pattern was in one row each of MTV and U401. All three are repaired (40ec80eb).

The failing row was found by reading its test and then broken. The other 5 rows were checked by reading: Duro() and SetTransmissionType (faults 17-22 and 24 break the same code), mrole_TMeasyTire GenerateCharacteristicPlots (faults 1 and 2), LMTV_Vehicle GetNumberAxles, U401_Vehicle LogHardpointLocations (faults 9-12).

An earlier sample with the same seed, before the audit fixes, contained ~mrole_BrakeShafts: that pattern gave the 93 destructor rows of commit e1f9d9f3.

n/a rows of the six folders: 33 destructors and 8 setters of the collision system type of the author, all valid, and the 93 new destructors.

## 4. Reference tables

Reference build from this commit: Chrono_core and Chrono_vehicle. Each generator compiles the model sources of src/chrono_models. Byte comparison with the committed files:

- models-trucks (existing, proves the build): 4 files equal.
- models-truck-logs: 7 files equal, with trucks-vehicles.tsv. After 40ec80eb the only change is two added rows of models-truck-placement.csv.
- models-truck-wrappers: 4 files equal.
- models-tire-output: 3 files equal, with trucks-visual.tsv.

## 5. The reference of mrole_Reduced

- The crash is real. A program with the unmodified class, `SetTireType(TMEASY)` and `Initialize()` ends with signal 11 (exit 139). Cause: mrole.cpp:158, 202, 228 and 254 put tires on the axles 2 and 3; mrole_VehicleReduced.cpp:75 makes two axles. Recorded in rust/README.md and rust/PARITY.md.
- Three changes against `mrole::Initialize`, each read in the C++ text: tires on the two real axles; `coll_boxes.clear()` (mrole_Chassis.cpp:97-98 adds boxes for NONE); update of the load container after `Synchronize`, because ChLoad.cpp:35-45 computes the drag in `Update` at the end of the step before, so without it the drag is one step late. All vehicle, tire and powertrain classes are the compiled ones, so the reference proves `Synchronize` and `Advance` of the port, not a call of the compiled `Initialize`.
- There is no `compiled_quirks` result for a crash; LEAD.md accepts this. The port returns a vehicle with four tires.
- Torque error, 1.3e-7 and 1.9e-7 N·m, bound 7e-7:
  - The compiled run with 8192 iterations is equal to the one with 4096 in every value of run.csv. The reference has converged.
  - The compiled run with 1024 or 2048 iterations differs from it by 1.9e-7 and 1.3e-7 N·m (free runs, the error adds up over the whole run).
  - Error of the port against the committed reference, case 1, by its number of sweeps: 64: 78 N·m; 256: 0.0085; 1024, 2048 and 4096: 1.88e-7. So the setting reaches the solver, and the port has converged at 1024.
  - The port against the reference made with 1024 compiled iterations: 7.0e-8. Two converged references give 0.7e-7 and 1.9e-7, so the rest is the noise floor of the two solvers, not missing sweeps.
  - The output torque is a reaction: speed difference × inertia / time step. That this division makes the torque the least exact column is my inference, not a measurement.
  - The bound did not change when the measured error grew from 1.3e-7 to 1.9e-7 (bed1228c). It is 3.7 times the error. The bounds stand beside measured errors, so they were chosen with the errors known.
  - `set_bb_contact_settings` refuses 8192 sweeps (the assertion of the test failed on it), so the port was not run above 4096.

## 6. C++ defects, each read in the C++ text

| Place | Input | Result |
| --- | --- | --- |
| mrole.cpp:158, 202, 228, 254; mrole_VehicleReduced.cpp:75 | `mrole_Reduced`, TMeasy, `Initialize()` | Tires on axles 2 and 3 of two; segmentation fault (run) |
| mrole_Chassis.cpp:97-98, Duro_Chassis.cpp:74-75 | `CollisionType::NONE` | `default:` stands before PRIMITIVES: contact boxes are added |
| UAZBUS_Vehicle.cpp:89-96 | any vehicle | Front brakes on the rear axle |
| UAZBUS_Vehicle.cpp:127-128, UAZBUS_SAEVehicle.cpp:105-107, U401_Vehicle.cpp:125-126, Duro_Vehicle.cpp:255-256, LMTV_Vehicle.cpp:142-145 | any 4WD vehicle | Both differentials drive axle 1 |
| UAZBUS_SAEVehicle.cpp:86 | `Initialize`, then `GetMass()` | The base method is not called; the mass is 0 |
| LMTV.cpp:109-111, MTV.cpp:109-111 | engine SIMPLE, any transmission type | Always the simple transmission |
| LMTV.cpp:169-175, MTV.cpp:176-182, mrole.cpp:330-336 | a tire type that the switch does not handle, such as ANCF | No tire is made, then `GetTire()->SetCollisionType` on null |
| mrole_VehicleFull.cpp:79-81 | another steering type | No effect |
| mrole_VehicleFull.cpp:96-97 | any vehicle | Both wheels have the name Wheel_FR2 |
| Duro.cpp:38, 58, 106-107, 125 | the default engine type SIMPLE_MAP | The engine line is a comment: no powertrain |
| Kraz.h:55, Kraz.cpp:47, 63 | `SetInitWheelAngVel({1, 2, 3, 4})` | The value is stored and never used |
| LMTV_Vehicle.h:53 | `GetWheelbase()` | 3.8 m, axles 3.9 m apart |
| Duro_Vehicle.h:53 | `GetWheelbase()` | 2.3 m, axles 3.88 m apart |
| U401_Vehicle.h:53 | `GetWheelbase()` | 2.3 m, axles 1.72 m apart |
| mrole_Vehicle.h:45 | `GetWheelbase()` of `mrole_VehicleReduced` | 4.225 m, axles 3.378 m apart |
| ChToeBarDeDionAxle.cpp:50, ChToeBarLeafspringAxle.cpp:50, ChToeBarPushPipeAxle.cpp:41 | `LogHardpointLocations` | The names of the tie rod, spindle and knuckle points are shifted by one |
| ChToeBarDeDionAxle.cpp:523-530 | `DebugLog(OUT_CONSTRAINTS)` | Reads the fourth violation of a joint that has three |
| Spring and shock getters of UAZBUS, UAZBUS_SAE, LMTV and MTV vehicles | axle 1 | Casts the axle to the class of the front axle: undefined behaviour |
| Kraz_tractor.cpp:182-212 | `DebugLog` | Wrong units in the log |
| ChTMeasyTire.cpp:483 | `GenerateCharacteristicPlots` | Empty file |
| ChTMsimpleTire.cpp:395 | `GenerateCharacteristicPlots` | A quote stays open |

The result of each line except the first comes from the C++ text or from the generated tables, not from a separate failing program.

Default and quirk: point names and plot files have `compiled_quirks` and a test of both. The other defects are in the class descriptions or in code that the port does not have.

Not checked: the chassis tail contact at 0.315 s that a comment of the generator names.

## 7. Duplicate work

Removed with the merge of main: the plot files (a96f7b3e). Kept: `truck_vehicle::DebugLog` beside `cars::CarLog` of main. The one of main serves two axles and one steering, this one any number of both with the choice of `DebugLog(what)`; both call `Axle::constraint_violations` and `Subsystem::constraint_violations`.

With open branches (rust-models-man, rust-models-cars3), for the lane that merges second:

- `characteristic_plot` of both (vehicle_models.rs:419-433 and :415-429) repeats `plots::characteristic_plots` of main.
- rust/src/vehicle_models/truck_vehicle.rs `point_groups`: the extended `hardpoint_locations` of rust-models-man (axle/logs.rs:282-430). For KNUCKLE_DRL that branch gives the raw y; this lane mirrors with the absolute value as ChToeBarDeDionAxle.cpp:102-104. After both merges the entries for the toe-bar leaf, double wishbone and solid three-link templates are unused and can go; the De Dion, push-pipe and SAE entries belong in `hardpoint_locations`.
- `ViolationBlock`: wheeled/report.rs:11 of both.

## 8. Defects for other lanes

- rust-models-man, wheeled/sync.rs: the compiled rack moves by the steering of the step before; the port uses the present input. Input: a steering ramp. The replay test feeds the late input.
- rust-models-man: the compiled aerodynamic drag uses the speed one step before; the port uses the present speed. Input: 20 m/s, drag 0.5 × 5 m² × 1.2 kg/m³.
- No lane known: about 57 destructor rows outside the six folders still name "drop … Automatic cleanup" (ChANCFTire.h, ChAntirollBar.h, ChArchiveBinary.h, ChElement*.h). They need `missing — n/a: destructor`.
- In Kraz.h and MTV.h, the open setter rows say that `VehicleModel` stores the value. It cannot be constructed for these two classes yet; they wait for a WRAPPERS entry first.
- rust/audits/HMMWV_VehicleFull.h.tsv and HMMWV_VehicleReduced.h.tsv: the constructors with a chassis collision type are closed as "Partial". Main keeps the same rows of FEDA_Vehicle open. The author of these audits must reopen them.

## 9. Wrong claims of the author

- models_vehicles as the test of `SetInitWheelAngVel` for Duro, U401 and MTV.
- "drop" as the Rust item of 93 destructors.
- `SetBrakeType` and `CreateVehicle` of mrole closed.
- The memory test measured refused calls only.

## 10. Rows that stay open

Rows of the eight wrapper headers: before the lane 390, after the author 199, now 201 (two mrole rows reopened). With the vehicle and chassis headers that the lane changed: 395 on main, 230 now, since 24 vehicle rows (880a432e) and 5 chassis rows (by main, 1fc66ef6) wait for the chassis contact shapes.

- uaz 49: UAZBUS 25, UAZBUS_SAE 24. 14 each wait for ChBrakeShafts and the simple-map powertrain in the two-axle step.
- mtv 59: LMTV 26 (14 wait for the torsion chassis in the step), MTV 33 (7 for a WRAPPERS entry, 13 for the step of three axles with leaf springs on beams).
- mrole 20: 5 wait for the step of four axles; SetDriveType, SetBrakeType, CreateVehicle and SetRigidSteeringColumn for descriptions of those variants.
- unimog 25: 14 wait for ChBrakeShafts and the simple-map powertrain.
- duro 25: 14 wait for ChBrakeShafts.
- kraz 23: 2 wait for a WRAPPERS entry, 11 for the step of a tractor with a trailer.
- In each wrapper the rest waits for: SMC in the vehicle step, chassis contact shapes, tire collision types, initial wheel speeds, tire step size, brake locking (not in UAZBUS_SAE and Kraz), and a visualization type per subsystem (5 to 7 rows).

## 11. What I did not read or run

- The class tables (trucks-vehicles.tsv, trucks-visual.tsv) were regenerated and compared, not read line by line.
- Fault 42 and the three second guards 31, 33 and 35 have no test that fails.
- Five of the 40 sampled rows were read only (section 3).
- The generators of older lanes (models-leafsprings, models-parts and others) that some sampled rows name were not run.
- No `compiled_quirks` for the crash of `mrole_Reduced`, and no comparison with a compiled `Initialize` of it: that is not possible without a change of the C++ code.
- The CI steps for the Python and C# bindings, the browser test and the three YAML steps were not run as separate steps. The YAML suites run inside check-wasm.sh.
- The portable job of CI runs the test suite in the packed source tree. I ran `rust/check-portable.sh` from the clone, as asked, and not from the packed archive.
- The native and the Wasm half of the gate ran at the same time, on one Linux machine with Node.js 22.

## 12. Last gate


All steps ran on 880a432e4202253d2c69c481c5428777f4e08ece, which contains origin/main f4603415. Main was merged one time at the start of this gate.

| Step | Result |
| --- | --- |
| cargo fmt --check | exit 0 |
| cargo doc --locked --no-deps, warnings denied | exit 0 |
| cargo clippy --locked --all-targets, warnings denied | exit 0 |
| cargo test --locked --no-fail-fast | exit 0: 1123 result lines, 7056 passed, 0 failed, 1 ignored (doctest of rust/src/lib.rs, not of this lane) |
| cargo clippy, wasm32-unknown-unknown, warnings denied | exit 0 |
| node rust/check-parity.mjs | exit 0: 2460 open, 4494 not applicable, 24155 closed |
| sh rust/package.sh --runtime | exit 0 |
| sh rust/check-wasm.sh dist-runtime | exit 0 |
| Checkpoint and grain exchange (5 commands, needed by the next step) | exit 0 each |
| "Prepare standalone package" (192 commands) | exit 0 each |
| sh rust/check-portable.sh | exit 0 |

The gate before it, on 541ce171, passed but for `node resume.mjs ../target/replay.bin`: the script does not overwrite, and the file of an earlier gate was in target/. The files are now deleted before the gate; no code changed for this.
