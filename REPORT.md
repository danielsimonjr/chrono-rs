READY: adad11c3841abcaa4765c3700b1e933197c965a2

# models-trucks3

Branch `rust-models-trucks3`. main up to 9b06b9028 (pull request 387) is merged in, and the gates below ran on that commit. main moved on during the gate: rust-fea-rest3 (388) and rust-fsi-rest2 (389) are not merged. A trial merge with main at 73970e74b conflicts only in the generated counts of rust/PARITY.md and rust/audits/README.md: keep either side and run `node rust/check-parity.mjs --write`.

## Last gate, on adad11c38

| Step | Result |
|---|---|
| 1 `cargo fmt --check` | 0 |
| 2 `cargo doc`, warnings denied | 0 |
| 3 clippy, all targets | 0 |
| 4 `cargo test --locked --no-fail-fast` | 0: 1104 binaries, 6900 passed, 0 failed, 1 ignored |
| 5 clippy, wasm32 | 0 |
| 6 `package.sh --runtime`, `check-wasm.sh dist-runtime` (web/test.mjs, boundary fuzz, all Wasm suites) | 0, 0 |
| 7 "Prepare standalone package" of rust.yml | 0 |
| 8 `check-portable.sh` | 0 |

Step 7 stopped once at `EEXIST ../integrators.bin`: the clone still held the output files of an earlier run of the same step. They were moved out and the whole step ran again on the same commit.

## Rows

Open rows of the lane: 390 before, 199 after (uaz 98 → 49, mtv 95 → 59, mrole 69 → 18, unimog 48 → 25, duro 46 → 25, kraz 34 → 23). Every row that is still open is in one of the eight wrapper headers (UAZBUS.h, UAZBUS_SAE.h, LMTV.h, MTV.h, mrole.h, U401.h, Duro.h, Kraz.h). The headers of the vehicle classes and of the parts have none.

## Classes ported

| Classes | Fixtures | Samples | Largest error, native | Largest error, Wasm |
|---|---|---|---|---|
| Truck tire classes: shapes, tire files with full parameters, plots | models-tire-output, models-tire-plots | 403 rows, 12 plot files | 0 | 0 |
| UAZBUS_Vehicle, UAZBUS_SAEVehicle, LMTV_Vehicle, MTV_Vehicle (walking beam), Duro_Vehicle, U401_Vehicle, mrole_VehicleFull, Kraz_tractor: installation, hardpoint log, debug log | models-truck-{hardpoints, placement, queries, violations, links, springs} | 181, 7, 40, 130 and 8 rows, one text | 4.4e-16 m, 1.1e-10 N, violations 2.7e-15, rack 7.2e-6 m | 1.3e-15 m, 1.1e-10 N, violations 4.4e-16, rack 7.2e-6 m |
| Wrapper constructors of UAZBUS, UAZBUS_SAE, LMTV, mrole_Full, mrole_Reduced | models-truck-wrappers-defaults | 5 × 24 | 0 | 0 |
| Classes that UAZBUS, UAZBUS_SAE, LMTV and mrole_Full choose | models-truck-wrappers-choices | 72 × 15 | 0 | 0 |
| mrole_Reduced stepped, 20 windows of 20 steps with throttle, steering and braking | models-truck-wrappers-{run,states}, case 0 | 21 rows | 1.2e-13 m, 3.1e-12 m/s, 5.5e-10 rad/s, 1.3e-7 N·m | 2.1e-13 m, 5.9e-12 m/s, 1.0e-9 rad/s, 1.3e-7 N·m |
| the same from 20 m/s with drag and two locked differentials, 8 windows | case 1 | 9 rows | 2.0e-14 m, 1.1e-12 m/s, 2.8e-11 rad/s, 1.9e-7 N·m | 1.6e-14 m, 4.6e-13 m/s, 1.0e-10 rad/s, 1.9e-7 N·m |
| the same with a fixed chassis, 8 windows | case 2 | 9 rows | 0 m, 8.4e-12 rad/s, 1.6e-9 N·m | 0 m, 4.4e-12 rad/s, 1.6e-9 N·m |

The windows restart from the compiled state, with 4096 solver sweeps on both sides. Case 1 can tell: without either lock the spindle speeds miss by 0.05 rad/s or more, without the drag the speed misses by 3.5e-4 m/s.

The mrole_Reduced reference is not a run of the compiled wrapper, which crashes (first defect below). The generator takes the steps of `mrole::Initialize` one by one, with three changes: tires on the two axles that exist, no contact boxes on the chassis, and the drag load updated after `Synchronize`, so that it is not one step late. `Initialize`, `Synchronize` and `Advance` of mrole.h stay open, because mrole_Full does not step.

## C++ defects

- mrole.cpp:158, 202, 228, 254: `mrole::Initialize` puts tires on axles 2 and 3; `mrole_VehicleReduced` has two axles (mrole_VehicleReduced.cpp:75). Input: `mrole_Reduced m; m.Initialize();` → segmentation fault for every tire type. The port puts four tires on the two axles. UNDECIDED, for the lead: there is no compiled result to give under `compiled_quirks`, so the port has no quirk here. If the rule is that a crash is refused under the quirk, that is still to be added.
- mrole_Chassis.cpp:97-98 and Duro_Chassis.cpp:74-75: `default:` stands on `case PRIMITIVES`, so `CollisionType::NONE` creates the contact boxes. Input: mrole_Reduced at z = 0.64 m on flat ground → the chassis tail touches the ground at 0.315 s. Right result: no contact. The port has no chassis contact shapes, so it has no quirk for it. Compiled references of the Duro with a low chassis may hold such contacts.
- UAZBUS_Vehicle.cpp:89-96: front brakes on the rear axle; UAZBUS_Vehicle.cpp:127, UAZBUS_SAEVehicle.cpp:105-107, Duro_Vehicle.cpp:255, U401_Vehicle.cpp:125, LMTV_Vehicle.cpp:142-145: driven axles [1, 1]. Documented by default, compiled in `compiled_json`.
- UAZBUS_SAE.h has no SetEngineType, SetTransmissionType, SetBrakeType or EnableBrakeLocking. UAZBUS_SAEVehicle::Initialize does not call the base Initialize, and GetMass gives 0.
- LMTV.cpp, MTV.cpp, mrole.cpp: a tire type without a case leaves the wheels without tires, and Initialize then calls a null tire. The port refuses the type.
- LMTV.cpp:109-112: the simple engine brings its own transmission, whatever SetTransmissionType says. Ported as compiled.
- mrole_VehicleFull.cpp:79-81: SetSteeringType and SetRigidSteeringColumn have no effect. Two wheels share the name "Wheel_FR2".
- Duro.cpp:38-39: the default Duro has no powertrain. Kraz.cpp: SetInitWheelAngVel has no effect. LMTV_Vehicle: the wheelbase getter gives 3.8 m, the axle distance is 3.9 m.
- Rear axle getters with a wrong static cast: UAZBUS_Vehicle.cpp:138-173, UAZBUS_SAEVehicle.cpp:112-147, Duro_Vehicle.cpp:269-289, U401_Vehicle.cpp:135-158, LMTV_Vehicle.cpp:153-175, MTV_Vehicle.cpp:179-202.
- Toe-bar axles (ChToeBarLeafspringAxle, ChToeBarPushPipeAxle, ChToeBarDeDionAxle, ChSAEToeBarLeafspringAxle): the point names of the hardpoint log are shifted. ChToeBarDeDionAxle.cpp:523-530 reads C(3) of a joint with three constraints, memory past the vector.
- Kraz_tractor.cpp:182-212: the log labels say inch and lbf, the values are SI.
- ChTMeasyTire.cpp:483: empty plots. ChTMsimpleTire.cpp:395: open quotes in the plot script.

## Defects for other lanes

- One-step lag of the rack: `ChRackPinion::Synchronize` sets a ChFunctionConst that the actuator reads at its next Update. In a system without contacts the rack of the compiled vehicle therefore follows the steering input of the step before. `wheeled::WheeledVehicle` applies the input at once and has no switch for it, unlike `set_brake_lag` and `set_powertrain_lag`. Input: first steering step of models-truck-wrappers-run → rack speed 0.61 m/s in the port, 0 compiled; with the input of the step before the difference is 2e-11 m/s. The test passes the late input itself. Owner of rust/src/wheeled/sync.rs: models-man. The 7.5e-4 m of HMMWV_Reduced in tests/models_wrapper.rs may have the same cause; not checked.

- The same lag of the aerodynamic drag: `ChChassis::Synchronize` stores the force and `ChLoadBase::Update` evaluates it after the step. From 20 m/s the compiled vehicle is 2.3e-8 m and 1.2e-6 m/s away from the port after 20 steps; with the load updated after `Synchronize`, 3.3e-15 m. `WheeledVehicle` has no switch for it.

## What remains and why

- Duro, U401, UAZBUS_SAE, default UAZBUS: ChBrakeShafts in the two-axle step (models-cars3). UAZBUS, UAZBUS_SAE and U401 also need the simple-map powertrain (models-man).
- mrole_Full, MTV, Kraz: the step of 3 and 4 axles (models-man). MTV with leaf springs, its default, also needs a leaf spring axle that hangs on the subchassis beams: `LeafSpec` has none. MTV and Kraz have no entry in `WRAPPERS`.
- LMTV: the torsion chassis in the step.
- All: chassis contact shapes, SMC, tire collision type, tire step size, initial wheel speeds, brake locking and the visualization setters are refused or have no option in `VehicleModel`.
- mrole: SetDriveType other than the default (no description), SetRigidSteeringColumn (no option), mrole_VehicleReduced with shaft brakes (no description).

## Reused, new, removed

- Reused: `VehicleModel`, `ModelClasses`, `ModelOptions`, `restart_from`, `set_brake_lag`, `set_powertrain_lag`, `compiled_json`.
- New: `truck_vehicle`, `tire_output`, five entries of `trucks::WRAPPERS`, `TireOperation`, `own_transmission`, `VehicleModel::select_operation`, `VehicleModel::max_tire_speed`, the export `vehicle_model_parts`, and in JavaScript `vehicleModelParts`, `truckHardpoints`, `addTruckVehicle` and the option `operation`.
- Removed: nothing.
- Memory: 64 trucks in one world (the limit, `Kraz` with its trailer, the largest) take 40,763,392 bytes of Wasm memory; the 65th is refused.
- 6308d3b0b alone fails `every_class_renders` (class count); 56dcfa689 corrects the count.
- The lines of the shared table list went into the commits of their groups, not into one commit of their own.
