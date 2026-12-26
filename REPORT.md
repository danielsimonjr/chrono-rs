READY: 6db428b93a50ddce6d0a2900610fa68fbe839712

# Lane models-man (MAN 5t, 7t, 10t)

Work branch `rust-models-man`. Merged main: `f460341590`.

## Audit rows

| Folder | Open before | Open now |
| --- | ---: | ---: |
| `src/chrono_models/vehicle/man` | 125 | 6 |
| `src/chrono_models/vehicle/man/suspension` | 114 | 0 |
| `src/chrono_models/vehicle/man/tire` | 8 | 0 |

The 6 open rows have one cause, chassis contact shapes: `SetChassisCollisionType` (MAN_5t.h:59, MAN_7t.h:59, MAN_10t.h:60) and the
`chassis_collision_type` argument of the constructors of MAN_5t_Chassis.h, MAN_7t_Chassis.h and MAN_10t_Chassis.h (line 39). A body of
`physics::System` holds one contact shape centered on its reference frame and no convex hull; the C++ classes need an offset box or
several hulls. That is work of the physics lane. Until then every type but NONE is refused with the system unchanged.

Also open in the stepping code (sync.rs) that this lane had: models-trucks3 reports that in a system without contacts the compiled rack
and the aerodynamic drag act one step late. `WheeledVehicle` has no switch for either. This is neither checked nor fixed.

## Ported, with the evidence

| Fixture | Samples | Largest error |
| --- | --- | --- |
| models-man-wrapper.csv | 9 variants of the wrappers, 76 windows of 20 steps, each restarted from a C++ state | position 1.2e-6 m, wheel speed 0.041 rad/s, driveshaft torque 1.5 N·m; maximum of nine runs, native and Wasm |
| models-man-visual.csv | 471 shapes, 108 links | 2.7e-15 native and Wasm |
| models-man-rigid.csv | 18 wheels of the three trucks with rigid tires | 4.6e-16 relative (native); Wasm passes the bound of 4e-15, its maximum was not measured; it compares the mass, cylinder, frame and family, while inertia, friction and vehicle mass are compared natively only |
| models-cars3-visual.csv, models-cars3-plots.txt | 23 classes; 17 plots with 504 curves | plots 4.8e-6 relative |
| models-man-vehicles, -suspensions, -suspensions-forces, -hardpoints, -debug-log | the vehicle and suspension classes | bounds in rust/tests/models_man.rs |

The wrapper bounds are 4 times the measured error. The error is that of the iterative solver at its limit of 4096 iterations; the
compiled MAN_5t moves by a similar amount when its start changes by 1 to 4 units of rounding.

The shared wrapper now also takes the contact method, tire step, tire collision type, rigid tires and Fiala tires, for every wheeled
model. U401 is built for 16 of its 17 option sets (before: 4). Not compared with C++ in a whole vehicle: Fiala tires, FOUR_POINTS
(compared on one mounted tire, tire_methods), and the motion of a truck on rigid tires (a smoke test: the MAN_5t stands on a box).
Refused: the contact mesh of a rigid tire (RIGID_MESH), since no table names it, and deformable tires.

## Port defects fixed

- `start_as_compiled` set every driveline shaft to rest; the compiled ChShaftsDriveline4WD starts them at the axle speeds.
  The test `a_vehicle_with_a_powertrain_starts_as_the_bare_vehicle` of main had pinned the old state for a vehicle with two driven
  axles. It now requires the speeds of the vehicle without a powertrain, which `installed_vehicles_match_cpp` compares with C++.
  ChVehicle.cpp:170 and ChPowertrainAssembly.cpp:25 initialize the
  engine and the transmission only, not the driveline. This edit of a test of models-feda is part of the merge commit a592a8f57a. The doc of `CarSpec::install_powered` said the same and is corrected.

## C++ defects

- MAN_7t_Vehicle.cpp:195, MAN_10t_Vehicle.cpp:217: DebugLog prints axles 0 and 1 only, and calls axle 1 "Rear", also the second
  steered axle of the 10t.
- mrole_Chassis.cpp:97, Duro_Chassis.cpp:74: CollisionType::NONE falls under `default` and creates contact boxes. The MAN classes do not.
- MAN_5t.cpp:243, MAN_7t.cpp:262, MAN_10t.cpp:281: a tire type without a case leaves the tire null, then SetCollisionType is called on it (input: FIALA).
- MAN_TMsimpleTire.cpp:69: no "/" between the folder and the file name of the plot.
- ChTMeasyTire.cpp:483: WritePlots writes an empty file.
- ChTire.cpp:40: the tire step is 1 ms at any step of the system. The port follows the system step; `compiledQuirks` gives 1 ms.
- ChSolidThreeLinkAxle.cpp:352, ChSolidBellcrankThreeLinkAxle.cpp:510: RemoveVisualizationAssets leaves 21 shapes.
- ChSimpleDrivelineXWD.cpp:137: the driveline keeps its last loads after Disconnect.

## Edits outside the files of the lane

physics/checkpoint.rs (tag 6), tsda.rs, axle/logs.rs, steering/report.rs, wheel.rs and wheel/visual.rs (visibility),
wasm/suspension.rs, wasm/wheel.rs, wasm/wheeled.rs, wasm/wheeled_sync.rs, vehicle_models/cars.rs (`fit_tires` takes a slice of wheels)
with wasm/model_cars.rs, the suspension-queries generator and tests, tests of models_cars2, models_trucks, models_two_axle and
models_wrapper, audits of HMMWV.h, and the merged cars3 generators and tests. No new `CompiledQuirks` bit.

## For other lanes

- physics: several offset contact shapes and convex hulls on one body (the 6 rows above, and the same rows of other vehicles).
- models-trucks3 and others: three functions write tire plots (`characteristic_plot`, `plots::characteristic_plots`, the one of trucks3);
  keep one. `rust-models-trucks3` is not merged here.
- models-trucks3: the step of vehicles with two to four axles is now on this branch, so its
  open rows for mrole_Full can go on.
- models-trucks: rows 2, 3 and 5 to 35 of rust/audits/U401.h.tsv and Duro.h.tsv still say that the vehicle is refused for its shaft
  brakes. U401 is built now, so its JavaScript cells can be reviewed. Duro is refused for its roll stabilizer.

## Reused, removed, new

- Reused: `cars::fit_tires`, `System::fit_rigid` and `fit_fiala`, the templates of axle, suspension, steering and driveline.
- Removed: the tire fitting of the wrapper (`tire_model`, `enum Tire`), replaced by `fit_tires`.
- New: `vehicle_models::wrapper::visual`, `wheeled::axles`, `wheeled::parts`, `VehicleModel::visual_shapes`, JavaScript `visualShapes`.

## Last gate

On 6db428b93a, with main at f460341590, its head when the gate started. Main moved during the gate and was not merged again.

1. `cargo fmt --check`: passed.
2. `cargo doc`: passed.
3. clippy, all targets: passed.
4. `cargo test --locked --no-fail-fast`, whole suite: 7073 passed, 0 failed, 1 ignored. `wheeled_sync` and `vehicle_cosim_wheeled` pass.
5. clippy for wasm32: passed.
6. runtime package and check-wasm.sh: passed.
7. "Prepare standalone package": my script stopped at `resume.mjs`, because it had not run the earlier step of rust.yml that writes
   `target/wasm.bin` (checkpoint exchange) and its folder `target` did not exist. All commands before it passed. The checkpoint
   exchange and the last two commands were then run by hand and passed.
8. `check-portable.sh`: passed.

Also passed: web/test.mjs and boundary_fuzz.mjs (0 defects), both with a Wasm file built from the same sources before the commit, and ten
`.mjs` tests of the lane on the packaged Wasm. The rigid tire test fails, as it must, when the mass, inertia, radius, position or friction of
a fixture row changes. Rigid and Fiala tires were built and stepped once with each tire option, NSC and SMC, by a script that is not a test
of the repository. Not run: the GPU, browser and WebRTC jobs of rust.yml.
