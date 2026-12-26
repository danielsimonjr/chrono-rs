READY: 3cbe6231087411cb5950c49520c60fa0fc1a1a21

Review of lane models-cars3, branch `rust-models-cars3`.

## Result

The lane is correct in what it compares, but it is not complete: 219 audit rows of its folders are open (221 at the start of this review, after the merge of main). 11 defects were repaired. Each open row and its reason are below.

| folder | open at the start | open now |
| --- | ---: | ---: |
| sedan | 29 | 29 |
| bmw | 30 | 30 |
| artcar | 31 | 31 |
| gclass | 21 | 21 |
| gator | 31 | 31 |
| citybus | 28 | 28 |
| jeep | 31 | 30 |
| hmmwv, tires included | 20 | 19 |

Each folder had one row more at the start than the author reports. That row is the chassis constructor with a collision type, which main reopened.

## Last gate

All steps ran in order on `3cbe6231`, in a new clone. It holds main up to f4603415, which was all of main when the gate started. Main has moved since and was not merged again, as LEAD.md orders.

1. `cargo fmt --check`: passed.
2. `cargo doc`, warnings denied: passed.
3. `cargo clippy --all-targets`, warnings denied: passed.
4. `cargo test --locked --no-fail-fast`: 7062 passed, 0 failed, 1 ignored.
5. `cargo clippy --target wasm32-unknown-unknown`, warnings denied: passed.
6. `package.sh --runtime` and `check-wasm.sh dist-runtime`: passed.
7. The checkpoint step of the workflow, then every command of "Prepare standalone package": passed.
8. `check-portable.sh`: passed.
9. `node rust/check-parity.mjs`: passed; 2392 open, 4409 not applicable, 24308 closed in all folders.

## Defects repaired

| # | file:line | input | wrong | right | commit |
| --- | --- | --- | --- | --- | --- |
| 1 | `rust/audits/`, 8 wrapper files | wheel speed and brake lock rows | reasons of an older state | the item that each row waits for | 042582c5 |
| 2 | `wrapper.rs characteristic_plot`, `chrono.mjs characteristicPlot` | plot file of a tire class | a second implementation of `plots::characteristic_plots` | one implementation | 2f2c67bb |
| 3 | `rust/tests/models_sedan_driver.rs` | throttle threshold 0.3 for 0.2 | all tests passed | 4 compiled rows on both sides of the threshold | adb1c77c |
| 4 | `rust/tests/models_cars3_vehicles.rs` | another tierod radius of the HMMWV; a restart of a cut driveline that connects it | all tests passed | compiled rows of kind 8; a test of the cut driveline | 129f00cc |
| 5 | `rust/audits/HMMWV_*.h.tsv` | 10 destructor rows, 6 tierod rows | cite `vehicle_models.rs drop` where the other rows of the folder say `n/a: destructor`; stale text | `n/a: destructor`; the test that compares the bodies | 129f00cc, 18e2f429 |
| 6 | `HMMWV_Wheel.h:48`, `Cherokee_Wheel.h:50` | Construct | open, although the port has the shape | 12 compiled rim rows, rows closed | 6bcbeb50 |
| 7 | `cars3-visual.tsv` | another mesh file for `HMMWV_FialaTire` | all tests passed | mesh names of the compiled classes | 6bcbeb50 |
| 8 | `rust/src/wheeled/sync.rs brake_torques` | twice the torque | no caller, no Wasm export, no test | `car.brakeTorques()`, compared in each wrapper replay | 79e366d4 |
| 9 | `car_wrappers.rs rear_tire`; bounds of the ARTcar and G500 | the front class on the rear axle | all tests passed; bounds 18 to 90 times the error, but for one | a test of the classes; bounds of about 4 times the error | afe9ca59 |
| 10 | `sync.rs start_as_compiled`, `json.rs` | driveline shafts that turn after a compiled start; a track brake on an axle | all tests passed | two tests | 1b9d998e |
| 11 | `rust/web/chrono.mjs artcarJson` | `{ rollingResistance: null }`, `"1"`, `true`, `[1]` | read as 0 or 1 | RangeError | 18f81183 |

## Faults put into a scratch copy

- 25 faults in the functions of the lane, one line each. 8 of them survived the tests of the lane: the throttle threshold, the connection of a cut driveline, both brake torques, the compiled start, two rear tire classes and the track brake. The tests above now catch every one.
- 36 values of the description tables were changed, one at a time, taken from the part classes of a sample of 40 closed rows (5 in each folder, seed 20403). 33 were caught by the named test. The mesh name of `HMMWV_FialaTire` was not: defect 7. The `Name` of `Gator_SimpleDriveline` was not either; it is the label of the instance, no value of the class. The first shift point of `Cherokee_AutomaticTransmissionSimpleMap` (1000 to 2000 rpm, the downshift of gear 1) was not caught by `models_powertrain`; two other points of the same map were. Gear 1 has no lower gear, so the value probably has no effect, but no test compares it. Two lists of zeros were first not changed by my tool; with a change that acts, both were caught. The sampled rows without a table value (axle count, chassis getter, springs, hardpoints, assembly, rim radius) were read, and their functions are among the 25 faults only in part.
- My first count was wrong: four faults looked caught because the test already failed for another reason. They were run again on a baseline that passes.

## Tables made again with my own build of the C++

`models-tire-visual` was run first to prove the build: its four files are equal to the committed ones.

| table | result |
| --- | --- |
| models-cars3-visual (csv, tsv, plots) | equal, 12 new rows |
| models-cars3-vehicles (csv, tsv) | equal, 4 new rows |
| models-cars3-wrappers | equal, byte for byte |
| models-sedan-driver | equal, 4 new rows |
| suspension-queries, suspension-logs | equal, byte for byte |

## CityBus replay: open

The author gives the row of a sliding hub brake as the reason and asks whether the port or the references are wrong. A scratch build with a higher sweep limit answers it. Errors after 20 steps (m, rotation, m/s, rad/s, rad/s, relative torque):

| sweeps | errors |
| ---: | --- |
| 4096 (the limit) | 1.2e-4 1.2e-4 1.1e-1 2.4e-1 1.2e-1 2.8e-7 |
| 16384 | 5.4e-8 4.7e-7 5.4e-5 1.1e-4 8.1e-5 3.3e-10 |
| 40000 | 6.8e-10 3.2e-10 4.8e-8 7.1e-8 8.9e-8 3.3e-13 |

All three rows come from the scratch build. Its sources differ from the branch by the fault switches (off), the higher limit and the missing brake torque export.

The port converges to the compiled states, so its model is right. The extra row makes the solver slow and the limit of 4096 stops it. The compiled reference uses 20000 sweeps. The message of afe9ca59 says "not the row": that is too strong; 3cbe6231 states both causes. The author's measurement without the row (2.3e-7 m) was not repeated.

## Defects for other lanes

- `rust/src/physics.rs:2314`, `chrono.mjs setBbContactSettings`: the limit of 4096 sweeps. Input: variant 5 of models-cars3-wrappers.csv. Right: accept at least 20000, the value of the generators, then the CityBus replay passes its present bounds. Not changed, because `rust-physics-links2` (merged into main since) and `rust-system-mesh` change `physics.rs`. The one-above checks are at `physics/checkpoint.rs:3738` and in `setBbContactSettings`.
- 109 destructor rows of the truck models (FMTV, LMTV, MTV, Duro, Kraz, MAN, mrole, U401) are closed with `rust/src/vehicle_models.rs drop`. No such item exists, but `audit-rows.mjs:27` accepts the word for a destructor on purpose. This is a difference of convention and not a wrong claim: the folders of this lane use `missing — n/a: destructor`. One form should hold for all.
- `rust/tests/models_powertrain.rs`: compare the shift points themselves with the class. Input: 2000 for the first value of the Cherokee map; the test passes.
- `rust/tests/models_cars3_wrappers.rs:52`: the comment with the measured errors of the Cherokee is old. Right: 6.6e-5 1.8e-4 2.1e-2 3.6e-2 2.8e-2 1.1e-4. The bounds hold. Not changed, because a commit would need the whole gate again.
- `rust-models-trucks3`: `rust/tests/models_truck_wrappers.rs:284` expects that shaft brakes are refused; this lane builds them. Read, not run.

## Conflicts at the merge (`git merge-tree` on 3cbe6231)

- `rust-models-man`: PARITY.md, README.md, audits/HMMWV.h.tsv, audits/README.md, axle/logs.rs, steering/report.rs, vehicle_models.rs, vehicle_models/wrapper.rs, wasm/vehicle_models.rs, chrono.mjs, tests models_cars2, models_cars3_visual, models_trucks, models_wrapper, suspension_queries, models-cars3-visual.sh. `axle/logs.rs` and `steering/report.rs` hold the same functions in both lanes, so there is no second implementation: models-man adds only the points of the `Truck` suspension, and one comment differs. Take its version.
- `rust-models-trucks3`: PARITY.md, five chassis audits, audits/README.md, vehicle_models.rs, wrapper.rs, wasm/vehicle_models.rs, wheeled/json.rs, chrono.mjs.
- `rust-motors-fix2`: tests/wheeled_sync.rs and .mjs. `rust-vehicle-cosim`: wasm/wheeled_sync.rs. `rust-vehicle-tracked2`: vehicle_models.rs.
- The others: PARITY.md and audits/README.md only, or none.

## Rows that stay open

- Wrapper headers, 207 rows. Sedan, BMW_E90, ARTcar, Gator, CityBus and Cherokee wait for the simple-map powertrain in `VehicleModel`; all wrappers wait for initial wheel speeds and brake locking. `rust-models-man` owns the three.
- All wrappers: SetContactMethod (SMC), chassis collision type and geometry, tire collision type and contact surface, tire step size, and the visualization setters. No option of `VehicleModel` exists.
- Chassis constructor, one row in each folder: the collision shapes of the chassis.
- `HMMWV.h:149` SetRigidSteeringColumn: no vehicle description selects the Pitman arm with shafts.
- `HMMWV_ANCF4LumpedTire.h:50,72`, `HMMWV_ANCFTire.h:62`, `HMMWV_ReissnerTire.h:58`: `createFeaTire` returns no contact material, and SetContactMaterial is not ported. Small; not done here.

## Rows that are not applicable

147 rows are not applicable in the folders of this lane: 138 destructors, 8 handles of a replaced back-end, 1 header guard. All are valid.

## C++ defects of the author's list, read by me at the given line

"Read" means that the C++ line does what the list says. Whether each defect also has a documented default, a quirk and a test that shows both was seen for the plot files, the rim offset, the universal joints of the multi-link (`models_two_axle.rs:529`), the shocks of the Gator (`models_cars3_vehicles.rs:287`) and the suspension mass (`models_cars3_vehicles.rs:104`). It was NOT checked for the driven axles of the G500, the rolling friction of the ARTcar constructor and the arm axes of the single wishbone beyond the Gator.

True: `HMMWV_TMsimpleTire.cpp:70`, `BMW_E90_TMsimpleTireFront.cpp:84`, `BMW_E90_TMsimpleTireRear.cpp:84`, `ChTMeasyTire.cpp:483`, `ChTMsimpleTire.cpp:395,400`, `ChSingleWishbone.cpp:145`, `ChMultiLink.cpp:254` and `:353`, `Cherokee_Wheel.cpp:51`, `HMMWV_Wheel.cpp:50`, the casts of `Sedan_Vehicle.cpp:165` and `BMW_E90_Vehicle.cpp:190`, `G500_Vehicle.cpp:126-129`, `ARTcar.cpp:52-67`. The lines of `G500_Vehicle.cpp:173`, `Gator_Vehicle.cpp:161` and `CityBus_Vehicle.cpp:169` were read, not the types behind the casts. Not checked: the name tables, `ChTMsimpleTire.cpp:280-286` beyond the branch itself, `CityBus_SolidAxle.h:41`.

## Claims of the author that were wrong

- `models_cars3_wrappers.rs` gave the row of the sliding hub brake as the one reason of the CityBus error. The author's report left the question open; the sweep study answers it.
- The audit had closed rows whose test did not see the item (defects 4 and 7), and a public function without a test (defect 8).

## Exports with bad input

A probe called the new exports without a vehicle, with axles and sides out of range, NaN and infinity, and, through JavaScript, class names of the wrong type or 1 MiB long. None trapped, and all gave an error but the ARTcar options of defect 11, now refused. 3000 rounds of `brakeTorques`, `suspension`, `debugLog` and `hardpoints` added 14 MiB to the process. Not measured: the Wasm memory itself in that loop, and the two setters `addVehicleModel` tierodBodies and the `tireVisualization` mesh name.

## Not read or not run

- The main body of `models-cars3-wrappers.sh` was not read in full. Its output was made again and is equal.
- The large tables were sampled, not read line by line.
- The bits of a vehicle with hub brakes and a shaft driveline: shown by `wheeled_sync.rs`, unchanged against main and passing; not by a comparison of bits.
- The jobs `gpu`, `net`, Python and C# of the workflow were not run.
- Names of 1024 and 1025 characters are refused by `artcarJson` and `hardpoints`, and a refused call leaves the next result equal. The state of a vehicle after a refused call was not compared for the other exports.
- `models-man` was compared for second implementations in the two files above only. The other open branches were compared by their conflicts, not by reading.
- All commits went out in one push and not one push for each. The commits between were not built or gated alone; the counts of PARITY.md follow the tables one commit later.
- afe9ca59, 129f00cc and 6bcbeb50 hold more than one defect each.
- README.md does not name `car.brakeTorques()`.
- One push (3cbe6231) went out before a new entry of LEAD.md was read. The entry only says to merge main one time; no order was broken.
