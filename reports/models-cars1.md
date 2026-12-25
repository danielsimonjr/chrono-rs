# Review of lane models-cars1

Branch `rust-models-cars1`, base `1f031866`. The review merged the merge-queue line `origin/port-chain`
(886b7eb1, which contains `origin/main` 322f2e8c) into the branch first (f9e105ee), then read the lane against
that base. The C++ sources under `src/` were not edited.

## Departures from the brief

- C++ defect 3 (`pressure_level` of FEDA_Pac02Tire) and C++ defect 4 (products of inertia of ChDoubleWishbone)
  have no documented behaviour that the class contradicts (see "C++ defects"). The rule "documented default,
  `compiled_quirks` for the compiled result" does not apply; the port keeps the compiled behaviour and documents
  it. C++ defect 1 already had both modes; C++ defect 2 now has both (commit e36fa41e).
- The brief says "do not merge another branch" and also "first merge the newest merge-queue line". I merged
  `origin/port-chain` once (f9e105ee); at the end port-chain had not moved (886b7eb1).

## Commits of the review

| Commit | What |
|---|---|
| f9e105ee | Merge of `origin/port-chain`. Conflict in `rust/web/chrono.mjs`: the lane moved the handle of `addSyncedWheeledVehicle` into the helper `syncedVehicle`; port-chain added `spindle`, `wheelbase`, `enableBrakeLocking` and `setCollide` to the old inline handle. The four methods now sit in `syncedVehicle`, so `addVehicleModel` handles get them too. Generated counts of `PARITY.md` and `audits/README.md` refreshed with `check-parity --write`. |
| e31583ff | Test: four faults of the wrapper that no test caught (see below). |
| e36fa41e | Fix: blank line of the Pac02 load curves (C++ defect 2), documented by default, `compiled_quirks` gives the compiled throw. Failing test first. |
| 7ddfedd0 | Test: bounds of the wrapper replays tightened from up to 6x (HMMWV_Full) and 8x (HMMWV_Reduced) the measured error to about 2x. |
| 8e763446 | Docs: the Pac02 module lists five compiled differences, not four. |
| 23872617 | Audit: `SetCollisionSystemType` of HMMWV.h, FEDA.h, ARTcar.h, Sedan.h closed as n/a (replaced back-end), as ChVehicle.h closes it. |

## Defects

1. `rust/src/wheel/pac02.rs:304-321` (`Tir::table`), input: the TIR file
   `feda/tires/335_65R22_5_G275MSA_70psi.tir`, i.e. `FEDA_Pac02Tire` at any pressure from 65 to 82.5 psi
   (e.g. 482633.2 Pa). Wrong: the documented reader refused the file (`from_json_with(.., false, ..)` gave None),
   exactly as the compiled class throws. Right: the documented default skips the blank line and builds the tire
   from the four data rows; `compiled_quirks = true` refuses it. Commit e36fa41e; tests
   `blank_line_of_the_load_curve_is_skipped_unless_compiled` and `feda_pac02_files_follow_the_pressure`
   (native) and `models_feda_tire.mjs` (Wasm). The same rule now applies to `[BOTTOMING_CURVE]`
   (`LoadBottomingTable` has the same code).
2. `rust/tests/models_wrapper.rs:125-157` and `rust/tests/models_wrapper.mjs:41-57`: bounds far above the
   measured error. HMMWV_Full spindle omegas 1.5 rad/s for 0.27 measured (Wasm), engine speed 0.5 rad/s for
   0.095, start-phase position 1e-4 for 1.8e-5; HMMWV_Reduced z 1e-4 m for 1.2e-5, start omegas 1e-4 for 4e-6.
   Right: about twice the measured error, native and Wasm (commit 7ddfedd0). The compiled wrapper itself moves by
   0.28 rad/s in the spindle omegas between 150 and 2000 solver iterations (variant 1), so 0.55 rad/s keeps
   a margin over solver noise.
3. Audit rows `SetCollisionSystemType` of HMMWV.h:50, FEDA.h:56, ARTcar.h:56, Sedan.h:53 stood open with "needs a
   decision for the lead". `ChVehicle.h.tsv:43` already closes the same setter as a replaced back-end. Closed the
   same way (commit 23872617).

4. NOT FIXED. `rust/src/vehicle_models/wrapper.rs:236-238` lists `HMMWV_VehicleFull_RWD_Shafts_RackPinion` for
   HMMWV_Full with drive RWD, brake SHAFTS, steering RACK_PINION. Input: `VehicleModel::new("HMMWV_Full")`,
   `set_tire_type(TMeasy)`, `set_drive_type(Rwd)`, `set_brake_type(Shafts)`, `set_steering_type(RackPinion)`,
   `initialize()`; Wasm `addVehicleModel("HMMWV_Full", { tire: "tmeasy", drive: "rwd", brake: "shafts",
   steering: "rackPinion" })`. Wrong: `Err(ModelError::Invalid)` (Wasm: RangeError), because
   `wheeled::VehicleSpec::from_json` returns None for that description (it differs from the default class in
   `HMMWV_BrakeShafts`, `HMMWV_RackPinion` and `HMMWV_Driveline2WD`). Right: the C++ `HMMWV_Full` builds this
   vehicle. No test initialized the second class: the unit test checks only the class name. I found it by a
   Wasm case that I wrote to catch swapped option indices; I did not find which part the reader refuses and
   left no failing test in the tree. `rust/src/wheeled/sync.rs` is changed by rust-models-cars2 at the same time.

## Faults that no test caught

Each fault was put into a scratch copy of one line, the named tests were run, and the line was restored.

| Fault | Caught before | Now |
|---|---|---|
| `wrapper.rs:544` left and right tires swapped (`i % 2 == 1`) | no | `tires_are_mounted_on_their_side` |
| `wrapper.rs:556` aerodynamic drag never installed | no (`options_reach_the_vehicle` sets it but checks nothing) | `aerodynamic_drag_slows_the_vehicle` |
| `wrapper.rs:657` `lock_central_differential` inverted | no (only `is_some`) | `differential_locks_reach_the_clutches` |
| `wrapper.rs:650` `lock_axle_differential` inverted | no | same |
| `wrapper.rs:475` recovery speed 2.0 in place of 0.6 m/s | no | `own_system_is_configured_as_chvehicle` |
| `wrapper.rs:471` 100 solver iterations in place of 150 | yes (`hmmwv_reduced_matches_the_compiled_wrapper`) | same |
| `artcar.tsv` UCA products of inertia, rear spring chassis point | yes (`models_wishbones`) | |
| `generic-reduced.tsv` spindle mass | yes (`models_reduced`) | |
| `generic-powertrain.tsv` motorshaft inertia, torque-ratio map | yes (`models_powertrain`) | |
| `generic-subsystems.tsv` arm width, `feda-subsystems.tsv` arm length | yes (`models_subsystems`) | |
| `feda.tsv` tire mass, `feda.rs` 0.145038 psi/kPa, `<` as `<=` at a threshold | yes (`models_feda_tire`) | |

The wrapper test `replay` compares the tire mass of the C++ table with the JSON value, not with the mass that the
port tire carries; the mass column of the vehicle (1e-12 relative) covers the tire mass indirectly.

## Sample of 40 closed rows

40 closed rows of the lane diff, sampled at random (`shuf`, counted from the sample file): ARTcar double
wishbone (models_wishbones) 12, Generic reduced double wishbone (models_reduced) 9, Generic and FEDA anti-roll
bars (models_subsystems) 9, Generic shaft powertrain (models_powertrain) 8, FEDA_Pac02Tire (models_feda_tire) 1,
wrapper (models_wrapper) 1. For each pattern one item was broken (table value or code line, list above): every named test
failed. JavaScript items exist (`createVehicleModels`, `addVehicleModel`, `models.fedaPac02File`). Failing rows
by family: generic 0, hmmwv 0, feda 0, artcar 0, sedan 0 (no sedan row was closed by the lane). No row reopened.

## n/a rows

98 n/a rows in the five families (38 added by the lane, 60 older): all are destructors (`~X()`). All valid. The
four rows of commit 23872617 add a replaced-back-end reason that names the replacement.

## Regenerated tables

Built Chrono_core and Chrono_vehicle (Release, shared, `CH_ENABLE_MODULE_VEHICLE` and `_VEHICLE_MODELS`) under
/tmp/ref and ran the six generators of the lane: `models-reduced`, `models-powertrain`, `models-subsystems`,
`models-wishbones`, `models-feda-tire`, `models-wrapper`. All 11 CSV files and the 6 tables
(`artcar.tsv`, `feda.tsv`, `generic-reduced.tsv`, `generic-powertrain.tsv`, `generic-subsystems.tsv`,
`feda-subsystems.tsv`) are byte-identical with the committed ones. The generators compile the real C++ classes
(`models-wrapper.sh` links `hmmwv/*.cpp` with Chrono_vehicle and calls `HMMWV_Full`/`HMMWV_Reduced`
`Initialize`, `Synchronize`, `Advance`); no copied formula.

## The shared wrapper

It exists once: `rust/src/vehicle_models/wrapper.rs` (`VehicleModel`, `ModelVehicle`, `FAMILIES`), one Wasm export
`vehicle_model_add` (rust/src/wasm/vehicle_models.rs) and one JavaScript factory `addVehicleModel` (on the
shaft-coupled system, next to `addSyncedWheeledVehicle`). First vehicle: HMMWV_Full and HMMWV_Reduced, replayed
against the compiled wrapper classes. `rust-models-cars2` already builds on it (simple-map powertrain, commit
8d9961e5 there). Overlap: `rust/src/hmmwv.rs` (`HmmwvFull`, `HmmwvReduced` with Fiala tires) is a second, older
HMMWV; the wrapper cannot replace it until it fits Fiala tires (see "Not ported").

## C++ defects (checked in the C++ text)

1. `src/chrono_vehicle/wheeled_vehicle/tire/ChPac02Tire.cpp:258-261`: `beta = acos(|kappa_c| / hypot(kappa_c,
   alpha_s))` is 0/0 at zero combined slip, and `mu_x_act` is 0 there. Input: standstill rows of the FEDA sweep
   (rows with finite flag 0, steps 7 to 21 and 61). The port already had the documented default and
   `compiled_quirks` (pac02.rs `Synchronize`, test `feda_pac02_sweep_matches_cpp` shows both).
2. `ChPac02Tire.cpp:1451-1478` (`LoadVerticalTable`) and `LoadBottomingTable`: a blank line goes to `std::stod`,
   which throws. Input: `FEDA_Pac02Tire` with `SetPressure(482633.2)` (70 psi file, CRLF blank line 236).
   Fixed in the port as defect 1 above.
3. `src/chrono_models/vehicle/feda/FEDA_Pac02Tire.cpp:31`: the constructor argument `pressure_level` (default 2)
   is never used. The header documents nothing for it, so there is no documented behaviour to make the default;
   the port follows the class (file by pressure only) and says so in feda.rs. No `compiled_quirks` here: this
   corrects the brief.
4. `src/chrono_vehicle/wheeled_vehicle/suspension/ChDoubleWishbone.cpp:142-147, 167-172, 192-197`: the right
   upright and arms get the same products of inertia as the left ones. A body mirrored in y has Ixy and Iyz of
   the opposite sign (in the arm frame that the mirrored points give, Ixz and Iyz). Input: ARTcar front
   suspension, UCA products (2.16e-6, 3.3e-7, 3.24e-6): the right UCA tensor is not the mirror of the left one.
   The header (ChDoubleWishbone.h:52, .cpp:22-24) documents mirroring for point locations only, so the class does
   not contradict its documentation. The port matches the compiled class and documents the asymmetry. This also
   corrects the brief: I did not add a mirrored default.

## Defects for other lanes

- `rust/tests/driveline_locks.rs:169` (owner: rust-suspension-rest, open rows of wheeled_vehicle/driveline; the
  bound `TORQUE = 1e-6` comes from vehicle-rest commit 4da17d0c). Input: variant 3, step 125 of
  `driveline-locks.csv`. Wrong: spindle torque 0.6757436017360973 against 0.6757449905130596 (1.4e-6). It fails
  the same way on bare `origin/port-chain` 886b7eb1 and on the merge with rust-core-motors2, so this lane did not
  cause it. Cause not found.
- `rust/tests/vehicle_cosim_wheeled.rs:417` (owner: rust-cosim5 for the test, rust-core-motors2 for drive.rs). Confirmed at the merged head:
  case 1 before braking, the omega column (4th, not position or spindle as the lane report said) gives
  0.22300670203132844 against the bound 0.21. Bisection, same image, debug profile:
  cosim5 commit 2d2781a5 gives 0.16173282864471106 (pass); the cosim5 head ec9cac77 (after the merge of
  7239e08a) and the suspension-rest head b3db9f11 give 0.22300670 (fail); the merge brought the setpoint-motor
  commits of rust-core-motors2 to `rust/src/drive.rs` (1de0d114 "Hold the rate of a setpoint motor through
  steps without a command", 7eec3954 and others). The head of rust-core-motors2 (291b769f "Take the setpoint
  rate over the difference of the summed system times") gives 0.16173282864471106 again, but that head does not
  contain the suspension-rest merge. The merge tree of this branch with rust-core-motors2 (`git merge-tree`,
  one conflict in an audit file only) gives 0.1505836840031003 before braking (passes), but then fails a later
  bound of the same test: "case 1: traffic kind 1 error 7.164754426909248 above 6.2" (line 480). So the cause is
  not found. The setpoint-motor commits are a hypothesis: I compared only drive.rs of the 194 changed files. The
  bounds stay.
- `rust/tests/models_vehicles.rs:7`: stale comment "The port has no ChWheeledVehicle step yet" (owner:
  models-trucks, whose vehicles the file replays).

## Open audit rows

Start of the lane 660, end of the lane 440, after the review 436 (the four `SetCollisionSystemType` rows).
Whole repository after the review: 9868 open, 2870 n/a, 17609 closed.

| Family | Start | Lane end | Review end |
|---|---|---|---|
| generic | 218 | 137 | 137 |
| hmmwv | 90 | 49 | 48 |
| feda | 154 | 127 | 126 |
| artcar | 120 | 61 | 60 |
| sedan | 78 | 66 | 65 |

### The 436 open rows, by family, with what each waits for

- generic (137): Generic_SolidAxle.h 37, Generic_HendricksonPRIMAXX.h 28, Generic_MacPhersonStrut.h 22,
  Generic_RigidPinnedAxle.h 13, Generic_RigidSuspension.h 8: each needs a generator that writes its template
  description from the getters (models-doc.h) and a body comparison; PRIMAXX also needs its template (owner of
  the template: rust-suspension-rest). Generic_Vehicle.h 11: needs these suspensions. Tire headers (Fiala 3,
  Pac02 3, Pac89 3, TMeasy 4, TMsimple 4) and Generic_Wheel.h 1: GetVisualizationWidth, Add/Remove
  VisualizationAssets, GenerateCharacteristicPlots; the port items exist now (`wheel/visual.rs` TireVisual,
  SpindleVisual, `wheel/plots.rs`), a generator over the model tire classes must still compare widths, meshes
  and plots. The cell reason "visualization only" is not a valid n/a reason; the rows correctly stay open.
- hmmwv (48): HMMWV.h 17 (SetTireCollisionType, SetTireContactSurfaceType, SetChassisCollisionGeometry,
  SetRigidSteeringColumn, UseTierodBodies, visualization setters, LogHardpointLocations, DebugLog, and the
  options the wrapper refuses: SMC, chassis contact, rigid/Fiala tires, tire step, wheel speeds, brake locking);
  HMMWV_VehicleFull.h 8 (rigid column, tierod bodies, hardpoint and constraint logs); tire headers 21 (same
  visualization rows as above; ANCF/Reissner wait for rust-fea-step3); HMMWV_Vehicle.h 1, HMMWV_Wheel.h 1.
- feda (126): FEDA_DoubleWishbone.h 58 (air spring with bistops and the stateful shock in `tsda`), FEDA.h 38 and
  FEDA_Vehicle.h 19 (the simple-map powertrain of the wrapper, now on rust-models-cars2, and the FEDA suspension),
  tire headers 11 (visualization rows).
- artcar (60): ARTcar.h 31 and ARTcar_Vehicle.h 17 (wrapper run: rigid tires on a vehicle, simple-map powertrain),
  ARTcar_Wheel.h 6, ARTcar_RigidTire.h 2, ARTcar_TMeasyTire.h 4 (visualization rows).
- sedan (65): Sedan.h 29 and Sedan_Vehicle.h 17 (wrapper run, simple-map powertrain), Sedan_BrakeShafts.h 4 and
  Sedan_AIDriver.h 4 (not started), tire headers 11 (visualization rows).

## Not ported (one list)

FEDA, ARTcar and Sedan wrapper runs; FEDA_DoubleWishbone; Generic SolidAxle, HendricksonPRIMAXX, MacPhersonStrut,
RigidPinnedAxle, RigidSuspension and Generic_Vehicle; Sedan_BrakeShafts, Sedan_AIDriver; wrapper options SMC,
chassis contact shapes, rigid/Fiala/deformable tires on a vehicle, separate tire step, initial wheel speeds, brake
locking (the simple-map powertrain is on rust-models-cars2); tire collision and contact-surface options,
chassis collision geometry, rigid steering column, tierod bodies, hardpoint logs; the visualization and plot rows
of the model tires and wheels. `rust/src/hmmwv.rs` stays as a second HMMWV until the wrapper takes Fiala tires.

## Claims of the author that were wrong

- "error 2.23e-1 against its bound 2.1e-1 for position and spindle": the column is omega; and the lane report
  calls the owner "the vehicle co-simulation lane", while the cause is the setpoint-motor work of rust-core-motors2.
- "the port reader refuses the file as well" (70 psi file) was stated as the right behaviour; per the rule of the
  project the documented behaviour must be the default.
- "Tolerances ... bounds of wheeled_sync": the bounds were up to 6x and 8x the measured error; the reason (they
  are the bounds of another test) does not justify them for this replay.
- The rust/src/wheel/pac02.rs hypot item under "Defects for other lanes" was already fixed in port-chain
  (6b07a517); not a defect at the merged head.

## Final gates (head 8e763446, pushed; origin/rust-models-cars1 = 8e763446)

- `CARGO_PROFILE_DEV_DEBUG=0 cargo test --locked --no-fail-fast` (run at e31583ff+e36fa41e+7ddfedd0+23872617,
  before the doc-only commit): 960 targets `ok`, "error: 2 targets failed: `--test driveline_locks`, `--test
  vehicle_cosim_wheeled`". Both fail on bare port-chain (see "Defects for other lanes"). LEAD.md names
  `vehicle_cosim_wheeled` as known. `wheeled_sync` (named known in LEAD.md) passed here: "6 passed".
- `cargo clippy --locked --all-targets -- -D warnings`: "Finished `dev` profile" (clean).
- `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings`: "Finished `dev` profile" (clean).
- `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps`: "Generated .../index.html" (clean).
- `rustfmt --edition 2021 --check rust/src/lib.rs` and the changed tests: clean.
- `node rust/check-parity.mjs`: "Audit entries: 9868 open, 2870 not applicable, 17609 closed".
- Wasm replays after the pac02 change (release build of e36fa41e, unchanged Rust since except docs):
  models_wrapper, models_feda_tire, models_tires, models_wishbones, models_reduced, models_powertrain,
  models_subsystems: exit 0.
- Still running when the report was pushed, so NOT reported as passed: the final wasm rebuild with the 8 Wasm
  replays, `bash rust/check-portable.sh`, `sh rust/package.sh --runtime && sh rust/check-wasm.sh dist-runtime`,
  and the 210 lines of "Prepare standalone package" (in a `git archive HEAD` copy). Partial log:

```
== wasm build
```

## What I did not read or run

- I did not read the table files line by line (sampled only), nor the 80 audit files beyond the sampled rows and
  all n/a rows.
- I did not read `rust/src/wheeled/sync.rs`, `rust/src/axle/double.rs` or `rust/src/wheel/pac02.rs` in full;
  only the parts that the lane uses or that a defect touched.
- I did not identify the cause of either failing test (cosim, driveline_locks).
- I did not attack the three new Wasm exports for panics, hangs and allocations beyond the existing loop of
  empty calls; I read `read_model` (bounded at 32 keys, finite numbers, the INPUT buffer limits the text).
- I did not read the diffs of `rust.yml`, `check-portable.sh`, `package-source.sh` and the README wrapper section
  in detail, nor the generator diffs beyond their includes and class instantiations (they compile the real
  classes: `Generic_EngineShafts`, `Generic_DoubleWishboneReducedFront`, `FEDA_Pac02Tire.cpp` and so on).
- I did not measure the asymmetry of the right UCA tensor in `models-wishbones-bodies.csv`; C++ defect 4 rests
  on the C++ text.
- The 2x bounds were measured on Linux x86_64 (native) and Wasm; the CI jobs that run the native tests use
  ubuntu-latest.
- `rust/audit-rows.mjs` is on the branch; its findings for the five families are listed under "Audit-row check". I did not compare the wrapper enums with
  `ChSubsysDefs.h.tsv`.
- I did not port the mirrored products of inertia nor any open row beyond the four n/a rows.

## Audit-row check

`node rust/audit-rows.mjs` at the final head: exit 0, no finding printed (no row names a missing item, function or test).
