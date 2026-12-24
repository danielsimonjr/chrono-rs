# Review of the lane models-cars2

Branch `rust-models-cars2`. Reviewed head before the fixes: `e1e50f89`. Folders: `src/chrono_models/vehicle/uaz`, `citybus`, `gator`, `bmw`, `jeep`, `gclass`.

## Workspace facts

- The brief's base `1f031866` was not an ancestor of the branch. The lane forked from port-chain `886b7eb1`, which is older; `1f031866` is 94 commits ahead of it. `origin/port-chain` is an ancestor of `1f031866` and `origin/main` is in both. I merged `1f031866` into the branch (merge `ec69087d`). It conflicted only in the generated counts of `rust/PARITY.md` and `rust/audits/README.md`. I took the vehicle inventory cell of the lane, the robot cell of the base, and refreshed the counts with `check-parity.mjs --write`.
- `origin/rust-models-cars1` moved after the lane merged it (5 commits: Pac02 quirk, wrapper tests, bounds, SetCollisionSystemType). I did not merge it. A dry run (`git merge-tree`) conflicts only in the counts of `PARITY.md` and `audits/README.md`.
- The lane adds no WebAssembly export and no `chrono.mjs` function of its own. `git diff 886b7eb1...e1e50f89 -- rust/src/wasm rust/web` shows only commits of models-cars1, merged in.
- The withdrawn simple-map powertrain (`8d9961e5`, withdrawn by `a043fda9`) leaves no residue. `git diff 8d9961e5^ a043fda9` touches only the Panhard axles, the Cherokee wrapper data and the template choice.
- C++ reference build: `/tmp/ref`, with Chrono_core and Chrono_vehicle (Release, shared). I proved the build with `models-subsystems.sh`: `subsystems.csv` is byte-identical to `rust/tests/models-subsystems.csv`.
- Regeneration: `models-cars2.sh /tmp/ref` gives byte-identical `cars2.csv`, `cars2-forces.csv`, `cars2-driveline.csv` and the five tables `bmw.tsv`, `gator.tsv`, `jeep.tsv`, `gclass.tsv`, `citybus.tsv`. The round-trip file shows at most 2.2e-16 between each class and the C++ JSON template built from its keys. It is 0 for CityBus by construction: `row(11, ..., v, v)` compares the values with themselves, because no C++ template can read a SolidAxle without trackbar.

## Defects fixed (each with its commit, pushed to rust-models-cars2)

| # | file:line | Input | Wrong result | Right result | Commit |
| --- | --- | --- | --- | --- | --- |
| 1 | `rust/src/vehicle_models/wrapper.rs:609` (no test) | Replace `Unsupported("shaft brakes on the wheels of a vehicle")` with `Invalid` | All tests pass | A test fails. New test `shaft_brakes_are_unsupported`: HMMWV_Full with Rwd, Shafts, RackPinion, TMeasy gives the Unsupported error with the system unchanged | `b7ffa5a9` |
| 2 | `src/tests/rust/models-cars2.sh` `sample()` (springs at rest ±0.1 m) | `G500_RearAxle` `Spring\|Minimum Length` 0.22 → 0.25 in `gclass.tsv` (also any change of the G500 bump-stop branch) | All tests pass: the G500 minimum length is 0.142 m below the free length and was never reached | The samples now span ±0.2 m (lengths under 0.01 m left out), past both stops and the ends of every stop curve; 287 forces in place of 224, regenerated. The mutation now fails `model_cars2_forces_match_cpp` at 0.187 m | `dab3b4cd` |
| 3 | `jeep.tsv` `Cherokee_Vehicle` had no fixture; generator lines 800-818 wrote the part class names as literals | `Axles[1]\|Suspension Location` −2.578 → −2.5 | All tests pass | New `models-cars2-vehicle.csv` (locations, steering orientation, wheelbase, turning radius, steering angle, axle count, driven axles of the compiled vehicle after Initialize). `cherokee_vehicle_matches_cpp` and the `.mjs` compare the description and `ShaftVehicleSpec`. The generator checks each named part class with `dynamic_cast`. The mutation now fails | `280abe70`, `253f1ab7` |
| 4 | `rust/audits/Cherokee_Vehicle.h.tsv` (every row) | — | "rust/src/vehicle_models.rs has no entry for it", which is false since `jeep.tsv` holds the class | GetNumberAxles, GetWheelbase, GetMinTurningRadius and GetMaxSteeringAngle closed against fixture 3. The other rows name what they wait for | `253f1ab7` |
| 5 | `rust/README.md` models-cars2 section | — | "class functors (2.2e-16 relative)" | 2.6e-16, as measured | `d8098737` |
| 6 | `rust/PARITY.md` vehicle inventory "next gap" | — | Lists `UAZBUS_SAEToeBarLeafspringAxle` (0.05 damping) among the suspensions that no table holds | `leafsprings.tsv:716-718` holds it with the port keys that `rust/src/axle/sae/json.rs:70` reads, plus the compiled rear factor. Clause removed | `305f8b3c` |

## Mutation testing (scratch copy in /tmp/lane/mut)

- Key coverage of the 14 classes: I instrumented `models_cars2.rs` to record every key that it reads. Every leaf key of every description is read by the value test, except `Name`, `Type` and the spring and shock law keys. The force samples cover those law keys (after fix 2).
- Round 1 (before the fixes): G500 bump curve point, G500 minimum length, Cherokee_Vehicle location and the shaft-brake error. None was caught. After fixes 1-3, three of the four are caught. The fourth, a G500 bump curve point at 0.002 m deflection, is still not caught (see below).
- 40 sampled closed rows across the folders (uaz 17, citybus 5, gator 4, bmw 6, jeep 0, gclass 8). Their tests: models_parts, models_leafsprings, models_powertrain, models_cars2, models_tires, models_drivelines, models_wishbones, models_steering. I mutated one cell for 8 of them, one per test: G500_Wheel mass, UAZBUS_SAEToeBarLeafspringAxle toe, G500 transmission shift map, CityBus_SolidAxleFront tierod inertia, UAZBUS_Pac02Tire inertia, G500_Driveline4WD rear conical ratio, BMW_E90_DoubleWishbone damping, Gator_RackPinion maximum angle. All 8 were caught. For the other 32, the test file reads the class and compares its values (key coverage as above for the models_cars2 rows). Failing rows: 0 of 40 in every folder. No row pattern was reopened.
- All 98 `n/a` rows of the six folders are destructors (`~Class()`). That reason is valid.

## Faults that no test catches

- Points of a stop curve below the first sampled deflection: for example the G500 curve point (0.002 m, 200 N). The first sample is 0.008 m past the stop. The interpolation is shared code that other fixtures test. The table cell itself is not checked. Not fixed.
- `rust/tests/models_cars2.mjs`: the Cherokee refusal passes for any `RangeError`, because `vehicle_model_add` returns 0 for every failure. An unknown name also throws. Not fixed: the Wasm export has no error code (models-cars1 owns it).
- `Gator_SimpleDriveline::GetSpindleTorque(0, LEFT)` (undriven axle): the test reads 0 from the CSV and checks only that value. The port has no undriven axle in `SimpleLine` to compute it.
- The CityBus round trip is trivially 0 (see above).

## C++ defects (each read in the C++ text)

- `citybus/CityBus_SolidAxle.h:39`, `:124`: the pure trackbar getters of `ChSolidAxle.h:188/205/224` are not overridden. `citybus::CityBus_SolidAxleFront f("front");` does not compile. CMake still compiles `CityBus_SolidAxle.cpp`. `CityBus_Vehicle` does not use it.
- Wrong-type `static_pointer_cast` (all the suspension classes are siblings under `ChSuspension`, so each cast is undefined behaviour). Input: `GetSpringForce(axle, LEFT)` after Initialize. Right result: the spring force of the suspension of that axle.
  - `citybus/CityBus_Vehicle.cpp:138,142,146,152,156,160,169,172` → `ChSolidAxle` for both axles (ToeBarLeafspring front, Leafspring rear).
  - `uaz/UAZBUS_Vehicle.cpp:138-160,173` → `ChToeBarLeafspringAxle` for axle 1 (`ChLeafspringAxle`).
  - `uaz/UAZBUS_SAEVehicle.cpp:112-134,147` → `ChSAEToeBarLeafspringAxle` for axle 1 (`ChSAELeafspringAxle`).
  - `bmw/BMW_E90_Vehicle.cpp:159-181,190` → `ChDoubleWishbone` for axle 0 (`ChMacPhersonStrut`).
  - `gclass/G500_Vehicle.cpp:138-160,173` → `ChToeBarRigidPanhardAxle` for axle 1 (`ChRigidPanhardAxle`).
  - `gator/Gator_Vehicle.cpp:141-149,161` → `ChSingleWishbone` for axle 1 (`ChRigidSuspension`, which has no shock).
  - `jeep/Cherokee_Vehicle.cpp:133-135` chooses the type by axle, so it is correct.
  These rows are open (live queries of a running vehicle). A port gives the documented value. `compiled_quirks` cannot reproduce undefined behaviour.
- `uaz/UAZBUS_SAEToeBarLeafspringAxle.cpp:219`: `KrotLatA * damping_factor` for spring B. `SaeSpec::rear_lateral_damping_factor` already carries it, with the compiled value in `leafsprings.tsv:718`. This came from an earlier lane.
- Not defects, in my judgement: `jeep/Cherokee_Vehicle.cpp:73` (SIMPLE falls through to shaft brakes; the simple case is commented out) and `jeep/Cherokee.cpp:150` (every tire other than rigid becomes TMeasy, with a printed message). No C++ documentation states a different behaviour, so the compiled behaviour is the only behaviour. The wrapper data reproduces it without `compiled_quirks`.

## Defects for other lanes

- `rust/tests/driveline_locks.rs:169` fails at the lane head and after the merge of `1f031866`: `locks_and_torques_match_cpp`, variant 3, step 125, torque 0.6757436017360973 against 0.6757449905130596 (bound 1e-6). The lane does not change this file. `rust-wheeled-powertrain` changes the lock code (`bb41d961` "Remove the second driveline lock interface"), so it owns this.
- Merge conflict for the lead: `rust/src/vehicle_models/wrapper.rs` and `rust/src/vehicle_models.rs` conflict between this branch and `rust-models-trucks`. This branch registers families in `FAMILIES` (from models-cars1); trucks chains `trucks::WRAPPERS` through `all_models()` on an older wrapper. Both also change the `TABLES` count.
- Cherokee wrapper options: `set_drive_type` and `set_steering_type` other than AWD and rotary arm give `NoVehicleClass`. The C++ `jeep::Cherokee` has no such setters, while the engine, transmission and tire setters are ignored. This is a design choice of the shared wrapper (models-cars1). `HMMWV_Full` with FWD also gives `NoVehicleClass`, but the C++ builds that vehicle with a FWD driveline (`hmmwv/HMMWV_VehicleFull` takes the drive type). That is a defect of models-cars1: input `VehicleModel::new("HMMWV_Full")`, `set_drive_type(Fwd)`, `parts()`; wrong result `Err(NoVehicleClass)`; right result `HMMWV_VehicleFull` with a 2WD front driveline.

## Owners of what the author's report asks for (LEAD item 6)

| Need | File | Owner (open branch that changes the file, or LEAD) | Copy in this lane? |
| --- | --- | --- | --- |
| Shaft brakes in WheeledVehicle | `rust/src/wheeled/sync.rs`, `wheeled.rs` | rust-wheeled-powertrain (changes sync.rs; LEAD gives it WheeledVehicle). rust-models-trucks also changes sync.rs and refuses Duro and U401 for the same reason | No. Only the Unsupported error |
| Six wheels in the wrapper | `rust/src/vehicle_models/wrapper.rs` | models-cars1 (LEAD) | No |
| Simple driveline vehicle in the wrapper | same | models-cars1 (LEAD) | No |
| Tierod bodies of StrutSpec | `rust/src/axle/strut/json.rs`, `strut.rs` | No open branch changes these files. The suspension templates belong to suspension-rest (LEAD). I did not port it: it needs tierod bodies and joints in the strut install and a C++ replay, which is more than the rest of this review allows | No |
| Damping 0.05 of UAZBUS_SAEToeBarLeafspringAxle | `rust/src/axle/sae/json.rs`, `leafsprings.tsv` | Already ported by an earlier lane. The author's claim is stale | No |

## Claims of the author that were wrong

- README: forces "2.2e-16 relative" (measured 2.6e-16). Fixed.
- "SAE toe-bar axle damping" is needed (the report and the PARITY cell). It already exists. Fixed in PARITY.
- `Cherokee_Vehicle.h` rows: "no entry". Fixed.
- "Whole cargo test: 2 failed: driveline_locks and vehicle_cosim_wheeled". LEAD names `wheeled_sync` and `vehicle_cosim_wheeled` as known. At the lane head, `wheeled_sync` passed here (6 of 6) and `driveline_locks` failed. See the suite results below.
- Open rows at the start: the author gives 616. A text count of the audit files at the fork point `886b7eb1` gives 578 (101 audit files at both points). Now: 369 by `check-parity.mjs --open`, counting rows (uaz 98, citybus 45, gator 54, bmw 64, jeep 49, gclass 59). That is 373 after the author's lane and 369 after this review.

## Rows that stay open, by folder

- uaz (98): `UAZBUS.h` 33 and `UAZBUS_SAE.h` 29 (wrapper: simple-map powertrain from wheeled-powertrain, shaft brakes in WheeledVehicle, driven indexes [1, 1] of UAZBUS_Vehicle that no reader takes); `UAZBUS_Vehicle.h` 9 and `UAZBUS_SAEVehicle.h` 16 (installed vehicle, live queries, the C++ cast defect); `UAZBUS_TMeasyTire.h` 8 and `UAZBUS_Pac02Tire.h` 3 (tire visualization rows: the assets are on the vehicle-rest branch).
- citybus (45): `CityBus.h` 29 (wrapper: six wheels, simple-map powertrain); `CityBus_Vehicle.h` 9 (live queries); tires 7 (visualization).
- gator (54): `Gator.h` 32 (wrapper: simple driveline vehicle, simple-map powertrain); `Gator_Vehicle.h` 14; `Gator_TMeasyTire.h` 8.
- bmw (64): `BMW_E90.h` 31 (wrapper, StrutSpec tierod bodies); `BMW_E90_Vehicle.h` 17; four tire headers 16 (visualization).
- jeep (49): `Cherokee.h` 31 (wrapper: simple-map powertrain, shaft brakes); `Cherokee_Vehicle.h` 13 (install with shaft brakes, live queries); `Cherokee_TMeasyTire.h` 4; `Cherokee_Wheel.h` 1 (rim collision cylinder in System::add_wheel).
- gclass (59): `G500.h` 34; `G500_Vehicle.h` 17; `G500_TMeasyTire.h` 8.

## Duplicate work

- None in Rust. The wrapper helper `template()` (`wrapper.rs:675`) overlaps `vehicle_json::Object::part()` (`vehicle_json.rs:346`), but `part()` also requires `Type`. I kept it.

## Gates (after the last fix, at 305f8b3c)

- `cargo clippy --locked --all-targets -- -D warnings`: passed. `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings`: passed. `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps`: passed.
- `cargo test --locked --lib vehicle_models::`: 6 passed. `--test models_cars2`: 8 passed. `--test models_wrapper`: 4 passed. `--test wheeled_sync`: 6 passed (lane head). `--test driveline_locks`: 1 failed (above).
- Release Wasm: `node rust/tests/models_cars2.mjs`: 1414 values, 2.60e-16. `node rust/tests/models_wrapper.mjs`: passed.
- `rustfmt --edition 2021 --check rust/src/lib.rs rust/tests/models_cars2.rs`: passed. `node rust/check-parity.mjs`: passed.

## Whole suite (at 305f8b3c, after the merge of 1f031866 and the last fix)

`CARGO_PROFILE_DEV_DEBUG=0 cargo test --locked --no-fail-fast`: 985 test results, 4 targets failed. None is in a file of this lane. HEAD differs from `1f031866` only in `rust/src/vehicle_models*` and `rust/src/wasm/{vehicle_models,wheeled_sync}.rs`.
- `driveline_locks` locks_and_torques_match_cpp: variant 3, step 125, 0.6757436017360973 against 0.6757449905130596 (bound 1e-6). Owner: rust-wheeled-powertrain (driveline locks).
- `rounded_solids` archives_retain_authored_sweep_and_reject_invalid_dimensions (`rounded_solids.rs:98`): `RoundedBox::from_archive` accepts a box whose 0.75 is replaced by 0. It comes with `1f031866`. Owner: collision-rest or core-rest (geometry archives).
- `terrain_fea` fea_terrain_matches_the_compiled_class (`terrain_fea.rs:67`): step 0.1996032962075583 against 0.19955958947615884. It comes with `1f031866` (`8155496726`, `1bdac71a24`). rust-core-rest changes this test file; owner terrain-rest or core-rest.
- `vehicle_cosim_wheeled` (`vehicle_cosim_wheeled.rs:417`): case 1 before braking 2.23e-1 above 2.1e-1. This is the known failure named in LEAD.
- `wheeled_sync` passed here.

## Package and portability

- `sh rust/package.sh --runtime`: passed.
- `sh rust/check-wasm.sh dist-runtime`: failed with 1 boundary-fuzz defect. Its fuzz self-test passed, and the standalone runtime and simulation checks passed. The defect is a state change on a refused call: `wasm.hmmwv_reduced_add(2, 0.5, 0.01, 9.81, 2, 1e300, 0.1, 10, 10, 1e9, 0, -0)` then `wasm.shaft_try_sleeping(3, 0.1)` returns 0 but changes the state (repro `node rust/tests/boundary_fuzz.mjs <wasm> --repro 1:15:raw`). `rust/src/wasm/hmmwv.rs`, `shafts.rs` and `boundary_fuzz.mjs` are identical to `1f031866`, so the defect comes with the base. Owner: the shaft sleeping export (`rust/src/wasm/shafts.rs:789`; rust-core-system has "sleeping of linked bodies"). I did not fix it.
- Steps "Verify native and WebAssembly checkpoint exchange" and "Prepare standalone package" of rust.yml: I ran each command line. All 206 returned 0, and that includes the last `cmp ../target/wasm.bin ../target/replay.bin`.
- `bash rust/check-portable.sh`: passed ("Offline native and Wasm builds passed, with no Cargo dependencies or Wasm imports").

## What I did not read or run

- I sampled the tables; I did not read them line by line. I read the lane's hunk of `wrapper.rs`, but not the rest of models-cars1's wrapper. I did not read `driveline/simple.rs` beyond `SimpleLine`, the strut, solid, leaf and guided readers beyond the parts named above, or the merged commits of `1f031866` (collision-rest and others).
- I did not verify the author's claim about `rust/src/wheeled/json.rs:459` (driven indexes must increase).
- I did not run the browser steps of rust.yml (Chrome, WebRTC).
