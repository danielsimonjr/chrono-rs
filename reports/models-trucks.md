# Review report of the models-trucks lane

Branch `rust-models-trucks`. Reviewed commits of the lane: cacc305e, 713c275c, 2a3ec156, cdbb34ea, 921259a3 (plus the merges 1b91f728, e63d5768, 5744e57a). Review commits: 9a3365ba, cdf061dc, 321c4d4d, d46e8175, b0f693d7.

## Corrections to the brief

- The stated base `1f031866aed673c9ae507b9e0040d0993b3b953b` is not an ancestor of the lane. It is a merge on `rust-collision-rest`. The real merge base with `port-chain` is `886b7eb146`; the diff was read against it.
- No launch message named a merge-queue line. `origin/port-chain` and `origin/main` were already contained in the lane head (0 commits behind at review start and before the last push); no merge was needed.
- `node rust/check-parity.mjs --open FOLDER` needs the `src/` prefix (`src/chrono_models/vehicle/duro`).

## Defects (fixed)

| # | file:line (before the fix) | Input | Wrong result | Right result | Commit |
| --- | --- | --- | --- | --- | --- |
| 1 | rust/src/wasm/trucks.rs:11-14 and :151-157 (`AXLES`, one slot), rust/web/chrono.mjs `addTruckVehicle` | `addTruckVehicle("Duro_Vehicle")`, then `addTruckVehicle("Kraz", {position:[30,0,0.5]})` in the same world, then `duro.suspension(0, 0)` | the spring of the Kraz front axle (the handle read the axles of the truck installed last) | the Duro front left spring (0.30215889859476264 m at rest) | 9a3365ba |
| 2 | rust/web/chrono.mjs `suspension` (check only `axle >= 0`) | `duro.suspension(2 ** 32, 0)` | 0.30215889859476264 m, the value of axle 0 (the 32-bit index wraps to 0); observed on the old Wasm module | RangeError | 9a3365ba |
| 3 | rust/README.md (models section) | — | "The wrappers `Duro`, `Kraz`, `LMTV`, `MTV` and `U401` ... have no port." | Duro and U401 are data of the shared wrapper | cdf061dc |
| 4 | rust/audits/Duro.h.tsv, rust/audits/U401.h.tsv (28 rows each) | — | "The wrapper that builds Duro_Vehicle ... is not ported" | the wrapper is data of `VehicleModel`; the rows wait for shaft brakes in `WheeledVehicle` | b0f693d7 |

Fix 1 keeps one table entry per installed truck with the number of its world (`world_source`), at most `MAX_TRUCKS` = 64 per world; entries of earlier worlds are dropped on the next add. `truck_suspension_query` takes the truck index, which DATA now ends with. JavaScript checks the axle against the axle count of the model (2, 2, 6, 3) and the side against 0 and 1. A test of the 65th truck (refused, world unchanged) is in d46e8175.

## Faults that no test caught, and what was done

Mutations of one line each, on a scratch copy of the crate, native test `models_trucks`:

| Mutation | Before | After |
| --- | --- | --- |
| M1 connector side `point(-p.y)` → `point(p.y)` | caught | — |
| M2 stabilizer bodies without the chassis rotation | caught | — |
| M3 hinge axis about Y instead of X | caught | — |
| M4 rear rocker ball at p5 instead of p4 | caught | — |
| M5 rod inertia components swapped | caught | — |
| M6 `install` with the install frame instead of the chassis reference frame | not caught | equivalent mutant: the chassis reference frame equals the install frame after `install`; no change |
| M7 U401 PAC02 tire class | not caught | caught (cdf061dc: option set 16, PAC02) |
| M8 U401 ANCF tire class | not caught | caught (cdf061dc: every type of the `default:` case builds the class of option set 16) |
| M9 default tire step size | caught | — |
| M10 `spring_query` with the sides swapped | not caught (fixture symmetric at rest) | caught (321c4d4d: every chassis body rolled 0.02 rad, 0.3 rad/s, in the generator and in both tests) |
| M11 Duro PAC89 tire class | not caught | caught (cdf061dc) |
| M12 rod height 0.2 → 0.21 m | caught | — |

Table patterns of the sampled audit rows (one value changed in a table, the named test run): T1 Duro_ToeBarDeDionAxle Watt center mass (models_leafsprings), T2 mrole_BrakeShafts maximum torque (models_parts), T3 Kraz_tractor_Steering pitman products (models_steering), T4 Duro_AutomaticTransmissionShafts upshift RPM (models_powertrain), T5 mrole_Driveline4WD front differential box (models_drivelines), T6 MAN_5t_EngineSimple maximum speed (models_powertrain), T7 mrole_Chassis driver location (models_parts), T8 Kraz_trailer axle 2 location (models_vehicles), T9 mrole_BrakeShafts shaft inertia (models_parts), T10 Duro_ToeBarDeDionAxle Watt side mass (models_leafsprings): all 10 caught.

Not mutated, still open as test gaps:
- `rust/src/wasm/trucks.rs` and the JavaScript wrapper were not mutated. Every test passes speed 0 and spin 0, so the spin mapping of Kraz (`[fl, fr, rl, rr, rl, rr]` and the trailer `[rl, rr]`) and of MTV, and the forward speed, are not compared with C++.
- The Wasm test reads only the six stabilizer body rows, not the ten joint rows (the native test reads both).
- `models-trucks-configs.csv` columns 2-12 (body count, mass, chassis frame, speed, fixed flag), 20-22 (tire mass, step, collision type) and 27-33 (brake locking, contact method, spindle speeds, loads) are read by no test, because the shared wrapper refuses Initialize of both trucks. Option set 10 could be compared with `install_duro(..., 2.5, [1, 2, 3, 4])`; not done.

Tolerances: lengths 1e-12 m and forces 1e-9 N against measured 1.1e-10 N on forces of 1e4 N (after the roll; 9.5e-11 N before); stabilizer 1e-12 m and 1e-15 against 7.1e-16; wishbones exact. No tolerance was changed in the lane or in the review.

## Reference tables regenerated

C++ reference build in /tmp/ref (Release, shared, Chrono_core and Chrono_vehicle, CH_ENABLE_MODULE_VEHICLE=ON; libeigen3-dev needed an `apt-get update` first). The committed generators reproduce every committed table byte for byte: models-trucks.sh (configs, defaults, springs, stabilizer) and `models-wishbones.sh trucks` (trucks.tsv, models-trucks-wishbones.csv, models-trucks-wishbones-forces.csv). The changed generator (option set 16, `disturb`) was run twice; the new configs.csv keeps its 32 old rows and adds two, defaults.csv and stabilizer.csv are unchanged, springs.csv is new.

## Audit sample (40 closed rows)

Families: duro 12, mrole 11, kraz 7, mtv/fmtv 6, man 2, unimog 2. 32 rows name a description key (`vehicle_models.rs json`) and a family test; 10 table patterns covering 22 of these rows were mutated and all were caught; the other 10 json rows follow the same patterns and were judged by pattern. 8 rows are destructors closed as `rust/src/vehicle_models.rs drop … Automatic cleanup`: no test can fail for them (audit-rows.mjs accepts `drop` as an ownership word). The truck audits hold 109 such destructor rows against 23 `missing — n/a: destructor` rows; the two forms mean the same, and no rewrite was done. Failing rows: 0. No row was reopened.

Every `n/a` row of the truck audits (23 rows × 3 columns) has the reason `destructor`, which is valid.

The 10 `test-unnamed` findings of check-parity (`Duro()`, `U401()` and the four setters each, Rust column `trucks.rs WRAPPERS`) are gone: the test now compares `model_classes(name)` with `trucks::WRAPPERS[w]` (cdf061dc).

## Open rows (check-parity --open, indented rows)

| Folder | Base 886b7eb | Head |
| --- | ---: | ---: |
| man | 258 | 247 |
| mtv | 104 | 95 |
| mrole | 120 | 69 |
| kraz | 47 | 34 |
| duro | 53 | 46 |
| unimog | 55 | 48 |
| total | 637 | 539 |

The author's report gives 41 (duro), 43 (unimog) and 529 in total for "evidence column open"; by `--open` the counts are 46, 48 and 539. The review did not change the open state of any row.

What the open rows wait for, by family:
- duro, unimog: wrapper rows (Initialize, Synchronize, Advance, GetVehicle, SetInitPosition and the others): `wheeled::WheeledVehicle` without shaft brakes (wheeled-powertrain, vehicle-rest). Tire visualization rows and LogHardpointLocations: vehicle-rest and suspension-rest.
- kraz: the Kraz wrapper (tractor with trailer) is not data of the shared wrapper; same WheeledVehicle blocker. Visualization and plots.
- mtv: LMTV_Vehicle and MTV_Vehicle with leaf springs have no reader (`wheeled/json.rs`); the LMTV/MTV wrappers; visualization.
- man: the MAN suspensions need a quadratic spring term in `tsda::Response` (114 rows), then the MAN vehicles and wrappers.
- mrole: mrole_VehicleFull, mrole_Full, mrole_Reduced and the wrapper rows.

## C++ defects, checked in the C++ text

| Defect | file:line | Failing input | Verdict |
| --- | --- | --- | --- |
| The getters cast every axle to the toe-bar class of axle 0, undefined for the rear axle | Duro_Vehicle.cpp:269-289, U401_Vehicle.cpp:135-158 (casts to the toe-bar push-pipe class; the rear is U401_PushPipeAxle, U401_Vehicle.cpp:78), LMTV_Vehicle.cpp:153-175, MTV_Vehicle.cpp:179-202 | `Duro_Vehicle::GetSpringForce(1, LEFT)` | confirmed in the text (static_pointer_cast to ChToeBarDeDionAxle on a Duro_DeDionAxle). The port reads each axle through its own template. There is no `compiled_quirks` value: the compiled result is undefined behaviour. The crash of the generator is the author's observation, not reproduced. |
| BrakeType::SIMPLE falls through to BrakeShafts | Duro_Vehicle.cpp:84-88 (prints "Buggy simple brake changed to shafts brake!"), U401_Vehicle.cpp:87-91 | `SetBrakeType(SIMPLE)` | confirmed. The port holds only the compiled choice (shaft brakes); no documented behaviour contradicts it, so no option. |
| Duro and U401 ignore the steering type | Duro_Vehicle.cpp:66, U401_Vehicle.cpp:68 | `SetSteeringType(RACK_PINION)` | confirmed; compiled choice only. |
| The SIMPLE_MAP and SIMPLE engines and the AUTOMATIC_SIMPLE_MAP transmission are commented out in Duro; the defaults then build no powertrain | Duro.cpp:105-110 and :117-119 | `Duro()` then `Initialize()` | confirmed. U401.cpp:103-121 builds only the SIMPLE_MAP pair (confirmed). Compiled choice only. |
| An unhandled tire type falls through to TMsimple | Duro.cpp:166-167, U401.cpp:167-168 | `SetTireType(PAC02)` | confirmed (option set 16). |
| An unhandled tire type builds no tires; the loop then calls SetCollisionType on a null tire | MTV.cpp:176-182 | `MTV`, `SetTireType(FIALA)`, `Initialize()` | confirmed in the text; not run; the MTV wrapper is not ported. |
| Kraz_tractor getters return -1 for an axle out of range | Kraz_tractor.cpp:113-181 | `GetSpringForce(3, LEFT)` | design, not a defect; the port returns None (Rust) and RangeError (JS). |
| Kraz.cpp builds only SIMPLE_MAP/AUTOMATIC_SIMPLE_MAP; LMTV.cpp same tire crash | Kraz.cpp, LMTV.cpp | — | not checked in the text by the review. |
| ChShaftsDriveline6WD never reads the central differential box inertia | ChShaftsDriveline6WD.cpp | — | not checked by the review (the test compares the value of the description with the compiled getter only). |
| `ChVehicle::GetMass` of Duro excludes tires and stabilizer until InitializeInertiaProperties | — | — | not checked by the review. |

## Defects for other lanes

- From the author, not re-checked: rust/src/axle/logs.rs (suspension-rest) lacks LogHardpointLocations of DeDion, ToeBarDeDion, PushPipe, ToeBarPushPipe and other templates; rust/src/tsda.rs (core lanes) lacks a quadratic spring term for MAN; rust/src/wheeled/sync.rs (vehicle-rest, wheeled-powertrain) lacks shaft brakes; rust/src/wheeled/json.rs has no reader for LMTV_Vehicle and leaf-spring MTV_Vehicle.
- Merge conflict for the lead: `origin/rust-models-cars2` changes `TABLES` of rust/src/vehicle_models.rs (16 → 24 entries) and rust/src/vehicle_models/wrapper.rs (130 lines), and this lane has `TABLES` with 17 entries, `trucks.tsv`, the class count 369 in `every_class_renders` and `&super::trucks::WRAPPERS` in `FAMILIES`. Keep both sets of tables and the trucks entry of `FAMILIES`; recompute the class count.

## LEAD.md checks

- The lane writes no wrapper type: the only change of rust/src/vehicle_models/wrapper.rs is the entry `&super::trucks::WRAPPERS` in `FAMILIES` (wrapper.rs:265), allowed by LEAD.md as a small addition that names the need.
- The lane writes no simple-map powertrain, no initial wheel speeds and no brake locking (grep of the lane diff).
- Table rows: the lane adds 96 rows, all `mrole` (trucks.tsv). `origin/rust-models-cars1` and `origin/rust-models-cars2` change no row of the truck families. No row is written twice.
- The lane adds no time-stepped replay, so no free run.

## Claims of the author that were wrong

- README: Duro and U401 wrappers "have no port" (fixed).
- Audits Duro.h, U401.h: the wrapper "is not ported" (fixed).
- Report table: open rows "duro 41, unimog 43, total 529"; `--open` gives 46, 48 and 539.
- Report: the base of the lane named in the brief; see Corrections.

## What was not read or not run

- Not read line by line: the merges of rust-models-cars1 (ARTcar, FEDA, Generic tables, wrapper.rs) beyond the lines that touch trucks; the generators models-wishbones.sh outside the `trucks` option; the tables (sampled only).
- Not mutated: rust/src/wasm/trucks.rs, the JavaScript wrapper, `install_duro` failure paths.
- Not run: the "Prepare standalone package" step of .github/workflows/rust.yml, `sh rust/package.sh --runtime`, `sh rust/check-wasm.sh dist-runtime`. The full `cargo test --locked --no-fail-fast` and `bash rust/check-portable.sh` ran in the background; their result lines are below if they finished before the push.
- Run and passed on the final head: `cargo test --locked --test models_trucks` (7 tests), `node rust/tests/models_trucks.mjs` on the release Wasm module, `cargo clippy --locked --test models_trucks -- -D warnings`, `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings` and `cargo clippy --locked --all-targets -- -D warnings` (after fix 1), `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps`, rustfmt check, `node rust/check-parity.mjs`.

## Suite results

On the final head b0f693d7:
- `cargo clippy --locked --all-targets -- -D warnings`: passed ("Finished `dev` profile").
- `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings`: passed.
- `CARGO_PROFILE_DEV_DEBUG=0 CARGO_INCREMENTAL=0 cargo test --locked --no-fail-fast`: started; NOT FINISHED when these notes were pushed. At that time 60 test targets had passed and 0 had failed. The failing targets of the author's run (driveline_locks, vehicle_cosim_wheeled) and the known failure wheeled_sync are not yet confirmed or cleared by this run.
- `bash rust/check-portable.sh`: queued after the test run; not finished.
- Not run: `sh rust/package.sh --runtime`, `sh rust/check-wasm.sh dist-runtime`, the "Prepare standalone package" step.
