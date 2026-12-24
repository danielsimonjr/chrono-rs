# Review of rust-suspension-rest

Branch `rust-suspension-rest`. Base of the lane `e695e23479`. The author's last commit is `18f68907d2`. I merged origin/main twice (`d8e009be69`, `5d1810bd1a`) and added 13 commits of my own, from `23d34b912c` to `3ad8f00a32`.

The launch message named no merge-queue line, so I merged only origin/main. Pull request 330 (rust-core-motors2, the setpoint rate of ChFunctionSetpoint) is still open and is not in this branch.

## Verdict

In the parts that I read and mutated, the ported code is sound. Of 27 single-line mutations in the new Rust, 26 were caught. The one survivor (8WD central index) is caught by a new test. One mutation (M20, a ThreeLinkIRS hardpoint name) proves less than it seems, because the generator prints those rows through a formula over the PointId names, not through the C++ method (ChThreeLinkIRS reads past its name table). Every lane table regenerated identically with my own build, except for one row that held uninitialized memory. All four mass defects of the C++ axles are real.

The claim that 600 open rows went to 0 is wrong:
- 153 declarations of 20 suspension headers had no audit row at all. I added these rows, each backed by a replay row of that template. Some of them were later reopened by the zero-only rule.
- 186 getter rows have tests that cannot fail (the reference is zero or `none` in every file): 121 in the Ch* audits and 65 in the JSON-class audits.
- 15 of 87 sampled rows failed, which is above the 5% threshold. By folder: suspension 7 of 23, driveline 4 of 13, steering 0 of 11, antirollbar 1 of 11, subchassis 1 of 12, brake 1 of 11, chrono_models 1 of 6.

At the end the lane has 188 open rows: 186 suspension getter rows (reopened), 1 brake row and 1 driveline-reader row. Declarations still without a row are listed in the next section. The 6WD row reopened in `77c435ed55` is in an mrole model audit, not in the six folders.

## Open audit rows (six folders of wheeled_vehicle)

| Folder | Author: before → after | Now |
| --- | ---: | ---: |
| suspension | 474 → 0 | 186 (reopened: tests cannot fail) |
| driveline | 68 → 0 | 1 (GetCentralDifferentialBoxInertia, value dropped) |
| steering | 34 → 0 | 0 |
| antirollbar | 9 → 0 | 0 |
| subchassis | 8 → 0 | 0 |
| brake | 7 → 0 | 1 (ChBrakeShafts::m_locked, n/a reason invalid) |

The suspension and driveline audits gained 153 rows (`205e3a90aa`), all closed. Rows that remain absent: 8 getters of ChGenericWheeledSuspension and the `getLocation`/`getDirection` rows of ChMultiLink, ChSemiTrailingArm, ChSingleWishbone and ChThreeLinkIRS. No replay row of their own template backs them. The steering audits ChPitmanArm, ChPitmanArmShafts, ChRackPinion and ChRotaryArm lack about 40 rows for protected getters and inertia methods. I did not add those rows, because no matching evidence row exists. Also without rows: the twelve JSON-class audits DeDionAxle.h to ToeBarRigidPanhardAxle.h (3 rows each, against 16 to 34 declarations in the header), the four ChShaftsDriveline*.h audits (13 rows each, against 17 to 23 declarations) and ChSimpleDriveline.h (10 rows against 15). These counts come from a line scan of the headers, not an exact parse.

The chrono_models audits of the lane: all 167 rows of the five MAN suspensions and `mrole_DoubleWishbone` are open ("no table of rust/src/vehicle_models holds the class"), as the author's README says.

## Defects (fixed)

| # | file:line | input | wrong result | right result | commit |
| --- | --- | --- | --- | --- | --- |
| 1 | rust/tests/suspension-logs.csv:360,371 | generic/suspension/SolidAxle.json, Bell Crank point-plane | 6 values. Five of them were read past the end of a one-row vector (4.79e-322, 4.65e-310, …) and differed between my build and the committed one | the one value of the vector, 0.0014712757178545234 | `23d34b912c` (generator fix, test first, regenerated table) |
| 2 | rust/tests/driveline_sync.rs | 8WD `lock_central_differential(Some(2))` mutated to engage group clutch 1 | every test passed | the test fails | `10dc5447e6` |
| 3 | rust/tests/suspension_queries.rs | the mass defects | no test showed the documented and compiled values side by side | DeDion 198.41 against 243.41 kg; MultiLink 52.324 against 57.992; SolidAxle 64.157 against 59.157; UAZ push-pipe 168.41 against 153.41; tube inertia swap of the UAZ leaf-spring axle, checked per axis | `f40c19db3f` |
| 4 | rust/audits (20 suspension headers) | 153 declarations | no row | closed rows that cite only getters that suspension-getters.csv holds for that template | `205e3a90aa` |
| 5 | rust/tests/suspension_queries.{rs,mjs}, generic_suspension.{rs,mjs} | load-phase bounds | 1e-3 m/s and 1e-3 kg·m², 150 to 500 times the measured errors (6.9e-6 m/s, 3.8e-6 kg·m²) | 3e-7 m, 5e-5 m/s, 2e-5 kg·m², 1.5e-3 N·m (about five times the measured errors) | `721bad09a8` |
| 6 | rust/tests/suspension_queries.rs:513 | the 3e-7 rotation bound of the MultiLink case | the stated cause ("axes off unit by 2e-5") is false: the axes are unit and orthogonal to 4e-7 | the comment states the measured gap; the cause is unknown (see below) | `d4f80ed680` |
| 7 | rust/audits/ChBrakeShafts.h.tsv:12 | m_locked | n/a: "set to false and never read" (not a valid reason) | open; the port is listed for vehicle-rest | `2f89521b2e` |
| 8 | 24 suspension audits, ShaftsDriveline2WD/4WD, SimpleDriveline | 47 rows citing `rust/src/wheeled.rs SuspensionSpec::from_json`, 29 rows with JavaScript `json` | the item is in wheeled/json.rs; `json` reaches neither ShaftSpec nor SimpleDriveline | `rust/src/wheeled/json.rs`, `addDrivelineJSON`, `addSimpleDriveline` with driveline_simple.mjs | `a445d36e73`, `c3f85f5dd9` |
| 9 | 21 Ch* and 10 JSON-class suspension audits | 186 getter rows (bushing data, camber, toe, inertia products, UseTierodBodies, …) | closed, but every reference file gives 0 or none, so a wrong getter passes | test cell reopened | `79677a34a2`, `1cfe4f3e24` |
| 10 | rust/audits/ShaftsDriveline4WD.h.tsv, mrole_Driveline6WD.h.tsv | GetCentralDifferentialBoxInertia | closed. In fact `driveline/json.rs:68` checks the value and drops it, and models_drivelines.rs:212 copies the reference into the compared row (`actual[9] = row[11]`) | reopened | `77c435ed55` |

## Faults that no test caught

I mutated 27 single lines and restored each one. Faults that survived:

- M18 `driveline/control.rs:91` 8WD LockCentralDifferential(2) → group clutch: survived all driveline tests. **Fixed** by test #2.
- M16 `wheeled/balancer.rs:168` lever 0.5 → 0.4 of the beam length: survived subsystem_reports and generic_suspension, and was caught by vehicle_balancer. No defect.
- From the audit sample (read, not mutated): `UseTierodBodies` constant false, camber without `to_radians`, swapped bushing fields, and the antiroll arm radius doubled (src/antiroll/tests.rs checks only the rejection) would pass their cited tests. The getter rows are reopened (#9). For the antiroll radius and the balancer dimensions, uncited tests (subsystem_reports.rs:370, :387) catch a wrong value, so those rows stay closed.

Caught: compiled mass of the De Dion, Solid and MultiLink axles; tube inertia; degressive stroke coefficient; inch unit of LogHardpointLocations; 8WD compiled spindle torque; 8WD group index; vehicle-frame inertia of the Pitman and rotary arms (both ways); violation tilt and distance-at rotation; rotary centroid; hub radius; coil resolution; SAE rear lateral damping (two ways); simple driveline disconnect and zero-torque band; generic track; ThreeLinkIRS hardpoint name; getSpringRestLength.

## C++ defects (each read in the C++ text)

- `ChDeDionAxle.cpp:288`: `m_mass = tube + 2*(spindle + center + 2*side)` counts the center link and each side link twice. generic DeDionAxle.json: 243.41 kg against 198.41 kg.
- `ChMultiLink.cpp:353`: `getUpperArmMass()` appears twice, and the lateral link is missing. MultiLink.json: 57.992 against 52.324 kg.
- `ChSolidAxle.cpp:432`: the mass omits `getTrackbarMass()`, while UpdateInertiaProperties (line 462) includes the track bar. SolidAxle.json: 59.157 against 64.157 kg.
- `ChLeafspringAxle.cpp:216`, `ChDeDionAxle.cpp:302`, `ChPushPipeAxle.cpp:246`, `ChRigidPanhardAxle.cpp:283`: the tube gets `getAxleInertia()` (the inertia of the axle shaft) on all axes, not `getAxleTubeInertia()`.
- `ChPushPipeAxle.cpp:234`, `ChRigidPanhardAxle.cpp:271`: the mass is tube + 2 spindles only. UAZBUS_RearPushPipeAxle.json: 153.41 against 168.41 kg.
- `ChSolidAxle.cpp:593-599`: prints C(0)…C(5) of the one-row point-plane violation. In Release, Eigen has no bounds check, so the output is uninitialized memory (defect #1).
- `ChSAELeafspringAxle::LogConstraintViolations` is `//// TODO`. `ChLeafspringAxle::LogConstraintViolations` prints 3 of the 4 rows of its guide.
- `ChShaftsDriveline8WD.cpp` GetSpindleTorque: LEFT = `-R2 - R1` and RIGHT = `-T3 - R2` of the differential, without the clutch reactions. The 4WD and 6WD versions subtract the clutch reactions.
- `ChBrakeShafts.cpp:24` sets `m_locked = false`, and no member reads it.
- I accepted the author's other defects (ThreeLinkIRS names, the destructors of the 6WD and 8WD drivelines, UAZBUS_SAEToeBarLeafspringAxle.cpp:219, the remove-visualization leftovers) after a spot check of the C++ text, not a full read.

## Defects for other lanes

- **rust-vehicle-rest, `rust/src/driveline/locks.rs`** (new on that branch): `axle_locks`, `central_locks`, `lock` and the disconnect logic duplicate this lane's `rust/src/driveline/control.rs` (`lock_axle_differential`, `lock_central_differential`, `disconnect`). Keep one, after the merge. Both map 8WD `which` 0,1,2 to group front, group rear and central.
- **rust-vehicle-rest, `rust/src/brake.rs`**: port `ShaftBrake::locked` (always false) with a JavaScript getter and a test, then close `ChBrakeShafts.h.tsv` row m_locked.
- **rust-core-rest, `rust/audits/ChForceFunctors.h.tsv:32`**: the row `class ChApi DegressiveDamperForce` names `rust/tests/tsda.rs`, which never names `Response::Degressive` (check-parity `--rows`: test-unnamed).
- **vehicle models audits** (ARTcar, Cherokee, Duro, FEDA, FMTV, G500, Generic, HMMWV, Kraz, MAN_5t, U401, UAZBUS, mrole 4WD `*_Driveline4WD.h.tsv`): the GetCentralDifferentialBoxInertia rows have the same test that cannot fail (models_drivelines.rs:212 overwrites value 9).
- **rust-vehicle-rest, `rust/src/brake.rs:78-84`**: BrakeSpec::install starts the brake shaft at the spin of the mount body, but ChBrakeShafts creates a ChShaft at speed 0. Input: a brake installed on a spinning mount. Right result: brake shaft speed 0 at installation. No test compares this case with the C++.
- `rust/audits/ChVehicleUtilsJSON.h.tsv` still cites `rust/src/wheeled.rs SuspensionSpec::from_json`; the item is in wheeled/json.rs.

## Not fixed in this lane

- I did not fix this one because I reached the tool-call limit, although no other open lane changes the file. `rust/src/wasm/suspension.rs:201` `suspension_tsdas` rebuilds ReportSuspensionForce and the spring/shock getters from `named_tsdas` and `tsda_query`. It does not call `Axle::report_suspension_force`, `spring_query` or `shock_query`, which 135 audit rows cite for the JavaScript `suspensionQuery`. The results are the same, but the code paths are two. Recommendation: let the export call the Axle methods.
- 88+ getter rows need a data file with nonzero bushing, camber, toe and product values, for example `hmmwv/suspension/HMMWV_DoubleWishboneFront_bushings.json`, added to suspension-getters.sh. The audit sample reports that the readers reject such files. Then the bushing getters are not ported at all.
- MultiLink Lateral-Chassis universal joint: the rotation row differs by 2.75e-7 of 9.80e-3 (side 1) and 1.83e-7 of 8.71e-3 (side 0). Both are relative errors of about 2.1e-5 to 2.8e-5. The axes are unit and orthogonal to 4e-7, and the other universal joints agree to 1e-15. I did not find the cause, so the bound stays at 3e-7.
- 56 audit cells read "X field read by from_json". In two of the sampled rows, no such field exists. I did not correct those cells.
- Constraint violations are compared as norms, not as the components that the C++ prints (the author's decision, documented).

## Not ported (one list)

ShaftBrake::locked; the central differential box inertia of the 4WD/6WD reader; non-empty bushing data of the suspension readers (per the audit sample); the MAN and mrole_DoubleWishbone model tables; the steering-class protected getters as audit rows; the setpoint rate of ChPitmanArm per ChFunctionSetpoint::SetSetpoint (pull request 330, not merged here).

## Claims of the author that were wrong

- "600 open rows closed to 0": 153 declarations had no row, 121 closed rows cannot fail their tests, and 1 n/a reason is invalid.
- "Mutation tests: each new replay fails for every mutation tried": the 8WD central index survived.
- suspension_queries.rs comment: "The joint axes of MultiLink.json differ from unit vectors by up to 2e-5". They do not.
- "suspension-logs … exact": the table held uninitialized memory in two rows.
- The tolerances 1e-3 m/s and 1e-3 kg·m² were "inherited" from axle_replay.rs, but they are 150 to 500 times the measured errors.

## Largest errors (native / Wasm, my runs)

suspension-queries: COM 3.15e-8 m, inertia 3.80e-6 kg·m², force 3.32e-2 N, length 2.04e-8 m, velocity 1.76e-6 m/s, mass 2.8e-14 kg, violations 8.0e-16 m / 2.75e-7 (rotation, MultiLink), shapes 1.2e-15 m; both runs give the same values. generic-suspension: mass 0, center 9.7e-9, inertia 5.7e-7, force 3.3e-2, velocity 6.9e-6, torque 2.7e-4, angle 1.3e-7. subsystem-reports: properties 8.5e-14, violations 3.2e-8, swing 2.8e-11 m / 2.6e-8 rad/s native, 9.1e-11 / 4.1e-8 Wasm. suspension-getters: values exact, functors 4.2e-16. driveline-sync: speed 8.1e-11, torque 5.7e-9 relative. driveline-simple: 5.9e-14 / 5.2e-13. degressive-damper: 1.9e-16. models-drivelines: 1.0e-10 (Wasm). models-leafsprings: forces 2.2e-16, SAE torques 1.19e-15 native, 3.3e-16 Wasm.

## Reference build

`/tmp/ref`: Release, shared, CH_ENABLE_MODULE_VEHICLE=ON, Eigen 3.4.0 from apt (the source was reachable). Proof: `driveline-initial.sh` reproduced the committed table bit for bit. Regenerated: driveline-initial, degressive-damper, suspension-getters, suspension-queries (+logs), generic-suspension, subsystem-reports, driveline-sync, driveline-simple, models-drivelines, models-leafsprings (all 7 outputs). All were identical to the committed tables, except suspension-logs rows 360 and 371 (defect #1).

## Gates

On the tree of `5d1810bd1a` (second merge of origin/main) plus my later audit and test commits:

- `cargo clippy --locked --all-targets -- -D warnings`: pass.
- `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings`: pass.
- `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps`: pass.
- `CARGO_PROFILE_DEV_DEBUG=0 cargo test --locked --no-fail-fast` (whole suite, once): 884 test results ok, 0 FAILED, exit 0.
- `rustfmt --edition 2021 --check rust/src/lib.rs` and the edited tests: pass. `node rust/check-parity.mjs`: pass.
- `sh rust/package.sh --runtime && sh rust/check-wasm.sh dist-runtime`: **failed first** in `rust/tests/vehicle_files.mjs:1052`. The lane had reversed the PRIMAXX spring list to the order of ChHendricksonPRIMAXX::ReportSuspensionForce (ShockLB, then ShockAH), and the test expected the old order. I measured the lengths (0.347, 0.25 m) and forces: they are right. I updated the two order assumptions (`3ad8f00a32`). After that, `check-wasm.sh dist-runtime`: exit 0, and `vehicle_files.mjs`: exit 0. The author's suite run could not see this failure, because check-wasm was not run.
- `bash rust/check-portable.sh`: exit 0.
- "Prepare standalone package": `sh rust/package.sh` exit 0. In dist, `node X.mjs chrono_rs.wasm` exits 0 for test, driveline, uaz, double-wishbone, pitman, steering, three-link, truck, mrole, walking-beam, hmmwv, rack-pinion, independent and guided. I ran these as smoke runs only: without the output redirect and without the paired `cargo run --example` comparison of the workflow. Not run at all: wishbone, rack-loads, hmmwv-full, hmmwv-json, hmmwv-reduced, and every script of the step outside the lane.
- Boundary fuzz: the CI run (seeds 1 to 3) and a full sweep (seed 7, all 2317 exports, 183594 calls, 96 MiB cap) found 0 defects, on the release Wasm built before the second merge.
- Node replays of the lane (nine): pass, on the same pre-merge binary.
- origin/main has 17 commits that this branch does not have at the end. I did not merge them again, so the gates above do not cover them.

## What I did not read or run

- I read the diff in part. I read query.rs (all), control.rs (all), the Wasm suspension, driveline and subsystem exports, the degressive damper, the vehicle-frame inertia changes, and the generator suspension-queries.sh (C++ part). I sampled getters.rs, logs.rs, shapes.rs, violation.rs, report.rs, sae.rs, balancer.rs, generic.rs and generic/json.rs. I did not read line by line: shapes.rs, logs.rs, generic.rs, generic/json.rs, primaxx.rs, checkpoint.rs, mbs_yaml/description.rs, links.rs, powertrain.rs, vehicle_json.rs, the generators other than suspension-queries.sh, or most of the .mjs replays.
- The audit sample (87 rows) was read by a helper, with no mutation runs. I confirmed by hand the patterns I acted on: the citation file, the JavaScript `json`, the zero-only references and the dropped box inertia.
- I ran the nine Node replays and both fuzz runs on the release Wasm built before the second merge of origin/main (`5d1810bd1a`). I did not run them again on the merged binary; the merge changed `chrono.mjs` and `models_drivelines.mjs`.
- I did not compare `rust/src/vehicle_models/drivelines.tsv` and `leafsprings.tsv` with regenerated copies, only the CSV fixtures.
- I did not read five generators (generic-suspension, subsystem-reports, driveline-sync, driveline-simple, suspension-getters) line by line. A helper confirmed that suspension-getters.sh calls the real getters.
- I did not mutate the Wasm exports. The bad-input checks come from boundary_fuzz.mjs only, with no export-by-export rejection test.
- I did not attempt the setpoint-rate check of ChPitmanArm, because pull request 330 is not merged.
