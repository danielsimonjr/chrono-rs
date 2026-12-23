# Review of rust-suspension-rest

Branch `rust-suspension-rest`. Base of the lane `e695e23479`. The author's last commit is `18f68907d2`. I merged origin/main twice (`d8e009be69`, `5d1810bd1a`) and added 11 commits of my own, from `23d34b912c` to `77c435ed55`.

The launch message named no merge-queue line, so I merged only origin/main. Pull request 330 (rust-core-motors2, the setpoint rate of ChFunctionSetpoint) is still open and is not in this branch.

## Verdict

The ported code is sound. All 18 mutations of single lines in the new Rust were caught except one, which a new test now catches. Every lane table regenerated identically with my own build, except for one row that held uninitialized memory. All four mass defects of the C++ axles are real.

The claim that 600 open rows went to 0 is wrong:
- 153 declarations of 20 suspension headers had no audit row at all. I added these rows, each backed by a replay row of that template.
- 121 getter rows have tests that cannot fail (the reference is zero or `none` in every file).
- 15 of 87 sampled rows failed, which is above the 5% threshold.

At the end the lane has 123 open rows: 121 suspension getter rows (reopened), 1 brake row and 1 driveline-reader row. The 6WD row reopened in `77c435ed55` is in an mrole model audit, not in the six folders.

## Open audit rows (six folders of wheeled_vehicle)

| Folder | Author: before → after | Now |
| --- | ---: | ---: |
| suspension | 474 → 0 | 121 (reopened: tests cannot fail) |
| driveline | 68 → 0 | 1 (GetCentralDifferentialBoxInertia, value dropped) |
| steering | 34 → 0 | 0 |
| antirollbar | 9 → 0 | 0 |
| subchassis | 8 → 0 | 0 |
| brake | 7 → 0 | 1 (ChBrakeShafts::m_locked, n/a reason invalid) |

The suspension and driveline audits gained 153 rows (`205e3a90aa`), all closed. Rows that remain absent: 8 getters of ChGenericWheeledSuspension and the `getLocation`/`getDirection` rows of ChMultiLink, ChSemiTrailingArm, ChSingleWishbone and ChThreeLinkIRS. No replay row of their own template backs them. The steering audits ChPitmanArm, ChPitmanArmShafts, ChRackPinion and ChRotaryArm lack about 40 rows for protected getters and inertia methods. I did not add those rows, because no matching evidence row exists.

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
| 9 | 21 suspension audits | 121 getter rows (bushing data, camber, toe, inertia products, UseTierodBodies, …) | closed, but every reference file gives 0 or none, so a wrong getter passes | test cell reopened | `79677a34a2` |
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
- `rust/audits/ChVehicleUtilsJSON.h.tsv` still cites `rust/src/wheeled.rs SuspensionSpec::from_json`; the item is in wheeled/json.rs.

## Not fixed in this lane

- `rust/src/wasm/suspension.rs:201` `suspension_tsdas` rebuilds ReportSuspensionForce and the spring/shock getters from `named_tsdas` and `tsda_query`. It does not call `Axle::report_suspension_force`, `spring_query` or `shock_query`, which 135 audit rows cite for the JavaScript `suspensionQuery`. The results are the same, but the code paths are two. Recommendation: let the export call the Axle methods.
- 88+ getter rows need a data file with nonzero bushing, camber, toe and product values, for example `hmmwv/suspension/HMMWV_DoubleWishboneFront_bushings.json`, added to suspension-getters.sh. The audit sample reports that the readers reject such files. Then the bushing getters are not ported at all.
- MultiLink Lateral-Chassis universal joint: the rotation row differs by 2.75e-7 of 9.80e-3 (side 1) and 1.83e-7 of 8.71e-3 (side 0). Both are relative errors of about 2.1e-5 to 2.8e-5. The axes are unit and orthogonal to 4e-7, and the other universal joints agree to 1e-15. I did not find the cause, so the bound stays at 3e-7.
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

suspension-queries: COM 3.15e-8 m, inertia 3.80e-6 kg·m², force 3.32e-2 N, length 2.04e-8 m, velocity 1.76e-6 m/s, mass 2.8e-14 kg, violations 8.0e-16 m / 2.75e-7 (rotation, MultiLink), shapes 1.2e-15 m; both runs give the same values. generic-suspension: mass 0, center 9.7e-9, inertia 5.7e-7, force 3.3e-2, velocity 6.9e-6, torque 2.7e-4, angle 1.3e-7. subsystem-reports: properties 8.5e-14, violations 3.2e-8, swing 2.8e-11 m / 2.6e-8 rad/s native, 9.1e-11 / 4.1e-8 Wasm. suspension-getters: values exact, functors 4.2e-16. driveline-sync: speed 8.1e-11, torque 5.7e-9 relative. driveline-simple: 5.9e-14 / 5.2e-13. degressive-damper: 1.9e-16. models-drivelines: 1.0e-10 (Wasm). models-leafsprings: 3.3e-16.

## Reference build

`/tmp/ref`: Release, shared, CH_ENABLE_MODULE_VEHICLE=ON, Eigen 3.4.0 from apt (the source was reachable). Proof: `driveline-initial.sh` reproduced the committed table bit for bit. Regenerated: driveline-initial, degressive-damper, suspension-getters, suspension-queries (+logs), generic-suspension, subsystem-reports, driveline-sync, driveline-simple, models-drivelines, models-leafsprings (all 7 outputs). All were identical to the committed tables, except suspension-logs rows 360 and 371 (defect #1).

## Gates

Clippy native (all targets) and Wasm: pass. cargo doc -D warnings: pass. check-parity: pass. Full boundary fuzz sweep (seed 7, 2317 exports, 183594 calls, 96 MiB cap, release binary built before the second merge): 0 defects. Full native suite: pending at the time of this first commit.

## What I did not read or run

- I read the diff in part. I read query.rs (all), control.rs (all), the Wasm suspension, driveline and subsystem exports, the degressive damper, the vehicle-frame inertia changes, and the generator suspension-queries.sh (C++ part). I sampled getters.rs, logs.rs, shapes.rs, violation.rs, report.rs, sae.rs, balancer.rs, generic.rs and generic/json.rs. I did not read line by line: shapes.rs, logs.rs, generic.rs, generic/json.rs, primaxx.rs, checkpoint.rs, mbs_yaml/description.rs, links.rs, powertrain.rs, vehicle_json.rs, the generators other than suspension-queries.sh, or most of the .mjs replays.
- The audit sample (87 rows) was read by a helper, with no mutation runs. I confirmed by hand the patterns I acted on: the citation file, the JavaScript `json`, the zero-only references and the dropped box inertia.
- I did not mutate the Wasm exports. The bad-input checks come from boundary_fuzz.mjs only, with no export-by-export rejection test.
- I did not attempt the setpoint-rate check of ChPitmanArm, because pull request 330 is not merged.
