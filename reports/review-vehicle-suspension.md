READY: 81453b93d687a861e4f651090bff3088d0ab48d1

# Report of the lane rust-vehicle-suspension

## Defects repaired

| Defect | Where | Input | Wrong | Right | Commit |
| --- | --- | --- | --- | --- | --- |
| A. Bad tie rod bushing data accepted | `rust/src/axle/strut.rs`, `multi.rs`, `double.rs` (`valid`) | negative or non-finite value in the tie rod `Bushing Data` | the spec was valid | None, world unchanged | 9a167201 |
| B. Unknown tie rod keys ignored | `rust/src/axle/double/json.rs` (`TierodSpec::body_from_object`) | a misspelled key such as `Bushing data` | the key was dropped and the tie rod became rigid | the file is refused | 9a167201 |
| C. Joints that are not the lock joints of Chrono | `rust/src/axle/generic.rs`, `solid.rs`, `truck.rs`, `leaf.rs`, `multi.rs`, `guided/panhard.rs`, `guided/dedion.rs`, and the hub with toe or camber in `rust/src/axle.rs` | any `GenericWheeledSuspension` file, and the axles named here | rows in world axes (`Joint::spherical`, `Joint::revolute`); the tilted hub had the support first | `ChLinkLockRevolute`, `ChLinkLockSpherical`, `ChLinkLockLock` in the axes of marker 2, body order of C++ (ChJoint.cpp:94-140, ChSolidAxle.cpp:327, ChToeBarLeafspringAxle.cpp:303) | 218a3980 |
| C2. The same for the hitch, the torsion connector and the kinematic balancer pin | `rust/src/chassis/connector.rs`, `rust/src/wheeled/balancer.rs`, reader in `rust/src/wasm/wheeled.rs` | trailer with a hitch or torsion connector, MTV balancer | world-axis rows | lock joints (ChChassisConnectorHitch.cpp:44-46, ChChassisConnectorTorsion.cpp:46-51, ChBalancer.cpp:97-99) | 72f12e6a |
| D. No replay of bushed templates from the compiled state; bushed SAE axles had no replay at all | `src/tests/rust/axle-assembly.sh`, `rust/tests/axle_replay.{rs,mjs}` | nine bushed files | a free run that shows growth of old differences; README blamed the C++ code | table `axle-restart.csv`: eight windows of 20 steps for each file, each from the compiled state | 8b7e70c5 |
| E. PRIMAXX shapes could underflow | `rust/src/axle/shapes.rs:427` | a hand-built `GenericAxle` with fewer than two bodies | panic in a debug build | None | 0a4573a4 |
| F. 18 audit rows named an item that does not do what the member does | `PopulateComponentList` rows of 18 suspension headers | - | "field read by from_json" | `Axle::part_bodies`, `Axle::named_joints`, `Axle::named_tsdas` | b82fb75c |
| G. 10 rows wrongly not applicable | `RemoveVisualizationAssets` rows of tracked headers | - | "removes the shapes from a C++ visual model" | closed: `VisualSelection`, `trackRigVisuals(json, parts, select)`, tested by name | 201bd2d6 |
| H. README text | multi-link `links`, subchassis attachments, SAE replay claim | - | contradictions with the code | corrected | 8b7e70c5 |
| I. The implicit hydraulic steps refused the lock spherical joint | `rust/src/physics/hydraulic_implicit/anchors.rs`, `anchors/markers.rs`, `anchors/descriptor.rs` | a world with a trailer hitch and a hydraulic actuator, stepped by any of the four implicit hydraulic steps | `ConstraintFailure` since C2; before C2 the hitch was `Joint::spherical` and could step | the same step as with the point joint. Test first: `a_lock_spherical_steps_as_the_point_joint` | ed01f221, f8367350 |
| J. Bushing data with a `"Type"` refused | `rust/src/axle/double/json.rs` (`PivotSpec::from_object`) | `"Bushing Data": {"Type": "Spherical", ...}` | the file was refused | the key is ignored, as in ChUtilsJSON.cpp:111-129. Test first | a6ac8ce2 |
| K. Order of the PRIMAXX joints in the log | `rust/src/axle/logs.rs` (`named_joints`) | any PRIMAXX axle | "Torquerod revolute" before "Lowerbeam revolute" | the order of `LogConstraintViolations`. Test first | 267024ad |

My first form of C2 broke `placeBalancer` in WebAssembly, because its export read the old hinge kind. `vehicle_balancer.mjs` and `models_subsystems.mjs` found it before the commit; the repair is in 72f12e6a.

Effect of C on the replays of compiled C++:

- `generic_suspension`: length 4.8e-8 -> 9.5e-10 m, velocity 6.9e-6 -> 2.9e-7 m/s, force 3.3e-2 -> 6.9e-4 N, torque 2.7e-4 -> 3.9e-6 N m. The bounds are now 30 times (position) to 14 times (force) tighter, so the old joints fail.
- `axle_replay`: solid spindle position 2.9e-10 -> 7.6e-14 m, truck -> 1.6e-14 m, multi-link 4.7e-11 -> 2.1e-11 m, guided velocity 2.9e-7 -> 8.2e-9 m/s.
- Slightly larger after C, all far inside the bounds: guided position 5.1e-11 -> 6.0e-11 m and spring force 4.7e-4 -> 5.0e-4 N, multi-link velocity 3.4e-7 -> 6.4e-7 m/s at step 10 (position 4.7e-11 -> 2.1e-11 m; the spring force error is the same, 1.23e-4 N). The joints are the ones of ChMultiLink.cpp:236-272.
- Better after C2: trailer with a hitch 1.7e-9 -> 2.5e-11 m, 3.1e-7 -> 1.7e-8 m/s, 3.3e-3 -> 1.5e-4 N.
- The bounds of `axle_replay` are tighter: 1e-7 m, 1e-4 m/s, 0.05 N (were 1e-6, 1e-3, 0.1). No bound was raised.

Restarted replay, largest differences over nine files: position 3.1e-8 m, rotation 3.4e-7 rad, velocity 2.9e-6 m/s, angular velocity 9.3e-6 rad/s. The rotation is the twist of the multi-link rods: the axes in MultiLink.json are 1e-7 longer than a unit vector, C++ builds the joint frame from them as they are and the port normalizes them.

The SAE files of that table use clamp inertias of 1 kg m2 and a lateral stiffness of 1e5 N/m. With the inertia of the data file (5e-4 kg m2) the explicit damping of the torsion springs (1000 N m s/rad) gives c dt / I near 2000 at 1 ms. Checked in C++ itself: with bushings and that inertia the largest speed is 1.5e5 after 160 steps of 1 ms, and stays at 5.51 over 160 steps of 1 us. It is a step size limit of the explicit spring in both codes, not a defect of C++.

## Faults that no test caught, and what was done

Seed of the sample: 20261225, 40 of the 232 changed or closed rows. One scratch copy with run-time switches broke the items.

- Sampled rows: each of the 40 rows was covered by a broken item (27 different breaks). 26 breaks were caught. A getter was broken by its name for all templates at once, so a break shows that the getter is compared, not that each single case is. One was not caught: `getLeafspringBushingData` as documented (ChSAEToeBarLeafspringAxle.h) was compared only in its compiled form. Test added in Rust and JavaScript; the break is now caught.
- Failures by folder: suspension 1 of 30 rows, track_shoe and sprocket 0 of 10 rows. No row was reopened, because the missing check was added.
- `BandShoe::web_segment` inertia: the new test compared the function with itself. It now compares with the inertia of the whole web (ChTrackShoeBandBushing.cpp:46); the break is now caught.
- Joints: every `add_vehicle_joint` call was broken in three ways (moved by 0.1 mm, turned by 0.01 rad, bodies swapped), with the restarted replay as the test. All 13 moves were caught. The turns that passed are of spherical joints, which have no preferred axes. The swaps that passed are generic.rs:357, sae.rs:214, :229, :245, single.rs:251, three.rs:115 and the helper `lock_hinge` (which also orders the bodies of the hub): they pass the whole `axle_replay`, because the swapped joint gives the same motion within the bounds at these small deflections. The unit tests of the templates then caught five of the seven. The two that nothing caught, sae.rs:214 (shackle) and three.rs:115 (three-link), have assertions of the body order since c368ae36. Both breaks are now caught.
- Track parts: six breaks of the installed tracks and their shapes (a shock built without its flag, band treads moved by 1 mm, the web bushing point moved, the first pin of the single-pin chain changed, the sprocket moved by 1 mm, the connector shape 1 % wider): all caught by `track_rig_band`, `track_rig_double`, `track_rig_locked` or `track_visual`. A first form of the sprocket break scaled its location, which is zero in the files, so it changed nothing and was replaced.
- `with_compiled_quirks`, `principal_frame`, the free rotational values of the three bushing kinds and the hinge axis: all caught.

## C++ defects

- SAELeafspringAxle.cpp:167-168 and SAEToeBarLeafspringAxle.cpp:208-209 store "Leafspring Bushing Data" in `m_shackleBushingData`. Read in the C++ text. Input: `"Leafspring Bushing Data"` in an SAE file. The default gives the documented result, `with_compiled_quirks` / `compiledQuirks: true` the compiled one; both are tested.

## Wrong claims of the author

- "Each joint goes through add_vehicle_joint": not true for the generic suspension and PRIMAXX before 218a3980.
- README: the multi-link replay agrees "within 2.7e-6 N". The measured value was 1.23e-4 N before this review too; corrected.
- "LOCK maps to ChLinkLockLock": the function returned None.
- "The compiled C++ axle diverges" for bushed SAE axles as a reason for no replay: both codes diverge for the same step size reason, and a replay is possible.

## The 877 deletions of the author

Three test functions were renamed and none was removed. By file, with what replaces the code and what covers it:

| Removed | Lines | Replaced by | Covered by |
| --- | ---: | --- | --- |
| `axle/double.rs`: `pivot_matrix`, the own joints of `Tierod::install`, the either-or of arm hinge and bushing | 61 | `add_vehicle_joint` in `axle.rs` | `axle-solved`, `axle-unsolved`, `axle-restart` |
| `axle/single.rs`: `Joint::revolute` pivots, one inertia for both bodies, refusal of bushings and tie rod bodies | 43 | lock joints, own inertia with products | `axle-single`, `axle-restart`, `single/tests.rs` |
| `axle/three.rs`, `sae.rs`, `semi.rs`, `strut.rs`, `generic.rs`, `generic/primaxx.rs`: plain joints with fixed IDs | 95 | lock joints or bushings, IDs as options | their `axle-*.csv` tables, `axle-restart` |
| `axle/logs.rs`: fixed joint lists | 43 | lists that skip bushed joints | `suspension_queries`, and the PRIMAXX order test of 267024ad |
| `axle/getters.rs`: "None" and zero results | 28 | values of the specs | `suspension-getters.csv` |
| `axle/shapes.rs`: fixed tie rod lines, fixed body index of PRIMAXX | 13 | tie rod bodies or lines | `suspension_queries` |
| JSON readers (`double/json.rs`, `three/json.rs` and others) | 22+ | readers of the new keys | the readers' unit tests |
| Wasm wrappers and `web/chrono.mjs` | about 90 | records with optional joints and bushing IDs | the `.mjs` replays |
| `tests/axle-semi.csv` | 14 | the same rows, regenerated; they differ in the last digits | `axle_replay` |
| `tests/axle_replay.{rs,mjs}`: variant table with one replacement each, lists of fixed length | 35 | variants with several replacements, longer lists; no case removed | itself |
| `tests/models_cars2.rs`: strut read without its tie rod body keys | 32 | the full file is read | itself |
| `single/tests.rs`, `sae/tests.rs`: checks of `Rotation::Hinge` | 20 | checks of the lock markers | itself |
| Audit rows, README, PARITY | rest | rewritten rows | `check-parity.mjs` |

## Solvers of the restarted replay

C++ (`axle-assembly.sh:154`): `ChSolverSparseQR`, a direct solve, with `EULER_IMPLICIT_LINEARIZED`. Rust: `Solver::BarzilaiBorwein`; for rows without contacts it stops at a residual of 1e-10 or is finished by the active-set correction or a longer solve (accepted up to 1e-9), and the step returns an error when none converges (`joints.rs:1300-1328`). So both sides are converged in each compared step.

## Regeneration

With an own reference build: `axle-semi` and `suspension-getters` are identical; generic, multilink, rigid, sae, single, strut and three differ by at most 8.3e-11 relative; unsolved by at most 5.2e-6 relative (its diverging van case). Not regenerated, because the lane does not change them: leaf, guided, truck, solid, double, arb. The 16 axle tables were missing in `src/tests/rust/regen-map.tsv`; added.

## Duplicates

No open `rust-*` branch changes `rust/src/axle`, the suspension wrappers or these tests. `rust/src/joints.rs` was left alone, because other branches change it.

## Rows left open

The lane covers the suspension and tracked folders. Folder under `src/chrono_vehicle`, open rows, and what they wait for (the reasons in the rows, not checked again one by one):

| Folder | Open | Waits for |
| --- | ---: | --- |
| wheeled_vehicle/suspension | 0 | - (1214 closed, 30 not applicable) |
| tracked_vehicle (top) | 86 | vehicle-level part selection for drawing, contact-family flags at run time, diagnostic logs, constraint report, output and checkpoint database, component registry; also friend declarations and constructors |
| tracked_vehicle/brake | 2 | brake speed getter, brake torque getter |
| tracked_vehicle/driveline | 3 | free choice of the shaft axes, a stored disconnect state |
| tracked_vehicle/idler | 6 | constraint report, component registry; two constructors |
| tracked_vehicle/sprocket | 1 | an ownership row |
| tracked_vehicle/suspension | 6 | constraint report, component registry, bushing data of the arm |
| tracked_vehicle/test_rig | 3 | plot output, user interface text, an ownership row |
| tracked_vehicle/track_assembly | 33 | 24 rows: the ANCF web mesh of ChTrackAssemblyBandANCF; removal of shoes at run time; drawing; ownership |
| tracked_vehicle/track_shoe | 41 | 21 rows: the ANCF_4 web mesh of ChTrackShoeBandANCF; 8 rows: drawing; replay of the shoe mass; bending springs; component registry |
| tracked_vehicle/track_wheel | 2 | two constructors |
| tracked_vehicle/vehicle | 0 | - |

Whole port: main 4653 open, 4245 not applicable, 21967 closed; with the lane 4443 open, 4235 not applicable, 22187 closed. The lane closes 210 open rows and 10 rows that were not applicable.

## Not read or not run

- The joint repairs (C, C2) had no failing test first. The replays passed with the old joints under the old bounds; the tighter bounds of `generic_suspension` were set after the repair.
- The memory limit of 96 MiB for one call was not measured for each changed export. Bad input, the limit of 64 suspensions and unchanged state were tested for `suspension_add_compiled`.
- The reasons of the open tracked rows were not checked again.
- The implicit hydraulic steps still refuse a lock revolute. ed01f221 accepted it for a short time, but `hydraulic_linearized.rs` and `.mjs` state the refusal, so the next commit took that part back and those tests are unchanged. Consequence: the balancer pin and the torsion connector, which C2 turned from hinges into lock revolutes, cannot be stepped together with a hydraulic actuator by these four steps. No test or data file does this.
- 0a4573a4 (a guard against underflow for a hand-built axle) has no test.
- 218a3980 alone was not tested. The tests of `wheeled::tandem` that need the balancer change are in 72f12e6a, so that commit alone probably fails them.
- 9a167201 to ae94f802 were pushed in batches, not one by one.
- The C++ of the track installers was compared through the compiled tables and by six breaks, not line by line.
- The getter table was not compared line by line with the C++ headers; the regenerated table is the proof.

## Gate

Everything ran on `81453b93d687a861e4f651090bff3088d0ab48d1`, the merge of `origin/main` (`b7f73f4b`) into the lane. The runtime, checkpoint, package and portable steps ran in an export of that commit with a build folder reused from an earlier run.

| Check | Result |
| --- | --- |
| `cargo fmt --check` | exit 0 |
| `cargo doc --locked --no-deps` with `-D warnings` | exit 0 |
| `cargo clippy --locked --all-targets -- -D warnings` | exit 0 |
| `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings` | exit 0 |
| `cargo test --locked --no-fail-fast` | exit 0: 6671 passed, 0 failed, 1 ignored, in 1070 result lines |
| `sh rust/package.sh --runtime && sh rust/check-wasm.sh dist-runtime` | exit 0 |
| Checkpoint step of the workflow, with its `grains` lines | exit 0 |
| "Prepare standalone package" step | every command passed, but not in one run; see below |
| `bash rust/check-portable.sh` | exit 0 |
| `node rust/check-parity.mjs` | passed: 4443 open, 4235 not applicable, 22187 closed |
| 118 JavaScript replays, run one by one on the new Wasm file | 118 exit 0 |

- The package step stopped at its second to last command, `node resume.mjs ../target/replay.bin`, with `EEXIST`. The file was a leftover of an earlier run in the reused build folder, and the command does not overwrite. The file was moved away and the last two commands (`resume.mjs` and `cmp`) were run by hand: exit 0. A fresh checkout has no such file.
- The container restarted once during this gate. The first four checks had finished before it. The other checks were run again from their start.
- Whole-vehicle tests, with bounds unchanged: `wheeled_relocate` 2, `wheeled_brake_lock` 2, `wheeled_chassis_loads` 5, `vehicle_cosim_wheeled` 7, `wheeled_sync` 15 passed, 0 failed.
