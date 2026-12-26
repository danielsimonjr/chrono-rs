READY: bbfd586da3aade7acdb717775be5198eae5b0a32

# Review of vehicle-tracked2

Branch `rust-vehicle-tracked2`, reviewed on top of main at 7e74325c96.
Audit rows of `src/chrono_vehicle/tracked_vehicle`, `src/chrono_models/vehicle/m113` and `src/chrono_models/vehicle/marder`: 241 open in main, 1 open now, 154 not applicable, 1318 closed. The lane had closed all of them; one is open again.

## The last gate

All on the commit of the first line, one step after the other.

| Step | Result |
| --- | --- |
| cargo fmt --check | exit 0 |
| cargo doc with -D warnings | exit 0 |
| clippy, all targets | exit 0 |
| cargo test --locked --no-fail-fast | exit 0: 1142 result lines, 7211 passed, 0 failed, 1 ignored (a doc example of lib.rs) |
| clippy, wasm32 | exit 0 |
| package.sh --runtime, check-wasm.sh dist-runtime | exit 0, exit 0 |
| checkpoint and grain exchange of rust.yml (5 commands) | exit 0 |
| every command of "Prepare standalone package" | exit 0 |
| check-portable.sh | exit 0 |
| 15 Wasm tests of the lane and its neighbours, one by one | exit 0 |

- `wheeled_sync` and `vehicle_cosim_wheeled` pass here; the known Linux failures did not appear. The change of the chassis loads passes in every wheeled test, native and Wasm.
- A first run of package.sh was stopped by the memory limit of the machine, because other builds ran beside it. The run in the table is a full second run, alone.
- `checkpoint.mjs` was also started once without its fixture files and failed for that reason. With them, as rust.yml runs it, it passes.
- The generated files of the standalone step were deleted. main has moved by 26 commits since the merge; they are not merged, by the rule of LEAD.md.

## Defects fixed in this lane

| # | Where | Input | Before | After | Commit |
| --- | --- | --- | --- | --- | --- |
| 1 | `rust/src/wheeled/sync.rs` `update_chassis_loads` | M113 at 5 m/s with SetAerodynamicDrag(0.6, 6, 1.25), 60 steps with the lag of a compiled run | the kept drag stayed in world axes: 9.5e-9 m/s | ChChassis.cpp:283 sets it in the chassis frame, so it turns with the body: 7.4e-11 rad/s. The bounds 5e-8 and 5e-6 are 1e-9 now | "Hold the chassis loads in the axes of the chassis" |
| 2 | `rust/src/wasm/vehicle_record.rs` `message` | 2 tracks of 1024 shoes with 140 empty bodies each, 936 KB of text | accepted; memory grew to 388 MiB | refused above 2^18 values (an object counts 16); the largest accepted message needs 54.6 MiB | "Bound the values of a vehicle record message" |
| 3 | `rust/tests/models_tracked_contact.mjs`, `rust/web/chrono.mjs` `trackedModel` | a wrong solver, iteration limit, gravity or recovery speed | the Wasm replay passed | `trackedModel` returns `system`, the replay compares it (difference 0) | "Compare solver, gravity and recovery speed in the Wasm replay" |
| 4 | `rust/audits/TrackedVehicle.h.tsv` `Initialize(` | - | closed, but no function installs the vehicle of a JSON file with its forward speed | open; the area of the tracked assembly reads Partial | "Correct the audit rows of the tracked vehicles" |
| 5 | `src/tests/rust/regen-map.tsv` | track-ancf | named an output file that the generator does not write | names `track-ancf.csv` | the same |
| 6 | rows of ChSprocket, ChTrackAssembly, ChTrackShoeDoublePin, ChTrackTestRig, ChTrackedVehicle, M113, Marder | - | remarks or test names that did not hold | corrected | the same |
| 7 | `ChTrackContactManager.h` Process of a rig, `ChTrackedVehicle.h` WriteContacts | - | "analytic test only" | the compiled comparisons exist (18 rig steps, the numbers of the file); the rows name them | "Name the compiled comparisons of the contact manager rows" |
| 8 | Synchronize and Advance | a vehicle on the ground | no replay had contacts | new table `tracked-terrain` | "Replay steps of a Marder on the ground" |

## Steps with contacts

`src/tests/rust/tracked-terrain.sh` steps the real `marder::Marder` on a `RigidTerrain` with ChSolverBB at 150 iterations. The port takes the compiled contacts and starts from Initialize and from the compiled states 400 and 600. The bounds are ten times the change of the compiled step for a move of the chassis by seven units in the last place. They were set before the comparison.

| Step | Contacts | Bound on velocity (m/s) | Error, native | Error, Wasm |
| --- | ---: | ---: | ---: | ---: |
| 0 to 1 | 1502 (1038 with the ground, 44 with the sprockets) | 7.8e-8 | 4.2e-11 | 2.8e-11 |
| 400 to 401 | 1924 (28 with the sprockets) | 1.5e-8 | 2.9e-9 | 2.9e-9 |
| 600 to 601 | 1975 | 1.6e-7 | 3.4e-9 | 1.1e-9 |
| 601 to 602 | 1974 | 9.7e-5 | 7.8e-6 | 5.9e-6 |

The single move of the compiled run gives one sample, not a spread: at state 401 the port differs by twice that change in velocity and by eight times in position, at state 602 by three times in position. The factor of ten covers this.

An M113 on the ground does not reach this accuracy. The causes are item 1 of the next section and both items of the section after it. Long runs cannot be compared state by state: after more steps the compiled M113 with double pins differs from itself by 0.24 to 0.33 m/s for the same small move.

## Defects for other lanes

1. `rust/src/drive.rs:1041`, `rust/src/joints.rs` `chrono_bb` (rust-system-mesh changes joints.rs; rust-models-cars3 and rust-parsers-urdf change drive.rs). A sliding or released simple brake keeps a row with equal bounds. ChLinkLockBrake::UpdateForces applies the torque as a load and has no row unless it sticks. Input: M113 with simple brakes, step 0 on the ground: 766 joint rows, C++ has 764. The converged answer is the same; at 150 iterations it is not. Error 1.5e-9 m/s, with the rows eliminated 3.0e-13. Double pin with the BDS driveline: 7.3e-4 m/s, then 3.1e-13.
2. `rust/src/ancf_core/mesh.rs`, `implicit_step`, `let v = h.solve(rhs)?` (line 2067 on rust-system-mesh, which owns the file). It needs one refinement: `h.solve_accepted(rhs, size, |_| false)?`. Input: case 4 of track-ancf, ten steps of the ring with 8-node shells. Force error 1.1e-4 N, with the refinement 1.1e-5 N; nodes 3.1e-11 m, then 1.3e-12 m. The compiled ring moved by 1 to 4 units in the last place changes by 1.2e-5 to 1.8e-5 N and 7.8e-10 1/m. **The bounds 5e-4 N and 3e-8 1/m of the 8-node ring in `rust/tests/track_ancf.rs` are therefore wider than C++ evidence supports.** They go back to 1e-4 N when the step refines. The test text says so.
3. `SetCollisionSystemType` rows of HMMWV, Sedan, FEDA and ARTcar have the reason that was corrected here for the M113 and the Marder.
4. From the author, not checked again: ChElementShellANCF_3423.cpp:923 with `rust/src/shell_ancf.rs:1005`, the geometric stiffness of a turned reference.

## Seen, not fixed, no lane owns the file

No running branch changes these files, so the fix belongs to this lane. It is not done: both change the row structure of every vehicle on ChSolverBB, need a table of an M113 on the ground, and the first one needs the change of `joints.rs`, which rust-system-mesh owns. `QUESTION.md` asks who does it.

1. `rust/src/shaft.rs` `raw_rows` near line 686 with `rust/src/coupled.rs:187` `projected_sweep`, which lacks `Solver::ChronoBb`. The planetary rows of a BDS driveline are scaled: diagonal 2.9167, C++ 11.667. The BDS numbers of item 1 of the section above need both changes. This patch makes both; it ran with the M113 version of the terrain replay in a scratch copy:

```
diff --git a/rust/src/joints.rs b/rust/src/joints.rs
index a3aafbe84e..719a077b3a 100644
--- a/rust/src/joints.rs
+++ b/rust/src/joints.rs
@@ -1581,11 +1581,22 @@ fn chrono_bb(
         return Err(SolveError::InvalidSettings);
     }
     let sliding: Vec<f64> = friction.iter().map(|f| f[0]).collect();
+    // EXPERIMENT
+    let mut free = free.to_vec();
+    let mut kept: Vec<crate::solver::Constraint> = Vec::new();
+    let mut at = Vec::new();
+    for (i, c) in rows.iter_mut().enumerate() {
+        if i < first_contact && c.lower == c.upper && c.jacobian.len() > 3 {
+            for &(k, j) in &c.jacobian { free[k] += inv[k] * j * c.lower; }
+            c.lambda = c.lower;
+        } else { at.push(i); kept.push(c.clone()); }
+    }
     let (solution, _) = Bb {
         max_iterations,
         ..Bb::chrono_default()
     }
-    .solve_chrono(inv, free, rows, &sliding, BbOptions::default())?;
+    .solve_chrono(inv, &free, &mut kept, &sliding, BbOptions::default())?;
+    for (i, c) in at.into_iter().zip(kept) { rows[i].lambda = c.lambda; }
     Ok(Solution {
         velocity: solution.velocity,
         iterations: solution.iterations,
diff --git a/rust/src/solver.rs b/rust/src/solver.rs
index 38f7459a51..49994e397e 100644
--- a/rust/src/solver.rs
+++ b/rust/src/solver.rs
@@ -59,12 +59,12 @@ pub use descriptor::{evaluate_descriptor, DescriptorDiagnostics};
 /// A sparse row with residual `J * velocity + bias + compliance * lambda`.
 #[derive(Clone, Debug)]
 pub struct Constraint {
-    jacobian: Vec<(usize, f64)>,
+    pub(crate) jacobian: Vec<(usize, f64)>,
     // A boxed lower bound of zero projects like a unilateral row, but
     // Chrono measures violations differently for the two row types.
     unilateral: bool,
-    lower: f64,
-    upper: f64,
+    pub(crate) lower: f64,
+    pub(crate) upper: f64,
     pub bias: f64,
     pub compliance: f64,
     /// Solved impulse, also used as an initial guess when warm starting.
diff --git a/rust/src/coupled.rs b/rust/src/coupled.rs
index 9afa48fd5f..f3818e81fb 100644
--- a/rust/src/coupled.rs
+++ b/rust/src/coupled.rs
@@ -188,7 +188,7 @@ impl Driver<'_> {
         use crate::joints::Solver;
         matches!(
             self.world.joint_solver,
-            Solver::ChronoPsor | Solver::PJacobi
+            Solver::ChronoPsor | Solver::PJacobi | Solver::ChronoBb
         )
     }
```

2. `rust/src/powertrain/shafts/assembly.rs:107`. The gearbox hangs on the transmission block shaft; ChAutomaticTransmissionShafts.cpp gives it the chassis body. Diagonal 2.24701 for 2.19204 (M113), 2.17225 for 2.12154 (Marder). The converged answer is the same. After one step at 150 iterations the powertrain torque is -0.16335 for -0.16445 N·m (M113), -2.4242 for -2.4582 N·m (Marder), and Marder velocities differ by 3.5e-7 m/s for 4.2e-11 with map powertrains. All wheeled vehicles share the code, and assembly.rs:235 documents the choice.

## Bounds

| Bound | Compiled run against itself, moved | Port | Verdict |
| --- | --- | --- | --- |
| 127 shoes, 5e-8 | 4.1e-11 rad/s | 9.5e-9 | not honest: it covered defect 1. Now 1e-9, error 7.4e-11 |
| suspension bushings, 4e-6 rad/s | 1.0e-6 | 8.3e-7 | honest |
| track bushings, 1e-5 rad/s | 2.2e-6 | 1.8e-6 | honest |
| ANCF, 4 nodes, 1e-4 N | 2.1e-5 to 3.6e-5 | 3.3e-5 | honest |
| ANCF, 8 nodes, 5e-4 N and 3e-8 1/m | 1.8e-5 N, 7.8e-10 1/m | 1.1e-4 N, 3.4e-9 1/m | too wide, item 2 of the defects for other lanes |

The bushing Jacobians are forward differences of 1e-8 (ChLoad.cpp:449).

## Sample of the closed rows

40 rows with seed 20261225: 28 of the rows of this lane, 12 of the older ones. 30 mutants were made, 23 in the sampled items and 7 in the readers near them. All 30 make a test fail; the 23 fail the test that the row names. No folder has a failing pattern: 0 failures in the brake, driveline, idler, sprocket, suspension, assembly, shoe and wheel folders, 0 in m113 and marder. Sampled rows without a fault of their own, for which only the existence of the item, the JavaScript name and the test was read: the constructor of `DoublePinShoe`, `SetChassisVehicleCollide`, `GetNumElementsLength`, `M113::Initialize`, and the constructor rows whose name field is that of mutants 6 and 8. The reasons of the 154 rows that do not apply were read: 125 destructors, 26 handles of the Irrlicht and VSG back-ends, 2 collision system types and 1 solver hook. No reason is effort alone.

The faults of the first batch, one value or branch each: step size of advance; damping, contact material and tension of the ANCF belt; moment on a shoe; radius of the gear mesh; name of the axle; name of the brake; shaft brake torque; template name; roller output; idler wheel in the component list; spring angle; mass of a band shoe; a plane of the sprocket contact; render flag; guide pin type; SetBrakeType; brake shaft inertia; disconnect; arm inertia; wheel joint frame; sprocket contact torque. The second batch, in the readers and the differential of the same folders: belt width, shoe height, axle inertia, gear inertia, idler radius, suspension location, differential bias. The unchanged copy passes each of these tests.

## Faults that no test caught

- A wrong solver, iteration limit, gravity or recovery speed in the Wasm replay: test added (defect 3).
- The drag kept in world axes, and any fault up to 5e-8 on the 127 shoes: bound tightened (defect 1).
- Any fault of the contact path of a stepped vehicle: table added (defect 8).
- The memory of a record message with many empty objects: test added (defect 2).
- The memory of `vehicle_model_tracked_belt` at its largest web has no test in the tree. A scratch script measured it, see below.
- A force error up to 5e-4 N and a curvature error up to 3e-8 1/m of the 8-node ANCF ring still pass.

## Wasm exports

- `tracked_sync_advance` with NaN, both infinities, -1, 0, 5e-324, 1e300 and the largest number: refused, the state is unchanged.
- `tracked_sync_synchronize` with NaN, a wrong count, 2^31 - 1 and NaN forces: refused, unchanged. Forces of 1e300 N are accepted and the next step is refused without a change.
- Modes, sides and flags one above the largest: refused, unchanged.
- 300 queries: memory constant at 5.2 MiB. 40 installations after `reset`: 5.4 MiB. A second vehicle in one world is refused.
- `vehicle_model_tracked_belt` (scratch script, no test in the tree): the finest webs that it takes, 16 x 26 (4 nodes) and 4 x 41 (8 nodes): 81.8 MiB; one more element is refused. 40 repeated calls do not grow it.
- The largest accepted input and one above for `track_ancf_belt`, `track_ancf_motion`, `track_gear_mesh`, `track_rig_plot`, `track_rig_record`, `vehicle_model_tracked_contact`, the record messages and `track_contact_manager` are in the tests of the lane, with the memory below 96 MiB.
- One accepted step of 1000 s moves the vehicle by 4.5e8 m. The states of the bodies stay finite and further steps are accepted, but `state()` is refused from then on. There is no trap. The cause is not established. A step of 10 s does not show it.

## Reference tables

All 11 generators of the lane ran with a reference build made here. Every table is equal byte for byte. `tracked-terrain` is new.

## C++ defects

All in `src/chrono_vehicle/tracked_vehicle` unless a path is given. Each was read in the C++ text. The default is the documented behaviour and `compiled_quirks` the compiled one; a crash has no counterpart.

| Place | Failing input |
| --- | --- |
| ChTrackAssembly.cpp:432, :455 | checkpoint of a track with two shoes in different states: both store shoe 0 |
| ChTrackAssembly.cpp:424, ChTrackSuspension.cpp:70 | checkpoint of any track: the road wheels are stored twice |
| ChTrackAssembly.cpp:254 | SetOutput(true): shoe 0 only |
| ChTrackAssembly.cpp:268, :273 | GetBodyList: no idler wheel and road wheels |
| ChTrackAssembly.cpp:161, ChTrackedVehicle.cpp:350 | inertia of parts with a mass other than 1 kg: the shift has the mass squared |
| ChIdler.h:94, ChTrackSuspension.h:128 | GetType: a member that nothing assigns |
| ChTrackShoeBandBushing.cpp:209 | component list with output off: empty |
| ChTrackShoeSinglePin.cpp:88, ChTrackShoeDoublePin.cpp:324-331 | EnableTrackBendingStiffness(true) switches the springs off |
| ChTranslationalDamperSuspension.cpp:175-176 | arm at 0.06 rad: the report says 0.12 |
| ChTrackedVehicle.cpp:490 | component list: no driveline and rear chassis |
| ChTrackAssemblySegmented.cpp:48, ChTrackShoeDoublePin.cpp:125-127 | wrong sign of the wrap, wrong axis |
| ChDistanceIdler.cpp:114 with src/chrono/physics/ChLinkLockLinActuator.cpp:24 | the actuator keeps its default offset of 0.1 m |
| ChTrackBrakeSimple.cpp:72, ChTrackDrivelineBDS.cpp:122 | braking 1 and steering 1: twice the maximum torque |
| ChTrackDrivelineBDS.cpp:149 | disconnected driveline: the last torque stays |
| track_assembly/TrackAssemblyBandANCF.cpp:214, :220 | steel data of the file go to the rubber layer and are lost |
| ChTrackShoeBandANCF.cpp:353, :490 | inertia of the whole belt in each shoe; tension of the first node only |
| ChTrackAssemblyBandANCF.cpp Assemble, :52 | no collision system, or no shoes: null pointer |
| src/chrono/utils/ChBodyGeometry.cpp:164 | COLLISION visualization of hulls: nothing |
| src/chrono_vehicle/ChPart.cpp:408 | component list with a rotational spring: dangling reference |
| src/chrono_vehicle/ChEngine.cpp:27 with ChPart.cpp:65, ChTransmission.cpp:44 | component list of a shaft engine: null shafts, because the list is made before the shafts |
| Marder_TrackShoeSinglePin.cpp:132, M113_TrackShoeDoublePin.cpp:115 | visualization MESH: the file does not exist, crash |
| M113 and Marder assemblies | SetBrakeType is ignored |

## Claims of the author that were wrong

- "9.5e-9 on 127 shoes" as the accuracy: it was a defect of the port.
- The 8-node ANCF bounds "come from the sensitivity to one unit in the last place": they do not (the test text is right, the report is not).
- `src/chrono_vehicle/ChBodyGeometry.cpp` is `src/chrono/utils/ChBodyGeometry.cpp`.
- "The three folders have no open audit row": one closed row had no Rust item.
- The gap that no vehicle steps with contacts was stated openly, but the rows were closed.

## Shared files that this lane changes

A merge with rust-models-man and rust-models-cars3 meets these.

- `rust/src/wheeled/sync.rs`: `ExternalLoad`, `add_chassis_load`, `world_load`, `update_chassis_loads`; `WheeledVehicle::add_load` and `update_loads` call them. Loads are in chassis axes now.
- `rust/src/wheeled/test_rig/output.rs`: `PlotClock`, used by `RigPlot::{new, due}`. `rust/src/wheeled/test_rig.rs`, `rust/src/wheeled.rs`: exports.
- `rust/src/wasm/wheeled_sync.rs` `commit`; `rust/src/wasm.rs` `joint_solver_code`.
- `rust/src/physics.rs` `System::set_torsion_law`; `rust/src/links.rs` `Link::set_law`; `rust/src/solver/refine.rs` `MAX_DENSE_ROWS`, `sparse_step`; `rust/src/driveline/control.rs` `disable_planetary`; `rust/src/tire_fea` `ShellElement`, `RimConnection::new`.
- Also changed by other branches: `rust/src/vehicle_models.rs` and `rust/src/wasm/vehicle_models.rs` (man, trucks3, cars3), `rust/check-parity.mjs`, `rust/web/chrono.mjs`, `rust/src/vehicle_cosim/tracked_vehicle.rs`, `rust/src/wasm/vehicle_cosim_tracked.rs` and `rust/tests/vehicle_record.*` (cosim), `rust/src/physics.rs` (system-mesh, parsers-urdf).

The comparison with the open branches covers the changed files, not every function: no second implementation was found in them. Two pairs in the lane do related work: `contact_material` with `set_materials`, `material_data` with `set_smooth_materials`.

## Rows that stay open

- `src/chrono_vehicle/tracked_vehicle/vehicle`: `TrackedVehicle.h Initialize(`. It waits for a function that installs a `TrackedVehicleParts` in a `System` with the forward speed. `TrackedModel::initialize_in` does it for the two model classes.

## Not ported

- Detection of the contacts of a tracked vehicle: the caller gives them.
- A smooth-contact vehicle stepped against compiled Chrono.
- The M113 with ANCF bands in a `System`; `AncfMotion` steps a belt without wheels.
- Double-pin shoes with two connectors and without track bushings in a `System`.

## Not read or not run

- The generators `models-tracked.sh`, `models-tracked-visual.sh` and `vehicle-record.sh` were run and their diffs read in part.
- The remaining two thirds of `rust/tests/track_ancf.rs` after the ring tests and parts of `tracked_record.rs` were run, not read line by line.
- 10 of the 40 sampled rows are constructors or names whose fault is covered by the mutant of the same record field, not by one of their own.
- The two patches of "Defects for other lanes" (1 with 2, and 4) ran in a scratch copy with the tests named there, not with the whole suite.
- Tests that the last gate does not run: `rust/tests/checkpoint.mjs` and `grains.mjs` ran as separate steps; the browser tests, the C# binding and the macOS and Windows jobs of rust.yml did not run.
