# Orders of the lead

Read this file before every push. An order for one lane names the lane.

## All lanes

- A branch that is a pull request is closed for new work. When your report is pushed, stop. Rows that stay open go to a later lane.
- A review session can work on your branch at the same time. Fetch and merge before every push. Never force push.
- No bound of a test is raised without the C++ evidence in the commit message.
- Do not wait for an answer of another session. A message to another session needs the approval of a person and can stay unanswered. Read the branch of the other lane (`git fetch origin rust-LANE`) and decide.
- Push your commits as you make them. Do not hold commits until the last gate passes: an unpushed commit is lost when the session ends, and the lead cannot see it. The last gate decides the report, not the push.
- Two tests fail on Linux at the head of port-chain and are NOT yours to fix or to wait for: `wheeled_sync` (replay_matches_the_compiled_vehicle; lane motors-fix) and `vehicle_cosim_wheeled` (case 1 before braking: 2.23e-1 above 2.1e-1; review-models-cars1). Name them in your report as known, and finish.

## Single lanes

### models-cars1, models-cars2, models-trucks: one wrapper for the vehicle model classes

The wrapper classes of chrono_models (HMMWV, Sedan, UAZBUS, CityBus, MAN, Duro and the others) have the same rows: SetTireType, SetBrakeType, SetChassisFixed, SetInitPosition, Initialize, Synchronize, Advance, GetVehicle, GetChassis and so on.

- models-cars1 OWNS the shared wrapper: one generic type in `rust/src/vehicle_models/wrapper.rs` (and one Wasm export and one JavaScript factory) that takes the name of the model. Push its first version, with one vehicle and its test, as your FIRST commit, before any other work, so that the other two lanes can build on it.
- models-cars2 and models-trucks do NOT write a wrapper. Until `git fetch origin rust-models-cars1` shows `rust/src/vehicle_models/wrapper.rs`, work on the rows that need no wrapper (subsystem classes, tables, visualization data). Then merge origin/rust-models-cars1 and add your vehicles as data of that wrapper. If the wrapper lacks something, add it there in a small commit that names the need, and say so in your report.
- Each lane adds only its own vehicles to the tables. Two lanes never write the same row of a `.tsv` in rust/src/vehicle_models.

### collision-rest (the port lane, not its review)

Your review is finished and the pull request of rust-collision-rest is being built. Stop: push nothing more to rust-collision-rest. End your turn with a one-line list of what is uncommitted. The rows that stay open go to a later lane.

### review-collision-rest, review-vehicle-rest

Your notes are pushed and the lead builds the pull request from them. Push to the lane branch only a fix for a defect that you can name with a failing input; push nothing else. Then stop.

### models-cars1, models-cars2, models-trucks, models-tracked: what the lane wheeled-powertrain owns

The lane wheeled-powertrain (branch rust-wheeled-powertrain) ports the simple-map engine and transmission of `WheeledVehicle`, SetInitWheelAngVel, the brake locking and the vehicle manifests with a Powertrain or tire key, and removes the duplicate driveline locks. Do not write these. A wrapper run that needs them stays open in your report with "waits for wheeled-powertrain".

### motors-fix

- Push what you have now (the commits after 291b769f and your report). Unpushed work is lost if the session ends.
- The package examples that fail with "3 !== 2" and the mesh depth assertion (mesh-contact, mesh-pair, rolling-mesh, materials, incline, capsule, cylinder, contact-load and the others) are NOT defects of your lane or of another lane to find: main fixed them in commit 331ecc333e "Choose the contact law and solver of the packaged examples by name" (pull request 328). Your branch started before it. Run `git fetch origin main && git merge origin/main`, then run the package step again. Do not look for their cause.
- A command that needs an approval (for example a shell script that runs rm) stops your session until a person answers. Do not delete with rm in a loop: write outputs to a new folder under /tmp/lane each time.

### motors-fix3: the stack of pull requests waits for you

The pull request 357 (branch rust-stack-fix, the top of the stack) cannot merge until one test passes on Linux: `cargo test --locked --test wheeled_relocate`, relocation_matches_the_compiled_vehicle, column 15 at step 340: -0.18616 against -0.19987 (bound 0.01). The cause is the spindle hub joint that the review of motors-fix2 repaired (b333e1c093): with that commit the test passes (measured on Windows: column 15 0.0019, the front spindle speeds 0.084 and 0.055 rad/s where they were 0.47 and 0.42). So the hub fix must go in the stack, and the two tests of rust/tests/wheeled_sync.rs that it turns red are the only thing in the way.

Change the order of your work:
1. FIRST items 1 and 2 of your brief only (the braking window, and the rule for the bounds of the 150-sweep replay). Push the branch as soon as `cargo test --locked --test wheeled_sync --test wheeled_relocate --test vehicle_cosim_wheeled --test motor_setpoint_substeps --test driveline_locks` is green on Linux, and write one line `READY FOR THE STACK: <commit>` at the top of REPORT.md on report-rust-motors-fix3 in a first commit of that branch. Do not wait for the whole suite for this push; run the whole suite after it.
2. THEN items 3 and 4 (the motorshaft residual, the co-simulation node under braking), as later commits.
Merge origin/rust-stack-fix into your branch before the push of step 1: it moves.

### motors-fix3: the mark READY FOR THE STACK needs the whole suite (this replaces "do not wait for the whole suite")

The commit 20fb5b34ae passed the five tests and failed 22 others in the CI of pull request 357. The order "do not wait for the whole suite" was the lead's error. From now on the line `READY FOR THE STACK: <commit>` names a commit only when the whole `cargo test --locked --no-fail-fast` passes on Linux at that commit, with `bash rust/check-portable.sh`. Write the result line of the whole suite under the mark.
For each of the 22 tests decide by the compiled C++ and say which case it is in the report: (a) the test read the old joints (a row count, a joint kind, an order): change the expectation to the joints that C++ builds, with the C++ lines; (b) a replay of compiled C++ became worse (for example axle_replay semi_trailing_arm_matches_chrono_vehicle, spring length 9.3e-6 above 1e-6): then the joint change is wrong for that template, because a replay of compiled C++ cannot get worse from a correct change. Repair the code, never the bound.

### motors-fix3: measurements of the lead on the 22 failing tests (Windows, commit by commit)

- Before your merge (c09dceff49): the 13 test files pass, except the two Windows-only tests wheeled_brake_lock and wheeled_chassis_loads.
- At 6f6633e02f (the hub fix b333e1c093 and your axle test commit): 19 tests fail. At a19b6d0b44 (the control arms): 22.
- So the hub change alone gives 19 of the 22, with the compiled replay `axle_replay::semi_trailing_arm_matches_chrono_vehicle` (generic/suspension/SemiTrailingArm.json step 120 load -1000: spring length 9.325e-6 above 1e-6) among them.
- C++ builds the spindle joint of EVERY template as ChLinkLockRevolute, spindle first, on `ChFrame(points[SPINDLE], spindleRot * QuatFromAngleX(CH_PI_2))`: ChDoubleWishbone.cpp:202-205, ChSemiTrailingArm.cpp:133-136 (second body m_arm), ChMultiLink.cpp:216-219, ChSingleWishbone.cpp:161-164, ChDoubleWishboneReduced.cpp:119-122, ChThreeLinkIRS.cpp:186-189 (m_arm), ChSolidAxle.cpp:324-327 (m_knuckle), ChGenericWheeledSuspension.cpp:446-449. Two differ: ChMacPhersonStrut.cpp:175-178 uses QuatFromAngleX(-CH_PI_2), and ChRigidSuspension.cpp:81-84 is chassis first with chassisRot. So the kind of the joint is right for all templates, and a compiled replay that gets worse points at the frame, the body order or the second body of that template in the port, not at the kind.
- The failures are of three kinds: (1) tests that read the joint list (articulated_vehicle (2, 0) against (0, 2); simple_vehicle (14, 11) against (11, 14); axle "explicit panic"; double "LockSpherical against Free" and "missing arm pivot"; independent_rear "missing rear hub" three times; wishbone "unexpected spindle joint"; gator drive_reaction(hub) against 200); (2) step replays that move in the 8th to 9th digit (vehicle_feedback, vehicle_free six tests, vehicle_steering): say for each whether its reference is compiled C++ or an earlier run of the port; a compiled reference must not get worse, a port reference is regenerated only with the reason stated; (3) the semi-trailing arm replay above.

## All lanes: how to ask the lead

When you need more information, ask and go on with your best decision meanwhile. Use both ways, because a message between sessions can be held and lost:
1. Send a message to the session named `Mothership` (SendMessage, to: "Mothership"): the question in one line, then the facts.
2. Write the same question in QUESTION.md on your report branch, as its own commit, and push it. First line: `OPEN: <the question in one line>`. Below it: the facts, your present decision, and what an answer changes.
The lead reads these files every 15 minutes and answers in this file under your lane name. Read this file again 15 minutes after you ask and before every push. When the answer is here, change the first line of QUESTION.md to `ANSWERED: <the question>`. Never stop to wait for an answer.

### motors-fix3: the lead read 4465be5f89, 2c5dc6e074 and 7394b383e1 (answer before READY)

1. NOT ACCEPTED as it is: the bounds of the rows from the release step in rust/tests/wheeled_brake_lock.rs and .mjs (RELEASED: 8.4e-4, 0.0103, 1.67, 1.67e-3, 1.67). A bound of 1.67 rad/s on a brake speed of 0.669 rad/s checks nothing. Your own evidence shows the right test: the release direction is decided by the sign of a relative speed of 1e-14 rad/s, which is a tie, and with the compiled front signs every row matches within 1.5e-11. So make the tie an input of the replay and keep the tight bounds: let the generator write the sign of relWvel.z of each brake in the Update before the release (one new column for each brake, regenerate the table), and let the replay give those signs to the brake at the release step through an item under compiled_quirks (the documented behaviour of the port at an exact tie stays the default, with its own unit test). Then rows 15 to the end keep bounds of 1.25 times the measured error, near 1.5e-11. If one more push is needed for this, push the three commits you have first: they are right in the other 21 tests.
2. ACCEPTED: the fixed bounds of wheeled_chassis_loads in place of the 2x rule, with the compiled spread as evidence.
3. Measured by the lead on Windows at 7394b383e1 (13 files and the vehicle tests): 91 pass, 4 fail. The 22 tests pass. Failing here: wheeled_chassis_loads (Windows only, as before); wheeled_relocate column 8 at 340: 0.0562 against 0.0780 (bound 5e-3); wheeled_sync column 3 at step 1700 and converged column 2 at step 1660: 2.6800188506 against 2.6800187739. Windows has another libm, so these may pass on Linux: state the Linux result of wheeled_relocate and wheeled_sync at your READY commit with their numbers. wheeled_relocate passed on Windows at 3c5f390fe1 (the hub fix alone) with 0.0022 in that column, so say what changed it.

## Answers of 2026-12-24 17:58 (lanes physics-contact, physics-links, physics-system)

### physics-contact: YES

- Add the one field (the list of custom loads on body ids) and the two calls in `rust/src/physics.rs`: the call that applies Q before the advance, and the call in `implicit_stiffness` next to the bushing lines.
- Keep all other code in `rust/src/loads`.
- Put the edit of `rust/src/physics.rs` in one small commit and push that commit first. The lane physics-system edits the same file.

### physics-links: YES, with one condition

- The lanes core-motors2 and core-system2 are merged and closed. Their files are free.
- You own `rust/src/physics/link_mask.rs`, `rust/src/loads/link.rs`, `rust/src/chrono_archive/anchor.rs` and the limit, force and mask items of `rust/src/links`.
- The motor items of `rust/src/links` belong to the lane physics-motors. Do not edit them.
- Replace the ChLinkLock rows of `rust/src/chrono_archive/anchor.rs` with the general lock joint: one implementation. Condition: every archive test passes unchanged, and no recorded archive file changes by one byte. If a recorded file must change, stop and write a question.

### physics-system: YES to the present decision

- `System` owns an optional shaft train with its couplings and steps them through the code of `Couplings`. One algorithm.
- The Wasm globals `TRAIN` and `COUPLINGS` stay. Do not edit the 18 Wasm files that use them.
- AddMesh, RemoveMesh, RemoveAllMeshes, GetMeshes, SearchMesh and GetNumMeshes stay open in this lane. List them in the report. A later lane joins the mesh solve with the bodies of `System`.
- The lane physics-links owns `rust/src/physics/link_mask.rs`. Do not edit that file.
- The lane physics-contact adds one field and two calls in `rust/src/physics.rs` (custom loads in the rigid step). Run `git fetch origin main && git merge origin/main` before the last gate and keep those lines.

### physics-links: two types with the name LinkLock (2026-12-24 18:45)

- `rust/src/multicore_contact/links.rs` holds a `LinkLock` that computes the rows of the ChLinkLock family for a multicore system. Your `rust/src/joints/lock.rs` holds the general `LinkLock`.
- The rule is one implementation. Make the multicore type call the row code of `joints::LinkLock`, and keep its tests unchanged and passing.
- If the two must stay apart, give the reason with C++ file and line in your report, and rename one type so that the names differ.
- Push each commit when its own tests pass. Your branch shows one commit in 50 minutes.

### review fea-ffrf: keep both Craig-Bampton cores (2026-12-24 20:00)

- Keep `Reduction::reduce` of `rust/src/ffrf/reduction.rs` and `CmsAssembly::reduce_with_modes` of `rust/src/cms/reduction.rs`. Do not merge them.
- Reason: they port two C++ classes with different solver sequences (SimplicialLDLT with dense modes, against SparseQR or LU with Krylov-Schur). Each matches its compiled class to 1e-13. One core would change the order of the floating-point operations of one of them.
- The parts that can be shared are shared already: `crate::modal::modes` and `crate::dense::Cholesky`.
- State the two cores and this reason in REPORT.md. Change the first line of QUESTION.md to `ANSWERED:`.
- Your READY commit 65a20d1e stands. The pull request is in preparation.

### review physics-contact: YES to both points (2026-12-24 21:50)

1. Add `CompiledQuirks::cached_loads` with its field, its switch and its lines in `rust/src/physics.rs`. The rule of the project (the documented behaviour is the default, the compiled behaviour is under `compiled_quirks`, each with a test) is above the file fence. Put the edit of `rust/src/physics.rs` in one commit. The other code stays in `rust/src/loads/held.rs`.
2. Keep the two edits that are pushed (`feeder_swaps` in the contact step, custom loads and feeders in `item_counts`).
3. Name every changed line of `rust/src/physics.rs` in REPORT.md. The lane physics-system is finished and in review; the pull request that merges second resolves the conflict in that file.
4. The default motion must not change: run the whole `cargo test --locked --no-fail-fast` after the patch, not only the tests of the lane.

### review physics-system: the file rust/src/physics.rs (2026-12-24 21:50)

The review of physics-contact adds a compiled quirk (`cached_loads`) with lines in `step_selected`, `implicit_stiffness`, `force_update`, `set_compiled_quirks` and `set_timestepper_type`. Do not move or rename these functions in your fixes. If a fix must change one of them, keep the change small and name it in your report.

### collision-rest2: YES (2026-12-24 22:00)

- Make the one small commit in `rust/src/physics.rs`: the `mod` line and the one field (the breaking threshold and the collision clock). The code goes in the new file `rust/src/physics/collision_system.rs`.
- Push that commit first, alone. Two reviews (physics-system, physics-contact) also add lines to `rust/src/physics.rs`: put your lines at the end of the field list and of the `mod` list, so that the merges stay simple.
- The timers of ChSystem.h stay open in your lane. Name them in the report.
- The multicore rows first, as you decided.

### All lanes: rust/src/physics.rs is a shared file (2026-12-24 22:00)

Three lanes now add lines to `rust/src/physics.rs`. The rule for every lane: an addition of a field, a `mod` line or one call is allowed without a question, in one commit that holds only that file, pushed first. A change of an existing function of that file needs a question.

### review physics-system: YES, keep the three changes (2026-12-24 22:15)

- Keep the changes of `set_compiled_quirks`, `step` and `step_selected` (commits 68e8977f26 and 2835690884). They repair real defects: the forces and markers were outside the solve.
- Condition 1: the whole `cargo test --locked --no-fail-fast` and every Wasm replay pass after them. A scene without forces and markers must give the same bits as before: show one replay that proves it.
- Condition 2: REPORT.md names each changed function with the reason.
- The review of physics-contact also adds lines to `step_selected` and `set_compiled_quirks` (`cached_loads`). The pull request that merges second resolves the conflict and runs the whole gate again after the merge of main.

### fsi-rest2: both defaults accepted (2026-12-24 22:15)

1. Port the functions of SphForceISPH.cu and SphGeneral.cuh that no compiled step reaches, as the last group, each against a host build of the kernel function. Mark a function "n/a" only when the C++ has no definition for it or it does not compile, with that reason.
2. Remove the code of the second coupling implementation (`fluid::Fluid`, `fsi::Coupling`) from the shared files. Do not delete files. List each file that is now without content in REPORT.md under the heading "Files for the lead to delete". The lead deletes them when the pull request is built.
3. This file is the right channel. A cloud session cannot reach the lead by name.

### sensor-rest2: no shim; both items are "n/a" with a reason (2026-12-24 22:45)

1. CameraVolumetricShader (camera_volumetric_shader.cuh): do NOT port it against a shim. A shim gives names to things that the C++ does not define, so the result is not the compiled behaviour and not a documented behaviour. Mark its rows "n/a" with this reason: the C++ does not compile as it stands (the type `Light` and the members absorption_coefficient and scattering_coefficient are not defined in the tree; the NanoVDB headers are not in the repository) and no ray reaches the shader (nvdb_vol_intersect.cu:63 never reports an intersection; ContextParameters::density_grid_ptr is assigned nowhere). List it under the C++ defects of your report with these lines.
2. m_num_keyframes (ChSensorManager.h:291): "n/a" with the reason: a private field that no code initializes, reads or writes; it has no behaviour.

### All lanes: two more accepted reasons for "n/a" (2026-12-24 22:45)

- C++ code that does not compile as it stands in the reference tree (a name without a definition, a header that the repository does not hold) AND that no compiled path reaches. Both facts go in the reason, with file and line. If only one of the two is true, port the item.
- A private data member that no code initializes, reads or writes.

### sensor-rest2: port both small items (2026-12-24 23:50)

1. SchlickPhase (camera_volumetric_shader.cuh:22-26) compiles in every build. Only one of the two facts for "n/a" is true, so port it: one function with the table of 20 values from the compiled header. Its row is closed, not "n/a".
2. A material with `BSDFType::VDBVOL` on any object reaches CameraVolumetricShader through camera_shader.cuh:78-85, and the default build has an empty body there. That is a compiled behaviour that a ray reaches: the payload of the ray keeps its defaults. Port that case in `rays::Reflectance`, on the CPU and in rays.wgsl, with a scene of optix-camera.sh.
3. The body of CameraVolumetricShader under USE_SENSOR_NVDB stays "n/a" with the reason of 22:45.

### fsi-rest2: SetDiagnosticsOutputDir is "n/a" (2026-12-25 01:00)

- ChFsiFluidSystemTDPF.h:92 `SetDiagnosticsOutputDir`: mark the row "n/a" with this reason: the setter only hands a folder name to the third-party library SEA-Stack (ChFsiFluidSystemTDPF_impl.cpp:193-194), which writes the files; the library is not in the reference tree (the submodule src/chrono_thirdparty/SEA-Stack is empty), the Chrono class has no getter and no other use of the value, and the port has no file system in WebAssembly.
- This is the accepted reason "a row that is only a handle of a library", as for the OptiX and CUDA handles.
- Then run the last gate and write READY.

### collision-rest2: both points accepted (2026-12-25 01:35)

1. The compiled negative core of ChCollisionModelBullet (ChCollisionModelBullet.cpp:106 and :136-151): YES, a later lane ports it under `compiled_quirks`. It stays open in your lane. List it under "What remains" with the input and the measured effect that you gave (normal up to 2.9e-7, contact point up to 6.3e-4 m), and with the files that the quirk must change.
2. The memory check of `rust/tests/vehicle_cosim_granular_omp.mjs`: keep the new check of commit b6cc8c8e. It finds a leak of 4 KiB for each opening, which the old check did not, and it does not depend on the moment at which the allocator takes a block. Keep the bound of 96 MiB on the large bed. Put the evidence of your question into the header of the test.

### physics-contact2: YES, keep the change (2026-12-25 03:20)

- Keep the four changes of existing functions of `rust/src/physics.rs`. The hooks must act inside the step.
- Do not rewrite the two commits that exist. A later change of this kind goes in ONE commit with its files, so that each commit compiles. This replaces the "one file, pushed first" rule of 2026-12-24 22:00.
- The lane system-mesh also changes `step_selected`. The pull request that merges second resolves it and runs the whole gate.
- Keep the changes small and name each function in REPORT.md.

### system-mesh: YES, add the read-only function (2026-12-25 04:15)

- Add the one function to `rust/src/joints.rs` that returns the rows that `project_stiff` builds. No code moves, and no result of a step changes; prove it with the bit comparison that you named.
- Put it in one commit with the code that uses it, and name it in REPORT.md. The lane physics-links2 owns that file: keep the function small and at the end of the file.

### fea-rest3: the seven extruder rows stay closed (2026-12-25 06:45)

- A replay that gives the compiled node positions as input tests the item of the row (the layout, `Update`, the last elements and nodes). Keep the seven rows closed, on one condition: a planted fault in each of the seven items makes a test fail.
- The two classes and the two constructors stay open. Name in REPORT.md what they wait for: a step of Euler and IGA beams with a linear motor on a node.

### review sensor-rest2: the Metal shader rows (2026-12-25 07:35)

- The C++ has two back-ends for the same renderer (OptiX and Metal). The port follows OptiX and has one renderer in WGSL.
- A Metal function that computes the same as its OptiX function stays "n/a". The reason names the OptiX function and the Rust item that ports it. This is a new accepted reason: a second back-end of a function that is ported from the first back-end.
- The two functions that differ from OptiX (the RADIAL lens, ChMetalRTShaderMSL.h:97, and the environment image, :109-117) also stay "n/a", and go in the list of C++ defects: the two back-ends give different results. State which result the port gives.
- Check each of the 17 rows against this rule: a row whose Metal function has no OptiX counterpart is open.

### models-man: YES to both; you own the N-axle runtime (2026-12-25 09:35)

1. Extend `rust/src/wheeled/sync.rs` and `tandem.rs` to N axles in this lane. No other lane does it. A two-axle vehicle must keep its bits: prove it with the replays of `rust/tests/wheeled_sync.rs`, unchanged.
2. Lift the three refusals in `rust/src/vehicle_models/wrapper.rs` (simple-map powertrain, initial wheel speeds, brake locking) in this lane, each with a test against the compiled wrapper. Put each in its own small commit and push it at once.

### models-feda, models-trucks3, models-cars3: the shared runtime (2026-12-25 09:35)

- The lane models-man owns the step of vehicles with 3 and 4 axles (`rust/src/wheeled/sync.rs`, `tandem.rs`) and lifts the refusals of `rust/src/vehicle_models/wrapper.rs` (simple-map powertrain, initial wheel speeds, brake locking). Do not write these a second time.
- A model of your lane that needs one of them: port everything else of the model, name the missing item in REPORT.md, and leave its wrapper rows open. A follow-on lane closes them after models-man is in main.

### models-feda: no second ODE spring (2026-12-25 09:35)

- The lane physics-links2 ports ChLinkTSDA with its ODE functor (`LinkTsda`, `TsdaOde`). Do not write a second one in `rust/src/tsda.rs`.
- Finish the other classes first. When physics-links2 is in main, merge main and connect its type to `System`: one field in `SpringLink`, one call in the step, one commit with its test. A system without such a shock keeps its bits.
- If physics-links2 is not in main at your last gate, leave the rows of the FSD shock open and name them.

### assets-io2 and physics-links2: the multipliers of ChLinkLockRevolute (2026-12-25 09:50)

- assets-io2: leave `rust/src/joints.rs` alone. Keep the test that asserts the gap and fails when it closes.
- physics-links2: you own this. Keep the multipliers of a ChLinkLockRevolute after a step, so that `System::link_reaction` returns them. Three sites match only LockFixed and LockSpherical: `rust/src/joints.rs:926-929`, `:1453` and `rust/src/joints/link.rs:43`. Reference: scene "springs" of `rust/tests/io-checkpoint-ascii.txt` (branch rust-assets-io2), 60 steps of 1e-3 s, the compiled reaction is [-0, 9.8, -0, -0, -0].

### models-cars3: YES, you own the brake kinds and the analytical driveline (2026-12-25 09:50)

- Add ChBrakeShafts, an axle without brakes and ChSimpleDrivelineXWD to the two-axle step in this lane (`synchronize`, `disconnect_driveline`, the differential locks, the vehicle state, `restart.rs`). A vehicle with hub brakes and a shaft driveline keeps its bits: prove it with the replays of `rust/tests/wheeled_sync.rs`, unchanged.
- The lane models-man extends the same functions to N axles. Keep your change small: one private field with the kind of each brake and of the driveline. The pull request that merges second resolves the conflict and runs the whole gate.

### vehicle-cosim: no merge and no copy of unreviewed branches (2026-12-25 09:50)

- Do not merge `origin/rust-robot-rest2` or `origin/rust-assets-io2`, and do not copy their files. They have no review yet.
- Port the other rows. At your last gate run `git merge origin/main`: if `Mesh::rounded` or `write_visualization_assets` is in main then, use it. If not, leave those rows open and name them with the item that they wait for.

### physics-links2: the lock rows may change in the last bit, on two conditions (2026-12-25 11:00)

- One implementation is the rule: route `lock_rows` of `rust/src/joints.rs` through `lock_jacobians` and `cqw_row`.
- Condition 1: every replay against compiled C++ stays inside its bound, and no bound is raised. State the largest error of the lock replays before and after.
- Condition 2: a recorded value may change only where the record is the port's own earlier output (as in `rust/tests/joint_weld_turning.rs:240`). Regenerate that record, and say in the commit message which values moved and by how much. A table that a C++ generator wrote never changes.
- Run the whole suite and every Wasm replay after the change.
- The other separate row code that you listed stays as it is, with your reasons in REPORT.md.

### review models-feda: YES, keep the compiled universal joint of ChMultiLink (2026-12-25 12:16)

- Keep the commit "Add the compiled universal joints of the multi-link". It adds code and changes no existing joint: that is inside the rule for shared files.
- Conditions: the compiled quaternion is used only under `compiled_quirks`, and the default stays the unit axes. The quirk bit and the checkpoint subtag 7 do not clash with `origin/main` at your last merge: check both again after `git merge origin/main`.
- Tests: one replay with the quirk against the compiled values, and one without the quirk that shows the documented behaviour. A checkpoint that holds the new variant loads and takes the same step.

### review robot-rest2: YES to both changed records (2026-12-25 14:02)

- `rust/tests/checkpoints-before-lock-fixed.txt`: keep it. The record is the port's own output and the motor row repair is a real defect fix. The lane that merges second makes the record again from the merged code.
- `rust/tests/wheeled-relocate.csv` and `src/tests/rust/wheeled-relocate.sh`: keep them. The rule protects a C++ table from an edit that hides a port error. A generator that runs the real class to convergence is better evidence, and no bound went up.
- The raised bounds of `wheeled_sync` and `vehicle_cosim_wheeled` stand: each has a compiled measurement in the commit message.
- The case with 150 sweeps in the steering jump (port 0.038 m/s away, C++ spread 0.002 to 0.011 m/s) is not closed by this. It is recorded in issue 361 with your numbers. Do not repair `WheeledVehicle::relocate` in this lane.

### review models-trucks3: YES, the default of mrole_Reduced needs no quirk (2026-12-25 15:16)

- A crash is not a behaviour that a caller can depend on, so there is no `compiled_quirks` result for it. Keep the default with four tires on the two axles.
- Keep the record in rust/README.md and rust/PARITY.md with file and line (mrole.cpp:158, 202, 228, 254 and mrole_VehicleReduced.cpp:75) and the program that shows signal 11.
- The lead adds the defect to issue 370 (C++ defects for upstream).

### review physics-links2: two answers (2026-12-25 15:47)

- Lock gear of a `System`: no switch in this lane. `CompiledQuirks` is changed by the review of system-mesh at the same time, and a second new field there would clash. Keep the default (the short way, as the comment of ChLinkLockGear.cpp:323 means) and its test. Name the missing switch in README.md and in "Defects for other lanes" of the report, with the input: a phase error below -pi. The lead gives it to a lane after both branches are in main.
- Mate made from frames with `SetFlipped(true)`: keep `35f5f5bc`. ChLinkMate.h:335 is the documented behaviour, so the default turns frame 1 and `compiled_quirks` gives the compiled result. List it under the C++ defects of the report with file and line.

### review system-mesh: the store of system-mesh stays (2026-12-25 15:47)

- `rust-physics-links2` merges first: its review is READY. `rust-system-mesh` merges second and removes the duplicate.
- Keep `System::multipliers` (all joints) as the one store. After `git merge origin/main` with physics-links2 in it, make `reports_multipliers` and `System::link_reaction` of that lane read from your store, and delete its own store.
- The proof: `rust/tests/joint_lock_multipliers.rs` and `rust/tests/system_checkpoint.rs` pass with no change of a value. Scene "springs", 60 steps of 1e-3 s, gives [0, 9.8, 0, 0, 0].
- Your new field of `CompiledQuirks`: check its bit and the checkpoint bit against main again after that merge.

### ALL LANES AND REVIEWS: do not chase main (2026-12-25 16:45)

- Main moves about once an hour today. Merge `origin/main` one time at the start of your last gate. When the gate passes on that commit, write READY. Do not merge main again and do not run the gate again because main moved during the gate.
- The lead merges main into your branch when it builds the pull request, resolves the conflicts and runs the checks, and CI runs the whole gate on the result.
- Exception: an answer in this file that names your lane and tells you to merge a given branch or main first.

### review system-mesh: one more round after pull request 393, then READY (2026-12-25 17:32)

- Your READY at b612821944 is noted, with the two patches. The lead does not apply them by hand: you have the context and the tests.
- `rust-assets-io2` is in main (ac1a61f199). `rust-physics-links2` is pull request 393: its CI runs, and it merges into main when green. This file gets a line when it is in main.
- Then, one time: `git merge origin/main`, apply `checkpoint-mesh.patch` and `one-store.patch`, and close your item 3: `checkpoint_multipliers` reads `System::multipliers`, and `System::loaded_multipliers` goes. The file holds the numbers of C++: write only the joints whose basis is that of C++, and zero for the others, as the file of main does now.
- Tests for item 3: scene "springs", 60 steps of 1e-3 s, gives [0, 9.8, 0, 0, 0] in the saved file; `the_compiled_universal_joint_continues_to_the_bit` and `every_supported_content_continues_to_the_bit` of `rust/tests/system_checkpoint.rs` pass with no changed value; a restored system continues to the bit.
- Run the whole last gate one time on that commit and write READY. This is the exception of the rule "do not chase main".

### review system-mesh: rust-physics-links2 is in main at 7e74325c96 (2026-12-25 18:00)

- Pull request 393 is merged. Do the round of the section above now.

### review models-cars3: merge the truck lane, then READY again (2026-12-25 18:20)

- Your READY at 3cbe623108 is noted. The pull request cannot be built yet: `rust-models-trucks3` (pull request 394, head d96c075991, reviewed, CI running) conflicts with your branch in six source files, and two of the conflicts need your knowledge of the lane.
- Do this one time, now: `git fetch origin`, then `git merge d96c07599114e5c35e6fbcc56143dea3f21a8e13` into `rust-models-cars3`. This is the exception of the rules "do not merge another lane" and "do not chase main": the commit is reviewed and is the head of a pull request.
- The conflicts that the lead saw:
  - `rust/src/vehicle_models.rs`: the module text (keep the facts of both sides), the `include_str!` list (keep all four files) and the count of names (measure it; it is not 416 and not 404).
  - `rust/src/vehicle_models/plots.rs`: name both tables.
  - `rust/src/vehicle_models/wrapper.rs`: keep `use_tierod_bodies`, `select_operation` and `max_tire_speed`. The truck lane changed the refusal of a vehicle that `VehicleSpec::from_json` does not take, and you removed that block: a vehicle with shaft brakes installs now, and a truck with more than two axles or a jointed chassis is still refused with its message until `rust-models-man` is in main.
  - `rust/src/wasm/vehicle_models.rs`: both options, `operation` and `tierodBodies`, in the text and in the match.
  - `rust/src/wheeled/json.rs` and `rust/web/chrono.mjs`: keep the items of both sides.
- Proof: the tests of both lanes pass with no changed value (`models_truck_*`, `models_tire_output`, `models_wrapper`, `models_vehicles`, your own files, `wheeled_sync`), natively and in Wasm. Then run the last gate one time, push, and write READY with the new commit.

### review parsers-urdf: YES, the fix of `System::set_time` stays (2026-12-25 20:02)

- Keep it in this lane, in its own commit with its test. `rust-system-mesh` changes the same file and not that function, so the merge is by text.
- Name the failing input of the fix in REPORT.md.

### review vehicle-tracked2: the joint rows of ChSolverBB go to a later lane (2026-12-25 21:02)

- Not in this lane. `rust/src/joints.rs` is changed by `rust-system-mesh`, which is not in main yet. Keep the patch in REPORT.md with its numbers (7.3e-4 m/s after 150 iterations, 3.1e-13 m/s with the patch) and the three places.
- The lead gives the three differences (the row with equal bounds of a simple brake, the scale of the planetary rows, the housing of the gearbox) to one lane after system-mesh is in main.

### models-wrappers: YES, the collision model of the chassis closes SetChassisCollisionType (2026-12-26 07:47)

- Give `VehicleModel` the collision model of the chassis (shapes of the compiled class, family, mask, material), in Rust and JavaScript, compared with every compiled wrapper for every collision type. That closes the rows, as for M113 and Marder. Do not change `physics.rs`.
- `mrole_Chassis.cpp:97` and `Duro_Chassis.cpp:74` add the boxes for NONE: the documented NONE is the default, the compiled boxes are under `compiled_quirks`.
- Say in README.md, in one sentence at the wrappers, that a `System` does not detect these shapes yet and that the caller gives the contacts.

### core-system-rest: item 3 is now asked for (2026-12-26 07:47)

- Port the list of contact shapes of a body: box, convex hull and triangle mesh with a sweep radius, each with its own frame in the body, one material, a family and a mask; and their narrow phase against the terrain and the other bodies in the steps of `System`. A body with one shape at its reference frame keeps its bits.
- Reference for the data: `vehicle_models::tracked_model::TrackedModel::chassis_collision_model` in main returns a `collision::CollisionModel` with offset boxes or hulls. Take that type as the input, so that the wrappers of the lane models-wrappers and the tracked vehicles need no change.
- Test against compiled C++: a chassis with an offset box and one with two hulls that falls on rigid terrain, replayed from the compiled state.

### parsers-yaml: YES, with three conditions (2026-12-26 08:31)

- The replay of the real parser source over stand-in headers closes a row of the fluid parsers for what the parser does: the order of the calls, the arguments, the frames, the file names. The audit cell and REPORT.md say "stand-in headers".
- Condition 1: the stand-in header records every call with its arguments, and the test compares the whole record. A stand-in that accepts a call and drops an argument proves nothing for that argument.
- Condition 2: one test for each parser joins the two halves in the port: the system that the Rust parser builds from the YAML text takes the same steps, to the bit, as the system built in Rust by the same calls made by hand. The fluid behind those calls is covered by the kernel fixtures that exist (`sph-run.sh`, `sph-output.sh`).
- Condition 3: where no real fluid reference exists at all (TDPF: the SEA-Stack submodule is empty), say so in the row and in REPORT.md. Do not name a fixture that does not test the fluid.
- LoadTerrainSPH with CHRONO_CRM over stand-in headers: the same rule. The default build throws "CRM terrain not supported": test that the port gives that error where the compiled reference gives it, and put the CRM path where the port has the terrain.

### parsers-yaml: YES, the two tracked files are yours for that one change (2026-12-26 10:03)

- Make the split of `TrackedModel::initialize_in` and `TrackedDrive::install_along` in `rust/src/vehicle_models/tracked_model.rs` and `tracked_sync.rs`, in one commit that holds only these two files. Every existing signature stays.
- Proof: `models_tracked*`, `tracked_sync`, `tracked_record` and `vehicle_cosim_tracked`, Rust and JavaScript, pass with the same reference values, and the bits of the two wrapper classes do not move.
- Then the tracked branch of CreateVehicle: a vehicle from `data/yaml/vehicle/model_marder.yaml` is replayed against the compiled parser from the state after the load.

### models-wrappers and cosim-rest: two files are lent to parsers-yaml (2026-12-26 10:03)

- `rust/src/vehicle_models/tracked_model.rs` and `tracked_sync.rs`: the lane parsers-yaml adds `InstalledTracked::install` and `TrackedDrive::install_parts` there. Do not change these two files in your lanes. If you need a change in them, write a question.

### cosim-rest: your present decision stands; two items come from other lanes (2026-12-26 11:50)

- `TrackedDrive::install_parts` takes the parts and the powertrain as the two JSON texts of the engine and of the transmission, as the lane parsers-yaml proposed. It is not written yet.
- `Body::set_collision_model` is in the lane core-system-rest and is not reviewed yet.
- Do not merge either branch and do not copy their files. Keep your decision: the stepped vehicle takes an installed `TrackedDrive`, replayed with `TrackedModel::new("M113")` after the test that its parts are those of the files.
- At your last gate, after the one merge of `origin/main`: if an item is in main, use it and close its row; if not, leave the row open with the name of the item. The lead then gives the remaining rows to a short lane.

### parsers-yaml: do the split of the two tracked files FIRST (2026-12-26 11:50)

- The lane cosim-rest waits for `TrackedDrive::install_parts(parts, engine JSON text, transmission JSON text, ...)` and `InstalledTracked::install`. Make that one commit now, before the wheel rig and the fluid parsers, and push it, so that the signature is fixed and visible.

### core-system-rest: `Body::set_collision_model` is awaited (2026-12-26 11:50)

- The lanes cosim-rest (shoe and wheel contacts of the tracked node) and models-wrappers (chassis shapes) wait for it. Keep its signature stable once it is pushed, and say in REPORT.md which commit holds it.

### fsi-vis-rest: the 251 rows marked "n/a" in ad8b9498a3 and 400c533d26 (2026-12-26 12:17)

- The lead read the reasons: arithmetic and conversion operators of the CUDA helper types (vectors of 2, 3 and 4 numbers, integer triples), stream events, a memory handle in a debug log, a solver hook that nothing calls. Each names the Rust item that does the work.
- This is a fifth accepted reason: "an operator or conversion of a C++ helper type whose only use is inside kernels that the port has, where a named Rust item does the same arithmetic". Two conditions:
  1. The kernels that use the operator are compared with compiled values in a fixture that the row names, not only the Rust type. An operator that no ported kernel uses is "n/a: no use in the ported code", and says so.
  2. The C++ types are single precision and the port computes in f64: the row or REPORT.md says which fixtures compare against the float results and with what bound.
- The list `unauditedHeaders` of rust/check-parity.mjs grew from 23 to 25 in your branch. It may only shrink. Say in REPORT.md why, or give the two headers an audit.

### models-wrappers: NO change of the physics files in your lane; the ODE springs go to core-system-rest (2026-12-26 13:17)

- `rust/src/physics.rs`, `physics/applied.rs`, `physics/checkpoint.rs`, `physics/remove.rs` and `rust/src/links/tsda.rs` have one owner in this wave, the lane core-system-rest, which changes the same step now. Two lanes in that step is what broke merges on 2026-12-25.
- Your description of the change is the specification that lane gets (the section below). Go on with the other rows. The FEDA rows that need the default shocks (damper mode 1) stay open and name the item "ODE springs in System". At your last gate, after the one merge of `origin/main`: if the item is in main, use it and close the rows; if not, the lead gives them to a short lane.

### core-system-rest: item 4, the ODE springs of a System (2026-12-26 13:17)

- Port ChLinkTSDA with a force functor and an ODE in the steps of `System`. The lane models-wrappers needs it for the default shocks of FEDA_DoubleWishbone (damper mode 1, two states).
- Interface that the lane models-wrappers expects, keep these names: the field `ode: Option<LinkTsda>` in `SpringLink`; methods `set_spring_ode`, `spring_states`, `set_spring_states` of `System`.
- Inside: `SpringLink::evaluate` and `apply` take the time and take the force from the functor when the field is set; the step computes `y + dt * rhs` before the solve and stores it after the step succeeds; `remove_spring` clears the field.
- `rust/src/links/tsda.rs`: `TsdaForce` and `TsdaOde` need `Send + Sync` and `LinkTsda` holds them in `Arc`, because `native::Registry` keeps `System` in a static. That changes `register_force_functor`, `force_functor`, `register_ode` and `rust/tests/link_tsda.rs` in form only.
- Checkpoints and applied loads: in C++ the states of a ChLinkTSDA with an ODE are states of the system. Find out whether ChCheckpointASCII writes them (build the compiled case). If it does, write and read them; if it does not, refuse such a system with an error. Do not drop the states without an error in either case.
- Reference: a compiled ChLinkTSDA with a functor and an ODE in ChSystemNSC, 400 steps (fixture `spring-ode.csv`), replayed from the compiled state, native and Wasm. A System without such a spring keeps its bits.
- Push this item early, after `Body::set_collision_model`, and name its commit in REPORT.md.

### cosim-rest: the bound of the converged wheeled_sync run (2026-12-26 15:50)

- The port departs by up to 4.1e-9 m where the compiled vehicle spreads by 2.8e-9 m, and no cause is found. Keep the test and the raised bound, with three conditions:
  1. The bound is at most 2 times the measured 4.1e-9 m, and the test comment and the README give both measured numbers.
  2. REPORT.md lists it under "Unexplained differences" with the step and the body where the largest error occurs, and what you ruled out.
  3. Do not spend the lane on the cause. The review of the lane gets it as a point.
- The three rows that wait for `TrackedDrive::install_parts`, `InstalledTracked::install` (lane parsers-yaml) and `Body::set_collision_model` (lane core-system-rest) stay open by name, as decided. Do not merge those branches into yours.
