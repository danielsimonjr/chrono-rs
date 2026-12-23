# Lane report: track-rest

Branch `rust-track-rest` (from `origin/port-chain`). Every commit passed clippy (native and
wasm32), rustdoc with `-D warnings`, rustfmt, check-parity and the module tests before it was
pushed.

## Classes ported, with fixtures

Errors are the largest body error after the step named, in m/s (velocity) unless stated.
"From rest" means the steps run in a row from Initialize, with the contacts of each C++ step.

| C++ class / function | Fixture (rows) | Largest error, native | Largest error, Wasm |
|---|---|---|---|
| `ChTrackTestRig` solved single-pin rig, `ChSystemNSC::SetMinBounceSpeed` | track-rig-moving.csv (1476) | step 0 3.4e-13; step 1 6.4e-9; step 3 4.4e-7 in a row; 2.9e-8 from the C++ state | step 3 4.4e-7 |
| `ChTrackAssembly` rollers (ChTrackAssembly.h:57, :81, :138) | track-rig-rollers.csv (1268) | step 0 1.4e-11; step 2 1.1e-6 | step 2 1.0e-6 |
| `ChDistanceIdler` (carrier revolute, `ChLinkLockLinActuator`, `DistanceIdlerFunction`) | track-rig-distance.csv (1098) | step 0 8.4e-11; step 2 1.1e-6; actuator force of step 0 at 1.2e-10 relative | step 0 7.8e-11; step 2 1.1e-6 |
| `ChRotationalDamperSuspension` (`ChLinkRSDA` shock) | track-rig-rotational.csv (1081) | step 0 3.4e-13; step 2 1.5e-8 | step 0 4.3e-13; step 2 1.5e-8 |
| Lock Arm (`ChJoint` LOCK → `ChLinkLockLock`) | track-rig-locked.csv (1074) | step 0 1.9e-12; step 2 3.9e-8 | step 0 1.1e-11; step 2 3.9e-8 |
| `ChPart` inertia properties of `ChSprocket`, `ChTrackBrake`, both idlers, `ChTrackWheel`, both damper suspensions, `ChTrackShoeSinglePin`, `ChTrackAssembly` | track-rig-inertia.csv (314 parts, four assemblies) | positions 4.4e-16 m; masses exact; part inertias within 1e-12 kg·m²; compiled assembly inertia 7.2e-14 relative | same bounds, all 314 parts pass |
| `ChTrackTestRig::GetActuatorForce`, `GetActuatorMarkerDist`, `GetMass`; `ChTrackTestRigDriver::LogInit`, `Log` | track-rig-moving.csv record 4; track-rig-log.txt (12 lines) | matched with the step tolerances; the log byte for byte | same |
| `GetTemplateName` of the tracked parts | (track_parts) | exact strings | exact strings |
| Rig without shoes (`create_track` false) | track-rig-dynamics.csv (377) | step 0 4.3e-13 | 4.3e-13 |

Shoe 0 is now joined with `Joint::lock_spherical` (`ChLinkLockSpherical`, rows in the axes of a
marker on the next shoe). With a world-axis spherical joint, the moving rig differed by
4.1e-8 m/s after step 1 and 3.4e-5 m/s after step 3; now the figures are 6.4e-9 and 4.4e-7.

## Tolerances changed after a failure (all stated in the test docs)

- track_rig_rollers step 0 velocity: declared 1e-11, failed at 1.4e-11, now 4e-11. The
  compiled self-sensitivity there is 5.3e-12 m/s.
- track_rig_distance steps 1 and 2: declared from the sensitivity (6e-13/3e-10/3e-9 and
  4e-10/2e-7/4e-6). Step 1 failed at 1.2e-7 m/s while shoe 0 was still on the world-axis
  spherical joint. Steps 1 and 2 now hold the tolerances of track_rig_moving.rs, which were
  declared before this table existed.
- track_rig_distance, `the_documented_actuator_follows_the_ramp` (analytic): declared at 1e-9,
  failed because the line between the points turns during the step. Now 2e-3 m/s for the rate
  and 2e-6 m for the length; the measured values are 9.4e-4 and 9.5e-7.
- track_rig_distance actuator force: the bound of 1e-8 relative was set after the first
  comparison, which measured 1.2e-10.
- track_rig_locked step 0: declared at 1e-11 m/s, below that fixture's own compiled sensitivity
  (1.1e-11). The Wasm replay failed at 1.1e-11. The tolerance is now 1e-10, ten times the
  sensitivity.
- track_rig_moving step 3 position: declared at 4e-8 without derivation, corrected to dt times
  the velocity tolerance (2e-7).

- After the spherical fix, the step-1+ tolerances of the five rig tests were tightened to about
  three times the measured errors (moving step 1: 4e-11 m, 2e-8 m/s, 2e-7 rad/s). Going back
  to the world-axis spherical joint now fails the moving replay.

## C++ defects (file:line, failing input, right result)

1. `ChContactContainerNSC.h:149`: `min_bounce_speed` is never initialized, and it reads 0 in
   the reference build.
   - Failing input: the M113 single-pin rig, step 3. Shoes hit the idler wheel below
     0.15 m/s / restitution.
   - The compiled step 3 moves by 0.0995 m/s against the 0.15 m/s that
     `ChSystemNSC::SetMinBounceSpeed` documents.
2. `ChTrackTestRig.cpp:342`: `GetMass` returns 0, because the rig never calls
   `InitializeInertiaProperties`.
   - Failing input: any rig.
   - Right result: the track mass, 1752.8 kg for the M113 left assembly.
   - `compiled_quirks` keeps the 0.
3. `ChTrackTestRigDataDriver::Initialize` dereferences `data.begin()` on an empty table, and
   segfaults.
   - Failing input: a table whose lines have fewer numbers than posts + 2, e.g. the M113
     `TTR_inputs.dat` with the 6-post Marder assembly.
   - Right result: refuse the table. The Rust port does.
4. `ChDistanceIdler.cpp:114-118`: `SetDistanceOffset` is never called, so the actuator keeps
   the default offset of 0.1 m (`ChLinkLockLinActuator.cpp:24`).
   - Failing input: `M113_RS/track_assembly/M113_TrackAssemblySinglePin_Distance_Left.json`.
     The compiled tensioner aims 0.1 m beyond the assembled distance at t = 0 (rate 0.93 m/s
     after step 0) and ends at 0.45 m.
   - Right result: the ramp from 0.2302 m to the documented tensioner distance of 0.35 m
     (rate 0.399 m/s).
5. `ChTrackAssembly.cpp:161` and `ChTrackedVehicle.cpp:350`: the inertia subtracts
   `InertiaShiftMatrix(com)` with `com` still multiplied by the total mass. That is M²·S(c)
   in place of M·S(c); `ChWheeledVehicle.cpp:306` divides by `GetMass()`.
   - Failing input: the M113 left track assembly after Initialize.
   - Compiled: Ixx, Iyy, Izz = −6.9e4, −1.2034e7, −1.1970e7 kg·m².
   - Right (about the centre of mass): 168.4, 3058.8, 2929.2 kg·m².
6. `ChTrackAssembly.cpp:158` and `ChTrackedVehicle.cpp:344`: the COM frame gets the absolute
   rotation of the transform. `ChPart::GetCOMFrame` documents a frame relative to the
   subsystem frame, which the parts give the identity rotation.
   - Failing input: a vehicle with a turned chassis. This is not run in C++: the rig chassis
     has the identity rotation.
   - Right result: the identity rotation.
7. `ChPart::GetMass` of a `ChTrackWheel` reads 0 in an assembly, because nothing calls
   `ChTrackWheel::InitializeInertiaProperties`. The generator calls it itself.
8. `TrackedVehicle::Initialize` segfaults for `M113_Vehicle_BandANCF.json`, as observed by
   another session.

## Defects for other lanes

- core-system (`rust/src/physics`, `rust/src/collision`): `physics::Body` holds one shape,
  without compound shapes or collision families.
  - Failing input: `M113/track_shoe/M113_TrackShoeSinglePin.json`, a shoe of five boxes that
    one cuboid cannot represent.
  - Right result: the Bullet contacts of the compiled rig (209 at step 0 of
    track-rig-dynamics).
  - This blocks the free run of the rig and `ChTrackedVehicle` on rigid terrain (step 3 of
    the brief). The rig takes the C++ contacts through `System::set_custom_contacts`.
- core-system: there is no public per-joint constraint residual (`GetConstraintViolation`).
  - Failing input: `LogConstraintViolations` of `ChSprocket`, the idlers, `ChTrackWheel` and
    the suspensions after one rig step.
  - Right result: the C vector of each ChLinkLock, for example 5 numbers for a revolute.
- core-motors2 (`rust/src/joints`): `Joint::anchored` is private, so `assembly.rs` builds
  `ChLinkLockLock` with marker frames (`lock()`) as its own copy of that constructor.
  - Input: `ChJoint` LOCK at `ChFrame(ARM_CHASSIS, z2y)`.
  - Right result: the rows of `Rotation::LockFixed` with both markers at that frame.
  - Wanted: a public `Joint::lock_at(a, b, frame, bodies)`, so that one implementation
    remains.

## What remains, and why

- The rig still differs from C++ from step 1 on: 6.4e-9 m/s against a compiled sensitivity of
  4.6e-13. The largest errors are on the last arm and road wheel and on shoes 53 to 55; the
  cause is open.
- The Marder rig differs by 0.19 m/s at step 0, with the cause open. Its chain starts with a
  road wheel 7.8 cm inside a shoe, and the compiled rig diverges within 30 steps.
- The free run, `ChTrackedVehicle` on flat terrain and `ChTrackContactManager` are blocked on
  compound contacts (core-system).
- Step 4, the double-pin shoe dynamics, both connector kinds and their sprocket contact: not
  started.
- Step 6, the band shoe with bushings, the band sprocket contact, ChTrackAssemblyBand, and the
  ANCF band shoe: not started.
- Step 8 is not done: `LogConstraintViolations` (blocked, see above), `SaveCheckpoint` and
  `LoadCheckpoint`, `SetOutput`, component lists, and the visualization types through
  `rust/src/assets`.
- The switch of the distance idler to the final distance at 0.3 s is tested analytically
  only. C++ takes the rate there from a forward difference over 4e-6 s
  (`ChFunctionBase.cpp:37-40`), so one step near 0.3 s may differ.
- Open audit rows of the 66 headers of `src/chrono_vehicle/tracked_vehicle`, counted as a
  missing Rust, JS or evidence column without "n/a": 377 on `origin/port-chain`, 248 now.
  Counting only a missing Rust column: 366, now 239.

## Reused, removed, written new

- Reused:
  - `physics::System` (NSC, ChSolverBB, custom contacts)
  - `Joint::lock_revolute`, `prismatic`, `lin_actuator`, `lock_spherical`, `Rotation::LockFixed`
  - `World::add_torsion` and `add_tsda`
  - `composite::from_components` and `composite::shift` (CompositeInertia)
  - `Idler::carrier_pose`, `DamperSuspension::arm_pose`, `TrackWheel::pose`
  - `cxx_text::stream`
- Written new:
  - `TensionerLink` (spring or actuator, with ramp and hold)
  - `ShockLink`
  - the rotational shock and the locked arm in `SinglePinAssembly::install`
  - `track/inertia.rs` (`PartInertia` and the part accessors)
  - `RigDynamics::set_min_bounce_speed`, `actuator_force`, `actuator_marker_dist` and `mass`
  - `RigInputs::log_header` and `log_line`
  - `template_name` of the parts
  - Wasm `track_rig_inertia` and `track_rig_log`, with JS `trackRigInertia` and `trackRigLog`
  - `compiledQuirks` and `minBounceSpeed` of `trackRigStep`
- Removed: the world-axis `Joint::spherical` for shoe 0 (replaced by `Joint::lock_spherical`),
  and the hard-coded `compiled_quirks = true` of the Wasm rig step.

## Gates

- clippy native and wasm32, rustdoc, rustfmt, check-parity, module tests and the .mjs replays:
  passed before each push.
- `node rust/web/test.mjs`: "WebAssembly simulation checks passed".
- `node rust/tests/boundary_fuzz.mjs`: 0 defects.
- `bash rust/check-portable.sh`: offline native and Wasm builds passed.
- These three ran on the Wasm of 7baa683c. The last commit, 952e2a2b, changes only test
  tolerances and comments; its native and .mjs replays passed.
- Not run: the full `cargo test` of the crate. The module tests listed in the fixtures above
  ran.

## Commits on rust-track-rest

0f4b7bb0, 4c398012, 1d0ee288, d201034d, c2793ce6, 3640e0ea, de8e1a3e, c01afa08, d05b2fd0,
94b5af99, 3e50d83c, 323dee6c, 7baa683c, 952e2a2b (last pushed).
