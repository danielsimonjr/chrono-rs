READY FOR THE STACK: b0addffa69a1fcd5fe1fc32eb7419edfbd1dbb50
Whole suite at that commit, Linux: `cargo test --locked --no-fail-fast`: 1029 test results, 6402 passed, 0 failed, 1 ignored (the README `rust,ignore` block from port-chain); `bash rust/check-portable.sh` passes.

# Lane motors-fix3

Branch rust-motors-fix3, head b0addffa69a1fcd5fe1fc32eb7419edfbd1dbb50. port-chain bcfb4608 and rust-stack-fix 20fb5b34 are merged; neither had
anything newer at the last fetch.

## 1. Why `the_braking_window_needs_the_brake_lag` failed

- Step: the window that starts at 2.300 s (row 2300 of wheeled-sync.csv). Braking turns on at 2.301 s, the first
  synchronization with a braking input.
- Quantity: the vehicle speed and the driveshaft speed one step later.

C++ lines:
- The HMMWV runs on a flat RigidTerrain with TMeasy tires, so the system has no rigid contacts. ChSystem then runs
  no Update at the start of a step (ChSystem.cpp:1660-1671).
- ChLinkLockBrake applies its torque in UpdateForces (ChLinkLockBrake.cpp:59-82).
- So in the step after ChBrakeSimple::Synchronize sets a new braking command (ChBrakeSimple.cpp:62-64), the brake
  still applies the torque of the last Update, the one that ended the previous step.

The port applied the new command at once. That is one extra braking impulse: 5.0e-3 m/s in the speed and
0.33 rad/s at the driveshaft one step later, from the converged state of the compiled table.

Evidence: one-step restarts from a compiled table with a row on every step, with 4096 sweeps on both sides.
- With the lag (`WheeledVehicle::set_brake_lag`), the window agrees within 3.7e-8 m/s and 1.06e-6 rad/s, as
  closely as the windows without braking.
- Without the lag, it departs by the impulse above.

The test keeps both checks: with the lag, within 1.25 times the measured error; without it, at least the impulse.

## 2. The rule for the bounds of the 150-sweep replay (header of rust/tests/wheeled_sync.rs)

- The converged restarted replay is the proof of the port. It runs 20 steps from the compiled state of every
  row, with 4096 sweeps on both sides. Every column holds tight bounds: 1e-9 m, 3e-5 rad/s at the wheels and
  1.3e-7 rad/s at the motorshafts.
- The 150-sweep replay is a smoke test of the default settings. Each bound is 1.25 times the largest error
  measured natively or in Wasm, and the converged error of the column stands beside it.
- A column whose converged error is not at least 20 times smaller than its 150-sweep error needs its cause found.

Errors per column, the largest over all windows:
- The 150-sweep column is the larger of the native and Wasm errors.
- The converged columns use 4096 sweeps, native and Wasm.
- The ratio is the 150-sweep error over the largest converged error, window 82 included.

| column | 150 sweeps | converged, all windows but 82 | converged, window 82 | ratio |
|---|---|---|---|---|
| x (m) | 4.2e-5 | 9.6e-10 | 5.8e-8 | 720 |
| y (m) | 6.9e-5 | 7.3e-10 | 3.1e-7 | 220 |
| z (m) | 1.32e-4 | 9.8e-10 | 1.7e-7 | 790 |
| e0 | 2.2e-6 | 3.1e-11 | 2.9e-9 | 750 |
| e1 | 5.5e-5 | 6.0e-10 | 1.15e-7 | 480 |
| e2 | 1.8e-5 | 5.7e-10 | 8.2e-8 | 220 |
| e3 | 8.2e-5 | 3.9e-10 | 7.3e-8 | 1100 |
| speed (m/s) | 0.034 | 7.5e-7 | 1.06e-5 | 3200 |
| omega FL (rad/s) | 1.28 | 1.23e-5 | 3.4e-4 | 3800 |
| omega FR (rad/s) | 1.05 | 3.4e-5 | 4.7e-4 | 2200 |
| omega RL (rad/s) | 0.22 | 9.9e-7 | 4.5e-5 | 4800 |
| omega RR (rad/s) | 0.62 | 1.1e-6 | 5.1e-5 | 12000 |
| engine motorshaft (rad/s) | 0.064 | 9.5e-8 | 3.8e-5 | 1700 |
| transmission motorshaft (rad/s) | 0.076 | 1.27e-7 | 4.5e-5 | 1700 |
| driveshaft (rad/s) | 0.46 | 2.3e-5 | 5.0e-5 | 9300 |
| output torque (N·m) | 289 | 3.0e-3 | 0.034 | 8500 |

Every column passes the 20× rule: by 200× to 1.2e4× with the steering window, and by 2e4× to 7e5× without it.
The 150 sweeps stop at a relative residual of 3e-3. The compiled vehicle itself moves by 1.18 m/s in the speed
between 150 and 2000 sweeps.

## 3. The motorshaft residual

Cause: the compiled engine torque of each step is the one evaluated in the Update that ended the previous step.
It is evaluated at the engine's own motorshaft speed, before ChEngineShafts::Synchronize copies the transmission
motorshaft speed into it (again ChSystem.cpp:1660-1671, no contacts).
- At full throttle (0.76 s) the engine runs on the steep end of its map: −46 N·m per rad/s above 2500 rpm.
- Its motorshaft turns 0.28 rad/s faster than the transmission motorshaft.
- So the compiled torque is 13 N·m below the torque at the copied speed, which is 1.2e-2 rad/s in one step.

Fix: `WheeledVehicle::set_powertrain_lag` (JavaScript `car.setPowertrainLag`) gives the engine, its losses and
the torque converter of a shaft powertrain the torques of the last Update. `restart_from` sets those torques from
the restarted state. With the lag the motorshafts agree within 1.2e-7 and 1.6e-7 rad/s, converged. Without it
they depart by the 1.2e-2 rad/s above in that window, which is kept as a test.

## 4. The cosim node under braking (vehicle_cosim_wheeled)

The generator, src/tests/rust/vehicle-cosim-wheeled.sh, runs rank 0 (the vehicle node) under Open MPI. Every
10th step it writes the full state into rust/tests/vehicle-cosim-wheeled-restart.csv: the bodies, shafts, brake
torques, the driver inputs of the previous sync, the ChFunctionSetpoint value and rate, the gear and the shift
time. It does this for case 1 at the node's 100 sweeps and for the same case at 4096 sweeps. The main table stays
byte-identical.

`restarts_of_the_node_through_braking_match_the_compiled_node` restarts the Rust node from each compiled state
(`WheeledVehicleNode::restart_from`). It compares 10 steps with the next state, through braking from 0.2 s.
Bounds per quantity:

| run | position (m) | rotation | speed (m/s) | omega (rad/s) | engine (rad/s) | torque (N·m) |
|---|---|---|---|---|---|---|
| 100 sweeps | 3.4e-4 | 2.4e-4 | 6.3e-3 | 2 | 4.7e-5 | 200 |
| 4096 sweeps, smooth windows | 4.8e-6 | 6.8e-6 | 4.1e-5 | 1e-3 | 9.7e-6 | 0.18 |
| 4096 sweeps, braking windows | 2.9e-6 | 3.7e-6 | 4.1e-5 | 7.4e-4 | 9e-7 | 0.11 |
| 4096 sweeps, the 4 windows where a driver input changes slope | 1.3e-4 | 2e-4 | 7.6e-4 | 0.023 | 2.3e-5 | 0.18 |

The same replay runs through Wasm with the same bounds: vehicle_cosim_wheeled.mjs, using
cosim_wheeled_replay_restart.

Two related changes to the cosim tests:
- The open-loop bounds of the main table were refit with C++ evidence in commit 20fb5b34. Each case was rerun at
  4096 sweeps on rank 0, and the compiled node moves by 6e-3 to 1.8e-2 m between 100 and 4096 sweeps.
- The engine column now compares the motorshaft speed (ChEngineShafts::GetMotorSpeed, ChEngineShafts.h:47).

## 5. Making the whole suite green with the hub and arm joints of C++

20fb5b34 passed the five stack tests and failed 22 tests in 13 targets. Each one is classified below by the
compiled C++.

### (a) The test read the old joints: changed to the joints C++ builds

- **axle** `all_four_suspensions_follow_rotating_chassis_and_mirror_only_spindle_y`: the rigid hub is
  ChLinkLockRevolute(chassis or tube, spindle). It is support first, on chassisRot * X(π/2)
  (ChRigidSuspension.cpp:84, ChRigidPinnedAxle.cpp:118). The code now builds that order with
  `add_hub_support_first`.
- **articulated_vehicle** `rear_axle_uses_rear_reference_and_inherits_motion` ((2, 0) against (0, 2)): the same
  rigid hub order, fixed by the code change above.
- **double** (three tests): the pivot is ChLinkLockRevolute(chassis, arm) and the ball is
  ChLinkLockSpherical(arm, upright). The tie-rod ball is a ChLinkLockSpherical too, with markers on the chassis
  rotation (ChDoubleWishbone.cpp).
- **independent_rear** (three tests) and **simple_vehicle** `polaris_geometry_and_chassis_mounted_shaft_brakes`:
  the hubs are ChLinkLockRevolute(spindle, support) (ChDoubleWishbone.cpp:205, ChThreeLinkIRS.cpp:189,
  ChSemiTrailingArm.cpp:136).
- **gator** `mixed_brakes_and_failed_second_install_leave_original_vehicle_intact`: the brake reaction follows
  the hub order (ChBrakeSimple.cpp:49-58, ChSingleWishbone.cpp:164), so it is −200.
- **wishbone** `moving_chassis_mirrors_hardpoints_before_mount_offset_and_rotates_wheel_axes`:
  ChDoubleWishboneReduced builds ChLinkLockRevolute(spindle, upright) (ChDoubleWishboneReduced.cpp:122), and
  `ReducedSpec::install` now builds it by default.

### (b) Replays of compiled C++ that got worse: repaired in the code

- **vehicle_steering** `rack_travel_wheels_and_suspension_loads`, **vehicle_feedback** (one test) and
  **vehicle_free** (six tests):
  - Their references are compiled C++: vehicle-steering.sh, vehicle-feedback.csv and vehicle-driver.csv.
  - That generator builds a hand-made ChLinkRevolute hub (vehicle-steering.sh:383), with ChLinkLockRevolute only
    in its stop test.
  - The hub change had given them the lock revolute. `install_with_hubs(false)` now builds the revolute rows
    again, and all pass at their old bounds.
- **axle_replay** `semi_trailing_arm_matches_chrono_vehicle` (spring length 9.3e-6 above 1e-6 at step 120): the
  joint was not the cause.
  - With every step sampled (axle-assembly.sh all-steps), three spring rows agreed within 2e-8 m and the fourth
    carried the other side's state.
  - The replay matched springs at each sample by length rounded to 1e-5 m, then force. A left and a right element
    swapped places at step 119.
  - Both replays now match each element to a TSDA of the table once, by end points and rest length in the
    assembled state. The table lists the TSDAs in system order.
  - All 23 cases pass natively and through Wasm, the semi with ChLinkLockRevolute(spindle, arm) as C++ builds it.
  - The Wasm replay reads the end points through a new export, `world.springGeometry(id)` (spring_geometry).
- **wheeled_brake_lock** `the_locked_hubs_match_the_compiled_vehicle`. Before the hub change this failed on
  Windows only; after it, on Linux too.
  - Rows 1 to 14 now agree within 1e-10. The old departure of 2.0e-4 rad/s at the locking step is gone: its
    cause was the hub order.
  - The release step (row 15) takes the direction of each sliding torque from the sign of relWvel.z of the last
    Update (ChLinkLockBrake.cpp:66-82). With the hubs still locked in that Update, the value is rounding noise:
    +4.2e-14 and +4.4e-15 rad/s on the compiled front brakes, the other sign in the port.
  - Following the lead's answer, the tie is now an input of the replay (commit 70d6a7b6):
    - wheeled-brake-lock.sh writes GetRelativeAngVel().z of each brake's ChLinkLockBrake after the shafts of
      every state row. The table is regenerated, with its other columns byte-identical.
    - `brake::set_brake_tie` / `Drive::set_brake_tie` (JavaScript `world.setBrakeTie`) give a brake the slip
      whose sign decides the next step only. The default stays the documented behaviour, the positive direction
      at an exact zero, with its own unit test. Checkpoints carry a pending tie (drive tags 23 to 26).
    - The replay passes −relWvel.z at the release step: the marker Z of these hubs is the spindle −Y, and the
      relation is checked on the rows where the wheels spin.
  - Every row, the release and the steps after it included, is now within 1.25 times 5.7e-14, 4.1e-12,
    3.1e-11, 1.7e-13 and 9.6e-11, and 1.5e-11 in the brake speeds, natively and through Wasm. The loose bounds
    from the release on are removed.
- **wheeled_chassis_loads** `external_loads_turn_with_the_chassis`. Before, this failed on Windows only; after the
  arm joints, on Linux too.
  - It is a self-consistency test: a run against the same run turned by 2 rad.
  - Its rule, "the loaded spread stays within twice the free spread", fails in C++ too. The compiled HMMWV,
    turned with ChVehicle::Relocate under the same load, has a loaded angular spread of 1.14e-4 rad/s against
    2.2e-5 free at 1000 sweeps. Rust gives 1.12e-4.
  - The bounds are 1.25 times the measured Rust spread; commit 7394b383 carries the C++ numbers.

### Found while running the Wasm replays: wheeled_relocate

The Wasm replay failed at step 340: front-left omega 1.85 against −0.196 rad/s, bound 1.
- C++ evidence: wheeled-relocate.sh rerun with 150 sweeps (byte-identical to the table), 1000 and 4096. Between
  150 and 4096 sweeps the compiled vehicle moves by:
  - 1.6e-3, 3.0e-3 and 2.7e-3 m in position;
  - 8.9e-3 m/s in speed;
  - 1.7 and 2.1 rad/s at the front spindles and 0.29 and 0.18 rad/s at the rear ones.
- Commit adc062d0 "Bound the relocation replay by the convergence of its 150-sweep table" raises z, speed and the
  omega bounds to 1.25 times the larger of the native and Wasm errors: 8.1e-4 m, 0.0124 m/s, 2.6 and 0.28 rad/s.
- What changed it since the hub fix: a19b6d0b, the control arms as ChLinkLockRevolute and ChLinkLockSpherical.
  Native Linux, with a separate target dir per commit:
  - 6f6633e0 (the hub fix) gives speed 2.0e-3 m/s and front omegas 0.34 rad/s.
  - a19b6d0b and HEAD give 3.5e-3 and 0.76.
- Converged on both sides (Rust and C++ at 4096 sweeps), the departures before and after a19b6d0b agree to the
  third digit: speed 1.248e-2 against 1.252e-2, position 4.0e-3 m. The arm joints do not make the compiled
  replay worse; only the unconverged 150-sweep path moved, inside C++'s own spread.
- The lead's Windows run at 7394b383 gives 0.0218 in the speed column at step 340. That is above the new
  0.0124 bound, which is fit to Linux and Wasm, so it stays open.

### Linux numbers the lead asked for

- wheeled_relocate at the READY commit: x 2.7e-4, y 4.4e-4, z 2.4e-4 m, quaternion 4.5e-4, speed 3.5e-3 m/s,
  omegas 0.76, 0.68, 0.031 and 0.029 rad/s, COM velocity 8.1e-3 m/s at most; Wasm z 6.5e-4, speed 9.9e-3,
  omegas 2.05, 1.91, 0.22 and 0.11. All pass.
- wheeled_sync at the READY commit, all 15 tests pass:
  - Windows failed the converged column 2 at step 1660 (7.7e-8). The Linux error in the windows from 1.56 s,
    the steering step included, is 5.81e-8 against the 7.3e-8 bound.
  - Windows failed column 3 of the 150-sweep replay at step 1700. Linux gives 4.17e-5 against 8.6e-5.

## Gates at b0addffa69a1fcd5fe1fc32eb7419edfbd1dbb50

All on Linux. Clippy, doc and the Wasm build ran in /tmp/lane/tgt; the package step ran on an exported copy under
/tmp/lane/pkg.

| gate | where it ran | result |
|---|---|---|
| `cargo test --locked --no-fail-fast` | b0addffa | 6402 passed, 0 failed, 1 ignored (pre-existing) |
| `cargo clippy --locked --all-targets -- -D warnings` | 70d6a7b6 content | passes |
| `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings` | 70d6a7b6 content | passes |
| `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps` | 70d6a7b6 content | passes |
| `cargo fmt --check` | b0addffa | passes |
| `node rust/check-parity.mjs` | 70d6a7b6 content | passes |
| `bash rust/check-portable.sh` | b0addffa | passes |
| "Prepare standalone package", all 201 commands | 0628689b | passes |
| Wasm replays of the changed tables | latest Wasm | pass |
| `node rust/web/test.mjs WASM` and `node rust/tests/boundary_fuzz.mjs WASM` | 0628689b Wasm | pass |

Notes on the table:
- The 70d6a7b6 content is the same as b0addffa: the merge changed one doc comment.
- The package step ran after `package.sh --runtime` and the checkpoint step that produces target/wasm.bin.
  `target/` had to be created in the copy, because builds went to the scratch target dir.
- The changed tables replayed through Wasm: wheeled_brake_lock, axle_replay, wheeled_relocate, wheeled_sync and
  vehicle_cosim_wheeled. 41 replays that build suspensions or wheeled vehicles ran against the new module, all
  passing; vehicle_files needs the repo root as its working directory.
- Merged before the last push: origin/port-chain (bcfb4608, nothing newer) and origin/rust-stack-fix (982b5095,
  one conflict in a doc comment).

## What is left

- **Kink windows.** Two sets of windows depart 10 to 1000 times more than the others, also from converged
  states: the converged window across the steering step of wheeled_sync (window 82, steps 1651 to 1653), and the
  four windows of the cosim node where a driver input changes slope. Both show the same signature; the cause is
  open.
- **The cosim node floor.** The node departs from converged compiled states by 1e-6 m in 10 steps, where
  wheeled_sync stays at 1e-9 m. A compiled run with solver tolerance 0 gives the same departures, so the node's
  solver tolerance is not the cause.
  - Its engine column misses the 20× rule: the 100-sweep error is only 4.8 times the converged one.
  - Not tried: the `revolute_spherical_jacobian` quirk on the node world.
- **PRIMAXX.** It puts the spindle first on chassisRot; the port's marker for it is not checked against a replay.
- **The tie-rod ball.** The ChLinkLockSpherical of the double wishbone has structural coverage only.
- **Windows.** wheeled_relocate (speed 0.0218 at step 340), wheeled_chassis_loads and the two wheeled_sync
  columns above fail on Windows only, per the lead's measurement.
- **A rule slip.** While rerunning the package step under /tmp/lane/pkg, one command removed a file this lane had
  generated there (`rm -f /tmp/lane/pkg/target/replay.bin`). That broke the no-delete rule; nothing in the clone
  or outside /tmp/lane was touched.
- **An ignored doc test.** One doc test of rust/README.md (line 9596, `rust,ignore`) is ignored. It came from
  port-chain, not from this lane.
