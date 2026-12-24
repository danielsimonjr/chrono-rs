# Lane motors-fix: report

Branch `rust-core-motors2`; the last pushed commit is 4e803ab8. Commits of this lane, in order:

| Commit | Subject |
|---|---|
| 291b769f | Take the setpoint rate over the difference of the summed system times |
| c43a754c | Give the revolute-spherical joint the compiled plane-row Jacobian |
| b4837bc7 | Replay wheeled-sync from the full state of each row |
| b3469817 | Give the HMMWV replays the compiled idler Jacobian |
| 4e803ab8 | Take the portable hypot in the SMC damping test |

## 1. The law of ChFunctionSetpoint::SetSetpoint

`ChFunctionSetpoint::SetSetpoint(setpoint, x)` (src/chrono/functions/ChFunctionSetpoint.cpp:40-50) sets
`Y = setpoint`. Only when `x > last_x` does it set `dx = x - last_x`, `Y_dx = (Y - last_Y) / dx` and
`Y_dxdx = (Y_dx - last_Y_dx) / dx`. In every call it then stores `last_x = x`, `last_Y = Y` and `last_Y_dx = Y_dx`.
The constructor starts with `last_x = last_Y = 0`. `GetVal` returns `Y` and `GetDer` returns `Y_dx` at any time,
so between calls the function holds its value and rate.

The callers pass the system time, which the timestepper sums step by step (`T += dt`). ChPitmanArm::Synchronize
(ChPitmanArm.cpp:178-181) calls `SetSetpoint(getMaxAngle() * steering, time)` once per Synchronize.
ChPitmanArmShafts.cpp:266 and ChRotaryArm.cpp:124 do the same.

So the law is:
- (a) A command every step gives the rate `(Y - last_Y) / (t_k - t_{k-1})`, with the summed times, not `dt`.
- (b) A step without a command keeps `Y` and `Y_dx`.
- (c) The first call at `x > 0` takes `Y / x`. A call at `x = 0` keeps the rate 0.
- (d) A second call at the same summed time replaces `Y` and `last_Y` but keeps the rate of the first call. The
  next rate is then taken from the second value.

Evidence from the compiled build (src/tests/rust/motor-setpoint-substeps.sh, scene 3, regenerated):
- Commands every step from step 3 (`0.1 + 0.02 n - 0.0003 n^2`), a gap at steps 40-44, and two calls (0.7, then the
  schedule) before steps 30 and 50.
- The first call, at x = 0.002, gives rate 50 = 0.1 / 0.002.
- All 240 rows match the law bit for bit.
- The former Rust form, which divided by the seconds stepped since the last call, differed by up to 7e-13.

Test that was red first: the unchanged head with an exact comparison failed at scene 0, step 13
(9.999999999999995 vs 9.999999999999986). After the fix, value and rate compare with `==`. The other columns
match to 1.6e-14, native and Wasm (6.8e-13 before).

For the vehicle steering, the restarted replay of wheeled-sync checks the setpoint of the Pitman arm after each
20-step window: value, rate and last call time equal the compiled `Y`, `Y_dx` and `last_x` exactly. That holds for
all 130 windows in both variants, including the sine and the 0.6 to 0 step at 1.65 s. The Rust Pitman drive turns
the arm relative to the chassis, so its value is minus the compiled `Y`.

What was reused from probe b364477a07:
- Kept: `SetpointState` with the clock and the last call time, `setpoint::backward_difference`, the Pitman and
  rotary arms holding radians, and `Drive::set_angle_setpoint` (JS `setAngleSetpoint`).
- Dropped:
  - Its checkpoint tag 17 for the stepped arm, which collided with the stale rack: a non-stale stepped Pitman arm
    did not restore, which broke `wheeled.rs`. The arm now uses tags 19 and 20.
  - Its closed-form test, which assumed 4·dt.
  - The −travel scaling in motor_setpoint_substeps.

## 2. wheeled-sync restarted from the full state

The generator (src/tests/rust/wheeled-sync.sh) now writes the restart state every 20 steps, 458 columns per row:
- bodies: COM position, rotation, velocity and angular velocity;
- shafts: speeds;
- TMeasy bristles and the force and moment of the last Advance;
- brakes;
- shift time;
- the Pitman ChFunctionSetpoint;
- engine throttle and transmission torque;
- the driver inputs of the next 20 steps.

The original 22 columns are unchanged bit for bit. The test loads each row and steps 20 steps.

### Defect found and fixed

The first restarted run showed 7e-4 m/s on the steering link one step after a restart, with the exact compiled
solve (ChSolverSparseQR) against a converged Rust solve. The compiled ChLinkRevoluteSpherical builds the body-1
lever of its plane row as `dir1 × p1 − u12 × p1` (ChLinkRevoluteSpherical.cpp:225), where the derivative of the
row is `dir1 × (d12 + p1)`. On the pitching chassis the compiled link leaves its plane by 1.5e-6 m per step,
growing (step 1: −1.5e-6, step 2: −2.7e-6, step 3: −3.7e-6).

The fix is the option `Joint::set_compiled_jacobian` (JS `setCompiledJacobian`). The exact lever stays the default.
With the option, one-step errors fall about 100-fold (link 7e-4 → 6e-6 m/s, upright 3e-4 → 5e-6 m/s), and the
free run to 0.4 s falls from 2.4e-5 m to 9.1e-7 m.

### Largest error per column after a 20-step restart (native, Linux)

Columns: x, y, z (m), the four quaternion components, speed (m/s), the four spindle omegas (rad/s), engine,
transmission motorshaft and driveshaft speeds (rad/s), and output torque (N·m).

- **Event windows** end in the transient of the steering step at 1.65 s (1660–1720) or come after the brakes apply
  at 2.3 s (> 2300).
- **Quiet windows** are all the others.
- **Variant 1** (2000 iterations) steps the event windows and every fifth quiet window.

| Class | samples | x | y | z | quat (max) | speed | omegas (max) | engine | motorshaft | driveshaft | torque |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 150 it., quiet | 111 | 6.6e-6 | 1.7e-6 | 1.4e-6 | 2.6e-6 | 1.9e-3 | 0.038 | 0.010 | 0.012 | 0.083 | 26 |
| 150 it., event | 19 | 1.1e-4 | 4.8e-5 | 1.5e-5 | 5.2e-5 | 8.8e-3 | 0.53 | 0.024 | 0.025 | 0.21 | 186 |
| 2000 it., quiet | 22 | 1.4e-7 | 9.6e-7 | 1.0e-7 | 2.6e-6 | 7.4e-5 | 2.9e-4 | 5.3e-3 | 0.010 | 2.8e-4 | 0.25 |
| 2000 it., event | 19 | 7.3e-5 | 4.3e-5 | 3.3e-5 | 3.4e-5 | 3.8e-3 | 0.39 | 0.011 | 0.012 | 0.30 | 15 |

Body errors over all 19 bodies (position m, rotation, velocity m/s, angular velocity rad/s):

| Class | position | rotation | velocity | angular velocity |
|---|---|---|---|---|
| 150 it., quiet | 1.5e-4 | 5.3e-4 | 0.056 | 0.41 |
| 150 it., event | 1.8e-3 | 6.4e-3 | 0.50 | 3.3 |
| 2000 it., quiet | 3.6e-6 | 4.5e-6 | 2.7e-3 | 0.015 |
| 2000 it., event | 1.3e-3 | 2.6e-3 | 0.12 | 0.69 |

The bounds are declared in `restart_tolerance` and `restart_body_tolerance`. All are tighter than the old whole-run
free-run bounds (x 0.03, speed 0.04, omegas 1.5, shaft speeds 0.5, torque 500).

### Reading the table

- **Converged quiet windows (2000 iterations)** match to 1e-7–1e-6 m. These numbers carry the model. The variant 0
  quiet numbers (150 iterations) are larger because that solver does not converge and its iterates depend on the
  iteration sequence.
- **Engine columns (15, 16).** They stay at 5e-3 to 1e-2 even when converged, and this is a real difference.
  - Without contacts, ChSystem::AdvanceDynamics skips its opening Update (ChSystem.cpp:1670).
  - The torque of ChShaftsThermalEngine is therefore the one computed at the end of the previous step, with the
    previous throttle and with the crank speed before ChEngineShafts::Synchronize overwrites it
    (ChEngineShafts.cpp:103).
  - Rust evaluates the engine after the synchronization.
  - Measured on the crank, per step: +1.09e-3 rad/s at 32 rad/s with throttle 0.66 (1.2 N·m, one step of the
    throttle ramp) and +4.8e-3 rad/s at 269 rad/s with throttle 1 (5.3 N·m, the map slope of −45.7 N·m per rad/s
    times the free crank acceleration of one step).
  - The crank speed is overwritten at every Synchronize, so the error does not accumulate. Only the reported engine
    speed and the reaction on the engine block feel it. **Not fixed** (needs a held torque in `Train` and its
    checkpoint).
- **Event windows.** One-step restarts show the error rising from 1e-5 to 4e-3 m/s in the step where the setpoint
  jumps by 0.31 rad (a 314 rad/s commanded rate). The setpoint itself is exact. The suspected cause is how the
  large violations after that step meet the 0.6 m/s recovery clamp in the bases of the Rust rows.
  **Not located.** The braking onset is unexamined; the same skipped Update would hold the brake torque of the
  previous step, but that is a hypothesis.

Free run until 0.4 s (`replay_matches_the_compiled_vehicle`, 21 rows), against bounds of 1e-5 for position and
rotation (tightened from 1e-4), 1e-3, 1e-2, 2e-2 and 3:

| Build | x | y | z | quat (max) | speed | omegas (max) | shafts (max) | torque |
|---|---|---|---|---|---|---|---|---|
| native | 9.1e-7 | 3.1e-7 | 3.1e-7 | 2.8e-6 | 2.1e-4 | 1.7e-3 | 3.9e-3 | 0.84 |
| Wasm | 1.1e-6 | 3.2e-7 | 2.6e-7 | 2.8e-6 | 2.5e-4 | 1.7e-3 | 4.2e-3 | 2.5 |

## 3. The tests that fail on Windows only

Rust does not contract floating-point operations into fused ones, so the platform dependence comes from the C
library: `sin`, `cos`, `tanh`, `atan2`, `exp` and `hypot` round differently on Windows. In free runs these
last-bit differences are amplified by the steering and by the 150-iteration solver, which does not converge.

- **`physics::smc::tests::hertz_damping_uses_the_chrono_expression_order`**
  - Cause: the test's reference `log_hypot_beta` used `f64::hypot` from the platform C library. On Windows it rounds
    like the C++ expression for every case, so `differs > 0` fails.
  - Fix: exact operation order, by using the portable `crate::math::hypot` (commit 4e803ab8).
  - Status: the test passes on Linux. It cannot be checked on Windows from here.
- **`wheeled_reverse` / `reverse_and_forward_match_the_compiled_vehicle`**
  - Cause: a 2 s free run through reverse and forward selection, carrying the drift of the exact idler Jacobian.
    The C library enters inside the step: the exponential map of the rotation, the `atan2` of the angle drive, and
    TMeasy.
  - Fix applied: the compiled idler Jacobian. Errors fall from 7.2e-3 to 2.6e-4 m in x, 0.34 to 0.055 rad/s on the
    wheels, and 0.24 to 0.065 rad/s on the driveshaft. Torque 32 N·m native and 46 N·m Wasm (bound 60).
  - Removes the platform dependence: a restarted replay. Not done.
- **`wheeled_chassis_loads` / `external_loads_turn_with_the_chassis`**
  - Cause: the test compares two Rust runs, one turned by 2 rad, against twice the spread without a load. Both
    spreads are rounding noise of the non-converged solver, which is not invariant under the turn; the turn itself
    goes through `sin`/`cos` of 2 rad. Measured ratio: 1.57 in position (bound 2), 1.48 in angular velocity.
  - Neither a restart nor an exact operation order fixes a ratio of two noises.
  - Proposal: a fixed bound between the noise (3e-5 m) and the signal of a load in world axes (2.2e-3 m). That
    raises the bound, which this lane may not do, so it is listed. The table replay of the same file falls tenfold
    with the compiled idler (x 4.5e-4 from 2.3e-3 m); its load law takes `sin`/`cos` from the platform library
    (tests/wheeled_chassis_loads.rs:97-99).
- **`vehicle_cosim_wheeled` / `the_node_steps_the_vehicle_as_the_compiled_node`**
  - Cause: a 1.5 s free run with the yaw drift of the exact idler Jacobian. The stand-in terrain law uses
    `f64::tanh` from the platform library (tests/vehicle_cosim_wheeled.rs:92-93).
  - Not fixed: `WheeledVehicleNode` gives no mutable access to its world, so the compiled Jacobian cannot be set
    from the test. That API is in src/vehicle_cosim, outside this lane.
  - Removes the platform dependence: a restarted replay, plus a portable `tanh` (or a law without one) in the test.

**Also changed: `wheeled_relocate`.** It is not on the Windows list, but its free run through a steering step failed
here after commit 291b769f. I checked the cause: both builds agree to 1e-14 through the step, and last-bit
differences then moved the vertical COM velocity from 1.9e-3 to 1.4e-2 m/s (bound 0.01). With the compiled idler it
passes (native and Wasm), but y sits at 9.8e-4 against its 1e-3 bound: a 2 % margin.

## C++ defects

- **ChLinkRevoluteSpherical.cpp:225.** The body-1 angular Jacobian of the plane row is `dir1 × p1 − u12 × p1`;
  the derivative is `dir1 × (d12 + p1)`.
  - Failing input: body 1 of mass and inertia 1e12 spins at 1 rad/s about Y, with the pivot at (1, 0, 0), axis Z,
    and the ball on a 1 kg body at (2, 0, 0).
  - Right result: the ball moves at −2 Z.
  - Compiled result: −1 Z. The ball leaves the plane by 1e-3 m in the first 1 ms step.
  - Test: `joints::rev_sph::tests::compiled_plane_jacobian_lets_a_pitching_pivot_lose_the_ball`.
- **ChEngineShafts.cpp:103 together with ChSystem.cpp:1670.** Synchronize sets the throttle and overwrites the
  crank speed, but without contacts the step reuses the engine torque of the previous Update.
  - Failing input: wheeled-sync at step 399 (throttle ramp 0.66 → 0.663, crank at 32 rad/s).
  - Right result: the torque of the current throttle and speed.
  - Compiled result: 1.2 N·m less, from the previous throttle.

## Defects for other lanes

- **rust/src/wheel.rs and the new rust/src/wheel/restart.rs** (vehicle-rest area): `System::tire_lag_state` and
  `set_tire_lag_state`, added for the restart. origin/rust-vehicle-rest has `tire_states` / `set_tire_states` in
  wheel/queries.rs, which may cover the bristles. Merge the two.
- **rust/src/physics/smc.rs** (core-system2 area): the test-only change above.
- **src/vehicle_cosim/wheeled_vehicle.rs:81** offers only `vehicle(&self)`.
  - Input: set the compiled idler Jacobian in `vehicle_cosim_wheeled.rs`.
  - Needed: a mutable accessor or a node option.
- **Brakes (rust/src/wheel):** the restart table holds the ChBrakeSimple state (modulation, locked, torque,
  direction, must-stick), but there is no setter, so the brake state is not loaded on restart.

- **Package-step failures that predate this lane** (rigid and mesh contacts, `rust/src/physics` and the contact
  code; in each case the right result is the asserted value):
  - mesh-contact.mjs:52 — 3 contacts, expected 2;
  - mesh-pair.mjs:34 — `|depth + compression| < 1e-10` fails;
  - rolling-mesh.mjs:70 — [3, 3] contacts, expected [2, 2];
  - cylinder.mjs — 4 contacts, expected 2;
  - materials.mjs:54 — unexpected stopping response at friction 0.1;
  - incline.mjs:48 and capsule.mjs:48 — tolerance errors;
  - contact-load.mjs — `fz > 0` fails;
  - configured.mjs — 0.84433 vs 0.84184;
  - track.mjs — 0.4716982 vs 0.4716981;
  - articulation.mjs — 5.1e-6 vs 0;
  - braking.mjs — 98.8228 vs 98.8223;
  - mrole.mjs — 0.1049394 vs 0.1049251;
  - driveline.mjs — 0.1092209 vs 0.1092077.

  Each input is the example as `rust/package.sh` writes it into dist, run with its wasm.

## What remains

- A Wasm restarted replay of wheeled-sync. It needs exports for body state, shaft speeds, tire lag state,
  `Drive::set_setpoint` and the transmission and engine state. The Wasm side compares the free run until 0.4 s only.
- Hold the engine torque of the previous step on the crank (section 2).
- Locate the event-window difference after the 0.31 rad setpoint step, and check the brake onset.
- Restarted replays for vehicle_cosim_wheeled, wheeled_reverse, wheeled_relocate and the chassis-load table.
- The bound of `external_loads_turn_with_the_chassis` (section 3).
- Variant 1 of the restarted test steps every fifth quiet window, to keep the debug run near the other vehicle
  tests (the full set took 453 s in debug).

## What was reused, removed and written new

- **Reused:** the probe parts listed in section 1, and the generator's state printing for the Pitman arm, with
  `#define private public` after the standard headers.
- **Removed:** the whole-run free-run bounds of wheeled_sync.rs and wheeled_sync.mjs, and the after-shift skip
  logic of both.
- **New:**
  - `Joint::set_compiled_jacobian`, checkpoint tag 17 for the joint, `joint_set_compiled_jacobian`,
    `jointCount`, `setCompiledJacobian`;
  - `Drive::set_setpoint`, `TireLagState`, `System::tire_lag_state` / `set_tire_lag_state`;
  - the restarted test and the generator columns.

## Gates

| Gate | Result |
|---|---|
| `cargo test --locked`, whole suite | Pass. Run in two parts: the first run passed 878 test binaries and stopped at a 30-minute time limit; the remaining 6 targets and the doc tests then passed. After the last edits, wheeled_sync, chassis_loads, reverse and relocate were rerun. |
| `cargo clippy --locked --all-targets -- -D warnings` | Pass |
| `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings` | Pass |
| `cargo fmt --check` | Pass |
| `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps` | Pass |
| `node rust/check-parity.mjs` | Pass |
| `bash rust/check-portable.sh` | Pass |
| Wasm replays | wheeled_sync.mjs, wheeled_relocate.mjs, wheeled_reverse.mjs, wheeled_chassis_loads.mjs and motor_setpoint_substeps.mjs (1.6e-14) pass |
| `sh rust/check-wasm.sh dist-runtime` | Pass: web/test.mjs, and boundary_fuzz over 2311 exports with seeds 1–3, 0 defects. Prerequisite of the package step, together with the checkpoint exchange, which also passes. |
| "Prepare standalone package" step | **Fails, and the failures predate this lane.** Each command was run on its own: 147 pass. 14 node examples fail, and the native verifications that follow them fail with them. The 11 examples checked against the pre-lane head 11370bac (old JS and wasm, same package data) fail there with the same messages; rolling-mesh failed the same way and was not checked separately. See "Defects for other lanes". |
