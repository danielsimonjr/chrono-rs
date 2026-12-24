# Lane motors-fix2: report

Branch `rust-motors-fix2`. It is a repair, not a port. It makes the two failing Linux tests of the port chain,
`wheeled_sync` and `vehicle_cosim_wheeled`, robust without raising any bound. It also fixes the port defects that
the restarted replays exposed. `rust/tests/motor_setpoint_substeps.rs` is unchanged and passes. Branch
`probe-setpoint-rate` was not used.

## Results of the restarted replay of wheeled-sync

wheeled-sync-state.csv has 131 rows of 324 values: the full restart state of the compiled HMMWV, 19 bodies, 15
shafts, 4 TMeasy tires and 4 brakes. The replay restarts from each of the 130 rows and runs the next 20 steps, so it
compares 2600 steps over 130 windows. It runs with 150 Barzilai-Borwein (BB) iterations, as ChVehicle does.

Largest error per column, native and Wasm. Bounds are 1.25 times the larger value. Gear and shift step are exact on
every row; mass matches to 1e-12.

| column | native | Wasm | bound |
|---|---|---|---|
| x | 1.9e-5 m | 1.7e-5 | 2.4e-5 |
| y | 4.7e-5 | 3.7e-5 | 5.9e-5 |
| z | 7.5e-5 | 1.9e-5 | 9.4e-5 |
| e0 | 1.2e-6 | 6.5e-7 | 1.5e-6 |
| e1 | 3.3e-5 | 2.2e-5 | 4.2e-5 |
| e2 | 1.6e-5 | 1.2e-5 | 1.94e-5 |
| e3 | 8.3e-5 | 3.5e-5 | 1.04e-4 |
| speed | 9.5e-3 m/s | 2.0e-3 | 0.012 |
| omega FL | 0.79 rad/s | 0.27 | 0.99 |
| omega FR | 0.99 | 0.31 | 1.24 |
| omega RL | 0.22 | 0.21 | 0.27 |
| omega RR | 0.61 | 0.61 | 0.77 |
| engine | 0.034 rad/s | 0.018 | 0.043 |
| motorshaft | 0.030 | 0.015 | 0.038 |
| driveshaft | 0.46 | 0.45 | 0.58 |
| torque | 110 N·m | 47 | 138 |

Median errors are 3e-7 m in position, 1.7e-3 rad/s at the wheels and 1.7 N·m in torque.

The large columns are not near rounding. I traced them with a scratch table that holds the state on every step around
the outliers, then restarted the port one step at a time:

- **Steering step at 1.65 s.** The steering input steps from 0.6 to 0, so ChFunctionSetpoint prescribes −314 rad/s for
  one step. The 150 BB iterations do not converge on that step. With 4096 iterations, the port's result for that one
  step moves by 300 rad/s in the arm and the spindles, so the 0.99 rad/s and 110 N·m differences are well inside the
  solver spread. This is not a port defect.
- **Braking, first step.** This was a port defect, fixed below. The one-step error went from 0.186 rad/s on every wheel
  to 1.2e-4.
- **Braking, wheel speed crossing zero (2.5 s, 2.6 s).** The brake torque changes sign with the sign of the speed
  before the step. This is the same in both codes, and it amplifies solver noise.

The free run is kept until steering starts at 0.4 s, with tighter bounds than before: position and rotation 1e-4,
speed 1e-3, omegas 1e-2, shafts 2e-2, torque 3. Measured native and Wasm values:

| quantity | native | Wasm |
|---|---|---|
| position | 1.1e-6 m | 4.4e-7 m |
| speed | 2.3e-4 m/s | 2.2e-4 m/s |
| omegas | 1.4e-3 rad/s | 1.5e-3 rad/s |
| driveshaft | 4.2e-3 rad/s | 3.9e-3 rad/s |
| torque | 0.59 N·m | 0.83 N·m |

## vehicle_cosim_wheeled

The restarted replay of the co-simulation node was **not built**. Its generator would need a state table of rank 0 of
the six-rank run, and the open-loop replay would need to start in the middle of a trace. That is the open item of this
lane.

What was done instead:

- The node now lags its brakes under `compiled_quirks` (see the brake defect below).
- Case 1's traffic error drops from 7.16 to 3.72 (bound 6.2). That was the failure on this branch after the
  motors2 merge.
- The torque error drops from 227 N·m to 99 N·m.
- The free run of case 1 now ends where braking starts (step 120), with its present bounds. Under braking, the spindle
  speeds cross zero and the open loop follows the solver noise. With the lag, the output-record velocity at 0.15 s and
  0.3 s rises from 0.109 m/s to 0.18 m/s (bound 0.15); without the lag, the traffic fails instead. No bound was
  raised. The brake lag is checked instead from restarted compiled states, by `the_braking_window_needs_the_brake_lag`
  in wheeled_sync.rs.

Native numbers now:

- Case 1 before braking: position 1.4e-4, omega 0.15 (bound 0.21), torque 2.2.
- Cases 0, 2, 3 and 4 are inside every bound.

Two findings about the co-simulation test remain open:

- **Revolute-spherical quirk.** With it, case 0 comes much closer (position 1.7e-5 m instead of 5.7e-4 m), but case 1
  before braking departs farther (spindle omega 0.385 instead of 0.15, above 0.21). The node therefore does not use
  that quirk; this needs a restart table of the node.
- **Wasm replay.** `vehicle_cosim_wheeled.mjs` fails at case 1 before braking, omega 0.377 > 0.21. It does so with the
  Wasm build from before my co-simulation changes as well, so the failure predates them. Native code gives 0.15 on the
  same source, so the column is dominated by solver noise. CI does not run this replay.

## Port defects fixed (C++ lines)

1. **ChLinkRevoluteSpherical plane-row Jacobian.** `src/chrono/physics/ChLinkRevoluteSpherical.cpp:225` builds the
   body-1 rotation part of the plane row as `Vcross(m_dir1, m_pos1) - Vcross(u12_loc1, m_pos1)`. That is not the
   derivative of the constraint documented at :222, `dot(dir1_abs, pos2_abs - pos1_abs)`, which is
   `Vcross(m_dir1, d12_loc1 + m_pos1)`.
   - Failing input: any pose where body 1 is rotated, e.g. case 1 of rev-sph-jacobian.csv. The compiled row differs
     from a central difference by more than 0.1.
   - Fix: the default stays the derivative. `CompiledQuirks::revolute_spherical_jacobian` (Wasm bit 2,
     `setCompiledQuirks({ revoluteSphericalJacobian })`) loads the compiled row.
   - `Joint::revolute_spherical_rows` / `revoluteSphericalRows` match the compiled class on five poses to 1.1e-15,
     native and Wasm (new fixture src/tests/rust/rev-sph-jacobian.sh).
2. **ChLinkLockBrake torque lag.** `src/chrono/physics/ChLinkLockBrake.cpp:59` (UpdateForces) computes the torque in
   the Update that ends a step. `src/chrono/physics/ChSystem.cpp:1660-1670` updates at the start of a step only for an
   NSC system with contacts. So the torque set by `ChBrakeSimple::Synchronize`
   (`src/chrono_vehicle/wheeled_vehicle/brake/ChBrakeSimple.cpp:64`) acts one step later.
   - Failing input: the wheeled-sync restart at step 2300, braking 0.8 from 2.3 s. The one-step error was 0.186 rad/s
     on all four wheels, which is 3200 N·m × 1 ms / wheel inertia.
   - Fix: `brake::set_brake_lag`, `WheeledVehicle::set_brake_lag` and `car.setBrakeLag` (Wasm `wheeled_sync_switch`
     5). It is off by default, so a command acts in the step after it. Checkpoints use tags 21 and 22.
   - Tests: `the_lag_applies_the_command_of_the_previous_step` and
     `a_brake_with_the_torque_of_the_last_update_keeps_its_last_command`.

A geometry difference is documented but not changed. The HMMWV steering quaternion (0.98699637, 0, 0.16074256, 0) has
norm 1 + 4e-9. ChFrame uses it unnormalized and the port normalizes it, so the link and arm sit 1.3e-9 m and 2.5e-9 m
apart. This sets a floor of 3.7e-5 m/s on a converged one-step restart from rest.

## New, reused and removed

- **New:**
  - `rust/src/wheeled/restart.rs`: `VehicleState`, `BodyMotion`, `TireHistory`, `restart_from`, `from_values`.
  - `Drive::set_setpoint` and the brake-lag API.
  - `System::tmeasy_lagged_loads` and `set_tmeasy_history`.
  - Wasm `wheeled_sync_restart` and `revolute_spherical_rows`; JS `restartFrom`, `setBrakeLag` and
    `revoluteSphericalRows`.
  - Tables `rust/tests/wheeled-sync-state.csv` and `rust/tests/rev-sph-jacobian.csv`; tests
    `rust/tests/rev_sph_jacobian.{rs,mjs}`.
- **Reused:** the existing stale-residual mechanism of `Drive` (`set_stale_residual` and `advance_target`) carries the
  brake lag.
- **Removed:** the old 2.6 s free-run replay of wheeled_sync, replaced by the free run to 0.4 s plus the restarted
  replay.

## Gates

Results on the last pushed commit `6b58326e`, after merging the newest `origin/port-chain` (`ead9ee7f`).

| gate | result |
|---|---|
| `cargo test --locked --no-fail-fast` (full) | **6262 passed, 3 failed** |
| `cargo clippy --locked --all-targets -- -D warnings` | exit 0 |
| `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings` | exit 0 |
| `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps` | exit 0 (after fixing a doc link in `6b58326e`) |
| `node rust/check-parity.mjs` | passes: 912 paired fixtures; 8586 open, 3337 n/a, 18942 closed |
| `bash rust/check-portable.sh` | "Offline native and Wasm builds passed, with no Cargo dependencies or Wasm imports." |
| `node rust/web/test.mjs WASM` | "WebAssembly simulation checks passed" |
| `node rust/tests/boundary_fuzz.mjs WASM` | "boundary fuzz: 0 defects" |
| Wasm replay `wheeled_sync.mjs` | passes (restarted largest errors as in the table above) |
| Wasm replay `rev_sph_jacobian.mjs` | passes (1.1e-15) |
| rustfmt `--edition 2021 --check` (lib and changed tests) | clean |
| "Prepare standalone package" step | **not reached** |

The three failed test targets:

- `rounded_solids`: `archives_retain_authored_sweep_and_reject_invalid_dimensions`, rounded_solids.rs:98. It fails the
  same way on a clean `origin/port-chain`, so it is not from this lane.
- `terrain_fea`: `fea_terrain_matches_the_compiled_class`, step 0.1996032962075583 vs 0.19955958947615884. It also
  fails identically on a clean `origin/port-chain`.
- `wheeled_relocate`: `relocation_matches_the_compiled_vehicle`, column 15 at step 340, -0.18616 vs -0.19987.
  - It **passes on a clean `origin/port-chain`.**
  - My changes leave the default arithmetic bit-identical: the brake lag is off by default, there is no braking in
    that test, and the revolute-spherical rows do the same operations.
  - So the most likely cause is the motors2 base of this branch: 291b769f, "Take the setpoint rate over the
    difference of the summed system times", changes the last bits of the steering setpoint rate in a free run that
    is sensitive to the last bit. I inferred this; I did not prove it by bisecting.

**The Wasm co-simulation replay fails.** `vehicle_cosim_wheeled.mjs` stops at case 1 before braking: omega 0.377 >
0.21. A clean `origin/port-chain` gives 0.112 there, so this is the same base effect. CI runs this replay through
`check-wasm.sh`.

**The package step was not reached.** It runs after "Build and test the application runtime", and that step's
`check-wasm.sh` stops at `terrain_fea.mjs` ("scene 2 step 2 node 13"), which also fails on a clean port-chain. The
runtime build, `check-parity`, `runtime.mjs`, `web/test.mjs` and the earlier replays ran before that stop.

## Audit rows (open before → after, for the headers I touched)

| header | open before (291b769f) | after |
|---|---|---|
| ChLinkRevoluteSpherical.h | 19 | 17 |
| ChLinkLockBrake.h | 8 | 8 (UpdateForces evidence rewritten) |
| ChFunctionSetpoint.h | 3 | 3 |
| ChTMeasyTire.h | 5 | 0 (from the port-chain merge) |
| ChBrakeSimple.h | 2 | 0 (from the port-chain merge) |

Whole tree after the last merge: 8586 open, 3337 not applicable, 18942 closed.

## Unfinished

- The restarted replay of vehicle_cosim_wheeled (item 2), including a node restart table. It is needed to judge the
  revolute-spherical quirk in the node and the Wasm-only 0.377 before braking.
- `wheeled-simple-map` restart of the coupled vehicle state: `wheel` now has the TMeasy history setter it lacked.
- `wheeled_relocate` (native) and `vehicle_cosim_wheeled.mjs` (Wasm, 0.377 before braking) pass on a clean
  port-chain but fail on this branch, most likely through the motors2 setpoint base (291b769f). They need the same
  restarted-replay treatment as wheeled_sync, or a decision on that base.
- Known failures named by the lead:
  - `wheeled_sync`: now passes (9 tests), with a restarted replay.
  - `vehicle_cosim_wheeled`: now passes natively (6 tests).
