# Review of lane motors-fix2 (branch rust-motors-fix2)


## Base

- Merged origin/port-chain (996c31b081) into the branch: conflicts in physics.rs, wasm.rs, chrono.mjs,
  core_gravity_update.rs, PARITY.md, audits/README.md. `CompiledQuirks::revolute_spherical_jacobian` moved from
  Wasm bit 2 to bit 16 because port-chain took bits 2, 4, 8. origin/main was already an ancestor.
- Reference build: /tmp/ref, Chrono_core + Chrono_vehicle, Release, same flags as the brief. Proof:
  `wheeled-sync.sh` regenerates `wheeled-sync.csv` and `wheeled-sync-state.csv` byte-identical to the committed files.

## 6(a) Solver spread or port defect? (wheeled_sync restarted replay)

The C++ generator was run with 150, 4096 and 16384 BB sweeps (scratch copy of wheeled-sync.sh with the sweep count
as argument and the state table for every variant). The Rust restarted replay was run with the same counts (the
16384 run needs the cap of `set_bb_contact_settings` lifted in a scratch build; 4096 is the cap of the port).

Largest error per column over the 130 restarted windows (20 steps each):

| column | 150 | 4096 | 16384 | row of the largest (4096) |
|---|---|---|---|---|
| x (m) | 1.9e-5 | 2.2e-5 | 2.2e-5 | 1660 |
| y (m) | 4.7e-5 | 5.9e-5 | 5.9e-5 | 1660 |
| z (m) | 7.5e-5 | 2.2e-5 | 2.2e-5 | 1660 |
| speed (m/s) | 9.5e-3 | 1.2e-3 | 1.2e-3 | 1660 |
| omega FL (rad/s) | 0.79 | 0.393 | 0.393 | 1660 |
| omega FR | 0.99 | 0.283 | 0.282 | 1660 |
| omega RL | 0.22 | 0.022 | 0.022 | 1660 |
| omega RR | 0.61 | 0.017 | 0.017 | 1660 |
| engine (rad/s) | 0.034 | 0.0101 | 0.0101 | 1660 |
| motorshaft | 0.030 | 0.0113 | 0.0113 | 1700 |
| driveshaft | 0.46 | 0.075 | 0.075 | 1660 |
| torque (N·m) | 110 | 14.4 | 14.4 | 1660 |

Medians (150 → 4096): omega FL 1.7e-3 → 4.1e-5, torque 1.7 → 0.076, speed 1.6e-4 → 2.4e-6.

Verdict:
- Braking rows (2.5 s, 2.6 s): the author's reason holds. At 4096 sweeps those rows fall out of the largest errors.
- Steering-step window (row 1660): the author's reason is FALSE. 4096 and 16384 sweeps give the same error to three
  digits (0.3927 / 0.3930 rad/s, 14.45 / 14.42 N·m), so both codes are converged and the difference stays.

Localisation (one-step restarts from a C++ table with a row on every step 1640–1665, 4096 sweeps on both sides):
- step 1651 (the input step) matches to 2e-3 rad/s;
- every step from 1652 to 1664 differs by up to 0.75 rad/s at the front spindles and 0.6 m/s in the front-left
  spindle velocity;
- the compiled state after the step has a drift of 9.05e-3 m and 5.2e-3 rad on joint 4 (front-left spindle hinge),
  which decays by 0.6e-3 m per step: the recovery clamp of 0.6 m/s is saturated.

Cause: C++ `ChDoubleWishbone.cpp:202-205` builds the spindle joint as `ChLinkLockRevolute(spindle, upright,
ChFrame(points[SPINDLE], spindleRot * QuatFromAngleX(pi/2)))`: three position rows in the axes of marker 2 and
two rotation rows from the quaternion of marker 1 relative to marker 2, each clamped on its own. The port
(`rust/src/axle.rs:299`) uses `Joint::revolute(upright, spindle, ...)` (Rotation::Hinge): position rows in world
axes and rotation rows as full angles. While the clamp is inactive the two give the same velocities to second order
in the drift. When the clamp saturates, they give different recovery velocities.

Confirmation: with the hub as `Joint::lock_revolute(spindle, support, Frame(point, spindleRot * X(±pi/2)))` the
restarted replay at 4096 sweeps falls to 3.5e-3 rad/s (omega FL), 9.1e-3 (FR), 1.02 N·m and 4.6e-4 m/s at row 1660,
which is still the largest row but now 100 times smaller. Fixed in b333e1c093.

## Second residual that does not fall with sweeps

Engine motorshaft (column 15) and transmission motorshaft (column 16): medians 1.3e-3 / 3.8e-3 rad/s at 150
sweeps and 1.5e-3 / 4.9e-3 at 4096 and 16384. About 1.0e-2 rad/s on rows 760–820 at every count. The cause was
not found.

## Defects (fixed)

| # | file:line | input | wrong | right | commit |
|---|---|---|---|---|---|
| 1 | rust/src/joints/rev_sph.rs:62 | `Joint::RevoluteSpherical { length: -1, .. }` pushed into `System::joints` | rows and `append` accepted it (the lane dropped the `length < 0` check) | refused, as before the lane | 6f37b564f8 |
| 2 | rust/src/axle.rs:299 | wheeled_sync restart at 1.64 s, 4096 sweeps | 0.393 rad/s at FL, 14.4 N·m | 3.5e-3 rad/s, 1.02 N·m (hub as ChLinkLockRevolute, ChDoubleWishbone.cpp:202-205) | b333e1c093 |
| 3 | rust/tests/wheeled_sync.rs (limit test) | count 4097 without records | refused for its length, not for the cap | whole records at 4096 parse and at 4097 are refused, all four lists | 4503e95fd3 |
| 4 | rust/tests/wheeled_sync.rs, rust/README.md | claim "solver spread" at 1.65 s | false | corrected text plus a converged replay (wheeled-sync-converged.csv, variant 2 of the generator) | 4503e95fd3, b333e1c093 |

## Tests that fail on the branch now (open, with numbers)

- `wheeled_sync::restarts_from_each_compiled_state_match_the_next_row` (150 sweeps): x at step 1660 is 2.41e-5 m
  against the bound 2.4e-5. At 4096 sweeps the same window gives 8.1e-7, so this row is 150-sweep noise. The bound
  was not raised: the lead decides.
- `wheeled_sync::the_braking_window_needs_the_brake_lag` (150 sweeps): speed 7.1e-4 m/s against 1.62e-5. The
  driveshaft improves from 0.0152 to 0.0019 rad/s. Not explained. A converged variant of this window is the next
  step: the converged table has the row at 2300.
- Both come from the hub fix (b333e1c093). Before it they passed.

## 6(b) vehicle_cosim_wheeled under braking

The `break` at step 120 ends case 1 before any output record (`k % 150`) and before every traffic call after step
120. No test now covers the co-simulation node under braking. `the_braking_window_needs_the_brake_lag` covers
`WheeledVehicle`, not the node. A restarted or converged node comparison needs a C++ state table of rank 0. That
needs `mpicxx` and `Chrono_vehicle_cosim`. Neither is in the image (`which mpicxx` is empty) and I did not build
them. Not done.

## 6(c) Bounds

- wheeled_sync: the old 2.6 s free-run bounds (0.03 m, 1.5 rad/s, 500 N·m and so on) are gone. A free run to 0.4 s
  with tighter bounds and the restarted replay replace them. No bound of the lane is above its value at the
  start commit. b333e1c093 changes no bound.
- vehicle_cosim_wheeled: all values are as at 059f7ddc63. Only the comparison range of case 1 is shorter.

## 6(d) Brake lag

The default is the documented behaviour: the brake applies the command of the present Synchronize.
`set_brake_lag` / `car.setBrakeLag` gives the compiled lag. Tests exist for both cases
(`the_lag_applies_the_command_of_the_previous_step`, `the_braking_window_needs_the_brake_lag`). The switch is
separate, not a field of `CompiledQuirks`. The co-simulation node turns it on under its own `compiled_quirks`. I
kept that design. Claim checked in the C++: ChLinkLockBrake.cpp:59-100 computes C_torque in UpdateForces, and
ChSystem.cpp:1660-1670 updates at the start of a step only for NSC with contacts.

## C++ defects checked in the C++ text

- ChLinkRevoluteSpherical.cpp:225: the plane row of body 1 is `Vcross(m_dir1, m_pos1) - Vcross(u12_loc1, m_pos1)`.
  This is not the derivative `Vcross(m_dir1, d12_loc1 + m_pos1)` of the constraint at :222. I derived it by hand
  and agree. The default is the derivative and `compiled_quirks` gives the compiled row. Tests: rev_sph_jacobian.rs
  and .mjs.

## Claims of the author that were wrong

- "150 BB iterations do not converge on the steering step, so 0.99 rad/s and 110 N·m are solver spread": false. The
  error does not fall between 4096 and 16384 sweeps. The cause is the hub joint class (defect 2).
- "Wasm wheeled_sync_switch 5" in the report: the code uses 4.

## Other findings (not fixed)

- Engine and transmission motorshaft speeds (columns 15 and 16): about 1e-2 rad/s on rows 760–820 and a median of
  4.9e-3 at every sweep count. This is not solver noise. The cause was not found.
- Hub body order and marker frame of ChRigidPinnedAxle.cpp:118, ChRigidSuspension.cpp:84 (support first,
  chassisRot) and ChHendricksonPRIMAXX.cpp:279 (chassisRot): the port uses the spindle-first form for every
  template. The difference shows only when the clamp saturates. Owner: rust-suspension-rest (open rows of
  wheeled_vehicle/suspension). No open branch changes axle.rs today.
- The WheeledVehicleNode does not use the revolute-spherical quirk (the author's choice). Not re-checked after the
  hub fix.

## Audit rows

ChLinkRevoluteSpherical.h has 17 open rows (getters GetPoint1Rel, GetDir1Rel, GetPoint2Rel, GetDistance, frames,
reactions, Initialize overloads). ChLinkLockBrake.h has 8 open rows. I closed none. Several cells give "no getter"
or "No reaction getter" as a reason, which is not valid. They are open rows, not n/a, and stay open for a later lane.
Tree count after the merge: 8425 open, 3410 n/a, 19030 closed.

## What I did not read or run

- The core-motors2 commits inside the lane diff (archive spindle, setpoint substeps, rotation spindle switch): not
  read line by line.
- The 40-row sample of closed audit rows, the n/a sample and per-function mutation checks: not done.
- Wasm: no Wasm build and no run of `wheeled_sync.mjs`, `rev_sph_jacobian.mjs` or `vehicle_cosim_wheeled.mjs` after
  the merge. The quirk bit moved from 2 to 16, but the tests call the JavaScript option, not the raw bit.
- No converged Wasm replay. The native converged replay runs every eighth window plus windows 81–85, not every
  window: 4096 sweeps for all 130 windows take about 16 minutes in a debug build.
- Full `cargo test --locked --no-fail-fast`, `check-portable.sh`, `package.sh` and the "Prepare standalone package"
  step: not run. vehicle_cosim_wheeled was not re-run after the hub fix (it uses the same hub).
- Gates run: clippy on all targets (passes at b333e1c093), `cargo test --test wheeled_sync` (8 pass, 2 fail as above),
  `cargo test --lib joints::rev_sph::` (passes), and `check-parity` (passes). The wasm32 clippy and rustdoc ran only
  at 6f37b564f8.
