# Review of the lane robot-gaps

Branch `rust-robot-gaps`. Base of the lane `f2f0cd41`. Merged first
`origin/rust-core-motors` (95c66f41; `origin/main` was already contained).
Conflicts: the vehicle and robot rows of `rust/PARITY.md` (vehicle row from
rust-core-motors, robot row from the lane; the base did not change the robot
row) and the table of `rust/audits/README.md` (rust-core-motors side with its
extra column, counts refreshed with `check-parity --write`; no lane row was
missing on that side).

## Reference build

Chrono_core Release shared, the flags of the brief, Eigen 3.4.0 from apt
(the package index needed `apt-get update`). Proof: `robot-viper.sh`,
`robot-viper-step.sh` and `robot-curiosity-step.sh` regenerated
bit-for-bit identical to the committed tables (0 differing fields in 90,
2440 and 4720 rows). The generators compile the real `Viper.cpp` and
`Curiosity.cpp` against Chrono_core; no formula is copied.

## Defects fixed

| # | file:line | input | wrong result | right result | commit |
|---|---|---|---|---|---|
| 1 | `rust/src/joints.rs` (joint-only branch after the BB solve, `refine(...).ok_or(NoSolution)`) | `Curiosity::in_system(robot::viper::default_system(), ...)` with the inputs of `robot-curiosity-step.sh` | `StepFailure::NoSolution` at step 105 (speed) and step 160 (DC): BB stops at 256 iterations (violation 3.4e-7 and 3.9e-6 m/s), `solver::refine` fails in `free_step` (Cholesky rejects the singular 105/111-row matrix and both MINRES passes fail) | the step: a warm BB solve continues and reaches 9.6e-11 in 1191 and 9.8e-11 in 1137 iterations; at step 113 it stalls at 1.0036e-10, accepted below 1e-9. Contradictory rows (`step_failure.rs`, `bushing_contact.rs`) stall at 5e-7 to 0.6 and still fail | 06e942a1 |
| 2 | `rust/src/robot/rover_step.rs` `RoverSystem::step` (held angles) | any new steering or lift angle in the air, e.g. Curiosity DC, `SetSteering(0.25)` | the angle acted one step late, always, with no switch (the lane called it "not configurable") | the header of `ChLinkMotorRotationAngle.h:22-24` imposes the angle "via an exact function of time f(t)"; the late angle comes from `ChSystem.cpp:1660-1672` (no Update before the solve without NSC contacts) and depends on unrelated contacts. Default now: the angle acts in the next step (drive rate 1.2/cos(0.125) = 1.2094 rad/s in the first step); `set_compiled_quirks(true)` (Wasm `rover_compiled_quirks`, JS `setCompiledQuirks`) gives the compiled one (rate 0 in the first step, 1.2094 in the second, as the table rows 2,0,50..52). The replays run with the quirks on | 08b29ed8 |
| 3 | `rust/src/wasm/rover.rs` `rover_part_motion` | any call | reset the rover's compiled-quirks flag to false after each call | restores the previous value | 08b29ed8 |
| 4 | `rust/tests/robot_curiosity_step.{rs,mjs}` tolerances | DC variant | shared tolerances 1e-10 m, 1.3e-7, 1.5e-4 against errors of 4e-14, 5e-11, 9e-8 (up to 2500 times the error; the shift study below gives the true spread) | per-variant tolerances: DC 5e-12 m, 3e-10, 5e-7, 1e-11, 5e-12 N m; speed unchanged | 08b29ed8 |

Atomicity: fixes 2, 3, 4 and the test of item 5 below share the files
`robot_curiosity_step.{rs,mjs}` and went into one commit; fix 1 has its own.

## Item 3: spread of the Curiosity replay under a shifted start

Start shifted by k * 1e-13 m along Z, k = 0..15, `Solver::ChronoBb` with
2000 iterations, error against the table, largest over the 16 runs:

| variant | position m | velocity | acceleration | applied | traction N m | shaft load N m |
|---|---|---|---|---|---|---|
| speed | 4.13e-11 | 4.50e-8 | 6.30e-5 | 1.79e-9 | 1.48e-5 | 0 |
| DC | 1.51e-12 | 1.03e-10 | 1.53e-7 | 2.80e-12 | 0 | 1.62e-12 |

Each run holds the tolerances (speed 1e-10, 1.3e-7, 1.5e-4, 6e-9, 5.2e-5;
DC 5e-12, 3e-10, 5e-7, 1e-11, -, 5e-12). The speed variant errs by about
the C++ spread between 2000 and 80000 iterations (4.6e-8), so it proves
the solver path only to that level. The author's reason, "the C++ speed
motor carries an extra integrator variable", is not verified.

## Item 1: wheel mesh contacts against Bullet, repeated on the merged base

Probe: Viper collision mesh `data/robot/viper/col/viper_wheel.obj`, sweep
0.005 m, envelope 0.01, margin 0.005 (the settings of `Viper.cpp:233-237`
and `Viper.cpp:372-373`), reference frame at (0, 0, 0.2499 - d) turned
about Y by r, fixed box 4 x 4 x 0.2 m at (0, 0, -0.1).

| d, r | C++ Bullet contacts, deepest | Rust (MeshContactMode::Scalar) contacts, deepest |
|---|---|---|
| 0.002, 0 | 509, -0.0066040121 at (0.00327, -0.05413) | 266, -0.0066039972 at (0.00327, -0.05413) |
| 0.002, 0.1 | 503, -0.0064328 | 250, -0.0064328 |
| 0.006, 0 | 523, -0.0106040 | 296, -0.0106040 |
| 0.006, 0.1 | 519, -0.0104328 | 288, -0.0104327 |

The author's numbers were swapped: 266 / -0.00563 was not Bullet. On the
merged base the deepest contacts agree to 1.5e-8 m, but the sets differ.
Per triangle (each of the 2499 triangles alone against the box), C++ gives
one contact for each of 509 triangles, Rust for 299 (all among the 509):
- 210 triangles: C++ reports a contact at a positive distance of 0.0254 to
  0.0597 m, Rust none. Smallest case: triangle 299 (`f 171 158 137`),
  vertices (0.117286, 0.153077, -0.214329), (0.127412, 0.070262,
  -0.213966), (0.122067, 0.063874, -0.217482): C++ point A (0.122067,
  0.063874, 0.025418), point B (0.122067, 0.063874, -5.6e-9), distance
  0.025418002158403397; Rust no contact.
- shared triangles with different distance, up to 7.3e-3 m. Smallest
  case: triangle 88 (`f 49 43 42`), vertices (0.039919, -0.141094,
  -0.231538), (0.033369, -0.098061, -0.235376), (0.039649, -0.140816,
  -0.240846): C++ distance 0.0020539797842502594 at the lowest vertex
  (point A (0.0396489, -0.1408159, 0.0020540)); Rust distance
  0.009329198859632015 at an inner point (0.0364497, -0.1183062,
  0.0093292). The analytic gap is that of the lowest vertex,
  0.2479 - 0.240846 - 0.005 = 0.002054 m: the Rust witness is wrong.
So the collision meshes stay unattached and the plane drive is not added.
The scalar mesh-box path sits under `rust/src/geometry/convex` and
`rust/src/geometry/mesh`, which rust-fixes1 changes (gjk, epa, box_pair):
listed below for that lane and contact-bullet2.

## Item 2: small redundant assembly

A plain closed four-bar (crank driven at 1.5 rad/s, three lock revolutes,
gravity out of the plane, BarzilaiBorwein or PSOR) steps 3000 steps
before and after the fix. Planar ladders of 1 to 12 four-bar cells with
mass ratios up to 1e3 also step before and after. With ratios of 1e4 and
more (1 cell at 1e8, 3 cells at 1e5, 8 cells at 1e4) they fail before and
after: the BB iterate stays at 0.06 to 0.33 m/s of violation even after
32768 warm iterations, and `refine` fails. A C++ ChSolverBB would return
that iterate, an open loop. No four-bar reproduces the Curiosity failure,
so the brief's hypothesis is refuted for the plain four-bar; the
regression test is the Curiosity case itself
(`the_solve_to_a_tolerance_steps_the_redundant_differential`). The
correction of singular, badly scaled sets belongs in
`rust/src/solver/refine.rs` (`correction`), which rust-fixes1 changes.

## Faults that no test caught (mutation runs)

Native release runs of `robot_viper_step` and `robot_curiosity_step`, one
line changed each time and restored:

| Mutation | Line | Result |
|---|---|---|
| drop the quadratic term of `qddot` | `rover_step.rs` `linear.w + quadratic.w` | caught |
| sign of the held angle input | `rover_step.rs` `set_steering(-held / MAX_MOTOR_ANGLE)` | caught |
| sign of the DC shaft torque | `rover_step.rs` `shaft.torque = load` | caught |
| never hold the angle (late quirk off) | `rover_step.rs` `if late && ...` | caught |
| ignore the contacts of the previous step | `rover_step.rs` `!self.contacted` | survived: no test has contacts (listed under Not ported) |
| drop the velocity term of the stale part acceleration | `rover_step.rs` `(qdt * p * qdt.conjugate())` | caught |
| sign of the motor rate | `motor.rs` `spin(a) - spin(b)` | caught |
| turn counting past +pi | `motor.rs` `turns + new_rot + TAU` | survived the replays (no rover angle passes pi); the unit test `remainder_rounds_to_even_and_turns_are_counted` covers it |
| back-left wheel to the wrong bogie slot | `curiosity.rs` `Wheel::LeftBack => 2` | caught (new test) |
| accept no stalled continued solve | `joints.rs` `<= REDUNDANT_TOLERANCE` | caught (new test) |

The author reports caught mutations of the shaft axis, spring stiffness,
rocker motor frame and chassis mass; I did not repeat them. No Wasm
mutation run.

## C++ defects (checked in the C++ text)

- `ChSystem.cpp:1660-1672`: an NSC system without contacts is not updated
  before the solve, so `ChLinkMotorRotationAngle` with a changed
  `ChFunctionConst` corrects toward the old angle; contradicts
  `ChLinkMotorRotationAngle.h:22-24`. Input: Curiosity DC, `SetSteering(0.25)`
  at step 50 of `robot-curiosity-step.sh`: motor rate 0 after step 50, 1.2094
  after step 51 (table rows `2,0,50` and `2,0,51`).
- `ChTimestepperImplicit.cpp:594-595`: `StateScatter` composes the
  `ChBodyAuxRef` reference frame before `StateScatterAcceleration`, so
  `ViperPart::GetLinAcc` (`Viper.h:105`) and `GetAngAcc` (`Viper.h:109`)
  report the acceleration of the previous step (table columns 18-23 vs
  24-29). The lane already covers it under `set_compiled_quirks`.
- `Curiosity.cpp:663-667`: `SetSteering(angle, C_LB or C_RB)` writes
  `steer_angles[4]` or `[5]` of a four-element array (undefined behaviour).
  The port steers the bogie motors (slots 2 and 3); new test
  `the_back_wheels_steer_the_bogie_motors_and_the_middle_wheels_are_refused`
  (and its Wasm part in `robot_curiosity_step.mjs`): 0.25 and -0.125 rad on
  the bogie motors after 300 steps, rocker motors at 0, middle wheels refused
  with the driver unchanged.

## Defects for other lanes

- owner of `mesh_step_rigid_stack_resistance` (`rust/src/wasm`): Wasm trap for a first argument of 0 (see the last section).

- rust-fixes1 / contact-bullet2: mesh-box contacts (item 1, triangles 88 and
  299 above). Right result: the C++ distances given there.
- rust-fixes1: `rust/src/solver/refine.rs` `correction` fails on singular,
  badly scaled joint sets (ladder of 3 cells, mass ratio 1e5, 51 rows,
  `free_step` returns None); a rank-revealing factorization would solve the
  consistent system.
- rust-fixes1: `rust/src/drive.rs` (`Drive::append`, the `fresh` flag set in
  `rust/src/joints.rs:750`, `contacts.is_some_and(!hits.is_empty())`): ChSystem
  also updates when the previous step had contacts (`ncontacts_old != 0`,
  `ChSystem.cpp:1661`). Input: a setpoint motor whose body leaves contact at
  step k: step k+1 must use the fresh residual; Rust uses the stale one. The
  rover keeps its own copy of this rule in `rover_step.rs` because
  `Drive::angular_constant` has no stale mode; one implementation should stay
  in `drive.rs`.
- rust-fixes1: `rust/src/robot/robosimian.rs:705-725` applies the stale
  residual of `ChSystem.cpp:1660-1672` unconditionally, not under
  `compiled_quirks` (robosimian.rs is in this lane's area but needs the
  drive change above to switch cleanly; not changed here).

## Not ported

- Wheel collision meshes and the plane drive of Viper and Curiosity (item 1).
- `RoverNode::advance` (`rust/src/vehicle_cosim/rover.rs:250`): rust-cosim4
  does not change the file, but the step needs the terrain forces on the
  wheel bodies (`ChLoadBodyForce`, `ChLoadBodyTorque`) and `RoverSystem` has
  no external-load entry; not done.
- RoboSimian on a plane and beyond 3 rad (needs an unbounded angle drive in
  `rust/src/drive.rs`, which rust-fixes1 changes), RoboSimianURDF,
  `IndustrialRobot.h:152`, `IndustrialRobot6dof.h:90`, audits of the other
  robot headers.
- A test with contacts for the `contacted` branch of `rover_step.rs`.

## Claims of the author that were wrong

- "Bullet gives 266 contacts, deepest -0.00563; Rust 654, deepest -0.00660":
  on the merged base Bullet gives 509 (deepest -0.006604) and Rust 266
  (deepest -0.006604).
- "The late steering angle is not configurable": it is a compiled quirk that
  contradicts the motor header; now configurable, documented default.
- "the tolerances are 1.2 to 2.3 times those spreads": true for the speed
  variant only; the DC variant was 66 to 2500 times its error.
- The README said the solve to a tolerance fails on Curiosity; it no longer
  does (fix 1). The README and PARITY sentences were updated.

## What I did not read or run

- Not read line by line: `rust/src/robot/robosimian.rs` diff (the MotorGauge
  move only sampled), the audit rows of `Viper.h.tsv` and `Curiosity.h.tsv`
  (sampled), the tables (sampled through the regeneration only).
- Run and passing: `cargo test --locked --no-fail-fast` (whole suite, debug,
  814 test binaries, after the last fix), clippy native and Wasm with
  `-D warnings`, rustdoc with `-D warnings`, rustfmt, `check-parity.mjs`, the
  Wasm replays `robot_viper_step.mjs`, `robot_curiosity_step.mjs`,
  `robot_viper.mjs`, `robot_curiosity.mjs`.
- `sh rust/package.sh --runtime` passed ("Standalone Wasm runtime passed",
  "WebAssembly simulation checks passed"). `sh rust/check-wasm.sh
  dist-runtime` failed in its boundary fuzz: `wasm.mesh_step_rigid_stack_resistance(0, 1, 1, 1, 1, 1, 1, 1, 1, 1)`
  traps with `unreachable` (a panic), repro `node rust/tests/boundary_fuzz.mjs
  dist-runtime/chrono_rs.wasm --repro 1:0:sweep`. Not a lane export. The
  joints change of this lane touches only the solve without contacts. I did
  not build the base Wasm to check whether the trap was there before; the
  owner of the mesh stack exports should take it (right result: `false` or 0,
  no trap, for a zero first argument).
- Not run: the lines of the step "Prepare standalone package" of
  `.github/workflows/rust.yml`, `boundary_fuzz.mjs` (the new export
  `rover_compiled_quirks` takes one bool and touches only a flag),
  `check-portable.sh`, `node rust/web/test.mjs`, Wasm mutation runs, a
  memory measurement of the new exports (no new export allocates more than
  20 values).
- `rust/audit-rows.mjs` is not on the branch after the merge; the audit-row
  check of rust-audit-core was not run (that branch is not on origin).
