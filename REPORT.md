READY: 7281ee9e2

# Report: physics-links2

Branch `rust-physics-links2`, last pushed commit `7281ee9e2`, with `origin/main` `6e79da44f` merged in it.

## Audit rows

The link, joint, motor, shaft and hydraulic headers of `src/chrono/physics` had 292 open rows at the start. They have 0 now. The area "physics, shafts and hydraulics" of PARITY.md reads Complete P1. All areas together: 2908 open, 4385 not applicable, 23572 closed (89.0 % of the applicable).

| Header | Open before | Open after |
| --- | ---: | ---: |
| ChHydraulicCircuit.h | 6 | 0 |
| ChJoint.h | 13 | 0 |
| ChLinkBase.h | 3 | 0 |
| ChLinkDistance.h | 1 | 0 |
| ChLinkLockBrake.h | 10 | 0 |
| ChLinkLockClearance.h | 15 | 0 |
| ChLinkLockGear.h | 14 | 0 |
| ChLinkLockPulley.h | 15 | 0 |
| ChLinkMate.h | 8 | 0 |
| ChLinkMotionImposed.h | 11 | 0 |
| ChLinkMotor.h | 1 | 0 |
| ChLinkMotorLinear.h | 6 | 0 |
| ChLinkMotorLinearForce.h | 5 | 0 |
| ChLinkMotorLinearPosition.h | 5 | 0 |
| ChLinkMotorLinearSpeed.h | 5 | 0 |
| ChLinkMotorRotation.h | 6 | 0 |
| ChLinkMotorRotationAngle.h | 3 | 0 |
| ChLinkMotorRotationSpeed.h | 7 | 0 |
| ChLinkMotorRotationTorque.h | 2 | 0 |
| ChLinkRSDA.h | 15 | 0 |
| ChLinkRevolute.h | 18 | 0 |
| ChLinkRevoluteSpherical.h | 18 | 0 |
| ChLinkRevoluteTranslational.h | 25 | 0 |
| ChLinkTSDA.h | 53 | 0 |
| ChLinkUniversal.h | 10 | 0 |
| ChShaftsFreewheel.h | 3 | 0 |
| ChShaftsGearbox.h | 2 | 0 |
| ChShaftsGearboxAngled.h | 2 | 0 |
| ChShaftsLoads.h | 1 | 0 |
| ChShaftsMotorLoad.h | 1 | 0 |
| ChShaftsMotorPosition.h | 2 | 0 |
| ChShaftsMotorSpeed.h | 3 | 0 |
| ChShaftsPlanetary.h | 2 | 0 |
| ChShaftsTorqueConverter.h | 1 | 0 |

## Ported

Errors are relative above one, except those of ChLinkTSDA, which are absolute.

| Classes | Fixture | Rows | Largest error, native | Wasm |
| --- | --- | ---: | ---: | ---: |
| ChLinkTSDA | link-tsda | 43 | 4.3e-14; Jacobians 4.3e-6 | 4.26e-14; Jacobians 4.26e-6 |
| ChLinkRSDA | link-rsda | 204 | 5.6e-14; Jacobians 2.3e-5 | 3.26e-14; Jacobians 1.99e-5 |
| ChLinkLockPulley, Clearance, Gear, Brake | link-lock-law | 273 | 9.6e-13 | 9.33e-13 |
| ChLinkRevolute, RevoluteSpherical, RevoluteTranslational, Universal | link-direct | 109 | 4.3e-14 | 4.26e-14 |
| ChLinkMate family, ChLinkMotionImposed | link-mate | 108 | 6.4e-14 | 4.98e-13 |
| ChJoint | link-joint | 84 | 7.1e-14 | 7.02e-14 |
| Six ChLinkMotor classes | link-motor | 160 | 7.2e-14 | 7.11e-14 |
| ChShaftsLoad, freewheel in a linear solver, coupling counts | shaft-couplings | 122 | 0 | 0 |
| ChLinkLockRevolute in `System`: multipliers and reactions after a step | joint-lock-multipliers | 300 | 5.53e-10 | 5.53e-10 |
| ChHydraulicCylinder areas, lengths, volumes | hydraulic-cylinder | 9 | 0 | 0 |

The Jacobians of the two spring links are differences over 1e-8, which multiplies the rounding of the forces by 1e8. Peak Wasm memory is 2.4 MiB for the replays that measure it, 2.9 MiB for link-tsda. The shaft and cylinder replays do not measure memory, because no input has a length of its own.

38 mutants of the mate, wrapper, motor, freewheel and shaft load code: the tests kill all except one, a condition with no effect, which I removed.

## Defects in the C++ sources

Paths are in `src/chrono/physics`. The documented behaviour is the default of the port; the compiled behaviour is behind a flag of the object, where the two differ in the result.

Wrong results:

- `ChLinkMate.cpp:337, 356-367`, `LoadKRMMatrices`: the rows of body 2 use `R_B2_W` where its transpose is needed. Input: body 2 turned from the identity. The torque motor and the linear motors inherit it.
- `ChLinkMate.cpp:413`, `IntStateScatterReactions`, inherited by ChLinkMotionImposed: the arm comes from `m_frame2` and not from the moving frame. Input: imposed lift 2 m, force 3 N along X. The result has a torque of 6 N·m about Y that does not exist.
- `ChLinkRevoluteSpherical.cpp:225`: the Jacobian of body 1 in the plane row has a wrong term when the constraint is violated.
- `ChLinkRevoluteTranslational.cpp:361, 504`: the reactions are always zero (TODO).
- `ChLinkRSDA.cpp:173`, `AdjustAngle`: input `SetNumInitRevolutions(n)` with n ≥ 3 at angle 0, then updates to -0.1 and -0.2 rad. The link loses n - 2 turns. `CalcTorque` also gets the angle without the full turns.
- `ChLinkRSDA.cpp:161, 270`: `asin(s)` without a clamp gives NaN at a quarter turn when rounding makes s exceed 1.
- `ChLinkRSDA.cpp:29, 41`: the constructor leaves `m_angle` and `m_last_angle` unset; the copy does not copy `m_last_angle`.
- `ChLinkTSDA.cpp:90`: `GetMassDiagonal().Constant(n, 1)` has no effect. A second `RegisterODE` leaks the variables.
- `ChLinkTSDA.cpp:411, 464`: `IntLoadLumpedMass_Md` ignores the factor `c`; `VariablesFbLoadForces` ignores its factor and assigns where the interface adds.
- `ChLinkTSDA.cpp:210` and the stiff ChLinkRSDA: after an update of a stiff link, the getters hold the last state that the differences perturbed by 1e-8. `ChLinkTSDA.cpp:449`, `ChLinkRSDA.cpp:346`: after `IsStiff(false)` the old Jacobians are still loaded.
- `ChLinkLock.cpp:2098`: `ChLinkLockLock::UpdateTime` resets the belt length that the pulley set, unless a limit is active.
- `ChLinkLockPulley.cpp:148`, `ChLinkLockGear.cpp:323`: the phase error wraps only above π, not below -π.
- `ChLinkLockClearance.cpp:118`: friction exists only when row X is active, which the constructor turns off; with X active its sign is along the sliding. `:146` writes the restitution into the spring coefficient of the limit. `:151` divides 0 by 0 for a centered pin.
- `ChLinkLockBrake.cpp:81, 101`: `must_stick` is set and never used. At rest the brake pushes along +X (`:87-105`).
- `ChLinkMotorRotationSpeed.cpp:190`, `ChLinkMotorRotationAngle.cpp:173`: no `IsActive` check. With a disabled motor `GetNumConstraints() - 1` underflows.
- `ChLinkMotorRotationSpeed.cpp:317`, `ChLinkMotorLinearSpeed.cpp:188`: the archive omits `aux_dt`, so a restored motor loses its integrated position.
- `ChLinkMotorLinearSpeed.cpp:109`: the scatter of the acceleration does not refresh the second derivative of the motor position.
- `ChLinkMotorRotation.h:53`: documented range [-π, π]; `fmod` gives (-2π, 2π).
- `ChLinkMotionImposed`: `SetFlipped` and then `Initialize` with frames loses the flip while `IsFlipped` stays true.
- `ChShaftsFreewheel.cpp:122`, `GetLastTooth`: `floor` without a tolerance. Input: pitch 0.1, phase 0.1, record 0.3. The result is tooth 0.2.
- `ChShaftsLoads.cpp:57`: the torque acts on shaft 1; `ChShaftsLoads.h:36, 44` documents shaft 2. A stiff load reports the torque of the last perturbed state.
- `ChLinkRevoluteSpherical.cpp:283`, `ChLinkRevoluteTranslational.cpp:377`: `IntLoadResidual_CqL` has no `IsActive` check.

Documentation only: `ChJoint.h:96` says that the force is in the frame of body 2; it is in the axes of link frame 2.

## Items from the lead notes

**Multipliers of ChLinkLockRevolute** (`53b6f9712`). `System::link_reaction`, `linkMultipliers` and `linkReactions` return them after a step: rows X, Y, Z, E1, E2. The error in the table is the rounding of the solved impulses divided by the step of 1 ms. I did not replay the scene "springs" of the branch rust-assets-io2, which is not in main; its test that asserts the gap must fail when both branches are in main, and then needs the new value.

**Shared lock rows: tried and reverted, condition 1 fails.** `78228ef8a` routed `lock_rows` through `lock_jacobians` and `cqw_row`. The replays of the joints alone stayed as they were (weld-turning 6.39e-13 before and after). The whole suite gave 5 failures, in replays of whole vehicles that amplify the last bits:

| Test | Error | Bound |
| --- | ---: | ---: |
| `vehicle_cosim_wheeled` the_node_runs_as_the_compiled_node_through_its_messages, case 2 | 2.93e-5 | 2.2e-5 |
| `wheeled_chassis_loads` external_loads_turn_with_the_chassis, speed | 4.0e-4 | 1.83e-4 |
| `wheeled_sync` the_full_throttle_window_needs_the_powertrain_lag | 1.94e-9 | 1.3e-9 |
| `wheeled_sync` restarts_from_each_compiled_state_match_the_next_row, step 1660 | 2.680128 against 2.680052 | the bound of the row |
| `wheeled_sync` converged_restarts_match_the_rows_to_2_6_s, step 2460 | 0.008149974236 against 0.008149974988 | the bound of the row |

No bound may be raised, so `782341096` restores the old order of operations and the old record. With it the five tests pass. The rows of `lock_rows` and of `lock_jacobians` are equal except for rounding.

## What remains

- Row code that stays separate, with the reason:
  - `rust/src/joints.rs lock_rows`: see above. One implementation needs a decision about the bounds of the vehicle replays.
  - `rust/src/chrono_archive/anchor.rs:105 check_orbit`: a check of archived velocities with its own rule for the axial row (no recovery clamp). `check_rows` would also test the rotation rows and could refuse archives that load now.
  - `rust/src/chrono_archive/anchor.rs:405` to the end of `append`: rows of ChLinkMateGeneric, ChLinkRevolute and the motors, not of ChLinkLock.
  - `rust/src/joints.rs angular_rows` (its branches other than the lock joints), `rust/src/joints/slide.rs:123 append`, `rust/src/joints/marker.rs append`: rows of the world with two hinge axes and world perpendiculars, which no ChLinkLock mask has.
  - `rust/src/loads/link.rs:57`: reads the guide of a prismatic joint for a motor force; it builds no row.
- The standalone joints and motors give rows, loads and residuals to a solver of the caller. `physics::System` does not step them; it keeps its own joints.
- Markers with their own motion are not ported in the lock joints.
- The shaft train solves the freewheel as a one-sided row. The row for a linear solver is in `SystemFreewheel`, outside the train.
- `addRevolutePrismatic` of the JavaScript layer has no test.

## Reused, removed, new

- Reused: `joints::lock`, `mbd_matrix`, `motion_functions`, the shaft and hydraulic modules, the buffer and factory pattern of the Wasm layer.
- Removed: no existing item. The merge kept the `stop_force` helper of main in `tsda.rs`.
- New: `joints/wrapper.rs`, `joints/motor.rs`, the standalone mate, direct, lock-law and spring links, `shaft/system_freewheel.rs`, `shaft/custom_load.rs`, their Wasm exports and JavaScript factories, 10 fixtures with generators in `src/tests/rust`.

## Gates

Run in a separate clone at `7281ee9e2`, which is the last pushed commit. None was skipped.

| Gate | Result |
| --- | --- |
| 1 `cargo fmt --check` | exit 0 |
| 2 `cargo doc` with `-D warnings` | exit 0 |
| 3 `cargo clippy --all-targets` | exit 0 |
| 4 `cargo test --locked --no-fail-fast` | exit 0: 6992 passed, 0 failed, 1 ignored |
| 5 `cargo clippy` for wasm32 | exit 0 |
| 6 `package.sh --runtime`, `check-wasm.sh dist-runtime` | exit 0 |
| 7 "Prepare standalone package", after the checkpoint exchange step | exit 0, the final `cmp` is equal |
| 8 `check-portable.sh` | exit 0 |
