# Report of lane core-system2

Branch `rust-core-system2`, based on `port-chain` (no newer port-chain commit at the last gate). Last pushed commit of the lane: 1213e7ec (`Mark the solver hooks of the physics item and contact headers n/a`).

## Classes and members ported

| C++ | Rust / JavaScript | Fixture | Samples | Largest error native | Largest error Wasm |
| --- | --- | --- | --- | --- | --- |
| ChSystem::SetTimestepperType with EULER_IMPLICIT, EULER_IMPLICIT_PROJECTED, TRAPEZOIDAL, TRAPEZOIDAL_LINEARIZED, NEWMARK, HHT; ChTimestepperImplicit settings (SetMaxIters, SetRelTolerance, SetAbsTolerances, SetJacobianUpdateMethod, SetStepControl, SetMinStepSize, SetMaxItersSuccess, SetRequiredSuccessfulSteps, SetStepIncreaseFactor, SetStepDecreaseFactor, SetVerbose), HHT SetAlpha, Newmark SetGammaBeta, GetNumStepIterations to GetNumTerminated | `physics::ImplicitStepper`, `System::set_implicit_stepper`, `implicit_stepper`, `set_implicit_verbose`, `implicit_log`; `implicitStepper`, `setImplicitStepper` | core-system-implicit | 423 rows × 4/30 | 5.6e-13 (rod accelerations 4.9e-10 under their declared 1e-9: sparse LU against Eigen sparse QR) | 4.9e-13 (rod accelerations 4.3e-10) |
| ChSystem::GetMassMatrix, GetStiffnessMatrix, GetDampingMatrix, GetConstraintJacobianMatrix, WriteSystemMatrices | `System::mass_matrix`, `stiffness_matrix`, `damping_matrix`, `constraint_jacobian_matrix`, `system_matrix`, `write_system_matrices`, `SystemMatrix::stream_out`; `systemMatrix`, `writeSystemMatrices` | core-system-matrices | 110 rows × 5 | 1.1e-16 | 1.1e-16 |
| ChSystem::SetName, GetName, SetChTime, SetGravityX/Y/Z, GetGravitationalAcceleration (JavaScript), SetNumThreads, GetNumThreadsChrono/Collision/Eigen, GetNumShafts, GetNumShaftsSleeping, GetNumShaftsFixed, GetNumShaftsTotal | `System::set_name`, `name`, `set_time`, `set_gravity_x/y/z`, `set_num_threads`, `num_threads_*`, `shaft_counts`, `CompiledQuirks::raw_thread_counts`, `shaft_sleep_counts_bodies`; `setSystemName`, `systemName`, `setChTime`, `gravity`, `setGravityX/Y/Z`, `setNumThreads`, `numThreads`, `shaftCounts` | core-system-settings | 16 rows × 4 | within the declared 1e-15 (peak not printed) | within 1e-15 (peak not printed) |
| ChSystem::RemoveAllLinks, RemoveAllBodies (and ChAssembly); JavaScript of ChSystem::Clear | `System::remove_all_links`, `remove_all_bodies`; `removeAllLinks`, `removeAllBodies`, `clear` | core-remove-all | 30 rows × 16 | 2.2e-14 | 2.2e-14 |
| UpdateFlags (ChUpdateFlags.h): constants, `| & ^ ~`, `|= &= ^=`, has_flag | `physics::UpdateFlags`; `updateFlags` | core-update-flags | 864 rows × 4 | exact (integers) | exact |
| ChSystem::GetContactMethod | `System::contact_method`; `contactMethod` | core-contact-material (existing table, new tests) | 102 rows | asserted equal codes | asserted equal codes |
| ChBody::IsSleepingAllowed, GetSleepTime, GetSleepMinLinVel, GetSleepMinAngVel (Wasm and JavaScript); ChSystem::GetSolver (JavaScript) | `body_sleep_limits`; `sleepLimits`, `jointSolver` | core-inactive-body (existing table, new tests), core_system_settings.mjs | 4490 rows | 4.1e-14 (scenes 5 to 7) | 4.1e-14 |

The reference build was a Release shared Chrono_core of this tree; core-system-timestepper.csv regenerated from it with difference 0.

## C++ defects

1. `ChSolverPSOR` never reads the mass factor of `ChSystemDescriptor::SetMassFactor` (src/chrono/solver/ChSystemDescriptor.h:117; ChSolverPSOR inverts the bare masses of the variables). Input: a free spinning body in a ChSystemNSC with the default PSOR solver, `SetTimestepperType(HHT)`, step 0.01 s: each Newton iteration removes only `-alpha/(1+alpha)` (a fourth) of the residual, the step halves down to the minimum and throws. Right result: the correction solved with `c_a M`, converging in one iteration. Rust default solves with `c_a M`; `CompiledQuirks::psor_mass_factor` replays the compiled result (three HHT failures in core-system-implicit).
2. `ChSystem::SetNumThreads` (src/chrono/physics/ChSystem.cpp:422-423) gives a collision or Eigen count of 0 or less the Chrono count before its clamp, and the getters (ChSystem.h:356-358) return it as unsigned. Input: `SetNumThreads(-2, 3, 0)`: `GetNumThreadsEigen()` returns 4294967294; `SetNumThreads(0, 0, 0)` gives collision and Eigen 0. Right result: 1, the clamped Chrono count. Rust default clamps; `CompiledQuirks::raw_thread_counts` replays the compiled values.
3. `ChSystem::GetNumShaftsSleeping` (src/chrono/physics/ChSystem.h:496) returns `assembly.GetNumBodiesSleeping()`. Input: a ChSystemNSC with sleeping allowed, one body put to sleep and no shaft: it returns 1. Right result: 0 (ChAssembly::GetNumShaftsSleeping, ChAssembly.h:179). Rust default returns the shaft count; `CompiledQuirks::shaft_sleep_counts_bodies` replays the compiled value.

## Fixes outside the new code

- rust/src/timestepper/stepper.rs (solver-rest, stopped): the Newmark prediction and state applied `x + v dt + a dt²(…)` as one quaternion increment; ChTimestepperNewmark applies the increments in turn. EULER_IMPLICIT and TRAPEZOIDAL scatter the acceleration before the state, as the C++ does. Test rust/tests/timestepper_increments.rs (both tests fail without the fix).
- rust/src/physics/mesh_step.rs:288 and rust/src/physics/smc.rs:426: `x.hypot(y)` replaced by `math::hypot`.
- rust/tests/boundary_fuzz.mjs: the first fuzz run of the last gate failed with one defect, `createSystem#0.removeBody(4, …)` reported as poisoning the bodies, because the finite check read the NaN state of the removed body (its slot reports `body_present` false). The check now skips absent bodies; the later runs report 0 defects.
- rust/web/chrono.mjs `reset`: kept the set of removed body handles, so after `removeBody(1)` and `reset()` the new body 1 was refused. Test in rust/tests/core_remove_all.mjs.

## Reused, removed, new

- Reused: `timestepper::Timestepper` and its controls for the rigid world (one Newton implementation); the saddle factorization of `System::state_solve_correction_with_reactions`, split into `factor_correction` and `solve_correction`, which the implicit stepper reuses with factor reuse between set-ups; `load_constraint_jacobians` for the Jacobian matrix; `remove_body`, `remove_joint`, `remove_spring`, `remove_torsion` and `uses_body` for the remove-all calls; `object::MAX_NAME` for the system name; `removedBodies` in JavaScript.
- New: rust/src/physics/implicit.rs, matrices.rs, settings.rs, update_flags.rs; generators src/tests/rust/core-system-implicit.sh, core-system-matrices.sh, core-system-settings.sh, core-remove-all.sh, core-update-flags.sh.
- Marked `n/a`: 41 destructor and copy rows, and the solver hooks of ChBody, ChPhysicsItem, ChContactable and the contact containers whose work named Rust items do.

## What remains and why

- Item 3 (shafts and FEA meshes inside the rigid world): the shaft train and the couplings are Wasm globals of core-motors2 (rust/src/shaft.rs, rust/src/drive); joining them into `System` edits that lane's files.
- Items 7 and F (collision system type, material composition strategy, one contact material record): the rigid world combines per-body `Material` overrides with fixed laws (rust/src/physics/material.rs) while `contact_material::CompositionLaws` carries the C++ strategy; a system strategy means replacing `Material` by the ChContactMaterial records through contact.rs, smc.rs and the checkpoint format. Not started.
- Item 6 (markers and ChForce on bodies): the marker and force motion code lives in rust/src/chrono_archive (core-motors2); one implementation means moving it, which edits that lane's files.
- Item 9 (ChLinkLockLock motion functions): rust/src/joints belongs to core-motors2.
- Item G (negative core of thin Bullet boxes and cylinders): the Bullet narrowphase is collision code of a stopped lane; a quirk needs the core shape in each pair test. Not started.
- Items B and E: not started.
- ChSystem::SupportsCheckpoint: the Rust checkpoint refuses a system with sleeping allowed even when every body is fixed, where ChBody::SupportsCheckpoint (ChBody.cpp:978) accepts it; the getter needs the sleeping flag in the checkpoint format first.
- ChSystemSMC::SetContactStiff: needs contact stiffness in the implicit Jacobian; the implicit types refuse contacts.

## Open rows

Lane headers (ChSystem, ChAssembly, ChBody, ChSystemNSC, ChSystemSMC, ChPhysicsItem, ChObject, ChContactable, ChMarker, ChForce, ChBodyEasy, ChBodyAuxRef, ChUpdateFlags, ChContact*, ChContactContainer*, ChContactMaterial*, without the FEA ChContactSurface* headers and the multicore containers): 638 before, 492 after.

## Gates at the last commit

All at 1213e7ec, after merging the newest origin/port-chain (no new commit):

- `cargo clippy --locked --all-targets -- -D warnings`, `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings`, `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps`, `rustfmt`, `node rust/check-parity.mjs`: pass.
- `cargo test --locked --no-fail-fast`: 993 test targets, 4 fail. `vehicle_cosim_wheeled` (the_node_runs_as_the_compiled_node_through_its_messages) is known. `driveline_locks`, `rounded_solids` and `terrain_fea` fail with the same message in a clean checkout of origin/port-chain (see the defects for other lanes). `wheeled_sync` passed in this run.
- `bash rust/check-portable.sh`: pass.
- Every command of the "Prepare standalone package" step of .github/workflows/rust.yml, in a clean worktree of 1213e7ec: pass (exit 0). Its last command, `cmp ../target/wasm.bin ../target/replay.bin`, needs `target/wasm.bin` from the earlier step "Verify native and WebAssembly checkpoint exchange" of the same job, which was run first (`sh rust/package.sh --runtime`, `checkpoint save`, `checkpoint.mjs`, `checkpoint verify`).
- `node rust/web/test.mjs WASM`: pass. `node rust/tests/boundary_fuzz.mjs WASM`: 0 defects (after the harness fix above; the first run reported 1).
- The Wasm replays of every fixture of this lane pass (core_system_implicit, core_system_timestepper, core_system_matrices, core_system_settings, core_remove_all, core_remove, core_update_flags, core_contact_material, core_inactive_body, core_gravity_update).

## Defects for other lanes

- rust/src/tdpf.rs:328 and :333 (hydro-rest): `x.hypot(y)`; the review checklist asks for `crate::math::hypot`.
- rust/tests/rounded_solids.rs:98 (archives_retain_authored_sweep_and_reject_invalid_dimensions) fails at the head of port-chain: `RoundedBox::from_archive` of rust/tests/rounded-box.json with the length x set to 0 returns Some; the test expects None, the refusal of a box without volume (rust/src/geometry/rounded.rs:181).
- rust/tests/terrain_fea.rs:67 (fea_terrain_matches_the_compiled_class) fails at the head of port-chain: "step: 0.1996032962075583 vs 0.19955958947615884".
- rust/tests/driveline_locks.rs locks_and_torques_match_cpp fails at the head of port-chain as on this branch: "variant 3, step 125: 0.6757436017360973 0.6757449905130596" (torque 1.4e-6 off at rust/tests/driveline_locks.rs:169). Not caused by this lane: the shaft code does not use rust/src/timestepper, and the same failure reproduces in a clean checkout of origin/port-chain.
- Known failing tests named in LEAD.md, not of this lane: `wheeled_sync` (replay_matches_the_compiled_vehicle; motors-fix) and `vehicle_cosim_wheeled` (case 1 before braking; review-models-cars1).
