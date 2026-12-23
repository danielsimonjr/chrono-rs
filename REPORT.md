# Report: multicore-rest

Branch `rust-multicore-rest`, last pushed commit `e46c67ea`. The lane is not complete: 27 audit rows stay open.

## Audit rows of src/chrono_multicore

| | Open | Entries |
| --- | ---: | ---: |
| Before | 81 | 279 |
| After | 27 | 797 |

The 81 rows of the start are closed. The older audits left out many declarations, and five headers had no audit. Those 518 new rows are why entries grew; 27 of them are open. The area stays `Partial P2` in PARITY.md.

Open rows, by what they need:

| Rows | What is missing |
| ---: | --- |
| 9 | `GetTimer*` of ChSystemMulticore.h. A step reads no clock |
| 2 | `PrintStepStats`, which prints those times |
| 4 | `SetNumThreads`, `RecomputeThreads`, `EnableThreadTuning`, `current_threads`. A step runs on one thread |
| 1 | `AddOtherPhysicsItem`: only shaft items are ported; load containers and rotational springs are not |
| 2 | `SetContactContainer`: no container of the caller |
| 6 | `LoggingLevel` and its five values |
| 3 | `Solve(ChSystemDescriptor&)`, `ChIterativeSolverMulticoreNSC::PreSolve`, `ComputeSRhs`: no work in C++ |

## Ported

| Classes | Fixture | Rows | Largest error, native | Wasm |
| --- | --- | ---: | ---: | ---: |
| Shaft, motor and shaft-link columns of both systems | multicore-shafts | 202 | 0 | 5.7e-14 |
| Ch3DOFContainer, ChParticleContainer, ChFluidContainer: remaining fields and setters | multicore-container | 44 | 0 | 0 |
| settings_container, measures_container, mass matrix, SolveSystem, AssembleSystem, applied forces, constraint violation, entity counts | multicore-measures | 207 | 8.5e-16 | 8.5e-16 |
| Composition strategy, add-contact callback, AddContact | multicore-callbacks | 126 | 0 | 0 |
| ChConstraintUtils.h | multicore-constraint-utils | 13 | 0 | 0 |
| ChDataManager text export, ChTimerMulticore | multicore-export | 147 | equal bytes | equal bytes |

The contact force network (ChMulticoreVisualizationVSG.h) has analytic tests and no C++ fixture.

## Limits and memory

- The particle and fluid replays now compare contact and iteration counts.
- The broadphase limit was split: 2^26 pair tests and 2^20 pairs. 16384 spheres on the default grid run in 41.6 MiB.
- Repeated steps with a container reached 118 to 150 MiB before. `MAX_ROW_ENTRIES` now bounds all rows of a step. Four mixes near the limits, 100 steps each, end at 81.9 to 85.4 MiB; the bound is 96.

## Defects fixed in this lane

- `bilateral_impulses` included the particle rows.
- Container forces were wrong after a change of container kind.
- Repeated steps passed the memory bound (above).
- Added contacts that push a step past the contact limit refused every later step. `clear_added_contacts` removes them.

## Defects of the C++ sources

Run and seen, unless marked "read only":

| Place | Input | Result |
| --- | --- | --- |
| ChIterativeSolverMulticore.cpp:110 | 1:1 gear, free shaft J 0.5 with load 1.5, fixed shaft J 0.5, step 0.01 | The fixed shaft keeps its inverse inertia: partner speed 0.015, documented 0 |
| ChSystemMulticoreNSC.cpp:157 | `AssembleSystem`, two spheres of radius 0.1 at distance 0.19 | Does not return; `num_rigid_contacts` 16777216 after 2 s |
| ChDataManager.cpp:85 | `ExportCurrentSystem`, any system | `std::bad_alloc`: the size is `num_constraints, -2` |
| ChContactContainerMulticoreNSC.cpp:149, SMC.cpp:143 | Add-contact callback | The body position is added to points that are already in the world frame |
| `AddContact(cinfo)` without materials, NSC | One contact from a custom collision callback | Segmentation fault: 1 contact, 0 stored friction values |
| `AddContact` with materials, SMC with MultiStep | The same | Segmentation fault: 1 contact, 0 stored shape pairs |
| ChIterativeSolverMulticoreNSC.cpp:375 | `ChangeSolverType` with a type that names no solver | Uses the deleted solver (read only) |
| ChIterativeSolverMulticoreNSC.cpp:327-330 | NORMAL stage below a SLIDING layout with a container | Heap corruption (known before this lane) |
| ChSystemMulticore.cpp:174 | Motor rows | Computed again in the scatter (known before this lane) |
| Containers: `yield_stress`, `start_row`; collision measures: `inv_bin_size` | Construction | No initial value (read only) |

Where Rust offers a documented default, `compiled_quirks` gives the C++ result.

## Mutation runs

Every survivor was killed by a new test, except three that change no result:

- rigid_particle, AABB test removed: the narrow phase rejects the same pairs.
- rigid_particle, `entries.reverse()` before the sort: the sort fixes the order.
- smc.rs, `touch: false` on a new slot: the slot is marked again before it is read.

The unmutated control of each run survived, as it must.

Fixtures smc-step, bilateral, assembly, inertia, resistance and bin were generated again and are byte-identical. Not generated again: balls, contact, matrix, mixed, rectangular, svd (`?` in regen-map.tsv).

## For the lead to decide

- Phase timers: one Wasm call has no clock inside it. Accept the open rows, or import a clock.
- These `n/a` rows rest on judgement: 7 `SolverType` values that name no solver, 18 work values of the C++ solver object, and `NschurB`.
- Two commits are larger than one change: `7741af45` and `ab4388a0`.

## Defects for other lanes

None found.

## Reused, new, removed

- Reused: the shaft classes of rust/src/physics, `math::hypot`, the collision system.
- New: multicore_contact/{shafts,contacts,constraint_utils,export,timers,force_network}.rs, wasm/{multicore_hooks,multicore_tools}.rs, six fixtures with generators, rust/tests/rigid_particle.rs.
- Removed: the duplicate tuple storage of the constraint rows.
- regen-map.tsv: the lines of assembly, inertia, resistance and bin now give `cpp.csv` as the generator output in place of `?`.

## Gates

All passed on `e46c67ea`: rustfmt, clippy native and Wasm with `-D warnings`, rustdoc, the library tests, the integration tests of the multicore and collision files, the release Wasm build with their Node replays, `rust/web/test.mjs`, `boundary_fuzz.mjs`, `check-portable.sh` and `check-parity.mjs`.

Not run: the integration tests of modules that this lane did not change.

Commit `4ff651c4` was pushed before its Wasm and Node gates ended; they passed afterwards.
