# Lane report: solver-rest

Branch `rust-solver-rest`, last pushed commit `c79ca7af67993e4f2341d47fc02e058422ff6f41`.

## Open rows

| Folder | Before | After |
| --- | ---: | ---: |
| src/chrono/solver | 429 | 0 (76 n/a) |
| src/chrono/timestepper | 43 | 0 (3 n/a) |

Counted by `rust/check-parity.mjs`. The n/a rows of my lane are destructors, copies of value types, four Eigen assembly helpers, one abstract constructor and the ADMM constructor that takes another linear solver. Each names the Rust item that does the work.

## Classes and fixtures

| Classes | Fixture | Samples | Largest error, native | Largest error, Wasm |
| --- | --- | ---: | --- | --- |
| Active-set correction on singular joint sets | solver-refine-ladder.csv | 4 ladders | see below | see below |
| ChVariablesBodyOwnMass, BodySharedMass, Node, Shaft | solver-variable-kinds.csv | 13 cases | 0 | 0 |
| ChConstraint: Ngeneric, Two/ThreeGeneric, TwoBodies, ThreeBBShaft, TwoGenericBoxed, TwoTuples, contact and rolling rows | solver-constraint-rows.csv | 1849 values | 3.75e-16 | 3.75e-16 |
| ChDirectSolverLS, ChSolverSparseLU, ChSolverSparseQR, ChDirectSolverLScomplex, ChSolver types, ChIterativeSolver checks | solver-direct-ls.csv | 2628 values, text and files | 3.8e-15 | 3.8e-15 |
| ChGeneralizedEigenSolverBase, ChKrylovSchurEig, ChModalProblem, ChModeSearch, ChRigidBodyModes | solver-eigen.csv | 119 modes, 73 lines | eigenvalues 1.2e-14, vectors 2.6e-14 | same |
| ChNonlinearSolver | solver-newton.csv | 210 values | 1.8e-15 with analytic Jacobians, 3.2e-10 with differences | same |
| ChTimestepper (13 methods), ChTimestepperExplicitProjected, ChStaticAnalysis, ChAssemblyAnalysis on a user-made system | timestepper-user.csv | 6260 values: 84 runs, 28 analyses, 17 assemblies | 1.2e-9 (multipliers of steps of 1e-4 s; states within 1e-10) | same |

Counters, step size decisions and printed text of the timesteppers agree with C++.

## refine.rs on singular joint sets

QR with column pivoting of `M^-1/2 J^T` reveals the rank, and the velocity change comes from the orthogonal factor. Largest row residual:

| Cells, mass ratio | Rows | Rust | ChSolverSparseQR | ChSolverMINRES | ChSolverSparseLU |
| --- | ---: | ---: | ---: | ---: | --- |
| 3, 1e5 | 60 | 1.0e-13 | 6.4e-11 | 2.5e-11 | refuses |
| 1, 1e8 | 20 | 1.8e-15 | 0.81 | 5.8e-11 | refuses |
| 8, 1e4 | 160 | 1.1e-13 | 8.1e-12 | 1.5e-11 | refuses |
| 3, 1 | 60 | 1.7e-15 | 5.5e-16 | 1.1e-14 | refuses |

Velocities agree with the best C++ solve within 1.2e-10. **My 3-cell ladder has 60 rows, not the 51 of the brief.** I did not find the original scene on the branches, so it is a reconstruction.

## C++ defects

`compiled_quirks` reproduces a defect where marked (q). Otherwise the port does what the documentation says.

1. ChVariablesShaft.cpp:22: `operator=` does not copy `m_inv_inertia`. Assign a block of inertia 0.4 to a default one: the inverse stays 1, not 2.5. (q)
2. ChConstraint.cpp:35: the copy constructor does not copy `active`. No constructor sets `offset` (ChConstraint.h:254).
3. ChConstraintTwoTuples.cpp:19 and :27: copy and assignment share the tuple pointers. Destroying both rows deletes them twice. Assignment also leaks the old tuples and skips the ChConstraint base, so flags and multiplier stay. (q for the base)
4. ChConstraintThreeBBShaft.cpp:64: SetVariables asserts that the third block is a body, but the class needs a shaft. A debug build aborts for two bodies and a shaft.
5. ChDirectSolverLS.cpp:144: a Solve after a failed Setup writes the undefined result into the system. Input: a zero constraint row with ChSolverSparseLU.
6. ChDirectSolverLS.cpp:194 prints `n` of the last descriptor, 0 without one; ChDirectSolverLScomplex.cpp:33 always prints `n = 0`. (q)
7. ChDirectSolverLS.h:112: EnableNullPivotDetection drops its threshold.
8. ChGeneralizedEigenSolverBase.h:435: the assembly timer never starts, so GetTimeMatrixAssembly is always 0.
9. ChNlsolver.cpp:86: when the iterations run out, NewtonRaphson returns the residual from before the last correction, and 0 for 0 iterations. (q)
10. ChTimestepperExplicit.cpp:423: ChTimestepperExplicitProjected dereferences a null solver for an integrable that is not a ChSystem. Any user-made system crashes.
11. ChTimestepperExplicit.h:254: the same class hides `L`, so GetLagrangeMultipliers returns an empty vector.
12. ChStaticAnalysis.cpp:665: `if (true)` ignores SetAdaptiveNewtonOFF. Input: 1 load step, damping 2.6 on system 0 of timestepper-user.sh. (q)
13. ChStaticAnalysis.cpp:632: an incremental analysis without a callback calls a null pointer.
14. ChStaticAnalysis.cpp:267 and :392: a rheonomic analysis without callback and automatic speeds multiplies an uninitialized acceleration by the mass.
15. ChIntegrable.cpp:187: StateGatherDerivative copies an uninitialized velocity.
16. ChStaticAnalysis.h:78 and :126 document 10 iterations; the constructors set 20.
17. ChTimestepper::ArchiveOut (type and verbosity) is never called by the C++ methods, so their records lose the verbosity.

The generators show defects 1, 3 (the skipped base), 6, 8, 9, 10, 11 and 12 at run time. The others come from reading the code; I did not run them.

## Defects for other lanes

Neither gives a wrong number that I found; both are overlaps with the new variable blocks.

- rust/src/physics/distance/descriptor.rs:44: a rigid body becomes `Variables::diagonal(6)`. C++ stores a ChVariablesBodyOwnMass, which is `Variables::body` now.
- rust/src/shaft/sweep.rs:16: `ShaftVariable` and `Variables::shaft` both stand for ChVariablesShaft. The first is a step record without the class functions.

## What remains and why

- No open row remains in the two folders. That does not prove equal behavior everywhere: the VI solvers are not replayed on the redundant loop, stack and KRM descriptors, and APGD still differs from C++ on the Pitman arm (0.9568 against 0.5718 rad/s). PARITY.md keeps both notes.
- `EigenSolver` gives the summary text of a verbose solve but not the iteration counts of each request, because `modal_eigen` does not expose them. For the same reason the set-up finds the rigid-body modes and the search finds them again.
- The QR solves singular systems up to 1024 unknowns on a dense copy: 13.5 s and 33 MiB in Wasm for 1024. The multipliers of dependent rows have the least norm, where C++ sets some of them to zero.
- In JavaScript a user-made system is data (masses, springs, dampers, loads, constraints), not callbacks: the module has no imports. Native code implements the `Integrable` trait.
- `physics::System` is unchanged; its implicit stepper stays with core-system2.

## Reused, removed, new

- **Reused:** `linear` (LU, QR, complex LU), `modal_eigen` through its public functions, `constrained_hht` enums, `descriptor`, `sparsity`, `timer`, the archive helpers.
- **Removed:** the pivoted Cholesky step of the first refine commit, and a second copy of two README sections.
- **New:** `solver/{constraint_row,direct,direct_complex,kinds,eigen,newton}.rs`, `timestepper/{integrable,network,statics,stepper}.rs`, their Wasm files, seven generators and fourteen replays.

## Gates

On the last commit: clippy native and wasm32, cargo doc, all library tests, the lane tests, rustfmt, check-parity, the Wasm replays, `web/test.mjs`, `boundary_fuzz.mjs` and `check-portable.sh` pass. The complete native suite of about 860 test files was not run.
