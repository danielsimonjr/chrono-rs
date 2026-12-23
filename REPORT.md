# Lane modal-rest: report

Branch `rust-modal-rest`. The lane covers the open rows of `src/chrono_modal` (`ChCmsAssembly.h`,
`ChApiModal.h`; `ChCmsDamping.h` had none) and the merge of the three reductions into one.

## Commits (pushed to `rust-modal-rest`)

| Commit | Step |
|---|---|
| 5b8018ab | 1. Share one fixed-interface reduction between `Component` and `CmsAssembly` (`rust/src/reduction.rs` removed) |
| a92b9608 | 2. Item lists of `ChCmsAssembly`, the reduced descriptor, the reduced assembly stepped with its boundary items (`CmsItems`, `CmsSystem`) |
| d963f2f6 | 3. Getters: eigenvalues, eigenvectors, damping ratios, settings, modal coordinates, reset state; n/a rows (solver handle, verbosity, timers, copy) |
| d402c866 | 4. Archive of the reduced model, `ForceToRest`, `IntLoadLumpedMass_Md` |
| 9d76c6dd | 5. Static correction with the Herting basis and with several boundary items (three more compiled reductions) |
| 546c69a2 | `DoModalReduction` with the Krylov-Schur modes through `reduceCms`; `ChApiModal.h` export macro |
| b44b08e0 | `ComputeMassCenterFrame` (`CmsItems::mass_center_frame`) |
| 6f855202 | `ArchiveOut`/`ArchiveIn` of the item lists (`CmsItems::archive_out`/`archive_in`) |
| a1bcbbd4 | Archive byte caps and post-envelope checks, Wasm memory of the largest container, snapshots instead of whole-system copies for failed steps |

Last pushed commit: a1bcbbd4.

## Classes ported, fixtures, errors

| Fixture | Rows | Covers | Largest error, native | Largest error, Wasm |
|---|---|---|---|---|
| `rust/tests/modal-cms.csv` (`src/tests/rust/modal-cms.sh`) | 40 (was 28) | `ChCmsAssembly` reductions: Craig-Bampton and Herting, each damping model, static correction (also with the Herting basis and with two boundary nodes), 30 reduced states | 8.2e-3 of the 1e-8 relative tolerance (model 5 state 2, modal R) | 8.2e-3 of 1e-8 |
| same, Krylov-Schur modes | 10 models | `DoModalReduction` with the Rust Krylov-Schur solver: frequencies only (the modes differ by sign and within the bending pairs; Chrono starts from `std::rand`) | 0.37 of 1e-8 | 0.37 of 1e-8 |
| `rust/tests/modal-cms-system.csv` (`src/tests/rust/modal-cms-system.sh`) | 75 (was 72) | item lists and counts after 12 list operations, `GetSubassemblyMatrices`, the reduction of the items, 40 `ChSystemNSC` steps with a spinning boundary body, `IntLoadLumpedMass_Md`, `ForceToRest`, F0 of `ComputeMassCenterFrame` | matrices 1e-15; steps 4.2e-2 of 1e-8 (step 17 acceleration); F0 position 1e-12, axes 1.6e-15 as a signed permutation | 4.2e-2 of 1e-8 |

Not fixture-backed (Rust round trips, analytic or property tests only): the four archives
(reduced model, item lists) are in the crate's checkpoint envelope (`rust/src/archive.rs`), not
interchangeable with Chrono's archive classes, and have no C++ fixture; the damping ratios
(the port's own definition, `R_jj / (2 sqrt(K_jj M_jj))`, checked against Rayleigh analytically);
the mass-center rotation in the default (non-quirk) mode.

Memory: largest `reduceCms` model 70.1 MiB (given modes) and 78.4 MiB (100 Krylov-Schur modes);
largest item container archived, reduced with 100 modes, stepped, its model saved and loaded:
85.3 MiB (archives of 11.9 and 14.2 MiB). One above each bound is refused.

## Open rows

By the brief's measure (rows without a Rust item): `ChCmsAssembly.h` 96 before, 0 open after
(37 rows are `missing — n/a`); `ChApiModal.h` 1 before, 0 after (n/a). By the stricter measure
(a Rust or JS cell missing and not n/a): `ChCmsAssembly.h` 106 of 142 before, 0 after. The
columns of `rust/audits/README.md` (now 142 | 37 | 39 | 39 | 1) count n/a rows as missing too.
One row stays `(not named)`: `ComputeQuadraticVelocityJacobian` is tested only through the
gyroscopic damping of the replayed tangent matrices. It is not the exact derivative of the
quadratic velocity terms: central differences differ by 2e-2 relative on model 0. It looks like
a deliberate approximation in Chrono, and the replay matches it.

### n/a rows outside the brief's list of reasons, for a ruling

- Timers `GetTimeMatrixAssembly`, `GetTimeSetup`, `GetTimeModalSolver`, `ResetTimers`:
  diagnostic wall-clock timers; `std::time::Instant` panics on wasm32-unknown-unknown.
- `SetModalSolver` / `GetModalSolver`: closed as the handle of a replaced back-end
  (`linear::SparseLu`). The crate also has `rust/src/linear/qr.rs`, so a QR choice could be
  ported as a setting; not done.
- `SetVerbose`: console output only (the brief asked for n/a).
- `SupportsCheckpoint`: a boolean query (false for a reduced assembly); the reduced assembly is
  saved by `CmsAssembly::save_reduced_model`.
- `IntStateGetIncrement`: closed as a solver hook done by `CmsSystem::step`, but that step does
  not compute an increment between two given states.
- `SyncCollisionModels`, `ResetInitialization`, `SetSystem`: hooks with no counterpart in
  `CmsItems`/`CmsSystem` (no collision models, no initialization phase).

## C++ defects (reference sources not edited)

1. `src/chrono_modal/ChCmsAssembly.cpp:2812` (`IntLoadLumpedMass_Md`, reduced branch):
   `err += Md.sum() - Md.diagonal().sum()`. `Md` is a vector, so its diagonal is its first entry
   and `err` grows by the sum of every entry of `Md` but the first, the masses of all other items
   included. Input: the reduced assembly of modal-cms-system.sh, `c = 0.7`, `Md` filled with 0.25,
   `err = 0.5` gives `err = 8.564` (row 6). Right result: `0.5 +` the sum of the off-diagonal
   entries of `modal_M` (`load_lumped_mass(.., compiled_quirks = false)`).
2. `src/chrono_modal/ChCmsAssembly.cpp:297-298` (`ComputeMassCenterFrame`): `body->GetInertia()`
   (body frame) is added to the tensor in the absolute frame without rotation. Input: one body
   rotated by q = (0.9, 0.3, -0.2, 0.25)/|q| with inertia diag(1, 2, 3): Chrono's tensor stays
   diag(1, 2, 3), so its principal axes are the absolute axes; right result: the body axes. In the
   system scene the axes move by 8e-3.
3. `src/chrono_modal/ChCmsAssembly.cpp:336-344`: Reissner shell meshes get zero mass (no
   `ComputeNodalMass`), so F0 falls back to the first boundary node (kind 2 models of
   modal-cms.sh, the message in `messages.txt`).
4. Kept from before as `compiled_quirks` (documented in `CmsQuirks`): `ChCmsDamping.cpp` reads the
   factor at index -1 for an empty factor list and one past the frequencies with a static
   correction mode; `ChCmsDampingReductionR` multiplies the full damping by all rows of `Psi`,
   multipliers included; `SetFullStateReset` does nothing in the reduced state
   (ChCmsAssembly.cpp:1457); the floating-frame iteration overshoots (residual 4.5e9 for the shell
   rotated by 0.3 rad in one step).

Defects for other lanes: none found.

## Deviations from Chrono (documented in the code)

- Eigenvalues, eigenvectors and frequencies are kept after the reduction; Chrono clears them
  (ChCmsAssembly.cpp:899-902).
- Damping ratios: Chrono never computes them (empty with `compiled_quirks`).
- Principal axes ascending, right-handed; Chrono uses the unspecified order of
  `Eigen::EigenSolver` (matched up to a signed permutation).
- Archives in the crate's checkpoint envelope; `modal_q_dtdt` is not stored, so
  `CmsSystem::set_assembly` keeps the accelerations of the replaced assembly until the next step.
- `reduceCms` output grew (modal analysis, ratios, initial state): the largest model now takes
  58 states instead of 59.
- `IsUsingStaticCorrection` is true when both settings are on; Chrono's result depends on the order
  of `SetInternalNodesUpdate` and `SetUseStaticCorrection`.

## Correction to the brief

`Component` (scalar DOFs) and `Reduction` (modal basis without K) cannot wrap a `CmsAssembly`
(6-DOF items, at least one boundary item, rigid-body inertia). The one reduction is the shared
kernel `cms::reduction::interface_modes` / `normalize_modes`, used by `CmsAssembly` and
`Component`; `rust/src/reduction.rs` is gone and `Component::from_modes` replaces it.

## Reused, removed, new

- Reused: `linear::SparseLu`, `modal_eigen::KrylovSchurSolver`, `archive::{Writer, Reader}`,
  `eigen3::symmetric_eigen`, `mbd_matrix::Matrix::quaternion`, `rotation::raw_quat_matrix`,
  `cxx_text::scientific_point`, the DATA and INPUT buffers of `wasm::geometry`.
- Removed: `rust/src/reduction.rs` (`Reduction`), duplicated static/dynamic mode loops, the
  whole-system copies in `CmsSystem::step` and the Wasm step loop.
- New: `rust/src/cms/items.rs` (`CmsItems` and item types, `mass_center_frame`),
  `rust/src/cms/items/archive.rs`, `rust/src/cms/system.rs` (`CmsSystem`),
  `rust/src/cms/reduction/archive.rs`, `rust/src/wasm/cms/items.rs`, `createCmsItems` in
  `rust/web/chrono.mjs`, generator `src/tests/rust/modal-cms-system.sh`, tests
  `rust/tests/cms_reduction.rs`, `rust/tests/modal_cms_system.{rs,mjs}`.

## What remains

- Coupling the boundary items of `CmsSystem` to links and other bodies of a larger system.
- Reading and writing Chrono's archive classes (JSON/XML/binary) for the reduced model.
- Eigen's order of the principal axes (would need Eigen's real Schur iteration).
- The QR choice for `SetModalSolver` (see above).

## Gates

Run on the last commit: `cargo clippy --locked --all-targets -- -D warnings`, the same for
wasm32-unknown-unknown, `cargo doc` with `-D warnings`, `rustfmt`, the tests of the changed modules
(`modal_cms` 11, `modal_cms_system` 11, `cms_reduction` 2, `cms::` lib 12), the release Wasm build,
`modal_cms.mjs`, `modal_cms_system.mjs`, `node rust/web/test.mjs` (passed),
`node rust/tests/boundary_fuzz.mjs` (0 defects), `bash rust/check-portable.sh`, and
`node rust/check-parity.mjs`. Not run: the full test suite (as the brief says).
