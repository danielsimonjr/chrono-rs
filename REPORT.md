# Lane fea-step3: report

Branch `rust-fea-step3`, ten commits on `port-chain`. The last pushed commit is
`7086b506` (Share one backward-difference Jacobian).

## Gates

Every gate ran on the last commit and passed:

- `cargo clippy --all-targets -D warnings`, native and wasm32
- `RUSTDOCFLAGS="-D warnings" cargo doc`
- rustfmt
- `cargo test --lib`: 1949 passed
- the integration tests of every changed module
- the release Wasm build and the `.mjs` replays of every changed module
- `node rust/check-parity.mjs`
- `node rust/web/test.mjs WASM`: "WebAssembly simulation checks passed"
- `node rust/tests/boundary_fuzz.mjs WASM`: 0 defects
- `bash rust/check-portable.sh`: offline native and Wasm builds passed

The fea-step2 report noted a `web/test.mjs` failure at test.mjs:3499 (the truss block). It does not occur on this branch.

## Item 0: sparse LU and the linearized step

### (a) Saddle-point fill (`a49d644b`, `ec2cc869`, `f8b5da39`)

**Change.** `linear/lu/order.rs` can now defer a zero-diagonal row until its neighbours are eliminated. A row is deferred only when every neighbour's diagonal is at least `DEFERRED_DOMINANCE` (1) times the coupling, checked on both sides. `factor_lu_ordered` then works as follows:

1. It computes the symbolic fill of the plain order and of the deferred order.
2. It tries the deferred order alone when its fill is at most 5/4 of the plain fill. Otherwise it tries the plain order, then the deferred one, each under a budget.
3. It always ends with the plain order, so a system that factored before still factors.

**Two related fixes:**

- A multiplier that underflows (for example -9.3e-320) is now dropped as a zero entry. It used to raise a spurious `NumericalBreakdown`.
- The partner-row pivot rule was removed; no test depended on it.

**Measurements.** I measured on my own matrix: a 58 × 57 × 3 grid plus 200 random-pair constraint rows, 10,118 unknowns.

| | Time | Stored entries | Growth | Residual |
|---|---|---|---|---|
| Before | 48.6 s | 14,992,824 | 1.0 | 1.8e-15 |
| After | 0.52–0.60 s | 2,025,080 | 2.4 | 1.4e-15 |
| The grid alone | | 1,590,156 | | |

**Not reproduced.** I could not rebuild the brief's matrix (120.7 s, 17.26 million entries), so the numbers above are from a matrix of the same kind, not the same matrix.

**Other systems.** A chain of thermal links keeps its plain-order fill of 46,789 entries; an earlier always-defer version blew it up to 834K. The mixed-mesh matrix gives 148,910 entries.

**Tests:**

- `constraint_rows_keep_the_fill_of_the_mesh`
- `random_constraint_systems_solve_with_small_growth` (smallest pivot above 1e-3)
- `only_rows_whose_neighbours_dominate_wait`
- `a_chain_of_links_keeps_the_plain_order`
- `deferred_variables_follow_their_neighbours`
- `underflowing_multipliers_are_zero_entries`

### (b) `max_entries` now bounds memory (`a49d644b`, `e13970e1`)

**Change.** The factors live in one pooled column store. Its first capacity is `min(2 fill + n, max)`, and it grows by doubling, clamped to `max_entries`. A column that would pass the limit is refused before it is stored. `CsrLu::stored_values` reports the count.

**Native.** The new `tests/linear_lu_memory.rs` uses a counting allocator:

- It asserts a peak below `16 max + 16 nnz + 128 n` bytes.
- A cube of 11 refused at a 2M-entry budget peaks at 38.0 MB, down from 62.0 MB.

**WebAssembly:**

- The refused 11³ cube drops from 67 to 44 MiB.
- The accepted 70 × 4 × 4 block rises from 35 to 44 MiB. I put this down to fragmentation of the single contiguous store; I did not confirm it.
- With that headroom, `field::model::MAX_FACTOR_ENTRIES` is raised from 2M to 4M.
- `tests/field_memory.mjs` now accepts the 11³ cube and refuses an overlaid cube (80 large hexahedra) in both the deformation and the thermo-deformation models. The largest case reaches 79 MiB.

### (c) Double damping of the linearized step (`2e7ad1e0`)

Fixture `fea-linearized-damping`, 240 rows × 40 columns, covers four runs.

| | Stiff runs | Plain runs |
|---|---|---|
| Native | 1.13e-7 | 7.7e-12 |
| Wasm | 1.13e-7 | 7.7e-12 |
| Tolerance | 3e-7 | 1e-11 |

- **Why the stiff tolerance is wider:** the backward differences magnify the last bit of a 40 N force by 1e8.
- **Default kept:** the compiled step stays the default, because the inline C++ comment writes the same system.
- **Opt-in:** `Mesh::set_consistent_damping(true)` (`setConsistentDamping` in JavaScript) adds `dt R v₀`. That gives the first Newton iteration of implicit Euler, which the class description promises.

**Difference between the stiff and plain springs after 60 ms:**

| Step | Compiled C++ | Rust, compiled step | Rust, consistent damping |
|---|---|---|---|
| 1 ms | 0.7968714971983155 m/s | 0.7968714874791101 m/s | 0.123 m/s |
| 0.1 ms | 0.751 m/s | within the run tolerance above | 0.0122 m/s |
| 0.01 ms | not run | not run | 0.00122 m/s |

**Setup.** My magnitudes differ from those in the brief (1.31e-2 and 1.04e-2). My setup is:

- the body and tetrahedron of fea-mixed-loads, without bushings
- spring 2 at 300 N/m, 2 N s/m and rest length 0.1 m, stiff versus plain
- 60 ms in steps of 1 ms and of 0.1 ms

## Item 1: one step for every mesh

### Hexahedra on the mixed mesh (`84277251`, `93d23230`)

`fea::step::Element::Hexa(CorotHexa)` is a mixed-mesh element, and `hexa::Mesh` is now a wrapper over `fea::step::Mesh` (`mixed()` gives the inner mesh). Its static and implicit steps use the sparse LU of the mixed mesh in place of its own conjugate-gradient solve.

**API change.** `solve_static_linear()` and `step_chrono_implicit(dt)` no longer take tolerance and iteration arguments. The same holds for `hexa_mesh_static()` and `hexa_mesh_step(dt)`, and for `solveStatic()` and `step(dt)` in JavaScript.

**Replays (fea-hexa8, fea-hexa20 and their meshes):**

| | Values | Largest scaled error |
|---|---|---|
| Native, hexa8 mesh | 1,018 | 1.1e-13 |
| Native, hexa20 mesh | 2,026 | 8.8e-14 |
| Wasm, all | 48,826 | 9.35e-13 |

**Singular static solves.** The LU refuses only exact zero pivots, so a free mesh under a net load returned a rigid drift instead of `SolveFailed`. `ancf_core::STATIC_RESIDUAL_LIMIT` (1e-6) now refuses any static solve whose relative residual `|K dx - F| / |F|` is above it.

- **Calibration:** the free hexahedron gives 48. The largest ratio over every static replay (the ANCF, Reissner, hexahedron, mixed and field fixtures) is 1.8e-11.
- **Mutation check:** raising the limit to 1e2 fails the restored rejection test.
- **Behaviour now:** a self-balanced load on a free mesh still solves.

**`forces()`.** It again includes the fixed nodes, as before the move: the new test checks that all the forces sum to the loads plus the weight.

**WebAssembly memory.** The mixed-mesh limits now apply to `hexa::Mesh`:

- A 40 × 2 × 2 beam of 20-node hexahedra solves.
- A 16 × 8 × 8 cube (1,024 elements) passes `MAX_MATRIX_ENTRIES` and is refused.
- Both stay below 96 MiB: 29 MiB peak accepted and 64 MiB refused, measured in a scratch run. `fea_hexa.mjs` asserts only the 96 MiB bound.
- Larger hexahedron meshes than before are now refused in WebAssembly, because the matrix limit (768K entries) binds first.

### Hexahedron face pressure (`49885e35`)

New API: `hexa::Mesh::add_face_pressure`, `hexa_mesh_face_pressure` and `addFacePressure(element, face, pressure, points, { stiff, chrono })`.

Fixture `fea-hexa-pressure`, 41 rows × 195 columns:

- two skewed `ChElementHexaCorot_8` and a curved `ChElementHexaCorot_20`, with four `ChLoaderPressure` loads
- a `DoStaticLinear`, then 20 steps of `ChTimestepperEulerImplicitLinearized` with plain and stiff loaders

| | Largest scaled error |
|---|---|
| Native | 1.07e-13 |
| Wasm | 1.07e-13 |
| Tolerance | 1e-9 |

**Other checks:**

- The default exact load equals a quarter of the compiled load on rectangular faces, to 1e-12.
- The stiff exact load departs from the plain load.
- Mutation check: swapping the compiled and exact Jacobians fails the replay.
- The Gauss order is 1 to 64, the Rust rule's range. C++ accepts any order.

### One backward-difference Jacobian (`7086b506`)

`fea::jacobian::backward_jacobians` now serves all three users:

- the node-to-body loads and face pressures of the mixed mesh (`ancf_core::mesh::loads`)
- `loads::Bushing::jacobians`
- the hinge springs of `beam::euler`

**Change in the bushing.** Its columns used `-(m - b) / δ`. They now use `(Q1 - Q0) * (-1 / δ)`, like the other two and the C++, which moves them by at most one ulp. Every bushing, hinge and mixed-load replay passes.

**Mutation check.** Scaling the factor by 1.01 fails replays of all three users: fea_mixed_loads, fea_xyz_body_bushing, loads, loads_body_jacobian and euler_frame.

## Item 3: ChLoadNodeXYZBodyBushing (`c46797c1`)

New API: `Mesh::add_node_xyz_body_bushing`, `fea_step_xyz_body_bushing` and `addXyzBodyBushing`.

- The force on each axis of the application frame is a `ChFunctionInterp` table (`functions::Interpolator`; no table means the zero function) minus damping times speed.
- The default application frame is the constructor's: at the node, with world axes.
- `stiff` adds the backward-difference Jacobians.

Fixture `fea-xyz-body-bushing`, 102 rows × 46 columns: two bushings with clamped and extrapolated tables, 50 steps of 2 ms, stiff and plain, with `GetForce`.

| | Native | Wasm | Tolerance |
|---|---|---|---|
| Stiff run | 1.34e-7 | 1.34e-7 | 3e-7 |
| Plain run | 1.7e-13 | 1.7e-13 | 1e-11 |

**Coverage.** Mutation checks show that each of the four table ends is reached. I moved the knots of one table after the first check showed its extrapolated end was never reached.

**Reported force.** `GetForce` after a compiled step is the force at the end of the step. That matches `body_load_output` after the next step, which is the one-step shift fea_mixed_loads already uses.

**Audit.** ChLoadsNodeXYZ.h: nine of the ten rows of the class are filled. `Clone` and `GetDamping` remain missing.

## C++ defects

1. **The linearized step damps twice.** In ChTimestepperImplicit.cpp:557-566, `ChTimestepperEulerImplicitLinearized` solves `[M + dt R + dt² K] v₁ = M v₀ + dt f`. Its right-hand side lacks `-dt R v₀`, so every force whose damping Jacobian enters the matrix is damped twice. ChTimestepperImplicit.h:314-316 promises the first Newton iteration of implicit Euler.
   - **Failing input:** fea-linearized-damping. A 300 N/m, 2 N s/m spring, stiff versus plain, differs by 0.797 m/s after 60 ms at 1 ms steps and still by 0.751 m/s at 0.1 ms steps, instead of converging.
2. **`ChHexahedronFace` ignores the differenced state.**
   - ComputeNF's determinant (ChHexahedronFace.h:153-156) and ComputeNormal (ChHexahedronFace.h:168) read the stored node positions, not `state_x`. A stiff `ChLoaderPressure` on a hexahedron therefore gets a zero Jacobian.
   - **Failing input:** fea-hexa-pressure, whose runs 1 (plain) and 2 (stiff) are bitwise identical.
   - The same determinant is four times the true one (ChHexahedronFace.h:153-156). That was already known; `compiled_quirks` reproduces both.

## Defects for other lanes

1. **The rigid stepper has the same right-hand side (core-system lane).** `rust/src/constrained_hht/implicit.rs:233` builds `mass * v + dt * forces`. This was not measured. A stiff, damped `ChLoadBodyBodyBushing*` stepped at 1 ms and 0.1 ms should show that the stiff run does not converge to the plain one. With `dt R v₀` added, the difference should fall in proportion to the step.

## What remains, and why

- **Trusses on the one step.** `truss.rs` has 2,447 lines, five solve sites and its own analyses (static, incremental, rheonomic, SMC contact, face and frame links, dynamic bodies), with more than ten replay suites. The mixed mesh has no bar element. This did not fit the remaining budget after the items above.
- **`beam::euler` and the shells on the one step.** Not started, for the same reason.
- **Item 2:** ChContactSurfaceMesh.
- **Item 4:** the tires (ANCF, Reissner, SolidFEATire with the Abaqus reader, ChVehicleCosimTireNodeFlexible).
- **Item 5:** the builders and mate reactions.
- **Item 6:**
  - ChLoaderPressure on field faces
  - ChLinkFieldFrame
  - thermoelastic.rs and the ThermalMesh tetrahedron path onto `field::thermal_model`
- **The VonMises tangent.** `field::stress::VonMisesPlastic::tangent` (plastic.rs:95) returns the elastic C whatever the history, so Newton steps that yield converge linearly.
  - **Fix:** the consistent tangent of radial return for perfect plasticity, `K 1⊗1 + 2μθ P_dev − 2μθ n⊗n` with `θ = R / |s_trial|`.
  - **Why it is not done:** it needs the point data passed through `Material::tangent` (stress.rs:760) and the field model assembly. The plastic replays with one Newton iteration would then change.
- **Item 7:** no separate mutation campaign was run. Each change was mutation-checked as listed above.

## Reused, removed, new

**Reused:**

- the mixed mesh and its sparse LU, for hexahedra and their face pressure
- `hexa::Element::face_pressure` and `corotated`
- `functions::Interpolator` as ChFunctionInterp
- the node-to-body load kinematics of the spring, for the bushing
- one backward-difference function for three users

**Removed:**

- the conjugate-gradient solve and assembly of `hexa::Mesh`
- two copies of the backward-difference loop
- the partner-row pivot rule of the LU

**New:**

- the deferred order and the pooled factor store of the LU
- `STATIC_RESIDUAL_LIMIT`
- `set_consistent_damping`
- `CorotHexa`
- the xyz node-to-body bushing
- three fixtures with their generators (fea-linearized-damping, fea-hexa-pressure, fea-xyz-body-bushing) and the memory test `linear_lu_memory.rs`
