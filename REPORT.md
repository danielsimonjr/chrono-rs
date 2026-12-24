# Lane report: physics-items

Branch `rust-physics-items`, last pushed commit **8bef8ae7**: the merge of `origin/port-chain` 9d484bc4. The last commits of this lane before it are 21bfd665 ("Port the hooks of ChLoadCustom, ChLoadBodyInertia and ChLoadContainer"), then the reopening of the ChLoad loader rows and the regenerated audit totals.

## Classes ported

Every fixture comes from a generator in `src/tests/rust/` that compiles the real C++ against the reference build and prints 17 significant digits. The errors below are the largest relative deviation that the replays measured.

| Class(es) | Fixture | Samples (rows) | Largest error, native | Largest error, Wasm |
|---|---|---|---|---|
| ChExternalDynamicsODE, ChExternalDynamicsDAE | `external-dynamics.csv` | 3261 (3240 compared state rows) | 1.8e-13; model 5 (finite-difference Jacobian, implicit stepper) 1.2e-8 | 1.8e-13; models 1 and 5 1.09e-5 |
| ChParticleCloud, ChIndexedParticles | `particle-cloud.csv` | 3008 | 1.2e-12 / 5.5e-13 / 1.3e-14 / 1.2e-12 (scenes 0–3) | identical: 1.2e-12 / 5.5e-13 / 1.3e-14 / 1.2e-12 |
| ChConveyor | `conveyor.csv` | 2402 | 8.9e-12 / 1.2e-12 (scenes 0–1) | 8.9e-12 / 1.2e-12 |
| ChLoadCustom, ChLoadCustomMultiple, ChLoadBodyInertia, ChLoadContainer, and ChLoadable of ChBody (the hooks) | `load-hooks.csv` | 59 | 4.4e-16 (the finite-difference Jacobians match bit for bit) | 4.4e-16 |

Note on external dynamics, models 1 and 5. Forward differences with δ = 1e-8 of order-one terms carry a rounding noise of ε/δ ≈ 2e-8. The C++ solves with SparseLU and the port with dense elimination, so the states differ in the last bit. Model 5 with the implicit stepper differs from the C++ by 1.2e-8 natively and is held to TOL_FD = 1e-7; `ulp_spread` in `rust/tests/external_dynamics.rs` measures the noise. The Wasm replay declares per-run bounds in `external_dynamics.mjs` (1e-7 for model 1, and 1e-5 to 1e-4 for the model-5 runs, where the stepper amplifies the noise); the largest Wasm error is 1.09e-5. The one-ulp spread of the time function that the native test measures is up to 1.4e-5 for these model-5 runs, so the bounds sit above the spread. Every other external-dynamics row uses 1e-11.

Each item has:
- Rust code that uses Option/Result, where a rejection leaves the state unchanged, with no unsafe code and no new package;
- a Wasm export and a JS function in `rust/web/chrono.mjs`, placed next to the related functions;
- `.rs` and `.mjs` replays with rejection tests;
- a PARITY reference row, a README section, a regen-map line and closed audits.

What was added:
- `rust/src/physics/external_dynamics.rs`, `rust/src/physics/particle_cloud.rs` and `rust/src/physics/conveyor.rs`, each declared in `physics.rs` in a commit of its own;
- `rust/src/loads/custom.rs`;
- the Wasm modules `rust/src/wasm/{external_dynamics,particle_cloud,conveyor,load_hooks}.rs`;
- the JS functions `addExternalOde`, `addExternalDae`, `externalState`, `externalTerms`, `addParticleCloud`, `addParticle`, `resizeParticleCloud`, `setParticlePositions`, `configureParticleCloud`, `particleCloudState`, `particleCloudColors`, `addConveyor`, `configureConveyor`, `conveyorState`, `loadCustomHooks` and `loadContainerHooks`.

What was reused:
- the bodies, accumulators, collision models and SMC contact of `physics::System`. A particle is a Body. The conveyor plate is a fixed Body whose stored velocity the SMC contact reads.
- `rotation_spline::from_rot_vec` for the quaternion increments;
- the `DATA` / `output_buffer` channel of the Wasm geometry module.

Nothing was removed.

## C++ defects found

1. **`ChParticleCloud.h:59` `IsContactActive()` returns true for a fixed cloud.** The particles of a fixed cloud have no state offset, so their contact force lands in another item's slot. Input: a fixed particle at z = 0.095 on a floor, plus a loose particle with collision off. The loose particle gains 0.49019 m/s upward per step. The fixture avoids this case by lifting the fixed particle.
2. **`ChConveyor.cpp:281` builds the plate velocity as `(speed,0,0) >> truss`.** That is a point transform, so it adds the truss position. Input: a truss at (0.1, −0.2, −0.05) with yaw 0.3 and speed 0.5. The C++ gives (0.5777, −0.0522, −0.05); the correct value is (0.478, 0.148, 0). The fixture keeps the truss at the origin.
3. **ChConveyor never sets the offsets of the truss and the plate.** `ChBody::ContactForceLoadResidual_F` (`ChBody.cpp:750`) uses `GetOffset_w()` = 0, so the plate's SMC reaction is added to the first body's slot. Input: a sphere resting on the belt falls freely and gains spin. The fixture adds a free sentinel body first, which absorbs the reaction.
4. **`ChParticleCloud.cpp:125-126` `ChParticle::ContactForceLoadResidual_F` indexes R with `variables.GetOffset()`.** That is the descriptor offset. It differs from the state offset when an earlier item counts disabled variables, such as the fixed truss of ChConveyor. Contact forces then go to other particles. Input: a ChConveyor added before a particle cloud.
5. **`ChConveyor.h:69` `SetMaterialSurface` does not reach the plate's collision shape.** In an SMC system the shape keeps a default NSC material, so every contact returns early (`ChContactContainerSMC.cpp:110`). The fixture replaces the plate's collision model.
6. **`ChLoad.cpp` leaves Q at a perturbed state.** `ChLoadBase::Update` (lines 35–52) calls `ChLoad::ComputeJacobian` (about lines 100–141) or `ChLoadCustom::ComputeJacobian` (lines 238–277). These leave `load_Q` at Q(x, w + δ·e_last), the last finite-difference perturbation. The residual of a stiff load is then wrong by O(δ). Input: the stiff center spring of `load-hooks.sh`; its torque-z residual is off by −0.2e-8. The port restores Q0.
7. **`ChLoadCustom::LoadIntLoadLumpedMass_Md` (about line 336) assigns `err =` instead of adding to it.** ChLoadContainer therefore reports only the last load's lumping error. Input: the load-hooks container reports 0 where the loads' errors sum to 0.016. The port sums the errors.
8. **Smaller defects, found by reading the code during the ODE/DAE and particle-cloud ports.** No fixture covers them; they are not verified by a run:
   - the messages of `ChExternalDynamicsDAE.h` name the wrong class;
   - ODE `VariablesFbLoadForces` ignores `factor`;
   - DAE `IntLoadConstraint_C` ignores `c_vel` and clamping;
   - ChParticleCloud `ClampSpeed` applies its rounding in a different order from ChBody.

## What remains, and why

- **ChFeeder (24 open rows).** It needs a per-contact tangential Ct hook inside the NSC contact rows (`joints/contact.rs`), which this lane does not own.
- **ChLoadsBody (36 rows), ChLoadsNodeXYZ (25), ChLoadBodyMesh (16), ChLoadHydrodynamics (10), ChShaftsLoads (14), ChNodeBase (33) and ChNodeXYZ (22).**
  - The rigid step has no added-mass or stiffness block for loads. `LoadCustom` evaluates the hooks at a state, but these loads would have to enter the step through `BodyLoad`/`Bushing`, or through FEA node loadables, which the FEA lane owns.
  - The node rows need a node loadable over the `fea::Node` arrays.
  - The budget ran out before these rows.
- **ChLoad (15 rows of the loader class).** The ChLoader of a ChLoad (the quadrature loads) is not ported. `LoadCustom` with a `LoadModel` covers ChLoadCustom/ChLoadCustomMultiple only, so these rows were reopened rather than closed on the custom-load evidence.
- **Archive and checkpoint rows** of ChParticleCloud, ChIndexedParticles, ChConveyor, ChLoad and ChLoadContainer: there is no checkpoint for these items.

Open rows of the lane headers. "Before" counts at 81aa8410, the base of this lane; "after" counts at the last pushed head. Both use the same count: rows whose evidence starts with `missing` and is not `n/a`.

| Header | Before | After |
|---|---|---|
| ChExternalDynamicsODE | 28 | 0 |
| ChExternalDynamicsDAE | 56 | 0 |
| ChParticleCloud | 108 | 4 |
| ChIndexedParticles | 19 | 4 |
| ChConveyor | 61 | 2 |
| ChFeeder | 24 | 24 |
| ChLoad | 66 | 17 |
| ChLoadsBody | 48 | 36 |
| ChLoadsNodeXYZ | 25 | 25 |
| ChLoadBodyMesh | 16 | 16 |
| ChLoadable | 17 | 4 |
| ChLoadContainer | 15 | 6 |
| ChLoadHydrodynamics | 10 | 10 |
| ChNodeBase | 33 | 33 |
| ChNodeXYZ | 22 | 22 |
| ChShaftsLoads | 14 | 14 |
| **Total** | **562** | **217** |

Across the whole audit at 8bef8ae7: 8240 open, 3458 not applicable and 19167 closed (69.9% of the applicable rows closed). This includes the work of other lanes that came with port-chain.

## Gates

The last gate was run on **8bef8ae7**, the merge of the newest `origin/port-chain` (9d484bc4) into this branch, and that head is pushed. An earlier round of the same gates ran on 21bfd665, before port-chain moved.

| Gate | Result on 8bef8ae7 |
|---|---|
| `cargo clippy --locked --all-targets -- -D warnings` | pass |
| `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings` | pass |
| `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps` | pass |
| `cargo fmt -- --check` | pass (clean) |
| `node rust/check-parity.mjs` | pass |
| Module tests (`external_dynamics`, `particle_cloud`, `conveyor`, `load_hooks`) | pass (9, 5, 3, 4 tests) |
| Wasm release build, then `external_dynamics.mjs`, `particle_cloud.mjs`, `conveyor.mjs` and `load_hooks.mjs` | pass |
| `node rust/web/test.mjs WASM` | pass ("WebAssembly simulation checks passed") |
| `node rust/tests/boundary_fuzz.mjs WASM` | pass ("0 defects") |
| `bash rust/check-portable.sh` | pass ("Offline native and Wasm builds passed, with no Cargo dependencies or Wasm imports") |
| The whole `cargo test --locked --no-fail-fast` | **6269 passed, 3 failed**: `rounded_solids`, `terrain_fea` and `vehicle_cosim_wheeled` |
| Every command of "Prepare standalone package" in `.github/workflows/rust.yml` | pass (exit 0) |

Note on the package step. It was run in a copy of the tree under `/tmp/lane`, because its commands write `dist/` and CSV files into the tree. Its last command, `cmp ../target/wasm.bin ../target/replay.bin`, needs `target/wasm.bin`, which an earlier workflow step creates. That step ("Verify native and WebAssembly checkpoint exchange": `package.sh --runtime`, `checkpoint save`, `checkpoint.mjs`) was run first in the same copy.

The three failing targets:
- `vehicle_cosim_wheeled` (`the_node_runs_as_the_compiled_node_through_its_messages`): the known failure named in LEAD.md. `wheeled_sync`, also named there, ran and passed (6 tests).
- `rounded_solids` (`archives_retain_authored_sweep_and_reject_invalid_dimensions`): the assertion `RoundedBox::from_archive(&BOX.replace("0.75", "0")).is_none()` at `rust/tests/rounded_solids.rs:98` fails.
- `terrain_fea` (`fea_terrain_matches_the_compiled_class`): "step: 0.1996032962075583 vs 0.19955958947615884" at `rust/tests/terrain_fea.rs:67`.

Both `rounded_solids` and `terrain_fea` fail the same way on `origin/port-chain` 9d484bc4 alone. That was measured from a `git archive` of that commit with its own target directory, so neither failure comes from this lane.

`driveline_locks` failed in the earlier round on 21bfd665 and passes on 8bef8ae7, after the driveline fixes that arrived with port-chain.

No gate was skipped.

## Defects for other lanes

- **core-system2 / contact (owner of `physics.rs` and `joints/contact.rs`):** ChFeeder needs a tangential Ct term for each NSC contact row.
- **contact:** C++ defects 3 and 4 above are offset bugs in `ChBody::ContactForceLoadResidual_F` and `ChParticle::ContactForceLoadResidual_F`. Any other fixture that mixes fixed items with SMC contact can be hit by them.
- **FEA:** ChNodeXYZ/ChNodeFEAxyz loadables and ChLoadNodeXYZ* need a node loadable over `fea::Node`. `loads::LoadModel`/`LoadCustom` can carry them once such a loadable exists.
- **Known failing tests, not from this lane:** `wheeled_sync` and `vehicle_cosim_wheeled`. In the last run `wheeled_sync` passed and `vehicle_cosim_wheeled` failed.
- **Owners of the geometry and FEA-terrain replays:** `rounded_solids` and `terrain_fea` fail on `origin/port-chain` 9d484bc4 itself; the failing inputs are under Gates.
