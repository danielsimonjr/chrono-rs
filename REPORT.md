# Review of the lane physics-items

Branch `rust-physics-items`. Base of the lane: `996c31b0`. Head before the review: `8bef8ae7`; head after the review: `8b505bd3` (the merge of the newest `origin/port-chain`, 25 commits newer, made before the last full run; conflicts in chrono.mjs kept both sides, the counts of PARITY.md and audits/README.md regenerated with check-parity --write) (already contains the newest `origin/port-chain` 9d484bc4 and `origin/main` 322f2e8c; no newer merge-queue line existed at the start). LEAD.md has no order for this lane; it was read before each push.

## Reference build

- `apt-get install libeigen3-dev` needed an `apt-get update` first; then the image had every package. The C++ reference build is `/tmp/ref` (Release, shared, Chrono_core only, the flags of the brief).
- All four generators of the lane, run against `/tmp/ref`, reproduce the committed tables **bit for bit**: `external-dynamics.csv` (3261 rows), `particle-cloud.csv` (3008), `conveyor.csv` (2402), `load-hooks.csv` (59). 0 differing rows. This also proves the build.
- Each generator compiles the REAL classes (`#include "chrono/physics/ChExternalDynamicsODE.h"` and the others, linked against `libChrono_core.so`). The derived models (Van der Pol, pendulum, rotor, springs) are fixture code by nature: the classes are abstract.
- `external-dynamics.sh` compiles its fixture at `-O0`. A copy at `-O2` (/tmp/lane/ext-O2.sh) gives a bit-identical table: the compiled C++ has no spread of its own between optimisation levels.

## Defects (fixed)

| # | file:line | input | wrong result | right result | commit |
|---|---|---|---|---|---|
| 1 | `rust/src/loads/custom.rs` `LoadContainer::add` (was line 833) and `rust/src/wasm/load_hooks.rs` `load_container_hooks` | `loadContainerHooks` with 4096 center-spring loads of 16 bodies each | about 900 MiB of Jacobians in one call (3 × 96² × 8 B × 4096); the brief allows 96 MiB | refused above 2²⁰ Jacobian entries per matrix (113 such loads fit, 114 are refused) | 454cef08 |
| 2 | `rust/src/physics/particle_cloud.rs:28` `MAX_PARTICLES = 1 << 16`, `rust/src/wasm/particle_cloud.rs` | raw `particle_cloud_resize(c, 65536)` | 100.9 MiB after one call and 15.7 s (O(n²): `add_particle` checked every body for each new particle); one step after it: 49 s and 308 MiB; 64 clouds of 65536: unbounded (1.78 GiB after 9 clouds) | `MAX_PARTICLES = 1 << 14`, one check per resize, and at most 2¹⁴ cloud bodies per Wasm instance across clouds | 1636e107 |
| 3 | `rust/src/physics/hydraulic_implicit.rs:176` `validate_hydraulic_assembly` | a world with a hydraulic circuit and an external ODE item, `step_implicit_hydraulics` (also the linearized and marker variants) | time and bodies advance, the external item stays frozen | refused with `InvalidEnvironment`, system unchanged | d3aba74b |
| 4 | `rust/tests/external_dynamics.mjs:17`, `rust/tests/external_dynamics.rs:546-548` | Wasm bounds of model 1 and model 5 with the implicit stepper | 1e-7 and 1e-5: 21 and 20 times the one-ulp spread that the native test measures (4.76e-9, 5.04e-7); the Wasm replay measures 2.80e-9 and 1.21e-8 | 3e-8 and 3e-6 (spread < bound / 5 kept) | 1af0d7a9 |
| 5 | audits `ChConveyor.h.tsv` (copy constructor, `Clone`), `ChParticleCloud.h.tsv` (copy constructor, `Clone`) | n/a "copy or assignment" | the C++ copies make NEW bodies (truss, plate, lock; new particles at rest); the Rust types are handles of the same bodies, so these are not value types | reopened (4 rows) | ca2b07d2 |

## C++ defects given a compiled_quirks option (default = documented behaviour)

Each one checked in the C++ text:

- `src/chrono/physics/ChConveyor.cpp:281`: `SetPosDt(truss->GetPosDt() + (ChVector3d(conveyor_speed,0,0) >> (*conveyor_truss)))` is a point transform. Truss at (0.1, −0.2, −0.05), yaw 0.3, speed 0.5: C++ (0.5777, −0.0522, −0.05) m/s; the comment asks for (0.4777, 0.1478, 0). `Conveyor::set_compiled_quirks`, `configureConveyor({ compiledQuirks })`, tests `compiled_quirks_add_the_truss_position_to_the_belt_velocity` and conveyor.mjs. Commit 3c081649.
- `src/chrono/physics/ChLoad.cpp:238-277`: `ChLoadCustom::ComputeJacobian` leaves `load_Q` = Q(x, w + δ e_n). `LoadCustom::set_compiled_quirks`; the test compares with hook 10 of the C++ table (the compiled value) and hook 1 (the default). Commit 454cef08.
- `src/chrono/physics/ChLoad.cpp:338`: `err = M.sum() - M.diagonal().sum()` assigns; `ChLoadContainer::IntLoadLumpedMass_Md` (ChLoadContainer.cpp:69-78) therefore reports the error of the last load. `LoadContainer::set_compiled_quirks`; test with the loads in reverse order (C++ value = error of load 0 = row 0,7 of the table). Commit 454cef08.

C++ defects of the author's report that have NO compiled_quirks option (they are offset errors of the system state that a port of a correct state vector cannot reproduce item by item; they belong to the owner of the contact rows, core-system2):
- `ChParticleCloud.h:59` IsContactActive for a fixed cloud (contact force into another item's slot).
- `ChConveyor`: truss and plate offsets never set; `ChBody::ContactForceLoadResidual_F` (ChBody.cpp:750) loads into offset 0.
- `ChParticleCloud.cpp:125-126`: descriptor offset in place of the state offset.
- `ChConveyor.h:69` `SetMaterialSurface` does not reach the plate shape (the port sets the plate material; no quirk).
I read the C++ lines of all four and agree with the descriptions; I did not run their failing inputs.

## Faults put into the port (33, one line each, in a scratch copy, then restored)

Caught: 28. Survived: 5, each now has a test that fails on it (commits 3c081649, 6c583262):
- `ExternalDae::load_lumped_mass` (×2 on the explicit diagonal) → `dae_lumped_mass_is_the_scaled_diagonal`.
- residual check of `Items::solve_item` (1e-9 → 1e9) → `contradicting_constraints_refuse_the_step`.
- multiplier offset of a second constrained item → `constrained_items_keep_their_own_rows`.
- `MAX_TOTAL_STATES` at one above → `external_items_are_bounded_at_the_total_state_count`.
- `Conveyor::set_pos` (position doubled; the fixture sets the origin only) → `conveyor_set_pos_and_set_rot_keep_the_other_part`.
Faults were put only into Rust; no Wasm-only fault was tried (one release Wasm build takes about 9 minutes here).

## Tolerances

- Every replay of the four tables is at 1e-11 relative, except the finite-difference runs of external dynamics. The measured errors are far below 1e-11 elsewhere (largest native 1.8e-13 external, 8.9e-12 conveyor, 1.2e-12 cloud, 4.4e-16 loads).
- Native model 5 with the implicit stepper: bound 1e-7, measured 1.2e-8. Reason: SparseLU in C++ against dense elimination in the port, amplified by the forward difference 1/δ = 1e8. The C++ at -O0 and -O2 is bit-identical, so that check neither confirms nor refutes the LU explanation; the one-ulp spread of the port (5.0e-7) covers it.
- Wasm model 5 with the explicit steppers: bound 1e-4, measured 1.08e-5 to 1.09e-5, one-ulp spread 1.08e-5 to 1.41e-5. Kept: the Wasm libm sine differs from glibc in the last bit and the stepper differences the finite-difference Ct twice.
- A Wasm step of a world with 4000 or more particles without collision (a cloud resized to 4000) returns false with no named cause (`step_failure_text` empty); 1000 particles step. Not followed further: it is in `System::step`, which core-system2 owns. With collision on and 16384 particles at one point, one step took the memory to 206 MiB (contact pairs of the collision lane).
- The Wasm replay copies the time column from the table (`got = [want[0], ...]`, external_dynamics.mjs) and does not compare the time of the world. The native replay compares it.

## Duplicates

- `rust/src/fmi3/external.rs:391` `ExternalFmu::step` integrates `y += dt f` itself instead of stepping an `ExternalOde` in a `System`. Not fixed: `OdeModel` needs `clone_model` and `Send`, and the FMU trait object (`Box<dyn ModelExchange>`) can be neither; it needs a design change of the FMU wrapper (lane post-rest or hydro-rest: ChExternalFmu next to bodies).
- `rust/src/physics/hydraulic_implicit.rs:33` `circuit_correction` integrates the ODE states of `ChHydraulicActuatorBase` (a `ChExternalDynamicsODE`) inside the coupled Newton iteration of the bodies, with its own finite-difference Jacobian (δ 1e-8). Not fixed: the Newton loop couples circuit and bodies; `ExternalOde` with its own linearized stepper cannot take its place without a coupled block. Defect 3 makes the two never run together.
- No second implementation inside the lane: the cloud and the conveyor reuse `Body`, the accumulators and the SMC contact of `System`; the loads reuse `rotation_spline::from_rot_vec`.

## Not ported (one list)

- ChFeeder (24 rows): needs a tangential Ct per NSC contact row (`joints/contact.rs`, lane core-system2).
- ChLoadsBody (36), ChLoadsNodeXYZ (25), ChLoadBodyMesh (16), ChLoadHydrodynamics (10), ChShaftsLoads (14), ChNodeBase (33), ChNodeXYZ (22): the rigid step has no block for load Jacobians; the node rows wait for a node loadable over `fea::Node` (FEA lanes).
- ChLoad loader rows (15) and ChLoadContainer/ChLoadable remaining rows.
- Archive rows of ChParticleCloud, ChIndexedParticles, ChConveyor, ChLoad, ChLoadContainer.
- Copy constructors and Clone of ChConveyor and ChParticleCloud (reopened here).
- External items with HHT, EULER_IMPLICIT, TRAPEZOIDAL(_LINEARIZED), NEWMARK, EULER_IMPLICIT_PROJECTED: `System::step` refuses these types for the rigid world (lane core-system2), so the items wait for them.
- A free (moving) conveyor truss: needs the moving ChLinkLockLock.

## Open rows of the lane headers

`node rust/check-parity.mjs --open src/chrono/physics`: 1775 open before the review, 1779 after (the 4 reopened copy rows). Lane headers: ChConveyor 2 → 4, ChParticleCloud 4 → 6; the others unchanged from the author's table (ChFeeder 24, ChLoad 17, ChLoadsBody 36, ChLoadsNodeXYZ 25, ChLoadBodyMesh 16, ChLoadable 4, ChLoadContainer 6, ChLoadHydrodynamics 10, ChNodeBase 33, ChNodeXYZ 22, ChShaftsLoads 14, ChIndexedParticles 4, ODE 0, DAE 0).

## Sample of 40 closed rows (lane headers, seed 7)

All 40 name a Rust item that exists. 34 are complete (Rust, JavaScript, a test file that names the item). 6 rows that predate the lane (ChLoadsBody `ChLoadBodyForce`, two `ComputeQ` of BodyLoad, `GetNeutralForce`, `GetNeutralTorque`; ChLoad `ChLoadBase`; ChLoadable `ComputeNF`) cite unit tests inside `rust/src` or have no JavaScript item; the two Bushing preload rows and ComputeNF already count as open. No failing pattern among the rows of the lane; nothing reopened from the sample. The n/a rows of the lane: all destructors, solver hooks with a named Rust item, or replaced collision handles, except the 4 copy rows above.

## Claims of the author that were wrong

- "Each item ... a rejection leaves the state unchanged ... bounded memory" (implied by the gates): defects 1 and 2 broke the 96 MiB bound.
- The Wasm bounds 1e-7 / 1e-5 were said to sit "above the spread"; they sat 20 times above it (defect 4).
- n/a "copy or assignment" for the copy rows of ChConveyor and ChParticleCloud (defect 5).
- "C++ defects ... the port does not copy": true, but without the compiled_quirks option that the brief requires (added for three of them).

## Defects for other lanes

- core-system2 (contact rows): C++ offset defects of `ChBody::ContactForceLoadResidual_F` (ChBody.cpp:750) and `ChParticle::ContactForceLoadResidual_F` (ChParticleCloud.cpp:125-126); ChFeeder needs a tangential Ct per contact row; external items wait for the implicit steppers of the rigid world.
- post-rest / hydro-rest: `rust/src/fmi3/external.rs:391` second integrator (see Duplicates).

## Gates

On the reviewed code (worktree at the pushed heads; the last full run on `8b505bd3`, after the merge of `origin/port-chain`):

| Gate | Result |
|---|---|
| `cargo clippy --locked --all-targets -- -D warnings` | pass (after the merge too) |
| `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings` | pass (on 1636e107; not repeated after the merge, but the runtime package build of the merge compiled) |
| `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps` | pass (on 1636e107) |
| lane tests `external_dynamics` (14), `particle_cloud` (6), `conveyor` (5), `load_hooks` (7); `--lib loads::` (19), `--lib physics::` (165); `hydraulic_implicit`, `hydraulic_linearized`, `hydraulic_crane`, `step_failure` | pass |
| Wasm release build, then `external_dynamics.mjs`, `particle_cloud.mjs`, `conveyor.mjs`, `load_hooks.mjs` | pass |
| `rustfmt --edition 2021 --check` of lib.rs and the changed tests; `node rust/check-parity.mjs` | pass |
| whole `cargo test --locked --no-fail-fast` | 6315 passed, 3 failed: `rounded_solids` (archives_retain_authored_sweep_and_reject_invalid_dimensions), `terrain_fea` (fea_terrain_matches_the_compiled_class), `vehicle_cosim_wheeled` (the_node_runs_as_the_compiled_node_through_its_messages; known, LEAD.md). `wheeled_sync` passed. The author measured `rounded_solids` and `terrain_fea` failing on `origin/port-chain` 9d484bc4 alone; I did not repeat that measurement. Neither touches a file of this lane (lane stack-green owns both). |
| `bash rust/check-portable.sh` | pass ("Offline native and Wasm builds passed, with no Cargo dependencies or Wasm imports.") |
| `sh rust/package.sh --runtime && sh rust/check-wasm.sh dist-runtime` | exit 1: `rust/tests/terrain_fea.mjs` ("scene 2 step 2 node 13"), the Wasm side of the known terrain_fea failure. check-wasm stops there, so I ran the 115 suites after it by hand: all pass except `vehicle_cosim_wheeled.mjs` (known) and `vehicle_cosim_granular_omp.mjs` ("OneStep: 57933824 bytes, then 59703296 ..."; memory grows once; lane cosim5 owns the OMP node; not checked on port-chain). |
| "Verify native and WebAssembly checkpoint exchange" | pass (a first run failed only because my separate target directory left no `target/` folder; rerun after `mkdir target`) |
| every command of "Prepare standalone package" | pass: all 201 lines up to `heating.mjs` in one run; `resume.mjs` and the final `cmp ../target/wasm.bin ../target/replay.bin` failed for the same missing `target/` folder and then passed ("CMP-OK"). |

## Not read or not run

- I read every line of the Rust sources, Wasm modules and JavaScript functions of the lane, and the C++ classes ChExternalDynamicsODE/DAE (.h/.cpp), ChLoad.cpp (ComputeJacobian, Mv, Md), ChLoadContainer.cpp, ChConveyor.cpp (Update, copy), the relevant parts of ChParticleCloud.cpp. I read the four generators only in part (headers, compile line, the scene set-up of friction); I did not read every line of `rust/tests/*.rs`/`.mjs` of the lane, nor `models.rs` in full.
- I sampled the tables (regenerated and compared in full by script).
- No Wasm-only fault injection.
- I did not run the four generators at another optimisation level of Chrono_core itself (only the fixture at -O0 and -O2).
- The wasm32 clippy and rustdoc were not repeated after the final merge of port-chain.
- `vehicle_cosim_granular_omp.mjs` and the two known failing native tests were not checked on the port-chain head by me.
