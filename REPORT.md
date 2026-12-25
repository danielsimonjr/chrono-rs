READY: d87e757cfe7112e06d29d2d0844f4fecb7c3f454

# Report of lane physics-contact

Branch `rust-physics-contact`, last pushed commit d87e757cf; it contains origin/main 75554b04a.

## Classes ported

| Class or rows | Fixture | Samples | Largest error, native | Largest error, Wasm |
| --- | --- | --- | --- | --- |
| ChLoadsBody accessors (GetForce, GetTorque, application points, setters; ChLoadBodyBodyBushing* parameters and frames) | loads-body-access | 46 rows × 5/6/10/39/124 | getters 1.1e-16; stepped 9.2e-8 relative above 1 | getters 1.1e-16; stepped 9.3e-8 |
| ChLoadContainer with ChLoadCustom, ChLoadCustomMultiple and ChLoadBodyInertia in the rigid step (M + dt R + dt² K, momentum M w0) | load-step | 123 rows × 41 | 1.03e-7 (accelerations), 9.2e-14 (all else) | 1.02e-7, 9.23e-14 |
| ChFeeder: the tangential Ct of the NSC contact rows | core-feeder | 1200 rows × 15 | 3.1e-14 | 3.1e-14 |
| ChContactMaterial, ChContactMaterialNSC, ChContactMaterialSMC: the remaining rows (composition rules by name, SetFriction, E_eff and G_eff, GetContactMethod and the default composites in JavaScript) | core-contact-material | 102 rows | 0 | 0 |
| ChNodeBase and ChNodeXYZ: audit rows closed by the FEA node (`rust/src/fea/elements/node.rs`) | fea-nodes (existing) | — | — | — |

The bounds of 2.5e-7 in loads-body-access and load-step are justified in the tests: the compiled bushings and stiff loads take finite-difference Jacobians, whose noise ε|Q|/δ enters the accelerations; the replays restart from the previous row to keep that noise from growing.

Edits outside the lane files: the field `custom_loads` and its two calls in `rust/src/physics.rs`, as answered in LEAD.md (the physics.rs commit was pushed first). The feeder was not asked: it rests on the brief's "one call per item" and adds the field `feeders` in `rust/src/physics.rs` (passed to `joints::ContactStep`), the `feeders` field of `ContactStep` and one call of `contact::feed` in `rust/src/joints.rs`, plus one line each in `physics/checkpoint.rs` and `physics/remove.rs`. Also `System::checkpoint` returns None with a custom load or a feeder, and `remove_body` refuses a body that a custom load or a feeder uses.

## C++ defects

1. ChLoadsBody.cpp:221-227, ChLoadBodyInertia::ComputeQ: `quadratic_x = m w × (w × c_m)` is computed with `w` and `c_m` in body axes and written to `load_Q.segment(0, 3)`, which is the world force; the M block `m [-c_m~]` ignores the rotation in the same way. Input (worked out from the code, not run): m = 1, c_m = (0.1, 0, 0), w = (0, 0, 1) rad/s, body turned 90° about Z. C++: force -(-0.1, 0, 0) in world axes; right: the rotated centrifugal term, -(0, -0.1, 0). The Rust `BodyInertiaLoad` keeps the C++ form, which load-step compares; the fix (a rotated default with the C++ form behind compiled quirks) is not done.
2. ChFeeder.cpp:140, ChFeeder::IntLoadConstraint_Ct assigns `(*Qc)(offset) = contact_Ct.x() * c` with `contact_Ct.x() = 0`, writing zero over the gap term C/dt that ChContactNSC::IntLoadConstraint_C stored in the normal entry. Input: core-feeder scene 1, a sphere at gap 0.005 m with vz = -0.5 m/s over the feeder object. C++: the sphere stops at z = 0.505 m for ever (and scene 3 never recovers an overlap of 1/2048 m); right: the sphere lands at z = 0.5 m. `System::set_feeder_compiled_quirks(id, true)` keeps the C++ form; the default keeps the gap term.
3. ChFeeder.cpp:170, ChFeeder::ArchiveOut leaves the feeder object out (`// archive_out << CHNVP(feeder)`), so a restored feeder drives no contact. Input (read from the code, not run): archive and restore a ChSystemNSC with a feeder on a floor; right: the restored feeder keeps its object. The Rust system refuses a checkpoint with a feeder.
4. ChTimestepperImplicit.cpp:593-594: Update runs inside StateScatter before StateScatterAcceleration, so the K block of ChLoadBodyInertia reads the acceleration of the step before the last one, and q̈ is zero before the first step. The load-step replay models this lag.
5. ChTimestepperImplicit.cpp:567-594 with ChLoadsBody.cpp (ComputeQ runs in Update): a setter of a ChLoadBodyForce, ChLoadBodyTorque or bushing called before step n acts from step n+1, because the step uses the Q of the last Update, which ran in StateScatter at the end of step n-1. Input: loads-body-access, SetForce before step 10; C++ changes the motion from step 11. Before the first update GetForce gives scale 1 and the bushing frames are the identity, with a zero wrench. loads-body-access replays both.

## What remains (267 open rows in the lane headers)

- ChLoadsNodeXYZ (25): the node-to-body loads need FEA nodes in the rigid system, which `physics::System` does not hold.
- ChLoadBodyMesh (21) and ChLoadHydrodynamics (10): a mesh load on a body and a coupled added-mass block; not started.
- ChLoad (17), ChLoaderU/UV/UVW (12), ChLoader (2), ChLoadable (7), ChLoadContainer (2): the loader-wrapper rows (ChLoad<Tloader>) and archive rows; not started.
- ChLoadsBody (1): SupportsCheckpoint of ChLoadBodyInertia.
- The contact classes: ChContact (17), ChContactNSC (22), ChContactNSCrolling (24), ChContactSMC (14), ChContactable (22), the containers (11, 11, 12), ChContactForcePhysicalSMC (1). Most rows are per-contact objects and callbacks (AddContactCallback, ReportContactCallback) that the contact rows of `joints/contact.rs` and `physics/smc.rs` replace; each needs a named Rust item or an n/a reason.
- ChParticleCloud (6), ChConveyor (4), ChIndexedNodes (5), ChIndexedParticles (4): the checkpoints and the indexed interfaces.
- ChFeeder (3): SupportsCheckpoint, ArchiveOut and ArchiveIn; `System::checkpoint` returns None with a feeder. ChContactMaterial (8), ChContactMaterialNSC (4), ChContactMaterialSMC (2): the ArchiveOut and ArchiveIn rows; no Rust item writes these archives.
- The feeder takes the screw speed at the B witness point, as ChFeeder.cpp does with pB. core-feeder spins the vibration about the contact normal only, so it cannot tell pB from pA: if the Rust A/B order differed from Bullet's, the speed would differ by about |w| times the gap (here 0.5 rad/s × 1/2048 m ≈ 2.4e-4 m/s). A scene with a tilted angular speed would check it.
- The work stopped at a header boundary to keep the budget for the last gate.

## Reused, removed, written new

- Reused: `joints::implicit::Stiffness` and `ImplicitTerms` for the custom-load blocks; `loads::LoadCustom::load_krm` and `load_residual_mv`; `BodyLoadable::from_body`; the NSC contact rows and `Constraint::bias` for the feeder; `math::contact_axes`; the core-nsc-restitution generator and replay as the template of core-feeder; the conveyor pattern for the feeder exports.
- Removed: none. The JS `loadRecord` and the Wasm `record` now share `loadParams` and `model` instead of two copies.
- New: `rust/src/loads/step.rs` (SystemLoad, add_custom_load, custom_load), `rust/src/physics/feeder.rs` (Feeder, feed), `rust/src/wasm/feeder.rs`, Wasm exports `load_query`, `load_set`, `bushing_parameters`, `bushing_frames`, `bushing_set_frames`, `custom_load_add`, `custom_load_query`, `contact_material_method`, `contact_material_composite_default`; JS methods `bodyLoad`, `setLoadForce`, `setLoadPoint`, `setLoadTorque`, `bushingParameters`, `bushingFrames`, `setBushingFrames`, `addCustomLoad`, `customLoad`, `addFeeder`, `configureFeeder`, `feederState`, and the functions `contactMaterialMethod`, `defaultCompositeMaterial`; generators loads-body-access.sh, load-step.sh, core-feeder.sh.

## Gates

All gates of the last gate passed on a9527f522 (the merge of origin/main at that time):

1. `git fetch origin main && git merge origin/main`: two conflicts, both generated counts (PARITY.md and audits/README.md), regenerated with `node rust/check-parity.mjs --write`.
2. `cargo fmt --check`: pass.
3. `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps`: pass.
4. `cargo clippy --locked --all-targets -- -D warnings`: pass.
5. `cargo test --locked --no-fail-fast`, the whole suite: pass, 1041 test results, no failure.
6. `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings`: pass.
7. `sh rust/package.sh --runtime && sh rust/check-wasm.sh dist-runtime`: pass, then the checkpoint exchange of rust.yml (save, checkpoint.mjs, verify): pass.
8. The "Prepare standalone package" commands of `.github/workflows/rust.yml`: pass (run in a copy of the branch under /tmp/lane so that dist/ and the CSV outputs stay out of the clone).
9. `bash rust/check-portable.sh`: pass.

Commit 317797b3f was pushed while it failed `cargo clippy --all-targets` (field_reassign_with_default in a new test); 93a7f24cf fixed it in the next commit.

Also `node rust/web/test.mjs` and `node rust/tests/boundary_fuzz.mjs` (0 defects) with the packaged runtime: pass, and `node rust/check-parity.mjs`: pass.

origin/main then gained 75554b04a (rust/gpu/README.md, rust/gpu/src/device.rs and its test, a crate outside the workspace). After merging it into 55a0ddfc3, fmt, both clippies, doc and check-parity passed again; the suite, the package steps and check-portable were not run again for that merge, and the rust/gpu tests were not run. d87e757cf then reopened 17 audit rows (TSV and generated counts only); check-parity passed on it.

## Open and closed rows

- Lane headers (src/chrono/physics, the 30 headers of the lane): 410 open at the start, 267 now (143 closed). ChLoadsBody 38 → 1, ChNodeBase 33 → 0, ChNodeXYZ 22 → 0, ChFeeder 24 → 3, ChContactMaterial 19 → 8, ChContactMaterialNSC 6 → 4, ChContactMaterialSMC 6 → 2, ChLoad 24 → 17, ChLoadContainer 8 → 2.
- All audits: 6548 open after the first commit of the lane, 5975 at the last commit (the merge of origin/main brought the work of other lanes).

## Known failures that are not this lane's

LEAD.md names `wheeled_sync` and `vehicle_cosim_wheeled`; both ran in the whole suite and no test failed.
