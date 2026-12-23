# Lane core-system: report, second part

Branch `rust-core-system`, pull request #327. This continues the first report (868183b1). That report said that items
3 to 11 were not started for lack of time; that was wrong, the work had stopped at about 500 of 700 tool calls.

Another session worked on the branch in between (items C link order and D, bushing velocity drift); its work is in the
pull request text and is not repeated here.

## CI failure of pull request 327

The `test` job failed in "Prepare standalone package" at `mesh-contact.mjs:52` (3 contacts instead of 2), and the
`browser` job was skipped. Cause: the new default System of this lane. The first report had run only
`package.sh --runtime`. A run of all 129 package scenarios found 14 failures, and the viewer test failed too. Each
script now names the contact law or the solver of its closed form (331ecc33). No tolerance and no expected value changed.

- Penalty law: mesh-contact, mesh-pair, rolling-mesh, capsule, cylinder, contact-load.
- Converged solve: materials, incline, configured, track, braking, mrole, driveline, articulation, viewer.cjs.
- contact-load (NSC scene): analytic contact, because the 0.01 m Bullet margin rounds the rim by 3.66 mm at 30 degrees.

## Ported

| Item | Classes | Fixture | Rows | Largest error, native and Wasm |
|---|---|---|---|---|
| 5 | ChBody::EnableCollision, IsCollisionEnabled, RayHit through a disabled body | core-collision-switch | 1560 x 20 | 1.4e-13; 3.2e-8 and once 6.6e-7 after a contact distance rounds to the next single-precision value |
| 5 | GetInertiaXX, GetInertiaXY, GetInertia, GetInvInertia, ComputeQInertia, ForceToRest; products of inertia for every shape in JavaScript | core-body-inertia | 404 x 36 | tensors 3.6e-15; poses 3.1e-15, box 2.1e-8 |
| 4 | RemoveBody, RemoveLink, GetNumBodies, GetNumBodiesActive, GetNumBodiesSleeping, GetNumBodiesFixed, GetNumLinks | core-remove | 470 x 21 | 4.6e-13 |
| 4 | ChSystem::Clear | native test only | - | - |

The bounds of core-collision-switch (scenes 0 and 3) and of the box in core-body-inertia were set after the first
comparison; the tests state the reason at each bound. In scene 3 a wrong order of contacts gives 9.6e-6 before the
wider bound starts, so the test still fails for it.

## Defects fixed

- `rust/src/physics/ray.rs`: ray casts used the 0.03 m NSC envelope in an SMC system, up to 3.3e-7 m off (1f112e90).
- `rust/src/scm.rs`: SCM terrain ignores a body whose collision is disabled, as the rays of SCMLoader do.
- Audit rows of ChBody.h and ChSystem.h that still said "no sleeping" or "no names".

## Where the port differs from C++

- A removed item keeps its index; a ChSystem moves the later items. A body that an item still uses is refused; a
  ChSystem keeps a link to a body outside of the system.
- A new Body is enabled for collision; a new ChBody is not.
- A body added during a run collides at once; C++ needs ChCollisionSystem::BindItem.
- After remove_joint the explicit timesteppers refuse the system.
- Checkpoints still refuse a system with sleeping allowed, as before.

## What remains

- Item 1: EULER_IMPLICIT, TRAPEZOIDAL, TRAPEZOIDAL_LINEARIZED, NEWMARK, HHT on the rigid world.
- Item 3: shafts and FEA meshes inside of the rigid world. Item 4: RemoveShaft and RemoveMesh follow from it, and the
  timers of ChSystem.h:586-627.
- Item 5: SetInertia on a body that is already in a system (the tensor is given when the body is made).
- Items 6 to 9: markers and ChForce, choice of collision system and composition, system matrices and archive, motion
  functions of ChLinkLockLock. Item 10: GetNumShaftsSleeping, after item 3. Item 11: the rest of the audits.
- Review items B, E, F and G.

## Reused, removed, new

- Reused: the filter rebinding of the mesh tree (for the switch), `Body::from_local_inertia`, `mbd_matrix::gl`, the
  masked mate of `Joint::mate` (for a removed joint).
- Removed: nothing.
- New: `rust/src/physics/remove.rs`, eight Wasm exports with their chrono.mjs methods, three generators.

## Gates on the last commit, 861c9505

Passed: the full native `cargo test` (874 binaries), all 761 Wasm replays (lock_revolute.mjs, which failed before,
included), clippy native with `--all-targets` and wasm32 as in CI, rustdoc, rustfmt, check-parity, web/test.mjs,
boundary_fuzz.mjs (0 defects), check-portable.sh, all 129 package scenarios, viewer.cjs, runtime-browser.cjs and the
Python binding. Mutations: 14 tried, all caught or removed except one that has no effect.

Not run on the last commit: the other browser tests (WebGPU, network), which passed after 331ecc33; the C# binding. The
CI jobs `test` and `portable` of 861c9505 were still running, and `browser` waits for them.
