READY: b612821944f7ababd22011a64ba93d3f47e58368

# Last gate, on b612821944f7ababd22011a64ba93d3f47e58368

Main f460341590 is merged in this commit.

| Step | Result |
|---|---|
| `cargo fmt --check` | exit 0 |
| `cargo doc`, warnings denied | exit 0 |
| `cargo clippy --all-targets`, warnings denied | exit 0 |
| `cargo test --locked --no-fail-fast` | exit 0: 1129 binaries, 7096 tests passed, 0 failed, 1 ignored |
| Wasm clippy, warnings denied | exit 0 |
| `package.sh --runtime` and `check-wasm.sh dist-runtime` | exit 0 |
| every command of "Prepare standalone package" | exit 0 |
| `check-portable.sh` | exit 0 |
| checkpoint and grain exchange, native and Wasm | exchange exit 0 |
| Wasm replays of the changed areas and the boundary fuzz | 195 of 195 exit 0  |

The package step passed in its third run, in one piece, after the checkpoint exchange as in CI. Two runs before it failed for reasons of the
review's script: run 1 had no `target/wasm.bin` for the last `cmp`, because the exchange had not run, and in run 2 `resume.mjs` found the
`target/replay.bin` of run 1 (EEXIST).

# Merge with main: two patches on `notes-rust-system-mesh`

Main moved after the gate began. A trial merge showed two places where text merges but the result needs a change.

1. `rust-assets-io2` is on main (ac1a61f199). **The merge does not compile**: `physics/system_checkpoint.rs` does not know
   `LinkKind::Mesh`. `checkpoint-mesh.patch` repairs it: a system with a mesh is refused by name and stays unchanged. With it
   `system_checkpoint` passes, 17 of 17. The new test case was not seen to fail first. The two patches were tested apart only.
2. `rust-physics-links2` was not on main when this report was written, so the order in LEAD.md could not be followed yet.
   `one-store.patch` does what LEAD.md asks: `System::link_reaction` reads its multipliers from `System::multipliers`, and
   `link_reactions` holds loads only. `link_reaction` then returns a value, not a reference; the tests change in that form only. On
   a trial merge with f552ff4889, 54 test files (289 tests, `joint_lock_multipliers` too) pass without a changed value.
3. **Open after both merges:** `System::loaded_multipliers` of rust-assets-io2 is a third store. `checkpoint_multipliers` must read
   `System::multipliers` too, so that the scene "springs" gives [0, 9.8, 0, 0, 0]. This is not written and not tested. Take care: the
   file holds the numbers of C++, and the universal joint and the joints with another basis do not have them.

Conflicts in text: the parity tables (take one side, then `check-parity.mjs --write`), and with physics-links2 the list in
`boundary_fuzz.mjs` (keep the names of both sides). The bit 512 of `CompiledQuirks` is free on main ac1a61f199.

# Review of the lane system-mesh

## Defects found and repaired

Each has a test that failed first. "Own" means a defect of this lane, "main" one that was there before.

| # | File:line | Input | Wrong result | Right result | Commit |
|---|---|---|---|---|---|
| 0 | `rust/src/joints/implicit/joined.rs` | a system whose bodies and mesh nodes are all fixed (own) | error: a factor of size zero | the time advances | e323b7aae0 |
| 1 | `rust/src/physics/items.rs`, `with_step_hooks` | an end-of-step callback that removes itself (own) | the step puts the callback back | it stays removed | 935aedfbff |
| 2 | `rust/src/physics/shafts.rs`, `mesh_step.rs`: remove functions | remove a shaft or a mesh (shafts: main) | `is_updated` stays true | out of date, as ChAssembly.cpp:146-415 | 21d1763723 |
| 3 | `rust/src/physics.rs`, `step_items` | add a mesh, remove it, step (own) | the system still takes the path with items | the bits of a system that never had a mesh | 98b8900296 |
| 4 | `rust/src/physics/solve.rs`, `hydraulic_implicit.rs`, `mesh_step.rs` | a mesh or a shaft in a step that solves bodies alone (shafts: main) | the item is left out without an error | refused, state unchanged | a330e0ff33 |
| 5 | `rust/src/physics/shafts.rs`, `force_to_rest_all` | a moving mesh (own) | its nodes keep their speed | speed zero (ChAssembly.cpp:830) | f603db1859 |
| 6 | `rust/src/physics/items.rs`, lists of links | a link between a node and a body (own) | not in `links`, the search, the hierarchy or `remove_all_links` | it is a link as in ChAssembly | b884705320 |
| 7 | `rust/web/chrono.mjs`, `hooked` | a callback in JavaScript that steps the system (own) | the callback calls itself again | once for each step | 6b6f8c5419 |
| 8 | `rust/src/wasm/fea_step.rs`, `held` | full accumulators and faces in 256 meshes (own) | about 1 GB | one budget for all meshes, below 96 MiB | 9ff9380850 |
| 9 | `rust/src/physics/rows.rs` | `state_gather_reactions` with the compiled result wanted (own) | no option for the four C++ defects | `CompiledQuirks::gathered_multipliers` | c0136e7f2d, 17328b9846 |
| 10 | `rust/src/joints/implicit/joined.rs`, `Factored::solve` | a prismatic joint with an active limit and a weld between the same two bodies, beside any mesh (own) | `ConstraintFailure`, `SingularSystem` | the step of the same system without the mesh | b0cbf34a8e |
| 11 | `rust/src/physics/distance/descriptor.rs:208` | `gathered_multipliers` with the universal joint on markers that main added (merge) | the option has no effect | the old multipliers, as ChLinkUniversal.cpp:375 | b612821944 |

Stale evidence in audits: ChAssembly, ChSystem and ChPhysicsItem named "distance links only" or an older function
(8baa93f0cc, 7525c25b89). Rust docs now state that the state layout of a system leaves out shafts and mesh nodes.

**Two of the review commits do not build for wasm32:** 9ff9380850 and c0136e7f2d lack an import. ec86ab237e repairs it. Skip both
in a bisection of the Wasm build. 42e5d42eba of the lane does not load in JavaScript; 044b09d296 repairs it.

## Faults that no test caught

65 faults were put into the changed functions, one at a time. The tests of the lane caught 43 and missed 22. After new tests
(05713584cb, b0cbf34a8e) 19 of the 22 are caught. The other three cannot fail a test:

- two change nothing: the rows of a removed joint and of an inactive link are dropped later in the same function;
- one is the compliance of a scalar row. No bilateral scalar row sets a compliance, so no input reaches that line.

Now caught: second contact surface, inertia of a node with mass, lumping error of a node, frame of a state increment, restore of
an element after a refused block, surface of a brick, markers and forces of `update`, remove of a torsion link, callbacks after
`clear`, callback of a mesh group, time of a mesh, recovery speed of a mesh link (two), quaternion of a mate, momentum of added
masses, held rows, accelerations of a beam, start acceleration of an archive.

Five more faults were put in afterwards; the present tests catch all:

- a factor of 1 + 1e-9 on one column of the constraint rows (five tests fail, the mapped rows too);
- the materials of the added contacts lost beside a custom collision callback (`collision_callbacks_keep_the_added_contacts`);
- the contact callback kept in a copy of a system (`copies_drop_what_belongs_to_the_original`);
- the enhanced strain Jacobian of the shell transposed on loading, and on saving (`refused_blocks_leave_the_mesh_unchanged`).

## Sample of 40 closed audit rows

Seed 368, from the 171 rows that the lane closed: ChAssembly 8, ChBodyEasy 1, ChIntegrable 1, ChLinkDistance 1, ChMesh 9,
ChSystem 19, ChSystemNSC 1. Every Rust item does the work of the C++ function and every JavaScript name exists. Fifteen items were
broken. Five of the named tests did not fail: ChMesh 2 (GetContactSurface, IntLoadResidual_Mv) and ChSystem 3 (both `Update`
rows and `Remove`). No folder had a wrong item, so no row is open again; the five tests are stronger now.

## Checks with a result

- Tables made again from the compiled C++ code: system-mesh-beam, system-constraint-rows, system-copy, system-items,
  body-easy-mesh, body-easy-archive, core-factory and the fea-mixed tables are equal byte for byte.
- Bound of the cable scenes: an own C++ run with moved nodes. A shift of 2.3e-16 to 1e-15 m changes the compiled result by up to
  1.5e-7 m/s, 1.5e-4 m/s² and 3.0e-6 N. The port is at 1.0e-7, 1.0e-4 and 2.1e-6. The bounds are right.
- A system without a mesh: hashes of every body, link reaction and step in 254 test files, main 73970e74b6 against 8baa93f0cc,
  before the merge of main f460341590. The hashes were not made again on the head. The proof there is the whole suite, which
  replays the recorded tables of main without a changed value. 758 of 760 tests are equal. The other two (`types_replay_compiled_system`, `coupled_corrections_and_trajectories`) differ only
  in the list of drive reactions of an explicit step, which was empty and is now 0 for a rod. The review changed no bit.
- An Euler beam with an offset mass, 50 steps: mesh of a system against the stepper of the beam, 2.1e-13.
- Limits in Wasm: 256 meshes, 4096 mesh links, 64 callbacks and names of 4096 bytes are accepted, one more is refused. Memory
  is 16.3 MiB with 4096 links. 3000 pairs of add and remove do not grow it. 16800 calls of 42 new exports with extreme
  arguments: no trap, 2 MiB. (Shape: random arguments mostly meet an instance with no scene.)
- `copy` in JavaScript: the copy has no links, meshes or end-of-step callback of the original, and both step alone.
- "n/a" rows of ChAssembly, ChSystem, ChPhysicsItem, ChBodyEasy, ChObject and ChSystemNSC: each reason is one of the accepted ones.
- `CompiledQuirks`: bit 512 is new; no open branch uses it. A system checkpoint refuses options and meshes, so there is no
  new subtag.

## C++ defects, each read in the C++ text

- `ChLinkLock.cpp:952`: gathering leaves out the limits. Input: prismatic lock with an active limit; result 0. Option
  `gathered_multipliers`; test `gathered_multipliers_follow_the_compiled_system_on_request`.
- `ChLinkUniversal.cpp:375`, `ChLinkRevoluteSpherical.cpp:375`, `ChLinkRevoluteTranslational.cpp:489`: the factor acts on a local
  copy. Input: fetch with 0.5; result: the old multipliers. Same option and test.
- `ChElementGeneric.cpp:81` and `ChElementBase.h:80`: lumping error of the last element only; a Reissner shell has no mass. Option
  `set_compiled_quirks` of the mesh; test `mass_functions_count_every_element` and the replay of fea-mixed-state.
- `ChTimestepperImplicit.cpp:540`: the damping force is in the residual and in the matrix. Same option of the mesh.
- `ChBodyEasy.cpp:323/330` and `409/416`: the names `m_mesh` and `mesh` differ, so reading throws. No option: there is no result.
- `ChContactContainerNSC.cpp:23`: `min_bounce_speed` has no value. No option: the value is not fixed.

## Claims of the author's report that were wrong

- "every mutation of the five chunks is caught": 22 of 65 faults of this review were not.
- "A scene without a mesh takes none of this code": a system that lost its mesh did (defect 3).
- The memory limit of one call: the budgets counted one mesh, not all of a system (defect 8).
- "The port returns the right values in both cases" was true, but the option for the compiled values was missing (defect 9).

## Changed existing functions

`rust/src/physics.rs`: `System` and `System::new` (fields `multipliers`, `items`, `meshes`), `set_custom_contacts` (check moved to
`accepts_custom_contacts`), `sleeping_links`, `step_copy`, `force_update`, `step`, `step_items`, `step_filtered`, `step_selected`,
`CompiledQuirks` (one field), `LinkKind` (one variant).
`rust/src/joints.rs`: `SolverSettings` (`rows_only`), `Projection` (`block`, `multipliers`, `rows`), `project_stiff`; new and
read-only: `rows`, `link_reaction`, `JointRows`.
Changes that a system without a mesh can see: explicit and hydraulic steps refuse pending custom contacts; `load_constraint_ct` and
`constraints_bi_load_c` cover all links; an explicit step lists the drive reaction 0 of a rod.

## Overlap with open branches

- `rust-physics-links2`: `rust/src/physics.rs` `System::link_reaction` and `joints/lock.rs` `reports_multipliers` keep the row multipliers
  of the lock joints. This lane keeps the multipliers of all joints in `System::multipliers` with `joints::link_reaction`. Two stores
  of the same numbers. LEAD.md decides: physics-links2 merges first, and this lane then keeps `System::multipliers` alone. Its functions named `load_constraint_jacobians`
  and `num_constraints` belong to single links and do not repeat ours. It changes most files under `rust/src/joints/`.
- `rust-assets-io2`: `rust/src/physics.rs`, `physics/state.rs`, `physics/system_checkpoint.rs`. `rust-models-feda` and
  `rust-robot-rest2`: `joints.rs`, `physics.rs`, `physics/checkpoint.rs`. `rust-models-man`: `physics/checkpoint.rs`.
  `rust-parsers-urdf` and `rust-vehicle-tracked2`: `physics.rs`. Expect text conflicts there; functions with equal names belong to other types and do other work.
- All lanes: `rust/web/chrono.mjs`, `rust/README.md`, the parity tables and the list in `rust/tests/boundary_fuzz.mjs`.

## Open rows

212 before the lane, 34 after it. The review opened none and closed none.

| Header | Rows | Waits for |
|---|---|---|
| ChSystem.h | 586, 589, 593, 596, 599, 602, 605, 608, 621, 624, 627 | a clock for the timers of a step |
| ChSystem.h | 117, 120 | a composition strategy of the caller; the rules are fixed functions |
| ChSystem.h | 333 | the masks of ChLinkMateGeneric, on `rust-physics-links2` |
| ChSystem.h | 652, 655 | a descriptor of a step with contacts or a mesh |
| ChSystem.h | 684 | one accessor for the reactions of all joints and the state of all motors |
| ChMesh.h | 103, 170, 173, 176 | contact of a mesh in the step of a system |
| ChMesh.h | 116, 121, 123 | the clock |
| ChMesh.h | 295 | an element that can be initialized again |
| ChModalAnalysis.h | 74, 77, 80 | the clock |
| ChModalAnalysis.h | 85, 114 | verbose output |
| ChPhysicsItem.h | 46 | nothing in the port is an item without a kind |
| ChMassProperties.h | 30 | the C++ tensor has no value |
| ChProximityContainer.h | 99, 102 | an archive of the container |

## Not ported

HHT, Newmark, implicit Euler and trapezoidal steps, static analysis and modal analysis of a system with meshes: all refused. The
older solvers `truss/dynamics.rs`, `truss/equilibrium.rs`, `truss/smooth.rs`, `fea/projection/mobile.rs`, `shell/contact/rigid.rs` and
`mbs_yaml/cable/motion.rs` keep their own coupling of bodies and a mesh.

## Points for a decision

- `num_coords`, `state_gather`, `state_scatter`, the residuals and the state solves of a system cover rigid bodies only. In C++
  they cover shafts and mesh nodes. The rows were closed on main with that note. The solves refuse a mesh or a shaft now; the
  gather functions leave them out and say so. The rows stay closed; open them if the lead wants the full state.
- The rows of cylindrical, planar, screw, revolute-prismatic, prismatic and point-line joints use another basis. Their multipliers
  are not the numbers of C++; away from the assembled pose only part of their rows is compared.
- The replay of the joined step covers one timestepper, bodies linked to beams and cables. No C++ table has a mesh with contact on a body
  of the same system, and each solver of the world is not replayed beside a mesh against C++.

## Not read or not run

- Not read in full: the generators of the tables other than system-mesh-beam.sh (they ran; the tables are equal), parts of
  `rust/tests/body_easy_*.rs`, some `.mjs` tests, and the evidence text of the audit rows outside the sample.
- `mesh_step.rs`, `wasm.rs`, `mesh_group.rs` and `core_contact_objects.mjs` were compared with the other branches by function name only.
- Limits that the review did not probe itself at the largest size and one above: the batch of 65536 items, 16384 custom contacts,
  1024 surfaces of a mesh and the largest `addEasyMesh`. The full accumulators and faces, and the largest shell grid with the next one, are in
  `system_mesh.mjs`, which passes.
- The older test files of main were not reviewed.
