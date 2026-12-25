READY: 8e8e2b47da

Lane physics-contact2: the contact, load and node headers of `src/chrono/physics`. Branch `rust-physics-contact2`, with
`origin/main` b7f73f4b7f merged. No `CompiledQuirks` bit was added; the 8 flags of `system_set_compiled_quirks` and
`setCompiledQuirks` agree after the merge.

## Open rows

270 open rows before, 0 after.

| Header | Entries | Open before | Open after | N/A |
| --- | ---: | ---: | ---: | ---: |
| ChLoadsNodeXYZ.h | 81 | 25 | 0 | 0 |
| ChContactNSCrolling.h | 29 | 24 | 0 | 1 |
| ChContactable.h | 29 | 22 | 0 | 4 |
| ChContactNSC.h | 31 | 22 | 0 | 1 |
| ChLoadBodyMesh.h | 24 | 21 | 0 | 2 |
| ChLoad.h | 84 | 17 | 0 | 6 |
| ChContact.h | 28 | 17 | 0 | 1 |
| ChContactSMC.h | 22 | 14 | 0 | 1 |
| ChContactContainerSMC.h | 23 | 12 | 0 | 7 |
| ChContactContainerNSC.h | 32 | 11 | 0 | 13 |
| ChContactContainer.h | 23 | 11 | 0 | 4 |
| ChLoadHydrodynamics.h | 26 | 10 | 0 | 6 |
| ChContactMaterial.h | 55 | 8 | 0 | 2 |
| ChLoadable.h | 27 | 7 | 0 | 5 |
| ChParticleCloud.h | 109 | 6 | 0 | 44 |
| ChIndexedNodes.h | 8 | 5 | 0 | 2 |
| ChLoaderU.h | 12 | 4 | 0 | 0 |
| ChLoaderUV.h | 18 | 4 | 0 | 0 |
| ChLoaderUVW.h | 14 | 4 | 0 | 0 |
| ChLoadsBody.h | 87 | 4 | 0 | 6 |
| ChIndexedParticles.h | 21 | 4 | 0 | 6 |
| ChConveyor.h | 61 | 4 | 0 | 35 |
| ChContactMaterialNSC.h | 42 | 4 | 0 | 1 |
| ChFeeder.h | 24 | 3 | 0 | 4 |
| ChLoader.h | 4 | 2 | 0 | 0 |
| ChLoadContainer.h | 19 | 2 | 0 | 4 |
| ChContactMaterialSMC.h | 51 | 2 | 0 | 1 |
| ChContactForcePhysicalSMC.h | 5 | 1 | 0 | 0 |

## Classes ported

Errors are relative to values above one, native and Wasm where they differ. "Differences" are Jacobians by steps of 1e-8.

| Fixture | Samples | Classes | Native | Wasm |
| --- | ---: | --- | ---: | ---: |
| core-contactable | 134 | ChContactable of ChBody, user data | 2.1e-14 | 2.1e-14 |
| core-contact-objects | 359 | ChContact, ChContactNSC, ChContactNSCrolling, ChContactSMC, ChContactContainer, -NSC, -SMC, callbacks, SetContactStiff | NSC 6.7e-16; SMC forces 5.1e-15, Q 4.2e-12, Jacobians 1.4e-8; containers 7.2e-15; steps 5.8e-14, stiff 4.0e-12 | 1.8e-15; Q 3.8e-12; Jacobians 7.2e-9; containers 7.9e-15 |
| core-loaders | 712 | ChLoad, ChLoadable, ChLoader, ChLoaderU, UV, UVW | 4.8e-15; differences 2.8e-8 | same |
| core-node-loads | 80 | ChLoadsNodeXYZ: ChLoadNodeXYZ and its loader, ForceAbs, spring, bushing and derived classes | 5.2e-15; differences 7.1e-6 | same |
| core-load-modulation | 31 | ChLoadsBody with any ChFunction | 1.4e-14 | same |
| core-hydrodynamics | 144 | ChLoadHydrodynamics | hooks 4.6e-15; steps 1.0e-13; contact 1.8e-12 | steps 6.0e-14; rest the same |
| core-body-mesh | 56 | ChLoadBodyMesh | 1.3e-15; differences 1.8e-7 | 5.6e-16; same |
| core-contact-archives | 30 documents | archives of materials, composites, containers, feeder | equal texts | equal texts |
| core-cluster-archives | 15 | archives and copies of ChParticleCloud and ChConveyor | 2.2e-16 | same |

Largest Wasm memory in bytes: 53,411,840 (body mesh), 48,168,960 (cluster archives), 39,059,456 (contact objects),
18,284,544 (hydrodynamics).

## C++ defects

The documented behaviour is the default where the port has an option; the option gives the compiled result.

1. ChNodeXYZ.h:100 (and ChNodeFEAxyzrot.h:206): `IsSubBlockActive` is true for a fixed node, and ChMesh.cpp:223-234 gives a
   fixed node the offset of the next free node. Input: any load on a fixed node, for example core-node-loads case 3 and the
   ChLoadNodeXYZ row 0. The force goes to the next free node. Default: no rows; option `compiled_quirks` of the load.
2. ChLoadsNodeXYZ.h:307-309: `ChLoadNodeXYZBody::GetForce` is documented in absolute axes and returns the axes of the
   application frame. Input: each case with a turned frame. Default: world axes; option.
3. ChLoadsNodeXYZ.cpp:122-144, 192-193, 220-224, 252-262: the second participant is read at offset 3, wrong when node A has
   gradients. The port refuses such a node in a pair or with a body.
4. ChLoad.h:166 with the shared `loader` (:156), and ChLoadsNodeXYZ.h:70: `Clone` shares the loader, so `SetForce` on one load
   changes its clone (rows 78-79). The port copies.
5. ChLoad.cpp:142-201, 280-339, 477-535: the rows of an inactive block are not skipped, so the next active block takes them.
   Input: a fixed first and a free second loadable. Also `grouped_w` stays uninitialised (:159) and the lumping error is
   assigned, not added (:338). `ComputeJacobian` leaves Q at the last perturbed state. Default: own rows, Q at the state; option.
6. ChLoadHydrodynamics.cpp:266-311: activity is not checked. A fixed body (offset 0, ChAssembly.cpp:691-699) loads the first
   free body, and SparseLU fails after step 10. Default: no rows; option.
7. ChLoadsBody.cpp:39-68: `ChLoadBodyForce::ComputeQ` takes a local force and point at the state of the body, not at
   `state_x`, so its Jacobian misses them. Default: `state_x`; option.
8. ChLoaderUVW.cpp:69 and :71, triangle prism (table chosen at :57): the weight is `Vlroots[iw]`, not `Wlroots[iw]`, and is read past the table when the W order
   gives more points than the triangle rule. The orders are only checked by asserts of debug builds. Default: W table, orders
   outside the tables refused; option.
9. ChContactNSC.cpp:35-85, 117-176: `Reset` keeps the compliance terms of the old contact. Input: a compliant material, then a
   rigid one. Default: cleared; option.
10. ChContactContainerNSC.cpp:200-233: a false answer of the report callback stops the sliding list only. Default: stops; option.
11. ChContactSMC.cpp:293-311, 313-388, 420-429: the bodies of the stiffness functions are commented out, so SetContactStiff has
    no effect. The port forms the terms when contacts are stiff.
12. ChContactSMC.cpp:246-251 passes the reference frame where ChBody.cpp:721-730 needs the frame of the centre of mass. Input: a
    body with a shifted centre of mass.
13. ChContactNSCrolling.h:49: `GetContactTorque` lacks `const` and does not override ChContact.h:75; zero through the base class.
14. ChContactContainerNSC leaves `min_bounce_speed` uninitialised (ChContactContainerNSC.h:149); ChState.h:38, 128 do not zero their vectors; ChParticleCloud.cpp
    :257-281 leaves `fixed` uninitialised in a copy. The generators set these values.
15. ChSystemDescriptor.cpp:540-543 against :577: `SchurComplementProduct` differs with a full mass inverse, so the preconditioned
    ChSolverBB stalls (ball after step 8: vz -0.588 m/s, right -0.562). The generator turns the preconditioner off.
16. Archives lose data: ChParticleCloud.cpp:770 (mass, inertia, `fixed`), ChLoadContainer.cpp:100-106 (empty), ChFeeder.cpp:170 (`feeder` is commented out, the
    feeder item), the SMC composite (version only), and a `short int` family group and mask (ChCollisionModel.cpp:193-194) written as `{}`.
17. ChConveyor.cpp:48-55: a copy clones its link without connecting it and drops the plate material; :281 adds the position of
    the truss to the plate velocity.
18. ChContactContainerSMC.cpp:216-218: `ConstraintsFbLoadForces` only prints OBSOLETE.

## Checkpoints

New sections, written only when present, so that older checkpoints keep their bytes: `HL01` (hydrodynamic loads), `CL01`
(custom loads of mixed kinds, with an inertia load) and `FD01` (feeder). A system with another custom load or with a load
function has no checkpoint: `checkpoint` returns None.

## Reused, removed, new

- One loader integration, one contact row builder, one composite material and one penalty force for the step and the objects.
- Removed: the second material archive in `collision/archive.rs`, three loops over the body loads (now `apply_body_loads`), and
  the composite made again in each penalty force.
- `loads/loadable.rs` `Loadable::is_sub_block_fixed`: a fixed node gets no rows. `loads/body.rs`: `LoadFunction`, `load_scales`,
  `apply_scaled_loads`, `apply_body_loads`. `loads/held.rs` holds the values of the functions over a step.
- `physics/smc.rs`: `law_force` and `composite_force` take the composite material from the caller; `force` is gone and `physical_force` is private.
- New files: `loads/{loadable,loader,hydrodynamics,body_mesh,node_load}.rs`, `physics/{contactable,contact_nsc,contact_smc,
  contact_container,contact_hooks,item_archive}.rs`, `physics/{particle_cloud,conveyor}/archive.rs` and their Wasm files.

## Gates

All run on 8e8e2b47da, which holds origin/main b7f73f4b7f (still the head of main at the end).

| Step | Result |
| --- | --- |
| 1 fmt, 2 doc, 3 clippy | pass |
| 4 `cargo test --locked --no-fail-fast` | 6715 passed, 0 failed, 1 ignored (no `#[ignore]` was added here); `wheeled_sync` and `vehicle_cosim_wheeled` pass |
| 5 clippy wasm, 6 runtime package and check | pass |
| 7 "Prepare standalone package" | pass, in two parts, see below |
| 8 check-portable.sh | pass |
| Also: web/test.mjs, boundary fuzz, the Wasm replays of the lane, parity, grains, YAML replays, Python bindings | pass |

Step 7 first ended with code 2 at its last command, `cmp ../target/wasm.bin ../target/replay.bin`: the workflow makes
`target/wasm.bin` in the earlier step "Verify native and WebAssembly checkpoint exchange", which is not in the gate list.
Every command before it had passed. After the checkpoint step, `resume.mjs` and `cmp` pass. No source changed.

Not run: the C# binding (no `dotnet` here), the browser, WebGPU and WebRTC jobs of the workflow.

The gate leaves 183 untracked outputs (bin, csv, vtk, ppm, pgm) in the root of the clone. No tracked file differs.

## Changes in rust/src/physics.rs

- Body: field `user_data` set in `Body::new`, kept in `snapshot`, dropped in `clone`.
- System: fields `load_functions` and `contact_hooks` with their initial values.
- `set_custom_contacts`: the limit is `contact_hooks::MAX_CUSTOM_CONTACTS`; the materials of the old list are dropped.
- `apply_contacts`: counts the contacts and takes the composite material of each.
- `implicit_stiffness`: calls `add_stiff_contacts`.
- `step_selected`: calls `apply_body_loads`, `compose_contacts` and `commit_contact_hooks`; one field in `ContactStep`.
- `System::new`: the two fields. No other function of the file changes.
- `mod` and `pub use` lines. These functions are also changed by other lanes: expect conflicts in `step_selected`.

## Files outside the lane that changed

- `collision.rs` (`pub(crate) mod archive`), `collision/archive.rs` (shares the material and shape code), `geometry/archive.rs`.
- `hexa.rs` (one re-export line), `joints.rs` (`ContactStep`, `project_stiff`), `joints/implicit.rs` (`has_kr`, `add_mass`),
  `tdpf/added_mass.rs` (`set_frame`, `coefficients`), `multicore_contact/contacts.rs` (the callback is shared).
- `physics/{applied,body_frame,matrices,checkpoint}.rs`, `wasm.rs`, `wasm/{assembly,collision_model,links,function_law,
  multicore_hooks}.rs`, `web/chrono.mjs` (`functionLawFactory`), `web/loads.mjs`.
- `joints/contact.rs`: `append` uses the new `rebound` and `compliance_scale`; `angular_row` and `torque_row` are `pub(crate)`.
- Audits: ChContactForcePhysicalSMC.h (one row) and ChSystemSMC.h (`SetContactStiff`, `IsContactStiff`).

## What remains

No row of the 28 headers is open. These limits stay, with the reason where there is one; the numbers are bounds on the size of an input:

- Only the linearized implicit Euler step takes a hydrodynamic load; its added mass joins the
  matrix of that step alone. The other steppers refuse it. At most 64 bodies per load.
- `NodeLoad` evaluates at a state: a `System` holds no FEA node to step.
- At most 4096 contacts per container and 8192 in all, 256 contact objects, vectors of 2^20 values.
- A cloud archive has at most 2 MiB, about 3100 spheres. Clouds in Wasm have spheres only.
- In JavaScript the modulation functions are the 13 classes of `functionLaws()`, at most 256, not a callback.

## Defects and duplicates for other lanes

- `rust/src/joints/contact.rs:217` (`point_velocity`) and `rust/src/physics.rs:1771` (`System::mesh_state`). Input: a fixed body
  with a stored speed (0.5, 0, 0) m/s and no rotation. Result: (0, 0, 0). Right result: (0.5, 0, 0), as
  `ChBody::GetContactPointSpeed` gives it (ChBody.cpp:732-735) for the bounce term of the contact.
- Duplicates, no wrong result: loader loops that `loads/loader.rs` could replace: `element_load.rs`, `hexa.rs:613` (`gravity_forces`), `hexa/face.rs:75`
  (`pressure_forces`), `fea/elements/generic.rs`, `fea/step.rs:304` (`pressure_load`), `field/heat.rs`.
- `ancf_core/mesh/loads.rs:260-296`: a second copy of the node-to-body spring and bushing formulas.
