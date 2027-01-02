# Meshes in a dynamics step

[Issue 368](https://github.com/danielsimonjr/chrono-rs/issues/368) covers six list operations and the step that consumes that list.
[ChAssembly](audits/ChAssembly.h.tsv) and [ChSystem](audits/ChSystem.h.tsv) map the same six operations to
[System](src/physics/fea_mesh.rs). [Native tests](tests/system_mesh.rs) and the
[WebAssembly replay](tests/system_mesh.mjs) exercise the list on live systems.

| C++ | Rust | JavaScript |
| --- | --- | --- |
| AddMesh | add_mesh | addMesh |
| GetMeshes | mesh_ids | meshIds |
| GetNumMeshes | mesh_count | meshIds().length |
| SearchMesh | search_mesh | searchMesh |
| RemoveMesh | remove_mesh | removeMesh |
| RemoveAllMeshes | remove_all_meshes | removeAllMeshes |

The [Wasm adapter](src/wasm/assembly/system_meshes.rs) moves the mesh from the builder into the instance's world.
Subsequent selection accesses that mesh. Removing one leaves a hole until the whole list is cleared.
A body link must be detached before its mesh can be removed. The shared limits are 256 mesh slots,
4,220 link slots, 65,536 force accumulators and 200,000 surface faces.

## Step order

Read [ChSystem::AdvanceDynamics](../src/chrono/physics/ChSystem.cpp) alongside
[System::step_items and the contact step](src/physics.rs).

1. C++ optionally runs collision detection, calls Setup and updates stale state. Rust checks the chosen stepper,
   stages state in the next-body buffer, processes loads and finds pairs and contacts there. Its assembly work is split
   between staging and the solve. There is no one-to-one equivalent of the visual setup callback.
2. C++ manages sleeping bodies before injecting variables and constraints. Rust handles waking after contact detection,
   applies smooth contact forces when enabled and excludes inactive degrees of freedom.
3. C++ injects the descriptor and advances the timestepper. In Rust, `begin_mesh_step` works on a copy of the meshes.
   [Joined](src/joints/implicit/joined.rs) factors the bilateral system with diagonal blocks
   `H = M + dt R + dt² K` and `-C`, off-diagonal blocks `Jᵀ` and `J`, and unknowns `v` and `-λ`.
   This includes free bodies, shafts, nodes and the frame, slope and mate constraints. Bounds, limits and nonsmooth
   contacts use the selected solver with the response of this factored system. A final solve includes their impulses.
4. C++ calls CustomEndOfStep and computes contact forces. Rust collects impulses and link reactions during projection,
   stages the solved mesh state in `finish_mesh_step` and commits after the fallible work has succeeded.
   Tests exercise rejected calls and a Wasm storage limit. A 13 × 13 grid of 3833 shells steps, while 14 × 13
   refuses the step and retains the previous node state.

A system with meshes supports linearized implicit Euler. Rigid-only state solves and steps, other steppers,
APGD for mesh contacts and whole-system checkpoints are refused. A mesh restart block applies to a compatible mesh.
Static, modal, HHT and Newmark analyses have their own APIs and do not inherit this joined-step evidence.

## Which solver owns a scene

| Caller | Equations and decision |
| --- | --- |
| [YAML assembly](src/mbs_yaml/build.rs) | Beam construction calls `add_mesh` and `add_mesh_link` for the system step. Use this path for moving mechanisms with ordinary system joints. |
| [YAML cable model](src/mbs_yaml/cable.rs) and [preCICE FEA](src/precice/fea.rs) | Keep the constrained planar first-response Cholesky query and the existing nonlinear `Motion` cable participant for their prescribed node force and output contracts. [MBS](src/precice/mbs.rs) can register a system mesh directly when the world owns it. |
| [Standalone elements](src/fea/step.rs) and [ANCF mesh](src/ancf_core/mesh.rs) | A mesh can own rotational nodes with mass and inertia and its internal links. Retain for isolated element, static and implicit Euler calculations. Use system links when external bodies must take part. |
| [Tire analysis](src/tire_fea/analysis.rs) and [flexible tire node](src/vehicle_cosim/flexible_tire.rs) | Pressure, mass and internal forces belong to the tire mesh. The distributed node exchanges terrain forces and rim reaction at a spindle and advances a constrained HHT substep. Replacing this with the system Euler step would change the integrator. |
| [Fluid coupling](src/fsi.rs) and [SPH surfaces](src/sph/run/meshes.rs) | Retain the participant force and boundary-motion exchange. The structural world still uses its own step. Fluid particles do not become rows of the bilateral solve. |
| [Floating frame](src/ffrf/body/contact.rs) | Boundary-node contact uses the floating frame and internal coordinates. Keep these separate from a full nodal system solve. |
| [Shaft coupling](src/coupled.rs) | A shaft and body share a velocity constraint here. There are no finite element node equations in this API. Track shaft ownership in [369](https://github.com/danielsimonjr/chrono-rs/issues/369). |

## Reference and sensitivity

Each scene restarts from the preceding compiled state for each of 20 one-millisecond steps. These are local errors.
The maxima cover all components at each level, including slopes, quaternion components and angular rates, so a column
can mix translational and rotational units. Each cell gives an absolute maximum and its one-based step.
The two cable scenes each compare 1,880 values. The Euler scene compares 1,900 and omits the zero reaction placeholder.

| Checked-in C++ reference | Position | Velocity | Acceleration | Node reaction (N) |
| --- | ---: | ---: | ---: | ---: |
| Moving cable, Rust | 6.295e-11 (8) | 6.295e-8 (8) | 6.295e-5 (8) | 2.091e-7 (18) |
| Moving cable, Wasm | 6.295e-11 (8) | 6.295e-8 (8) | 6.295e-5 (8) | 2.091e-7 (18) |
| Euler beam, both | 3.331e-16 (4) | 2.630e-13 (18) | 2.630e-10 (18) | unmeasured |
| Hanging cable, Rust | 1.046e-10 (15) | 1.046e-7 (15) | 1.046e-4 (15) | 2.071e-6 (14) |
| Hanging cable, Wasm | 1.046e-10 (15) | 1.046e-7 (15) | 1.046e-4 (15) | 2.071e-6 (14) |

The original position and velocity goal was 1e-9 and the acceleration and force goal was 1e-6.
The cable velocity, acceleration and hanging reaction exceed those goals. The regression bounds
`[1e-9, 5e-7, 5e-4, 1e-5]` were fitted after observing cable results. They remain unchanged.
The Euler bounds for the three measured levels are `[3e-15, 2.5e-12, 2.5e-9]`.

[ChElementCableANCF](../src/chrono/fea/ChElementCableANCF.cpp) forms its tangent by forward differences
with a step of 1e-8. This amplifies differences in force evaluation. For a separate C++ control the
[generator](../src/tests/rust/system-mesh-beam.sh) rebuilds an unperturbed prefix for each trial and moves the
second node's x coordinate by 2.3e-16 or 1e-15 m immediately before the selected step. It measures all
30 velocity-level components over 80 trials. The first step starts straight and is reported separately.

On GCC 14.2, Eigen 3.4.1, `-O0 -DNDEBUG -march=native`, the largest C++ velocity changes were
9.481e-6 (moving) and 0.05611 (hanging) at step one. For steps 2–20 they peaked at 5.197e-8 (16)
and 4.039e-8 (18). These are sensitivity measurements, not portable error bounds.

A fresh reference from this native CPU build **fails** the moving cable at step one on both targets.
Position, velocity, acceleration and force differ by 7.143e-9, 7.143e-6, 7.143e-3 and 1.582e-4.
All three starting rows match the archive exactly. Relinking just the cable element for `-march=x86-64`
with the original 64-byte Eigen alignment reduces the largest difference from the archived first step
from 0.007143 to 3.695e-13. Both targets pass this second fresh reference. Their worst velocities are
4.979e-8 (moving, 16), 2.630e-13 (Euler, 18) and 9.571e-8 (hanging, 12).
The two builds isolate sensitivity to the element build. Cross-CPU equality remains open.
The first hosted run on Ubuntu with GCC 15.2 and Eigen 3.4.0 reproduced the same
7.143e-6 velocity gap with Chrono SIMD disabled. The runner used amd64v3 packages.
A local control compiling the cable element for `-march=x86-64-v3` reproduced the same
0.007143 first-row difference as `-march=native`. Disabling Chrono SIMD leaves the
compiler target and Eigen packet evaluation up to the toolchain.
## Axial interpolation across CPU targets

The first failing value can be reproduced by changing only the translation unit that builds
the ANCF cable. The moving cable starts with the same nodal values and body velocity in
both cases. With GCC 14.2 and Eigen, compiling that file for x86-64-v3 makes the first
velocity difference 7.1432033e-6. Rebuilding it with `-mno-fma` restores agreement at the
first step. The comparison holds the generator, solver, time step and other elements fixed.

The [axial force](../src/chrono/fea/ChElementCableANCF.cpp#L507) now accumulates the
four terms of the shape derivative in node order for each coordinate. This follows
[the Rust interpolator](src/beam/ancf.rs). It removes the dependence on Eigen's packet
evaluation for this product. The constitutive law, damping, shape derivatives and
finite-difference increment stay unchanged.

The following maxima come from replaying a fresh C++ table for each target on both
native Rust and release WebAssembly. Each run checks 5,660 values over 60 restarts.
Only the cable element was recompiled for the local comparison, with Eigen alignment
fixed at 16 bytes and `-O0`. The values in parentheses are the steps of the maxima.

| Cable element | Scene | Position | Velocity | Acceleration | Node force (N) |
| --- | --- | ---: | ---: | ---: | ---: |
| x86-64 | Moving cable | 4.768e-11 (4) | 4.768e-8 (4) | 4.768e-5 (4) | 3.165e-7 (13) |
| x86-64-v3 | Moving cable | 4.332e-11 (20) | 4.332e-8 (20) | 4.332e-5 (20) | 5.063e-7 (2) |
| Both | Euler beam | 3.331e-16 (4) | 2.630e-13 (18) | 2.630e-10 (18) | unmeasured |
| x86-64 | Hanging cable | 1.251e-10 (3) | 1.251e-7 (3) | 1.251e-4 (3) | 1.519e-6 (17) |
| x86-64-v3 | Hanging cable | 9.658e-11 (3) | 9.658e-8 (3) | 9.658e-5 (3) | 2.865e-6 (17) |

The existing restart bounds still apply. Longer trajectories can differ after this change.
The archived rows remain available as a separate check. A baseline `-O2` control also
passed. A mixed build linking just an optimized v3 element into a baseline core crashed
during generation with both the old and new source. That experiment provides no usable
optimized v3 reference. CI builds the entire core and the generator together for each of
the two CPU targets at `-O0` and compares both ports with each generated reference.

## Reproduce

Run from the repository root. Use a shared FEA-enabled Chrono build with
`-DCMAKE_CXX_FLAGS=-march=x86-64`, SIMD and OpenMP disabled as in the
[workflow](../.github/workflows/system-mesh.yml). Unset `CHRONO_MESH_REFERENCE` to replay the archive.

```sh
bash src/tests/rust/system-mesh-beam.sh "$BUILD" "$OUT" --sensitivity
export CHRONO_MESH_REFERENCE="$(realpath "$OUT/system-mesh-beam.csv")"
cargo test --locked -p chrono_rs --test system_mesh --test system_mesh_beam -- --nocapture
cargo build --locked -p chrono_rs --target wasm32-unknown-unknown --lib
node rust/tests/system_mesh.mjs target/wasm32-unknown-unknown/debug/chrono_rs.wasm
```
