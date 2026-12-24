# Report of the lane stack-green

Branch: `rust-stack-green`, start commit 9d484bc4 (head of port-chain at the start).

- Last pushed commit: 3af0c0b6.
- The first five commits are in port-chain already (234cf2c4 "Merge the stack-green repairs into rust-stack-fix").
- The branch was then fast-forwarded to the newest port-chain (bcfb4608). 3af0c0b6 repairs a merge error that this gate found there.

Commits of the lane:

- bb24773f Refuse zero sizes when a solid is read from its archive
- 21d56b2e Package the tracked vehicle meshes and the coarse HMMWV tire mesh
- b9ab7078 Step the FEATerrain mesh as compiled when the terrain replays the compiled class
- 44cb2b20 Record the mixed material DEM scene with the float restitution factor
- da917ed9 State that the FEATerrain compiled switch also selects the compiled mesh step
- (fast-forward to origin/port-chain bcfb4608)
- 3af0c0b6 Solve the driveline lock replay with ChSolverBB after the merge of both repairs

## The six failures

### 1. gpu, `cargo test --test dem`, native_results_match_the_browser: "mixed material"

- Cause: 8cd6f370 "Port the float restitution factor and ChDemUtilities.h helpers of DEM" (lane dem-rest). It reached the stack through the merge f646250b. Found with `git bisect` on a device-free copy of the comparison: over the first-parent merges, then inside the merged side (d382ac0e..b3db9f11).
- What changed: since 8cd6f370 the damping factor beta of the material-based law is computed in float, as ChDemSMC.cuh and ChDemBoundaryConditions.cuh compute it. dem-browser.csv was not recorded again. The f64 CPU result of the mixed material scene therefore moved by 2.3440e-6 from the recorded Wasm row (bound 1e-11). No GPU is involved.
- Which side is right: the compiled C++. `bash src/tests/rust/dem-restitution.sh` with the reference build in /tmp/ref writes a table byte-identical to rust/tests/dem-restitution.csv, so the float beta of the CPU solver is right and the recorded rows were stale.
- Repair (44cb2b20): both rows of the "mixed material" scene are recorded again with the generator that the test names, `node rust/gpu/tests/dem-browser.cjs RUNTIME` (Chromium 159, SwiftShader). The other six rows are kept. Recorded again, they differ only by browser noise: bed webgpu 3.1e-6, sphere webgpu 2.8e-4, both inside their bounds.
- The comparison of the f64 CPU solver with the recorded Wasm rows needs no device. It is now its own test, `cpu_results_match_the_recorded_wasm_rows`, so a job without an adapter finds such a change too.
- Result lines:
  - `cpu_results_match_the_recorded_wasm_rows`: bed, sphere, mixed and mixed material all 0.0e0 from the recorded Wasm row.
  - With an adapter (`VK_ICD_FILENAMES` set to the SwiftShader Vulkan ICD of the Playwright Chromium, `CHRONO_GPU_REQUIRED=1`), `native_results_match_the_browser` passes:

    | scene | motion | loads |
    |---|---|---|
    | bed | 3.1e-6 | 0.0e0 |
    | sphere | 3.6e-7 | 2.8e-4 |
    | mixed | 0.0e0 | 0.0e0 |
    | mixed material | 0.0e0 | 0.0e0 |

  - `cargo test --locked --test dem` of rust/gpu: 22 passed. That run used SwiftShader. Without a device the device tests return early.

### 2. test and portable, `--test driveline_locks`, locks_and_torques_match_cpp: variant 3, step 125

- Cause: f6a81fbd "Make a new System a ChSystemNSC with ChronoPsor" (lane core-system). A new System now takes ChronoPsor with 50 sweeps. The bounds of the lock bench had been measured with the converged Psor solver.
- Repair: already in the start commit, 0aa5b60b "Return zero spindle torques before the driveline links are solved" (lane wheeled-powertrain) selects `Solver::Psor` in the bench.
- Proof:
  - With that one line removed, the test gives exactly the numbers of CI: "variant 3, step 125: 0.6757436017360973 0.6757449905130596".
  - With the line in place it passes: variant 3, speed 9.3e-11, torque 6.21e-8.
  - `node rust/tests/driveline_locks.mjs`: ok, speed 1.0974687825182627e-10, torque 6.21035383119306e-8.
- This lane made no commit for failure 2 at the start commit.
- At the newest port-chain it came back as a merge error. Two lanes had repaired it differently:
  - 0aa5b60b selects Psor and keeps the bounds of 1e-9 rad/s and 1e-6 N m.
  - e8062347 (motors-fix2) selects ChSolverBB, the solver of driveline-locks.sh, and tightens the bounds to 1e-11 rad/s and 2e-9 N m.
  - The merge kept the Psor line together with the tight bounds, so variant 0, step 0 failed with 6.16e-11 rad/s.
- Repair 3af0c0b6: the replay and its Wasm twin select ChSolverBB again. Result: variant 3, speed 1.2506e-12 and torque 2.2467e-10, natively and through Wasm (`driveline_locks.mjs: ok`).

### 3. `--test terrain_fea`, fea_terrain_matches_the_compiled_class: step 0.1996032962075583 against 0.19955958947615884

- Cause: fc3df815 "Damp once by default in the linearized step of the mesh" (lane fea-step3).
  - It made the ANCF mesh take the documented linearized Euler step by default.
  - It set the compiled step (the one that damps twice) in each replay against Chrono.
  - FEATerrain (81554967) had been ported beside it, 25 minutes earlier. Its replay kept the default, so the elastic steps moved by 4.4e-5 m.
- Found from the history of `step_chrono_implicit`, not by `git bisect`.
- Repair (b9ab7078):
  - `FeaTerrain::set_compiled_quirks` now also sets `Mesh::set_compiled_quirks` on the mesh that the terrain holds and on each mesh that `initialize` builds. Through Wasm this goes via `fea_terrain_options`.
  - A new test, `compiled_quirks_reach_the_mesh`, covers the switch before and after Initialize and switching it off.
  - The README text says so (da917ed9).
- Result lines: `cargo test --test terrain_fea` 5 passed; `node rust/tests/terrain_fea.mjs`: ok, largest error 1.524e-14, memory 64.4 MiB.

### 4. `--test rounded_solids`: a zero dimension was accepted

- Cause: bf60fff2 "Keep zero sizes of the solid collision shapes" (lane collision-rest).
  - The shared geometry archive reader (`AnyGeometry::read`) now builds solids with the crate-internal `sized` constructors, which accept zero sizes.
  - The solid readers `RoundedBox::from_archive`, `RoundedCylinder::from_archive`, `Cone::from_archive` and `Ellipsoid::from_archive` passed those values through. The public constructors still require positive sizes, as that commit intended.
- Repair (bb24773f): the four solid readers check the parsed sizes with the public constructors. The collision shape archives keep zero sizes (collision_shapes `zero_sizes_are_kept` still passes).
- The failing test came first: quadric_solids now also rejects a zero cone radius and a zero ellipsoid axis.
- Result lines:
  - rounded_solids 2 passed, quadric_solids 2 passed, collision_shapes passes, `cargo test --lib geometry::` 188 passed.
  - `node rust/tests/rounded_solids.mjs`: 56 C++ records, peak relative difference 4.4e-16.
  - `node rust/tests/quadric_solids.mjs`: ok.

### 5. portable, rust/tests/tire_queries.rs:37: file not found

- Cause: 2ff25866 "Port the tire queries, step size and supplied wheel force" (lane vehicle-rest). Its test opens data/vehicle/hmmwv/hmmwv_tire_coarse.obj, through HMMWV_RigidMeshTire_Coarse.json, and rust/package-source.sh did not hold that file.
- Repair (21d56b2e): the file was added to package-source.sh and to both `paths` lists of rust.yml.
- I found the opened files with `strace` on the test binaries.
- The four files named in the lead's check (hmmwv_rim.obj, hmmwv_tire_left.obj, hmmwv_tire_right.obj, textures/bluewhite.png) are only names in tire_visual.rs and assets_material.rs; no test opens them. They stay out of the package.

### 6. portable, models_tracked_wrapper.rs:399 and models_tracked_visual.rs:170

- Cause: a2def0f9 and 37fd031b (lane models-tracked) open the M113 and Marder meshes. cdc1f733 added those files to the `paths` lists of rust.yml but not to rust/package-source.sh.
- Repair (21d56b2e): 'data/vehicle/M113/meshes/*.obj' and 'data/vehicle/Marder/*.obj' were added to package-source.sh. This adds 2 MB to the package.
- data/vehicle/Marder/Sprocket_R.obj is probed but does not exist in the repository. The C++ names it, and other_classes_have_no_visuals asserts that it is missing. This is not a defect.
- Result (the portable job run in full: package, extract, check-portable.sh, `cargo test --locked --offline --no-fail-fast`):
  - check-portable.sh exit 0.
  - Only `vehicle_cosim_wheeled` fails (known, motors-fix2).
  - tire_queries 5 passed, models_tracked_wrapper 7 passed, models_tracked_visual 5 passed.

## Gates (Linux, Rust 1.100.0)

The first list below ran at da917ed9. At 3af0c0b6, the newest port-chain plus the driveline repair, these ran:

- fmt, both clippy runs, doc, check-parity, check-portable.sh, web/test.mjs and boundary_fuzz.mjs (0 defects): all exit 0.
- Prepare standalone package: all exit 0.
  - test.mjs passed.
  - integrators 5.0e-13, platen 4.97e-13, chamber 5.0e-13.
- rust/gpu `cpu_results_match_the_recorded_wasm_rows`: 0.0e0 for all four scenes.
- driveline_locks native and Wasm: ok.

Results at da917ed9:


- `cargo test --locked --no-fail-fast`: only `--test vehicle_cosim_wheeled` fails, in the_node_runs_as_the_compiled_node_through_its_messages (known, motors-fix2). `wheeled_sync` passed on this machine.
- `cargo fmt --check`, `cargo clippy --locked --all-targets -- -D warnings`, `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings`, `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps`: all exit 0.
- `node rust/check-parity.mjs`: passes. 8590 open rows before and after; this lane changed no audit row.
- `bash rust/check-portable.sh`: exit 0.
- `node rust/web/test.mjs`: passed. `node rust/tests/boundary_fuzz.mjs`: 0 defects.
- Prepare standalone package: every command run into /tmp/lane/dist1 so that the clone stays clean. All exit 0.
  - test.mjs: WebAssembly simulation checks passed.
  - integrators: 41 samples, 5.0e-13.
  - platen: 41 samples, 4.97e-13.
  - chamber: 41 samples, 5.0e-13.
- Other steps of the test job:
  - Python bindings test_pendulum.py and test_mesh.py: exit 0.
  - checkpoint save/verify, grains, parser_mbs_yaml, parser_fluid_yaml, sph_yaml: all exit 0.
  - net_relay builds.
- `sh rust/check-wasm.sh` (runtime package of da917ed9). Every suite was run, also those after the first failure. Two fail:
  - `vehicle_cosim_wheeled.mjs` (case 1: speed error 0.0286 above 0.013): the Wasm twin of the known motors-fix2 test.
  - `vehicle_cosim_granular_omp.mjs`: see "Open" below.
  - All other suites pass.
- gpu job (rust/gpu): fmt, clippy all targets, doc, `node shaders.mjs` and `cargo test --locked` exit 0. With the SwiftShader Vulkan ICD, `--test dem` passed with a device.
- net job (rust/net): fmt, doc, clippy, `cargo test --locked` and the net_peer build exit 0.
- Not run:
  - the C# binding step (no dotnet in the image);
  - the browser job scripts (runtime-browser.cjs and the others);
  - the macOS and Windows gpu jobs.
- Last gate: `cargo test --locked --no-fail-fast` at the newest port-chain bcfb4608 (in a worktree). Two targets failed:
  - `driveline_locks`: the merge error, repaired in 3af0c0b6.
  - `wheeled_relocate` (relocation_matches_the_compiled_vehicle): the item that LEAD.md gives to motors-fix3.
  - `vehicle_cosim_wheeled` and `wheeled_sync` pass there natively.
  - The Wasm twin `vehicle_cosim_wheeled.mjs` still fails at 3af0c0b6: "case 1 before braking: omega error 0.377 above 0.21" (motors-fix2 / review-models-cars1).
  - `vehicle_cosim_granular_omp.mjs` still fails with the same numbers (see Open).

## Open

### vehicle_cosim_granular_omp.mjs:271 fails at the start commit too

The failure: `OneStep: 57933824 bytes, then 59703296,...`. The bed grows by 1,769,472 bytes, where the bound is 1 MiB.

Why CI did not show it: `check-wasm.sh` runs after `cargo test` in the test job, and that step failed first (failure 2).

Mechanism, measured:

- `granular_omp_open` (rust/src/wasm/vehicle_cosim_granular.rs:71) builds the new bed while the old bed still exists, so that a refused reopen keeps the bed.
- The growth comes at the second successful reopen. Memory after the reopen and after settle:

  | reopen | after reopen (bytes) | after settle (bytes) |
  |---|---|---|
  | 1 | 57933824 | 57933824 |
  | 2 | 59703296 | 59703296 |

  From then on it stays constant: no leak.
- Dropping the old bed before `construct` gives zero growth over all five reopens. This is a scratch build that breaks the refusal rule.
- Removing the arrays that 1e08734e keeps after a step (`applied`, `violation`) does not remove the growth: it moves to the fifth reopen.
- So the cause is the fragmentation of two coexisting beds, not one commit.

I did not raise the bound and did not change the code. The files belong to the open lanes cosim5 and multicore-rest. Listed below.

## Defects for other lanes

- cosim5:
  - Where: rust/src/wasm/vehicle_cosim_granular.rs:71 `granular_omp_open` and rust/tests/vehicle_cosim_granular_omp.mjs:271.
  - Input: the loop of the test, with reopen(sized(4, 1.6, "OneStep")) five times.
  - Expected: memory within 1 MiB of the first bed. Measured: +1.69 MiB from the second reopen on.
  - Options: build the new bed in place after a check that cannot fail later, or reserve the exact capacities in `GranularOmpTerrain::construct` (the counts are known), so that two beds fit the freed blocks.
- multicore-rest:
  - Where: rust/src/multicore_contact/system.rs:2409 `add_shapes`. It clones the whole CollisionSystem and the material list for every `add_body` (NSC :625 and SMC :1887), which is quadratic in the body count.
  - Input: the 8,000-particle granular bed above. Construction plus the loop takes 4.4 s; adding in place takes 0.9 s, with identical results.
  - Why in place is safe: `CollisionSystem::add` checks every shape before it pushes one and stores one shape per instance or per face, so it needs no copy.
  - A tested patch is ready. It is not committed because the file belongs to that lane.
    - /tmp/lane/add_shapes.patch holds the in-place version.
    - /tmp/lane/multicore_measures.rs.withtest holds the regression test `a_refused_body_adds_no_shape_or_material`, for NSC and SMC. A material extended before the refusal check makes it fail.
    - These files exist only on this machine.
- motors-fix2 (known, not this lane):
  - At the start commit: vehicle_cosim_wheeled.rs, the_node_runs_as_the_compiled_node_through_its_messages, and its Wasm twin vehicle_cosim_wheeled.mjs (case 1, speed error 0.0286 above 0.013).
  - At bcfb4608 the native test passes, but vehicle_cosim_wheeled.mjs fails: case 1 before braking, omega error 0.3775 above 0.21.
- motors-fix3: wheeled_relocate at bcfb4608 (already in LEAD.md).

## Reused, removed, new

- Reused:
  - the public solid constructors as the check of the archive readers;
  - `Mesh::set_compiled_quirks` of fc3df815;
  - the generator dem-browser.cjs;
  - the existing package lists.
- Removed: nothing.
- New:
  - the device-free test `cpu_results_match_the_recorded_wasm_rows`;
  - the test `compiled_quirks_reach_the_mesh`;
  - two rejection lines in quadric_solids.rs.

## Notes on the brief

- The crate manifest has no `include` list. Package membership is rust/package-source.sh plus the `paths` lists of rust.yml.
- `native_results_match_the_browser` returned early without an adapter, so CI lanes without a GPU never saw failure 1. The new device-free test closes that gap.
- Scratch left outside the clone: the worktree /tmp/lane/wt (git worktree, detached) and the build folders under /tmp/lane. rust/net/target from the net run was moved to /tmp/lane/net-target. The clone is clean.

## Appendix: the add_shapes patch for multicore-rest (not committed)

```diff
diff --git a/rust/src/multicore_contact/system.rs b/rust/src/multicore_contact/system.rs
index c9e4edc6..f6950495 100644
--- a/rust/src/multicore_contact/system.rs
+++ b/rust/src/multicore_contact/system.rs
@@ -631,15 +631,13 @@ impl SystemNsc {
         if index >= MAX_BODIES || shapes.iter().any(|(_, m)| !m.valid()) {
             return None;
         }
-        let (collision, materials) = add_shapes(
-            &self.collision,
-            &self.materials,
+        add_shapes(
+            &mut self.collision,
+            &mut self.materials,
             index,
             (FAMILY, MASK),
             shapes,
         )?;
-        self.collision = collision;
-        self.materials = materials;
         self.bodies.push(body);
         Some(index)
     }
@@ -1895,15 +1893,13 @@ impl SystemSmc {
         if index >= MAX_BODIES || shapes.iter().any(|(_, m)| !m.valid()) {
             return None;
         }
-        let (collision, materials) = add_shapes(
-            &self.collision,
-            &self.materials,
+        add_shapes(
+            &mut self.collision,
+            &mut self.materials,
             index,
             (family, mask),
             shapes,
         )?;
-        self.collision = collision;
-        self.materials = materials;
         self.bodies.push(body);
         Some(index)
     }
@@ -2407,29 +2403,28 @@ fn bilaterals_valid(rows: &[BilateralRow], bodies: usize) -> bool {
 // The collision shapes of body `index` with one material per stored shape:
 // a mesh stores one shape per face, all with the material of the mesh.
 fn add_shapes<M: Copy>(
-    collision: &CollisionSystem,
-    materials: &[M],
+    collision: &mut CollisionSystem,
+    materials: &mut Vec<M>,
     index: usize,
     group: (i16, i16),
     shapes: &[(ShapeInstance, M)],
-) -> Option<(CollisionSystem, Vec<M>)> {
-    let mut collision = collision.clone();
+) -> Option<()> {
+    // CollisionSystem::add checks every shape before it stores one, so a
+    // refusal changes nothing, and it stores one shape per instance or one
+    // per face of a mesh, as the materials are repeated here. Adding in
+    // place keeps the construction of a large system linear.
     let instances: Vec<ShapeInstance> = shapes.iter().map(|(s, _)| s.clone()).collect();
-    let first = if instances.is_empty() {
-        collision.shapes().len()
-    } else {
-        collision.add(index, group.0, group.1, &instances)?
-    };
-    let stored = collision.shapes().len() - first;
-    let mut out = materials.to_vec();
+    if !instances.is_empty() {
+        collision.add(index, group.0, group.1, &instances)?;
+    }
     for (shape, material) in shapes {
         let count = match &shape.shape {
             ModelShape::TriangleMesh(faces) => faces.len(),
             _ => 1,
         };
-        out.extend(std::iter::repeat_n(*material, count));
+        materials.extend(std::iter::repeat_n(*material, count));
     }
-    (out.len() == materials.len() + stored).then_some((collision, out))
+    Some(())
 }
 
 // UpdateRigidBodies: v from VariablesQbLoadSpeed, hf from
```
