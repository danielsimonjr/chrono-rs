READY: 6b6bf0d2773d6e29ba6e9567d03fecef0f598807

# Lane fsi-rest2: src/chrono_fsi

Open audit rows of src/chrono_fsi: 179 before, 0 after (533 entries). One row is newly "n/a" by the lead's decision
(ChFsiFluidSystemTDPF.h:92, SetDiagnosticsOutputDir). The second coupling implementation is removed.

"0 open" counts the 30 audited files only. These files of src/chrono_fsi have no audit, so their declarations are not
counted; many of their functions are ported, but nobody has compared them line by line:

- 15 .cuh: SphCustomMath, SphBceManager, SphCollisionSystem, SphDataManager, SphFluidDynamics, SphForce, SphForceISPH,
  SphForceWCSPH, SphFsiInterface, SphMarkerType, SphParticleRelocator, SphUtilsDevice, SphUtilsLogging, SphUtilsPrint,
  SphUtilsTypeConvert
- 7 .cu: SphDataManager, SphForce, SphFsiInterface, SphGeneral, SphParticleRelocator, SphUtilsDevice, SphUtilsPrint
- 2 .h: ChSphVisualizationVSG, ChTdpfVisualizationVSG

## Classes ported

Errors are the largest of the replay: relative for sph-run, sph-fea-run, sph-problem and sph-wavetank, else as the test
file declares them.

| Fixture | Rows | Content | Native | Wasm |
| --- | ---: | --- | ---: | ---: |
| fsi-benchmark | 35 | ChFsiBenchmarkTest, ChFsiBenchmarkFixture | 0 | 0 |
| fsi-interface | 611 | ChFsiInterface, ChFsiInterfaceSPH, FsiBody, FsiMesh1D/2D, states, forces, node directions | 3.8e-13 | 3.8e-13 |
| fsi-coupling | 378 | ChFsiSystem::DoStepDynamics with the interface (existing table) | 4.7e-12 | 4.7e-12 |
| sph-output | 354 | SphUtilsPrint files, marker getters, type definitions | exact text | exact text |
| sph-parts | 7355 | Single functions of SphForceISPH.cu, SphGeneral.cuh/.cu and SphForceWCSPH.cu | 4.7e-15 | 4.7e-15 |
| sph-wavetank | 20563 | ChFsiProblemWavetank, body meshes, FEA surfaces of ChFsiProblemSPH | 7.8e-16 position, 1.6e-14 velocity | 2.2e-16 |
| sph-problem | 11836 | Cartesian and cylindrical problems (existing table) | 0 | 1.1e-16 |
| sph-fea-run | 10678 | The SPH step with cables and shells, explicit and implicit | 9.6e-14 | 1.2e-11 |
| sph-run | 63889 | The SPH step (existing table) | 7.3e-13 | 7.3e-13 |
| sph-shifting | 2399 | + ReCalcDensityD_F1 with its denominator (399 new rows; the 2000 older rows are unchanged) | 8.4e-16 | 8.4e-16 |

ChFsiSystemSPH::AddRigidBody with explicit markers has no compiled table of its own: its test compares markers in a
frame with the same markers in body axes, whose steps replay the compiled cases.

One tolerance is wider in Wasm only: the pressure of the FEA cases has an absolute slack of c^2 2^-43 (about 2.3e-10 Pa).
The case with 1.2e-11 has a pressure of -18.9 Pa, which the Tait law forms as a difference of two numbers near 2.9e5 Pa.
That a different `pow` in Wasm causes it is an inference; I did not measure it. Native keeps 1e-11.

## C++ defects

The default follows the documentation; `compiled_quirks` gives the compiled result where the port has a counterpart.

1. SphParticleRelocator.cu:64, :146: pcEvSv is not reset (recorded in the brief).
2. SphFluidDynamics.cu:139-148 with SphForceWCSPH.cu:1293, :1362: RK2 takes the strain rate of the previous step (recorded in the brief).
3. SphUtilsPrint.cu:47, :73: SaveFileCFD has no CFD_FULL case; :55 writes 16 names over 12 values and a trailing ", ";
   :258 SaveFileCRM writes an empty file at CFD_FULL. The file names feaBCE and flexBCE differ, and one static frame counter is shared.
4. SphForceISPH.cu:905-930, :1122: BICGSTAB and GMRES can be selected, but no solver is created: null dereference.
5. SphForceISPH.cu:142: BCE_Vel_Acc swaps the node weights on 1-D meshes (any marker off the middle of a segment; case 25).
6. SphForceISPH.cu:831: the shifting adds the particle itself at the replaced distance, a drift along +X.
7. SphGeneral.cu:123: calc_A_tensor writes 27 values at stride 9; calc_L_tensor reads stride 27 (:158).
8. SphGeneral.cu:654: UpdateDensity multiplies the density rate by the volume V_j.
9. SphForceWCSPH.cu:352, :414: CubicSolve returns zeros for valid cubics, e.g. (x+1)(x+2)(x+4); a zero discriminant with
   r < 0 mirrors the roots, e.g. coefficients 1, 4, 5, 2. :432: CubicEigen is regularised and forces x to 1.
10. SphFluidDynamics.cu:1099: ReCalcDensityD_F1 drops the normalization that its comment names, and with fewer than 3
    cells on a periodic axis it counts cells again. No step launches it.
11. ChFsiInterface.cpp:226: the generic LoadSolidForces never stores fsi_force and fsi_torque, so the getters return zero;
    :364, :402: averaged node directions are not unit vectors.
12. FsiMeshState::has_node_directions is uninitialized unless the mode is AVERAGE.
13. ChFsiProblemSPH.cpp:1253-1254: the lateral periodic domain of the wave tank is two rows short. The demos use half a
    cell outside (demo_FSI-SPH_DamBreak.cpp:148-149, Flexible_Cable:249-250, Poiseuille:115-116).
14. ChFsiProblemSPH.cpp, about :445 and :487-506: ProcessBody and ProcessBodyMesh use the center-of-mass frame, while
    CreateRigidBodyBce uses the reference frame (ChFsiFluidSystemSPH.cpp:1221). Wrong for a ChBodyAuxRef with an offset center.
    ChFsiSystemSPH.cpp:66-68, AddRigidBody with explicit markers, has the reverse mix: it stores the coordinates relative
    to the reference frame, while CreateRigidBodyBce stores them relative to the center of mass (ChFsiFluidSystemSPH.cpp:1224-1227).
    The markers then move by the offset of the center at the first update. Found by reading, not by a compiled run. The port
    takes the frame relative to the center of mass.
15. ChFsiBenchmark.h:53: ResetTimers adds the step timer of the coupling once instead of per step (case 0, batch 0: 0.005398 s).
16. data/yaml/fsi/wave_tank/sph_solver.yaml: `shifting_method: DIFUSSION` is a typo that ChParserSphYAML.cpp:938-953 reads as XSPH.
17. ChFsiFluidSystemSPH.cpp, CreateFeaMesh1DBce: with EXACT node directions `dir` stays empty while use_node_directions is
    true: an out-of-range read. The port places the markers as for NONE until states with directions arrive.

Observations: ProcessBodyMesh on a cylindrical grid often throws "NOT watertight" for a closed mesh (15 of 24 placements;
the port returns the same error). The compiled implicit step is unstable with moving boundary markers (case 13: 613 m/s
after 3 steps; case 25: 39 m/s); the port replays it.

## Defects for other lanes

- FEA lane: ChContactSurfaceMesh::AddFacesFromBoundary winds the boundary faces of a positive tetrahedron inward, e.g.
  nodes (0,0,1), (1,0,1), (0,1,1), (0,0,2). The right result is outward normals. Rows ChContactSurfaceMesh.h:661, :678.
- rust/src/mbs_yaml: `BodyGeometry::has_collision` is private to rust/src/fsi/interface.rs for now, and cones are missing;
  `sph_system` does not take the mesh shapes of an FSI body.

## Removed: the second coupling

`fluid::Fluid`, `fsi::Coupling`, `flex::Coupling`, their JavaScript factories (`createFluid`,
`createCoupledSystem`, `createFlexibleSystem`), the exports `fluid_*`, `coupled_*`, `flex_*`, `attach_marker`, `attach_shape` and `seed_fluid`, and their
tests, demos and README sections. `FsiSystem` with `sph::run` is the one implementation.

What this gives up: there is no single factory that couples a shell to a fluid. The caller steps the FEA mesh and
exchanges node states and forces (`FsiSystem::set_nodes`, `node_forces`). The tests of the old solver against
fluid-piston.csv and fluid-tank.csv are gone with it; the wave maker is covered by sph-wavetank.

Rewritten: rust/web/periodic.mjs and rust/examples/periodic.rs drive `sph::run` between two walls (native against Wasm 4.8e-13).
rust/check-portable.sh runs one periodic SPH step. The DEM limit test of fluid_limits.mjs moved to rust/tests/particles.mjs.

Files outside the lane that this removal changed: rust/web/test.mjs, rust/tests/hertz.mjs, rust/tests/particles.mjs,
rust/src/neighbors.rs (the unused `current_pairs`), rust/src/wasm/shell.rs, rust/src/wasm/points.rs,
rust/audits/ChUtilsSamplers.h.tsv, .github/workflows/rust.yml and rust/check-portable.sh.

The message of merge c04a8cdc9 has git's "# Conflicts" lines after its trailer; amending is not allowed.

## Files for the lead to delete

- rust/src/flex.rs, rust/src/fluid.rs, rust/src/wasm/fluid.rs
- rust/src/fluid/consistency.rs, density.rs, piston.rs, shifting.rs, timestep.rs
- rust/examples/fluid.rs, density.rs, shifting.rs, consistency.rs (each holds an empty `main`)
- rust/web/fluid.mjs, density.mjs, shifting.mjs, consistency.mjs
- rust/tests/fluid_consistency, fluid_density, fluid_piston, fluid_shifting, fluid_tank (.rs and .mjs), fluid_periodic.rs,
  fluid_limits.mjs, fluid_options.mjs
- With content but without a test: rust/tests/fluid-piston.csv, rust/tests/fluid-tank.csv, src/tests/rust/fluid-piston.sh,
  src/tests/rust/fluid-tank.cpp. Delete them together with their two lines in src/tests/rust/regen-map.tsv.

## What remains

- Active domains with the implicit step, or with a proximity search that skips steps: refused with InvalidInput.
- VERLET and INLET_OUTLET have no compiled behaviour: refused.
- The new kernels (FEA meshes, single functions of sph-parts) run on the CPU only; no WGSL was written for them.
- The files of SEA-Stack's diagnostics folder: "n/a" as decided.
- The report of the benchmark fixture leaves out the phase counters of the multibody system.
- YAML runs whose FSI bodies need mesh shapes or cones wait for rust/src/mbs_yaml.

## Reused, changed, new

- Reused: `sph::run`, `sph::isph`, `sph::boundary`, `sph::fea`, `bce`, `fea::contact::surface`, `functions`, `timer`.
- New: `fsi::interface`, `fsi::benchmark`, `sph::problem::wavetank`, `sph::problem::solids`, `sph::run::meshes`, the output
  files, `sph::isph::kernels`, `shifting::density_sums`, `System::add_rigid_body`.

## Last gate

Steps 1 to 8 ran at 1a9934b83, which holds origin/main as merged at the start of the gate. The commit after it changes
rust/check-portable.sh only; the last commit changes doc comments, rust/PARITY.md and the COUNT list of the fuzz test. After it
I ran fmt, doc, both clippy steps, check-parity and the fuzz test again, not the whole gate.

origin/main has 38 newer commits that are not merged or tested here. They add no use of the removed code. A merge conflicts
in the generated counts of rust/PARITY.md and rust/audits/README.md (`--write` recomputes them) and in the COUNT line of
rust/tests/boundary_fuzz.mjs (keep the names of both sides).

| Step | Result |
| --- | --- |
| 1 cargo fmt --check | passed |
| 2 cargo doc | passed |
| 3 clippy, all targets | passed |
| 4 cargo test | 1060 binaries, 6548 passed, 0 failed, 1 ignored (a README code block) |
| 5 clippy, wasm32 | passed |
| 6 package.sh --runtime, check-wasm.sh (with web/test.mjs and boundary_fuzz.mjs) | passed |
| 7 standalone package | Every command passed but the last `cmp`, because target/wasm.bin comes from the earlier checkpoint step of the workflow, which I had not run. After that step both replays are equal byte for byte. |
| 8 check-portable.sh | First run failed: the periodic box that I had added was too small. Fixed in 5a334b8bd; the full second run passed. |

Not run: the GPU tests of rust/gpu (no WGSL kernel changed), and Python, C# and other bindings.

The gate writes its CSV and binary files into the clone; I moved them to /tmp/lane/gate-out.

