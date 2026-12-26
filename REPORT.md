READY: 802a0f5c62b121025a7dccf33228c63b3282cea8

# Lane fsi-vis-rest

Branch `rust-fsi-vis-rest`. `origin/main` had no commit that the branch lacks, so there was nothing to merge.

## Result

- Open audit rows in the folders of the lane: 107 on `origin/main`, **3 now**, both counted by `node rust/check-parity.mjs --open`. The brief says about 111.
- The three are `ChSystem.i` lines 27, 28 and 29: GMRES, BiCGSTAB and MINRES in the step of a system. The solvers exist (`rust/src/linear/iterative_ls.rs`); their use in the step is in `rust/src/physics.rs`, which belongs to core-system-rest.
- Whole repository: 849 open rows of 31161 before, 745 of 33087 now. This lane added 1926 rows in 53 new audits.
- `unauditedHeaders`: 23 on main, **19 now**. The list lost the two VSG views and the six SynChrono headers. It gained four entries, because the check now also asks for an audit of each CUDA file (`.cu`, `.cuh`): `ChDemSMC.cu`, `ChDemSMCtrimesh.cu`, `SCMGpuKernels.cu` and `SCMRaycastGpuKernels.cu`. They were without an audit before, unseen. They are outside this lane (chrono_dem, chrono_vehicle).

## Ported, with the reference

"SI" marks a reference that compiles the real source, or parts cut from it, over stand-ins: VSG headers (vsg-builder, sph-view, tdpf-view), CUDA, thrust or OptiX on the host (all sph-\*, ray-cylinder), Metal types (metal-lens), an in-memory `precice::Participant` (precice-beam), the FMU import classes (fmi-winch), a class around the cut functions (sph-check) and `mpi.h`. Errors are the largest measured; one figure holds for native and Wasm unless the row says otherwise.

| Part | Fixture | Rows | Largest error |
|---|---|---|---|
| CountLogger, QuantityLogger, PrintStats | sph-logging | 232 | text exact |
| InitParams, CheckSPHParameters, SetContainerDim, AddBoxSPH | sph-check (SI) | 735 | text exact, 0 m |
| ChFsiInterface with FEA meshes | fsi-interface (SI) | 629 | 3.8e-13 |
| Accelerations of SPH markers on solids, moves of FEA markers | sph-run, sph-fea-run (SI) | 67391, 10797 | native 7.3e-13; Wasm 1.2e-11, see below |
| Implicit operators, reductions, correction tensors | sph-parts (SI) | 13635 | 1.5e-13 |
| Marker types, reference arrays, functors | sph-markers (SI) | 634 | 0 native, bound 1e-15 |
| Output files and marker getters | sph-output (SI) | 505 | text exact |
| ChSphVisualizationVSG | sph-view (SI) | 1112 | boxes 8.9e-16, colors 1.5e-7 |
| ChTdpfVisualizationVSG | tdpf-view (SI) | 1171 | 0 |
| ChShapeBuilderVSG | vsg-builder (SI) | 1050 | 6.0e-8, the C++ is single precision; native passes the same test and prints no figure |
| ChModalVisualSystemIrrlicht | irrlicht-modes | 102 | 2.6e-15 |
| ChBodyEasyCascade, profiles, face meshes | cascade-body | 389 | mass properties 5.1e-13, profiles 2.9e-14; volume and area of the drawn meshes up to 1.7e-2, since the port triangulates in its own way |
| ChExternalFmu integer, text and vector variables, ChOutputFMU | fmi-winch (SI) | 59 | 0 |
| Thin lens of the Metal camera | metal-lens (SI) | 48 | 2.9e-7, the shader is single precision |
| Cylinder texture and tangent | ray-cylinder (SI) | 161 | range 1.0e-6, uv 3.0e-7, tangent 1.1e-6 |
| ChSolverComplexPardisoMKL | pardiso-complex | 7 | 2.5e-16 |
| ChPreciceAdapterMbs with FEA meshes | precice-beam (SI) | 303 | position 1.1e-16, acceleration 8.0e-11 |
| Timesteppers, solvers and callbacks of the C interface, Python and C# | binding-callback | 61 | 6.5e-12 |
| Message type of SynMessage | synchrono-message-type | 9 | exact |
| SynChronoManager, SynMPICommunicator, SynDataPath | synchrono-exchange (SI: mpi.h) | 224 | exact |
| SynWheeledVehicleAgent::Update | synchrono-exchange | 3 vehicles, 14 wheels | 1.8e-16 |
| Generated FlatBuffers checks | synchrono-schema.txt | 23808 verdicts | exact |

Notes:

- **sph-run.** The bound is 1e-11 max(1, |reference|). For the pressure of the fluid cases with FEA meshes (24 to 27) `sph_run.mjs` adds the least change of pressure that the density resolves, 2.3e-10 Pa. That is why the Wasm replay prints 1.2e-11. This wider bound was in main before the lane; the lane loosened none.
- **mpi.h.** The stand-in records each MPI call with its arguments and a hash of the bytes sent. The native and the Wasm replay compare the whole record: every packet that Rust sends has the bytes of the C++ packet. This holds with `compiled_quirks`; by default the tracked state also carries its time, so its packet is longer.
- **TDPF.** SEA-Stack is not in the repository. `tdpf-view` uses two Airy waves written in the generator. No fixture compares with SEA-Stack.
- **Precision of the SPH references.** No SPH fixture compares with single-precision results. Each reference compiles the C++ with `CHRONO_SPH_USE_DOUBLE`, an option of the module, and most generators assert it. Bounds: sph-cfd 1e-12, sph-shifting 1e-14, sph-markers 1e-15, sph-run and sph-bce 1e-11, sph-grid and sph-fea-markers exact. Single precision is tested in `rust/gpu/tests/sph.rs` and `sph_boundary.rs`, against the port in f64.

### Rows "n/a" for the CUDA helper operators

`SphCustomMath.cuh` has 297 such rows and `SphUtilsTypeConvert.cuh` 12. Each now follows the two conditions of LEAD.md.

- 18 rows of `SphCustomMath.cuh` name the fixture that compares the code that uses the operator.
- 279 say "no use in the ported code". Method: each C++ that the `sph-*.sh` references compile was compiled again with `-O0`, and its object code holds no call of the operator. A search of the other sources of the module found no use either, but that search reads text and does not resolve overloads.
- `make_int2` has one use, `AddFeaMesh1DBce` (ChFsiFluidSystemSPH.cpp:2034), that no reference compiles. The row says so.

## Reused, removed, new

- Reused: `kinematics::MovingFrame`, `net::Runner` and `LocalHub`, `Zombie`, `DataPaths`, `soil`, `tessellate` of the CASCADE shapes, `geometry::Aabb`, the replay helpers of `rust/tests/common`.
- Removed: nothing public. `sph::Particle` now takes the viscosity of `ParticleState`.
- New modules: `synchrono/schema.rs`, `synchrono/gauge.rs`, `wasm/synchrono_manager.rs`, `sph/view.rs`, `sph/check.rs`, `sph/logging.rs`, `tdpf/view.rs`, `sph/markers.rs`, `step/body.rs`, `step/profile.rs`, `step/faces.rs`, `render/builder.rs`, `fmi3/winch.rs`, `native/stepper.rs`, with their Wasm files.
- New `CompiledQuirks` bits: none. New behavior of this kind is a `compiled_quirks` argument or setter of the type.

## Defects of the port, fixed

- `System::accelerations` was zero for markers on solids.
- `Particle` lost the viscosity of a `ParticleState`.
- The texture height was wrong for cylinders lower than their radius (CPU and GPU).
- A checkpoint of the preCICE adapter did not restore FEA meshes.
- `Scene::add_line` sampled wrongly, and `render_mode(-1)` was accepted.

## Defects of the C++

Rust follows the documentation by default. Where a switch exists, `compiled_quirks` gives the compiled result.

**SynChrono**

- SynFlatBuffersManager.cpp:31: the constructor finishes an empty buffer. The first packet of each node carries 28 dead bytes.
- SynChronoManager.cpp:128-179: `Initialize` does not reset the communicator (`Synchronize` does, :227). The first exchange gives each description twice.
- SynChronoManager.cpp:297: a message of an unknown source inserts a null zombie.
- SynChronoManager.cpp:281: unchecked cast, null for another type. :239: `QuitSimulation` without a communicator dereferences null.
- SynMPICommunicator.cpp:73-87: `reserve`, then writes through `data()` past size 0. :83-90: `GetMessages` before `Synchronize` reads uninitialized lengths. `Initialize` leaves `m_initialized` false.
- SynTrackedVehicleMessage.cpp:39: `time = time`. The time of a tracked state arrives as 0.
- SynWheeledVehicleAgent.cpp:82-84: a description of 2 wheels with a state of 4 reads past the list. :44: null tire before tires are attached. `Update` gives the pose of the wheel centre with the derivatives of the spindle origin.
- SynDataPath.cpp:48-51: "thread safe" comment on a reference to a mutable static. :32: `SetChronoDataPaths` is in no header.
- SynFlatBuffers_generated.h:2110, :2143, :2198: `VerifyType` accepts unknown types, for example 200.

**Chrono::FSI, sources and views**

- SphUtilsLogging.cuh:215-221: `SetValue` appends, the comment says overwrite. :135, :272: names in JSON are not escaped.
- ChSphVisualizationVSG.cpp:199: the constructor for a fluid system leaves `m_active_boxes`, `m_colormap_gui` and `m_active_box_color` uninitialized; with active domains :361 then dereferences a null `m_sysFSI`. :187-188: other body colors than the header documents. :269: `SetColorFluidMarkers` has no effect. The drawn active box ignores the body rotation. The YAML schema documents `bndry_bce_markers` true and colormap JET, the settings use false and FAST. `m_active_boxes` has no public setter. A bimodal color range is only checked for a negative minimum.
- ChTdpfVisualizationVSG.cpp:141: waves hidden and 20 updates per second; the header documents visible and 30. :441: the opacity becomes 0.4. `m_wave_colorbar_id` is uninitialized when the waves are hidden at the start and shown later.
- SphDataManager.cuh:239: `numActiveParticles` is never used. SphForceISPH.cu:1002: the strain rate stays zero, since no setter turns on `non_newtonian`. :1122: dereferences `myLinearSolver`, whose creation is a comment (:912-928).
- SphForce.cuh:155: `SetLinearSolver` has no definition.
- SphGeneral.cu:118, :153: writes with stride 9, reads with stride 27. :339: unreachable. :654: density rate times volume.
- SphForceWCSPH.cu:571: the density re-initialization does nothing. SphFluidDynamics.cu:140-143: RK2 with Cam-Clay uses the rate of the last step. :164: no periodic wrap after the last stage.
- SphFsiInterface.cu:108, :134: a node of no element shifts the directions of later nodes.
- SphParticleRelocator.cu:63-68, :145-150: `pcEvSv` is not reset. :122: cells beyond the box.
- SphUtilsPrint.cu:50, :72, :210, :234: no CFD_FULL case, so a file without header. :57: granular header for a fluid file. :137, :298: fixed entry 2, so no rigid file with helper or ghost markers. :115, :276: the `others` file holds every fluid particle. :141, :302: rigid range runs into mesh markers. :108, :132, :268, :293, :518, :551: entries read without a check of the size. :180, :343, :466: static `frame` and `create_files`, shared by all systems.
- SphUtilsDevice.cu:52: `int` min, wrong for n = 3000000000, block 256. SphUtilsDevice.cuh:146: `gpuCheckError` drops the return code. :80: casts to the undeclared `Real3By3`.
- SphCustomMath.cuh:1009-1016, :1043-1050: unsigned min and max use the signed versions. :1631: `sgn(0)` is -1. :1597-1620: a zero vector gives NaN. :1558: `DOUBLEPRECISION` is never defined, so `lerp` takes the float overload. :1584: unqualified `abs`. :1610: `normalize(Real2&&)` refuses a named variable. :352-367, :1288-1296: unary minus refuses a temporary.
- SphDataManager.cu:930: the memory total leaves out arrays. SphDataManager.cuh:456: the comment says 50 %, the code uses 0.75 (.cu:205). SphFsiInterface.cu:116: `calculateDirectionsMesh2D` has no caller in the C++.
- ChFsiFluidSystemSPH.cpp:491: missing space in the text "poorly conditioned.This is accepted".

**CASCADE, FMI, Irrlicht, VSG, core**

- ChBodyEasyCascade.cpp:109: collision only with `vis_params`. :158, :173: a clockwise hole is added, mass 215 instead of 185. :181, :267: shapes are added without clearing. :259: negative radius for a negative thickness. :299-304: the arc drops its rotation about Z. An open path is accepted (mass 100), and a path with a gap gives mass -1.7e-14.
- ChCascadeMeshTools.cpp:56, :203: normals are not turned with the location of the face.
- ChExternalFmu.cpp:453, :749: `SetDebugLogging(false)` is ignored.
- ChShapeBuilderVSG.cpp near :247: 16-bit indices, a surface of 64 × 64 wraps.
- ChModalVisualSystemIrrlicht.h:373, :389-390: `UpdateModes` with damping ratios clears them.
- ChContactContainerNSC.h:149: `min_bounce_speed` is uninitialized, 0.15 is documented.
- ChSystem.cpp:1331: a CustomCollisionCallback never runs without a collision system.
- ChPreciceAdapterMbs: with a frame acceleration the weight of a body is one step late.

**Chrono::Sensor, CUDA and OptiX**

- cylinder.cu:35, :52: normal (0, 1, 0) on the end disks. :90, :104: wall tangent (y, 0, -x).
- camera_raygen.cu:78, phys_cam_raygen.cu:92: `uv.x > 1e-5` without the absolute value, so the lens is not symmetric.
- lidar_raygen.cu:97-115: the two beam branches are exchanged. phys_cam_raygen.cu:32: fog is always on. material_shaders.cu:57-59: materials per face are ignored. radar_raygen.cu:67-72, :79-80, :84-88: ray angles.
- image_ops.cu:32-77, :234: blur in place, weights do not sum to one. :80, :206, :395-397: 0/0. :509-523: the range covers four channels. :580: 32-bit wrap from factor 257.
- lidar_noise.cu:57: acos above 1 gives NaN for (49.999996, 0, 0.014).
- phys_cam_ops.cu:82-87: reads past the row. :42, :94-96: a kernel of one pixel scales by 5.73. :228: negative electrons give NaN. :268-269: leak.
- cuda_utils.cu:147: index error in an unused function. nvdb_vol_intersect.cu never reports a hit.

These have no quirk switch: materials per face, cylinder normals and tangents, the symmetric lens, radar ray angles, the acos clamp, black uniform depth, saturation of 8-bit tensors.

## Rust differs from C++ by choice

- An agent gets a description once; `SynChronoManager::skipped` counts messages of unknown sources; a malformed packet is an error.
- `decode_buffer` refuses type 0, unknown types and a buffer that uses one table many times. The FlatBuffers check accepts these.
- Exported SPH files have the documented columns, and there is no `others` file.
- An empty SynChrono list is sent as 0 bytes. A failed or refused exchange drops the recorded SCM changes. Quitting without a communicator does nothing. The manager does not set the node of the log.
- `signum(0)` is 0 (`markers::sgn` keeps the -1 of the C++). `None` where the C++ gives NaN for a direction of zero length. A `Vec3` index above 2 panics. `f64::min` and `max` skip NaN.

## Mutation check

About 60 single changes of sign, factor or branch in the new code. Six survived the first run. For four of them the tests are stronger now and fail; I ran these four again on `802a0f5c`. Two still survive, both in `synchrono/schema.rs`, and change no result: the depth limit of 64 (the schema nests far less) and `<` against `<=` for a read as long as the whole buffer (such a read starts at offset 0, and the root offset 0 is refused). A seventh, in the manager, needed a new assertion and is caught too.

## Defects for other lanes

- models-wrappers: `node rust/check-parity.mjs --rows` names 12 rows of `G500.h` and `ARTcar.h` whose evidence does not name the item.
- parsers-yaml: `ChParserSphYAML.h` line 92 and `ChParserTdpfYAML.h` line 116 say "missing — VSG only". `sph::view` and `tdpf::view` now take these settings.
- core-system-rest: `ChSystem.i` lines 27 to 29, above.

## Gates

The branch head is `802a0f5c`. The full native suite ran on its parent `f98ce77c`; the only change since is the return value of one Wasm export (`sph_run_set_particle`, 0 to -1), which the gate itself found through `sph_yaml.mjs`.

| Step | Commit | Result |
|---|---|---|
| `cargo fmt --check`, doc, clippy, clippy wasm32 | 802a0f5c | pass |
| `cargo test --locked --no-fail-fast` | f98ce77c | 7565 passed, 0 failed |
| SPH and CRM tests again | 802a0f5c | 137 integration and 99 library tests passed |
| `package.sh --runtime` | 802a0f5c | pass |
| `check-wasm.sh` | 802a0f5c | pass, see below |
| "Prepare standalone package" of rust.yml, with the checkpoint exchange | 802a0f5c | pass, in a copy of the commit |
| `check-portable.sh` | 802a0f5c | pass |
| Python bindings (3 scripts) | 802a0f5c | pass |

- `check-wasm.sh` was not run as one command to its end. The first run reached a time limit after about 670 suites. I then ran the same content (parity, runtime, `web/test.mjs`, fuzz self-test and all 1077 suites, `boundary_fuzz.mjs` included) three at a time.
- `wheeled_sync` and `vehicle_cosim_wheeled` passed here.
- The tests of `rust/gpu` passed on software Vulkan before the last commits; those did not touch `rust/gpu`.
- **Not run:** the C# bindings (`dotnet` is not installed), so the new C# methods are untested; the Chrome tests of the workflow; the WebRTC steps.

## Files without an audit

125 source files under `src/chrono*`, without third-party code and Bullet. A file counts as audited when its own name or its header has an audit. Command, in the root of the repository:

```sh
git ls-files src | grep -E '^src/chrono[^/]*/' | grep -vE '^src/chrono_thirdparty/|/collision/bullet/' | grep -E '\.(h|hpp|cuh|cu|cpp|cxx|c|i|cs|py|glsl|vert|frag|comp|slang)$' | awk 'BEGIN{while(("ls rust/audits"|getline f)>0){sub(/\.tsv$/,"",f);n=split(f,p,".");a[f]=1;s[p[1]]=1}}{b=$0;m=split($0,q,"/");sub(/.*\//,"",b);t=b;sub(/\..*/,"",t);if(!(b in a)&&!((q[m-1]"."b) in a)&&!((q[m-2]"."b) in a)&&!(t in s))print}'
```

In the folders of this lane:

- `swig/interface/core/ChModuleCore.i`: the module file, with the exception handler and the includes.
- `ChParticleFactory.i` and `ChShaftMotor.i`: `%shared_ptr` and `%include` lines for C++ headers.
- `ChPythonDirector.i`: a typemap that keeps the Python peer of a callback alive.
- `chrono_precice/yaml_app/run_chrono_adapter.cpp`: a program.

They have no audit, and the check does not ask for one. The other module files of `chrono_swig/interface` (fsi, sensor, vsg, irrlicht, cascade, pardisomkl) are outside the folders of the brief.
