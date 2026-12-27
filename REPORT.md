NOT READY: a35c2c200923d424be53a5227e28e4e76af7325a - the whole test suite is still running

# Review of the lane fsi-vis-rest

Head of the branch: a35c2c200923d424be53a5227e28e4e76af7325a. Base: `origin/main` = cdaed11b5d. `git merge origin/main` changed nothing. LEAD.md did not change during the review. No question was sent to the lead.

## Last gate

The last gate is still running. fmt, doc, both clippy runs and check-parity pass.

## Defects fixed

"Before" states how the new test failed on the old code.

| Where | Input | Wrong result | Right result | Commit |
|---|---|---|---|---|
| `rust/src/wasm/tdpf_view.rs` work limit | 65536 components, resolution 256 | 2^32 wraps to 0 on wasm32, the call is accepted | rejected. Before: "Missing expected rejection" | 4e26c03703 |
| `rust/src/wasm/sph_view.rs` counts | 2^31 box settings or planes | the length wraps to 0, a view is made | 0, nothing made. Before: 24 !== 0 | 02e80ad174 |
| `rust/src/sph/view.rs` box settings | 2^18 to 2^20 tags | a search of the whole list for each tag | a map | a226e2838a |
| `rust/src/sph/view.rs`, `tdpf/view.rs`, `dem/view.rs` `attach` | a scene with room for a part of the view | materials and objects of the refused view stay | the scene is unchanged (`Scene::all_or_none`). Was on main for the dem view | 8a6c757d63 |
| `rust/src/step/profile.rs` `update` | `compiled_quirks`, many profiles that are not shown | refused by a limit on meshes that are never made | accepted | 2f41f4cc6a |
| `rust/src/wasm/synchrono_manager.rs` | repeated Initialize, no Synchronize, packets of 0.96 MB | 100 of 100 accepted, no bound | 4 accepted (2 with the quirk), then -1. Before: 100 !== 4 | 91b2f902fc |
| `rust/src/tdpf/view.rs` | opacity o, one update of the compiled class | drawn alpha 0.4 | 0.4 o | 7f7770332e |
| `src/tests/rust/tdpf-view.sh` | the same | the stand-in put the opacity into the vertex alpha, which the C++ does not | alpha 1, then 0.4 | 7f7770332e |
| `rust/tests/sph-fea-run.csv` | run of its own generator | 6 rows missing (tags 30 and 31 of case 25) | regenerated, 10803 rows | da78d38035 |
| `rust/src/image/filter.rs` | R8 image in ChFilterImageResize | the audit closed `cuda_image_alias`, the port took 4 channels only | `downsample_gray`, 6 rows of the compiled kernel, exact | 8eed5b9897 |
| `rust/audits/SphCustomMath.cuh.tsv` lines 119, 1266, 47, 52 | delete the helper in the C++ | the named reference still compiles, so it never used the helper | `sph-bce.sh` now compiles the real `AddFeaMesh1DBce`, `min`, `max`, `make_int2`. Table unchanged | acb186444a |
| same file, lines 1544, 1554 | the same | "object code holds no call" is false: the driver of sph-run.sh calls them | text corrected, no kernel calls them | acb186444a |
| three audits (below) | compare with the header | public members without a row | 51 rows added | 4e93a2feef |
| `sph/view.rs`, `sph/logging.rs` | - | second copies of `render::symbols::box_edges` and `robot::shapes::json_text` | removed | 0a93461c87 |
| headers of `vsg-builder.sh`, `sph-run.sh` | - | false statements about what is real | corrected | 46d4d8aa44, da78d38035 |
| `rust/src/wasm/synchrono.rs` | - | a doc comment of another export | removed | 7fefdf3130 |
| `SphDataManager.cuh` line 240 | - | row named another item, `activeCounts` had no JavaScript test | corrected, tested | a35c2c2009 |

The map and the profile tests pass on the old code only by time or by quirk; the first has no separate "before" run.

## 1. Sample of closed rows

53 rows of 1455 new closed rows, all 25 folder groups, random with a fixed seed. I read the Rust item of each. No item did something else than its C++ member. Then I changed the item behind 40 of the rows in a scratch copy (one switch for each) and ran the named native test. 13 rows were read only.

- 34 changes: the named native test fails.
- 1 change has no effect: the order of `SynChronoManager::agents`. The numbers only grow, so the list is sorted already.
- 4 were not caught by the native test that the row names:

| Folder | Fault | What was done |
|---|---|---|
| chrono_synchrono/communication | a second `add_incoming_messages` replaces the first | test added |
| chrono_fsi/tdpf | the settings text prints 3 digits, not 6 | test added |
| chrono_fsi/sph/physics | the torque of `body_load` has the wrong sign (the unit test and the Wasm replay compare it) | assertion added to `sph_run.rs` |
| chrono_pardisomkl | the quirk of the set-up text is on by default | test added |

- 1 more, chrono_vsg/plugins: the plain color of `FlexibleBody::surface`. Only `vsg_plugins.mjs` compares it. The Rust test does not. I did not run the fault through Wasm and added no Rust test.

I ran the four faults again with the new tests. Each one fails now, and each test passes on the real code.

Rows of wrong text in an earlier sample of 40: `ChTdpfVisualizationVSG.h` `OnInitialize()` and `CountLogger::SetValue`; both corrected.

## 2 and 6a. Rows "n/a"

The lane had 629. I read all. There are 7 more in the added audit rows. No row has only "CUDA", "GPU", "OptiX", "VSG" or "MPI" as its reason. Each names the Rust, web or GPU item that does the work, or says that no code reads the member.

Conditions of LEAD.md for the helpers of `SphCustomMath.cuh` (297 rows):

- 18 name a fixture. I deleted each helper in a scratch copy of the C++ and ran the named generator. 14 met the condition. 4 did not (`max`, `min`, `make_int2`, `mI2`), see above. All 18 fail to compile now.
- 279 say "no use". I deleted all of them at once and ran 25 generators. Two rows were wrong (`rminr`, `rmaxr` of Real4). The other 277 hold. `precice-sph.sh` ended with an error that I did not trace, so it proves nothing.
- No row is reopened, because each could be made true.

The 12 rows of `SphUtilsTypeConvert.cuh` were read. The deletion check was not made for them, nor for the 44 of `SphUtilsDevice.cuh`.

## 3. C++ defects

I read the C++ text of these and agree: `SynTrackedVehicleMessage.cpp:39`, `SynChronoManager.cpp:128-179`, `SynMPICommunicator.cpp:73-87`, `SphUtilsLogging.cuh:215-221`, `ChTdpfVisualizationVSG.cpp:141` and `:441`, `SphGeneral.cu:118` and `:153`, `SphUtilsDevice.cu:52`, `SphCustomMath.cuh:1009-1016`, `ChModalVisualSystemIrrlicht.h:373` and `:389`, `ChExternalFmu.cpp:453`, `ChContactContainerNSC.h:149`, `cylinder.cu:35` and `:52`, `camera_raygen.cu:78`, `lidar_raygen.cu:97-115`, `lidar_noise.cu:57`, `material_shaders.cu:57-59`. I did not read the others of the author's list in the C++ text.

Not a defect: `sgn(0) = -1` (`SphCustomMath.cuh:1631`). No text states another intent, so the compiled value is the right default. `SynFlatBuffersManager.cpp:31` finishes an empty buffer on purpose, as its comment says; the 28 dead bytes are its cost.

**Open: seven differences have no `compiled_quirks` option.** The brief asks for one.

- Materials per face (`material_shaders.cu:57`), cylinder normals and tangents (`cylinder.cu:35`, `:52`, `:90`), the lens (`camera_raygen.cu:78`), radar ray angles (`radar_raygen.cu:79-80`). These have a defined compiled value. The ray code and the tests that show both values were on main before the lane. An option needs a flag in `rays::Scene` and `DepthCamera`.
- The arc cosine (`lidar_noise.cu:57`) gives NaN. A black uniform depth divides 0 by 0, and 8-bit tensors convert values out of range, which C++ does not define. An option has no useful value to give.

## 4. Duplicate work

No C++ class has two implementations in this lane and an open lane. Two copies inside the branch are removed. Small ones that stay: `render/builder.rs:83` and `assets/vsg.rs:79`; `builder.rs:41` and `surface/display.rs:223`; `step/profile.rs:205`, `:211` and `surface/planar.rs:22`, `:27`; `synchrono/gauge.rs:51` and `solver/direct.rs:221`.

Expect text conflicts at the merge: `PARITY.md` and `audits/README.md` (all lanes), `precice/mbs.rs` and `boundary_fuzz.mjs` (parsers-yaml), `wasm.rs` near 651 and `chrono.mjs` near `addReferenceBody` (core-system-rest).

## 5. Bad input

Defects 1, 2 and 6 of the table came from this check. Limits now tested at the largest size and one above: wave components, box settings, planes, faces and materials of the builder, corners, paths and number of profiles, meshes and elements of preCICE, markers and entries of the implicit operators, contacts of a callback, names and text of the loggers, SCM agents.

Not tested on both sides: `MAX_PIECES`, `MAX_WAVEFRONT`, `MAX_BYTES` of the messages.

## 6b. Audits against the headers

10 audits compared member by member. Complete: SphDataManager.cuh, SphFluidDynamics.cuh, SphBceManager.cuh, SynChronoManager.h, image_ops.cu, phys_cam_ops.cu, nn_prep.cu. With gaps, now closed: SphUtilsLogging.cuh (26 to 42 rows), ChSphVisualizationVSG.h (80 to 106), ChTdpfVisualizationVSG.h (25 to 34). 3 of 10 had gaps, so the other 43 new audits probably have some too. Nobody compared them.

## 6c. References

I regenerated every table that the lane adds or changes.

- Equal, byte for byte: binding-callback, metal-lens, ray-cylinder, fmi-winch, sph-check, sph-logging, sph-markers, sph-output, sph-parts, sph-view, vsg-builder, fsi-interface, precice-beam, cascade-body, irrlicht-modes, sph-run, synchrono-message-type, synchrono-exchange and synchrono-schema.
- synchrono-exchange needs FlatBuffers 1.12. With 2.0.8 the library aborts.
- pardiso-complex differs by at most 1.9e-14 of a value. My oneMKL is the package of Ubuntu, which can be another version. The test bound covers it.
- tdpf-view and sph-fea-run: see the defects.
- sph-crm.csv is not of this lane. Three rows of tag 30 differ from my build in the last digit (0.0455309608357468 and 0.045530960835746807).

Weak points that stay:

- `sph-run.sh`: tag 30 is a transcribed formula, tag 31 holds zeros only, and the guard of `Shifting` is altered except in cases 11 and 25. The header says so now.
- `rust/tests/ray_cylinder.rs:56`, `:59` compares two columns of the table with each other. The normal of the port is never compared there.
- `fmi-winch.sh`: the stand-in of fmu-forge decides the names and the order of tag 3.
- `sph-view.sh`: the table of `shade()` is typed by hand, and the columns of tag 13 are never read.
- `sph-check.sh`: `SetCrmSPH` is a stand-in.
- `rust/tests/cascade_body.rs:591`: the bound 0.03 has no reason.
- `vsg-builder.sh`: width and depth of tag 4 are never read.

## 6d. Files without an audit

`check-parity.mjs` collects `/\.cuh?$/` in every folder of `src/chrono*`. I confirm the 19 entries of `unauditedHeaders`.

122 source files have no audit by their own name or that of their header (the author counted 125 with another rule). SWIG files, applications and tests are in the count:

- src/chrono/collision/multicore (5): ChCollisionUtilsBroadphase.cpp, ChCollisionUtilsMPR.cpp, ChCollisionUtilsPRIMS.cpp, ChNarrowphaseMPR.cpp, ChNarrowphasePRIMS.cpp
- src/chrono/fea (1): ChFfrfComponentFile.cpp
- src/chrono/multicore_math (17): matrix.cpp, matrix.h, real.h, real2.cpp, real2.h, real3.cpp, real3.h, real4.cpp, real4.h, simd.h, simd_avx.h, simd_non.h, simd_sse.h, thrust.h, types.h, utility.h, vec3.cpp
- src/chrono/solver (1): Empty.cpp
- src/chrono_models/vehicle (1): ChVehicleModelDefs.h
- src/chrono_multicore/physics (4): ChFluidContainer.cpp, ChParticleContainer.cpp, ChSystemMulticoreNSC.cpp, ChSystemMulticoreSMC.cpp
- src/chrono_multicore/solver (11): ChIterativeSolverMulticoreNSC.cpp, ChIterativeSolverMulticoreSMC.cpp, ChSchurProduct.cpp, ChSolverMulticoreAPGD.cpp, ChSolverMulticoreAPGDREF.cpp, ChSolverMulticoreBB.cpp, ChSolverMulticoreCG.cpp, ChSolverMulticoreGS.cpp, ChSolverMulticoreJacobi.cpp, ChSolverMulticoreMINRES.cpp, ChSolverMulticoreSPGQP.cpp
- src/chrono_parsers (1): ChParserAdamsTokenizer.yy.cpp
- src/chrono_parsers/yaml_app (1): run_chrono.cpp
- src/chrono_peridynamics (1): ChMatterLiquid.cpp
- src/chrono_precice/yaml_app (1): run_chrono_adapter.cpp
- src/chrono_ros/node (1): chrono_ros_node.cpp
- src/chrono_ros/tests_dev (5): ChROSTestUtils.h, test_cdr.cpp, test_message.cpp, test_schema.cpp, test_transport.cpp
- src/chrono_ros/tests_dev/.stubs/chrono (1): ChVersion.h
- src/chrono_ros/tests_dev/.stubs/chrono_ros (1): ChConfigROS.h
- src/chrono_swig/chrono_csharp (9): ChModuleCore_csharp.i, ChModuleIrrlicht_csharp.i, ChModuleMulticore_csharp.i, ChModulePostprocess_csharp.i, ChModuleROS_csharp.i, ChModuleRobot_csharp.i, ChModuleSensor_csharp.i, ChModuleVehicle_csharp.i, ChModuleVsg_csharp.i
- src/chrono_swig/chrono_python (14): ChModuleCascade_python.i, ChModuleCore_python.i, ChModuleFea_python.i, ChModuleFsi_python.i, ChModuleIrrlicht_python.i, ChModuleMulticore_python.i, ChModulePardisoMkl_python.i, ChModuleParsers_python.i, ChModulePostprocess_python.i, ChModuleROS_python.i, ChModuleRobot_python.i, ChModuleSensor_python.i, ChModuleVehicle_python.i, ChModuleVsg_python.i
- src/chrono_swig/interface (3): chrono_cast.i, chrono_ignore_operators.i, numpy.i
- src/chrono_swig/interface/cascade (1): ChModuleCascade.i
- src/chrono_swig/interface/core (4): ChModuleCore.i, ChParticleFactory.i, ChPythonDirector.i, ChShaftMotor.i
- src/chrono_swig/interface/fea (2): ChFfrf.i, ChModuleFea.i
- src/chrono_swig/interface/fsi (1): ChModuleFsi.i
- src/chrono_swig/interface/irrlicht (1): ChModuleIrrlicht.i
- src/chrono_swig/interface/models (11): BrakeModels.i, ChassisModels.i, DrivelineModels.i, PowertrainModels.i, SteeringModels.i, SubchassisModels.i, SuspensionModels.i, TireModels.i, TrackAssemblyModels.i, VehicleModels.i, WheelModels.i
- src/chrono_swig/interface/multicore (3): ChModuleMulticore.i, ChMulticoreMath.i, ChSettingsMulticore.i
- src/chrono_swig/interface/pardisomkl (1): ChModulePardisoMkl.i
- src/chrono_swig/interface/parsers (1): ChModuleParsers.i
- src/chrono_swig/interface/postprocess (1): ChModulePostprocess.i
- src/chrono_swig/interface/robot (1): ChModuleRobot.i
- src/chrono_swig/interface/ros (1): ChModuleROS.i
- src/chrono_swig/interface/sensor (2): ChModuleSensor.i, ChScene.i
- src/chrono_swig/interface/vehicle (3): ChModuleVehicle.i, ChPowertrain.i, vehicleUtils.i
- src/chrono_swig/interface/vsg (1): ChModuleVsg.i
- src/chrono_vehicle/terrain (2): SCMTerrainGpu.cpp, SCMTerrainRaycastGpu.cpp
- src/chrono_vehicle/terrain/gpu (2): SCMGpuKernels.cu, SCMRaycastGpuKernels.cu
- src/chrono_vehicle/terrain/gpu/cuda (2): SCMGpuHost.cpp, SCMRaycastGpuHost.cpp
- src/chrono_vehicle/terrain/gpu/hip (2): SCMGpuHost.cpp, SCMRaycastGpuHost.cpp
- src/chrono_vehicle/wheeled_vehicle/tire (2): SolidFEATire.cpp, SolidFEATire.h

## 8. Rows that stay open

3 in the folders of the lane, `src/chrono_swig/interface/core/ChSystem.i` lines 27, 28 and 29: GMRES, BiCGSTAB and MINRES in the step of a system. They wait for `rust/src/physics.rs`, which core-system-rest owns. 745 are open in the whole repository; I checked that count, not the 93 of before.

## Defects for other lanes

- models-wrappers: `node rust/check-parity.mjs --rows` lists 12 rows of `G500.h` and `ARTcar.h` whose test does not name the item.
- parsers-yaml: `ChParserSphYAML.h` line 92 and `ChParserTdpfYAML.h` line 116 say "missing — VSG only". `sph::view` and `tdpf::view` take these settings now. This is the statement of the author; I did not check it.

## Claims of the author that were wrong

- The 279 "no use" rows hold no call in the object code: false for two.
- The 18 rows name a fixture that compares the helper: false for four. The report named one of them.
- tdpf-view compares the compiled view with error 0: it compared the stand-in for the opacity.
- sph-fea-run has 10797 rows: its generator gives 10803.
- `cuda_image_alias` is ported: only for four channels.
- "The tests now catch all but two" faults: five more were found in 40.

## Not read, not run

- I did not read every line of the diff, which the brief asks for. Not read: most bodies of tests and generators (three helper runs read the generators, 10 audits and the search for duplicates; I checked in the C++ only what led to a change), `render/model.rs`, `render/plugins.rs` in full, `Mesh::accelerations`, the diff of `chrono.mjs` in full, `render.mjs`, `rays-shader.mjs`, `rust/bindings/*`, the first 200 lines of `synchrono/schema.rs`.
- Faults were planted for 40 sampled rows, not in each ported function.
- Not run: the C# bindings (no dotnet), the Python bindings, the Chrome tests, the WebRTC tests of `rust/net`, the GPU tests of `rust/gpu`, Windows and macOS.
