# Rust port by C++ area

Start with the [migration inventory](PARITY.md#port-progress) for the status
and limits of each area. This index gives a representative source file and
a place to start the next comparison. A broad area can include many more
classes and tests than the example here.

Each implementation column lists the C++ source first, then the Rust
implementation where available. Regression links point to a native test
and a JavaScript test that exercises the same Rust library compiled for
Wasm. Some native tests live in the module itself. Tests in the same
row can exercise different cases. For example, the field tests use
different tetrahedral meshes, and the tracked vehicle tests cover the
driveline only. See [reference replays](PARITY.md#reference-replays)
for tests that use shared C++ results. A dash means the index has no
matching file. The last column proposes experiments that remain open.

| Track | Start here |
| --- | --- |
| [Core](#core) | Functions, shafts, emitters and controllers |
| [Geometry](#geometry) | Collision, curves, assets, sensors and visualization |
| [Solvers](#solvers) | Constraints, integration, modes and numerical backends |
| [Continuum](#continuum) | Finite elements, particles, fluids and coupling |
| [Dynamics](#dynamics) | Bodies, vehicles, robots and co-simulation |
| [Exchange](#exchange) | Serialization, model import and external interfaces |

Export the current priorities, source paths and next checks from the
repository root with `node rust/check-parity.mjs --csv > parity.csv`.
Paths in the CSV are relative to the repository root. C++ links require
a full checkout. The standalone Rust archive includes the Rust and
JavaScript sources.

## Core

| Area | Implementation | Regressions | Next comparison |
| --- | --- | --- | --- |
| core, functions<br>Partial P0 | [ChClassFactory.cpp](../src/chrono/core/ChClassFactory.cpp)<br>[library.rs](src/chrono_archive/functions/library.rs) | [Native](tests/core_rebind.rs)<br>[Wasm](tests/core_rebind.mjs) | [ChClassFactory.cpp](../src/chrono/core/ChClassFactory.cpp)<br>Check typed external IDs in mixed scalar and vector function graphs. |
| physics, shafts and hydraulics<br>Partial P1 | [ChShaftBodyConstraint.cpp](../src/chrono/physics/ChShaftBodyConstraint.cpp)<br>[coupled.rs](src/coupled.rs) | [Native](tests/shaft_body.rs)<br>[Wasm](tests/shaft_body.mjs) | [ChShaftsGearboxAngled.cpp](../src/chrono/physics/ChShaftsGearboxAngled.cpp)<br>Compare a moving angled gearbox against the full assembly. |
| particlefactory<br>Partial P1 | [ChParticleEmitter.h](../src/chrono/particlefactory/ChParticleEmitter.h)<br>[particle.rs](src/particle.rs) | [Native](tests/emitter_collector.rs)<br>[Wasm](tests/emitter_collector.mjs) | [demo_MBS_emit_processor.cpp](../src/demos/mbs/demo_MBS_emit_processor.cpp)<br>Check a retained pile during repeated tray impacts and removals. |
| utils<br>Partial P1 | [ChProfiler.cpp](../src/chrono/utils/ChProfiler.cpp)<br>[profiler.rs](src/profiler.rs) | [Native](tests/profile.rs)<br>[Wasm](tests/profile.mjs) | [ChOpenMP.cpp](../src/chrono/utils/ChOpenMP.cpp)<br>Check serial fallback behavior on a runtime without OpenMP. |

## Geometry

| Area | Implementation | Regressions | Next comparison |
| --- | --- | --- | --- |
| collision, physics contact<br>Partial P0 | [ChBody.cpp](../src/chrono/physics/ChBody.cpp)<br>[mesh_step.rs](src/physics/mesh_step.rs) | [Native](tests/mesh_grazing.rs)<br>[Wasm](tests/mesh_grazing.mjs) | [ChCollisionShapeTriangleMesh.cpp](../src/chrono/collision/ChCollisionShapeTriangleMesh.cpp)<br>Measure force and moment balance with rolling and spinning resistance. |
| geometry<br>Partial P1 | [ChSurfaceNurbs.cpp](../src/chrono/geometry/ChSurfaceNurbs.cpp)<br>[trim.rs](src/nurbs_surface/trim.rs) | [Native](tests/nurbs_trim.rs)<br>[Wasm](tests/nurbs_trim.mjs) | [ChSurfaceNurbs.cpp](../src/chrono/geometry/ChSurfaceNurbs.cpp)<br>Check curvature-controlled refinement near trimmed holes. |
| chrono_sensor<br>Partial P1 | [ChFilterVulkanRTRender.cpp](../src/chrono_sensor/vulkan/ChFilterVulkanRTRender.cpp)<br>[lidar.rs](src/lidar.rs) | [Native](tests/lidar_occlusion.rs)<br>[Wasm](tests/lidar_occlusion.mjs) | [demo_SEN_lidar.cpp](../src/demos/sensor/demo_SEN_lidar.cpp)<br>Replay the moving-target scene with a hardware lidar renderer. |
| assets<br>Partial P2 | [ChVisualModel.cpp](../src/chrono/assets/ChVisualModel.cpp)<br>[tree.rs](src/assets/tree.rs) | [Native](tests/asset_tree.rs)<br>[Wasm](tests/asset_tree.mjs) | [demo_IRR_assets.cpp](../src/demos/irrlicht/demo_IRR_assets.cpp)<br>Check animated textures and lights through the visual system. |
| chrono_cascade<br>Partial P2 | [ChCascadeDoc.cpp](../src/chrono_cascade/ChCascadeDoc.cpp)<br>[trim.rs](src/nurbs_surface/trim.rs) | [Native](tests/nurbs_trim.rs)<br>[Wasm](tests/nurbs_trim.mjs) | [demo_CAS_stepfile.cpp](../src/demos/cascade/demo_CAS_stepfile.cpp)<br>Compare STEP face orientation and BRep surface area for a common model. |
| chrono_irrlicht<br>Partial P2 | [ChVisualSystemIrrlicht.cpp](../src/chrono_irrlicht/ChVisualSystemIrrlicht.cpp)<br>[path_view.rs](src/path_view.rs) | [Native](tests/irrlicht_window.rs)<br>[Wasm](tests/irrlicht_window.mjs) | [demo_IRR_paths.cpp](../src/demos/irrlicht/demo_IRR_paths.cpp)<br>Compare triangle geometry and occlusion in the software renderer. |
| chrono_vsg<br>Partial P2 | [ChVisualSystemVSG.cpp](../src/chrono_vsg/ChVisualSystemVSG.cpp)<br>[camera.rs](src/assets/vsg/camera.rs) | [Native](tests/vsg_perspective.rs)<br>[Wasm](tests/vsg_perspective.mjs) | [ChVisualSystemVSG.cpp](../src/chrono_vsg/ChVisualSystemVSG.cpp)<br>Check normal transforms, lighting and textured PBR materials. |

## Solvers

| Area | Implementation | Regressions | Next comparison |
| --- | --- | --- | --- |
| solver<br>Partial P0 | [ChSystemDescriptor.cpp](../src/chrono/solver/ChSystemDescriptor.cpp)<br>[projection.rs](src/descriptor/projection.rs) | [Native](tests/solver_projection.rs)<br>[Wasm](tests/solver_projection.mjs) | [ChConstraintContactNormal.cpp](../src/chrono/solver/ChConstraintContactNormal.cpp)<br>Compare projected sweeps on grouped contacts with non-diagonal mass blocks. |
| timestepper<br>Partial P0 | [ChTimestepperImplicit.cpp](../src/chrono/timestepper/ChTimestepperImplicit.cpp)<br>[implicit.rs](src/constrained_hht/implicit.rs) | [Native](tests/implicit_archive.rs)<br>[Wasm](tests/implicit_archive.mjs) | [ChTimestepperImplicit.h](../src/chrono/timestepper/ChTimestepperImplicit.h)<br>Check setup counts, retries and rejected HHT steps with retained factors. |
| chrono_modal<br>Partial P1 | [ChElementBeamEuler.cpp](../src/chrono/fea/ChElementBeamEuler.cpp)<br>[slew.rs](src/slew.rs) | [Native](tests/modal_slew.rs)<br>[Wasm](tests/modal_slew.mjs) | [utest_MOD_slewing_beam.cpp](../src/tests/unit_tests/modal/utest_MOD_slewing_beam.cpp)<br>Compare eight reduced components to the full-order motor torque and tip displacement. |
| gpu, multicore_math<br>Partial P2 | [matrix.cpp](../src/chrono/multicore_math/matrix.cpp)<br>[rectangular.rs](src/multicore_math/rectangular.rs) | [Native](tests/multicore_rectangular.rs)<br>[Wasm](tests/multicore_rectangular.mjs) | [utest_MCORE_svd.cpp](../src/tests/unit_tests/multicore/utest_MCORE_svd.cpp)<br>Compare signed factors and polar rotation with the original CUDA implementation. |
| chrono_multicore<br>Partial P2 | [ChSolverMulticoreAPGD.cpp](../src/chrono_multicore/solver/ChSolverMulticoreAPGD.cpp)<br>[sliding.rs](src/multicore_contact/sliding.rs) | [Native](tests/multicore_bin.rs)<br>[Wasm](tests/multicore_bin.mjs) | [demo_MCORE_ballsNSC.cpp](../src/demos/multicore/demo_MCORE_ballsNSC.cpp)<br>Compare rolling constraints and torque impulses in a rotating bin. |
| chrono_mumps<br>Partial P2 | [ChMumpsEngine.cpp](../src/chrono_mumps/ChMumpsEngine.cpp)<br>[direct.rs](src/linear/lu/direct.rs) | [Native](tests/direct_ordered.rs)<br>[Wasm](tests/direct_ordered.mjs) | [ChSolverMumps.cpp](../src/chrono_mumps/ChSolverMumps.cpp)<br>Compare symbolic analysis, automatic ordering and rank-deficient systems after scaling. |
| chrono_pardisomkl<br>Partial P2 | [ChSolverPardisoMKL.cpp](../src/chrono_pardisomkl/ChSolverPardisoMKL.cpp)<br>[direct.rs](src/linear/lu/direct.rs) | [Native](tests/direct_pardiso.rs)<br>[Wasm](tests/direct_pardiso.mjs) | [ChSolverPardisoMKL.cpp](../src/chrono_pardisomkl/ChSolverPardisoMKL.cpp)<br>Compare complex-valued harmonic response, factor reuse and transpose modes. |

## Continuum

| Area | Implementation | Regressions | Next comparison |
| --- | --- | --- | --- |
| fea, structures<br>Partial P1 | [ChElementCableANCF.cpp](../src/chrono/fea/ChElementCableANCF.cpp)<br>[motion.rs](src/mbs_yaml/cable/motion.rs) | [Native](tests/parser_cable_motion.rs)<br>[Wasm](tests/parser_cable_motion.mjs) | [ChElementCableANCF.cpp](../src/chrono/fea/ChElementCableANCF.cpp)<br>Compare forces and slope reactions for supports with three rotational degrees of freedom. |
| fea, materials and fields<br>Partial P1 | [ChFEModelThermoDeformation.cpp](../src/chrono/fea/multiphysics/ChFEModelThermoDeformation.cpp)<br>[thermoelastic.rs](src/thermoelastic.rs) | [Native](tests/field_thermoelastic.rs)<br>[Wasm](tests/field_thermoelastic.mjs) | [ChFEModelThermoDeformation.cpp](../src/chrono/fea/multiphysics/ChFEModelThermoDeformation.cpp)<br>Compare thermal stress on distorted hexahedra. |
| chrono_fsi/sph<br>Partial P1 | [SphForceWCSPH.cu](../src/chrono_fsi/sph/physics/SphForceWCSPH.cu)<br>[piston.rs](src/fluid/piston.rs) | [Native](tests/fluid_tank.rs)<br>[Wasm](tests/fluid_tank.mjs) | [demo_FSI-SPH_WaveTank.cpp](../src/demos/fsi/sph/demo_FSI-SPH_WaveTank.cpp)<br>Compare the full wave tank with the original device implementation. |
| chrono_dem<br>Partial P1 | [ChDemSMCtrimesh.cu](../src/chrono_dem/gpu/ChDemSMCtrimesh.cu)<br>[mesh.rs](src/dem/mesh.rs) | [Native](tests/dem_mesh_seam.rs)<br>[Wasm](tests/dem_mesh_seam.mjs) | [utest_DEM_meshrolling.cpp](../src/tests/unit_tests/dem/utest_DEM_meshrolling.cpp)<br>Check the seam transition on the same mesh in user and simulation units. |
| chrono_peridynamics<br>Partial P1 | [ChMatterPeriBB.cpp](../src/chrono_peridynamics/ChMatterPeriBB.cpp)<br>[contact.rs](src/peridynamics/contact.rs) | [Native](tests/peri_fragments.rs)<br>[Wasm](tests/peri_fragments.mjs) | [demo_PERI_fracture.cpp](../src/demos/peridynamics/demo_PERI_fracture.cpp)<br>Verify fragment rebound and contact history in a full-resolution impact. |
| chrono_fsi/tdpf<br>Partial P2 | [ChFsiFluidSystemTDPF.cpp](../src/chrono_fsi/tdpf/ChFsiFluidSystemTDPF.cpp)<br>[rm3.rs](src/tdpf/rm3.rs) | [Native](tests/tdpf_rm3.rs)<br>[Wasm](tests/tdpf_rm3.mjs) | [demo_FSI-TDPF_rm3_reg_waves.cpp](../src/demos/fsi/tdpf/demo_FSI-TDPF_rm3_reg_waves.cpp)<br>Verify surge and pitch response as well as heave. |
| chrono_precice<br>Partial P2 | [ChPreciceAdapter.cpp](../src/chrono_precice/ChPreciceAdapter.cpp)<br>[coupling.rs](src/coupling.rs) | [Native](tests/coupling_implicit.rs)<br>[Wasm](tests/coupling_implicit.mjs) | [demo_PRECICE_sphere_drop.cpp](../src/demos/precice/demo_PRECICE_sphere_drop.cpp)<br>Compare implicit convergence against a linked preCICE driver with identical participant order. |

## Dynamics

| Area | Implementation | Regressions | Next comparison |
| --- | --- | --- | --- |
| physics, bodies and joints<br>Partial P0 | [ChLinkLock.cpp](../src/chrono/physics/ChLinkLock.cpp)<br>[prismatic.rs](src/joints/prismatic.rs) | [Native](tests/joint_driven_loop.rs)<br>[Wasm](tests/joint_driven_loop.mjs) | [ChSystem.cpp](../src/chrono/physics/ChSystem.cpp)<br>Measure power and cumulative work under time-varying support motion. |
| chrono_vehicle, wheeled assembly and driver<br>Partial P0 | [ChPathFollowerDriver.cpp](../src/chrono_vehicle/driver/ChPathFollowerDriver.cpp)<br>[driver.rs](src/driver.rs) | [Native](tests/vehicle_free.rs)<br>[Wasm](tests/vehicle_free.mjs) | [demo_VEH_WheeledJSON.cpp](../src/demos/vehicle/wheeled_models/demo_VEH_WheeledJSON.cpp)<br>Use the engine map and wheel brakes in a longer split-traction path-following test. |
| chrono_vehicle, tires and terrain<br>Partial P1 | [ChTire.cpp](../src/chrono_vehicle/wheeled_vehicle/ChTire.cpp)<br>[wheel.rs](src/wheel.rs) | [Native](tests/tire_methods.rs)<br>[Wasm](tests/tire_methods.mjs) | [utest_VEH_scm.cpp](../src/tests/unit_tests/vehicle/utest_VEH_scm.cpp)<br>Replay the 40 kg box drop with bulldozing and compare support force, settlement and displaced soil volume. |
| chrono_vehicle, tracked assembly<br>Partial P1 | [ChSprocketSinglePin.cpp](../src/chrono_vehicle/tracked_vehicle/sprocket/ChSprocketSinglePin.cpp)<br>[drive.rs](src/driveline/track/drive.rs) | [Native](tests/track_drive.rs)<br>[Wasm](tests/track_drive.mjs) | [demo_VEH_M113.cpp](../src/demos/vehicle/tracked_models/demo_VEH_M113.cpp)<br>Compare dynamic shoe loads over moving terrain with supported suspension. |
| chrono_models/vehicle<br>Partial P1 | [M113_Vehicle.cpp](../src/chrono_models/vehicle/m113/M113_Vehicle.cpp)<br>[components.rs](src/driveline/track/components.rs) | [Native](tests/m113_components.rs)<br>[Wasm](tests/m113_components.mjs) | [M113_Vehicle.h](../src/chrono_models/vehicle/m113/M113_Vehicle.h)<br>Check suspension travel, wheel loading and shoe contact in a rolling M113. |
| chrono_models/robot<br>Partial P1 | [IndustrialRobot6dof.cpp](../src/chrono_models/robot/industrial/IndustrialRobot6dof.cpp)<br>[drive.rs](src/industrial_arm/drive.rs) | [Native](tests/robot_torque.rs)<br>[Wasm](tests/robot_torque.mjs) | [demo_ROBOT_Industrial.cpp](../src/demos/robot/industrial/demo_ROBOT_Industrial.cpp)<br>Add base motion to the six-axis torque and payload replay. |
| chrono_vehicle/cosim<br>Partial P2 | [ChVehicleCosimTireNode.cpp](../src/chrono_vehicle/cosim/ChVehicleCosimTireNode.cpp)<br>[rig.rs](src/wheel/rig.rs) | [Native](tests/wheel_carrier.rs)<br>[Wasm](tests/wheel_carrier.mjs) | [demo_VEH_Cosim_WheelRig.cpp](../src/demos/vehicle/cosimulation/demo_VEH_Cosim_WheelRig.cpp)<br>Compare filtered drawbar pull and toe loading in a distributed solve. |

## Exchange

| Area | Implementation | Regressions | Next comparison |
| --- | --- | --- | --- |
| input_output, serialization<br>Partial P0 | [ChSystem.cpp](../src/chrono/physics/ChSystem.cpp)<br>[simulation.rs](src/chrono_archive/simulation.rs) | [Native](tests/archive_orbit.rs)<br>[Wasm](tests/archive_orbit.mjs) | [demo_CH_archive.cpp](../src/demos/core/demo_CH_archive.cpp)<br>Compare coupled angular and translational residuals after a multi-motor restart. |
| chrono_parsers<br>Partial P1 | [ChParserMbsYAML.cpp](../src/chrono_parsers/yaml/ChParserMbsYAML.cpp)<br>[motion.rs](src/mbs_yaml/cable/motion.rs) | [Native](tests/parser_cable_motion.rs)<br>[Wasm](tests/parser_cable_motion.mjs) | [demo_YAML_fea.cpp](../src/demos/yaml/demo_YAML_fea.cpp)<br>Check rotated attachments with transverse forces outside the XZ plane. |
| chrono_postprocess, importer_blender<br>Partial P2 | [ChBlender.cpp](../src/chrono_postprocess/ChBlender.cpp)<br>[blender.rs](src/assets/blender.rs) | [Native](tests/blender_maps.rs)<br>[Wasm](tests/blender_maps.mjs) | [demo_POST_blender.cpp](../src/demos/postprocess/demo_POST_blender.cpp)<br>Verify animated lights and cameras with texture updates after import. |
| chrono_fmi, chrono_vehicle/fmi<br>Partial P2 | [FMU_WheeledVehicle.cpp](../src/chrono_vehicle/fmi/cosim/fmu2_wheeled_vehicle/FMU_WheeledVehicle.cpp)<br>[vehicle.rs](src/fmi2/vehicle.rs) | [Native](tests/fmi_vehicle.rs)<br>[Wasm](tests/fmi_vehicle.mjs) | [demo_VEH_FMI2_WheeledVehicle_a.cpp](../src/demos/vehicle/fmi/cosim/demo_VEH_FMI2_WheeledVehicle_a.cpp)<br>Compare steering linkage and suspension travel with an independent tire FMU. |
| chrono_ros<br>Partial P2 | [ChROSLidarHandler.cpp](../src/chrono_ros/handlers/sensor/ChROSLidarHandler.cpp)<br>[vehicle.rs](src/ros/vehicle.rs) | [Native](tests/ros_vehicle.rs)<br>[Wasm](tests/ros_vehicle.mjs) | [demo_ROS_sensor.cpp](../src/demos/ros/demo_ROS_sensor.cpp)<br>Verify scan delivery and driver requests through external ROS 2 participants. |
| chrono_synchrono<br>Partial P2 | [SynMPICommunicator.cpp](../src/chrono_synchrono/communication/mpi/SynMPICommunicator.cpp)<br>[wire.rs](src/synchrono/wire.rs) | [Native](tests/synchrono_mpi.rs)<br>[Wasm](tests/synchrono_mpi.mjs) | [demo_SYN_wheeled.cpp](../src/demos/synchrono/mpi/demo_SYN_wheeled.cpp)<br>Run the Rust receiver over a live transport with disconnect, delay and late join. |
| chrono_swig<br>Partial P2 | [ChSystem.i](../src/chrono_swig/interface/core/ChSystem.i)<br>[checkpoint.rs](src/native/checkpoint.rs) | [Native](tests/mesh_vertex_spin.rs)<br>[Wasm](tests/mesh_vertex_spin.mjs) | [utest_JOINT_revolute.cpp](../src/tests/unit_tests/joints/utest_JOINT_revolute.cpp)<br>Check archive exchange with the original generated binding modules. |
| chrono_thirdparty<br>External | [reader.h](../src/chrono_thirdparty/rapidjson/reader.h)<br>— | —<br>— | [check-portable.sh](check-portable.sh)<br>Track RapidJSON’s archive dependency and license, then verify the native and Wasm packages build offline without vendored C++ headers. |


## Files and declarations

From the root of a full Git checkout, run `node rust/check-parity.mjs --files > files.csv`.
The export groups versioned C, C++, CUDA and interface files under `src/chrono*` by
their work queue. It omits demos, tests and build products. The area status in a
row applies to the queue as a whole. The module and replay columns list explicit
links in the core and industrial robot tables. A blank link means no entry in
those tables. Other regressions may cover the file.

Run `node rust/check-parity.mjs --declarations > declarations.csv` to combine
the header audits and filter by operation, implementation or missing evidence.
This export also works in the portable archive. The scalar thermal audit covers
the public declarations of `ChElementTetraCorot_4_P` only. Its header also
contains a mechanical element.

The [declaration summary](audits/README.md) separates Rust and JavaScript gaps
from missing evidence. The [audit directory](audits) contains tab-separated lists of reviewed declarations.
Each row gives a name, a one-based header line, the Rust and JavaScript equivalents
and the evidence or limitation. A missing binding, storage interface or overload
still counts as reviewed. Zero reviewed entries means the file awaits an audit.
The checker verifies declaration locations in a full checkout and checks referenced
Rust and test paths in both full and portable builds. Semantic equivalence still
requires review of the named operations and their tests.
