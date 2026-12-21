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
| core, functions<br>Partial P0 | [ChMatrix33.h](../src/chrono/core/ChMatrix33.h)<br>[mbd_matrix.rs](src/mbd_matrix.rs) | [Native](tests/core_matrix33_raw.rs)<br>[Wasm](tests/core_matrix33_raw.mjs) | [ChMatrixMBD.h](../src/chrono/core/ChMatrixMBD.h)<br>Check signs, storage order and cancellation for Gl, Gl transpose and quaternion products. |
| physics, shafts and hydraulics<br>Partial P1 | [ChShaft.cpp](../src/chrono/physics/ChShaft.cpp)<br>[motion.rs](src/shaft/motion.rs) | [Native](tests/shaft_motion.rs)<br>[Wasm](tests/shaft_motion.mjs) | [ChShaftsGear.cpp](../src/chrono/physics/ChShaftsGear.cpp)<br>Vary the gear ratio and stiffness under load. Compare phase drift and recovery after disabling and reconnecting shafts. |
| particlefactory<br>Partial P1 | [ChParticleEmitter.h](../src/chrono/particlefactory/ChParticleEmitter.h)<br>[particle.rs](src/particle.rs) | [Native](tests/mixed_emitter.rs)<br>[Wasm](tests/mixed_emitter.mjs) | [demo_MBS_emit_processor.cpp](../src/demos/mbs/demo_MBS_emit_processor.cpp)<br>Compare the active mass, detector traffic and family proportions when emitted bodies collide with a moving collector. |
| utils<br>Partial P1 | [ChControllers.cpp](../src/chrono/utils/ChControllers.cpp)<br>[steering.rs](src/controller/steering.rs) | [Native](tests/controller_loop.rs)<br>[Wasm](tests/controller_loop.mjs) | [demo_VEH_Controller_DLC.cpp](../src/demos/vehicle/controllers/demo_VEH_Controller_DLC.cpp)<br>Compare steering filtering, lateral error and controller derivatives through steering reversals in a double lane change. |

## Geometry

| Area | Implementation | Regressions | Next comparison |
| --- | --- | --- | --- |
| collision, physics contact<br>Partial P0 | [ChTriangleMeshConnected.cpp](../src/chrono/geometry/ChTriangleMeshConnected.cpp)<br>[connected.rs](src/surface/connected.rs) | [Native](tests/mesh_connected.rs)<br>[Wasm](tests/mesh_connected.mjs) | [ChTriangleMeshConnected.cpp](../src/chrono/geometry/ChTriangleMeshConnected.cpp)<br>Split a shared edge and verify adjacent triangles, attribute interpolation and a second split after the edit. |
| geometry<br>Partial P1 | [ChLineNurbs.cpp](../src/chrono/geometry/ChLineNurbs.cpp)<br>[split.rs](src/nurbs/split.rs) | [Native](tests/nurbs_split.rs)<br>[Wasm](tests/nurbs_split.mjs) | [ChLine.cpp](../src/chrono/geometry/ChLine.cpp)<br>Elevate a weighted arc with unequal spans and compare points and two derivatives in original knot coordinates. |
| chrono_sensor<br>Partial P1 | [ChLidarSensor.cpp](../src/chrono_sensor/sensors/ChLidarSensor.cpp)<br>[window.rs](src/lidar/window.rs) | [Native](tests/lidar_window.rs)<br>[Wasm](tests/lidar_window.mjs) | [demo_SEN_lidar.cpp](../src/demos/sensor/demo_SEN_lidar.cpp)<br>Repeat the moving-wall experiment with OptiX and compare per-column timestamps, intensity, range and object labels. |
| assets<br>Partial P2 | [ChVisualModel.cpp](../src/chrono/assets/ChVisualModel.cpp)<br>[assets.rs](src/assets.rs) | [Native](tests/asset_instances.rs)<br>[Wasm](tests/asset_instances.mjs) | [demo_IRR_assets.cpp](../src/demos/irrlicht/demo_IRR_assets.cpp)<br>Verify texture coordinates, normal transforms and nested parent motion on a shared visual mesh. |
| chrono_cascade<br>Partial P2 | [ChCascadeDoc.cpp](../src/chrono_cascade/ChCascadeDoc.cpp)<br>[step.rs](src/step.rs) | [Native](tests/cascade_step.rs)<br>[Wasm](tests/cascade_step.mjs) | [demo_CAS_stepfile.cpp](../src/demos/cascade/demo_CAS_stepfile.cpp)<br>Compare both parts’ centers of mass, full inertia tensors and principal moments at the density used by ChBodyEasyCascade. |
| chrono_irrlicht<br>Missing P2 | [ChVisualSystemIrrlicht.cpp](../src/chrono_irrlicht/ChVisualSystemIrrlicht.cpp)<br>— | —<br>— | [demo_IRR_paths.cpp](../src/demos/irrlicht/demo_IRR_paths.cpp)<br>Check the live Irrlicht event loop against the headless pause, single-step and reset replay, including actual projected pixels. |
| chrono_vsg<br>Missing P2 | [ChVisualSystemVSG.cpp](../src/chrono_vsg/ChVisualSystemVSG.cpp)<br>— | —<br>— | [demo_VSG_wave.cpp](../src/demos/vsg/demo_VSG_wave.cpp)<br>Compare rendered frames with CPU buffers at fixed phases and after reset, including visibility of multiple instances. |

## Solvers

| Area | Implementation | Regressions | Next comparison |
| --- | --- | --- | --- |
| solver<br>Partial P0 | [ChSolverBB.cpp](../src/chrono/solver/ChSolverBB.cpp)<br>[chrono.rs](src/solver/bb/chrono.rs) | [Native](tests/solver_bb.rs)<br>[Wasm](tests/solver_bb.mjs) | [ChSolverBB.cpp](../src/chrono/solver/ChSolverBB.cpp)<br>Test Armijo settings, tolerance, preconditioning and a mixed solve before and after archive reload. |
| timestepper<br>Partial P0 | [ChTimestepperHHT.cpp](../src/chrono/timestepper/ChTimestepperHHT.cpp)<br>[constrained_hht.rs](src/constrained_hht.rs) | [Native](tests/slider_control.rs)<br>[Wasm](tests/slider_control.mjs) | [utest_CH_slider_pend.cpp](../src/tests/unit_tests/physics/utest_CH_slider_pend.cpp)<br>Retain the full multiplier basis and compare LinkMate and LinkLock retry decisions at the slider stiffness transition. |
| chrono_modal<br>Partial P1 | [ChFfrfBody.cpp](../src/chrono/fea/ChFfrfBody.cpp)<br>[ffrf.rs](src/ffrf.rs) | [Native](tests/modal_ffrf.rs)<br>[Wasm](tests/modal_ffrf.mjs) | [utest_MOD_slewing_beam.cpp](../src/tests/unit_tests/modal/utest_MOD_slewing_beam.cpp)<br>Couple all eight components and compare tip deflection and motor torque during spin-up and after 15 seconds. |
| gpu, multicore_math<br>Partial P2 | [matrix.cpp](../src/chrono/multicore_math/matrix.cpp)<br>[multicore_math.rs](src/multicore_math.rs) | [Native](tests/multicore_svd.rs)<br>[Wasm](tests/multicore_svd.mjs) | [utest_MCORE_svd.cpp](../src/tests/unit_tests/multicore/utest_MCORE_svd.cpp)<br>Run the original CUDA SVD when its missing header is available. Compare signed reconstruction on extreme scales and degenerate inputs. |
| chrono_multicore<br>Partial P2 | [ChConstraintRigidRigid.cpp](../src/chrono_multicore/constraints/ChConstraintRigidRigid.cpp)<br>[multicore_contact.rs](src/multicore_contact.rs) | [Native](tests/multicore_contact.rs)<br>[Wasm](tests/multicore_contact.mjs) | [demo_MCORE_ballsNSC.cpp](../src/demos/multicore/demo_MCORE_ballsNSC.cpp)<br>Run the falling spheres in the fixed bin with one and eight workers and compare contact counts and settled heights. |
| chrono_mumps<br>Missing P2 | [ChMumpsEngine.cpp](../src/chrono_mumps/ChMumpsEngine.cpp)<br>— | —<br>— | [demo_MUMPS_MumpsEngine.cpp](../src/demos/mumps/demo_MUMPS_MumpsEngine.cpp)<br>Extend the diagonal engine comparison to a symmetric indefinite system with pivot permutations and multiple right-hand sides. |
| chrono_pardisomkl<br>Missing P2 | [ChSolverPardisoMKL.cpp](../src/chrono_pardisomkl/ChSolverPardisoMKL.cpp)<br>— | —<br>— | [demo_FEA_abaqus_wheel.cpp](../src/demos/fea/demo_FEA_abaqus_wheel.cpp)<br>Compare solve residuals for consecutive 1 ms wheel steps with the sparsity pattern locked and with fresh symbolic analysis. |

## Continuum

| Area | Implementation | Regressions | Next comparison |
| --- | --- | --- | --- |
| fea, structures<br>Partial P1 | [ChElementBeamEuler.cpp](../src/chrono/fea/ChElementBeamEuler.cpp)<br>[beam.rs](src/beam.rs) | [Native](tests/beam_transient.rs)<br>[Wasm](tests/beam_transient.mjs) | [utest_FEA_beams_static.cpp](../src/tests/unit_tests/fea/utest_FEA_beams_static.cpp)<br>Refine a rotating eccentric beam with gyroscopic loads. Compare dominant frequency and transient support reactions against a corotating assembly. |
| fea, materials and fields<br>Partial P1 | [ChElementTetraCorot_4.cpp](../src/chrono/fea/ChElementTetraCorot_4.cpp)<br>[element.rs](src/thermal/element.rs) | [Native](tests/thermal_element.rs)<br>[Wasm](tests/thermal_element.mjs) | [demo_FEA_thermal.cpp](../src/demos/fea/demo_FEA_thermal.cpp)<br>Verify point loads with transient prescribed temperatures and variable capacity. |
| chrono_fsi/sph<br>Partial P1 | [SphForceWCSPH.cu](../src/chrono_fsi/sph/physics/SphForceWCSPH.cu)<br>[piston.rs](src/fluid/piston.rs) | [Native](tests/fluid_piston.rs)<br>[Wasm](tests/fluid_piston.mjs) | [demo_FSI-SPH_WaveTank.cpp](../src/demos/fsi/sph/demo_FSI-SPH_WaveTank.cpp)<br>Repeat the reduced piston test in the full wave tank and compare surface height, piston load and cycle impulse. |
| chrono_dem<br>Partial P1 | [ChDemSMCtrimesh.cu](../src/chrono_dem/gpu/ChDemSMCtrimesh.cu)<br>[contact.rs](src/dem/contact.rs) | [Native](tests/dem_mesh_rolling.rs)<br>[Wasm](tests/dem_mesh_rolling.mjs) | [utest_DEM_meshrolling.cpp](../src/tests/unit_tests/dem/utest_DEM_meshrolling.cpp)<br>Cross a mesh edge after rolling on the single facet and compare torque, energy decay and stopping time with CUDA. |
| chrono_peridynamics<br>Partial P1 | [ChMatterPeriBB.cpp](../src/chrono_peridynamics/ChMatterPeriBB.cpp)<br>[peridynamics.rs](src/peridynamics.rs) | [Native](tests/peri_fracture.rs)<br>[Wasm](tests/peri_fracture.mjs) | [demo_PERI_fracture.cpp](../src/demos/peridynamics/demo_PERI_fracture.cpp)<br>Use two layers of dissimilar material and compare interface traction, crack onset and surviving bonds. |
| chrono_fsi/tdpf<br>Partial P2 | [ChFsiFluidSystemTDPF.cpp](../src/chrono_fsi/tdpf/ChFsiFluidSystemTDPF.cpp)<br>[tdpf.rs](src/tdpf.rs) | [Native](tests/tdpf_heave.rs)<br>[Wasm](tests/tdpf_heave.mjs) | [demo_FSI-TDPF_rm3_reg_waves.cpp](../src/demos/fsi/tdpf/demo_FSI-TDPF_rm3_reg_waves.cpp)<br>Record relative motion, reaction and cross-body radiation terms on the regular-wave RM3 model. |
| chrono_precice<br>Partial P2 | [ChPreciceAdapter.cpp](../src/chrono_precice/ChPreciceAdapter.cpp)<br>[coupling.rs](src/coupling.rs) | [Native](tests/coupling_buoyancy.rs)<br>[Wasm](tests/coupling_buoyancy.mjs) | [demo_PRECICE_sphere_drop.cpp](../src/demos/precice/demo_PRECICE_sphere_drop.cpp)<br>Run the two external participants, compare the delivered data against the in-process trace and verify a rejected implicit coupling window. |

## Dynamics

| Area | Implementation | Regressions | Next comparison |
| --- | --- | --- | --- |
| physics, bodies and joints<br>Partial P0 | [ChLinkLock.cpp](../src/chrono/physics/ChLinkLock.cpp)<br>[joints.rs](src/joints.rs) | [Native](tests/joint_loop.rs)<br>[Wasm](tests/joint_loop.mjs) | [utest_JOINT_prismatic.cpp](../src/tests/unit_tests/joints/utest_JOINT_prismatic.cpp)<br>Add a linear motor to the sliding loop and check actuator work and internal constraint work through two reversals. |
| chrono_vehicle, wheeled assembly and driver<br>Partial P0 | [ChShaftsDriveline2WD.cpp](../src/chrono_vehicle/wheeled_vehicle/driveline/ChShaftsDriveline2WD.cpp)<br>[torque.rs](src/driveline/torque.rs) | [Native](tests/vehicle_free.rs)<br>[Wasm](tests/vehicle_free.mjs) | [demo_VEH_WheeledJSON.cpp](../src/demos/vehicle/wheeled_models/demo_VEH_WheeledJSON.cpp)<br>Change steering input in response to lateral error. Compare yaw, lateral acceleration and tire loads. |
| chrono_vehicle, tires and terrain<br>Partial P1 | [ChTire.cpp](../src/chrono_vehicle/wheeled_vehicle/ChTire.cpp)<br>[wheel.rs](src/wheel.rs) | [Native](tests/tire_methods.rs)<br>[Wasm](tests/tire_methods.mjs) | [utest_VEH_scm.cpp](../src/tests/unit_tests/vehicle/utest_VEH_scm.cpp)<br>Replay the 40 kg box drop with bulldozing and compare support force, settlement and displaced soil volume. |
| chrono_vehicle, tracked assembly<br>Partial P1 | [ChSprocketSinglePin.cpp](../src/chrono_vehicle/tracked_vehicle/sprocket/ChSprocketSinglePin.cpp)<br>[single_pin.rs](src/driveline/track/single_pin.rs) | [Native](tests/track_sprocket.rs)<br>[Wasm](tests/track_sprocket.mjs) | [demo_VEH_M113.cpp](../src/demos/vehicle/tracked_models/demo_VEH_M113.cpp)<br>Apply differential braking to a moving M113 and compare track tension, tooth reactions and sprocket speeds. |
| chrono_models/vehicle<br>Partial P1 | [HMMWV_VehicleFull.cpp](../src/chrono_models/vehicle/hmmwv/HMMWV_VehicleFull.cpp)<br>[hmmwv.rs](src/hmmwv.rs) | [Native](tests/hmmwv_full.rs)<br>[Wasm](web/test.mjs) | [demo_VEH_Controller_DLC.cpp](../src/demos/vehicle/controllers/demo_VEH_Controller_DLC.cpp)<br>Fit both full HMMWVs with Fiala tires, compare static wheel loads and replay the same lane-change inputs to measure yaw and lateral displacement. |
| chrono_models/robot<br>Partial P1 | [IndustrialRobot6dof.cpp](../src/chrono_models/robot/industrial/IndustrialRobot6dof.cpp)<br>[industrial_arm.rs](src/industrial_arm.rs) | [Native](tests/robot_reversal.rs)<br>[Wasm](tests/robot_reversal.mjs) | [demo_ROBOT_Industrial.cpp](../src/demos/robot/industrial/demo_ROBOT_Industrial.cpp)<br>Drive the loaded six-axis arm with commanded torques. Compare joint drift, tracking errors and reaction forces through reversal. |
| chrono_vehicle/cosim<br>Partial P2 | [ChVehicleCosimTireNode.cpp](../src/chrono_vehicle/cosim/ChVehicleCosimTireNode.cpp)<br>[rig.rs](src/wheel/rig.rs) | [Native](tests/wheel_rig.rs)<br>[Wasm](tests/wheel_rig.mjs) | [demo_VEH_Cosim_WheelRig.cpp](../src/demos/vehicle/cosimulation/demo_VEH_Cosim_WheelRig.cpp)<br>Repeat the imposed slip experiment on a dynamic carrier with distributed tire and terrain nodes. Compare exchanged work at communication boundaries. |

## Exchange

| Area | Implementation | Regressions | Next comparison |
| --- | --- | --- | --- |
| input_output, serialization<br>Partial P0 | [ChArchiveJSON.cpp](../src/chrono/serialization/ChArchiveJSON.cpp)<br>[math_archive.rs](src/chrono_archive/math_archive.rs) | [Native](tests/archive_math.rs)<br>[Wasm](tests/archive_math.mjs) | [demo_CH_archive.cpp](../src/demos/core/demo_CH_archive.cpp)<br>Check multiple records with repeated class versions and references to the same moving frame. |
| chrono_parsers<br>Partial P1 | [ChParserMbsYAML.cpp](../src/chrono_parsers/yaml/ChParserMbsYAML.cpp)<br>[mbs_yaml.rs](src/mbs_yaml.rs) | [Native](tests/parser_yaml.rs)<br>[Wasm](tests/parser_yaml.mjs) | [demo_YAML_fea.cpp](../src/demos/yaml/demo_YAML_fea.cpp)<br>Compare cable-node topology, supports, initial positions and gravitational deflection for the cable model. |
| chrono_postprocess, importer_blender<br>Partial P2 | [ChBlender.cpp](../src/chrono_postprocess/ChBlender.cpp)<br>[blender.rs](src/assets/blender.rs) | [Native](tests/blender_export.rs)<br>[Wasm](tests/blender_export.mjs) | [demo_POST_blender.cpp](../src/demos/postprocess/demo_POST_blender.cpp)<br>Compare texture coordinates and material updates after loading an animated assembly in Blender. |
| chrono_fmi, chrono_vehicle/fmi<br>Partial P2 | [FMU_WheeledVehicle.cpp](../src/chrono_vehicle/fmi/cosim/fmu2_wheeled_vehicle/FMU_WheeledVehicle.cpp)<br>[fmi2.rs](src/fmi2.rs) | [Native](tests/fmi_drive.rs)<br>[Wasm](tests/fmi_drive.mjs) | [demo_VEH_FMI2_WheeledVehicle_a.cpp](../src/demos/vehicle/fmi/cosim/demo_VEH_FMI2_WheeledVehicle_a.cpp)<br>Run the wheeled vehicle FMU in an independent host with steering and asymmetric wheel loads. Compare chassis motion and shaft responses. |
| chrono_ros<br>Partial P2 | [ChROSIMUHandler.cpp](../src/chrono_ros/handlers/sensor/ChROSIMUHandler.cpp)<br>[ros.rs](src/ros.rs) | [Native](tests/ros_imu.rs)<br>[Wasm](tests/ros_imu.mjs) | [demo_ROS_sensor.cpp](../src/demos/ros/demo_ROS_sensor.cpp)<br>Deliver the same encapsulated IMU messages to a ROS 2 subscriber and compare simulation time, frame IDs and acceleration on the receiving side. |
| chrono_synchrono<br>Partial P2 | [SynWheeledVehicleAgent.cpp](../src/chrono_synchrono/agent/SynWheeledVehicleAgent.cpp)<br>[synchrono.rs](src/synchrono.rs) | [Native](tests/synchrono_wheeled.rs)<br>[Wasm](tests/synchrono_wheeled.mjs) | [demo_SYN_wheeled.cpp](../src/demos/synchrono/mpi/demo_SYN_wheeled.cpp)<br>Run two MPI ranks and compare each remote vehicle pose with its owner’s timestamped pose at every 10 ms heartbeat. |
| chrono_swig<br>Partial P2 | [ChSystem.i](../src/chrono_swig/interface/core/ChSystem.i)<br>[mesh.rs](src/native/mesh.rs) | [Native](tests/mesh_vertex_spin.rs)<br>[Wasm](tests/mesh_vertex_spin.mjs) | [utest_JOINT_revolute.cpp](../src/tests/unit_tests/joints/utest_JOINT_revolute.cpp)<br>Restore a two-body contact in a second language and compare motion, each witness and both net wrenches through separation. |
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
