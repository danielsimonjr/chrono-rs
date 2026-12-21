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
| core, functions<br>Partial P0 | [ChFunctionSequence.cpp](../src/chrono/functions/ChFunctionSequence.cpp)<br>[sequence.rs](src/chrono_archive/sequence.rs) | [Native](tests/sequence_edit.rs)<br>[Wasm](tests/sequence_edit.mjs) | [demo_CH_functions.cpp](../src/demos/core/demo_CH_functions.cpp)<br>Share a sequence between motion commands, change a nested segment, and compare event times and derivatives after reload. |
| physics, shafts and hydraulics<br>Partial P1 | [ChShaftsGear.cpp](../src/chrono/physics/ChShaftsGear.cpp)<br>[gear_pair.rs](src/shaft/gear_pair.rs) | [Native](tests/shaft_gear.rs)<br>[Wasm](tests/shaft_gear.mjs) | [utest_CH_gears.cpp](../src/tests/unit_tests/physics/utest_CH_gears.cpp)<br>Extend the preload and reversal experiment to a three-shaft train with two compliant gear links. Compare transient tooth forces and dissipation. |
| particlefactory<br>Partial P1 | [ChParticleEmitter.h](../src/chrono/particlefactory/ChParticleEmitter.h)<br>[particle.rs](src/particle.rs) | [Native](tests/moving_emitter.rs)<br>[Wasm](tests/moving_emitter.mjs) | [demo_MBS_emit_processor.cpp](../src/demos/mbs/demo_MBS_emit_processor.cpp)<br>Repeat the moving-source test with jitter enabled and mixed creators. Compare birth-time offsets, angular velocities and mass distributions across seeds. |
| utils<br>Partial P1 | [ChControllers.cpp](../src/chrono/utils/ChControllers.cpp)<br>[steering.rs](src/controller/steering.rs) | [Native](tests/controller_steering.rs)<br>[Wasm](tests/controller_steering.mjs) | [demo_VEH_Controller_DLC.cpp](../src/demos/vehicle/controllers/demo_VEH_Controller_DLC.cpp)<br>Exercise the nearest-segment search across a closed path seam, a reverse maneuver and a controller reset. |

## Geometry

| Area | Implementation | Regressions | Next comparison |
| --- | --- | --- | --- |
| collision, physics contact<br>Partial P0 | [ChCollisionAlgorithmsBullet.cpp](../src/chrono/collision/bullet/ChCollisionAlgorithmsBullet.cpp)<br>[mesh_pair.rs](src/geometry/mesh/mesh_pair.rs) | [Native](tests/mesh_vertex_spin.rs)<br>[Wasm](tests/mesh_vertex_spin.mjs) | [demo_MBS_collision_trimesh.cpp](../src/demos/mbs/demo_MBS_collision_trimesh.cpp)<br>Roll two moving swept meshes across a three-way seam under combined rolling and spinning resistance. Separate the direct couple from the witness force moment. |
| geometry<br>Partial P1 | [ChLine.cpp](../src/chrono/geometry/ChLine.cpp)<br>[line_spline.rs](src/line_spline.rs) | [Native](tests/curve_distance.rs)<br>[Wasm](tests/curve_distance.mjs) | [ChLine.cpp](../src/chrono/geometry/ChLine.cpp)<br>Split a rational arc and compare points and tangents across the join and at the trimmed endpoints. |
| chrono_sensor<br>Partial P1 | [ChLidarSensor.cpp](../src/chrono_sensor/sensors/ChLidarSensor.cpp)<br>[lidar.rs](src/lidar.rs) | [Native](tests/lidar_beam.rs)<br>[Wasm](web/test.mjs) | [demo_SEN_lidar.cpp](../src/demos/sensor/demo_SEN_lidar.cpp)<br>Move one of the demo’s box walls and compare beam ranges and timestamps at the start and end of a collection window. |
| assets<br>Partial P2 | [ChVisualModel.cpp](../src/chrono/assets/ChVisualModel.cpp)<br>[assets.rs](src/assets.rs) | [Native](tests/asset_instances.rs)<br>[Wasm](tests/asset_instances.mjs) | [demo_IRR_assets.cpp](../src/demos/irrlicht/demo_IRR_assets.cpp)<br>Verify texture coordinates, normal transforms and nested parent motion on a shared visual mesh. |
| chrono_cascade<br>Partial P2 | [ChCascadeDoc.cpp](../src/chrono_cascade/ChCascadeDoc.cpp)<br>[step.rs](src/step.rs) | [Native](tests/cascade_step.rs)<br>[Wasm](tests/cascade_step.mjs) | [demo_CAS_stepfile.cpp](../src/demos/cascade/demo_CAS_stepfile.cpp)<br>Compare both parts’ centers of mass, full inertia tensors and principal moments at the density used by ChBodyEasyCascade. |
| chrono_irrlicht<br>Missing P2 | [ChVisualSystemIrrlicht.cpp](../src/chrono_irrlicht/ChVisualSystemIrrlicht.cpp)<br>— | —<br>— | [demo_IRR_paths.cpp](../src/demos/irrlicht/demo_IRR_paths.cpp)<br>Check the live Irrlicht event loop against the headless pause, single-step and reset replay, including actual projected pixels. |
| chrono_vsg<br>Missing P2 | [ChVisualSystemVSG.cpp](../src/chrono_vsg/ChVisualSystemVSG.cpp)<br>— | —<br>— | [demo_VSG_wave.cpp](../src/demos/vsg/demo_VSG_wave.cpp)<br>Compare rendered frames with CPU buffers at fixed phases and after reset, including visibility of multiple instances. |

## Solvers

| Area | Implementation | Regressions | Next comparison |
| --- | --- | --- | --- |
| solver<br>Partial P0 | [ChSolverADMM.cpp](../src/chrono/solver/ChSolverADMM.cpp)<br>[admm.rs](src/solver/admm.rs) | [Native](tests/solver_admm.rs)<br>[Wasm](tests/solver_admm.mjs) | [demo_MBS_convergence.cpp](../src/demos/mbs/demo_MBS_convergence.cpp)<br>Warm-start contact solves on consecutive steps, including bilateral rows, and compare residual histories and cone violations. |
| timestepper<br>Partial P0 | [ChTimestepperHHT.cpp](../src/chrono/timestepper/ChTimestepperHHT.cpp)<br>[control.rs](src/nonlinear/control.rs) | [Native](tests/step_control.rs)<br>[Wasm](tests/step_control.mjs) | [utest_CH_slider_pend.cpp](../src/tests/unit_tests/physics/utest_CH_slider_pend.cpp)<br>Repeat the fixed-step slider experiment with adaptive constrained HHT. Compare accepted times, retries, multipliers and energy. |
| chrono_modal<br>Partial P1 | [ChCmsAssembly.cpp](../src/chrono_modal/ChCmsAssembly.cpp)<br>[cms.rs](src/cms.rs) | [Native](tests/components.rs)<br>[Wasm](web/components.mjs) | [utest_MOD_slewing_beam.cpp](../src/tests/unit_tests/modal/utest_MOD_slewing_beam.cpp)<br>Compare Craig–Bampton tip deflection and motor torque with the full slewing beam during spin-up and after 15 seconds. |
| gpu, multicore_math<br>Partial P2 | [matrix.cpp](../src/chrono/multicore_math/matrix.cpp)<br>[multicore_math.rs](src/multicore_math.rs) | [Native](tests/multicore_svd.rs)<br>[Wasm](tests/multicore_svd.mjs) | [utest_MCORE_svd.cpp](../src/tests/unit_tests/multicore/utest_MCORE_svd.cpp)<br>Run the original CUDA SVD when its missing header is available. Compare signed reconstruction on extreme scales and degenerate inputs. |
| chrono_multicore<br>Partial P2 | [ChConstraintRigidRigid.cpp](../src/chrono_multicore/constraints/ChConstraintRigidRigid.cpp)<br>[multicore_contact.rs](src/multicore_contact.rs) | [Native](tests/multicore_contact.rs)<br>[Wasm](tests/multicore_contact.mjs) | [demo_MCORE_ballsNSC.cpp](../src/demos/multicore/demo_MCORE_ballsNSC.cpp)<br>Run the falling spheres in the fixed bin with one and eight workers and compare contact counts and settled heights. |
| chrono_mumps<br>Missing P2 | [ChMumpsEngine.cpp](../src/chrono_mumps/ChMumpsEngine.cpp)<br>— | —<br>— | [demo_MUMPS_MumpsEngine.cpp](../src/demos/mumps/demo_MUMPS_MumpsEngine.cpp)<br>Check the diagonal solve’s backward error and compare null-pivot diagnostics after zeroing the third diagonal entry. |
| chrono_pardisomkl<br>Missing P2 | [ChSolverPardisoMKL.cpp](../src/chrono_pardisomkl/ChSolverPardisoMKL.cpp)<br>— | —<br>— | [demo_FEA_abaqus_wheel.cpp](../src/demos/fea/demo_FEA_abaqus_wheel.cpp)<br>Compare solve residuals for consecutive 1 ms wheel steps with the sparsity pattern locked and with fresh symbolic analysis. |

## Continuum

| Area | Implementation | Regressions | Next comparison |
| --- | --- | --- | --- |
| fea, structures<br>Partial P1 | [ChElementBeamEuler.cpp](../src/chrono/fea/ChElementBeamEuler.cpp)<br>[beam.rs](src/beam.rs) | [Native](src/beam.rs)<br>[Wasm](web/test.mjs) | [utest_FEA_beams_static.cpp](../src/tests/unit_tests/fea/utest_FEA_beams_static.cpp)<br>Compare tip deflection for centered and offset Euler sections under the test’s compensating end torque across all five loads. |
| fea, materials and fields<br>Partial P1 | [ChContinuumMaterial.cpp](../src/chrono/fea/ChContinuumMaterial.cpp)<br>[plasticity.rs](src/plasticity.rs) | [Native](tests/field_plasticity.rs)<br>[Wasm](tests/field_plasticity.mjs) | [demo_FEA_thermal.cpp](../src/demos/fea/demo_FEA_thermal.cpp)<br>Apply transient surface heating to quadratic tetrahedra and compare flux, orientation and stored heat. |
| chrono_fsi/sph<br>Partial P1 | [SphForceWCSPH.cu](../src/chrono_fsi/sph/physics/SphForceWCSPH.cu)<br>[fluid.rs](src/fluid.rs) | [Native](tests/fluid_periodic.rs)<br>[Wasm](tests/fluid_density.mjs) | [demo_FSI-SPH_WaveTank.cpp](../src/demos/fsi/sph/demo_FSI-SPH_WaveTank.cpp)<br>Replay the fixed-step wave tank and compare piston force along X and its time integral over each wave period. |
| chrono_dem<br>Partial P1 | [ChDemSMCtrimesh.cu](../src/chrono_dem/gpu/ChDemSMCtrimesh.cu)<br>[contact.rs](src/dem/contact.rs) | [Native](tests/dem_meshes.rs)<br>[Wasm](tests/dem_meshes.mjs) | [utest_DEM_meshrolling.cpp](../src/tests/unit_tests/dem/utest_DEM_meshrolling.cpp)<br>Roll the sphere on one_facet.obj and compare angular speed, time to the kinetic energy threshold and final position. |
| chrono_peridynamics<br>Partial P1 | [ChMatterPeriBB.cpp](../src/chrono_peridynamics/ChMatterPeriBB.cpp)<br>[forces.rs](src/peridynamics/forces.rs) | [Native](tests/peridynamics.rs)<br>[Wasm](web/test.mjs) | [demo_PERI_fracture.cpp](../src/demos/peridynamics/demo_PERI_fracture.cpp)<br>Replay the sphere impact on the same node cloud and compare first fracture time and surviving bonds at a stretch limit of 0.005. |
| chrono_fsi/tdpf<br>Partial P2 | [ChFsiFluidSystemTDPF.cpp](../src/chrono_fsi/tdpf/ChFsiFluidSystemTDPF.cpp)<br>[tdpf.rs](src/tdpf.rs) | [Native](tests/tdpf_heave.rs)<br>[Wasm](tests/tdpf_heave.mjs) | [demo_FSI-TDPF_rm3_reg_waves.cpp](../src/demos/fsi/tdpf/demo_FSI-TDPF_rm3_reg_waves.cpp)<br>Record relative motion, reaction and cross-body radiation terms on the regular-wave RM3 model. |
| chrono_precice<br>Partial P2 | [ChPreciceAdapter.cpp](../src/chrono_precice/ChPreciceAdapter.cpp)<br>[coupling.rs](src/coupling.rs) | [Native](tests/coupling_buoyancy.rs)<br>[Wasm](tests/coupling_buoyancy.mjs) | [demo_PRECICE_sphere_drop.cpp](../src/demos/precice/demo_PRECICE_sphere_drop.cpp)<br>Run the two external participants, compare the delivered data against the in-process trace and verify a rejected implicit coupling window. |

## Dynamics

| Area | Implementation | Regressions | Next comparison |
| --- | --- | --- | --- |
| physics, bodies and joints<br>Partial P0 | [ChLinkLock.cpp](../src/chrono/physics/ChLinkLock.cpp)<br>[joints.rs](src/joints.rs) | [Native](tests/joint_universal.rs)<br>[Wasm](tests/joint_universal.mjs) | [utest_JOINT_universal.cpp](../src/tests/unit_tests/joints/utest_JOINT_universal.cpp)<br>Replace the fixed support with a second moving body and compare both anchor moments, relative rotations and drift over a full swing. |
| chrono_vehicle, wheeled assembly and driver<br>Partial P0 | [WheeledVehicle.cpp](../src/chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.cpp)<br>[wheeled.rs](src/wheeled.rs) | [Native](tests/vehicle_steering.rs)<br>[Wasm](tests/vehicle_steering.mjs) | [demo_VEH_WheeledJSON.cpp](../src/demos/vehicle/wheeled_models/demo_VEH_WheeledJSON.cpp)<br>Advance a complete JSON vehicle through a steering sweep with a moving chassis and driven tires. Compare wheel centers, suspension loads and yaw. |
| chrono_vehicle, tires and terrain<br>Partial P1 | [ChTire.cpp](../src/chrono_vehicle/wheeled_vehicle/ChTire.cpp)<br>[disc.rs](src/terrain/disc.rs) | [Native](tests/tire_sweep.rs)<br>[Wasm](tests/tire_sweep.mjs) | [utest_VEH_scm.cpp](../src/tests/unit_tests/vehicle/utest_VEH_scm.cpp)<br>Replay the 40 kg box drop with bulldozing and compare support force, settlement and displaced soil volume. |
| chrono_vehicle, tracked assembly<br>Partial P1 | [ChTrackDrivelineBDS.cpp](../src/chrono_vehicle/tracked_vehicle/driveline/ChTrackDrivelineBDS.cpp)<br>[track.rs](src/driveline/track.rs) | [Native](tests/track.rs)<br>[Wasm](web/test.mjs) | [demo_VEH_M113.cpp](../src/demos/vehicle/tracked_models/demo_VEH_M113.cpp)<br>Apply differential braking to the single-pin M113 and compare sprocket speeds, shoe-chain closure and track tension through the turn. |
| chrono_models/vehicle<br>Partial P1 | [HMMWV_VehicleFull.cpp](../src/chrono_models/vehicle/hmmwv/HMMWV_VehicleFull.cpp)<br>[hmmwv.rs](src/hmmwv.rs) | [Native](tests/hmmwv_full.rs)<br>[Wasm](web/test.mjs) | [demo_VEH_Controller_DLC.cpp](../src/demos/vehicle/controllers/demo_VEH_Controller_DLC.cpp)<br>Fit both full HMMWVs with Fiala tires, compare static wheel loads and replay the same lane-change inputs to measure yaw and lateral displacement. |
| chrono_models/robot<br>Partial P1 | [IndustrialRobot6dof.cpp](../src/chrono_models/robot/industrial/IndustrialRobot6dof.cpp)<br>[industrial_arm.rs](src/industrial_arm.rs) | [Native](tests/robot_arm.rs)<br>[Wasm](tests/robot_arm.mjs) | [demo_ROBOT_Industrial.cpp](../src/demos/robot/industrial/demo_ROBOT_Industrial.cpp)<br>Reverse the six-axis arm trajectory under acceleration and compare measured joint angles and motor torques through the reversal. |
| chrono_vehicle/cosim<br>Partial P2 | [ChVehicleCosimTireNode.cpp](../src/chrono_vehicle/cosim/ChVehicleCosimTireNode.cpp)<br>[rig.rs](src/wheel/rig.rs) | [Native](tests/wheel_rig.rs)<br>[Wasm](tests/wheel_rig.mjs) | [demo_VEH_Cosim_WheelRig.cpp](../src/demos/vehicle/cosimulation/demo_VEH_Cosim_WheelRig.cpp)<br>Repeat the imposed slip experiment on a dynamic carrier with distributed tire and terrain nodes. Compare exchanged work at communication boundaries. |

## Exchange

| Area | Implementation | Regressions | Next comparison |
| --- | --- | --- | --- |
| input_output, serialization<br>Partial P0 | [ChArchiveJSON.cpp](../src/chrono/serialization/ChArchiveJSON.cpp)<br>[chrono_archive.rs](src/chrono_archive.rs) | [Native](tests/archive_restart.rs)<br>[Wasm](tests/archive_restart.mjs) | [demo_CH_archive.cpp](../src/demos/core/demo_CH_archive.cpp)<br>Load a flywheel and a second body through an offset revolute joint. Compare the shared command graph, anchor pose and torque through export and restart. |
| chrono_parsers<br>Partial P1 | [ChParserOpenSim.cpp](../src/chrono_parsers/ChParserOpenSim.cpp)<br>[opensim.rs](src/opensim.rs) | [Native](tests/parser_opensim.rs)<br>[Wasm](tests/parser_opensim.mjs) | [demo_YAML_mbs.cpp](../src/demos/yaml/demo_YAML_mbs.cpp)<br>Load mbs.yaml with the slider-crank and nonstiff solver. Compare body counts, motor commands, initial poses and first-step motion. |
| chrono_postprocess, importer_blender<br>Partial P2 | [ChBlender.cpp](../src/chrono_postprocess/ChBlender.cpp)<br>[blender.rs](src/assets/blender.rs) | [Native](tests/blender_export.rs)<br>[Wasm](tests/blender_export.mjs) | [demo_POST_blender.cpp](../src/demos/postprocess/demo_POST_blender.cpp)<br>Compare texture coordinates and material updates after loading an animated assembly in Blender. |
| chrono_fmi, chrono_vehicle/fmi<br>Partial P2 | [FMU_WheeledVehicle.cpp](../src/chrono_vehicle/fmi/cosim/fmu2_wheeled_vehicle/FMU_WheeledVehicle.cpp)<br>[fmi2.rs](src/fmi2.rs) | [Native](tests/fmi_drive.rs)<br>[Wasm](tests/fmi_drive.mjs) | [demo_VEH_FMI2_WheeledVehicle_a.cpp](../src/demos/vehicle/fmi/cosim/demo_VEH_FMI2_WheeledVehicle_a.cpp)<br>Run the wheeled vehicle FMU in an independent host with steering and asymmetric wheel loads. Compare chassis motion and shaft responses. |
| chrono_ros<br>Partial P2 | [ChROSIMUHandler.cpp](../src/chrono_ros/handlers/sensor/ChROSIMUHandler.cpp)<br>[ros.rs](src/ros.rs) | [Native](tests/ros_imu.rs)<br>[Wasm](tests/ros_imu.mjs) | [demo_ROS_sensor.cpp](../src/demos/ros/demo_ROS_sensor.cpp)<br>Deliver the same encapsulated IMU messages to a ROS 2 subscriber and compare simulation time, frame IDs and acceleration on the receiving side. |
| chrono_synchrono<br>Partial P2 | [SynWheeledVehicleAgent.cpp](../src/chrono_synchrono/agent/SynWheeledVehicleAgent.cpp)<br>[synchrono.rs](src/synchrono.rs) | [Native](tests/synchrono_wheeled.rs)<br>[Wasm](tests/synchrono_wheeled.mjs) | [demo_SYN_wheeled.cpp](../src/demos/synchrono/mpi/demo_SYN_wheeled.cpp)<br>Run two MPI ranks and compare each remote vehicle pose with its owner’s timestamped pose at every 10 ms heartbeat. |
| chrono_swig<br>Partial P2 | [ChSystem.i](../src/chrono_swig/interface/core/ChSystem.i)<br>[native.rs](src/native.rs) | [Native](tests/binding_pendulum.rs)<br>[Wasm](tests/binding_pendulum.mjs) | [utest_JOINT_revolute.cpp](../src/tests/unit_tests/joints/utest_JOINT_revolute.cpp)<br>Add a stop to the pendulum and compare the contact impulse and motion in both language clients after restart. |
| chrono_thirdparty<br>External | [reader.h](../src/chrono_thirdparty/rapidjson/reader.h)<br>— | —<br>— | [check-portable.sh](check-portable.sh)<br>Track RapidJSON’s archive dependency and license, then verify the native and Wasm packages build offline without vendored C++ headers. |
