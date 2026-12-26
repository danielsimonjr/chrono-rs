READY: b6bf1314205de6210e79267a8e9bf71cc6df137c

# Lane vehicle-cosim

Branch `rust-vehicle-cosim`.

## Last gate, run on b6bf131420

`origin/main` was merged once, at the start (681c9c0c37). The first run stopped at step 3: a test of the road ground still used the line shape as it was before the merge. b6bf131420 repairs it, and the whole gate ran again on that commit.

| Step | Result |
| --- | --- |
| 1 cargo fmt --check | pass |
| 2 cargo doc, warnings refused | pass |
| 3 cargo clippy --all-targets | pass |
| 4 cargo test --locked --no-fail-fast | 7225 passed, 0 failed, 1 ignored, 1145 result lines |
| 5 cargo clippy, wasm32 | pass |
| 6 package.sh --runtime, check-wasm.sh | pass (web/test.mjs and boundary_fuzz.mjs run in it) |
| 7 Prepare standalone package | every command passes; see below |
| 8 check-portable.sh | pass |
| check-parity.mjs | pass |

Step 7 returned 2 the first time, at its last command: `cmp ../target/wasm.bin ../target/replay.bin`. The first file comes from another step of rust.yml, "Verify native and WebAssembly checkpoint exchange", which the gate list does not name. After the checkpoint commands of that step the two files are equal.

`wheeled_sync` and `vehicle_cosim_wheeled`, known as failing on Linux, pass at this commit.

Not run: the other steps of rust.yml (Python and C# bindings, the browser and WebGPU jobs, the whole suite from the source package).

Beyond the list: ten test files of the lane (54 tests) pass from the unpacked archive of rust/package-source.sh, so the data files that they read are packaged.

## Open rows

| Folder | Before | After |
| --- | ---: | ---: |
| src/chrono_vehicle/cosim (all subfolders) | 142 | 41 |
| src/chrono_vehicle/fmi | 11 | 0 |
| src/chrono_vehicle/terrain | 28 | 0 |
| src/chrono_vehicle/wheeled_vehicle (all subfolders) | 58 | 14 |
| Sum | 239 | 55 |

11 of the 55 are rows of the first audits. 44 are rows of the three headers of issue 379, which had no audit: they are audited, and most of their code is NOT ported.

## Ported

Largest errors against the compiled C++. Wasm is equal unless noted.

| Classes | Fixture in rust/tests | Largest error |
| --- | --- | --- |
| Terrain nodes SCM and Rigid, MESH interface, obstacles | vehicle-cosim-terrain-nodes | SCM 3.2e-15; rigid 1.9e-4; closed loop 2.7e-5; obstacle 4.4e-9 m, 6.1e-4 in its largest column |
| Granular nodes OMP and DEM | vehicle-cosim-granular-nodes, -dem | nodes: no difference; DEM contact law 6.2e-9 relative |
| Rig node | vehicle_cosim_rig | pose 1.4e-13, velocity 5.7e-10, reaction 5.6e-5 N; HMMWV with a fixed chassis 4.0e-8 |
| Rover nodes (2719 rows) | vehicle_cosim_rover | Viper 2.1e-15 m, 6.9e-11 rad/s; Curiosity 8.6e-11 m, 1.3e-6 rad/s |
| SCM step report and node forces | vehicle_cosim_scm | load 3.4e-13, forces 1.1e-13, text equal byte by byte |
| RandomSurfaceTerrain, ObsModTerrain ground (3785 rows) | terrain_road_ground | shapes 2.2e-15, contacts 5.5e-6 |
| CRMTerrain with a vehicle | crm_terrain | 9.2e-14 relative |
| ChSuspensionTestRig | suspension_rig_model | position 6.9e-9 m, axis 5.0e-8, velocity 5.4e-6, tire force 2.7e-2 of 3.3e5 N, actuator 4.9e-2 of 5e5 N |
| ChWheelTestRig (463 rows, 345 states, nine runs) | wheel_rig_model | position 1.1e-7 m, rotation 5.3e-7, velocity 5.2e-6, spin 1.2e-4 rad/s, steering map 2.9e-8, carrier force 2.4e-2 N, tire force 0.38 N, tire moment 0.91 N m |
| Vehicle output records (7993 rows) | vehicle_record | 8.9e-16 |
| Trailer | trailer-hitch, trailer-fifth | 0 |
| FMU_Powertrain (2960 rows), FMU_WheeledVehiclePtrain (58 rows) | fmu-powertrain, fmu-vehicle-ptrain | torque 4.0e-10 N m, motor 1.5e-12 rad/s; vehicle 1.4e-15 m, wheels 5.4e-13 m, 3.4e-9 rad/s |

Memory of the Wasm instance: SCM 87.9 MiB, granular SMC 81.8 (8000 particles), CRM drive 76.4, rigid 45.1, NSC 43.8 (3200), road ground 35.2, DEM 23.1 (16000), rover 22.8, FMU 5.8, wheel rig 4.3, rig node 3.2. The 600-opening leak check of vehicle_cosim_granular_omp.mjs and its limits are unchanged.

In wheel run 2 the tire is a cylinder that would lie flat on a flat patch. There Bullet makes 1 contact and the port 3, so the run has a camber of 0.1 to make the contact unique. The flat case is listed below as a defect of the collision lane and has no replay here.

## Open, and what each item needs

- OutputVisualizationData of the Rigid (80), GranularOMP (140) and GranularDEM (125) nodes. This departs from LEAD.md, which says to use `write_visualization_assets` if it is in main at the last gate. It is in main and it is not used: the lane had stopped new ports for its last gate. Nothing else blocks the rows. They need a call of it over the tagged bodies, an export, and a text row in the three generators.
- ChVehicleCosimTireNode.h:81 EnableTirePressure and 17 rows of ChVehicleCosimTireNodeFlexible: the joined step of system and FEA mesh (rust-system-mesh).
- ChVehicleCosimTerrainNodeGranularSPH, 20 rows: a terrain node over crm_terrain, its specification reader, SPH boundary markers on a triangle mesh.
- ChSolidFEATire, 7 rows: a tetrahedral tire mesh (SolidFEATire.h has no audit and no port).
- ChWheelTestRig: 378 SetTerrainCRM needs the CRM parameters and a run on CRM soil; 316 SetVisualizationType needs the list of display shapes. The rig on a granular patch is not built either; rust/README.md says so.
- ChDeformableTire 82, 87: checkpoint of a mesh in a running system. ChFEATire 53, 79, 82: visual shapes of an FEA mesh.

## C++ defects

Paths below are in src/chrono_vehicle unless noted.

- cosim/ChVehicleCosimBaseNode.cpp:68: IsFrameworkInitialized is false on the MBS and tire ranks; the header (90) says otherwise. OutputFilename pads a negative frame as "0-1". ProgressBar(0) divides by zero. SendGeometry sends meshes to the terrain rank whatever `dest` is.
- cosim/ChVehicleCosimTireNode.cpp:80: the type BYPASS has the name "UNKNOWN".
- cosim/ChVehicleCosimRigNode.h: documents a default total mass of 100, the constructor sets 0. GetSpindleLoad is documented with the tire mass, the rig leaves it out.
- cosim/terrain/ChVehicleCosimTerrainNodeRigid.cpp: SetFromSpecfile tests "Hertz" twice; CreateRigidProxy reads `m_load_mass[i]` past its end for track shoes; NSC with fixed proxies has no converged solution.
- cosim/terrain/ChVehicleCosimTerrainNodeSCM.cpp: CreateMeshProxy mixes the vertex numbers (scene 9); mesh proxies collide with each other and with obstacles; rays hit only below obstacle boxes (scene 14).
- Obstacles of the terrain nodes get no soil force in co-simulation, and their center of mass ignores the barycenter.
- cosim/terrain/ChVehicleCosimTerrainNodeGranularOMP.cpp:702-717: height, density and energy count the obstacles; 872-905: UpdateMeshProxy writes over obstacle triangles.
- cosim/terrain/ChVehicleCosimTerrainNodeGranularDEM.cpp:352-386: the obstacle mesh never gets its pose, and gets a mass without the density; 689, 696: the mesh index has no obstacle offset.
- cosim/terrain/ChVehicleCosimTerrainNodeGranularSPH.cpp:57: the constructor (length, width, depth) leaves `m_terrain_type` unset; SetPropertiesSPH stores a file name that nothing reads.
- cosim/mbs/ChVehicleCosimTrackedVehicleNode.cpp:51-52: the drawbar driver turns the sprockets backward.
- src/chrono_models/robot/viper/Viper.cpp:674 and curiosity/Curiosity.cpp:636: a drawbar rig on a rover with DC motor control writes to null functions. cosim/mbs/ChVehicleCosimViperNode.cpp:87 and ChVehicleCosimCuriosityNode.cpp:88 leave `m_init_yaw` unset. Viper.cpp:589, Curiosity.cpp:547 use a null driver when none is set.
- wheeled_vehicle/test_rig/ChWheelTestRig.h:254 documents gravity 9.81, ChWheelTestRig.cpp:319 uses 9.8. Advance dereferences null with TerrainType NONE.
- wheeled_vehicle/test_rig/ChSuspensionTestRig.cpp:45-81: the terrain has no GetPoint, so tires press on z = 0 (3.3e5 N); a positive input moves the post down.
- ChPart.cpp:408, 421: position of a rotational spring from a destroyed temporary.
- wheeled_vehicle/brake/ChBrakeShafts.cpp:24: `m_locked` is never read.
- terrain/ObsModTerrain.cpp:221 and RandomSurfaceTerrain.cpp:475: GenerateMesh leaves out the height. ObsModTerrain.cpp:37 leaves `m_collision_mesh` unset; 252 adds the visual mesh with NONE, and twice with MESH. RandomSurfaceTerrain.cpp:89 names the left curve twice.
- fmi/cosim fmu2_powertrain/FMU_Powertrain.cpp:194 never steps its system, so its outputs stay zero; 155 destroys the chassis whose body the shafts use.
- src/chrono/physics/ChContactSMC.cpp:161: MultiStep is computed as OneStep. The Rust node refuses MultiStep.
- The Bullet convex cast stops up to 1 cm early on SCM rays against cylinders and spheres.
- The rigid tire node reports a tire mass of 0 kg.

## Rust defects repaired

- `TireType::from_spec` read HMMWV_ANCF4Tire_Lumped.json as unknown.
- The rover node applied forces one step early and took a non-finite force for one step.
- The first step of the rig node had a wrong force. The SMC granular node now uses the full inertia.
- A replay of models_drivelines copied its reference value.
- A steering setpoint of a motion-imposed link (rust/src/joints/motion_imposed.rs) lost its rate.

## Defects for other lanes

- rust/src/contact.rs:520-560 and rust/src/scalar_query.rs:145: rules for compound shapes. Input: exchanges 112-133, 298, 299 of the bypass run agree to 1.9e-15; elsewhere the normal force differs by up to 2508 N from C++. With a trial edit of the rule, rigid scenes 0-5 and 8 agree to 5.4e-15.
- Cylinder flat on a box: Bullet gives 1 contact, the port 3 (wheel rig DROP without camber, HMMWV_RigidTire.json, step 23).
- Broadphase: more than about 4500 mesh proxies closer together than their radius pass the overlap budget. The nodes refuse above `MAX_MESH_PROXIES`.

## Names

- Reused: `scm::Mesh::rounded` (wheel rig on SCM soil; the lane has no copy of it), crm_terrain, the SCM terrain, the granular system, the tire models, axle, driveline and `write` helpers of the parts.
- New, last header: `WheelRigModel`, `loaded_travel`, `steering_map`, `SteeringActuator`, `Joint::set_imposed_angles`, `project_positions`; exports `wheel_rig_*`, `steering_actuator_*`; `createWheelRigModel`, `addSteeringActuator`, `wheelTestRigTerrainForce`, `wheelTestRigTerrainDefaults`.
- Removed: none.
- No bit of `CompiledQuirks` was added.

## Changes in shared files

- rust/src/joints/motion_imposed.rs: `angle` takes the start of the step, so a `Setpoint` law keeps its rate. After the merge this is inside `motion()` of main and applies to every caller. `Joint::set_imposed_angles` is new. Both went in with the wheel rig (3d2fff3cb1), not in a commit of their own. The replay of the wheel rig holds the rate; no test covers it alone.
- rust/src/joints.rs: `project_positions`, new and crate-private.
- rust/src/wheel.rs: `tmeasy_lagged_loads` now calls the new `tire_lagged_loads`, which also serves handling tires. Its results are the same.
- rust/src/wasm/terrain.rs, rust/src/terrain/road_ground.rs: the merged `ShapeLine` of main is used.
- rust/tests/boundary_fuzz.mjs: the lane added `cosim_terrain_settle` and `sph_fsi_synchronize` to the set COUNT.

## To know

- During the work the public repository projectchrono/fmu-forge was cloned to a scratch folder. It is outside the repository scope of the session. Its files were not opened or used, and it is still in the scratch folder.
- The wheel rig commit 3d2fff3cb1 was pushed before its documentation check ended. That check failed on one link; bc57542619 repairs it.
