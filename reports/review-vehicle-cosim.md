READY: 5d299d2c875708d18992a2368ca144b1cc884d88

# Review report of rust-vehicle-cosim

Reviewed base: b6bf1314 against main 7e74325c. Main 91857821 is merged into the branch (count tables were the only text conflicts).

## Result

- Open audit rows of the lane folders: 239 before the lane, 55 at the reviewed tip, 52 now (cosim 38, wheeled 14, terrain 0, fmi 0).
- The gate passes: 7256 tests passed, 0 failed, 1 ignored.

- Shared files, please read before the merge: rust/src/physics.rs has one new field, `Body::compound`, in the constructor and the snapshot; no existing function changed. It stands in commit 8c978065 with its users and was not pushed first in a commit of its own, as the lead notes ask. rust/src/physics/checkpoint.rs has a new sparse section `CF01`. Open branches that change physics.rs: rust-system-mesh, rust-vehicle-tracked2, rust-parsers-urdf, rust-models-cars3, rust-core-system. Open branches that change checkpoint.rs: rust-system-mesh, rust-models-man, rust-core-system.

## Defects found and repaired

| # | Place (at b6bf1314) | Input | Wrong | Right | Commit |
|---|---|---|---|---|---|
| 1 | rust/src/physics/contact.rs `scalar_direct` calls, rust/src/geometry/mesh/scalar_query.rs | Bypass tire (cylinder with a frame) on RigidTerrain, vehicle-cosim-bypass.csv, exchanges 33..300 | Normal force up to 2508 N away from the C++ in 243 of 267 exchanges. The committed test compared only the 24 exchanges that agree. | 1.3e-14 in all exchanges. A shape with a frame is the child of a Bullet compound: order of the pair, persistent points, float product of the poses, child bounds test. | 8c978065 |
| 2 | same rule, rust/tests/vehicle_cosim_terrain_nodes.rs `RIGID_TOL` 5e-4 | Rigid terrain scenes 0-8 | 1.9e-4 away; obstacle up to 6.1e-4 rad/s | 1.2e-13; obstacle 1e-14. Bounds tightened to 1e-12 and 1e-14. | 8c978065 |
| 3 | same rule | Wheel rig DROP, cylinder tire, camber 0, 2 ms steps | 3 contacts at the first contact | 1 contact, as Bullet | 8c978065 |
| 4 | rust/src/wheel/rig/model.rs:236 `assemble_positions` | Suspension load outside the travel range (kind 5 rows) | The last iteration of an assembly that did not converge was taken. The comment said "like the C++". | Rejected: ChWheelTestRig tests the return value | c8761cfc, b199b12f, rows in 8c978065 |
| 5 | rust/src/vehicle_cosim/rigid_terrain.rs | "Tangential displacement model": "MultiStep" | File refused | Accepted, computed as OneStep, as ChContactSMC.cpp:161 | f9e7f02a |
| 6 | rust/src/vehicle_cosim/granular_dem.rs `valid` | `settling_fps` 0, -1, NaN | Accepted, frame interval without meaning | Refused | 36e17077 |
| 7 | ChVehicleCosimTerrainNodeRigid.h.tsv:80, GranularOMP:140, GranularDEM:125 | `OutputVisualizationData` | Rows open: "no WriteVisualizationAssets yet", but the crate has `chrono_io::utils::write_visualization_assets` | Ported, with compiled files as reference | 13db726a, 143eb29c |
| 8 | SCMTerrain.h.tsv, GetNumRaycastGpuSteps | - | No item | `raycast GPU steps` in Rust and JS | 335e5914 |
| 9 | rust/src/wasm/vehicle_cosim_terrain.rs | Many objects in one node | No limit on the number of objects | At most 256; 256 and 257 are tested | 13db726a |
| 10 | rust/src/wasm/vehicle_cosim_node.rs `cosim_is_cosim_node` | List with more than 65,536 ranks | No limit in the raw export | -2. 65,536 and 65,537 ranks are tested; the raw export was called with both. | 13db726a, 53e28400 |
| 11 | rust/src/wheel/rig/model.rs `advance` | One call of 2^20 substeps | Many minutes in one call | At most 4096 substeps (first 65,536, which still took more than two minutes in Wasm). 4096 and one above it are tested in Wasm. | 8c978065, 642baa2d |
| 12 | src/tests/rust/vehicle-cosim-granular-nodes.sh, -omp.sh | A build with the default CH_USE_SIMD=ON | The header asks only for MULTICORE. With -march=native the products are fused, and forces separate by up to 7e4 N after some contacts. | The header names CH_USE_SIMD=OFF; then the tables come out with the same bytes | 143eb29c |
| 13 | Audit rows of Chrono.h, SCM.h, TrackedVehicleNode.h, WheeledVehicleNode.h; PARITY | - | Text named gaps that the lane had closed (NSC contact, active domains, 21 % force error, output files) | Updated | 19fc3138 |

For a bisect: c8761cfc and 8c978065 do not compile (one line stands in the wrong place; b199b12f repairs it). From 8c978065 to 53e28400 the unit tests of the library or the granular node tests do not compile, or fail for a table without W rows. 642baa2d has an unused import. 0065b6aa was checked with the later test changes in the tree; alone, `--all-targets` does not compile, because `RigidObstacle` got a field in 13db726a and vehicle_cosim_granular_nodes.rs got it in 143eb29c. Use 143eb29c or later.

## Faults without a repair

- The rule of defect 1 applies to the bodies of the co-simulation rigid terrain, `RigidTire` cylinders and the ground boxes of `terrain::Terrain`. A body that a caller builds with an off-center shape (`reference_to_com`, robots, URDF, YAML) has no compound, because the crate cannot tell it from ChBodyAuxRef. Such bodies can keep three contacts where Bullet keeps one. The same holds for a tiled box patch and a tire mesh with an offset.
- Wheel rig case 2 (cylinder with camber): the contact points equal the C++ bit by bit, but the reported wheel moment differs by 1.2e-2 N m. Cause not found. Its bound is 1e-1.
- A cylinder that lies flat on a patch: the C++ itself separates between cambers 0 and 1e-17 from about step 24. Only contact counts and the height near the first contact are compared.
- ChBrakeShafts `m_locked` is n/a in the audit although the constructor writes it. No code reads it.
- Bullet convex cast stops up to 1 cm early on SCM rays against cylinders and spheres (listed by the lane, not repeated here).

## C++ defects

Each entry was read in the C++ text by this review. "Default/quirk" names the Rust switch.

| C++ place (src/chrono_vehicle unless noted) | Failing input | C++ result | Default of the port / quirk | Test |
|---|---|---|---|---|
| cosim/ChVehicleCosimBaseNode.cpp:68 | IsFrameworkInitialized() on an MBS or tire rank | false | true / `is_initialized(rank, true)` | vehicle_cosim_base.rs:66 |
| same file, OutputFilename | frame -1, 3 digits | "0-1" | "-01" / `output_filename(.., true)` | vehicle_cosim_base.rs output_paths |
| same file:534 ProgressBar | n = 0 | 0/0 converted to int | refused / no quirk (undefined) | progress_bar_text |
| same file:420, SendGeometry | mesh, dest other than the terrain rank | meshes go to TERRAIN_NODE_RANK | message to `dest` | geometry_messages |
| cosim/ChVehicleCosimTireNode.cpp:86 | TireType BYPASS | "UNKNOWN" | "BYPASS" / `as_str(true)` | tire_types_and_the_bypass_tire |
| cosim/mbs/ChVehicleCosimRigNode.h | default total mass | documents 100, the constructor sets 0, then at least 2 kg | documentation only | vehicle_cosim_rig_node |
| cosim/terrain/ChVehicleCosimTerrainNodeRigid.cpp:146,152 | "PlainCoulomb" in the file | second test is "Hertz" again, model not changed | PlainCoulomb / `from_json(.., true)` | invalid_rigs_and_specifications_are_refused |
| same file:349; GranularOMP.cpp:801; GranularDEM.cpp:617, 643; GranularSPH.cpp:298 | one shape, more than one object (track shoes) | `m_load_mass[i]` past the end | mass of the shape / no quirk (undefined) | track_shoes_share_one_geometry_and_mass |
| cosim/terrain/ChVehicleCosimTerrainNodeSCM.cpp CreateMeshProxy | mesh proxy, scene 9 | mixes the vertex numbers | own numbers / `compiled_quirks` | scm_mesh_objects_as_documented, scm_mesh_objects |
| cosim/terrain/ChVehicleCosimTerrainNodeGranularOMP.cpp:700-717 | obstacle in the bed | obstacle counts in height and energy (tag > 0) | particles only / quirk | granular_nodes scenes 0, 2, 3 |
| same file:898-900 UpdateMeshProxy | obstacle with a triangle mesh and a mesh object | writes over the obstacle triangles | own triangles / quirk | an_obstacle_and_a_mesh_object |
| cosim/terrain/ChVehicleCosimTerrainNodeGranularDEM.cpp:382 | obstacle, density 2000 | AddMesh gets the volume as mass and no pose | mass and pose / quirk | obstacles_and_the_meshes_of_the_objects |
| same file:691 | proxy 0 and one obstacle | ApplyMeshMotion(i) moves the obstacle mesh | index with offset / quirk | same test |
| same file:790 | OutputVisualizationData after a motion of an obstacle | initial pose of the obstacle | present pose / quirk | obstacle_file_matches_the_compiled_text |
| cosim/terrain/ChVehicleCosimTerrainNodeGranularSPH.cpp:57 | constructor (length, width, depth) | `m_terrain_type` not set | not ported | - |
| cosim/mbs/ChVehicleCosimTrackedVehicleNode.cpp:51-52 | drawbar rig, positive speed | sprockets turn backward | minus the speed / quirk | tracked_vehicle.rs unit tests |
| chrono_models/robot/viper/Viper.cpp:674, curiosity/Curiosity.cpp:633-636 | drawbar rig with DC motor control | null motor function | refused / no quirk (crash) | drivers_and_rigs_that_a_rover_refuses |
| cosim/mbs/ChVehicleCosimViperNode.cpp:95, ChVehicleCosimCuriosityNode.cpp:96 | no SetInitialYaw | reads `m_init_yaw` that nothing set | 0 / no quirk (undefined) | vehicle_cosim_rover |
| wheeled_vehicle/test_rig/ChWheelTestRig.cpp:319 | default gravity | 9.8, documented 9.81 | 9.81 / `WheelTestRig::new(true)` | wheel_rig_model |
| wheeled_vehicle/test_rig/ChSuspensionTestRig.cpp:45-81 | platform rig, tires on posts | no GetPoint: tires press on z = 0 | posts carry the tires / quirk | documented_platform_rig_carries_the_tires_on_its_posts |
| ChPart.cpp:408-409 | rotational spring in the component list | reference into a destroyed temporary | position / no compiled value (undefined) | vehicle_record |
| terrain/ObsModTerrain.cpp:221 and 252, RandomSurfaceTerrain.cpp:475 | height other than 0 | mesh without the height | mesh at the height / quirk | the_documented_ground_is_level_with_its_lanes |
| terrain/RandomSurfaceTerrain.cpp:88-89 | curve names | `m_curve_left_name` is set twice, the right curve has no name | "leftContour" and "rightContour" / quirk | terrain_road_ground.rs:90-96, 261 |
| fmi/cosim/fmu2_powertrain/FMU_Powertrain.cpp:200-214 | doStep of shaft-based parts | the system `sys` is never stepped, shafts stay at rest | stepped / quirk | compiled_powertrain_leaves_the_shafts_at_rest |
| src/chrono/physics/ChContactSMC.cpp:161 | MultiStep | computed as OneStep (TODO in the source) | the same, no history model | vehicle_cosim_rig.rs |

Listed by the lane, read in the C++ text by this review, and without a check here of which test shows them:

- wheeled_vehicle/test_rig/ChWheelTestRig.cpp:683, 687: `Advance` calls `m_terrain` that TerrainType NONE leaves null. The port refuses "NONE" (wheel_rig_model.mjs).
- terrain/ObsModTerrain.h:131: `m_collision_mesh` has no first value and Initialize reads it (ObsModTerrain.cpp:205). `SetupCollision` calls GenerateMesh again: a visual mesh with NONE, two with MESH. terrain_road_ground.rs tests that the default with NONE draws no mesh.
- fmi/cosim/fmu2_powertrain/FMU_Powertrain.cpp:148-155: vehicle and chassis are local and go away at the end of CreatePowertrain; the shafts keep the chassis body.
- cosim/mbs/ChVehicleCosimRigNode.h:77-78: the spindle load leaves out the tire; ChVehicleCosimWheeledMBSNode.h:142 says that it must hold it.
- cosim/terrain/ChVehicleCosimTerrainNodeGranularSPH.cpp:187: SetPropertiesSPH stores a name that nothing reads (not ported).

Listed by the lane and not checked by this review: a positive input of the suspension rig moves the post down; mesh proxies of the SCM node collide with each other and with obstacles, and rays hit only below obstacle boxes; obstacles get no soil force, and their center of mass ignores the barycenter; NSC contact with fixed proxies has no converged solution; the rigid tire node reports a tire mass of 0 kg.

What the Test column means: this review saw the default and the quirk (or the refusal) side by side in the test text for IsFrameworkInitialized, OutputFilename, ProgressBar, PlainCoulomb, the level ground and the curve names, the obstacle pose of the DEM node and the drawbar rig of the tracked node. For the other rows the test was found by its name and passes, but its two branches were not read again.

The lane gives line 80 for ChVehicleCosimTireNode.cpp; the wrong name is at 86-87. Its lines 87 and 88 for the two rover nodes are the constructors, the reads are at 95 and 96.


## Sample of closed rows

Seed 20261226 (Python `random.sample`), 40 of the 194 rows that the lane closed. `rust/audit-rows.mjs` finds the Rust item, the JS item and a test that names them for each. The match with the C++ was judged from the reference table of the named test; this review did not read every C++ body of the 40 beside the Rust body. 20 were mutated (run-time switch in a scratch copy) and the named Rust test was run.

| Folder | Sampled | Item, JS or test missing | Mutated | Test did not fail |
|---|---:|---:|---:|---:|
| chrono_vehicle/cosim | 21 | 0 | 10 | 0 |
| chrono_vehicle/wheeled_vehicle (with ChAntirollBar, ChSuspension) | 12 | 0 | 6 | 0 |
| chrono_vehicle/fmi | 5 | 0 | 2 | 0 |
| chrono_vehicle/terrain | 2 | 0 | 2 | 0 |

Mutants (one item each): joint violations x 1.01; spindle shapes left out; one node name; two geometry counts exchanged; render period x 1.1; toe angle with the other sign; fixed proxies ignored; half the settling rate; contact model replaced; ANCF tire type unknown; driver not set; next shoe; no steering map; wheel force zero; feedback off; tire visualization ignored; spindle speed x 1.0001 in the FMU; steering ignored in the FMU; GPU settings ignored; surface force x 1.0001. The mutant "driver not set" passes rust/tests/vehicle_cosim_tracked.rs, but its row names the unit tests of tracked_vehicle.rs, and `driver_inputs_lag_one_step` fails.
The JS tests were not run on the mutants. No row was reopened.


## Not applicable rows

The rows that the lane marked were read one by one: 19 destructors; views of the VSG run-time window with `RenderClock::render` as the named replacement; four C++ functions that are empty (checked at ChVehicleCosimTireNodeFlexible.cpp:270, ChVehicleCosimTerrainNodeGranularSPH.cpp:539, ChVehicleCosimTerrainNodeSCM.cpp, ChSuspension.h:108); one SCMLoader handle that `scm::Grid` replaces; `m_locked` of ChBrakeShafts. No reason is effort.

## MPI

No row is closed with a bare "n/a" for MPI. The exchanges are messages of `Message` and `Census`; Workers or WebRTC carry them. Real `mpirun` runs give the references of base, rig-node, rover-node, rover, wheeled, tracked, granular-omp and vehicle-cosim.sh. The references of terrain-nodes and granular-nodes come from the real classes in one process through their protected interface. The reference of granular-dem is a replay of the host statements, because the class needs a CUDA device.
The three headers that were not audited (GranularSPH, TireNodeFlexible, ChSolidFEATire) have rows that are open where the port has nothing. `unauditedHeaders` shrank by three.

## Overlap with open branches

- rust-vehicle-tracked2: rust/src/vehicle_cosim/tracked_vehicle.rs:20-37, 255-281, 483-486 (lines of main; the generic TrackedMbs block goes out there), rust/src/wasm/vehicle_cosim_tracked.rs, rust/src/wasm/wheeled_sync.rs, rust/src/wheeled.rs, rust/src/wheeled/test_rig.rs, rust/src/physics.rs, rust/tests/vehicle_cosim_tracked.rs, vehicle_record tests. The same files change, no type exists twice.
- rust-system-mesh: joints.rs, wasm.rs, boundary_fuzz.mjs, chrono.mjs, physics.rs, checkpoint.rs, contact_hooks.rs.
- rust-models-man, rust-models-cars3: wasm/wheel.rs, wasm/wheeled_sync.rs, wheeled.rs, vehicle_models files. cars3 also joints/motion_imposed.rs and physics.rs; man also checkpoint.rs.
- rust-core-system: joints.rs, joints/motion_imposed.rs, physics.rs, checkpoint.rs, scm.rs, wasm.rs, wheel.rs.
- rust-parsers-urdf: joints/motion_imposed.rs, physics.rs, boundary_fuzz.mjs.
- rust-models-trucks3 is in main and is merged here. rust-motors-fix2, rust-stack-green: none.

No open branch changes contact.rs, kinematics.rs or the files of rust/src/geometry that the compound rule changes. The comparison was made by file. A second implementation under another name was looked for only in the files above; other lines are not given.

## Defects for other lanes

- rust/src/physics/contact.rs, body with an off-center shape and no `compound`. Input: the scene of rust/tests/wheel_rig_drop.rs, whose body is set field by field: 2 contacts in step 45, Bullet has 1. Right: the owner of a body that is not a ChBodyAuxRef sets `compound` to the pose of the collision object. Concerns the robot, URDF and YAML bodies.
- Broad phase, reported by the lane and not repeated here: more than about 4500 mesh proxies closer together than their radius pass the overlap budget. The nodes refuse above `MAX_MESH_PROXIES`. Right: the contacts of Bullet, without a refusal.
- SCM rays, reported by the lane and not repeated here: the Bullet convex cast stops up to 1 cm early against cylinders and spheres; the exact ray of the port does not. Right: the distance of the compiled cast in the compiled mode.

## Wasm exports

The boundary fuzz called the 3815 exports with hostile arguments, seeds 1, 2, 3 and 7: no trap, no hang, no memory defect. Tested on both sides of the limit in this review: objects of a terrain node (256, 257), ranks (65,536, 65,537, also through the raw export), substeps of the wheel rig (4096 and one above). The lane added 93 exports; the other limits were not each checked on both sides by this review.

## Ground of the roads

rust/src/terrain/road_ground.rs:12, 186 uses the `LineShape` and `ShapeLine` of main and has no line shape of its own. terrain_road_ground passes in Rust and in Wasm on the tree with main merged.

## Wrong claims of the lane

- "MultiStep is not available": ChContactSMC computes it as OneStep, and the node can do so too.
- The compound rule was described in the tests as "the last bits of single precision". The difference was up to 2508 N, and its file in the report is wrong (rust/src/physics/contact.rs and rust/src/geometry/mesh/scalar_query.rs are the right paths). The defect was given to another lane without an owner.
- "The crate has no WriteVisualizationAssets yet".
- "Like the C++ it accepts the result of the last iteration" (wheel rig assembly).
- Several audit rows named gaps that no longer exist.

## Bounds

- `rust/tests/vehicle_cosim_rig.rs` the bound `> 5.` (it was `> 10.`, commit 0d553a56) is right: the proxy got the margin of Bullet. The full bypass comparison now covers it.
- wheeled_sync and vehicle_cosim_wheeled: both pass on main 7e74325c in this container (15 passed in 551.7 s, 7 passed in 91.9 s), so there is no failing assertion to report. On the branch: 15 passed in 272.2 s and 7 passed in 87.7 s.

## References made again

A Release build of the C++ sources of this repository was made here. Same bytes: terrain-road-ground, vehicle-cosim-terrain-nodes, suspension-rig-model, vehicle-cosim-base, -bypass, -dbp, -mesh, -other, -rigid, -scm, -tire-output, vehicle-record, vehicle-cosim-curiosity, -viper, fmu-powertrain, fmu-vehicle-ptrain, vehicle-cosim-tracked, -terrain-types, -wheeled, -wheeled-restart. Different only in wall-clock columns: terrain-scm-report, vehicle-cosim-rig-node, vehicle-cosim-rover-node. wheel-rig-model and vehicle-cosim-granular-dem: old rows equal, new rows added.
A second build with MULTICORE and CH_USE_SIMD=OFF gives the same bytes for vehicle-cosim-granular-omp, -mesh, -nsc, -rig and -nsc-rig. vehicle-cosim-granular-nodes differs only in the four wall-clock lines of `settling_stats.info`, and has four new W rows. No committed reference value was edited.

## Rows that stay open

| Folder | Header | Rows | Waits for |
|---|---|---:|---|
| cosim/terrain | ChVehicleCosimTerrainNodeGranularSPH.h | 20 | A `Terrain` node over `crm_terrain`, with obstacles, a moving triangle-mesh boundary and the readers of the patch files |
| cosim/tire | ChVehicleCosimTireNodeFlexible.h | 17 | The joined step of a system with an FEA shell mesh (HHT, rim links) under a tire node |
| cosim | ChVehicleCosimTireNode.h | 1 | The same flexible tire node |
| wheeled_vehicle/tire | ChSolidFEATire.h | 7 | A tire mesh of co-rotational tetrahedra with node sets |
| wheeled_vehicle/test_rig | ChWheelTestRig.h | 2 | A CRM patch under the rig; the list of the display shapes of the mechanism |
| wheeled_vehicle/tire | ChDeformableTire.h 82, 87; ChFEATire.h 53, 79, 82 | 5 | A checkpoint of a mesh in a running system; the visual shapes of an FEA mesh |

## Not read, not run

- The first contact of the flat cylinder (kind 6 rows) is tested native only, not in Wasm.
- The JS tests were not run on the mutants.
- Not every C++ body of the 40 sampled rows, and not every line of the older test and generator files, was read. The tables were made again in their place.
- The other jobs of rust.yml were not run: Python and C# bindings, browser and WebGPU jobs, the source package.
- The DEM node has no compiled run: the class needs a CUDA device.
- The compound rule was compared for a cylinder, a box, a mesh proxy, a sphere proxy and the test-rig patch only.

## Gate

Run in this container. The test suite ran on the tree of 143eb29c; the head 5d299d2c changes one JS test file only, and that test was run on it. main (91857821) had no new commit at the end.

| Command | Result |
|---|---|
| cargo fmt --check | exit 0 |
| cargo doc --locked --no-deps, warnings denied | exit 0 |
| cargo clippy --locked --all-targets -- -D warnings | exit 0 |
| cargo test --locked --no-fail-fast | exit 0; 7256 passed, 0 failed, 1 ignored |
| cargo clippy, wasm32-unknown-unknown | exit 0 |
| package.sh --runtime, check-wasm.sh dist-runtime | exit 0 (with the boundary fuzz of all 3815 exports) |
| "Verify native and WebAssembly checkpoint exchange" | exit 0 |
| "Prepare standalone package", all commands with the last `cmp` | exit 0 |
| check-portable.sh | exit 0 |
| check-parity.mjs | exit 0; 1777 open, 4566 not applicable, 24818 closed |

An extra boundary fuzz (seed 7, sweep and raw) found 0 defects. Largest Wasm memory of a cosim test: 81.75 MiB (granular SMC, 8000 particles).
