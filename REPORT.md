READY: 286a7924f

# Lane robot-rest2: src/chrono_models/robot

Branch: `rust-robot-rest2`. No pull request was opened.

Open rows of `src/chrono_models/robot`: 235 in 17 headers at the start, 0 now. The folder has 632 rows in 18 headers. `RoboSimianURDF.h` was on the list of headers without an audit; it now has one of 23 rows and left that list. The checker requires an area without an open row to read Complete, so the inventory row reads `Complete P1`. The section "What remains" lists what this word does not cover.

## Last gate

All commands ran on Linux at `286a7924f`, which holds main up to `fedce4d00`. Main moved on during the run and was not merged again.

| Gate | Result |
| --- | --- |
| 1 `cargo fmt --check` | exit 0 |
| 2 `cargo doc --locked --no-deps` with `-D warnings` | exit 0 |
| 3 `cargo clippy --locked --all-targets -- -D warnings` | exit 0 |
| 4 `cargo test --locked --no-fail-fast` | exit 0: 6784 passed, 0 failed, 1 ignored |
| 5 `cargo clippy` for wasm32-unknown-unknown | exit 0 |
| 6 `rust/package.sh --runtime` and `rust/check-wasm.sh dist-runtime` | exit 0; boundary fuzz over 3485 exports: 0 defects |
| 7 commands of "Prepare standalone package" | every command passed, in two parts, see below |
| 8 `rust/check-portable.sh` | exit 0 |

Gate 7 needs a folder without earlier outputs. The first run at this commit stopped with EEXIST on `integrators.bin`, left by the run at the commit before. The second run, in a new clone, passed up to `resume.mjs`, which stopped with EEXIST on a copied `target/replay.bin`. With that file moved away, `resume.mjs` and the last `cmp` passed. No command failed for another reason.

`wheeled_sync` and `vehicle_cosim_wheeled`, known as failing on Linux, pass here.

## Classes and fixtures

Errors are the largest of each group. The Wasm replays read the same tables with the same bounds.

| Classes | Fixture (rows) | Native | Wasm |
| --- | --- | --- | --- |
| Copter, Little_Hexy | robot-copter, robot-shapes | 1.4e-14, rotation 6.2e-15 | the same |
| Shapes, families and masks of all robots | robot-shapes (874) | 4.4e-16 | 4.4e-16 |
| Defaults and setters of the industrial kinematics, TrajectoryInterpolator, ChRobotActuation | robot-setup (907), robot-actuation | equal | equal |
| Turtlebot | robot-turtlebot (163) | assembly 1.0e-15, 64 steps 2.3e-9 (bound 5e-9), contacts equal | the same |
| Viper, Curiosity: contacts, locks, loads, RoverNode | robot-rover (90) | locks 1.8e-14 m; loads 1.5e-13 m; Curiosity on a floor 3.8e-11 m and 8.9e-3 N; Viper on a floor 3.0e-6 m and 234 N | the same |
| Viper on SCMTerrain | robot-viper-scm (887) | Bullet rays 1.1e-10 m, 2.2e-8, 3.4e-3 N, soil 7.2e-8 m; reference rays 9.6e-16 m, 1.9e-10, 1.4e-10 N, soil 2.3e-14 m | the same |
| RoboSimian: assembly, driver, free flight | robot-robosimian (2864) | assembly 3.6e-15; flight 7.0e-10 | the same, 55 MiB |
| RoboSimian: motor torques, contacts, floor, output, direct-drive wheel | robot-robosimian-rig (219) | torques 8.7e-8 N m; smooth contacts 2.0e-9 m; non-smooth 3.3e-5 m and 525 N of 30 kN; wheel turns 6.9e-15 rad | the same |
| RoboSimianURDF | robot-robosimian-urdf (725) | model 8.9e-16; motor functions equal; start pose and 554 checkpoint states 2.4e-15 and 1.2e-12; floor steps 0 to 17: 3.1e-9 m, 3.7e-7 m/s, 4.4e-3 N; steps 18 to 29: 1.7e-5 m, 3.6e-3 m/s, 62 N | the same, 81.6 MiB with the largest tables |
| ChIndustrialRobot, 6dof, 6dofCAD, SCARA, SCARA_CAD | robot-industrial (495 rows, 378 samples) | 3.0e-8 rad, 1.4e-6 rad/s, 7.1e-4 N or N m, tool pose 2.8e-15, wrapped angles 1.1e-6 | 3.1e-8, 1.5e-6, 7.3e-4, 2.1e-15, 1.1e-6 |

Bounds that are looser than rounding, with the evidence of the C++:

- Viper on a floor: 16 runs of the C++ whose starts differ by single-precision rounding lie 6.5e-6 m and 294 N of 925 N apart.
- RoboSimian with non-smooth contacts: 4096 against 20000 iterations of ChSolverBB move the C++ by 7.5e-5 m and 1410 N.
- RoboSimianURDF, floor steps 18 to 29 (bounds 1e-4 m, 1e-2 m/s, 100 N): the step in which a wheel takes one more contact point depends on the single-precision contact points of Bullet. When the floor of the C++ slides sideways by 0.013, -0.021, 0.1 or 1 m, which changes the rounding only, the C++ moves by up to 2.4e-4 m, 2.8e-2 m/s and 112 N (option SHIFT of the generator). A bound of 100 N on a wheel load of 65 N to 250 N is weak: the force columns of these 12 rows prove little, the pose and rate columns carry the check. This is a remaining difference, not an agreement.
- Industrial robots: with the tilt of the hinge in the motor row the error is 1e-13; the present row of `Drive` keeps second-order errors.

The message of commit `5a1048677` says that the force bound of these 12 steps lies below the spread of the C++. That was wrong: 0.55 of the wheel load reaches 137 N, above 112 N. The commit "Bound the late wheel forces of the URDF robot by the C++ spread" replaces it with 100 N.

The checkpoint file that the C++ writes (558 lines, with its block of accelerations and multipliers) was loaded once from disk and gives the same state as the 554 replayed values. The committed test repeats its column layout and the start of that block.

## What remains

- RoboSimianURDF takes smooth contacts only, has no visual STL meshes, and does not write or read the optional checkpoint block of accelerations and multipliers. The generic rows of `ChParserURDF.h` belong to the parser area and were not taken.
- Floor steps 18 to 29 of RoboSimianURDF, above. A test with the C++ contact points as input would keep tight bounds.
- SCM rays beyond the soil patch: the active domains of the C++ cast rays at nodes outside the patch (`SCMTerrain.cpp:1039`), the finite grid here clips them. A patch of 3 m x 2 m under the Viper gives 2417 rays in the C++ and 2416 here.
- RoboSimian motor torques leave out the moment of the joint force about the position error of the joint, at most 2.8e-6 N m.
- The reference data for walking, sculling and inchworming is not in the package lists; only the driving tables are replayed. In the C++ every mode reaches the same start pose.

## C++ defects

Defects marked "read" were found by reading; the others show in a run or a fixture.

- `Copter.h:95`: SetGroundAirDensity ignores its argument. `:258-261`: the drag force is made and never added to the chassis. `:347-353`: RotateCopter uses the transposed matrix and a wrong shift.
- `IndustrialKinematics6dofSpherical.cpp:53-58`, `IndustrialKinematicsSCARA.cpp:56-61`, `IndustrialKinematicsNdofNumerical.cpp:48-53`: SetupCoords on a default object leaves the joint count at 0. The SCARA keeps the TCP reference of the constructor (`:25-33`).
- `IndustrialKinematicsNdofNumerical.cpp`: convergence in the last iteration counts as a failure; SetupIK ignores `h`.
- `TrajectoryInterpolator.cpp:306-338`: a second joint-space Setup appends its legs and keeps old cumulative times; it holds a raw pointer to the waypoints of the caller; SetupSpaceFunction switches on `m_rot_spacefun_type` for both channels.
- `IndustrialRobotSCARA.cpp:157` and `IndustrialRobotSCARA_CAD.cpp:151`: the frame of the travel motor (`Q_ROTATE_X_TO_Z`) is horizontal, and the passive revolute and prismatic joints weld the screw. A setpoint of 0.3 rad gives 0.1501 rad with ChSolverBB, 0.289 with MINRES and 0 with PSOR; 0.05 m gives 0.025 m or 0. SPARSE_LU cannot factor the system.
- `IndustrialRobot.cpp:48-51`: SetBaseFrame acts relative to placed bodies, leaves the joint frames and does not mark the system for an update (4.7e-3 rad and 23 N m without ForceUpdate).
- `IndustrialRobot.cpp:70`: SetPoseTCP in motion turns the taught jump into a lasting motor rate; the arm runs to -0.615, -0.98 and -1.37 rad in three steps.
- `IndustrialRobot.cpp:112-115`: ClearShapes on a six-axis robot after Add3dShapes(0.05) dereferences a null visual model (exit 139). `:91-98`: DetachBody(b2, true) with body b attached removes the link of b and fixes b2. `:83-89`: AttachBody twice adds the link twice (read).
- `IndustrialRobot6dofCAD.cpp:67-73`: six names leave m_base null, so GetBase and SetPoseTCP fail. `IndustrialRobotSCARA_CAD.cpp:46-98`: no null checks, opposite sign of D, the marker stays in the list of the old body, null ground member.
- `ChLinkMotorRotation.h:53`: GetMotorAngleWrapped uses fmod and reaches 2 pi; the comment says -pi to pi. ChLinkMotorLinear gives the acceleration one step late. GetMotorTorque uses the joint position after the step.
- `RoboSimian.cpp:780`: the node cloud ignores the frame of the shape. `:650`: GetMass crashes without the sled. `:345`: the contact override dereferences a missing sled. `:576`: the wheel angles are a function static, shared by all robots. `:557-560`: SetVisualizationTypeWheels does nothing.
- `RoboSimianURDF.cpp:44`: Construct ignores SetInitialPose((1, 2, 3)); the root stands at (0, 0, 1.5). `:195-200`: LoadCheckpoint does not restore the motor functions: the first UpdateActuation after it gives each motor its angle over the start time as a rate (7.85 rad/s for pi/2 at 0.2 s), and the torso of a free robot jumps to -1.17 m/s in one step.
- `ChParserURDF.cpp:476-481`: the spheres of NODE_CLOUD ignore the collision frame. `:445-487`: a collision mesh ignores `scale` (read).
- Viper: GetRoverMass leaves out four steering rods; the left wheels compute the mass before the rotation of the mesh. The color of Viper, Curiosity and Turtlebot parts is never applied. The co-simulation nodes of Viper and Curiosity leave `m_init_yaw` unset and dereference a null driver.
- `Curiosity.cpp:663-667`: SetSteering(angle, C_LB or C_RB) writes element 4 or 5 of the four-element array `steer_angles`. The port steers the two bogie motors.
- `ChSystem.cpp:1660-1672`: a system without contacts is not updated before the solve, so the setpoint of an angle motor acts one step late. `ChTimestepperImplicit.cpp:594-595`: the state is scattered before the accelerations, so GetLinAcc and GetAngAcc of a ChBodyAuxRef part (`Viper.h:105` and `:109`) give the step before. `set_compiled_quirks` repeats both.
- `ChTriangleMeshConnected.cpp:775-786`: MakeOffset drops nearly parallel faces in the order of the faces. `ChCollisionModelBullet.cpp:409-414`: clamps the margin and offsets by the unclamped `safe_margin`.
- `SCMTerrain.cpp`, repeated under `set_compiled_quirks`: `:2090-2101` RemoveMaterialFromNode lowers the node by the whole amount although loose material paid for it; `:1378` resets hit_level, so the loose soil of unloaded nodes under a lifted body is never released; about `:2025-2060` the smoothing of the erosion flows to recorded nodes outside the erosion domain. Also `:1937` counts negative plastic flow (Kphi 2e5, Kc 3e5, elastic 3e6, after about 40 steps), and the erosion sweep depends on the bucket order of an unordered_set.

## Defects for other lanes

- `rust/src/drive.rs` (lines 872 to 905 and the axis of the row, lane motors): the row of ChLinkMotorRotationAngle takes the axis of body A and the cosine of half the angle only. `ChLinkMotorRotationAngle.cpp:58-105` uses 0.5 (e0 z + v x z) in the axes of frame 2, which holds the tilt of the hinge. Right row, with `w` the relative rotation less the held angle, signed so that `w.w` matches the cosine: speed `(rate + 2 (v . z2) / dt) / e0`, axis `z2 + (v x z2) / e0` for both bodies. With this change the six-axis arm agrees to 1e-13 instead of 3.0e-8 rad, and RoboSimian loses its 7e-10.
- Missing: `System::do_assembly` for rigid systems (distance joints only); a marker search in `System`; the reaction of `Joint::lock_revolute` (`rust/src/joints/link.rs:38-44`); `initialize_dbp_rig` returns an error.
- Not measured: `setScm` of the generic system with 2^18 nodes, heights and a soil map can pass 96 MiB in a step. The rover path has a limit of 2^17 nodes.

## Reused, removed, new

- Reused: `RoboSimian::assemble` serves both RoboSimian classes; contacts and shapes of all robots go through `robot::shapes`; `urdf::Robot` reads the URDF file; `ContactManifold` holds the wheel contacts.
- Removed: the flag `has_sled` (now `Layout`) and the smooth-contact mode of the shape detector, which ignored the envelopes.
- New: `rust/src/robot/robosimian/urdf.rs`, `rust/src/wasm/robosimian_urdf.rs`, `createRoboSimianUrdf`, and the generators robot-shapes, robot-rover, robot-robosimian-rig, robot-robosimian-urdf, robot-industrial, robot-viper-scm.
- The generator of RoboSimianURDF needs `liburdfdom-dev` or `URDFDOM_ROOT`.
