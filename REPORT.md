# Lane core-motors2: report

Branch `rust-core-motors2`, built on `port-chain`. Every commit was pushed right after it was made.

## Classes and behaviours ported, with their fixtures

| Item | Fixture (rows × columns) | Largest error, native / Wasm |
|---|---|---|
| Pushrod rig GetActuatorForce, with the tire load of the compiled rig replayed | suspension-rig-dynamics (regenerated, columns added) | actuator force 0.80 N (case 0) and 0.49 N (case 1), within the declared 2 N; spin 5.3e-9 and 4.9e-7 rad; spindle axis 1.1e-7; camber 9e-8 |
| Stored speed of a fixed shaft (torsion spring, engine, converter, clutch, gearbox input, elastic gear state) | shafts-fixed-speed 25 × 10/13 | 3.97e-13 / 3.97e-13 |
| Shaft train Wasm limits: 65 536 items, invalid shafts and links rejected | shaft_train_limit.mjs (largest accepted size, and one over) | – |
| Modal replay report: the worst eigenvalue and subspace differences printed as fractions of their bounds | modal_krylov, modal_lanczos | case 13: 0.36 of the bound (it was never failing) |
| Raw ChBody quaternion kept in the contact rotation, and after a new angular velocity | 172 coupled-contact binaries | unchanged |
| GetReaction1/2 of ChLinkLockLock, ChLinkMateFix, ChLinkLockSpherical, ChLinkMateSpherical | joint-weld-turning 1350 × 41 (12 columns added) | states 6.4e-13; reactions 5.6e-10 / 5.6e-10 |
| ChFunctionSetpoint commanded less often than the system steps, one `shaft::SetpointState` for the angle drive, the linear drive and the train motor (train: unit test and Wasm round trip) | motor-setpoint-substeps 180 × 19 | 6.8e-13 / 6.8e-13 (scenes 0 and 1 at 3.2e-15) |
| ChLinkMotorRotationAngle beyond pi: the residual read from the quaternion modulo 4 pi, travel below 2 pi | motor-setpoint-substeps scene 2 (1.3 to 6 rad) | included in the row above |
| ChShaftsTorsionSpringDamper stepped as the compiled stiff load (numerical K and R, Q at the speed of B + 1e-8, no -dt R v0) | shafts-torsion-damper-step 800 × 8 | per step at most 0.166 of the rounding bound; GetTorque at most 0.007 of 64 eps; free running 8.4e-9 (scenes 0–2) |
| Rack drive (ChLinkLockLinActuator of ChRackPinion) with the residual of the last Update, opt-in | steering-rack-stale 119 × 6/9/16/33 | native: position 4.2e-13 m, velocity 2.7e-11 m/s, angular velocity 1.6e-10 rad/s; Wasm within the same bounds |
| One `Modulation::unpack` for the three Wasm decoders | unit test | – |

All mutation runs were native; no mutated Wasm build was made. The setpoint replay fails when the rate is zeroed after a step, when the divisor is the last step and not the time since the call, and when a second call at the same time zeroes the rate. The torsion replay fails without the 1e-8 offset (torque) and without the explicit damper (state). The rack-stale replay fails without the stale residual (5.5e-4 m at step 10). The pushrod replay fails when the torque sign is flipped, when the torque uses world axes instead of local ones, and when the force is scaled by 1.001. The reactions fail when mapped through the start pose (1e-3). The beyond-pi scene fails with the old half-angle formula (step 23: 2.29 against 4.13 rad).

## C++ defects (file:line, failing input)

- `src/chrono_vehicle/wheeled_vehicle/test_rig/ChSuspensionTestRig.cpp:45-56`: TestRigTerrain overrides GetHeight (pushrod: -1000, "No terrain used here") but not `ChTerrain::GetPoint`, which returns z = 0. `ChTire.cpp:216, :241` (DiscTerrainCollision1pt) then finds the plane z = 0 with an unsigned depth of 0.4439 m. From step 1 TMeasy pushes about 3.3e5 N on each spindle, and the motor holds it. Failing input: any pushrod rig with a TMeasy tire (generic suspension-rig-dynamics case). Right result: no tire force. The port replays the compiled force through the generator's tire-accumulator columns. The rig without ground keeps the motion.
- `ChLoad.cpp:45-51` with `:419-458`: every stiff `ChLoadCustomMultiple` without an analytic Jacobian leaves `load_Q` at its last perturbed evaluation (the velocity of the last coordinate + 1e-8) and steps with it. Failing input: ChShaftsTorsionSpringDamper, k 400, c 3, speeds 3 and -1. GetTorque is 6.5168978510467817, against 6.5168978210 at the state. Right result: Q at the state. The port reproduces this under compiled quirks (`Link::torsion_damper_compiled`) and documents the default.
- `ChTimestepperImplicit.cpp:565-576`: the linearized step omits -dt R v0, so a damper acts at both the start and the end speeds. This was already documented for the elastic gear. It now also covers the torsion damper.
- Not a defect, but the reference for the rule: `ChFunctionSetpoint.cpp:40-50` keeps Y_dx while x does not grow. The port's old "zero rate when no new value" did not match it, and the port now follows the C++.

## What remains, and why

- **Previous-step contacts in the fresh-Update rule (ncontacts_old)**: needs physics.rs (core-system). See "Defects for other lanes".
- **Stale residual of ChShaftsMotorPosition in ChPitmanArmShafts**: the 9.4e-6 m at step 160. The generator now writes steering-shafts-stale.csv (family `shafts-stale`). The train position motor has no stale residual yet: `shaft/drive.rs` DrivenMotor::advance, Position mode, should use `SetpointState::residual_value(stale && !fresh)`. The fresh decision of the coupled step would also have to reach the Train. The table is not committed because no replay passes yet.
- **Rack drive default**: the stale residual is opt-in (`set_stale_residual(true)`). With it on by default, 8 test targets owned by other lanes fail: double, gator, hmmwv, steering, steering_replay, vehicle_free, vehicle_steering and vehicle_feedback. They assume that a command is reached in the same step. The compiled vehicles step without an Update, so vehicle-gaps should decide per assembly.
- **SetSpindleConstraint between steps** and **`chrono_archive.rs:610-613`** (a motor whose mask is not REVOLUTE is refused): not started. Both need the archive motor to build the drive with another spindle constraint (CYLINDRICAL, OLDHAM, FREE) and to keep its angle when the constraint is replaced.
- **RoboSimian beyond 3 rad**: the drive now holds targets past pi (travel below 2 pi). `MAX_MOTOR_ANGLE` = 3 at `rust/src/robot/robosimian.rs:500` still refuses larger angles; that limit belongs to the robot lane.
- **mbs-yaml-build.csv**: not regenerated. The reference build has no `CH_ENABLE_MODULE_PARSERS`.
- **Wasm mutation runs of the older core-motors fixtures**: only the replays touched here were mutated.

## Reused, removed, new

- Reused: `crate::loads::JACOBIAN_DELTA`. The compiled elastic gear (ratio 1, radius 1) for the compiled torsion damper, so there is no second quirk implementation. `Drive::set_stale_residual` for the rack. `link::reaction` for the lock joints.
- Removed: the private `Setpoint {input, dt}` of drive.rs. `MotorFunction::Setpoint {value, last, dt}` is replaced by `MotorFunction::Setpoint(SetpointState)`; old records still read as pack kind 3 and drive tags 7/11/13. The two Modulation decoders in wasm/links.rs and wasm/loads.rs.
- New: `shaft::SetpointState`, `Drive::setpoint`, `Link::torsion_damper_compiled`, exports `drive_setpoint_state` and `shaft_torsion_compiled_add`, JS `setpointState`, `addTorsion(..., { compiledQuirks })`. Drive tags 15/16 (angle setpoint history) and 17 (stale rack). Pack kinds 4/5.
- `rust/src/setpoint.rs` keeps the same SetSetpoint rule on an absolute argument. The motors carry no clock, so `SetpointState` uses the time since the last call. The two hold the same formula on different arguments.

## Known limitations of what was ported

- A drive created at system time T > 0 and commanded at once gets rate 0. C++ gives Y/T there, because last_x starts at 0 while x is the absolute time.
- A legacy record of one command per step (pack kind 3, drive tags 11/13) that held the same value restores with `since = dt` and rate 0. The command time before that hold is not in the record.
- Torsion scene 3 (stiff, dt² k / J = 0.25): a free run drifts 3e-6 from the compiled one within six steps, because of the rounding of the compiled K. That scene is compared only step by step from the compiled states.
- In `joints/link.rs`, `the_load_of_a_link_does_not_depend_on_the_joint_order` keeps the momentum check. For the lock joints the bound is 1e-5 of the load, because the C++ maps through the end pose (measured gap 2.4e-6). A check of equal reactions across joint orders was tried and dropped: the full mate's torque differed by more than 1e-6 between orders.
- The rack stale residual is opt-in, and a rack switched on uses the new input in its first step.

## Last pushed commit

7c9fcc33 (Hold angle drive targets beyond pi through the quaternion residual) on `rust-core-motors2`.

## Gates (run at 7c9fcc33)

`cargo clippy --locked --all-targets -- -D warnings`, `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings`, `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps`, the release Wasm build, `node rust/web/test.mjs` (passed), `node rust/tests/boundary_fuzz.mjs` (0 defects), `bash rust/check-portable.sh` (passed) and `node rust/check-parity.mjs`: all passed. The full `cargo test --locked --lib` passed (1913 tests), plus the release integration targets for steering, robots, vehicles and the setpoint motors (20 targets) and the replays touched here, native and Wasm. Not run: the whole integration suite (as the brief says).

## Defects for other lanes

- **core-system**, `rust/src/joints.rs:818` together with `rust/src/physics.rs:1939-1953, :2493`. ChSystem.cpp:1656-1662 updates afresh when the previous *or* the present step has NSC contacts. The port checks only the present step. Input: a setpoint motor (motor-setpoint-residual scene 1) with a contact on step k that separates on step k+1. C++ loads the fresh residual on step k+1, and the port loads the stale one. Fix: before `refresh_contacts`, record `nsc.is_some() && !hits.is_empty()` as checkpointed system state. Pass it in a new `joints::SolverSettings::previous_contacts`. Then `fresh = previous_contacts || present` at joints.rs:818. The SMC rule is already right: C++ forces the update only for NSC.
- **core-system**, `rust/src/physics/checkpoint.rs:3115-3122` (`kept_rotation`): it stores the raw quaternion only through `Body::rotation_state`, which is None once the angular velocity was set after the pose (ChBody::SetAngVelParent keeps q). Input: SetRot with a quaternion a few ulps off unit, then a new angular velocity, then a checkpoint. The restore normalizes q, and C++ keeps it raw. Right result: store `Body::raw_quaternion()` (`joints/contact.rs`), valid while orientation == q.normalized(), whatever the velocity.
- **core-system**, `rust/src/physics.rs:717`: free flight writes `(delta * q).normalized()`, but ChBody::IntStateIncrement composes q_old · rel_q without normalizing. Input: a free spinning body with a raw quaternion. The port renormalizes every step, which moves q by ulps against the compiled state. Right result: the unnormalized product, as the joint step already does.
- **vehicle-gaps**, `rust/src/axle/generic.rs:111`: `Rotation::Locked` should be `LockFixed` (ChLinkLockLock, rows in the axes of marker 2 with the -omega_2 x C term).
- **vehicle-gaps**, `Joint::spherical` where the C++ is a ChVehicleJoint SPHERICAL (a ChLinkLockSpherical): `rust/src/axle/solid.rs:120, :121, :151, :170, :243` and `rust/src/axle/truck.rs:105, :137, :138`, plus the first track shoe. Input: a ball with a residual on a turning body. joint-weld-turning's ball scenes show that world-axes rows miss -omega_2 x C. Right result: `Joint::lock_spherical`, which also reports GetReaction1/2 now.
- **vehicle-gaps**: the suspension and platform test rigs, `TestRigTerrain` without GetPoint (see C++ defects). The platform rig's 3.3e5 N has the same cause.
- **vehicle-gaps**: the rack stale residual is opt-in. Vehicle assemblies stepped like ChWheeledVehicle (no Update between Synchronize and Advance) should turn it on per rack once their replays agree.
- **vehicle-gaps**: `rust/src/steering/column.rs:74` and `rust/tests/steering_column.rs` were edited for the new `MotorFunction::Setpoint(SetpointState)`. The checkpoint test now expects the held rate (0.01·full_lock/DT), where the old code gave 0.
- **robot lane**: `rust/src/robot/robosimian.rs:747-749` (set, advance, set) still gives the same held value and rate, and its replay passes. `rust/src/robot/robosimian.rs:500` `MAX_MOTOR_ANGLE = 3` can now rise to just below 2 pi: the drive holds targets beyond pi.
- **fea-step3**, node loads (ChLoadsNodeXYZRot.h:225, :371, :485, :632; ChLoadsNodeXYZ.h:234, :278, :377, :424): every stiff ChLoadCustom(Multiple) without ComputeJacobian has the ChLoad.cpp:45-51 quirk. `load_Q` is left at the last perturbation: the last velocity coordinate + 1e-8, which is vz for an xyz node, the last local angular velocity for xyzrot, and node B's last coordinate for a two-node load. The step also omits -dt R v0. Right result: Q at the state. Reuse `crate::loads::JACOBIAN_DELTA` and the compiled-quirks pattern of `ElasticGear`.
