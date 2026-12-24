GATE: WAITING

The repair of lane motors-fix3 has not arrived. `rust-motors-fix3` is at df3a0e6c03 (a co-simulation commit on top of
20fb5b34ae, which does not touch the 22 tests), and `report-rust-motors-fix3` says `READY FOR THE STACK: NOT YET`.

## Step 1: the 22 failing tests at 20fb5b34ae (Linux)

Command, in a scratch worktree at 20fb5b34ae07e6fe46150a20a95b9c9b1985d7c5:
`cargo test --locked --no-fail-fast` with the 13 targets. Result: 13 targets failed, 22 tests, the same list as the
lead's (articulated_vehicle 1, axle 1, axle_replay 1, double 3, gator 1, independent_rear 3, simple_vehicle 1,
vehicle_feedback 1, vehicle_free 6, vehicle_steering 1, wheeled_brake_lock 1, wheeled_chassis_loads 1, wishbone 1).

Kinds of reference: (a) the joint list of the port; (b) a table of compiled C++, with its generator in
`src/tests/rust`; (c) numbers or a property of an earlier run of the port.

### Kind (a): the test reads the joint list

C++ builds the spindle joint of every template as a ChLinkLockRevolute. The body order is spindle first in every
template except two: `ChRigidSuspension.cpp:84` is `Initialize(chassis, m_spindle[side], ...)` and
`ChRigidPinnedAxle.cpp:118` is `Initialize(m_axleTube, m_spindle[side], ...)`, both on `chassisRot * QuatFromAngleX(CH_PI_2)`.
LEAD.md names the first exception and not the second.

At 20fb5b34ae the port builds every hub in `Mount::add_hub_with_axis` (rust/src/axle.rs:306-313) as
`Joint::lock_revolute(spindle, support, ...)`, so spindle first for the rigid suspension and the pinned axle too
(rust/src/axle.rs:402-405 passes `support = tube.unwrap_or(chassis)`). For those two templates the port is wrong,
and the old expectation of the test (support first) is the C++ order.

| test | failure at 20fb5b34ae | template | C++ | verdict |
|---|---|---|---|---|
| articulated_vehicle::rear_axle_uses_rear_reference_and_inherits_motion | articulated_vehicle.rs:116 `(a, b)`: (2, 0) against (0, 2) | ACV_RigidSuspension (ChRigidSuspension) | chassis first, ChRigidSuspension.cpp:84 | the test is right on the order: the code must change, not the test |
| axle::all_four_suspensions_follow_rotating_chassis_and_mirror_only_spindle_y | axle.rs:111 explicit panic: the hub is not a `Rotation::Hinge` | RigidSuspension, RigidPinnedAxle, ACV, Gator rear (all rigid) | ChLinkLockRevolute(chassis or tube, spindle), ChRigidSuspension.cpp:84, ChRigidPinnedAxle.cpp:118 | the kind must change to LockRevolute; the order (support, spindle) of the test is right |
| gator::mixed_brakes_and_failed_second_install_leave_original_vehicle_intact | gator.rs:166 `drive_reaction(hub) - 200` not within 1e-5 | Gator rear: ChRigidSuspension | chassis first, ChRigidSuspension.cpp:84 | the 200 is the brake capacity (an analytic expectation, not a port number); the hub is the one joint that changed in this scene, and its body order is not the C++ order: to check at the repair that the code, not the expectation, moves |
| simple_vehicle::polaris_geometry_and_chassis_mounted_shaft_brakes | simple_vehicle.rs:90: (14, 11) against (11, 14) | Polaris_Rear_TrailingArm: ThreeLinkIRS | ChLinkLockRevolute(m_spindle, m_arm), ChThreeLinkIRS.cpp:186-189 | the port is right; the expectation must become (spindle, arm) |
| independent_rear (3 tests: distinct_trailing_arm_manifests..., front_antiroll_bar..., van_requires_explicit_omission...) | independent_rear.rs:77 `missing rear hub`: the hub is not a `Rotation::Hinge` | rear independent templates (spindle first in C++) | e.g. ChSemiTrailingArm.cpp:136, ChThreeLinkIRS.cpp:189 | expectation must become LockRevolute with (spindle, support) |
| double::compliant_pivots_release_only_rotation_about_the_arm_axis, double::mapped_shocks_interpolate_in_length_and_velocity | double.rs:290: `LockSpherical {..}` against `Free` (the tie rod outer joint) | ChDoubleWishbone | ChLinkLockSpherical(upright, tierod), ChDoubleWishbone.cpp:271-272 | expectation must become LockSpherical |
| double::mirrored_arm_axes_and_pivots_follow_a_moving_chassis | double.rs:97 `missing arm pivot`: the pivot is not a `Rotation::Hinge` | ChDoubleWishbone | ChLinkLockRevolute(chassis, arm), ChDoubleWishbone.cpp:208-222 | expectation must become LockRevolute, chassis first |
| wishbone::moving_chassis_mirrors_hardpoints_before_mount_offset_and_rotates_wheel_axes | wishbone.rs:133 `unexpected spindle joint`: with `lock_hubs` false the hub is now LockRevolute, the test wants a Hinge (upright, spindle) | HMMWV DoubleWishboneReduced | ChLinkLockRevolute(m_spindle, m_upright), ChDoubleWishboneReduced.cpp:119-122 | expectation must become LockRevolute (spindle, upright) in both branches |

### Kind (b): a replay of compiled C++

| test | failure at 20fb5b34ae | reference and generator |
|---|---|---|
| axle_replay::semi_trailing_arm_matches_chrono_vehicle | generic/suspension/SemiTrailingArm.json step 120 load -1000: spring length error 9.325374311586199e-6 above 1e-6 | axle-assembly CSV, `src/tests/rust/axle-assembly.sh` |
| vehicle_feedback::feedback_through_two_steering_reversals | vehicle_feedback.rs:119 step 5 column 5: 0.03299092409952537 vs 0.03299092255356675 | vehicle-feedback.csv, `src/tests/rust/vehicle-feedback.sh` |
| vehicle_free::lane_change_with_map_powertrain_and_four_brakes | vehicle_free.rs:734 step 2 field 23: -0.016534060928972034 expected -0.016534066880136065 | vehicle-lane.csv, `vehicle-steering.sh --lane` |
| vehicle_free::closed_loop_reference_feedback_on_split_friction | vehicle_free.rs:355 sweep 0 step 2 field 22: 0.10350593576409772 vs 0.10350593815880882 | vehicle-driver.csv, `vehicle-steering.sh --driver` |
| vehicle_free::locking_differential_captures_and_releases_under_load | sweep 0.05 step 2 field 22: 0.10213836110453545 vs 0.10213836353711854 | vehicle-locking.csv, `vehicle-steering.sh --locking` |
| vehicle_free::powered_rear_differential_under_acceleration_and_braking | sweep 0.05 step 8 field 20: -0.09563642527479152 vs -0.09563642371676968 | vehicle-powered.csv, `vehicle-steering.sh --powered` |
| vehicle_free::free_chassis_and_both_axles | sweep 0.05 step 8 field 20: -0.09800593868518784 vs -0.09800593692575311 | vehicle-free.csv, `vehicle-steering.sh --free` |
| vehicle_free::split_friction_with_mounted_tires | sweep 0.05 step 8 field 20: -0.09570411562637565 vs -0.09570411406211685 | vehicle-road.csv, `vehicle-steering.sh --road` |
| vehicle_steering::rack_travel_wheels_and_suspension_loads | vehicle_steering.rs:115 step 16 field 12: -27.611607462146374 vs -27.611607336881796 | vehicle-steering.csv, `src/tests/rust/vehicle-steering.sh` |
| wheeled_brake_lock::the_locked_hubs_match_the_compiled_vehicle | wheeled_brake_lock.rs:272 step 15 column 2: 1.698781823592002 against 1.6987815176486352 (error 3.06e-7) | wheeled-brake-lock.csv, `src/tests/rust/wheeled-brake-lock.sh` |

Every reference of this kind is compiled C++ (regen-map.tsv names the generator of each file). None of these may get
a wider bound without C++ evidence; LEAD.md: a compiled replay cannot get worse from a correct change.

### Kind (c): an earlier run of the port

| test | failure at 20fb5b34ae | reference |
|---|---|---|
| wheeled_chassis_loads::external_loads_turn_with_the_chassis | wheeled_chassis_loads.rs:325: the spread of the motion with the load [4.76e-5, 1.457e-4, 1.645e-4] against at most twice the spread without the load [3.02e-5, 1.124e-4, 2.05e-5] (third component 8.0 times) | a property of two port runs (the same scene at two chassis headings, with and without the load); no compiled number |

## Step 3: the semi-trailing arm, by the C++ source (at 20fb5b34ae; to repeat at the repair)

C++ `ChSemiTrailingArm.cpp:97-98,136`: `sign = (side == LEFT) ? -1 : +1`,
`spindleRot = chassisRot * QuatFromAngleZ(sign * toe) * QuatFromAngleX(sign * camber)`,
`ChLinkLockRevolute::Initialize(m_spindle, m_arm, ChFrame(points[SPINDLE], spindleRot * QuatFromAngleX(CH_PI_2)))`.

Port at 20fb5b34ae: rust/src/axle/semi.rs:94-97 builds `spindle_rotation = rotation * Z(-side * toe) * X(-side * camber)`
(side +1 on the left, so `-side` is the C++ `sign`) and calls `add_hub(arm, ..., hinge_sign -1)`; in
rust/src/axle.rs:302-313 `along = -1`, so the marker is `spindle_rotation * X(+pi/2)` and the joint is
`Joint::lock_revolute(spindle, arm, Frame(spindle position, marker))`.

Frame, body order and second body are the same as C++ at 20fb5b34ae. The spindle joint is therefore not what makes
the replay worse. One difference with C++ remains in that template: the chassis-arm pivot is
`ChJoint(REVOLUTE, chassis, m_arm, ChFrame(mid(TA_O, TA_I), rot))` (ChSemiTrailingArm.cpp:142-150), a
ChLinkLockRevolute without bushing data, with Z along TA_O - TA_I and Y normal to the arm plane; the port builds it at
rust/src/axle/semi.rs:100 as `Joint::revolute(chassis, arm, center, axis)`, a world-axis revolute, the kind that the
repair a19b6d0b44 replaced for the control arms of the double wishbone, the strut and the multi-link but not here.
To check at the repair.

## Next

Wait for `rust-motors-fix3` to move (fetch every 10 minutes), then step 2 test by test against 20fb5b34ae, with the
largest error per column at c09dceff49 and at the new head.
