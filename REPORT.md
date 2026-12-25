READY: 8a3f91c6

# Lane physics-motors: report

Branch `rust-physics-motors`, last commit 8a3f91c6. That commit merges origin/main at 75554b04; its only conflicts were the generated count tables, which were regenerated.

## Last gate

All eight steps ran on 6b147570, which already contained a merge of main, Linux, Rust 1.100.0:

1. `cargo fmt --check`: exit 0.
2. `cargo doc`: exit 0.
3. `cargo clippy --all-targets`: exit 0.
4. `cargo test --locked --no-fail-fast`: exit 0, 6414 passed and 0 failed. The two known failures, `wheeled_sync` and `vehicle_cosim_wheeled`, passed on Linux.
5. Wasm clippy: exit 0.
6. `package.sh --runtime && check-wasm.sh dist-runtime`: exit 0.
7. "Prepare standalone package": every command passed except the last `cmp`, which needs `target/wasm.bin` from the earlier CI step "Verify native and WebAssembly checkpoint exchange". I ran that step, which passed. `resume.mjs` refuses to overwrite an existing file, so I wrote the replay to a new file name; `cmp` then matched.
8. `check-portable.sh`: exit 0.

After the merge at 8a3f91c6 I ran only `cargo fmt --check`, the native clippy and the six replays of this lane; all passed. The whole suite was not rerun after that merge.

Before each push I also ran `rust/web/test.mjs` and `boundary_fuzz.mjs` (0 defects).

## Open audit rows

- At the start: 363 open rows in the headers of this lane.
- Now: 58.
- 13 headers are fully closed: ChLinkMotorLinearDriveline, ChLinkMotorRotationDriveline, ChShaft, ChShaftBodyConstraint, ChShaftsAppliedTorque, ChShaftsClutch, ChShaftsCouple, ChShaftsGear, ChShaftsLoads, ChShaftsMotor, ChShaftsThermalEngine, ChShaftsTorque, ChShaftsTorsionSpring.

## Classes ported (fixture, sample count, largest error native / Wasm)

| Class | Fixture | Samples | Native | Wasm |
| --- | --- | --- | --- | --- |
| Driveline motors: GetNumCoordsPosLevel, GetNumConstraints(Bilateral) and GetInnerShaft2RotDirection for every spindle and guide | motor-driveline-queries.csv (new output of motor-driveline.sh) | 7 rows | exact | exact |
| ChShaftsFreewheel: every getter, converged PSOR | shaft-freewheel.csv (new generator) | 488 rows | 1.4e-11 rad, 2.7e-8 N m | 1.3e-11 rad, 2.7e-8 N m |
| ChShaft counts | shaft-coordinates.csv (new) | 1 row | exact | exact |
| ChLinkMotorRotation GetMotorNumTurns and GetMotorAngleWrapped | motor-angle-parts.csv (new) | 121 rows | exact | exact |
| ChShaftsTorsionSpringDamper and ChShaftsElasticGear settings getters | existing shafts-loads.csv | 56 loads | 1e-11 relative bound | same |

Other tests:
- `shaft_archive.rs/.mjs`: a train with one item of every kind, and a coupled train with gearboxes and shaft-body couplings, restart bit for bit. These close the ArchiveOut and ArchiveIn rows.
- Unit tests in `rust/src/coupled/driveline.rs` name `DrivelineShaft::resolve` (Update) and `DrivelineShaft::bias` (IntLoadConstraint_C).
- Mutations of the freewheel violation sign and of the tooth index rounding each fail the replay.

## C++ defects

1. `src/chrono/physics/ChLinkMotorRotation.h:53`: GetMotorAngleWrapped returns `fmod(mrot, CH_2PI)`, but its documentation states the range [-PI, +PI]. Input mrot = 4.483 rad gives 4.483; the documented result is -1.800. The port returns the documented value by default; `compiled_quirks` gives the compiled one.
2. Known before this lane and kept: GetLastTooth (ChShaftsFreewheel.cpp:123) loses a tooth to rounding (pitch = phase = 0.1, record 0.3 gives 0.2). The port snaps the record within 8 ulp, as before.

## What remains (58 rows) and what each needs

- **ChShaftsFreewheel IsEngaged and IsFree (2 rows).** Only the VI case is ported, where both are false. These need the engage and release decision that the C++ class makes with a linear solver (ChShaftsFreewheel.cpp:150-205), modelled like `ClutchControl::decide`, plus a SparseQR case in shaft-freewheel.sh.
- **Private count queries (11 rows):**
  - GetNumAffectedCoords of ChShaftsGearbox, ChShaftsGearboxAngled and ChShaftsPlanetary;
  - private GetNumConstraintsBilateral of ChShaftsGearbox, ChShaftsGearboxAngled, ChShaftsPlanetary, ChShaftsMotorPosition, ChShaftsMotorSpeed and ChShaftsTorqueConverter;
  - GetNumCoordsPosLevel of ChShaftsMotorSpeed and ChLinkMotorLinearSpeed.

  Each needs a constant and a compiled column printed through `ChPhysicsItem&`, as done for the driveline motors.
- **Update rows that compute rows (7 rows)** in ChLinkMotorLinear, ChLinkMotorLinearSpeed, ChLinkMotorRotationSpeed, ChLinkMotorRotationTorque, ChShaftsMotorLoad, ChShaftsMotorPosition and ChShaftsMotorSpeed. Each needs a test that names its Rust item.
- **Link motors (rest):**
  - the function getters (GetSpeedFunction, GetMotionFunction, GetForceFunction, GetAngleFunction) and SetTorqueFunction;
  - the motion and angle offsets of the speed and position motors;
  - SetGuideConstraint and SetSpindleConstraint with bool masks;
  - GetMotorPos, GetMotorPosDt2 and GetMotorAngleDt2;
  - SaveInternalState and LoadInternalState of ChLinkMotorRotation;
  - the JavaScript side of AvoidAngleDrift and GetAngleOffset;
  - the tests of ArchiveOut and ArchiveIn of ChLinkMotorLinearForce and ChLinkMotorLinearPosition;
  - ChLinkMotor() and the tests of the ChLinkMotorLinear and ChLinkMotorRotation constructors.

  The motor laws are spread over drive.rs, joints/motor_rotation.rs, chrono_archive and mbs_yaml. They need one function holder before the getters can be written once.
- **ChHydraulicCircuit (6 rows):** JavaScript for GetAreas, ComputeChamberLengths and ComputeChamberVolumes, the Vec2 and Vec3 aliases, and a test of SetDimensions. Also a deviation to resolve: Rust errors on non-positive lengths where C++ returns them, and ComputeChamberVolumes takes the stroke instead of the lengths.

## Reused, removed, new

- **Reused:** Couplings, Driveline, Spindle and Guide; `freewheel::evaluate` and `Link::freewheel_state`; ElasticGear and `ratio_from_radii`; `save_train`/`load` and `Couplings::checkpoint`/`restore`; the `sample()` helper of chrono.mjs.
- **New:**
  - Driveline counts and `inner_shaft2_rot_direction`;
  - FreewheelState, `Link::freewheel_query` and `ratcheting_step`. The JavaScript teeth option now calls Rust instead of computing 2π/teeth itself.
  - TorsionSettings and `Link::torsion_settings`, which also reads the compiled spring damper;
  - `ElasticGear::of_link`;
  - Shaft::COORDINATES, SUB_BLOCKS and `sub_block_size`;
  - `motor_num_turns` and `motor_angle_wrapped`;
  - Spindle::type_string and Guide::type_string;
  - 9 Wasm exports and their JavaScript functions;
  - 4 generators: shaft-freewheel, shaft-coordinates, motor-angle-parts, and the query output of motor-driveline.
- **Removed:** the duplicated spindle and guide tables of `wasm/coupled.rs`, which now use Spindle::ALL and Guide::ALL.

## Defects for other lanes

None found.
