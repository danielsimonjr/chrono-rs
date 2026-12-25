READY: 5e8af49c

# Lane physics-links: report

Branch `rust-physics-links`, last pushed commit `5e8af49c` (merge of origin/main into the lane; lane commits
635e72cc, da9b0270, d276ea45, c03f1e85, 568574af).

## Last gate (at 5e8af49c, after `git fetch origin main && git merge origin/main`)

| Step | Result |
| --- | --- |
| `cargo fmt --check` | exit 0 |
| `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps` | exit 0 |
| `cargo clippy --locked --all-targets -- -D warnings` | exit 0 |
| `cargo test --locked --no-fail-fast` (whole suite) | exit 0: 1041 result lines, 6444 passed, 0 failed, 1 ignored (wheeled_sync and vehicle_cosim_wheeled passed here too) |
| `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings` | exit 0 |
| `sh rust/package.sh --runtime && sh rust/check-wasm.sh dist-runtime` | exit 0, exit 0 |
| "Prepare standalone package" step of rust.yml (every command, run in a scratch clone of 5e8af49c) | exit 0 for every command. The first pass stopped at the last `cmp ../target/wasm.bin ../target/replay.bin` (exit 2: no `target/wasm.bin`, which the earlier workflow step "Verify native and WebAssembly checkpoint exchange" writes). After running that step (`checkpoint save`, `checkpoint.mjs`, `checkpoint verify`: exit 0), `node resume.mjs` to a new file and the `cmp`: exit 0, identical. |
| `bash rust/check-portable.sh` | exit 0: "Offline native and Wasm builds passed, with no Cargo dependencies or Wasm imports." |
| `node rust/web/test.mjs WASM` | exit 0: "WebAssembly simulation checks passed" |
| `node rust/tests/boundary_fuzz.mjs WASM` | exit 0: "boundary fuzz: 0 defects" |
| `node rust/check-parity.mjs` | exit 0 |

## Classes ported

| C++ class | Rust / JavaScript | Fixture (generator) | Samples | Largest error native / Wasm |
| --- | --- | --- | --- | --- |
| ChLinkLock, ChLinkMarkers, ChLinkLockLock, ChLinkMask (every lock type, motion functions, force and limit terms per DOF, Lock, SetDisabled, ChangeType, solver terms, archive) | `joints::LinkLock`, `createLinkLock` | `rust/tests/link-lock.csv` (`src/tests/rust/link-lock.sh`, 23 cases) | 240 rows × 7/23/32/34/54 | 1.48e-12 / 1.59e-12 measured at da9b0270; after d276ea45 both replays pass the declared 1e-11, worst not measured again |
| ChLinkForce, ChLinkLimit (getters to JavaScript, archive round trips) | `createLinkForce`, `createLinkLimit` getters | existing `link-force.csv` | read back | exact |
| ChLinkBushing | `joints::LinkBushing`, `createLinkBushing` | `rust/tests/link-bushing.csv` (`src/tests/rust/link-bushing.sh`, Mount, Spherical, coupling terms, rest) | 5 rows × 27 | 8.0e-14 / 1.27e-13 |
| Getters of ChLinkLockScrew, ChLinkLockLinActuator, ChLinkLockTrajectory, ChLinkLockPointSpline, ChLinkLockPulley, ChLinkLockClearance, ChLinkLockGear; their archive rows | `Joint::link_parameters`, `world.linkParameters` | analytic (stored inputs; shafts transformed to world axes) and checkpoint restarts bit for bit | 7 joint kinds | exact |

## One implementation

- `joints::lock::lock_jacobians` computes relM and the complete Jacobians Cq1_temp / Cq2_temp of
  `ChLinkLock::UpdateState` (ChLinkLock.cpp:410-432; ChLinkLockLock at 2202-2225) in the operation order of the
  compiled Eigen products. Three callers: the general `joints::LinkLock`, the multicore link rows
  (`multicore_contact::links::LinkLock::rows`) and the lock, prismatic and spherical rows of the archive anchor
  (`chrono_archive/anchor.rs`). The multicore copy of the Eigen arithmetic (`cross_q`, `to_cqw` and the block
  products) is removed; `cqw_row` is the one `Transform_Cq_to_Cqw_row`.
- The multicore tests (multicore_bilateral, multicore_container, multicore_measures, multicore_shafts and the
  unit tests) pass unchanged and bit for bit. All 18 archive test files and their Wasm replays pass unchanged; no
  recorded archive file changed.
- The multicore type keeps its name: it now calls the row code, it holds only body indices and marker frames
  for the system descriptor, and its public API is used by those tests.

## C++ defects

- ChLinkLock.cpp:2068, `ChLinkLockLock::SetRotationRepresentation`: the condition
  `rot_rep != ANGLE_AXIS || rot_rep != EULER_ANGLES_ZXZ || ...` holds for every value, so the call throws for every
  input (for example `RotRepresentation::ANGLE_AXIS`). The port sets the documented representation; with
  `compiled_quirks` it rejects every call as compiled. `ChLinkLockLock::UpdateTime` leaves the imposed rotation unchanged for RODRIGUES (the `default` branch at
  ChLinkLock.cpp:2145); the port rejects RODRIGUES.

## Known weak points

- `world.linkParameters` decodes a law with the modulation table: kinds 0-2 (constant, ramp, sine) agree with
  `MotorFunction::packed`; a setpoint law (packed kinds 3, 6-8) would come back mislabelled or undefined.
- The shaft world transform of `link_parameters` is tested with shafts along the turn axis only; the Wasm test
  uses unrotated bodies.
- The `UpdateTime` rows of the linear actuator, trajectory and point spline name `System::step`, which runs the
  marker rows; the archive rows of the screw, pulley and gear cite only the native checkpoint test.
- No mutation run was made on the bushing or on `link_parameters` (the link-lock replay failed on each mutated
  sign, factor and branch that was tried).
- Unverified, for the owner of `rotation`: `quat_from_angles` with the Cardan XYZ set and angles (0.3, 0, 0) did
  not look like a pure rotation about X.

## Open rows per header (before → after)

ChLinkLock 115 → 0; ChLinkMarkers 25 → 0; ChLinkForce 12 → 0; ChLinkLimit 14 → 0; ChLinkMask 6 → 0;
ChLinkBushing 12 → 0; ChLinkLockScrew 8 → 0; ChLinkLockLinActuator 8 → 0; ChLinkLockTrajectory 7 → 0;
ChLinkLockPointSpline 6 → 0; ChLinkLockGear 31 → 14; ChLinkLockPulley 27 → 15; ChLinkLockClearance 22 → 15;
ChLinkBase 9 → 3; ChLinkDistance 2 → 1; ChLinkTSDA 53 → 53; ChLinkRevoluteTranslational 25 → 25;
ChLinkRevoluteSpherical 18 → 18; ChLinkRevolute 18 → 18; ChLinkRSDA 15 → 15; ChJoint 13 → 13;
ChLinkMotionImposed 11 → 11; ChLinkUniversal 10 → 10; ChLinkLockBrake 10 → 10; ChLinkMate 8 → 8.

## What remains and why

The lane stopped at a header boundary to keep the budget for the last gate. Not started: ChLinkTSDA and ChLinkRSDA
(functor, ODE states, Jacobians), ChLinkRevoluteTranslational, ChLinkRevolute, ChLinkUniversal, ChLinkMotionImposed,
ChJoint, ChLinkMate (beam hinge rows), ChLinkLockBrake, and ChLinkRevoluteSpherical (kept last, after the Jacobian
work of rust-motors-fix2). Open in the started headers: ChLinkLockGear compliant teeth (SetTeethCompliant and its
stiffness, damping, IntLoadResidual_F, LoadKRMMatrices), ResetRotations and SetTransmissionRatio(mz1, mz2);
ChLinkLockPulley phase options, rotations, GetFrameShaft1/2, belt points and shaft distance; ChLinkLockClearance
friction, restitution, diameter and the contact getters; ChLinkBase GetNumAffectedCoords, GetVisualModelFrame and
IsRequiringWaking; the default constructor of ChLinkDistance. A System does not step a `joints::LinkLock` yet:
the general joint evaluates rows and solver terms standalone.

## Reused, removed, new

- Reused: `links::LinkForce` / `LinkLimit`, `physics::link_mask::LinkMask`, `functions` for the motion laws,
  `mbd_matrix` Gl/Gw and the Eigen-order products, `rotation` angle sets, the binary `archive`, `Joint` and the
  marker rules of the system joints.
- Removed: the Eigen-order Jacobian code and the `to_cqw` / `cross_q` copies of `multicore_contact/links.rs`.
- Rerouted: the lock, prismatic and spherical formulations of the archive anchor now build their rows from
  `lock_jacobians`; the older row loops stay for the mate, revolute and motor formulations, which are not
  ChLinkLock rows.
- New: `joints/lock.rs`, `joints/bushing.rs`, `Joint::link_parameters` / `LinkParameters`, Wasm `link_lock_*`,
  `link_bushing_*`, `link_parameters`, JavaScript `createLinkLock`, `createLinkBushing`, `world.linkParameters` and
  the getters of `createLinkForce` / `createLinkLimit`; generators `link-lock.sh`, `link-bushing.sh`.
