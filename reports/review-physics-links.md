READY: 31cf63d632aa55473f867cda467290471a63ee0c

# Review of the lane physics-links

Base: main `eeaf63c6`. The branch had five feature commits (`635e72cc`, `da9b0270`, `d276ea45`, `c03f1e85`, `568574af`). The
review added the commits after the merge `69341777`. No C++ source of `src/chrono` changed. No tolerance was loosened, no
case skipped and no reference value edited. The first 240 rows of `link-lock.csv` are the same bytes as before.

## Defects found and repaired

Paths are in `rust/`. The line is the place of the repaired code.

| # | Place | Input | Wrong result | Right result | Commit |
|---|---|---|---|---|---|
| 1 | `src/joints/lock.rs` polar limit in `update` | Limit Rp active, Z axes of the markers aligned | the angle came from `acos` of a value above 1 (NaN) | finite angle, no torque at the pole | `bd6ee63f` |
| 2 | `src/joints/lock.rs` `update` | body states or laws whose product overflows (1e300) | `Some`, with infinite values in the state | `None`, state unchanged | `736472e6` |
| 3 | `src/joints/bushing.rs` `write_archive` | first byte of the archive changed from Mount to Spherical | accepted, with another type | refused by the checksum | `686537fd` |
| 4 | `src/wasm/link_lock.rs` `link_lock_loads` | a multiplier that makes the reaction infinite | the call failed, but the joint kept the new reaction | joint unchanged; 19 multipliers (3 bilateral rows and 16 limit rows) are the most, not fewer | `07a9d9fd` |
| 5 | `src/joints/lock.rs` `write_archive` | motion functions with an active limit, saved after `update` | the archive lost the imposed coordinates that the limit holds, the multipliers and the initialized flag; the next update differed | equal bits after the restart, in every compiled case | `0fe3ac45` |
| 6 | `src/joints/lock.rs` `int_state_scatter_reactions` | locked E0 row (`build_link_mask`) | the reaction torque left out the E0 row | each row takes its own multiplier; the compiled result with `compiled_quirks` | `e97a5df4` |
| 7 | `src/joints/lock.rs` limit rows | FREE joint with an active limit | the limit acted, and no option gave the compiled zero row | default as before, compiled result with `compiled_quirks` | `e97a5df4` |
| 8 | `src/joints/lock.rs` imposed angle sets | Euler or Cardan set with ang1 = ramp | the finite differences of the C++ code: second derivative near zero | exact derivatives by default; the finite differences with `compiled_quirks` | `733e37ec` |
| 9 | `web/chrono.mjs` `linkParameters` | an actuator with a setpoint law, restored from the checkpoint of a native world | law kind 8 read as `sineStep` or undefined | `{ kind: "setpoint", value, rate }` | `228aa1b5` |
| 10 | `web/chrono.mjs` `createLinkLock().setForce` | a good stiffness with a bad modulation in one call | error, but the stiffness was set | error, term unchanged | `6609343a` |
| 11 | `audits/ChLinkLock.h.tsv`, `audits/ChLinkMarkers.h.tsv` | GetMotionX to GetMotionAng3 and GetMotionAxis closed without a JavaScript getter; GetVisualModelFrame `n/a` without a valid reason | closed rows without the item | `motion()` and `state().visualModelFrame` exist and are tested | `6609343a`, `bbdacd0b` |
| 12 | `PARITY.md` | merge of main | rows of the parity table lost by the merge of this review | restored | `fc7f99df` |

## Faults that no test caught, and the tests added

- Limits: the table had one side of the bounds. Cases 23 to 26 put every limit below, in both cushions and above.
- Locked E0 row, FREE joint with limits, angle sets, markers at one pose: cases 27 to 35.
- `Lock(true)` and `Lock(false)`: 26 rows, one for each flag and compiled subclass (13).
- Shaft getters: the shafts lay on the turn axis, so a wrong transform passed. New tests with tilted shafts and bodies
  turned about X and Y, in Rust and JavaScript.
- Restore exports: tested at 4096 and 4097 bytes, with values that are not bytes, 200 rounds without memory growth. The
  largest valid archive has 3512 bytes, so no valid archive reaches the limit: the test cannot tell a limit of 4096 from
  one of 4095.

One line was broken at a time in a scratch copy, with the native tests of `link_lock`, `link_bushing` and
`link_parameters`: 33 faults, 33 caught (sign of the upper limit row, q_4 term, mask entries of Oldham and PlanePlane,
sign of a lower limit in the scatter, gaps and rates of the limits, cushions, polar and distance limits, rest length,
relative angle, Ct and Qc of the motion functions, moments, angle sets, marker 2 of `Lock(true)`, `change_type`, recovery
clamps, `cqw_row`, visual frame, bushing degrees of freedom, `GetTorque`, damping diagonal, pulley ratio and shaft
directions, gear shaft 2).

Five more faults at the shared code, with `link_force`, `multicore_bilateral`, `archive_hinge`, `archive_anchor`,
`archive_free` and the link tests: four caught at once (row index of the multicore links and of the archive anchor,
`cqw_row`, sign of the damper). One survived the native tests: `Modulation::pack` with the end values of a sine step in
the wrong order. The last commit adds a test of each kind, which catches it.

No fault was planted in the Wasm exports, and the JavaScript tests were not run on the faults.

## Reference tables made again

Own reference build of the C++ sources. `link-lock.csv` and `link-bushing.csv`: same bytes. `link-force.csv`: at most
4.5e-13 from the committed file (last digits), inside the tolerance.

Largest errors: `link-lock` 2.3e-12 native, 3.6e-13 Wasm (tolerance 1e-11); `link-bushing` 1.3e-13 Wasm; `link-force`
4.5e-13 Wasm.

## C++ defects, each read in the C++ text

| Place | Input | Result |
|---|---|---|
| ChLinkLock.cpp:2068 `SetRotationRepresentation` | every value | the condition joins `!=` with `||`, so it always holds and the call throws |
| ChLinkLock.cpp:1583 `LoadConstraintJacobians` | FREE joint with an active limit | returns when `m_num_constr` is 0; the limit rows stay zero and the limit has no effect |
| ChLinkLock.cpp:852 `IntStateScatterReactions` | locked E0 row | does not step over E0; E1 to E3 and the limits take the multiplier and row before their own |
| ChRotation.cpp:304 `QuatDt2FromAngleSet` | any angle set | divides once by the step and uses the angles of the second derivative as a first-order step: the result is near zero |
| ChVector3.h:442 `VangleYZplaneNorm` | unit vector with x above 1 by rounding | `acos` gives NaN |
| ChLinkLock.cpp:81 copy constructor | copy of a revolute joint after `Lock(true)` | `BuildLinkType(other.type)` after the copy of the mask: the copy is not locked. Read in the text only, not run. The Rust `Clone` keeps the mask |

The first four have the documented result by default and the compiled result with `compiled_quirks`, with tests of both.
The NaN of the fifth is not kept: the port clamps the cosine.

## Audit rows

A sample of 40 of the 211 closed rows that the branch changes (all in `src/chrono/physics`; the other folders have no
changed row): 36 pass a text check of the Rust item, the JavaScript item and the test. The other four (Clearance 1,
Gear 2, LinActuator 1) name a field in brackets, which the check could not parse; read by hand they are right. Failing
rows of the sample: 0. The sample was drawn after the corrections of `bbdacd0b`. Outside the sample I found the 8 wrong rows of defect 11. Every `n/a` row was read.
The rows of IntToDescriptor, IntFromDescriptor, InjectConstraints and ConstraintsBiReset stay `n/a`, because they name
the items that do the work.

Open rows before and after, by header of `src/chrono/physics`: ChLinkLock 115 → 0, ChLinkMarkers 25 → 0, ChLinkForce
12 → 0, ChLinkLimit 14 → 0, ChLinkMask 6 → 0, ChLinkBushing 12 → 0, ChLinkLockScrew 8 → 0, ChLinkLockLinActuator 8 → 0,
ChLinkLockTrajectory 7 → 0, ChLinkLockPointSpline 6 → 0, ChLinkLockGear 31 → 14, ChLinkLockPulley 27 → 15,
ChLinkLockClearance 22 → 15, ChLinkBase 9 → 3, ChLinkDistance 2 → 1. The "before" counts are those of the author; the
"after" counts were made again with `node rust/check-parity.mjs --open`.

What the open rows wait for:

- Gear: compliant teeth, reset of the counted turns, a setter of the ratio from two values.
- Pulley: per-link state for the phase and the wheel angles; getters of the shaft frames and belt points.
- Clearance: friction and restitution, which no C++ code applies; getters of the contact point and the diameter.
- ChLinkBase: count of affected coordinates and the visual frame of the base class.
- ChLinkDistance: a joint without bodies.
- Not touched by the lane: ChLinkTSDA, ChLinkRSDA, ChLinkRevolute, ChLinkRevoluteSpherical, ChLinkRevoluteTranslational,
  ChLinkUniversal, ChLinkMate, ChLinkLockBrake, ChLinkMotionImposed, ChJoint and the motor headers (the motor lane).

## Row code of ChLinkLock that is still separate

`multicore_contact/links.rs:226` and `chrono_archive/anchor.rs:368` (Lock, Prismatic, Spherical) call `lock_jacobians`.
These still have their own rows:

- `src/chrono_archive/anchor.rs:105` `check_orbit`, and the loops of the mate, revolute and motor forms in `append`
- `src/joints.rs:506` `lock_rows` and `src/joints.rs:527` `angular_rows` (joints of a `System`)
- `src/joints/slide.rs:123`, `src/joints/marker.rs:361`, `src/loads/link.rs:57`

## Limits of the port

- A `System` does not step a general `joints::LinkLock`. Markers with a motion of their own are not ported.
- `LinkBushing::initialize` keeps the settings of a force term that exists; the C++ code makes new terms.

## Claims of the author that were wrong

- The archive "keeps every setting": it lost the state of defect 5.
- "Every type of the C++ enum" was true, but the limits, `Lock` of 11 subclasses and the angle sets had no compiled value.
- Motion getters closed for JavaScript: no such getter existed.

## Defects for other lanes

None found.

## Duplicate work

Of the 262 branches `rust-*` on origin, none that is ahead of main changes the lock, bushing, marker, link force, link
limit or link mask code, the archive anchor or the multicore links. Checked by file name with `git diff --name-only`.

## Conditions of the lane

- No `archive_*` or multicore test and no recorded archive file changed (`git diff --name-only origin/main...HEAD`).
- The multicore type `LinkLock` still has the same name as `joints::LinkLock`, and calls its row code.
- `src/links/force.rs` and `src/links/limit.rs` gain only a round-trip test each. No motor item is in the diff.
- The generators compile the real ChLinkLock and ChLinkBushing classes. The tolerance of both new tables stays 1e-11.
- Defects 9 and 10: the new test was run with the JavaScript before the fix and failed. Defects 1 to 5 failed in the native
  tests before the fix. Defects 6 to 8 were found by the new compiled rows. Commit `6609343a` holds two changes: the
  getters, and the checks of `setForce` and of a body rotation.

## Not read or not run

- The remaining loops of `anchor.rs append` and `loads/link.rs` were searched, not read line by line.
- The rows of audits outside the changed files were not sampled.
- `SetMotion` with a function type outside the four laws of `Modulation` cannot be given, so it was not compared.

## Last gate

`origin/main` was fetched again before the last push and is still `eeaf63c6`, which the branch contains. The last commit
is `31cf63d6`. After `eda64180` only the README, one comment in a test module of `src/links/limit.rs` and tests changed.

| Gate | Commit | Result |
|---|---|---|
| `cargo fmt --check` | 31cf63d6 | pass |
| `cargo doc -D warnings` | 46164920 | pass |
| `cargo clippy --all-targets -D warnings` | 31cf63d6 | pass |
| `cargo clippy` for wasm32 | 46164920 | pass |
| Whole Rust suite | eda64180 | 1045 of 1045 test programs, 6478 tests pass, 0 fail, 0 ignored |
| Doc tests | 31cf63d6 | 5 pass, 1 ignored in the source |
| Tests of the lane | 31cf63d6 (`link_force`), 46164920 (others) | pass |
| `package.sh --runtime` | eda64180 | pass |
| Suites of `check-wasm.sh` | 31cf63d6, module of eda64180 | 934 of 934, and parity, runtime, web and fuzz self test pass |
| Checkpoint exchange, native and Wasm | 31cf63d6 | pass |
| Commands of "Prepare standalone package" | 31cf63d6 | pass, all 201 lines (131 programs) |
| `check-portable.sh` | 31cf63d6 | pass |

Three gates did not run as the brief writes them, to save time. The whole suite ran as the test programs of
`cargo test --no-run`, three at a time, and `cargo test --doc` apart. A first run of plain `cargo test` was stopped after
67 programs, all of which passed. The suites of `check-wasm.sh` ran three at a time from a copy of its list. The package
commands ran in a clone in the scratch folder. `wheeled_sync` and `vehicle_cosim_wheeled`, named by the lead as known
failures, pass here.
