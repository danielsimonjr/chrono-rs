READY: 91efb00e

# Lane physics-motors: review report

Branch `rust-physics-motors`. The lane was 8a3f91c6; the fixes are e26da044 to b3220e0f. 91efb00e merges origin/main at eeaf63c6; its only conflicts were the generated count tables, written again with `node rust/check-parity.mjs --write`.

## Defects found and repaired

| # | Place | Input | Wrong result | Right result | Commit |
| --- | --- | --- | --- | --- | --- |
| 1 | `rust/src/shaft/drive.rs:490` (`wrapped`), `chrono.mjs drivenMotorState` | motor angle 4.48 rad | 4.48, the compiled fmod, as the default (148 of the 288 rows of shaft-drive.csv are outside the documented range) | -1.80; `compiledQuirks` gives 4.48 (ChShaftsMotor.h:45-46) | e26da044 |
| 2 | `rust/src/joints/motor_rotation.rs` `motor_angle_wrapped` | -1e-9 rad; -pi | rounded value; +pi | the same bits; -pi | e26da044 |
| 3 | `rust/src/shaft.rs` `solve`, Freewheel arm | 24 teeth, shaft A set back by 0.4 rad (0.157 rad past the tooth), dt 1 ms | recovery at 157 rad/s | 0.6 rad/s (ChShaftsFreewheel.cpp:252-256) | 22f21ef7 |
| 4 | `rust/src/shaft/freewheel.rs` `evaluate` | pitch = phase = 0.1, record 0.3 | no way to get the compiled tooth (0.2 rad) | `Link::freewheel_compiled`, `addFreewheel(.., {compiledQuirks: true})`, checkpoint tag 15 | b6e44adc |
| 5 | `rust/src/shaft/freewheel.rs` `freewheel_query` | free backward wheel that runs free | violation -0 | +0 | 5dae3448 |
| 6 | `rust/src/shaft/torsion.rs`, `rust/web/chrono.mjs` (2) | - | three comments stood before the wrong function | moved | 969f4c03 |
| 7 | `rust/audits` | - | 5 n/a rows named Rust items that do not do the work; 5 more named the wrong item | 5 reopened, 5 corrected | d83c9241 |
| 8 | `rust/web/chrono.mjs` `elasticGearRatio` | `true`, `"1"` | accepted as a radius | RangeError | b3220e0f |

The reaction tolerance of the freewheel replay was 1e-6 N m, 37 times the largest error (2.7e-8). It is now 1e-7.

Reopened rows: ChLinkMotorRotation:86 IntStateScatterAcceleration, ChLinkMotorRotationAngle:55 LoadKRMMatrices, ChLinkMotorRotationSpeed:105 LoadKRMMatrices, ChShaftsLoads:38 ComputeShaftShaftTorque, ChShaftsFreewheel:198 LoadConstraintJacobians. I compared all 217 n/a rows of these headers with main; the other reasons are a language property or a hook done by a named Rust item.

## Tests against faults

I put 98 numbered one-line faults in one build, chosen at run time, and ran 7 native replays and the related unit tests for each. The same numbers ran against the 7 Wasm tests.

- They cover the functions behind 86 of the 90 ported rows that the lane closed or rewrote, so more than the 40 asked for (13 of the faults are in the Wasm layer, the counts of ChShaft and the bilateral count of the freewheel among them). The other 4 are constructors and one class row (ChShaftsCouple:25, ChShaftsMotor:26, ChShaftsTorque:27, ChShaftsFreewheel:37).
- Rows of a sampled folder that failed: src/chrono/physics 1. ChShaftsFreewheel:180 (IntLoadConstraint_C) was closed although its own text said that the clamp is absent. It is defect 3. All lane rows are in this one folder.
- Freewheel violation sign, tooth index and tooth sign: `freewheel_follows_the_compiled_class` fails for each.
- GetLastTooth: factors 7 and 9 in place of 8, and no cap at 1e-8 of the pitch, fail in `the_snap_onto_a_tooth_ends_at_its_tolerance`. No test fixed the bound before.
- Old code of defects 1, 2 and 3: the new tests fail with it.

Faults that no native test caught at first:

1. `ElasticGear::of_link` without the check for a phase on B. Test added in shafts_loads.rs (69dceea9).
2. A wrong value in the record of the compiled elastic gear (tag 14) in the 7 replays. shaft_archive.rs and .mjs now hold both compiled variants (b6e44adc).

Faults that the Wasm tests do not catch but a native test does: the names of `Spindle::type_string` and `Guide::type_string`, `Driveline::num_coords_pos_level` and `num_constraints` (JavaScript has its own copy of the names and counts), the second shaft in the bias of the rotation driveline, and the records of the plain clutch, the plain planetary gear and the driveline couplings.

## Reference tables

Own build of Chrono_core (Release, GCC, no OpenMP). shaft-freewheel (the first 488 rows too), shaft-coordinates, motor-angle-parts, motor-driveline-queries, shafts-loads and shaft-drive: byte for byte equal to the committed files. The generators compile and call the real C++ classes.

motor-rotation-driveline.csv and motor-linear-driveline.csv, which this lane did not change, differ by at most 1.9e-9 and 2.2e-9 absolute (8e-10 relative) on this machine. I did not replace them.

## Bad input

100507 raw calls of the 11 new or changed exports (NaN, infinities, 2^31, 2^32 - 1 and unknown identifiers): no trap, no memory growth. 185 bad calls through JavaScript throw and leave the checkpoint unchanged. The limits: 4294967295 teeth is accepted and 4294967296 is refused; block 4294967295 is accepted and 4294967296 is refused; item 65536 of a train is accepted and the next is refused, with the full train restored bit for bit.

## Second implementations

- Spindle names: `rust/web/chrono.mjs:1434` (`SPINDLES`) and `:12720`; Rust `Spindle::ALL` and `type_string` in `rust/src/coupled/driveline.rs`.
- Guide names: `rust/web/chrono.mjs:12728`; Rust `Guide::ALL` and `type_string`.
- Angle range: `rust/src/math/utils.rs:82` `wrap_angle` ports ChWrapAngle, a different C++ function with a half-open range. `motor_angle_wrapped` now uses `robot::motor::libm_remainder` in place of its own code.
- Turn count: `motor_num_turns` (floor, ChLinkMotorRotation.h:49) and `Train::driven_motor_state` (towards zero, ChShaftsMotor.h:42) differ in C++ too.
- A search for the names of the lane's items in all fetched branches found none outside this lane.

## C++ defects

1. `ChLinkMotorRotation.h:53` and `ChShaftsMotor.h:46`: GetMotorAngleWrapped is documented in [-pi, pi] and returns `fmod(angle, 2 pi)`. Input 4.483 rad gives 4.483.
2. `ChShaftsFreewheel.cpp:123` GetLastTooth: pitch 0.1, phase 0.1, record 0.3 gives 0.2 rad; the tooth at 0.3 rad is lost.
3. A small difference, not in the documentation: the C++ class samples the ratchet record at the start of a step only. A caller that moves a shaft back between two steps loses the angle of the last step (0.94761 becomes 0.94561 rad with the set-back at step 400). The port records the end of the step too.

## Wrong claims of the author

- "ChShaftsLoads is fully closed": ComputeShaftShaftTorque was closed as n/a. 12 headers are fully closed, not 13.
- "Now 58 open rows": 63.
- "9 Wasm exports": 10.
- The deviation of GetLastTooth was "kept", but without `compiled_quirks`.
- The remaining claims that I checked are true: the errors, the row counts and the table of ported classes.

## Open rows

All in src/chrono/physics. The headers of the lane: 363 open, 4 n/a and 530 closed on main; 58, 221 and 618 at 8a3f91c6; 63, 216 and 618 now. Whole repository: 5813 at 8a3f91c6, 5818 at b3220e0f, 5695 at 91efb00e with the new main.

| Header | Open | Waits for |
| --- | --- | --- |
| ChHydraulicCircuit | 6 | JavaScript for GetAreas and the chamber functions, the Vec2 and Vec3 aliases, a test of SetDimensions |
| ChLinkMotor | 1 | a common motor type |
| ChLinkMotorLinear | 6 | GetMotorPos, GetMotorPosDt2, the guide mask of five flags, tests |
| ChLinkMotorLinearForce | 5 | function getter in JavaScript, tests of set and archive |
| ChLinkMotorLinearPosition | 5 | motion function and offset getters, archive tests |
| ChLinkMotorLinearSpeed | 5 | function getter, motion offset, coordinate count, Update test |
| ChLinkMotorRotation | 6 | spindle mask of five flags, GetMotorAngleDt2 with IntStateScatterAcceleration, SaveInternalState and LoadInternalState, a constructor test |
| ChLinkMotorRotationAngle | 3 | angle function and offset getters, tangent matrices |
| ChLinkMotorRotationSpeed | 7 | speed function, offset and drift option in JavaScript, archive in JavaScript, Update test, tangent matrices |
| ChLinkMotorRotationTorque | 2 | SetTorqueFunction, Update test |
| ChShaftsFreewheel | 3 | the engage and release decision of the linear solvers |
| ChShaftsGearbox, ChShaftsGearboxAngled, ChShaftsPlanetary | 2 each | private count queries |
| ChShaftsLoads | 1 | a torque law given by the user |
| ChShaftsMotorLoad | 1 | a test that names the item of Update |
| ChShaftsMotorPosition | 2 | bilateral count, Update test |
| ChShaftsMotorSpeed | 3 | coordinate and bilateral counts, Update test |
| ChShaftsTorqueConverter | 1 | bilateral count |

## Gate

At 8a3f91c6: `cargo fmt --check` exit 0; whole `cargo test`: 6442 passed, 0 failed, 1 ignored, so there was no failure to repair.

At 91efb00e (origin/main at eeaf63c6 included):

1. `cargo fmt --check`: exit 0
2. `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps`: exit 0
3. `cargo clippy --locked --all-targets -- -D warnings`: exit 0
4. whole `cargo test --locked --no-fail-fast` (debug info 0): 6473 passed, 0 failed, 1 ignored in 1047 results; `wheeled_sync` and `vehicle_cosim_wheeled` pass: exit 0
5. `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings`: exit 0
6. `sh rust/package.sh --runtime && sh rust/check-wasm.sh dist-runtime` (boundary fuzz of 3146 exports: 0 defects): exit 0
7. step "Verify native and WebAssembly checkpoint exchange": exit 0
8. every command of "Prepare standalone package", the last `cmp` included: exit 0
9. `bash rust/check-portable.sh`: exit 0

The steps ran in a separate worktree at that commit, in this order.

During this gate origin/main moved to 94ad7c3280 (#373). That merge is not made and not gated here. A trial merge (`git merge-tree`) has conflicts only in the generated counts of `rust/PARITY.md` and `rust/audits/README.md`; run `node rust/check-parity.mjs --write` after it. The two sides also change `rust/web/chrono.mjs`, `rust/README.md` and `src/tests/rust/regen-map.tsv`, which merge without a conflict.

The same nine steps also passed at b3220e0f, before the last merge of main (6446 passed, 0 failed, 1 ignored).

## Not read or not run

- I did not run the Python and C# bindings, the relay and the browser tests of CI, and nothing on Windows or macOS.
- Between the commits I built and ran the tests at 22f21ef7 and at the last commit only.
- The ported code of the other lanes that came with the merges of main was not read.

## Defects for other lanes

None in code. `rust-physics-system` and `rust-physics-links` merge with this branch without a conflict in code; only the generated counts of `rust/PARITY.md` and `rust/audits/README.md` conflict. Run `node rust/check-parity.mjs --write` after the merge.
