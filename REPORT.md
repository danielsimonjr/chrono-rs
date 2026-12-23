# suspension-rest

Branch `rust-suspension-rest`, last commit `18f68907d2`.

## Open audit rows

| Folder of `wheeled_vehicle` | Before | After |
| --- | ---: | ---: |
| suspension | 474 | 0 |
| driveline | 68 | 0 |
| steering | 34 | 0 |
| antirollbar | 9 | 0 |
| subchassis | 8 | 0 |
| brake | 7 | 0 |
| **Lane** | **600** | **0** |

The whole table went from 13886 open rows to 13228. Rows outside the lane that closed with it: `UAZBUS_SAEToeBarLeafspringAxle` (38), `mrole_Driveline6WD` and `mrole_Driveline8WD` (22), two `DegressiveDamperForce` constructors.

## Ported

Errors are the largest of the replay; native and Wasm agree to the digits shown unless both are given.

| Fixture | Rows | Content | Largest error |
| --- | ---: | --- | --- |
| suspension-queries | 1046 | The queries of 23 templates on 26 files: GetSpring, GetShock and getters, ReportSuspensionForce, GetMass, COM, inertia, track | 3.2e-8 m, 3.8e-6 kg·m², 3.4e-2 N, 1.8e-6 m/s after 160 steps |
| suspension-logs | 788 | LogConstraintViolations (194 joints), LogHardpointLocations, GetAntirollBody, AddVisualizationAssets (312 cylinders, 120 link shapes) | 8.0e-16 m, 2.8e-7 rotation, 1.2e-15 m |
| suspension-getters | 615 | Every data getter of the 23 JSON classes | exact; functors 4.2e-16 relative |
| generic-suspension | 306 | GenericWheeledSuspension on three files with a real steering and balancer | 1.1e-14 at assembly; 4.8e-8 m, 3.4e-2 N, 6.9e-6 m/s, 2.7e-4 N·m under load |
| subsystem-reports | 125 | Component lists, mass properties, violations and shapes of the rack, Pitman arm, Pitman arm with shafts, rotary arm, anti-roll bar, balancer and brakes; swing on compliant pins | 8.6e-14; 3.2e-8 m (rack actuator); swing 2.8e-11 m and 2.6e-8 rad/s (Wasm 9.2e-11 and 4.2e-8, another norm) |
| driveline-sync | 84 | Run-time interface of ChShaftsDriveline2WD to 8WD | speed 8.2e-11, torque 5.7e-9 relative |
| driveline-simple | 294 | ChSimpleDriveline and ChSimpleDrivelineXWD | speed 5.9e-14, torque 5.2e-13 relative |
| degressive-damper | 66 | The four constructors of DegressiveDamperForce | 1.9e-16 relative |
| models-drivelines | 31 | Adds the 6WD and 8WD mrole classes | exact (Wasm step 1.1e-10) |
| models-leafsprings* | 1235 forces, 96 torques | Adds UAZBUS_SAEToeBarLeafspringAxle | 4.5e-16 relative |

New readers: `ShaftsDriveline6WD` and `8WD`, `Vehicle-Frame Inertia` of the Pitman and rotary arms, products of inertia of the Pitman arm, `Bushing Data` of a Balancer and of generic joints, `Subchassis` mounts, visualization primitives, a coefficient per stroke of the degressive damper (JSON, checkpoint, YAML), damping factors of the SAE springs.

## Errors of the port that the replays found

- The cylindrical guide of the MacPherson strut turned with the strut. ChLinkLock measures in the frame of its second body, the upright.
- The prismatic guide of the rack turned with the chassis instead of the link.

Both are fixed. The difference is of second order, so the earlier trajectory replays did not see it and still pass.

## C++ defects

Mass properties (`GetMass` and `GetInertia`):

- ChLeafspringAxle, ChDeDionAxle, ChPushPipeAxle, ChRigidPanhardAxle: the axle tube gets the inertia of the axle shaft (`ChLeafspringAxle.cpp:216`; UAZBUS rear, 21.8 kg·m² off).
- `ChDeDionAxle.cpp:288`: 243.41 kg for 198.41. `ChToeBarDeDionAxle.cpp:428` omits the Watt links.
- `ChPushPipeAxle.cpp:234`, `ChRigidPanhardAxle.cpp:271` and their toe-bar versions omit the Panhard rod and the anti-roll arms.
- `ChSolidAxle.cpp:432` omits the track bar. `ChMultiLink.cpp:353` counts the upper arm for the lateral link (57.992 for 52.324 kg).
- ChRackPinion and ChRotaryArm never update their center and inertia after installation.

Reads past the end and crashes:

- `ChSolidAxle.cpp:593-599` prints six values of a one-row violation.
- `ChThreeLinkIRS::LogHardpointLocations` has nine names, of another template, for fourteen points.
- `~ChShaftsDriveline6WD` and `8WD` (line 37) use the central differential without `IsInitialized` and segfault on an uninitialized object.
- The generic replica files segfault without a steering subsystem.

Behaviour:

- `ChShaftsDriveline8WD::GetSpindleTorque` uses differential reactions in place of the clutch reactions. After `Disconnect` all four shaft drivelines keep the last torques.
- `ChSimpleDriveline` and `XWD`: `Disconnect` leaves the last loads on the axle shafts while `GetSpindleTorque` returns zero.
- `UAZBUS_SAEToeBarLeafspringAxle.cpp:219` damps the rear lateral spring with the front stiffness.
- `RemoveVisualizationAssets` leaves shapes on seven of the 26 files (SAE, toe-bar push-pipe, Panhard and three-link axles). ChAntirollBarRSD draws its arms in `Initialize` and has no removal.
- `ChRigidPinnedAxle` offsets one end of its pin cylinder only. `DeDionAxle.cpp:88` replaces the stabilizer point by the origin.
- `RotaryArm::Create` does not read `Vehicle-Frame Inertia`.
- A generic suspension reports its unmirrored springs and joints on neither side.

## Decisions to check

- `ChBrakeShafts::m_locked` is n/a because the flag is set to false and never read. That reason is not in the list of the brief.
- 590 getter rows of the suspension headers now cite `SuspensionSpec::getter`. Rows that were already closed lost their earlier evidence text.
- Port keys without a C++ reader: the 6WD and 8WD templates, `Vehicle-Frame Inertia` on a RotaryArm, the two damping factors of `Leafspring`, `Damping Coefficient Compression` and `Expansion`.
- Constraint violations are compared as norms. The port does not keep the marker axes, so the single components are not reproduced. The guide of a leaf spring axle is checked on y, z and a lower bound from e1, the three of four values that C++ prints.
- Shapes carry no color.
- `driveline-simple` checks negative torque at imposed speeds only: on the bias ramp it drives the wheels apart and amplifies rounding about eightfold every five steps, so a replayed run would not measure the port.
- Two tolerances of `driveline-simple` were changed after a first failure. The torque bound ignored the slope of the bias ramp, and the scenario was unstable as above. The speed bound went from 1e-10 to 1e-12. The torque bound of 1e-13 now holds for the probes only; the run has 2.8e-10, against a measured 5.2e-13.

## Reused, removed, new

- Reused: `composite`, `wheeled::part_inertia`, `SuspensionSpec::from_json`, the bench of `driveline-initial.sh`, `Bushing`.
- Removed: the refusals of the inputs listed under new readers, and the unit tests that asserted them.
- New files: `axle/{query,getters,logs,shapes}.rs`, `joints/violation.rs`, `steering/report.rs`, `driveline/control.rs`, `wasm/subsystem.rs`.
- Small edits outside the lane's files: `powertrain.rs` (torque split without the threshold), `links.rs` (scalar state of a rotational spring), `vehicle_json.rs` (`Orientation` as a quaternion), `wasm/wheeled.rs` (balancer handles).
- Left duplicated: `ShaftDriveline` lock and disconnect overlap with `wheeled/sync.rs`, and `Template::is_steerable` with `SuspensionSpec::steerable`. Both counterparts belong to vehicle-rest.

## What remains

- The MAN suspensions and `mrole_DoubleWishbone` are not in the model tables. `tsda` can now describe their shocks; the generators do not extract the classes yet. The MAN vehicles, `mrole_VehicleFull` and `UAZBUS_SAEVehicle` wait for a reader that uses such tables.
- Shaft engines and gearboxes (`ChShaftsThermalEngine`, `ChShaftsGearbox`, `ChShaftsGearboxAngled`) of task 3 were not touched. They are core classes outside the six folders and still have open rows.
- `port-chain` has 17 commits that this branch does not have. Nothing was merged.

## Gates

| Gate | State |
| --- | --- |
| clippy native and wasm, doc, rustfmt of lib.rs and the edited tests, check-parity | pass |
| Full native suite | 869 of 870 test binaries pass. The one failure, `driveline_json`, still expected the 6WD template to be refused; it was corrected and passes. The suite was not run again as a whole |
| `web/test.mjs`, `boundary_fuzz.mjs`, `check-portable.sh` | pass on the release build of the last code change |
| Node replays | the 18 of the lane and its neighbours pass on the release build; the others were not run |
| Mutation tests | each new replay fails for every mutation tried |

The commits after that run change one test file, documentation and audits only. Commit `850257dd76` broke two tests (`driveline_json` and the class count in `vehicle_models`); later commits repair them, so a bisection may stop there.
