READY: 21775d0471fd09ee9ee88eed3957d06a887a98ac

# Lane models-feda

This report and its gates describe 21775d0471. The branch has later commits of the review (e9a036845e at the time of
writing), which this lane did not write or gate. They already settle two entries of "Defects for other lanes": the
compiled universal joints of the multi-link and the hardpoints of the double wishbone.

Branch `rust-models-feda`, merged with `origin/main` at 07405b6b2c.

## Open audit rows

| Folder | Before | After |
| --- | ---: | ---: |
| `src/chrono_models/vehicle/generic/suspension` | 108 | 0 |
| `src/chrono_models/vehicle/generic/tire` | 17 | 0 |
| `src/chrono_models/vehicle/generic` | 12 | 2 |
| `src/chrono_models/vehicle/feda` | 126 | 50 |

The review commits 25f71f26a and 1fc66ef6b reopened 6 rows that this lane had closed; they stay open here.

## Ported

Errors are relative to max(1, |value|); forces relative to 1 kN or more. The Wasm replays read the same files.

| C++ | Fixture | Rows | Largest error native | Wasm |
| --- | --- | ---: | --- | --- |
| Generic_RigidSuspension, RigidPinnedAxle, MacPhersonStrut, SolidAxle, HendricksonPRIMAXX | models-generic-suspension | 211 | 5.9e-14 | 5.9e-14 |
| FEDA_DoubleWishboneFront and Rear, damper modes 2 and 3 | models-feda-suspension | 580 | 1.9e-15 | 1.9e-15 |
| the same under a moving mass | models-feda-strut | 600 | 7.3e-13 (bound 1e-12) | 7.3e-13 |
| tire shapes and plots of the Generic and FEDA tires, Generic_Wheel, FEDA_Wheel | models-tire-visual, models-tire-plots | 104 | 0 | 0 |
| FEDA_Vehicle, Generic_Vehicle: 12 choices of arguments | models-two-axle | 990 | bodies and shafts 1.7e-15, lengths 5.6e-16, forces 5.3e-14, joints 1.2e-14 | the same |

In models-two-axle the rotation rows of the two universal joints of Generic_MultiLink differ by 2.6e-7 and 2.3e-4, under
bounds of their own. ChMultiLink.cpp:254-262 and 273-281 make a quaternion that is not a unit one from rounded axes.
A calculation with that quaternion gives the compiled values to 1e-15. The port takes unit axes at a right angle.

## Open, by name

- `FEDA.h`, 38 rows: the wrapper needs the simple-map powertrain, the initial wheel speeds and the brake lock of
  `vehicle_models/wrapper.rs`, which the lane models-man owns and which is not in main. The vehicle, tires, engine and
  transmission of the wrapper are ported.
- `FEDA_DoubleWishbone.h`, 8 rows: the FSD shock (damper mode 1). It waits for the springs with an ODE of
  rust-physics-links2, which is not in main. `FedaVehicle` refuses the mode 1.

- `FEDA_Vehicle.h`, 3 rows (the class and both constructors): the damper mode 1 and the chassis collision type.
- `Generic_Vehicle.h`, 1 row (`CreateAndInitializePowertrain`): the 7 mixed pairs of shaft and simple parts need a
  powertrain assembly that the port does not have.
- `Generic_Chassis.h` and `FEDA_Chassis.h`, 1 row each: the collision shapes of the chassis for PRIMITIVES, HULLS and
  MESH.

## Limits of the port

- `CarSpec::install_powered` and `addSyncedWheeledVehicle` take 5 of the 12 powertrain pairs of
  `Generic_Vehicle::CreateAndInitializePowertrain`: shaft engine with shaft transmission, simple engine with maps. The 7
  mixed pairs are refused, with no assembly in the port.
- Vehicles with shaft brakes or the simple driveline install and report, and have no step yet (lane models-cars3).
- By default every part starts with the speed of the chassis. C++ moves the chassis body only; that start is under
  `compiled_quirks`, and the fixture compares it for every body and shaft.
- `install_powered` with `compiled_quirks` starts the shafts of a 4WD driveline at rest (see the defect of `sync.rs`).
- No replay steps either whole vehicle against C++. They are compared after Initialize and for one displaced state.

## Shared functions changed

- `steering/report.rs`: `Subsystem::constraint_violations` gives the rack actuator the marker distance of
  ChLinkLockLinActuator. Before, `subsystem_reports` had a bound of 1e-7 for that row; it now has the 1e-9 of the others.
- `drive.rs`: new `Drive::rack_distance`; no existing function changed.
- `wheel.rs`: new `fit_fiala` and `fit_rigid`; `fit_tmeasy`, `fit_handling` and `mount` share one private function.
- `vehicle_models.rs`: `render` now calls the new `render_adding`; its result is the same.
- `physics.rs`: no change.
- None of the lanes models-man, models-trucks3, motors-fix2, physics-contact2, physics-links2, robot-rest2 and
  assets-io2 has a commit that is not in main on `drive.rs`, `steering/report.rs` or `wheel.rs`, except old ones that
  robot-rest2 carries from the history of the port.

## C++ defects

- Generic_Wheel.cpp:47 (also HMMWV_Wheel, Cherokee_Wheel): the rim cylinder is offset along Z, the wheel axis is Y. Default
  Y; the compiled one under `compiled_quirks`.
- FEDA_Vehicle.h:79: `SetRideHeight` has no effect, because only the constructor reads the value (FEDA_Vehicle.cpp:73-76).
  Default: it acts; the compiled one under `compiled_quirks`.
- FEDA_DoubleWishbone.cpp:352 and 393: a damper mode outside 1 to 3 leaves the shock without a functor. `FEDA_ShockODE` is
  never deleted.
- FEDA air spring: `pow` of a zero or negative height from 0.16 m deflection gives infinity or NaN. The port gives an
  infinite force and refuses the step.
- Generic_Vehicle.cpp:147-175 and 220-223: null parts for unsupported steering, driveline and suspension types. The port
  refuses them. Near line 195 the reduced rear wishbone uses the front class; the port does the same.
- ChSolidAxle.cpp:593-599: DebugLog reads past the end of a vector with one row.
- ChMultiLink.cpp:254-281: the quaternion above.
- ChChassis.cpp:160: `Initialize` with a forward speed moves the chassis body only. At 3 m/s the suspensions start at
  rest.
- ChShaftsDriveline4WD.cpp:192-201: the start speeds of the driveshafts divide by the gear ratios, but the gears of lines
  119 and 155 have the negative ratios. FEDA with wheel speeds 5, 6, 7, 8 rad/s: driveshaft -31.72, the gears impose
  31.72 rad/s.
- ChTMsimpleTire.cpp:280: WritePlots before the first Synchronize reads speeds that nothing set.
- Generic_TMsimpleTire.cpp:70, FEDA_TMeasyTire.cpp:93, FEDA_TMsimpleTire.cpp:81: no separator after the directory name.
  ChTMeasyTire::WritePlots writes an empty file.

## Defects for other lanes

- `rust/src/axle/logs.rs`, `SuspensionSpec::hardpoint_locations`: no double wishbone. `feda.rs` has the 16 points.

- `rust/src/wheeled/sync.rs:282-288` (models-man): `install_spinning` with `compiled_quirks` stops every shaft but the
  axle shafts. That is right for ChShaftsDriveline2WD. ChShaftsDriveline4WD.cpp:176-201 starts its five shafts in
  motion: FEDA with wheel speeds 5, 6, 7, 8 rad/s gives driveshaft -31.72, front -26.84, rear -36.6, boxes -5.5 and -7.5.
- `rust/src/axle/multi.rs:147-160`: the universal axes of the multi-link are made unit and orthogonal, C++ takes the
  frame of the quaternion that is not a unit one. Input: Generic_MultiLink, TL axes (0.272, 0.962, 0) and (0, 0, 1),
  chassis rolled by 0.02 rad about X: compiled -0.0200533829, port 0.0198275485 in size. The compiled value belongs under
  `compiled_quirks`. This is the reason for the bound 3e-4 of that row in models_two_axle.

## Planted faults

12 faults in `report.rs`, `wheel.rs`, `cars.rs`, `feda.rs` and `generic.rs`. A test failed for 8 at once. Three
survived and got a test each: the sign of the rack target, the tierod bodies of the reduced wishbone, the side of the
tires. Those three were planted again and a test failed for each. One is equivalent: the shock and the spring of the FEDA have the same chassis point.

## Reused and new

- Reused: the readers `ShaftVehicleSpec`, `SimpleVehicleSpec` and `VehicleSpec`, `WheeledVehicle`, `Subsystem`, the
  queries of `Axle`, `TireVisual`, the tables of `vehicle_models`.
- New: `vehicle_models/{cars,feda,generic}.rs`, `wasm/model_cars.rs`, four tables, the fixtures above.
- Removed: nothing of another lane.

## Gates at 21775d0471fd09ee9ee88eed3957d06a887a98ac

1. `cargo fmt --check`: exit 0.
2. `cargo doc` with `-D warnings`: exit 0.
3. `cargo clippy --all-targets`: exit 0.
4. `cargo test --locked --no-fail-fast`: 1105 result lines, 6905 passed, 0 failed, 1 ignored (a doc test). The two tests
   that were known to fail on Linux, in `wheeled_sync` and `vehicle_cosim_wheeled`, pass here.
5. `cargo clippy --target wasm32-unknown-unknown`: exit 0.
6. `sh rust/package.sh --runtime`: exit 0. The commands of `check-wasm.sh` ran one by one with its suites four at a time,
   not through the script: 994 of 994 results are 0, `boundary_fuzz` and `web/test.mjs` included.
7. The checkpoint exchange and every command of "Prepare standalone package": exit 0.
8. `bash rust/check-portable.sh`: exit 0.

Gates 6 to 8 ran in an export of the commit. Not run: the full test suite inside the archive of `package-source.sh`,
which the job "portable" does. The archive holds the one data file that this lane adds.
