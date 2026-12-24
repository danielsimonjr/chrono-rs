# Report of the lane models-cars2

Branch `rust-models-cars2`. Folders: `src/chrono_models/vehicle/uaz`, `citybus`, `gator`, `bmw`, `jeep`, `gclass`.

## Open audit rows

| Folder | Open at start | Open now |
| --- | ---: | ---: |
| uaz | 139 | 98 |
| citybus | 120 | 45 |
| gator | 100 | 54 |
| bmw | 99 | 64 |
| jeep | 83 | 53 |
| gclass | 75 | 59 |
| Total | 616 | 373 |

Rows closed by this lane: every destructor of the six folders (n/a: destructor); the subsystem classes below.
The other closures in these folders came from merged lanes.

## Classes ported, with fixtures

Generator `src/tests/rust/models-cars2.sh`. Tables `rust/src/vehicle_models/bmw.tsv`, `gator.tsv`, `jeep.tsv`,
`gclass.tsv`, `citybus.tsv`. Tests `rust/tests/models_cars2.rs` and `rust/tests/models_cars2.mjs`.

| Class | Port reader | Fixture rows |
| --- | --- | --- |
| BMW_E90_AntiRollBarFront, BMW_E90_AntiRollBarRear | AntirollBarSpec, addAntirollBar | models-cars2 |
| BMW_E90_MacPhersonStrut | StrutSpec (without the tierod bodies, see below) | models-cars2, -forces |
| Gator_SingleWishbone | SingleSpec | models-cars2, -forces |
| Gator_RigidSuspension | RigidAxleSpec | models-cars2 |
| Gator_SimpleDriveline | SimpleDriveline / SimpleLine, addSimpleDriveline | models-cars2, -driveline |
| Cherokee_EngineShafts, Cherokee_AutomaticTransmissionShafts | ShaftPowertrainSpec | models-cars2 |
| Cherokee_SolidAxleFront (SolidAxle), Cherokee_SolidAxleRear (LeafspringAxle) | SolidSpec, LeafSpec | models-cars2, -forces |
| G500_FrontAxle (ToeBarRigidPanhardAxle), G500_RearAxle (RigidPanhardAxle) | GuidedSpec | models-cars2, -forces |
| CityBus_SolidAxleFront, CityBus_SolidAxleRear | table only (SolidSpec refuses: no trackbar) | models-cars2, -forces |

Samples: models-cars2.csv 14 classes (4 to 119 values each), models-cars2-forces.csv 224 spring and shock forces,
models-cars2-driveline.csv 17 driveline cases.
Largest errors: native: the values exactly (0) through the descriptions and the readers, the 224 forces 2.6e-16 relative, the driveline exactly; Wasm: 1268 values, largest relative error 2.6e-16 (forces and driveline within
the declared 1e-12).

Also added, without closing rows: `Cherokee_Vehicle` after Initialize in `jeep.tsv` (read by ShaftVehicleSpec),
and the `jeep::Cherokee` family in the shared wrapper (`rust/src/vehicle_models/wrapper.rs`) with the classes of
the compiled wrapper. The wrapper now chooses the powertrain and the tire model from the templates of the
selected classes, not from the options, because `jeep::Cherokee` builds one engine, one transmission and one
tire class for several types. A vehicle class with shaft brakes is reported as
`Unsupported("shaft brakes on the wheels of a vehicle")`, where it used to return `Invalid`.

## C++ defects

- `citybus/CityBus_SolidAxle.h:39` and `:124`: CityBus_SolidAxleFront and CityBus_SolidAxleRear do not override
  the pure getters `getTrackbarMass`, `getTrackbarRadius` and `getTrackbarInertia` of ChSolidAxle
  (`ChSolidAxle.h:188`, `:205`, `:224`). Input: `citybus::CityBus_SolidAxleFront f("front");` does not compile
  (abstract class). The generator reads them through a derived class that supplies the three getters.
- `jeep/Cherokee_Vehicle.cpp`, `Create`: `BrakeType::SIMPLE` falls through to the shaft brakes (its case body
  is commented out). Input: `Cherokee_Vehicle(false, BrakeType::SIMPLE)` builds Cherokee_BrakeShafts. The wrapper
  table reproduces it.
- `jeep/Cherokee.cpp`, `Initialize`: every tire type other than RIGID and RIGID_MESH builds Cherokee_TMeasyTire
  ("Unsupported Tire Model Type! Switching to TMeasy."). The wrapper table reproduces it.

## Defects for other lanes

- `rust/src/wheeled/sync.rs:102` (`WheeledVehicle::install` takes a `VehicleSpec`, with simple hub brakes only):
  no vehicle with ChBrakeShafts can be built by the wrapper. Inputs: `VehicleModel::new("Cherokee")` (shaft
  brakes for every brake type), `G500`, `UAZBUS` (SHAFTS by default), and `HMMWV_Full` with `Rwd`, `Shafts`,
  `RackPinion`. The right result is the vehicle with shaft brakes, as `ShaftVehicleSpec::install` builds them.
- `rust/src/axle/strut` (`StrutSpec` has no tierod bodies): `BMW_E90_MacPhersonStrut` (UseTierodBodies) is
  refused whole; the test reads it without the tierod body keys.
- `System::add_wheel` adds no rim collision cylinder: `Cherokee_Wheel::Construct` (and the HMMWV wheels) stays open.
- `rust/src/wheeled/json.rs:459` `driven_axles` takes strictly increasing indexes: the compiled UAZBUS_Vehicle
  (driven indexes [1, 1], `uaz/UAZBUS_Vehicle.cpp:127`) has no reader, so no UAZBUS run can match C++.

## What remains, and why

- Wrapper classes UAZBUS, UAZBUS_SAE, CityBus, Gator, BMW_E90, Cherokee, G500 and their vehicle classes:
  waits for wheeled-powertrain (all default to the simple-map engine and transmission). Also needed: shaft
  brakes in WheeledVehicle (Cherokee, G500, UAZBUS), six wheels in the wrapper (CityBus dual rear wheels), a
  simple driveline vehicle in the wrapper (Gator), StrutSpec tierod bodies (BMW_E90_Vehicle), the driven
  indexes [1, 1] (UAZBUS_Vehicle), and the SAE toe-bar axle damping (UAZBUS_SAEVehicle, step 1 of the lane:
  UAZBUS_SAEToeBarLeafspringAxle damps at 0.05 of the stiffness, SaeSpec at the 0.01 of the templates).
- Tire rows (GetVisualizationWidth, Add/RemoveVisualizationAssets of the TMeasy, TMsimple and Pac02 tires): the
  tire visualization assets are on the vehicle-rest branch, not in port-chain.
- An earlier commit (8d9961e5) added a simple-map powertrain to WheeledVehicle with a C++ replay of the HMMWV
  wrappers (gears exact for 3 s, HMMWV_Reduced 2e-9 m and 1e-6 m/s for the first 0.4 s). The lead then gave that
  feature to wheeled-powertrain, so commit a043fda9 withdrew it. Its generator `models-cars2-run.sh` and table
  can be recovered from 8d9961e5. The replay confirmed that `powertrain::ConfiguredPowertrain` follows the
  order of ChPowertrainAssembly::Synchronize: the transmission reads the engine torque of the previous
  Synchronize.

## Reused, removed, new

- Reused: models-doc.h, models-tsda.h, models-powertrain.h, the readers AntirollBarSpec, StrutSpec, SingleSpec,
  RigidAxleSpec, SimpleDriveline, ShaftPowertrainSpec, SolidSpec, LeafSpec, GuidedSpec, tsda::ForceLaw (port
  keys of the degressive damper and the stop curves), the shared wrapper of models-cars1.
- New: the generator, five family tables, the tests, the Cherokee wrapper data and the class selection by
  template.
- Removed: nothing beyond the withdrawn simple-map powertrain.

## Gates

Run on the last commit, after merging origin/port-chain (already up to date) and origin/rust-models-cars1:

- `cargo clippy --locked --all-targets` for the lane targets, `cargo clippy --locked --target wasm32-unknown-unknown`,
  `cargo doc` with `-D warnings`, `rustfmt`, `node rust/check-parity.mjs`: passed.
- `node rust/tests/models_cars2.mjs` and `node rust/tests/models_wrapper.mjs` on the release Wasm: passed.
- `node rust/web/test.mjs`: passed. `node rust/tests/boundary_fuzz.mjs`: passed, 0 defects.
- `bash rust/check-portable.sh`: passed.
- Prepare standalone package (every command of the step in rust.yml): passed. Its last `cmp` reads
  `target/wasm.bin`, which the earlier workflow step "Verify native and WebAssembly checkpoint exchange" writes;
  after running that step's commands with `dist/chrono_rs.wasm`, the `cmp` passed.
- Whole `cargo test --locked`: 6004 passed, 2 failed, both in files that this branch does not change (same
  files as origin/port-chain):
  - `rust/tests/driveline_locks.rs:169` locks_and_torques_match_cpp: variant 3, step 125, torque 0.6757436017360973
    against 0.6757449905130596 (1.4e-6 above the bound TORQUE = 1e-6 set by commit 4da17d0c "Tighten the driveline
    lock replay bounds to the measured error").
  - `rust/tests/vehicle_cosim_wheeled.rs:417` the_node_runs_as_the_compiled_node_through_its_messages: "case 1
    before braking: error 2.2300670203132844e-1 above 2.1e-1".
  Neither bound was changed here.

Last pushed commit on rust-models-cars2: e1e50f89 (Port the CityBus solid axle classes as tables).
