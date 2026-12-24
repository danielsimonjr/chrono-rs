# Port the UAZ, CityBus, Gator, BMW, Jeep and G500 subsystem classes as tables

## What the lane adds

- Five family tables in `rust/src/vehicle_models/`: `bmw.tsv`, `gator.tsv`, `jeep.tsv`, `gclass.tsv` and `citybus.tsv`. The generator `src/tests/rust/models-cars2.sh` compiles the real C++ classes and writes the tables from their getters.
- The port readers take the descriptions: `AntirollBarSpec`, `StrutSpec` (without tierod bodies), `SingleSpec`, `RigidAxleSpec`, `SimpleDriveline`, `ShaftPowertrainSpec`, `SolidSpec`, `LeafSpec`, `GuidedSpec` and `ShaftVehicleSpec`.
- `Gator_SimpleDriveline` runs as the one-axle `SimpleDrivelineXWD` law (`SimpleLine`, `addSimpleDriveline`).
- The `jeep::Cherokee` family in the shared wrapper `vehicle_models::wrapper::VehicleModel`. The wrapper picks the powertrain and the tire model from the templates of the selected classes, because `jeep::Cherokee` builds one engine, one transmission and one tire class for several types.
- A vehicle class with shaft brakes gives `ModelError::Unsupported("shaft brakes on the wheels of a vehicle")`. The system stays unchanged.
- Audit rows: 98 destructors are `n/a`. The subsystem rows of the classes above are closed. Open rows in the six folders: 369.

## Parts

| Part | Fixture | Rows | Largest error (native, Wasm) |
| --- | --- | ---: | --- |
| Getter values of 14 classes | `models-cars2.csv` | 14 | 0, 0 |
| Spring and shock forces, 0.2 m past both stops | `models-cars2-forces.csv` | 287 | 2.6e-16, 2.6e-16 relative |
| `Gator_SimpleDriveline::Synchronize`, bias ramp, sign changes, Disconnect | `models-cars2-driveline.csv` | 17 | 0, 0 |
| `Cherokee_Vehicle` after Initialize: locations, limits, axles | `models-cars2-vehicle.csv` | 1 | 0, 0 |

The Wasm test reads the same files: 1414 values, largest relative error 2.6e-16. The declared tolerances are 1e-15 for values and 1e-12 for forces and the driveline.

## Where the port differs from the C++ code

- `BMW_E90_MacPhersonStrut` uses tierod bodies. `StrutSpec` has no tierod bodies. The test reads the strut without the tierod body keys and checks that the reader refuses the full description.
- `CityBus_SolidAxleFront` and `CityBus_SolidAxleRear` have no trackbar. `SolidSpec` needs a trackbar, so it refuses these descriptions. The tables hold the values.
- `Gator_SimpleDriveline` is the `SimpleDrivelineXWD` law with one driven axle. The table holds the template name `GatorCustomDriveline` as the port key `Template Name`.
- The degressive dampers and the G500 stop curves use port keys of `rust/src/tsda.rs`, because no C++ JSON template reads them.
- The wrapper cannot initialize the vehicles of these families. They need the simple-map powertrain and shaft brakes in `wheeled::WheeledVehicle`.

## C++ defects

- `citybus/CityBus_SolidAxle.h:39` and `:124`: the classes do not override the pure trackbar getters of `ChSolidAxle` (`ChSolidAxle.h:188`, `:205`, `:224`). `CityBus_SolidAxleFront f("front");` does not compile.
- Wrong `static_pointer_cast` of a suspension to a sibling class. These calls have undefined behaviour:
  - `citybus/CityBus_Vehicle.cpp:138-172`: both axles go to `ChSolidAxle`. The axles are `ChToeBarLeafspringAxle` and `ChLeafspringAxle`.
  - `uaz/UAZBUS_Vehicle.cpp:138-173`: axle 1 (`ChLeafspringAxle`) goes to `ChToeBarLeafspringAxle`.
  - `uaz/UAZBUS_SAEVehicle.cpp:112-147`: axle 1 (`ChSAELeafspringAxle`) goes to `ChSAEToeBarLeafspringAxle`.
  - `bmw/BMW_E90_Vehicle.cpp:159-190`: axle 0 (`ChMacPhersonStrut`) goes to `ChDoubleWishbone`.
  - `gclass/G500_Vehicle.cpp:138-173`: axle 1 (`ChRigidPanhardAxle`) goes to `ChToeBarRigidPanhardAxle`.
  - `gator/Gator_Vehicle.cpp:141-161`: axle 1 (`ChRigidSuspension`, no shock) goes to `ChSingleWishbone`.
  The failing input is, for example, `GetSpringForce(1, LEFT)` after Initialize. The correct result is the spring force of the suspension of that axle. These rows stay open, because the port has no running vehicle for these models.
- `uaz/UAZBUS_SAEToeBarLeafspringAxle.cpp:219`: the rear lateral spring is damped with the front stiffness. `SaeSpec::rear_lateral_damping_factor` already gives this value.

## Not ported

- The wrapper classes UAZBUS, UAZBUS_SAE, CityBus, Gator, BMW_E90, Cherokee and G500, with their vehicle classes. They need the simple-map powertrain, shaft brakes, six wheels and a simple driveline vehicle.
- The live queries of the vehicle classes (`GetSpringForce` and the others), `LogHardpointLocations` and `DebugLog`.
- The tierod bodies of `StrutSpec`.
- The tire visualization rows of the TMeasy, TMsimple and Pac02 tires.
- The rim collision cylinder of `Cherokee_Wheel`.

junior chain run: no. Independent review with a fresh context instead.
