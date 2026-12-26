ANSWERED: May the lane parsers-yaml split TrackedDrive::install_along and TrackedModel::initialize_in (rust/src/vehicle_models/tracked_sync.rs, tracked_model.rs) so that a tracked vehicle can be built from JSON files?

Facts
- ChParserVehicleYAML::CreateVehicle builds `vehicle::TrackedVehicle(&sys, vehicle_json)` for a tracked vehicle, for example data/yaml/vehicle/model_marder.yaml (single pin shoes, kinematic joints, shaft brakes, simple driveline).
- The port reads these files (TrackedVehicleDescription::load) but installs and steps only the two wrapper classes: both functions take a TrackedModel, whose parts come from the embedded table by class name.

Proposed change, no change of a result
- `TrackedModel::initialize_in` calls a new function `InstalledTracked::install(parts: TrackedVehicleParts, options, ...)` after it chose the parts, and `TrackedDrive::install_along` calls a new `TrackedDrive::install_parts(...)` with the texts of the engine and the transmission. Every existing signature stays. The tests models_tracked*, tracked_sync and vehicle_cosim_tracked must pass with the same reference values.

Default until an answer
- The lane first ports the wheel rig, the wheeled vehicle and the fluid parsers. Then it makes the change above in one commit of its own that holds only these two files, so that a merge conflict with models-wrappers is easy to solve.

What an answer changes
- "No": the tracked branch of CreateVehicle stays open and the report lists it.
