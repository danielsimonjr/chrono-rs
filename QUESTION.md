ANSWERED: models-man extends sync.rs and tandem.rs to N axles and lifts the three wrapper refusals; models-cars3 owns the brake kinds and the analytical driveline.

Lane models-man, branch rust-models-man.

`WheeledVehicle` (rust/src/wheeled/sync.rs) steps two axles only. `MultiAxleSpec` and `XwdVehicleSpec` install the MAN 7t and 10t but cannot be stepped, so the wrapper rows of MAN_7t.h and MAN_10t.h need that runtime.

1. May this lane extend rust/src/wheeled/sync.rs and tandem.rs to N axles, or does another lane do it?
2. May this lane lift the refusals in rust/src/vehicle_models/wrapper.rs (simple-map powertrain, initial wheel speeds, brake locking), which the MAN defaults need? The lanes models-feda, models-trucks3 and models-cars3 use the same file.

A message to "Mothership" could not be delivered: no agent of that name is reachable from this session.
