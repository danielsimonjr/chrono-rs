ANSWERED: this lane adds them (LEAD.md, "models-cars3: YES, you own the brake kinds and the analytical driveline").

Lane models-cars3, branch rust-models-cars3.

LEAD.md gives the step of vehicles with 3 and 4 axles and the three wrapper refusals (simple-map powertrain, initial wheel speeds, brake locking) to models-man. This lane does not write them. Four vehicles of this lane need something else from `WheeledVehicle` (rust/src/wheeled/sync.rs), which now takes hub brakes and a shaft driveline only:

- BMW_E90, ARTcar, Cherokee: ChBrakeShafts on all wheels (BMW and Cherokee use it for both brake types).
- Gator: no brakes on the front axle, and ChSimpleDrivelineXWD as the default driveline.

1. May this lane add these to `synchronize`, `disconnect_driveline`, the differential locks, the state of the vehicle and `restart.rs`, or does models-man do it, since it edits the same functions?

A draft for two axles exists and compiles, but no test has run on it. It is not in the branch. It keeps `car.brakes` and `car.line`, and adds one private field with the kind of each brake and the analytical driveline.

Until the answer: this lane ports the descriptions, the installation, the queries, the logs, the tires and the wheels of its vehicles, and leaves the wrapper rows that need the step open.
