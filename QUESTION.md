ANSWERED: `TrackedDrive::install_parts` takes the parts and the powertrain as the two JSON texts; it was not in main at the last gate, so the row stays open with its name.

Facts
- `ChVehicleCosimTrackedVehicleNode(vehicle_json, engine_json, transmission_json)` builds the vehicle from files. `TrackedDrive::install` takes a `TrackedModel`, which knows only the vehicles of chrono_models by name.
- `rust/src/vehicle_models/tracked_model.rs` and `tracked_sync.rs` are lent to parsers-yaml, which adds `InstalledTracked::install` and `TrackedDrive::install_parts`. origin/rust-parsers-yaml at 56bcd5136 has neither.
- The contacts of the shoes with the wheels need `Body::set_collision_model`, which is on origin/rust-core-system-rest at 5f838baaf.

Present decision
- The stepped vehicle of the co-simulation takes an installed `TrackedDrive` with its systems, so that both ways to install one can feed it. It is replayed with `TrackedModel::new("M113")`, after a test that its parts are those of the files.
- The two lent files stay unchanged in this lane.

What an answer changes
- With `install_parts(parts, powertrain, ...)` in the branch, the constructor from files is one call, and the row of the constructor closes. Without it that row stays open and names this item.
