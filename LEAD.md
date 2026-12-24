# Orders of the lead

Read this file before every push. An order for one lane names the lane.

## All lanes

- A branch that is a pull request is closed for new work. When your report is pushed, stop. Rows that stay open go to a later lane.
- A review session can work on your branch at the same time. Fetch and merge before every push. Never force push.
- No bound of a test is raised without the C++ evidence in the commit message.
- Do not wait for an answer of another session. A message to another session needs the approval of a person and can stay unanswered. Read the branch of the other lane (`git fetch origin rust-LANE`) and decide.
- Push your commits as you make them. Do not hold commits until the last gate passes: an unpushed commit is lost when the session ends, and the lead cannot see it. The last gate decides the report, not the push.
- Two tests fail on Linux at the head of port-chain and are NOT yours to fix or to wait for: `wheeled_sync` (replay_matches_the_compiled_vehicle; lane motors-fix) and `vehicle_cosim_wheeled` (case 1 before braking: 2.23e-1 above 2.1e-1; review-models-cars1). Name them in your report as known, and finish.

## Single lanes

### models-cars1, models-cars2, models-trucks: one wrapper for the vehicle model classes

The wrapper classes of chrono_models (HMMWV, Sedan, UAZBUS, CityBus, MAN, Duro and the others) have the same rows: SetTireType, SetBrakeType, SetChassisFixed, SetInitPosition, Initialize, Synchronize, Advance, GetVehicle, GetChassis and so on.

- models-cars1 OWNS the shared wrapper: one generic type in `rust/src/vehicle_models/wrapper.rs` (and one Wasm export and one JavaScript factory) that takes the name of the model. Push its first version, with one vehicle and its test, as your FIRST commit, before any other work, so that the other two lanes can build on it.
- models-cars2 and models-trucks do NOT write a wrapper. Until `git fetch origin rust-models-cars1` shows `rust/src/vehicle_models/wrapper.rs`, work on the rows that need no wrapper (subsystem classes, tables, visualization data). Then merge origin/rust-models-cars1 and add your vehicles as data of that wrapper. If the wrapper lacks something, add it there in a small commit that names the need, and say so in your report.
- Each lane adds only its own vehicles to the tables. Two lanes never write the same row of a `.tsv` in rust/src/vehicle_models.

### collision-rest (the port lane, not its review)

Your review is finished and the pull request of rust-collision-rest is being built. Stop: push nothing more to rust-collision-rest. End your turn with a one-line list of what is uncommitted. The rows that stay open go to a later lane.

### review-collision-rest, review-vehicle-rest

Your notes are pushed and the lead builds the pull request from them. Push to the lane branch only a fix for a defect that you can name with a failing input; push nothing else. Then stop.

### models-cars1, models-cars2, models-trucks, models-tracked: what the lane wheeled-powertrain owns

The lane wheeled-powertrain (branch rust-wheeled-powertrain) ports the simple-map engine and transmission of `WheeledVehicle`, SetInitWheelAngVel, the brake locking and the vehicle manifests with a Powertrain or tire key, and removes the duplicate driveline locks. Do not write these. A wrapper run that needs them stays open in your report with "waits for wheeled-powertrain".

### motors-fix

- Push what you have now (the commits after 291b769f and your report). Unpushed work is lost if the session ends.
- The package examples that fail with "3 !== 2" and the mesh depth assertion (mesh-contact, mesh-pair, rolling-mesh, materials, incline, capsule, cylinder, contact-load and the others) are NOT defects of your lane or of another lane to find: main fixed them in commit 331ecc333e "Choose the contact law and solver of the packaged examples by name" (pull request 328). Your branch started before it. Run `git fetch origin main && git merge origin/main`, then run the package step again. Do not look for their cause.
- A command that needs an approval (for example a shell script that runs rm) stops your session until a person answers. Do not delete with rm in a loop: write outputs to a new folder under /tmp/lane each time.
