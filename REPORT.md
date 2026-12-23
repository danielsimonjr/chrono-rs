# Lane cosim5 report

Branch `rust-cosim5` (from `port-chain`). Last pushed commit: `e8549c85` (Close the JavaScript rows of the DBP rig audit).

## Classes ported, with fixtures and largest errors

| C++ | Fixture (rows) | Native | Wasm |
|---|---|---|---|
| `ChVehicleCosimWheeledVehicleNode`: `SetDriver`, `OnInitializeDBPRig` (`WheeledVehicleDBPDriver`, DBP mechanism), through the messages of `ChVehicleCosimWheeledMBSNode` | `vehicle-cosim-wheeled.csv`, 7236 rows: 5 cases × 300 steps, 6840 M, 150 S, 90 D rows; the generator now compiles the real node (6-rank MPI run with rigid terrain and 4 bypass tires) | without braking: reference frame 5.7e-4 m, spindle speeds 0.094 rad/s, filtered drawbar pull within 5 kN of up to 70 kN; braked case: 2.7e-3 m, 2.2 rad/s | the same cases within 1.25 × max(native, Wasm) bounds; braked case 2.8 rad/s |
| `ChVehicleCosimWheeledVehicleNode::OnOutputData`, `WriteBodyInformation`, `ChVehicleCosimWheeledMBSNode::OutputData` (DBP.dat) | the same file: 10 B, 60 R, 70 F, 6 P rows | 136 output lines equal to the compiled text (exact) | time and frame lines exact; values within the record bounds |
| `ChVehicleCosimTerrainNodeGranularDEM` sampling (`ChGridSampler<float>`, `ChHCPSampler<float>`) | `vehicle-cosim-granular-dem.csv`, 697 rows | positions, height, depth exact (0); packing density 1.2e-16 relative | positions exact (0) |
| `ChGridSampler<double>` / `ChHCPSampler<double>` (unchanged, now generic) | `utils-samplers.csv` | 7683 points equal | 7683 points equal |
| `ChVehicleCosimTrackedVehicleNode` as a Web Worker rank | `vehicle-cosim-tracked.csv` (18 calls per rank) | within 1e-12 | 1.78e-15, two Workers over MessagePorts |
| Spec readers of the cosim terrain and tire nodes | no fixture: each number of 5 terrain specs and the rigid tire spec replaced by 9 extremes | 738 texts, 404 accepted (finite state), 78 beds built | 279 texts, 74 accepted, bed unchanged after each refusal |

## C++ defects

- `WheeledVehicleDBPDriver::Synchronize` sets the axle shafts to `SetPosDt(+ang_speed)` (src/chrono_vehicle/cosim/mbs/ChVehicleCosimWheeledVehicleNode.cpp:54-55). The suspension axles turn the spindles about -Y (ChDoubleWishbone.cpp:315), so the wheels spin backward. In the compiled trace the spindle w_y is about -2.4 rad/s for +4 commanded, and a free-carrier vehicle rolls backward at -0.41 m/s. `TrackedVehicleDBPDriver` has the same sign (ChVehicleCosimTrackedVehicleNode.cpp:51-52; the sprocket axis is (0,-1,0) in ChSprocket.cpp:91). The port uses the documented direction by default; `compiled_quirks` gives the compiled sign for both nodes.
- `ChVehicleCosimTrackedVehicleNode::WriteBodyInformation` has its body commented out and writes nothing (its audit row is n/a).

## Defects for other lanes

- Braking of the wheeled vehicle (owner: core-motors2 for rust/src/drive.rs; rust/src/brake/simple.rs has no owner). Input: case 1 of rust/tests/vehicle-cosim-wheeled.csv (ChDataDriver braking 0.7 from 0.2 s). Without braking, the spindle speeds of the port stay within 0.2 rad/s of the compiled ones. Once the brake acts they depart by 2.2 rad/s (native) and 2.8 rad/s (Wasm). Expected: within about 0.2 rad/s, as before braking. Suspected cause: ChLinkLockBrake is a bounded-impulse row (rust/src/drive.rs:767-789), where the C++ applies an explicit torque (`ChLinkLockBrake::UpdateForces`). Not confirmed.

## What remains

- Step 2 items not done: the OMP node on SystemNsc with a compiled table; the OMP mesh interface; the output files of the terrain, tire and tracked nodes. The Poisson sampler cannot match the C++ (the C++ random sequence is not reproduced), so the DEM Poisson bed stays in double, rounded to float. The review of tracked_vehicle.rs was partial: DBP sign quirk, `Send` drivers, `TrackedReplay::nodes`.
- Step 3, a stepped tracked vehicle on ChTrackedVehicle, was not started.
- Step 4 was not started: DEM obstacles and separate mesh coefficients, GranularSPH, the FEA tire nodes, the remaining audit rows, and the 16,000-particle OMP bed (it waits for the 4096-body limit of multicore-step3).

## Reused, removed, new

- Reused: `DbpMechanism` (one implementation of the DBP bodies, joints, motor and load) for the rig node and the wheeled node; the `VehicleDriver` trait, moved from tracked_vehicle.rs to nodes.rs and shared by both vehicle nodes; `Recorder` and `traffic_error` in `OpenLoopReplay`; `CsvWriter` and `cxx_text` for the output files; `dbp_output_line` shared with `DbpRig::output_line`; the samplers made generic over `f32`/`f64`, so the float samplers add no second algorithm; `TrackedReplay::nodes` shared by `run` and the Worker open; `cosimRank` and `cosimInput` in chrono.mjs shared by `createCosimReplay` and `createCosimTrackedRank`.
- Removed: the local driver trait of tracked_vehicle.rs; the motor, function and load fields of rig.rs (now in `DbpMechanism`); the duplicate input helper in chrono.mjs; the copy of the node in vehicle-cosim-wheeled.sh.
- New: `DataDriverInputs`, `OpenLoopReplay`, the drawbar-pull driver of the wheeled node, `output_records`, `results_frame`, `frame_file`, `frame_filename`, `sampling::grid_single`, `sampling::hcp_single`.
  - Wasm exports: `cosim_wheeled_driver`, `cosim_wheeled_quirks`, `cosim_wheeled_replay_open`, `_advance`, `_state`, `_error`, `_dbp`, `_output`, `cosim_tracked_open`, `cosim_traffic_error_so_far`.
  - JS: `setDriver`, `setCompiledQuirks`, `replay().output`, `createCosimTrackedRank`, `errorsSoFar`.
  - Tests: vehicle_cosim_spec_fields.rs and .mjs.

## Gates

All run before the last push, all passed:
- `cargo clippy --locked --all-targets -- -D warnings` and `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings`;
- `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps`;
- the vehicle_cosim lib tests (31) and the integration tests vehicle_cosim, _wheeled, _tracked, _rig, _dbp, _granular_dem, _granular_compare, _spec_fields, utils_samplers, peri_fill and peri_fill_layers;
- the Wasm release build and the mjs of each of them;
- rustfmt and `node rust/check-parity.mjs` (`--rows` has no cosim findings);
- `node rust/web/test.mjs`, `node rust/tests/boundary_fuzz.mjs` (0 defects) and `bash rust/check-portable.sh`.

The new exports return a boolean, a float or a text length and are not counts, so none was added to the COUNT set of boundary_fuzz.mjs.

## Open audit rows

Rows with "missing" in rust/audits/ChVehicleCosim*.tsv and cosim.FMU_PathFollowerDriver.h.tsv:
- before: 202;
- after: 179 (175 of them not n/a).

The wheeled vehicle node and the DBP rig have no open rows left; the tracked vehicle node went from 12 to 8.
