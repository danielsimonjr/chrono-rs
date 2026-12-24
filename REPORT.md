# Lane ros-rest: chrono_ros and chrono_synchrono

Branch `rust-ros-rest`. Open audit rows:

| Folder | Before | After |
| --- | ---: | ---: |
| src/chrono_ros (all subfolders) | 97 | 0 of 353 |
| src/chrono_synchrono (all subfolders) | 89 | 0 of 408 |

## Classes ported, fixtures and largest errors

| Class or member group | Fixture (generator) | Samples | Largest error native / Wasm |
| --- | --- | --- | --- |
| ChROSTFHandler transforms (body and frame pairs) | ros-tf.csv (ros-tf.sh) | 13 rows × 10 | at most 1e-12 / at most 1e-12 (the bound is asserted; the tests do not print the largest value) |
| ChROSMessageCodec private steps, ChROSQoSSpec | ros-message.csv, ros-cdr.csv (existing, reproduced byte for byte) | 86 fields | exact bytes |
| ChROSSubscription, ChROSBridge capacities, Initialize of every handler, RobotModel from URDF, IMU magnetometer | rust/tests/ros_manager.rs, ros_handlers.rs, ros_imu.rs + .mjs | behaviour cases | exact |
| AgentKey operators, GetFlatbuffersKey, SynPose(position, quaternion) | synchrono-agent-keys.csv (synchrono-agent-keys.sh, cases 2 to 4) | 22 rows × 9 | exact / exact |
| SynFlatBuffersManager (constructor, Reset, AddMessage before and after Finish, Finish with and without prefix, dead bytes, a second Finish) | synchrono-manager.hex (synchrono-messages.sh) | 8 states | byte for byte / byte for byte |
| SynMessage::GetMessageType | synchrono-message-types.txt (synchrono-messages.sh) | 25 buffers, 26 messages | exact / exact |
| SetZombieVisualizationFilesFromJSON (wheeled and tracked description, tracked agent) | synchrono-manager.hex rows 9 and 10 | 2 buffers | byte for byte / byte for byte |
| GPScoord::lat_rad, lon_rad | synchrono-gps.csv radians rows (synchrono-gps.sh) | 8 points | exact / exact |
| SynLog, SetLogNodeID | synchrono-log.csv (synchrono-log.sh) | 6 cases | byte for byte / byte for byte |
| SynSCMTerrainAgent RegisterZombie, SetTerrain; SynAgent callback; agents in JavaScript | rust/tests/synchrono_agents.rs + .mjs | behaviour cases | exact |
| ChMultiPathFollowerACCDriver | none: the C++ constructor crashes (below); every pedal branch with exact values | 9 steps | exact |

## C++ defects (documented behaviour is the default; `compiled_quirks` where a result exists)

- src/chrono_ros/handlers/robot/ChROSRobotModelHandler.cpp:46 and :55: the loops step with `elem.NextSiblingElement(...)` from the link, not from the visual or collision, so only the first visual and the first collision of a link are rewritten. Input: a link with two visuals of mesh `b.stl`; C++ leaves `b.stl`, the right result is a `file://` URI. `RobotModelHandler::from_urdf(…, compiled_quirks)`.
- Same file, ParseGeometry: a mesh without a filename builds `std::string(nullptr)` (undefined behaviour). Rust refuses the model.
- src/chrono_ros/handlers/sensor/ChROSIMUHandler: SetMagnetometerHandler checks its rate with `assert` only, so a release build accepts any rate. Rust refuses a rate below the IMU rate.
- src/chrono_synchrono/controller/driver/SynMultiPathDriver.cpp:98 builds `ChSteeringController(nullptr)` and :37 (Create) calls Reset, which resets the base tracker of a null path: every ChMultiPathFollowerACCDriver constructor crashes. Input: any path list. Rust does the documented reset of every lane tracker.
- SynMultiPathDriver.cpp:88-90 (ExportPathPovray) writes every path under the same name in the same folder, so only the last path is kept. Input: two paths; the right result is two include files. `export_path_povray(compiled_quirks = true)` gives the C++ single text.
- src/chrono_synchrono/flatbuffer/message/SynMessageUtils.cpp:38-41 (GetFlatbuffersKey) allocates a struct with `new` that nothing frees, although its comment says it is freed with the messages.
- SynMessageUtils.h:42-43: operator== and operator< compare unique ids, which collide for negative ids: (-1, -1) == (0, -1) is true. Ported as `same_unique_id` and `cmp_unique_id`; the derived Rust operators compare both ids.
- src/chrono_synchrono/utils/SynLog.cpp:13-15: SetLogNodeID allocates a new int on every call and leaks the previous one.
- SynWheeledVehicleMessage.cpp:143-162 and SynTrackedVehicleMessage.cpp (SetZombieVisualizationFilesFromJSON): every member is checked with `assert` only, so a release build reads a missing member of the JSON file (undefined behaviour in rapidjson). Input: a file without "Number of Wheels". Rust refuses it unchanged.
- src/chrono_synchrono/flatbuffer/SynFlatBuffersManager.h:34 declares `class SynAgentMessage`, which no header defines; GetMessages returns a list the manager never fills.
- SynMessage::GetMessageType reports Type_NONE for a message built locally until the factory decodes it.
- src/tests/rust/synchrono-messages.sh did not link Chrono_core and failed to link with this build; it now links it and reproduces the committed CSV and hex files byte for byte.

## Defects for other lanes

- rust/src/driver/acc.rs:10-16 (AdaptiveSpeedController): only the documented distance scaling `gap * (d - d_min) / (gap - d_min)`; no `compiled_quirks` for the C++ `(gap * d - d_min) / (gap - d_min)`. Input: target 10 m/s, time gap 1 s, minimum 1 m, distance 6 m: C++ scales to 6.5556 m, Rust to 5.5556 m. MultiPathAccDriver uses the documented one.
- rust/src/driver.rs:377 `pedals` is private to driver/, so MultiPathAccDriver repeats the ten-line throttle and brake branch of the C++ multi-path Advance.

- rust/tests/vehicle_cosim_wheeled.rs:417 (`the_node_runs_as_the_compiled_node_through_its_messages`) fails on origin/port-chain 886b7eb1 with no file of this lane involved (`git diff --name-only origin/port-chain` lists only ros, synchrono and net files): `case 1 before braking: error 2.2300670203132844e-1 above 2.1e-1`, the same value on every run. Input: `cargo test --locked --test vehicle_cosim_wheeled`; the Wasm replay fails the same way (`case 1: speed error 0.02858048624959891 above 0.013`). The bound or the vehicle code needs its lane; this lane raises no bound.
- rust/tests/driveline_locks.rs:169 (`locks_and_torques_match_cpp`) fails on origin/port-chain 886b7eb1, again with no file of this lane involved: `variant 3, step 125: 0.6757436017360973 0.6757449905130596`. Input: `cargo test --locked --test driveline_locks`.
- rust/tests/solver_newton.rs:190 is not rustfmt-clean on origin/port-chain 886b7eb1, so `cargo fmt --check` fails there; the tuple `(1, 1, 4., &[0., -0.3571428571428571, 0.571_428_571_428_571_3])` must be split one field per line.
- The speed controller of the driver module (rust/src/driver/acc.rs:84) gained a `time` argument for its data log; MultiPathAccDriver now passes the sum of its advanced steps (commit 383bf315).

## Reused, removed, new

- Reused: driver::AdaptiveSpeedController and synchrono::multipath::MultiPathSteering inside MultiPathAccDriver; chrono_io::utils::write_curve_povray for ExportPathPovray; the fb.rs Builder and encode_payload for the manager (encode_buffer still serves one list); crate::json for the vehicle JSON; DEG_TO_RAD of gps.rs for lat_rad and lon_rad (GpsTools now calls them); calculate_covariance in ImuHandler.
- New: synchrono::log, FlatBuffersManager, MessageMap, CallbackAgent, TerrainLevels and the terrain of ScmTerrainAgent, Builder::finish (keeps the builder), RosSubscription, the ROS Endpoint list and TF transform list, write_xml for the URDF model.
- Removed: nothing.

## Judgment calls on closed rows

Two rows are closed as not applicable with reasons outside the four listed kinds; the lead may reopen them:

- SynFlatBuffersManager.h:34 `class SynAgentMessage`: a forward declaration of a class that no header defines and nothing uses.
- SynMessage.h:72 `SetMessageType`: closed as the SynFlatBuffers::Type tag of the generated FlatBuffers code; the Rust type follows the payload (`Payload::message_type`), so a setter would only let the tag and the payload disagree.

Also: `ScmTerrainAgent::register_zombie` keeps any zombie key (the C++ cast keeps only SCM zombies); only SCM messages change the terrain. Commit eb8a2464 bundles several SynChrono headers in one commit, because the shared Wasm and JavaScript files carry all of them; it cannot be amended.

## Last gate (on 383bf315, after merging origin/port-chain 886b7eb1)

- release Wasm build: rc 0
- lane .mjs replays: all 20 rc 0 (synchrono messages ok 26 24; multipath 64 rows 2.22e-14; agent keys 20 rows; log 6 rows; gps 50 rows, curve 2.84e-14 m; zombies 104 bodies 2.2e-16; environment 22 rows; run 255 bodies 2.2e-16; mpi 32 deliveries 8.5e-14; approach 5 messages; controller 87 rows 0; wheeled_sync; ros manager 395 clock rows; ros handlers 24; ros_imu; ros_vehicle; ros message 268 blobs 39 MiB; ros-cdr 34 values; net workers)
- Wasm memory at the caps of the new SynChrono calls: 17.8 MiB (SCM agent at 32768 recorded and terrain nodes) and 19.3 MiB (manager with three 552256-byte buffers), below 96 MiB
- `node rust/web/test.mjs`: rc 0, "WebAssembly simulation checks passed"
- `node rust/tests/boundary_fuzz.mjs`: rc 0, "boundary fuzz: 0 defects"
- `cargo fmt --check`: rc 1, only rust/tests/solver_newton.rs of origin/port-chain (above); no lane file
- `cargo clippy --locked --all-targets -- -D warnings`: rc 0
- `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings`: rc 0
- `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps`: rc 0
- `node rust/check-parity.mjs`: rc 0
- `bash rust/check-portable.sh`: rc 0, "Offline native and Wasm builds passed, with no Cargo dependencies or Wasm imports."
- `cargo test --locked --no-fail-fast`: rc 101, 960 test binaries ok, 2 failed: driveline_locks and vehicle_cosim_wheeled (above, both of origin/port-chain)
- `sh rust/package.sh --runtime && sh rust/check-wasm.sh dist-runtime`: rc 1 at rust/tests/driveline_locks.mjs (the same defect); every suite after it was run by hand against dist-runtime: only vehicle_cosim_wheeled.mjs fails (the same defect)
- checkpoint save, Wasm resume and verify: rc 0
- "Prepare standalone package" commands of rust.yml: rc 0 through `cmp ../target/wasm.bin ../target/replay.bin` (the first try stopped on `EEXIST` for outputs of an earlier run in the checkout; they were moved to a folder under /tmp/lane and the steps rerun)

## Not done

Nothing open in the two folders.
