# Review of the lane ros-rest (branch rust-ros-rest)

Base `1f031866`; reviewed head `383bf315` (author), then the fixes below. Port-chain head `886b7eb1` and origin/main were already merged when the review started; no newer merge-queue line was named, so nothing more was merged.

## Open audit rows

| Folder | Before review | After review |
| --- | ---: | ---: |
| src/chrono_ros (all subfolders) | 0 of 353 | 0 of 353 |
| src/chrono_synchrono (all subfolders) | 0 of 408 | 0 of 408 |

`node rust/check-parity.mjs --rows`: no finding in any audit of the two folders (369 findings elsewhere in the tree, none of this lane). No row reopened (see "n/a rows").

## Defects fixed (one commit each, test first, pushed)

| # | file:line (before) | Input | Wrong result | Right result | Commit |
| --- | --- | --- | --- | --- | --- |
| 1 | rust/src/driver/acc.rs:124-142 (AdaptiveSpeedController::evaluate) | target 12 m/s, time gap 3 s, minimum 2 m, distance 1.9 m, speed 1 m/s, gains (1, 0, 0) | no way to get the C++ result: only the documented scaling (output -1, full braking) | `set_compiled_quirks(true)` gives the compiled 2.8/3 - 1 = -0.0667 (C++ scales `(gap*d - d_min)/(gap - d_min)` = 2.8 m and tests the scaled distance, ChAdaptiveSpeedController.cpp:89 and :115). Checked against the compiled column of scenario 7 of control-defects.csv (real C++), natively and in Wasm (`adaptive_speed_quirks`, `setCompiledQuirks`). Default unchanged (documented). | fcdd164b |
| 2 | rust/src/synchrono/multipath.rs:400-427 (MultiPathAccDriver::advance) | driver made at vehicle time 5 s, data log on, one step of 0.1 s | log time 0 (sum of own steps, also not restarted by Reset) | 5, the vehicle time that the C++ passes (`m_vehicle.GetChTime()`, SynMultiPathDriver.cpp:65). `advance(reference, time, step)` as `AccDriver::advance`; Wasm `syn_acc_advance(time, step)`; JS `advance(r, step, time)` and `speedLog`. | a6ad4238 |
| 3 | rust/src/wasm/synchrono.rs:423-427 (agent table) | 256 SCM agents through `syn_agent_open(1)`, each with a 32768-node terrain and 32768 recorded nodes, then Update | Wasm memory 533.6 MiB | refused once the table holds 48 MiB (estimated bytes per agent, call on a copy, state unchanged); 16 full SCM agents = 40.2 MiB; 12 state agents of 1 MiB = 20.9 MiB. Test at the limit and one node above. | 8c855aa7 |
| 4 | rust/src/wasm/synchrono.rs:826-848 (`syn_multipath_path`, older than the lane, extended by it to the ACC driver) | 1500 calls with 2000 knots each | Wasm memory 208.6 MiB, no limit | at most 2^18 knots in the waiting, controller and ACC paths together; 131 paths fit, the next is refused; 20.4 MiB. Test at the limit and two knots above. | d0c1b20c |
| 5 | rust/src/synchrono/manager.rs:36-43 | `cargo doc` of AGENT_START_KEY | the doc comment of AGENT_START_KEY sat on the new AgentList alias; the constant had none | comments on their own items | 6278729b |
| 6 | rust/tests/ros_manager.rs, ros_manager.mjs (missing test) | every message of ros-handlers.hex (C++ core codec bytes) | no test moved a ROS message of each type through the transport | new tests: each message crosses a node pair through the frames of rust/src/net (the bytes that a WebSocket or WebRTC data channel link carries), once and byte for byte, natively and in Wasm | see the last commits |

## Faults that no test caught

Twenty one-line faults were put, one at a time, into the new functions of the lane (process_message zombie check, same_unique_id, Builder::finish vtable clear, SynLog prefix, lat_rad, TF parent⁻¹·child order, CheckSensorHasFilter, covariance divisor, channel capacity check, subscription count, URDF quirks, Zombie JSON key, POV-Ray quirks, URDF link order, capacity after Initialize, magnetometer rate, manager add bound, message type of SCM, inbound capacity drop, ACC throttle branch). Every one made its integration test fail (script /tmp/lane/mut/run.py). Faults that no test caught before the review: the missing compiled scaling of the ACC speed controller (fixed 1), the log time (fixed 2), the two unbounded Wasm tables (fixed 3, 4), the transport of each message type (test 6).

## Tolerances

The lane's fixtures are compared exactly (bytes, keys, log prefixes) or at 1e-12 (TF), 1e-11 (ACC). Measured: multipath 2.22e-14 relative; ACC 1.4e-14. No bound was changed by the lane or by this review.

## Regenerated tables

Reference build: Chrono_core, Release, shared, this image (Eigen 3.4.0 from apt; FlatBuffers headers 8573108b cloned to /tmp/lane/fb because the submodule is not checked out). Identical byte for byte to the committed files: ros-tf.csv, synchrono-agent-keys.csv, synchrono-log.csv, synchrono-messages.hex, synchrono-messages.csv, synchrono-message-types.txt, synchrono-manager.hex, synchrono-gps.csv. The generators include the real C++ sources (`#include "...cpp"` or link Chrono_core); no formula is typed.

## C++ defects (checked in the C++ text)

- src/chrono_vehicle/utils/ChAdaptiveSpeedController.cpp:89: `(desired_gap * distance - target_min_distance) / (desired_gap - target_min_distance)` mixes m² and m; the comment says 0 at the minimum and the gap at the gap. :115 tests the scaled distance. Input: gap 4 m, minimum 2 m, distance 1.9 m: C++ does not brake. Default documented; `compiled_quirks` gives the C++ (fix 1).
- src/chrono_ros/handlers/robot/ChROSRobotModelHandler.cpp:46 and :55: `vis = elem.NextSiblingElement("visual")` steps from the link, so only the first visual and collision of a link are rewritten. Confirmed. Covered by `from_urdf(compiled_quirks)`.
- src/chrono_synchrono/controller/driver/SynMultiPathDriver.cpp:98 `ChSteeringController(nullptr)` and ChSteeringController.cpp:67 `m_tracker->Reset(m_sentinel)` on the tracker of the null path in Create/Reset. Confirmed in the text; not run (no vehicle build).
- src/chrono_synchrono/utils/SynLog.cpp:13: `GlobalNodeID = new int(node_id)` leaks the previous int. Confirmed.
- The other C++ defects of the author's report (ExportPathPovray one file name, GetFlatbuffersKey leak, unique-id collisions of AgentKey, asserts of SetZombieVisualizationFilesFromJSON and SetMagnetometerHandler, SynAgentMessage without definition) were read in the C++ text and agree.

## Claims of the author that were wrong

- "MultiPathAccDriver repeats the ten-line throttle and brake branch of driver.rs `pedals`": the branches differ. `pedals` tests `target_speed * out > 0` (ChPathFollowerACCDriver.cpp:105); the multi-path driver tests `out > 0` (SynMultiPathDriver.cpp:67). Not a duplicate; kept.
- "acc.rs: no compiled_quirks" was listed as a defect for another lane, but no open lane changes rust/src/driver/acc.rs; fixed here (1).
- "Wasm memory at the caps of the new SynChrono calls: 17.8 MiB": true for one agent, false for the table (533.6 MiB, fix 3).
- "MultiPathAccDriver now passes the sum of its advanced steps" as the vehicle time: not the time that the C++ passes (fix 2).
- The transport claim of the lane (ROS messages over WebSocket and WebRTC) had no test with the C++ bytes; the browser test moves vehicle-state floats and checksums only (test 6 adds the frame path, not the browser links).

## n/a rows

Sampled every n/a reason of the 64 audits of the two folders: Fast-DDS entities and generated types of the replaced DDS back-end (107 rows, replacement named: Communicator, NodeCommunicator, rust/src/net Node), the shared-memory transport of chrono_ros (17, replacement named), destructors, deleted copies, value copies and moves, export macros. All are properties of the platform or language. Two judgment calls stay closed, as the author flagged them: SynFlatBuffersManager.h:34 forward declaration of a class that no header defines; SynMessage.h:72 SetMessageType (the FlatBuffers Type tag of the generated back-end; `Payload::message_type` derives it). A C++ message built locally reports Type_NONE, the Rust one its derived type.

## Sample of 40 closed rows

40 rows drawn at random over ChROSMessageCodec, ChROSSchema, ChROSCdr, ChROSBridge, ChROSSubscription, handlers, SynMessage, SynAgent, SynSCMTerrainAgent, SynSPATMessage, SynMultiPathDriver, SynControllerFunctions, SynTrackedVehicleMessage. Each names an existing Rust item, an existing JavaScript function and a test; for the lane's new items the mutation pass above shows the test fails when the item changes. Failing rows: 0 of 40 (ros 0, synchrono 0). Not mutated: the rows of older code (CdrReader/Writer, schema, lanes), whose tests replay C++ byte tables.

## Defects for other lanes

None found in files that an open lane owns.

## Duplicate work

`git fetch origin`; the open lanes named in LEAD.md change none of rust/src/{ros,synchrono,net,driver} and only their own parts of rust/web/chrono.mjs. No second implementation found.

## Not ported

Nothing open in the two folders (both audits 0 open).

## What was not read or not run

- Not read line by line: the generated tables (sampled only), rust/src/ros/schema.rs and cdr.rs (older than the lane), the 64 audit files beyond the sample, rust/web/chrono.mjs outside the lane's functions.
- Not run: the browser test rust/tests/net-browser.cjs (needs the relay binary and Chromium), so the WebSocket and WebRTC link adapters of chrono-net.mjs were not exercised; ros-message.sh, ros-cdr.sh, ros-handlers.sh, ros-manager.sh generators (not new in the lane); the C++ crash of the multi-path driver (needs a vehicle build).
- Full-suite results: see "Last gate".

## Last gate

(filled in below after the run)
