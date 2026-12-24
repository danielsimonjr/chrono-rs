# Port the ROS handlers and bridge, and the SynChrono agents, manager and ACC driver

## What the lane adds

- chrono_ros: Initialize of every handler (the publishers and the subscription it opens, the access-filter check of the sensor handlers), ChROSSubscription over the group transport, SetChannelCapacity of the bridge (outbound and inbound byte limits of the node), the TF handler with registered body, frame, sensor and URDF transforms, the robot model from a URDF text, the magnetometer of the IMU handler, CalculateCovariance, and tests of the private steps of the message codec.
- chrono_synchrono: SynFlatBuffersManager (constructor, AddMessage, Finish with and without the size prefix, Reset, ToMessageBuffer, GetSize, ProcessBuffer), SynMessage::GetMessageType, SynMessageMap, the AgentKey operators and GetFlatbuffersKey, SynPose(position, quaternion), SetZombieVisualizationFilesFromJSON, GPScoord::lat_rad and lon_rad, SynLog, the SCM terrain agent with its terrain and zombies, SetProcessMessageCallback, and ChMultiPathFollowerACCDriver.
- The adaptive speed controller gives the compiled C++ distance scaling as an option.
- Every C++ ROS message of ros-handlers.hex crosses two nodes through the frames that the WebSocket and WebRTC data channel links carry, byte for byte. No DDS and no rosbridge.
- A refused Wasm call changes nothing. The SynChrono agent table of one instance holds at most 48 MiB. The multi-path paths hold at most 2^18 knots.
- Audit rows: src/chrono_ros 0 open of 353, src/chrono_synchrono 1 open of 408 (SetMessageType).

## Parts

| Part | Reference | Rows | Largest error (native / Wasm) |
| --- | --- | ---: | --- |
| ChROSTFHandler transforms | ros-tf.csv | 13 | below 1e-12 / below 1e-12 |
| Handler messages through the frame path | ros-handlers.hex | 24 | byte for byte / byte for byte |
| Codec private steps, QoS profiles | ros-message.csv, ros-cdr.csv | 86 fields | byte for byte |
| AgentKey, GetFlatbuffersKey, SynPose | synchrono-agent-keys.csv | 22 | exact / exact |
| SynFlatBuffersManager states, zombie JSON | synchrono-manager.hex | 10 | byte for byte / byte for byte |
| GetMessageType | synchrono-message-types.txt | 25 | exact / exact |
| lat_rad, lon_rad | synchrono-gps.csv | 8 | exact / exact |
| SynLog | synchrono-log.csv | 6 | byte for byte / byte for byte |
| ChAdaptiveSpeedController, compiled scaling | control-defects.csv scenario 7 | 6 | below 1e-11 / below 1e-11 |
| ChMultiPathFollowerACCDriver | analytic pedal branches | 9 steps | exact / exact |

## Where the port differs from the C++ code

- The ROS handlers return endpoints and message bytes. The caller names the topics and gives the readings; the node of rust/src/net publishes them.
- SetChannelCapacity can change at any time. The C++ rings are fixed after Initialize; the manager refuses a change after Initialize, as the C++ does.
- A SynChrono message reports the type of its payload. A C++ message built locally reports Type_NONE until it is decoded.
- The SCM terrain agent keeps the node levels of its terrain itself. It replaces the SCMTerrain handle of the C++ agent.
- The multi-path ACC driver takes the vehicle time as an argument. The C++ driver reads it from the vehicle.

## C++ defects

- ChAdaptiveSpeedController.cpp:89 scales the distance as `(gap * d - d_min) / (gap - d_min)`, and :115 tests the scaled distance. Input: gap 4 m, minimum 2 m, distance 1.9 m: the C++ does not brake. Default: the documented scaling. `compiled_quirks`: the C++ result.
- ChROSRobotModelHandler.cpp:46 and :55 step with `elem.NextSiblingElement` from the link. Only the first visual and the first collision of a link get a `file://` name. `compiled_quirks` gives the C++ result.
- ChROSRobotModelHandler ParseGeometry builds `std::string(nullptr)` for a mesh without a file name. The port refuses the model.
- SynMultiPathDriver.cpp:98 builds `ChSteeringController(nullptr)`, and Create and Reset reset the tracker of that null path. Every constructor crashes. The port resets every lane tracker.
- SynMultiPathDriver.cpp:88-90 writes every path to the same file name. Only the last path stays. `compiled_quirks` gives that one text.
- ChROSIMUHandler and SetZombieVisualizationFilesFromJSON check their input with `assert` only. A release build accepts a slow magnetometer and reads missing JSON members. The port refuses that input.
- SynMessageUtils.h:42-43 compares AgentKey by unique id. (-1, -1) equals (0, -1). The port gives both comparisons.
- SynLog.cpp:13 and SynMessageUtils.cpp:38-41 allocate memory that nothing frees.

## Not ported

- SynMessage::SetMessageType. The envelope has no type field; the type follows the payload. The DDS entities, the generated Fast-DDS types and the shared-memory transport have no meaning here: rust/src/net and the SynChrono communicators replace them.

junior chain run: no. Independent review with a fresh context instead.
