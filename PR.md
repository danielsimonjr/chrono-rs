# Port suspension queries, driveline calls and subsystem reports of chrono_vehicle

## What the lane adds

- `Axle` answers the queries of every ChSuspension template: GetTemplateName, IsSteerable, IsIndependent, GetTrack, GetSpring, GetShock, the spring and shock getters, ReportSuspensionForce, GetMass, GetCOMFrame, GetInertia and GetTransform.
- `SuspensionSpec::getter` answers the data getters of the 23 JSON suspension classes by their C++ names.
- LogConstraintViolations, LogHardpointLocations, GetAntirollBody, AddVisualizationAssets and RemoveVisualizationAssets of the suspensions.
- `GenericSpec` reads every definition of GenericWheeledSuspension and installs it on a chassis or a balancer.
- `steering::Subsystem` gives the component lists, mass properties, violations and shapes of the rack, Pitman arm, rotary arm, anti-roll bar, balancer and brakes.
- `ShaftDriveline` runs ChShaftsDriveline2WD to 8WD: Synchronize, GetOutputDriveshaftSpeed, LockAxleDifferential, LockCentralDifferential, Disconnect and GetSpindleTorque. `SimpleLine` runs ChSimpleDriveline and ChSimpleDrivelineXWD.
- DegressiveDamperForce takes a coefficient for each stroke. The SAE leaf springs take damping factors. The 6WD and 8WD mrole drivelines and UAZBUS_SAEToeBarLeafspringAxle are in the model tables.
- Each part has a WebAssembly export and a function in `rust/web/chrono.mjs`.

## Parts

| Fixture | Rows | Largest error |
| --- | ---: | --- |
| suspension-queries | 1046 | 3.2e-8 m, 3.8e-6 kg·m², 3.3e-2 N, 1.8e-6 m/s after 160 steps; mass 2.8e-14 kg |
| suspension-logs | 788 | 8.0e-16 m; rotation 2.8e-7 (one MultiLink joint); shapes 1.2e-15 m |
| suspension-getters | 615 | exact; functors 4.2e-16 relative |
| generic-suspension | 306 | 1.1e-14 at assembly; 4.8e-8 m, 3.3e-2 N, 6.9e-6 m/s, 2.7e-4 N·m under load |
| subsystem-reports | 125 | 8.5e-14; 3.2e-8 m (rack actuator); swing 9.1e-11 m |
| driveline-sync | 84 | speed 8.1e-11, torque 5.7e-9 relative |
| driveline-simple | 294 | speed 5.9e-14, torque 5.2e-13 relative |
| degressive-damper | 66 | 1.9e-16 relative |
| models-drivelines | 31 | exact (Wasm 1.0e-10) |
| models-leafsprings | 1235 forces, 96 torques | forces 2.2e-16, torques 1.2e-15 relative |

The bounds of the load phases are about five times the measured errors. The tables come from the compiled C++ classes. The hardpoint rows of ChThreeLinkIRS come from a formula, because the C++ method reads past its name table. A second build reproduces every table of the lane.

## Where the port differs from the C++ code

- `Axle::mass` and `Axle::inertia_properties` sum all bodies of the template. `compiled_mass` and `compiled_inertia_properties` give the compiled values.
- `ShaftDriveline::spindle_torques` gives the documented torques. `compiled_spindle_torques` gives the 8WD formula, and the last torques after Disconnect.
- LogConstraintViolations gives norms of the position and rotation rows, not components in marker axes.
- The logs do not read past the end of a vector. RemoveVisualizationAssets removes all shapes. `compiled_quirks` gives the pin and stabilizer shapes of the compiled C++.
- The guide of the rack and the guide of the MacPherson strut turn with the second body of their joint.

## C++ defects

- `ChDeDionAxle.cpp:288` counts the Watt links twice: 243.41 kg for 198.41 kg.
- `ChMultiLink.cpp:353` counts the upper arm for the lateral link: 57.992 kg for 52.324 kg.
- `ChSolidAxle.cpp:432` omits the track bar from the mass.
- `ChPushPipeAxle.cpp:234` and `ChRigidPanhardAxle.cpp:271` omit the Panhard rod and the anti-roll arms.
- `ChLeafspringAxle.cpp:216`, `ChDeDionAxle.cpp:302`, `ChPushPipeAxle.cpp:246` and `ChRigidPanhardAxle.cpp:283` give the tube the inertia of the axle shaft.
- `ChSolidAxle.cpp:593-599` prints six values of a one-row vector.
- ChThreeLinkIRS::LogHardpointLocations uses the names of another template.
- ChShaftsDriveline8WD::GetSpindleTorque uses differential reactions in place of clutch reactions.
- After Disconnect, the shaft drivelines keep reporting the last torques.
- `UAZBUS_SAEToeBarLeafspringAxle.cpp:219` damps the rear lateral spring with the front stiffness.

## Not ported

- `ShaftBrake::locked` (ChBrakeShafts::m_locked).
- The central differential box inertia of the 4WD and 6WD readers.
- Non-empty bushing data in the suspension readers. 186 getter rows stay open until a data file with nonzero values is in the getter table.
- The model tables of the MAN suspensions and `mrole_DoubleWishbone`.
- Audit rows for the protected getters of the steering classes.
- The setpoint rate of ChPitmanArm after ChFunctionSetpoint::SetSetpoint.

junior chain run: no. Independent review with a fresh context instead.
