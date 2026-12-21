# FMI 2.0 components for a dynamometer and a rolling chassis

Both Linux x86-64 Co-Simulation FMUs use the same Rust mechanics as the
portable Wasm wrappers. Each FMU packages one model. The WebAssembly APIs
run the model directly without loading an FMU binary.

## Build and verify

From the repository root, use one Rust toolchain for the native library and
its FMI adapter. The Python scripts use the standard library.

```sh
cargo build --locked --release
python3 rust/fmi2/package.py target/release/libchrono_rs.rlib target/chrono_drive.fmu
python3 rust/fmi2/replay.py target/chrono_drive.fmu
python3 rust/fmi2/package.py --vehicle target/release/libchrono_rs.rlib target/chrono_vehicle_rig.fmu
python3 rust/fmi2/replay.py target/chrono_vehicle_rig.fmu
```

Only run the replay on an FMU you built and trust. It loads executable native
code from the archive and calls the exported C functions through ctypes.

## Exchange

Instantiate as Co-Simulation, optionally set the experiment start and stop
times, then enter initialization. Set the fixed integration parameter
`step_size` in seconds before exiting initialization. Its default is 0.001.
At each communication point set the Real inputs, call DoStep at the current
time with a positive duration, then read the Real outputs. Inputs persist
until replaced. Each communication interval supports up to 4096 internal
steps. A final fractional step is allowed. Terminate the instance before
freeing it, or reset it to start a fresh experiment.

## Fixed dynamometer (default)

Use `VehicleDrive::instantiate()` or `await createFmiDrive(source)`.

| Real variables | Direction | Unit |
| --- | --- | --- |
| `driveshaft_torque` | Input | N·m |
| `wheel_FL.moment.y` and FR, RL, RR equivalents | Input | N·m |
| `driveshaft_speed` | Output | rad/s |
| `wheel_FL.ang_vel.y` and FR, RL, RR equivalents | Output | rad/s |

The housing is fixed and the differentials stay open. Each wheel's moment
is a pure couple about world +Y. Positive wheel speed is about +Y, opposite
the suspension shaft convention. Zero initial speeds and zero loads apply.
The HMMWV bare rim and spindle contribute axial inertia to each half shaft.
The model omits suspension and chassis motion, brakes, tires and powertrain.

## Rolling chassis (`--vehicle`)

Use `VehicleDrive::instantiate_vehicle()` or `await createFmiVehicle(source)`.
Read the ordered Real names via Rust `fmi2::vehicle_variables()` or JavaScript
`rig.variables`. Use the lifecycle above and provide all wheel loads externally.
With zero forces the chassis falls under gravity (−9.81 m/s² along Z).

| Real references | Signals |
| --- | --- |
| 0 | Fixed `step_size` in s |
| 1–2 | Input `driveshaft_torque` in N·m and `steering` in [−1, 1] |
| 3–38 | Input `wheel_FL.point.x` through `wheel_RR.moment.z`, grouped by FL, FR, RL, RR. Each wheel receives application point (m), force (N) and free moment (N·m), all XYZ in world coordinates. |
| 39 | Output `driveshaft_speed` in rad/s |
| 40–53 | Chassis `ref_frame.pos`, `rot`, `pos_dt`, `rot_dt` outputs in m, unit quaternion, m/s, quaternion derivative per second |
| 54–105 | Each wheel’s `pos`, `rot`, `lin_vel`, `ang_vel` outputs in m, unit quaternion, m/s, rad/s (world axes) |

Append `.x`, `.y`, `.z` to vectors and `.e0` through `.e3` (WXYZ) to quaternions
and their derivatives. The rig samples absolute points at the beginning of
each communication interval. Each spindle holds the resulting world force
and local torque for the internal steps, as in Chrono’s tire accumulator.

The 1100 kg chassis carries four 20 kg spinning wheels with a 3 m wheelbase
and 1.75 m track. Two 10 kg knuckles turn independently under equal steering
torques about chassis Z, up to 40 N·m each. Opposite torques act on the chassis.
This reduced model uses HMMWV drivetrain ratios and rigid bearing mounts.
Suspension travel, steering linkage stops, internal tires, road contact, brakes,
engine and vehicle JSON configuration are outside its scope.

The rolling reference uses the original Chrono shaft, spindle and revolute
components. It compares 67 outputs at each of 64 communication points with
steering reversal, unequal loads and a mix of 1 ms and 2.5 ms intervals.

## Adapter limits

The adapter supports synchronous steps and Real batches up to 4096 entries.
It uses Rust allocation, performs no logging or rendering, and has no
rollback, serialization, derivative or asynchronous stepping capabilities.
The fixed dynamometer reference covers 64 one-millisecond communication
intervals with uneven wheel loading and reversal. The standard-library
replay exercises the packaged C API. Neither model imports arbitrary FMUs.
