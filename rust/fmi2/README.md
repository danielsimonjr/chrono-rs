# HMMWV 4WD dynamometer FMU

This optional FMI 2.0 Co-Simulation component runs the same shaft assembly as
`chrono_rs::fmi2::VehicleDrive` and the Wasm `createFmiDrive` wrapper.
The native FMU is for Linux x86-64. The Wasm wrapper needs only the standard
Chrono Rust Wasm module.

## Build and verify

From the repository root, use one Rust toolchain for the native library and
its FMI adapter. The Python scripts use the standard library.

```sh
cargo build --locked --release
python3 rust/fmi2/package.py target/release/libchrono_rs.rlib target/chrono_drive.fmu
python3 rust/fmi2/replay.py target/chrono_drive.fmu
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

The adapter supports synchronous steps and Real batches up to 4096 entries.
It uses Rust allocation, performs no logging or rendering, and has no
rollback, serialization, derivative or asynchronous stepping capabilities.
The reference test covers 64 one-millisecond communication intervals against
Chrono C++ shafts and spindles, including uneven wheel loading and reversal.
It does not test an external FMU importer or the full Chrono vehicle FMU.
