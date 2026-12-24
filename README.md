# chrono_rs

The [Rust library](rust/README.md) runs natively and as WebAssembly in browsers and Node.js. Its Cargo workspace builds offline with the installed Rust targets and has no third-party Rust packages, C++ library dependencies or CUDA requirement. The [coverage table](rust/README.md#coverage) and [migration inventory](rust/PARITY.md) list the supported Chrono features and current limits.

## Run the same simulation in Wasm and Rust

Start in the repository root or the `chrono-rs` directory from the [standalone source archive](#downloads). With rustup, a POSIX shell and Node.js 20 or newer, run

```sh
rustup target add wasm32-unknown-unknown
sh rust/package.sh dist
node dist/periodic.mjs > periodic.csv
cargo run --locked --example periodic -- periodic.csv
```

The example sends a compression pulse through a periodic channel. The native solver compares all 41 samples against the Wasm output. Serve the contents of `dist` over HTTP to open the browser viewer. For a native build alone, run `cargo build --locked --release`.

## Downloads

To build the source archive locally, use a full Git checkout. To download prebuilt files, open a successful [Rust and WebAssembly run](https://github.com/danielsimonjr/chrono_rs/actions/workflows/rust.yml) and choose an artifact.

| Artifact | Contents | Build from source |
| --- | --- | --- |
| `chrono-wasm-runtime` | [JavaScript API](rust/README.md#javascript-users), WebAssembly module and license | `sh rust/package.sh --runtime` |
| `chrono-wasm` | Runtime, browser viewer, examples and sample data | `sh rust/package.sh dist` |
| `chrono-rust-source` | Standalone Cargo workspace with tests and required assets | `sh rust/package-source.sh > chrono-rust-src.tar.gz` |

See the [build and verification guide](rust/README.md#build-and-verify) and [Rust integration example](rust/README.md#rust-users).

## Project Chrono

The full Git checkout retains the original C++ project for features still being ported. The standalone Rust archive omits the C++ tree.

<details>
<summary>Original C++ project and build instructions</summary>

[![pipeline status](https://gitlab.com/uwsbel/chrono/badges/main/pipeline.svg)](https://gitlab.com/uwsbel/chrono/commits/main)
[![BSD License](http://www.projectchrono.org/assets/logos/chrono-bsd.svg)](https://projectchrono.org/license-chrono.txt)


Distributed under a permissive BSD license, Chrono is an open-source multi-physics package used to model and simulate:
-	dynamics of large systems of connected rigid bodies governed by differential-algebraic equations (DAE)
-	dynamics of deformable bodies governed by partial differential equations (PDE)
-	granular dynamics using either a non-smooth contact formulation resulting in differential  variational inequality (DVI) problems or a smooth contact formulation resulting in DAEs
-	fluid-solid interaction problems whose dynamics is governed by coupled DAEs and PDEs
-	first-order dynamic systems governed by ordinary differential equations (ODE)
-	sensors (camera, LiDAR, GPS, IMU, SPAD) to support simulation in robotics and autonomous agents via a ROS2 interface

Chrono provides a mature and stable code base that continues to be augmented with new features and modules.  The core functionality of Chrono provides support for the modeling, simulation, and visualization of rigid and flexible multibody systems with additional capabilities offered through optional modules. These modules provide support for additional classes of problems (e.g., granular dynamics and fluid-solid interaction), modeling and simulation of specialized systems (such as ground vehicles and robots), co-simulation, run-time visualization, post-processing, interfaces to external linear solvers, or specialized parallel computing algorithms (multi-core, GPU, and distributed) for large-scale simulations.

Used in many different scientific and engineering problems by researchers from academia, industry, and federal government, Chrono has mature support for multibody dynamics, finite element analysis, granular dynamics, fluid-solid interaction, ground vehicle simulation, robotics, embodied AI, and terramechanics.  

Implemented almost entirely in C++, Chrono also provides Python and C# APIs. The build system is based on CMake. Chrono is platform-independent and is actively tested on Linux, Windows, and MacOS using a variety of compilers.

- [Project website](http://projectchrono.org/)
- [Build and install instructions](https://api.projectchrono.org/install_guides.html)


### Documentation

- C++ API reference
  - [Main development branch](http://api.projectchrono.org/)
  - [Release 10.0.0](http://api.projectchrono.org/10.0.0/)
  - [Release 9.0.0](http://api.projectchrono.org/9.0.0/)
- Python interface
  - [PyChrono](https://api.projectchrono.org/pychrono_introduction.html)
- **AMD GPUs (ROCm)** — [Chrono on AMD GPUs (ROCm)](https://github.com/danielsimonjr/chrono_rs/blob/main/docs/README_AMD_GPU.md) (CPU PyChrono vs HIP/FSI, CMake hints, `ROCR_VISIBLE_DEVICES`)
- Reference manuals
  - [Core module](https://api.projectchrono.org/manual_root.html)
  - [Chrono::Vehicle module](https://api.projectchrono.org/manual_vehicle.html)

### Agent Guidance

If you are using a coding agent to work with this repository, see `AGENTS.md`. It describes the recommended workflow for both Chrono developers and external users, including build setup, template projects, module manuals, demos, and contribution expectations. If you use Claude locally, the recommended setup is to create a local symlink instead of a copy:

```
ln -s AGENTS.md CLAUDE.md
```

### Support

- [Google Groups user forum](https://groups.google.com/g/projectchrono)

### Note on Chrono repository structure

The structure of the Chrono git repository was changed as follows:
- The main development branch is now called `main` (previously `develop`)
- The `master` branch, now obsolete, was deleted
- Releases are located in branches named `release/*.*` and have tags of the form `*.*.*`

</details>
