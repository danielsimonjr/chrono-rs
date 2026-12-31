# CI lanes

Each workflow in `.github/workflows` belongs to one lane. The path filter of the workflow selects the pull requests that start it.

| Lane | Runner | Content |
|---|---|---|
| Docs | `ubuntu-latest`, always GitHub-hosted | Links in added Markdown lines, declaration audits. No compiler. |
| CPU | `ubuntu-latest`, `windows-latest`, `macos-latest` | C++ core and modules, Rust, WebAssembly. No CUDA. Rendering tests use software drivers. |
| GPU | `[self-hosted, linux, cuda]` | CUDA, OptiX, Vulkan, WebGPU and WebGL on an NVIDIA GPU. |

A pull request that changes only prose starts only the docs lane. A pull request that changes code starts the docs lane too, because the audit reads the C++ headers, the Rust sources and the tests.

## Prose that is not in the docs lane only

- `rust/README.md` and `rust/gpu/README.md` start `rust.yml`. The crates compile them as doctests, and a browser test runs the code of the first one.
- `.txt` files are not prose. The tests read many of them, for example `rust/tests/*.txt` and `data/robot/robosimian/actuation/*.txt`.
- `rust/PARITY.md` and `rust/audits/` are tracking tables. Only `rust/check-parity.mjs` reads them, and the docs lane runs that script.

## Runner placement

Light jobs run on GitHub-hosted runners (#1115). On Linux, these runners use `ubuntu-latest`, which is currently Ubuntu 26.04. The moved jobs set up the pinned Rust toolchain and the other tools that they need.

| Workflow | GitHub-hosted jobs | Runner |
|---|---|---|
| `docs.yml` | `docs` | `ubuntu-latest` |
| `rust.yml` | `lint`, `portable`, `bindings`, `wasm`, `package`, `browser` | `ubuntu-latest` |
| `rust.yml` | `gpu` on Windows and macOS | `windows-latest`, `macos-latest` |
| `dem-contact.yml` | `dem-host` | `ubuntu-latest` |
| `gps-routes.yml` | `routes` | `ubuntu-latest` |
| `multicore-math.yml` | `backends` | `ubuntu-latest` |
| `native-portability.yml` | `compare`, `wasm-build`, `wasm-truck` | `ubuntu-latest`; Windows matrix entries use `windows-latest` |
| `steering.yml` | `wasm`, `high-sweep-control` (manual only) | `ubuntu-latest` |
| `native-portability.yml`, `steering.yml` | `native` on Windows | `windows-latest` |

Native, Vulkan, CUDA, net and runtime jobs stay on the NVIDIA A10 self-hosted runners. So do the other workflows that build the C++ Chrono core or its larger modules.

| Workflow | A10 jobs |
|---|---|
| `rust.yml` | `native`, `gpu` (Linux, Vulkan), `net`, `runtime` |
| `cuda.yml` | `cuda` |
| `gpu-vulkan.yml` | `vulkan` |
| `gpu-webgpu.yml` | `webgpu` |
| `vulkan-lifecycle.yml` | `lavapipe` |
| `native-cache.yml` | `measure` |
| `native-portability.yml` | `native` on Linux |
| `steering.yml` | `native` on Linux, `relocation` |
| Other CPU workflows | `apgd.yml`, `brake-release.yml`, `contact-segments.yml`, `contact-state.yml`, `cosim.yml`, `drawbar.yml`, `fea-beams.yml`, `fea-tires.yml`, `feda-settings.yml`, `field-moving-frame.yml`, `field-pressure.yml`, `field-thermal-shared.yml`, `link-limits.yml`, `load-assembly.yml`, `mbs-instances.yml`, `mbs-yaml-trajectory.yml`, `modal-damping.yml`, `output-schema.yml`, `pac02.yml`, `psor-mass.yml`, `scm-rays.yml`, `sensor-dynamics.yml`, `sparse-lu.yml`, `system-mesh.yml`, `tire-exchange.yml`, `wheel-rack.yml`, `yaml-sessions.yml` |

The A10 CPU jobs use the runner label in the repository variable `CI_RUNNER` (`evo-x2`), or `ubuntu-latest` when that variable is not set. Pull requests from forks use `ubuntu-latest` for these jobs. The three GPU workflows use `[self-hosted, linux, cuda]`.

Native and golden jobs are moving to an Ubuntu 24.04 container on the A10 runners. The pull request for that change is still in progress, so the current workflows do not use that container yet.

## Workflows

Limits are in minutes for each job. The YAML file holds the full path list.

| Workflow | Lane | Starts for changes of | Time limit | Main branch |
|---|---|---|---|---|
| `docs.yml` | Docs | All `.md` files, `docs/`, `doxygen/`, `LICENSE`, and the inputs of the audit: `rust/`, `src/chrono*/`, `src/tests/` | 10 | main |
| `rust.yml` | CPU | `rust/`, `Cargo.*`, `rust-toolchain.toml` and the `data/` files that the tests read, without prose and audits | lint 45, portable 300, native 290, bindings 45, runtime 60, wasm 120, package 60, gpu 45, net 45, browser 45 | main |
| `apgd.yml` | CPU | APGD solver, its unit test and fixtures | 120 | weekly |
| `brake-release.yml` | CPU | `ChLinkLock`, `ChLinkLockBrake`, generator and fixture | 140 | weekly |
| `contact-segments.yml` | CPU | `ChContactSurfaceSegmentSet`, unit test, generator and fixture | 140 | weekly |
| `contact-state.yml` | CPU | Bodies, particle clouds, contacts, `ChSystem*`, FEA contact surfaces, unit tests | 120 | weekly |
| `cosim.yml` | CPU | Co-simulation nodes, `ChVehicle`, Bullet system, Rust co-simulation, `vehicle-cosim-*` | 150 | weekly |
| `dem-contact.yml` | CPU | `chrono_dem/gpu`, `ChGpuRuntime.h`, `dem.wgsl`, `dem-*` (host build, no CUDA) | 15 | weekly |
| `drawbar.yml` | CPU | `ChVehicleCosimDBPRig`, Rust `dbp.rs`, generator and fixtures | 145 | weekly |
| `fea-beams.yml` | CPU | `ChElementBeam*`, unit test, generator and fixtures | 140 | weekly |
| `fea-tires.yml` | CPU | Tires, wheels, spindles, `ChMesh`, tire data, Rust `tire_fea` | 150 | weekly |
| `feda-settings.yml` | CPU | FEDA models in C++ and Rust, generator and fixtures | 150 | weekly |
| `field-moving-frame.yml` | CPU | Field node link, deformation models, implicit steppers, Rust `field` | 120 | weekly |
| `field-pressure.yml` | CPU | `ChFieldElement*`, pressure loaders, unit test, generator and fixture | 140 | weekly |
| `field-thermal-shared.yml` | CPU | Thermal field models, corotational tetrahedron, Rust thermal modules | 135 | weekly |
| `gps-routes.yml` | CPU | `ChBezierCurve`, `SynGPSTools`, `ChTerrain`, `ChWorldFrame`, generator and fixture | 15 | weekly |
| `link-limits.yml` | CPU | `ChLinkLimit`, `ChLinkLock*`, unit test and generators | 120 | weekly |
| `load-assembly.yml` | CPU | `ChLoad*`, node loads, unit test, generators and fixtures | 120 | weekly |
| `mbs-instances.yml` | CPU | YAML parsers and the core sources that they compile, node pair links, fixtures | 120 | weekly |
| `mbs-yaml-trajectory.yml` | CPU | YAML parsers, BB solver, `data/yaml/mbs`, Rust `mbs_yaml` build | 120 | weekly |
| `modal-damping.yml` | CPU | `chrono_modal`, `modal-cms*` | 120 | weekly |
| `multicore-math.yml` | CPU | `multicore_math`, its unit test and script | 15 | weekly |
| `native-cache.yml` | CPU | Manual only | 60 | - |
| `native-portability.yml` | CPU | `rust/ci` and the Rust modules and tests with Windows differences | native 180, or 300 for the full run, compare 15, wasm-build 60, wasm-truck 15 | weekly |
| `output-schema.yml` | CPU | `ChOutput*`, Rust output and HDF5 modules, fixtures | 120 | weekly |
| `pac02.yml` | CPU | Pac02 tires, terrain and wheel interfaces, `.tir` files, fixtures | 120 | weekly |
| `psor-mass.yml` | CPU | Projected solvers, system descriptor, class factory, YAML parsers, fixtures | 120 | weekly |
| `scm-rays.yml` | CPU | SCM terrain and its GPU kernels, `scm-rays*` (host build, no CUDA) | 140 | weekly |
| `sensor-dynamics.yml` | CPU | Dynamic sensors, filters, noise and GPS, generator and fixture | 140 | weekly |
| `sparse-lu.yml` | CPU | `ChDirectSolverLS`, Rust direct solver, unit test | 120 | weekly |
| `steering.yml` | CPU | Rust wheeled vehicle, steering and joints, HMMWV data, fixtures | native 60, wasm 120, high-sweep-control 180, relocation 150 | weekly |
| `system-mesh.yml` | CPU | ANCF cable element, Rust system mesh, generator | 185 | weekly |
| `tire-exchange.yml` | CPU | ASCII checkpoints, `ChDeformableTire`, `package.sh`, generator | 300 | weekly |
| `vulkan-lifecycle.yml` | CPU | `rust/gpu` device setup and lifecycle test (lavapipe) | 270 | weekly |
| `wheel-rack.yml` | CPU | `ChWheelTestRig`, `ChBodyGeometry`, unit test, HMMWV suspension data | 120 | weekly |
| `yaml-sessions.yml` | CPU | YAML parsers, wave tank and sphere data, unit test | 120 | weekly |
| `cuda.yml` | GPU | `.cu` and `.cuh` files, `src/chrono/gpu`, `chrono_dem`, `chrono_fsi` without TDPF, `chrono_sensor` without Vulkan and Metal, SCM and CRM terrain, their unit tests, the GPU CMake files | 300 | - |
| `gpu-vulkan.yml` | GPU | `src/chrono_vsg`, `chrono_sensor` without OptiX, CUDA and Metal, the sensor unit tests, `vsg-offscreen.*` and its fixtures | 180 | - |
| `gpu-webgpu.yml` | GPU | `rust/gpu`, the WebGPU and WebGL modules of `rust/web`, the Rust modules that the kernels reproduce, the browser tests and fixtures | 120 | - |

A time limit is about two times the 90th percentile of the recent runs, with a maximum of 300. A full C++ build takes 5 to 8 times longer on the EVO-X2 runners than on hosted runners. Jobs with few runs on those runners have a higher limit for this reason. The three GPU workflows and the manual jobs of `steering.yml` have no measured runs.

## Main branch

- `rust.yml` and `docs.yml` run after each push to `main` that matches their filters.
- The other CPU workflows run once a week on `main`. Most of them build the full C++ core but start only for a part of its files. The weekly run finds failures from the other files.
- The GPU lane has no run on `main`. Start it by hand.

GitHub can disable scheduled workflows in a fork. Check the Actions tab after the merge.

## Required check: ci-gate

Every pull request workflow in this repository is path-filtered, so no single
job runs on every pull request and none can be required by name. The
ci-gate commit status is the required check on main instead.

.github/workflows/ci-gate.yml runs on every pull request, with no path filter,
and on merge_group. It reads the newest run of every other workflow on the head
commit and publishes the status ci-gate:

- failure when any newest run concluded failure, cancelled, timed_out,
  action_required or startup_failure.
- pending while any newest run on the commit has not completed.
- success when every newest run completed with success, skipped or neutral,
  and also when no path-filtered workflow ran for the change.

The gate judges workflow runs, not individual jobs, so an evaluation normally
costs one API call to list the runs and one to post the status. It reads jobs
only for failed runs, at most three, to name the failing jobs.

The pull request run waits two minutes for the other workflows to register and
then evaluates once. It does not poll. Jobs on the self-hosted runners can
queue for hours, so instead, each time another workflow completes, the
workflow_run trigger evaluates the commit again and updates the same status.
The workflow lists those workflows by name, so a new workflow must be added to
that list to trigger a re-evaluation. Evaluations of one commit run one at a
time.

Allowed-failure checks: none. No workflow marks a job continue-on-error.

The status is written with the workflow token, which is read-only for pull
requests from forks. A fork pull request therefore gets no ci-gate status until
a maintainer re-runs it; there are no fork pull requests today.

An open pull request whose checks finished before this gate reached main has no
ci-gate status until something re-evaluates it: a new push, merging main into
the branch, or a re-run of one of its workflows.

## Force a full run

Each workflow has a `workflow_dispatch` trigger, which ignores the path filter. To start all workflows on a branch:

```sh
for f in .github/workflows/*.yml; do gh workflow run "$(basename "$f")" --ref BRANCH; done
```

`native-portability.yml` runs all native programs when its `full` input is true, which is the default of a manual run.

## GPU runner

The GPU jobs start only when the repository variable `CUDA_RUNNER` is `on`. Otherwise they are skipped and do not wait. Pull requests from forks never start them.

`src/tests/vulkan/nvidia-icd.sh` restricts the Vulkan loader to the NVIDIA driver, so lavapipe is never selected. The WebGPU tests also stop when Chrome reports a software renderer. Two tests can still use the CPU without a failure:

- The Vulkan renderer of `chrono_sensor` uses its CPU code when it cannot open a ray tracing device. The script checks the device and its extensions first, but the tests do not report the renderer.
- `viewer.cjs` accepts any WebGL renderer.

Packages for Ubuntu 24.04 with NVIDIA driver 580:

| Use | Packages |
|---|---|
| All | `git`, `build-essential`, `cmake`, `ninja-build`, `ccache`, `python3`, `libeigen3-dev` |
| CUDA and OptiX | CUDA toolkit with `nvcc`, OptiX SDK headers in `/opt/optix` or `OptiX_INSTALL_DIR` |
| Vulkan | `libnvidia-gl-580` (Vulkan driver, absent from a compute-only driver installation), `libvulkan1`, `libvulkan-dev`, `vulkan-tools`, `glslang-tools` |
| WebGPU and WebGL | `rustup` with a stable toolchain, Node.js 22 with `npm`, `google-chrome-stable` |

`gpu-vulkan.yml` clones and builds VulkanSceneGraph 1.1.10. Set `VSG_SOURCE` and `VSG_BUILD` on the runner to use an existing build.

## Tests with software rendering

These tests stay in the CPU lane, so that they run without the GPU runner. They are candidates for a move.

| Test | Software driver | GPU lane |
|---|---|---|
| `rust.yml`, job `gpu` on Linux | lavapipe | Also in `gpu-webgpu.yml` |
| `rust.yml`, job `gpu` on Windows | Direct3D WARP | No |
| `rust.yml`, job `browser`: `webgpu`, `webgpu-rays`, `sph-webgpu`, `scm-webgpu`, `render-gpu`, `controls`, `viewer` | SwiftShader | Also in `gpu-webgpu.yml` |
| `vulkan-lifecycle.yml` | lavapipe | No. The test requires a software adapter. |

`dem-contact.yml` and `scm-rays.yml` compile CUDA kernels for the host with small replacement headers. They need no GPU.

## Not covered

- The windows of `chrono_vsg` and `chrono_irrlicht`. `gpu-vulkan.yml` tests the offscreen mesh, visibility and camera code of `chrono_vsg`, but does not build the module.
- Demos, HIP, and the Metal renderer of `chrono_sensor`.
- The CUDA kernels of `chrono_fsi` and `chrono_dem` through the co-simulation nodes.
