# Lane report: hydro-rest

Branch `rust-hydro-rest`, last pushed commit `03b93531a06cbf82d712e52018cea44e93645f9a`.

## Open rows

| Header | Before | After |
| --- | ---: | ---: |
| ChApiPrecice | 1 | 0 (n/a: export macro) |
| ChPreciceAdapter | 83 | 0 (4 n/a: destructor, copy, assignment, VSG handle) |
| ChPreciceAdapterMbs | 43 | 43 |
| ChPreciceAdapterTdpf | 11 | 11 |
| ChPreciceAdapterSph | 47 | 47 |
| ChFsiFluidSystemTDPF | 5 | 3 |
| ChFsiFluidSystemTDPF_impl | 1 | 0 |
| ChFsiInterfaceTDPF | 1 | 0 |
| ChFsiSystemTDPF | 1 | 0 |
| ChParserTdpfYAML | 5 | 5 |
| ChExternalFmu | 8 | 8 |
| FMU_WheeledVehiclePtrain | 6 | 6 |
| FMU_ForceElementTire | 6 | 0 |
| **Total** | **218** | **123** |

Counted with the brief's rule: a row is open when a cell is empty or starts with `missing` but is not `missing — n/a: …` in all three cells, or when `check-parity --rows` flags it.

## Classes and fixtures

| Class | Fixture | Samples | Largest error, native | Largest error, Wasm |
| --- | --- | ---: | --- | --- |
| ChPreciceAdapter (verbose messages, output, visualization settings) | precice-output.csv | 852 rows (641 terminal lines, 29 ASCII file lines, 13 output frames) | text exact, numbers 0 (tolerance 1e-12) | text exact, 0.00e+0 |
| ChPreciceAdapter (ReadPoints, SetVerticesToData in Wasm) | precice-adapter.csv, case 13 | 5 rows | exact | exact |
| ChPreciceAdapterTdpf (state-space window over the coupling step) | precice-tdpf.csv | 80 rows | as before | 3.57e-15 |
| RadiationStateSpaceFitter (per-kernel bound, hankel 500, synthetic kernels) | tdpf-state-space.csv | 533 rows: 183 fits, 350 loads | R² 3.5e-12, kernel 4.7e-12 of peak, loads 3.8e-13 | same; OSWEC hankel 500 in 28 to 36 s, 36 MiB |
| FMU_ForceElementTire (laterally tilted terrain) | fmu-tire.csv, fmu-tire-plane.csv | 1560 rows each | load 6.5e-11, plane 6.9e-11 | 6.9e-11 |
| Van der Pol units (derivative dependencies) | fmi-external | 6 tests | exact | n/a |
| TDPF joints and floating system after the dedup | tdpf-joints, tdpf-floating, tdpf-added-mass | unchanged | unchanged | 1.69e-13, 1.56e-12, 1.78e-13 |

## Step 1 review items

- **precice/tdpf.rs calls set_step.** `advance` checks the step, then runs `prepare(states, time, Some(dt))` and `commit`. The first state-space window integrates over the coupling step. A step of 0, a negative step, NaN or infinity is refused before the first window. Native and Wasm tests cover it, and a mutation that removes the check is killed.
- **Kernel-by-kernel bound.** `MAX_KERNEL_FIT_WORK` = 2e9 limits each kernel, and `MAX_FIT_WORK` = 1e11 limits the whole model. Hankel size 500 fits the 144 OSWEC kernels (7.7e10 estimated operations): 28 to 36 s in Wasm, 84 s native for the four scenes. Hankel 700 on the OSWEC is refused. `fitTdpfKernel` has its largest accepted input (100000 samples, Hankel 860) checked below 96 MiB, and one sample more is refused.
- **Mutants killed natively:**
  - der(v) dependencies without mu (vdp.rs): both variants.
  - The sign of n.y in tire.rs (scene 5, tilted along Y).
  - The singular-value cutoff and the r2_num_samples clamp above 501 (synthetic kernels).
- **Wasm mutation run of rust/src/wasm/fmi_external.rs:**
  - Valid results: `set_real_parameter` swap KILLED, `kind == 0` input branch KILLED, index lookup KILLED, `compiled_quirks` KILLED.
  - Survivors: the `value.abs() <= i32::MAX` bound and the `kind > 1` guard.
  - The later part of that run was disturbed by a full disk and by stopped builds, so its COMPILE-ERROR rows are not valid and the run was not repeated. The two survivors remain open (see "What remains").
- **Duplicates removed:**
  - constraints.rs:158-188 now uses `mbd_matrix::{gl, gl_times_q, star33, star44}`.
  - The real inverse, expm, tridiagonal QL with inverse iteration and the symmetric SVD moved from state_space.rs into `modal_eigen/dense.rs`. The fit table stays at 3.5e-12.
  - Kept on purpose: the Jacobi `symmetric_eigen` beside the QL SVD. Building the SVD on Jacobi was more accurate (R² 7.1e-13), but scenes 0 to 2 took about 11 min against 84 s for all four scenes with QL, and the Hankel-500 scene did not finish.
- **Not done:**
  - FMU_WheeledVehiclePtrain: the static reference build is ready but no replay was written.
  - Nonlinear hydrostatics on OBJ meshes.
  - The FEA overloads of ChFsiFluidSystemTDPF.
  - The tire files other than TMeasy.

## Step 2: ChExternalFmu next to bodies (design)

core-system's `physics::System` has no ChExternalDynamicsODE. Proposed design:

- **Trait.** `trait ExternalDynamics { fn num_states(&self) -> usize; fn initial(&mut self, y: &mut [f64]); fn rhs(&mut self, t: f64, y: &[f64], dy: &mut [f64]) -> Option<()>; fn jacobian(&mut self, t, y, J: &mut [f64]) -> Option<bool> { Some(false) } }`.
- **Storage and state vector.** `System` keeps `Vec<Box<dyn ExternalDynamics>>`. Their states join the system state after the bodies; velocities are the states themselves (first-order).
- **Integration and output.** The system integrators add the blocks to the residual (`M = I` for those rows, `-h·∂f/∂y` when a Jacobian is given, otherwise a finite-difference Jacobian as ChExternalDynamicsODE does). `rhs` errors abort the step with the state unchanged.
- **FMU side.** `fmi3::external::ExternalFmu` then implements the trait by wrapping `Component::get_derivatives`.
- **Rejected input.** A model whose state count changes after it is added is rejected.

## Steps 3 to 5

- **Step 3, done for the base class:** verbose messages, output and visualization settings, Output, Render, WriteOutput, OnWriteOutput.
- **Step 3, not started for ChPreciceAdapterMbs** (EnforceRealtime, added-mass blocks with frame and reference points, AddCouplingFEAMesh, YAML constructors). `physics::System` has no added-mass hook and no FEA mesh.
- **Step 4 (ChPreciceAdapterTdpf: mesh data, OnWriteOutput):** not started. The base class now provides `write_output` and `Solver::on_write_output` for it.
- **Step 5 (ChPreciceAdapterSph):** not started. It needs the FEA markers of fsi-rest.

## C++ defects

1. **Shared frame counters.** ChPreciceAdapter.cpp:988 (`Output`) and :999 (`Render`) keep the frame counters in function-static variables shared by all adapters of a process.
   - Failing input: precice-output.sh case 5 (the same run as case 0) writes no output frame.
   - The documented default counts per adapter; `compiled_quirks` reproduces the shared counter.
2. **Cumulative data messages.** ChPreciceAdapter.cpp:922-950 prints the cumulative "Write data" / "Read data" list once per mesh.
   - Failing input: case 0, two meshes, prints each list twice.
3. **Null output database.** ChPreciceAdapterMbs.cpp:1218: a public `WriteOutput` with format NONE dereferences the null `m_output_db`. Rust returns `Error::State`.
4. **Missing OnWriteOutput.** ChPreciceAdapterTdpf.cpp:511: `OnWriteOutput` is a TODO, so the TDPF participant writes no output.
5. **Fixed first radiation step (earlier commit).** radiation_ss_component.cpp:189: the first state-space evaluation integrates over 1 ms whatever the co-simulation step. `compiled_quirks` keeps it.

## Defects for other lanes

- core-system: `physics::System` lacks ChExternalDynamicsODE, an added-mass hook and FEA meshes, which block steps 2, 3 (Mbs) and 5.
- fsi-rest: `sph` has no FEA markers, which blocks ChPreciceAdapterSph.

## Reused, removed, new

- **Reused:**
  - `chrono_io::output::{OutputAscii, OutputHdf5, Channel}` for the output database.
  - `mbs_yaml::utils::{OutputSettings, VisualSettings, FileHandler}`.
  - `cxx_text::stream` for the time formatting of messages.
  - `json::Value` for the adapter description.
  - `mbd_matrix` operators in the TDPF joints.
  - `modal_eigen::dense` kernels in the state-space fit.
  - `read_points` / `vertices_to_data` behind the new Wasm export.
- **Removed:**
  - The local M3/M34/M4 helpers of tdpf/constraints.rs.
  - The private inverse, expm, eigen solver and SVD copies of tdpf/state_space.rs.
- **New:**
  - precice/report.rs (`Reporting`, `OutputDb`, `RenderFrame`).
  - `Adapter::{new_verbose, set_verbose, messages, enable_output, set_output_dir, set_output_settings, set_output, enable_visualization, set_visualization_settings, set_visualization, output, render, write_output, output_file, render_frames, config_file}`.
  - `Configuration::summary`.
  - `OutputProbe`.
  - Wasm `precice_output_trace`, `precice_points`, `tdpf_fit_kernel`.
  - JS `tracePreciceOutput`, `readPrecicePoints`, `fitTdpfKernel`.
  - Generator precice-output.sh.

## What remains, and why

- **ChPreciceAdapterMbs (43), ChPreciceAdapterTdpf (11), ChPreciceAdapterSph (47).** They depend on core-system and fsi-rest items listed above. The tool budget went to the base adapter, whose rows all derived adapters share.
- **ChExternalFmu (8).** Needs ChExternalDynamicsODE in `physics::System` (design above).
- **FMU_WheeledVehiclePtrain (6).** No replay yet.
- **ChParserTdpfYAML (5).** No FSI system object is built; WriteOutput is the output lane's.
- **ChFsiFluidSystemTDPF (3).** SetDiagnosticsOutputDir and the two FEA overloads.
- **Wasm mutation survivors in fmi_external.rs.** The `i32::MAX` bound and the `kind > 1` guard; the tainted part of the run was not repeated.

## Gates (last run, on 03b93531)

All passed:
- `cargo clippy --locked --all-targets -- -D warnings`
- `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings`
- `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps`
- `rustfmt --edition 2021` on lib.rs and the changed tests
- `node rust/check-parity.mjs`
- The native tests of precice_output, precice_adapter, precice_mbs, precice_tdpf, fmu_tire, fmi_external and the precice::report unit tests. tdpf_state_space was run before its commit (9 passing).
- The release Wasm build with precice_output, precice_adapter, precice_tdpf, precice_mbs, tdpf_state_space, fmu_tire, tdpf_floating, tdpf_joints, tdpf_added_mass and fmi_external `.mjs` replays.
- `node rust/web/test.mjs` (passed), `node rust/tests/boundary_fuzz.mjs` (0 defects) and `bash rust/check-portable.sh` (passed).

Not repeated: the Wasm mutation run of fmi_external.rs after its interruption.
