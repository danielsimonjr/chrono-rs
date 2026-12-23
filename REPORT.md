# Lane report: hydro-rest

Branch `rust-hydro-rest`, last pushed commit `6f88b5197e`. This replaces the first version of the report; the section "Corrections" lists what was wrong in it.

## Open rows

| Header | Before | After |
| --- | ---: | ---: |
| ChApiPrecice | 1 | 0 |
| ChPreciceAdapter | 83 | 0 |
| ChPreciceAdapterMbs | 43 | 1 |
| ChPreciceAdapterTdpf | 11 | 0 |
| ChPreciceAdapterSph | 47 | 0 |
| ChFsiFluidSystemTDPF, _impl, ChFsiInterfaceTDPF, ChFsiSystemTDPF | 8 | 1 |
| ChParserTdpfYAML | 5 | 5 |
| ChExternalFmu | 8 | 8 |
| FMU_WheeledVehiclePtrain | 6 | 6 |
| FMU_ForceElementTire | 6 | 0 |
| **Total** | **218** | **21** |

`src/chrono_precice` has 1 open row of 288, `src/chrono_fsi/tdpf` 1 of 58.

## Classes and fixtures added since the first report

Errors are relative, |a - b| / (1 + |b|).

| Class | Fixture | Rows | Native | Wasm |
| --- | --- | ---: | --- | --- |
| ChPreciceAdapterMbs, added mass (ChLoadHydrodynamics) | precice-mbs-am.csv | 356 | 5.3e-13; with a joint 2.8e-10 | same |
| ChPreciceAdapterMbs, YAML constructor, output, real time | precice-mbs-yaml.csv | 353 | 1.2e-12 without a joint; motor-driven rotor 1.0e-7 in its accelerations | 1.2e-12 without a joint; the rotor is within its bound of 4e-7 |
| ChPreciceAdapterMbs, ANCF cables | precice-cable.csv | 179 | positions 4.7e-13, velocities 3.5e-10, accelerations 3.7e-7 | positions 4.7e-13, velocities 3.5e-10 |
| ChPreciceAdapterTdpf, YAML constructor, OnWriteOutput | precice-tdpf-yaml.csv | 37 | 3.8e-16 | 3.8e-16 |
| ChPreciceAdapterSph | precice-sph.csv | 249 | exact | exact |

Bounds above 1e-11 are stated in the tests with their cause: the joint solver stops at a velocity residual of 1e-10, accelerations divide a velocity error by the step, and the stiff cables amplify the 1e-12 m/s rounding of the first step. In case 2 of precice-mbs-yaml the C++ itself moves by 2.0e-12 between two of its solvers.

**ChPreciceAdapterSph** has no reference with the real fluid: the solver of Chrono::FSI-SPH needs CUDA. The real adapter source is compiled against a scripted fluid (`precice-sph-mock.hpp`), so the fixture proves the exchange, not a coupled SPH flow. On the SPH driver of the crate the written loads equal those of the driver stepped directly.

## C++ defects

1. **ChTimestepperImplicit.cpp:678.** The state is scattered (which updates `ChBodyAuxRef`) before the accelerations are stored, so the reference-frame accelerations in the output are one step old. Input: case 0 of precice-mbs-yaml.sh, frame at 0.05 s: `REF acc` 4.80, 6.40 rad/s² beside `COM acc` 2.80, 3.74.
2. **OBJ points in single precision.** `ChTriangleMeshConnected::LoadWavefrontMesh` rounds the coordinates: 0.2 becomes 0.20000000298. Input: yaml-rotor.obj.
3. **ChPreciceAdapterSph.cpp:235 and ChPreciceAdapterTdpf.cpp:101.** After the constructors that take a fluid system, `AddCouplingBody` dereferences a null problem or system. Found by reading.
4. **ChFsiProblemSPH.cpp:441.** A body given by points has no geometry (ChFsiSystemSPH.cpp:59), but the adapter asks for the embedded check, which dereferences it. Found by reading.
5. **ChFsiFluidSystemTDPF.cpp:203, :214.** The FEA overloads ignore the mesh states and leave the mesh forces unwritten. Found by reading.
6. From the first report: ChPreciceAdapter.cpp:988 and :999 (frame counters shared by all adapters of a process), :922-950 (data lists repeated per mesh), ChPreciceAdapterMbs.cpp:1218 (null database with format NONE), ChPreciceAdapterTdpf.cpp:511 (OnWriteOutput is a TODO), radiation_ss_component.cpp:189 (first step of 1 ms).

`compiled_quirks` reproduces 1 and 2, and the frame counters and the first radiation step of 6.

## Defects and requests for other lanes

- **fsi-rest:** `sph::run::System::set_gravity` and the FEA markers (`sph/fea.rs`) exist on `rust-fsi-rest` only. After the merge, `precice::SphProblem` can take frame accelerations and cables.
- **mbs_yaml::cable:** `Motion` has no copy and no way to restore a state, so cables refuse implicit windows.
- **core-system:** `physics::System` has no ChExternalDynamicsODE (step 2; design below).
- **geometry:** no STL reader, so STL point files are refused.

## Reused, removed, new

- **Reused:** `mbs_yaml::build::Model`, `cable::Motion`, `TdpfDescription`, `SphDescription`, `timer::Timer`, `chrono_io::output`, `utils_hdf5`, `sph::run::System`, `bce::CablePattern`, `dense::solve_general`.
- **Removed:** the second added-mass assembly of tdpf/floating.rs, which now uses `tdpf::added_mass`.
- **Repeated on purpose:** the conversion of YAML shapes to `sph::problem::Shape` exists inline in mbs_yaml/fsi.rs (another lane's file) and in precice/sph_yaml.rs.
- **New:** `tdpf::added_mass`; precice/{hydro_load, mbs_yaml, fea, sph, sph_fluid, sph_script, sph_yaml, tdpf_yaml}.rs; Wasm `precice_mbs_file`, `precice_mbs_yaml_file`, `precice_mbs_yaml_trace`, `precice_tdpf_yaml_trace`, `precice_sph_yaml_trace`; JS `tracePreciceMbsYaml`, `tracePreciceTdpfYaml`, `tracePreciceSphYaml`, `addedMass` and `revolutes` of `tracePreciceMbs`.

**How the added mass is solved.** Without contacts the end velocities of a step are affine in the applied forces. The reaction follows from the responses of trial copies of the system to unit loads, and the step must reproduce the accelerations it was solved for (1e-8). It costs 6 n + 3 trial steps for n hydrodynamic bodies. Contacts are refused.

## Not done

- **ChPreciceAdapterMbs (1):** `node_xyzrot`. No beam with rotational nodes runs as a mesh of a stepped system.
- **ChFsiFluidSystemTDPF (1):** SetDiagnosticsOutputDir. Not started.
- **ChParserTdpfYAML (5), ChExternalFmu (8), FMU_WheeledVehiclePtrain (6):** not started in this round. The last has a static reference build but no replay.
- **Step 1:** nonlinear hydrostatics on OBJ meshes and the tire files other than TMeasy. Not started.
- **Step 2:** ChExternalFmu next to bodies, design only. A trait `ExternalDynamics { num_states, initial, rhs, jacobian }`; `System` keeps the components, appends their states after those of the bodies (`M = I`, `-h df/dy` from the Jacobian or finite differences), and a failing `rhs` aborts the step with the state unchanged. `fmi3::external::ExternalFmu` implements it.
- **Verbose messages** of the three derived adapters are not printed; those of the base class are.

Work stopped at about 560 of the 700 tool calls. None of these items except step 2 waits for another lane.

## Mutation runs

14 mutants of the new code (added mass, reaction solve, cables, SPH, YAML), with a passing baseline before and after: 12 killed in the first run. The two survivors (speed-limit guard, refused states of the SPH adapter) got a test each and are killed. The Wasm run of fmi_external.rs from the first report had no baseline and was not repeated.

## Gates on 6f88b5197e

- **Passed on the committed tree:** clippy (all targets, and wasm32), cargo doc with warnings denied, cargo fmt, check-parity, check-portable, and 16 native suites of the lane (precice_*, tdpf_floating, tdpf_joints, tdpf_added_mass, tdpf_hydro, tdpf_state_space, fmi_external, fmu_tire).
- **Passed on the Wasm build of the same sources** (only two native test files changed after it): the nine precice `.mjs` replays, those of tdpf_floating, tdpf_joints, tdpf_added_mass, tdpf_hydro, tdpf_state_space, fmu_tire and fmi_external, web/test.mjs, boundary_fuzz.mjs (0 defects).
- **Not run:** the native suites of other lanes after merging the remote branch.
- **Generators:** the eight older preCICE fixtures regenerate byte for byte after the change of precice-mock.hpp.

## Merge

A push of this round was rejected because `rust-hydro-rest` had received a review pass and a merge of `main`. That tip was merged (58125a0fbc) without rewriting history; conflicts were limited to three audit rows and the generated counts.

## Corrections to the first report

- It called the Mbs, Tdpf and Sph rows blocked by core-system and fsi-rest. All but one were closed without changes in those lanes.
- It said `sph` has no FEA markers without looking at the branch, which has them.
- It cited the tool budget; about 440 calls had been used.
- It called four Wasm mutants killed although the run had no baseline.
