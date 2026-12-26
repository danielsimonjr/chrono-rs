READY: 0b4c875c97

# Lane parsers-yaml

Open rows of `src/chrono_parsers/yaml`: 85 before, 0 after (207 closed). `chrono_parsers` reads Complete in PARITY.md: its 15 headers have no open entry. Whole audit: 764 open. origin/main had nothing to merge at the last gate.

## Classes ported

The errors are the largest differences from the compiled class (native; Wasm is the same unless given).

| C++ class | Rust, JavaScript | Fixture (rows) | Largest error |
| --- | --- | --- | --- |
| ChParserYAML | `mbs_yaml::parser::ParserYaml`, `createYamlParser` | parser-output (6 cases, 168 calls) | exact |
| ChParserMbsYAML, every joint, load and motor kind | `mbs_yaml::build`, `createMbsYamlParser` | mbs-yaml-kinds (98 models) | 8.9e-13 m, 3.3e-10 m/s; bushings 7.8e-11 m, 4.8e-8 m/s |
| ChParserMbsYAML, instances and output | same | mbs-yaml-instances (2412) | 6.3e-14 m, 4.1e-11; bushing 1.7e-11 m, 4.1e-9; cables 2.5e-11 m, 6.6e-10 |
| ChParserWheelRigYAML | `mbs_yaml::rig::WheelRigParser`, `createWheelRigYamlParser` | wheel-rig-yaml (74) | angles 6.3e-9; force 9.9e-4 N, moment 4.8e-5 N m |
| LoadTerrainSPH (stand-in headers) | `WheelRigDescription::load_with`, `describeMbsYaml` | rig-crm-yaml (378: 366 members of 6 files, 12 refusals) | exact |
| ChParserVehicleYAML | `mbs_yaml::car::VehicleParser`, `createVehicleYamlParser` | vehicle-yaml (551, 8 cases) | Marder 1.7e-14 m, M113 1.2e-13 m, Polaris 7.2e-10 m, three axles 1.8e-8 m, HMMWV with shafts 9.9e-8 m, HMMWV with steering steps 9.8e-6 m and 5.1e-3 rad/s |
| ChParserCfdYAML, ChParserSphYAML, ChParserTdpfYAML (files) | `mbs_yaml::sph`, `mbs_yaml::tdpf`, `describeMbsYaml` | parser-fluid-yaml (2530) | 1.1e-16 relative |
| ChParserSphYAML, ChParserTdpfYAML, ChParserFsiYAML (systems; stand-in headers) | `mbs_yaml::fluid::FluidParser`, `FsiParser`, `createFluidYamlParser`, `createFsiYamlParser` | parser-fsi-yaml (5076; 3834 arguments) | 1.4e-16; rate of the wave maker 1.9e-11, a finite difference in C++ |

Stand-in headers: Chrono::FSI needs CUDA, so its parsers are compiled against headers that record every call with its arguments, and the tests compare the whole record. For the SPH and the potential-flow wrapper, a system built by hand from the same numbers takes the same steps to the bit. The SPH fluid itself is covered by sph-run and sph-output. **The potential flow has no compiled fluid reference**: the SEA-Stack submodule is empty here.

Memory after the largest input: 86.0 MB for the multibody parser, 28 MiB for the rig, 21 MiB for the vehicle, 13.3 MiB for the hydrodynamic data; the limit is 96 MiB.

## C++ defects

The documented behaviour is the default. "Quirk" means that `compiled_quirks` gives the compiled result.

- ChParserYAML.cpp:209, :220: frames are counted in static variables, so a second parser waits (`set_frames` reproduces it). ChParserYAML.cpp:32, :81: the image folder is "." after a visualization block (quirk).
- ChParserMbsYAML.cpp:1422, :1446: the motors of all instances share one function object; two instances and AttachMotorController(spin, 1) drive both (quirk).
- ChParserMbsYAML.cpp:1689: a load controller for a second instance is dropped, against ChParserMbsYAML.h:59 (quirk).
- ChParserMbsYAML.cpp:1784: the arguments of SetSetpoint are swapped (quirk).
- ChParserMbsYAML.cpp:1629: Depopulate leaves motors, loads, bushings and meshes in the system. After 20 steps the next instance is off by 0.45 m/s. The quirk replays one such case and refuses other states. GetNumInstances (h:153) is not reduced.
- ChParserMbsYAML.cpp:1201-1217: FindNodeXYZ ignores the instance; :1492: beams are not placed in the model frame; :2731: visual shapes are added again to all meshes.
- ChParserMbsYAML.cpp:1847: WriteOutput with format NONE dereferences null. Find and Populate after Depopulate crash too.
- Polaris.json has both suspensions at x = 0, so WheeledVehicle.cpp:310 gives a wheelbase of 0 and ChWheeledVehicle.cpp:349 a steering angle of 0.
- ChParserVehicleYAML: the data path is put before a vehicle JSON name that is already resolved; CreateVehicle twice adds a second vehicle.
- RigidTerrain mesh patch: rays are answered only after the first step.
- ChParserCfdYAML.h:63: `m_type` is never assigned, so GetType and GetFluidSystemType give an uninitialized value for any file.
- ChParserSphYAML.h:81, :84, :87: null dereference before CreateFsiProblemSPH.
- ChParserFsiYAML.cpp:387-388: static frame counters, as in the base class.
- ChSphVisualizationVSG.cpp:998: boundary markers off and map FAST, but YAML_schema_fsisph_simulation.md says `true` and `JET`; input: an SPH file without these keys (quirk).
- ChParserSphYAML: unknown color types, maps and visibility modes are replaced without a message (refused here; quirk).

## Defects of the port that are fixed

- The particles of a coupled system took their pressure from the gravity of the fluid file and not of the wrapper.
- The color maps REGOLITH and VIRIDIS were refused.
- `link_tsda_finish` (rust/src/wasm/link_tsda.rs; the lane physics-links2 is in main; core-system-rest changes rust/src/links/tsda.rs next, so its merge can touch rust/tests/link_tsda.mjs) read a raw flag of 100 as a count; the boundary fuzz got a trap from it. The signature of the export changed from bool to i32.

## Defects for other lanes

- rust/src/vehicle_models/cars.rs:355 `fit_tires` refuses tire files with comments; the C++ reader accepts them.
- rust/src/joints.rs:1419: the direct solve gives NoSolution after a steering jump from 0.3 to -0.6 of the HMMWV with shafts, where the compiled SPARSE_LU steps on. The vehicle parser takes such a step with `Solver::ChronoBb`, which explains the 9.8e-6 m above.
- Vehicle wrappers with SMC on mesh terrain keep an envelope of 0.03 m; `Terrain::set_mesh_envelope(0)` is right (ChSystemSMC.cpp:50).

## What the parsers refuse

These rows are closed for what the parser reads; building the following is refused with a named error.

- A wheel rig on granular or CRM terrain: the file is read, but `WheelRigSoil` (rust/src/wheel/rig/model.rs) holds only rigid and SCM patches. The CRM patch under a rig is the open row SetTerrainCRM (ChWheelTestRig.h:378) of the owner of the test rig rows; `WheelRigDescription::crm` has every value that it needs.
- A coupled SPH system with FEA meshes or a frame acceleration: the arguments are recorded and compared.
- A band track of ANCF shells.
- Joint reactions in the output of a potential-flow system after its first step.
- A tracked vehicle has no contacts unless the caller gives them.

## Reused, removed, new

- Reused: ASCII and HDF5 writers, `Terrain`, `WheelRigModel`, `utils::COLORMAPS`, `System::add_mesh`, the coupled SPH and TDPF systems. `yamlScene` in chrono.mjs serves the parsers of the rig and the vehicle.
- Removed: the enum `Database` of wasm/output.rs and `OutputDb` of precice/report.rs (now `chrono_io::output_database`), `ModelStep` of precice, `Drives` and `motor_function` of build.rs, a second color map table in sph.rs and tdpf.rs, a second builder of the TDPF model in precice/tdpf_yaml.rs.
- Moved: accelerations and body states from precice/mbs.rs to mbs_yaml/output.rs, `WheelAssembly::from_json` out of the Wasm file. Tracked vehicles install from parts of files (027013ba).
- New: mbs_yaml/{parser,rig,car,fluid,output}.rs and their Wasm files.

## To know

- Commit f78d63bb was pushed with a failing test (parser_yaml); 3e9f7b59 repairs it.
- The drop scene of the wheel rig uses 0.47 m/s and not 0.5. At 0.5 the 10 mm drop is exactly 20 steps, and a rounding difference of 5e-14 ends it one step apart (up to 180 N in that step).

## Gates

All on 0b4c875c97; origin/main had no new commit before and after.

1. `cargo fmt --check`: passed.
2. `cargo doc` with `-D warnings`: passed.
3. clippy, all targets: passed.
4. `cargo test --locked --no-fail-fast`: 7545 passed, 0 failed, 1 ignored (a doc example).
5. clippy for wasm32: passed (ran before step 4).
6. `package.sh --runtime` and `check-wasm.sh dist-runtime`: passed.
7. "Prepare standalone package": every command passed but the last one at first. `cmp ../target/wasm.bin ../target/replay.bin` found no wasm.bin, which the CI step "Verify native and WebAssembly checkpoint exchange" makes. After the three checkpoint commands of that step the same `cmp` passed.
8. `check-portable.sh`: passed.

Also passed: `check-parity.mjs`; on the release Wasm the JavaScript tests of this lane, `rust/web/test.mjs` and `boundary_fuzz.mjs` (0 defects). Not run: the other steps of rust.yml.

