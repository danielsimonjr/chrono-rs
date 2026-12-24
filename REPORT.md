# Report of the lane post-rest

Branch `rust-post-rest`. Each port is replayed against output of the compiled C++ (the shared build with
POSTPROCESS and PARSERS, the static build with FMI and VEHICLE). Every row is an audit row of
src/chrono_postprocess, src/chrono_parsers (without yaml), src/chrono_fmi or src/chrono_vehicle/fmi.

## Ported, with their fixtures

| Commit | C++ class / members | Fixture (generator) | Samples | Largest error, native / Wasm |
|---|---|---|---|---|
| 099b2871 | Destructors, export macros and the Irrlicht handle of the post-processing, parser and FMI headers marked n/a with a reason | — | — | — |
| 768aa788 | ChPovRay file names, base path, start frame, wireframe meshes, setters and getters; ChPostProcessBase (`chrono_postprocess::PostProcess`, `OutputNames`) | exchange-povray-names-program.csv / -files.txt (exchange-povray-names.sh) | 70 program rows, 9 files | byte-equal / byte-equal |
| 0a61ba28 | ChGnuPlot SetPersist, the destructor run and ExecuteGnuplot (`GnuPlot::with_file`, `set_persist`, `execute`, `finish_run`) | gnuplot-run.csv (gnuplot-run.sh, with a stand-in gnuplot on PATH) | 44 | byte-equal / byte-equal |
| 0005befc | ChBlender file names, render path, SetShowCOGs (`BlenderScene::render_path`, `set_show_cogs`, `postProcessNames`) | blender-names.csv (blender-names.sh) | 13 | byte-equal / byte-equal |
| d8586c8e | FmuChronoUnit family accessors: GetVecVariable … SetFrameMovingVariable (`fmi2::units::Component::get_vec` …) | fmi-families rows (fmi_families) | 240 | 1.1e-14 / 1.1e-14 |
| 0add3416 | FmuChronoComponentBase exporter program: AddFmuVariable, the vector, quaternion, coordinate-system and moving-frame families, DeclareStateDerivative, DeclareVariableDependencies (`fmi3::exporter_from_program`, `fmiExportDescription`) | fmu-forge probes of fmi_export | 5 probes | byte-equal / byte-equal |
| 9c534776 | ChParserOpenSim: contact friction, restitution, material properties and coefficients, EnableCollision, SetCollisionFamilies, SetVisualizationType, SetVerbose, VisType, Report::Print, PrintReport; `isDisabled` of actuators (`opensim::shapes`, `openSimShapes`) | parser-opensim-shapes.csv (parser-opensim-shapes.sh) | 315 | 1.4e-15 / 1.4e-15 |
| a6cb4fe7 | ChParserAdams: VisType, SetVisualizationType, SetVerbose, Report, JointInfo, Print, GetBody, GetJoint, GetBodyList, GetJointList, GetReport, PrintReport, GRAPHICS cylinders, ellipsoids and boxes (`adams::report`, `adamsShapes`) | parser-adams-shapes.csv (parser-adams-shapes.sh) | 254 | 1.3e-15 / 1.3e-15 |
| 46f02cb8 | FMU_WheeledVehicle is_modelexchange_available; empty pre/postModelDescriptionExport of FMU_WheeledVehicle and FMU_PathFollowerDriver (n/a, with the exporter named) | fmi_vehicle | — | — |
| 7b21695c | Lane item 4: memory bounds of exchange_povray, exchange_gnuplot, exchange_gnuplot_run, exchange_postprocess_names and fmi_export_rows (post_rest_memory.mjs); openSimShapes and adamsShapes carry their own bound tests | — | — | each call below 96 MiB; one byte or line more refused |

## Defects of the C++

Where the Rust port has a documented default and the compiled C++ result under `compiled_quirks`, the item says so. The static map, the pointer print, the gnuplot quote, FMU_Powertrain and out_ref have no quirks switch: the port does the documented thing only.

- ChPovRay.cpp:200 and ChBlender.cpp:271 (quirks: the doubled slash) append "/" to `base_path` on every ExportScript. Input: SetBasePath("out"), then ExportScript twice, so data is written to `out//`. Data exported before the first script goes to `outoutput/`. Right result: `out/output/` each time.
- ChPovRay.h:96 and ChBlender.h:125 document the picture file base as "pic", but the constructors set "picture". ChBlender.h:121 documents the script file as "render_frames.assets.py"; the code writes "exported".
- ChBlender.cpp:171 SetShowCOGs stores the flag and size but never writes them. The header says the COG symbols are displayed, and the Blender importer has no COG symbol.
- ChGnuPlot.h:497-510: a file name containing `"` breaks the shell command, because the name is pasted in raw (input: file `a"b.gpl`).
- ChParserOpenSim.cpp:693 keeps `body_collision_info` in a file-static map that is never cleared. A second Parse in one process walks the body pointers of the first system. The generators run each case in its own process.
- ChParserOpenSim.cpp:746 and :764 put the link cylinder at half the difference of its two points (comment at :742: "halfway between points"; quirks: the compiled centre). The documented midpoint differs whenever the center of mass is off the reference origin. Input: parser-opensim.osim, lever with mass_center 0.125 0 -0.25.
- ChParserOpenSim.cpp:839 passes the half length to utils::AddCylinderGeometry as the height (ChUtilsCreators.cpp:139). The collision cylinder is therefore half as long as the visual one (quirks: the half height).
- ChParserOpenSim.cpp:843 calls SetFamily through the null collision model of a colliding body that has no cylinder, and crashes (SIGSEGV in ChCollisionModel::SetFamily). Input: EnableCollision(true) with a BallJoint whose `location` and the child `mass_center` are both 0 0 0. Right result: the body keeps the default family (quirks: `shapes` returns None).
- ChParserOpenSim.cpp:159 prints two node addresses to the console on every Parse.
- ChParserOpenSim.cpp:548: an unknown TransformAxis function never advances the loop, so Parse hangs; with SetVerbose it prints the same line forever. This was known before this lane; the Rust port prints the line once and skips the axis.
- ChParserAdams.cpp:543 and :615 centre a GRAPHICS CYLINDER on its CM marker and a BOX on its CORNER marker. ADAMS places the marker at the center of one end and at a corner. Input: the box of parser-adams-shapes.adm. Its marker Z axis is the world X axis, size 0.2 0.4 4. The right center is (2, 0.1, 0.2); the C++ puts it at (0, 0, 0) (quirks: centred on the marker).
- ChParserAdams.cpp:607 does not read the ADAMS abbreviation `COR` for CORNER. It prints two "Unexpected token" lines, the second for the marker id read as a field name, and draws no box (quirks: the box is skipped and the two lines are printed). Input: test_Prismatic_Case02.adm and test_Prismatic_Case03.adm (`BOX, COR=0202`).
- ChParserAdams.h:117 and :120: `m_bodyList` and `m_jointList` are never filled, so GetBodyList and GetJointList are always empty (quirks: empty lists). SetVerbose stores a flag that nothing reads.
- FMU_Powertrain.cpp:190-199: doStepIMPL calls only ChPowertrainAssembly::Advance and never integrates the system, so every output stays 0. Input: throttle 0.5, driveshaft_speed 10 for 200 steps of 1 ms through the built FMU2cs_Powertrain.fmu. driveshaft_torque, engine_reaction and transmission_reaction all stay at -0 or 0. Right result: the shaft dynamics are integrated.

## Defects for other lanes

- io-rest: ChFmuForgeExport.h:186-207, `out_ref`. For a shared object that is already inserted, the C++ writes nothing; rust/src/fmi_output.rs lists it by value each time. Input: the same shared object passed twice. Right result: the second insertion writes no entry.
- hydro-rest: ChExternalFmu.h (8 rows, rust/src/fmi3/external.rs) and FMU_WheeledVehiclePtrain (6 rows) are still open; they are not in my file list.
- Vehicle co-simulation (not a file of this lane), failure present before this lane's work: rust/tests/vehicle_cosim_wheeled.rs:417, `the_node_runs_as_the_compiled_node_through_its_messages`, case 1 before braking, error 2.2300670203132844e-1 against a bound of 2.1e-1. It fails the same way in clean checkouts of origin/port-chain, both at the first merge point and at 886b7eb1, with the pinned rustc 1.100.0. Its Wasm twin rust/tests/vehicle_cosim_wheeled.mjs:170 fails with "case 1: speed error 0.02858048624959891 above 0.013"; that one was checked on this branch only. No bound was raised.
- Vehicle drivelines (not a file of this lane), arrived with the second port-chain merge: rust/tests/driveline_locks.rs:169, `locks_and_torques_match_cpp`, "variant 3, step 125: 0.6757436017360973 0.6757449905130596". The Wasm twin driveline_locks.mjs fails with the same values. It reproduces in a clean checkout of origin/port-chain 886b7eb1; its bound was tightened by 4da17d0c. No bound was raised.
- port-chain: `cargo fmt --check` reports a diff in rust/tests/solver_newton.rs (commit b345abca, not of this lane). It was not reformatted here.

## Open rows, before and after

| Area | Before | After | What stays open and why |
|---|---|---|---|
| src/chrono_postprocess | 32 | 0 | — |
| src/chrono_parsers without yaml | 59 | 34 | URDF: 33 rows, which need a PopulateSystem port with actuation, motors, mesh collision types and contact materials (larger than the remaining budget). ChParserPython::ImportSolidWorksSystem: 1 row, which runs a PyChrono script in an embedded interpreter; there is no PyChrono build to compare against. |
| src/chrono_fmi with fmi2 and fmi3 | 42 | 9 | ChExternalFmu.h: 8 rows (hydro-rest files). fmi2 out_ref: 1 row (io-rest file; defect above). |
| src/chrono_vehicle/fmi | 26 | 11 | FMU_Powertrain: 5 rows. The documented dynamics need a modified C++ reference with DoStepDynamics (defect above). FMU_WheeledVehiclePtrain: 6 rows (hydro-rest). |

## Behaviour changes to disclose

- parser_opensim_actuators.rs: one rejection case was `<isDisabled>false</isDisabled>`, refused as an unknown field. The C++ ignores the field, and the port now reads it, so that case became `<isDisabled>maybe</isDisabled>` (not a boolean).
- `isDisabled` is checked natively by stepping two systems (disabled actuator: no load; with quirks: load as the C++). There is no C++ step replay and no `.mjs` check of it.
- ADAMS GRAPHICS records now fail closed: a deck with a negative LENGTH or RADIUS, a missing marker or a duplicate id is refused, where the C++ draws it or crashes. Unknown kinds (OUTLINE and others) are still skipped.
- Four rows (pre/postModelDescriptionExport of FMU_WheeledVehicle and the cosim FMU_PathFollowerDriver) are n/a as empty export hooks whose work fmi3::Exporter does. This is the brief's "solver hook whose work another named Rust item does", read as covering export hooks.
- OpenSim and ADAMS programs now refuse more than 1 MiB of program in Rust, and the OpenSim program refuses a bare `file` line, which had trapped the Wasm export (commit 11360ec6).

## Reused, removed, new

- Reused: `basis::Basis3` (SetFromAxisX), `cxx_text`, `physics::contact_material::ContactMethod`, `opensim::chrono_rotate`, and the Wasm text input helpers.
- Extracted: `surface::edge_faces`, which `TriangleMesh::edge_faces` and the PovRay wireframe meshes both use.
- New modules: `opensim::shapes`, `adams::report` and `chrono_postprocess::OutputNames`.
- New exports: opensim_shapes, adams_shapes, exchange_gnuplot_run, exchange_postprocess_names, fmi_unit_get_family, fmi_unit_set_family and fmi_export_rows.
- New JavaScript functions: openSimShapes, adamsShapes, runGnuPlot, postProcessNames and fmiExportDescription.
- Removed: nothing.

## Gates

Last pushed commit of the lane: **11360ec6** (Bound parser programs and refuse a bare file line). It contains origin/port-chain 886b7eb1, with no newer port-chain commit at the time of the last gate. Toolchain: rustc 1.100.0, as pinned in rust-toolchain.toml.

Before each push: both clippy runs, cargo doc with `-D warnings`, the tests of the changed modules, the Wasm release build with the changed `.mjs` suites, rustfmt of lib.rs and the changed tests, and `node rust/check-parity.mjs` all passed.

Last gate on 11360ec6:

| Command | Result line |
|---|---|
| `cargo fmt --check` | FAILED: "Diff in rust/tests/solver_newton.rs" only (port-chain, b345abca) |
| `cargo test --locked --no-fail-fast` | FAILED: 6019 passed, 2 failed, 1 ignored. The failing targets are `--test driveline_locks` and `--test vehicle_cosim_wheeled`, both reproduced on clean port-chain. |
| `sh rust/package.sh --runtime && sh rust/check-wasm.sh dist-runtime` | FAILED at driveline_locks.mjs (same values as native). Every later suite was then run one by one: all pass except vehicle_cosim_wheeled.mjs ("case 1: speed error 0.02858048624959891 above 0.013"). The lane's suites print "315 rows, largest error 1.4432899320127035e-15", "OpenSim shapes, report and console checks passed", "254 rows, largest error 1.3322676295501878e-15", "ADAMS shapes, lists and report checks passed" and "post-processing and FMI export memory checks passed". |
| `node rust/web/test.mjs dist-runtime/chrono_rs.wasm` | "WebAssembly simulation checks passed" |
| `node rust/tests/boundary_fuzz.mjs dist-runtime/chrono_rs.wasm` | "boundary fuzz: 0 defects" |
| checkpoint save, checkpoint.mjs, checkpoint verify | exit 0 |
| Every command of "Prepare standalone package" (`sh rust/package.sh`, `cd dist`, `node test.mjs chrono_rs.wasm`, each node/cargo example pair through `cmp ../target/wasm.bin ../target/replay.bin`) | exit 0. The first run stopped at `node resume.mjs ../target/replay.bin` with EEXIST, because the earlier gate run had left target/replay.bin (resume.mjs opens it with flag "wx"). After removing the file, the whole step passed; a fresh CI checkout has no such file. Last line: {"time_s":15,"maxSteadyStateError_K":4.1185160171153257e-8}. |
| `bash rust/check-portable.sh` | "Offline native and Wasm builds passed, with no Cargo dependencies or Wasm imports." |
| `node rust/check-parity.mjs` | "Audit entries: 9996 open, 2807 not applicable, 17544 closed (63.7% of the applicable closed)." |

Not run: the Python and C# binding steps of the workflow (outside this lane, and no dotnet here), and the ChParserPython generator (no PyChrono build).
