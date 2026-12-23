# Second report: lane dem-rest (Chrono::DEM)

This part supersedes the first report below where they differ. It starts at
`7f4abd3c` (the reviewed branch) and ends at the head of `rust-dem-rest`.

Open audit rows of `src/chrono_dem`: 278 at the start of the lane, 51 after
the review, 0 now. Five of the 41 rows of `ChDemVisualizationVSG.h` are n/a as
handles of the replaced window (OnAttach, SetImageOutput,
SetImageOutputDirectory, AddProxyBody, GetSystem).

## Ported

| Part | Reference | Samples | Largest error native / Wasm |
| --- | --- | ---: | --- |
| WriteMesh, WriteMeshes, WriteContactInfoFile, WriteContactHistoryFile, ReadContactHistoryFile, ShowJSONUsage | `dem-files.txt`, the C++ function bodies compiled on plain structures | 9 texts | equal bytes / equal bytes (WriteContactInfoFile in Wasm: against the contacts of a step, 6 digits) |
| EstimateMemUsage | `dem-memory.csv`, the real TRACK_VECTOR_RESIZE calls | 228 | exact / exact |
| ChDemVisualizationVSG: UpdateNetwork, InRegion, both color callbacks | `dem-view.csv`, the C++ function bodies with a stub renderer | 373 segments, 300 values | exact / the same rules on a real step, 180 segments, exact |
| SetMaxSafeVelocity_SU, GetRTF, UseMeshNormals | by hand | - | exact |

A restart from a particle file and a history file continues the shear springs
to 5e-12 m/s in the next step (bound of the test 1e-10).

## Corrections of the first report

- dem-restitution is 1 float ulp in native code too, not 0.
- `compiled_quirks` does not select the C++ reset of the contact duration.
- WriteCsvParticles and ReadCsvParticles are not n/a (closed in the review).
- "Mesh spin decay with several simultaneous contacts" was not open:
  `dem-mesh-seam.csv` compares rolling decay on two faces at once with the
  compiled helpers, in both face orders.
- The WebGPU comparison runs in this image: `webgpu.cjs` with SwiftShader.

## Regression of this lane, found and fixed

`rust/tests/webgpu.cjs` failed since `de812d4b` ("rolling only: incorrect
impulse"). That commit made rolling resistance act only with friction, as
`computeRollingAngAcc` does, and the browser test still expected it without.
The CPU and the GPU agreed; the expectation was wrong. The test now checks the
frictionless rule and rolling with a friction law that has no tangential
stiffness. Largest CPU to GPU difference over the suite: 2.7e-6.

## C++ defects found in this part

- `ChSystemDem.cpp:848` (and the same loop in ReadCsvParticles): an empty
  history or particle file never leaves the loop that skips blank lines.
- `ChSystemDem.cpp:740`: quarryHistoryFormat takes `max_partner` by value, so
  the slot count of the header is ignored.
- `ChDemSMC.cuh:1304`: the safe velocity is compared without the sign, and
  `x == NAN` is never true. Motion along a negative axis is not caught.
- `ChDemSMC.cuh:936` with `ChSystemDem_impl.cpp:192-195`: the material law
  writes `contact_duration` in every friction mode, but the vector exists only
  with MULTI_STEP. Read in the source, not run.
- `ChDemVisualizationVSG.cpp`: SetDefaultColor has no effect, and
  SetColorCallback reads through a null callback.
- `gran_approx_bytes_used` is one global: a second system adds to the first.

## Mutants

15 mutants over the new files: 13 caught at first, 15 after two tests were
added (three meshes in one file; a pair that only its larger grain lists).

## Not done

- No run on a CUDA device: the references are host builds of the kernels'
  functions.
- The text checkpoint of WriteCheckpointFile is not read or written; the
  binary checkpoint does its work.
- Whole native suite outside the DEM tests: not run in this part.
- DEM obstacles of the vehicle co-simulation: owned by the cosim5 lane.
- The contact slots in a history file ascend by partner; the C++ keeps the
  order in which contacts began.

---

# Report: dem-rest lane (Chrono::DEM)

Branch `rust-dem-rest`, last pushed commit `a43407ab`.

## Open DEM audit rows
278 at the start, 52 now: ChDemVisualizationVSG.h 41, ChSystemDem.h 10
(ReadParticleFile, ReadContactHistoryFile, SetMaxSafeVelocity_SU,
WriteContactHistoryFile, WriteContactInfoFile, EstimateMemUsage, GetRTF,
UseMeshNormals, WriteMesh, WriteMeshes), ChDemJsonParser.h ShowJSONUsage 1.

## Ported, with fixtures (samples; largest error native / Wasm)
- Boundaries and contact lists of ChSystemDem (dem_boundaries, dem_contacts).
- Contact records, linear accelerations, rolling delay: dem-rolling-delay.csv,
  1512 rows; 0 / 1.05e-15 relative.
- Partner and subdomain limits of ChDemDefines.h: dem-subdomains.csv, 3244
  rows; exact both.
- Float restitution factor: dem-restitution.csv, 207 rows; 0 / 1 float ulp.
- ChDemUtilities.h helpers: dem-utilities.csv, 457 rows; exact both.
- Setters and queries of ChSystemDem (dem_system, closed form).
- Per-surface coefficients SPH2SPH/SPH2WALL/SPH2MESH, mesh material, mesh
  adhesion, EnableMeshCollision (dem_surfaces, closed form 1e-12).
- CHDEM_VERBOSITY/MESH_VERBOSITY/OUTPUT_MODE/OUTPUT_FLAGS, GET_OUTPUT_SETTING,
  *_PRINTF guards, WriteParticleFile CSV/raw (dem_output, exact strings).
- SetFixedStepSize/GetFixedStepSize/AdvanceSimulation(duration) (dem_advance).
- Mesh, boundary-force, CUDA back-end and export-macro rows mapped to items.

## C++ defects found (not emulated unless stated)
- ChSystemDem_impl.cpp:994-996 rotation centre truncated to int; :1096-1098
  rotation centre y and z copy x; :998 omega stored in angular_acc.
- ChSystemDem_impl.cpp:1117-1120 CreateCustomizedPlate reaches convertBCUnits
  exit(1).
- ChDemSMC.cu:583-611 BD motion moves only the frame; ChSystemDem_impl.cpp:
  103-108 SetBDCenter after construction does not move walls.
- SetBCSpherePosition casts to int.
- ChDemSMC.cuh:1397-1401 contact_duration reset only in MULTI_STEP.
- ChDemBoundaryConditions.cuh:591-593 GetContacts reports cylinder/sphere slots
  never written.
- ChDemSMC.cuh:1109,1214 frictionless kernels count >12 partners per SD only.
- ChDemSMC.cuh:1393 pair restitution uses the sphere COR only.
- ChDemHelpers computeRollingAngAcc ignores spinning coefficients; rolling
  resistance only with friction (ported).
- PI_F truncated to 3.1415926 (ported as compiled).
- ChDemUtilities pretty_format_bytes prints 1048575 B as "1024 KiB".

## Remaining
- ChDemVisualizationVSG (41 rows), mesh spin decay with several simultaneous
  contacts via host-compiled .cuh, WebGPU kernel against the CPU in a browser
  adapter, DEM terrain obstacles function for vehicle_cosim (cosim5 lane),
  the ten ChSystemDem file rows above.
- The WebGPU path keeps separate boundary slots (more permissive than the
  shared 12-slot rule); it refuses per-surface coefficients, mesh material or
  adhesion, disabled mesh collision, contact recording and material rolling.

## Gates
All run before the last push: clippy native and wasm32, cargo doc, DEM tests,
release Wasm, DEM .mjs replays, rustfmt, check-parity, web/test.mjs,
boundary_fuzz (0 defects), check-portable. rust/gpu tests skip without an
adapter.
