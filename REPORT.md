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
