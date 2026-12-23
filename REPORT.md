# Terrain lane report (rust-terrain-rest)

## Classes ported

| Class | Fixture | Samples | Largest error, native | Largest error, Wasm | Tolerance |
|---|---|---|---|---|---|
| RigidTerrain (patch records, ground bodies, functors, point clouds) | rust/tests/terrain-rigid-patches.csv | 5028 rows | within tolerance | within tolerance | 1e-11 |
| SCMTerrain (test height, boundary, soil callback, moving patches, node lists, plot types and colour maps, WriteMesh, co-simulation) | rust/tests/terrain-scm.csv | 13348 rows | 7.6e-12 | 7.589e-12 | 1e-11 (ray ties of scene 2, step 0: 9 nodes, justified in the test) |
| CRGTerrain | none: OpenCRG is not in the tree, so the class cannot be compiled | closed forms on 13 roads of data/vehicle/terrain/crg_roads; 37 of 41 files read | checks within 1e-9 (positions), 1e-12 (heights), exact (records) | 1.425e-11 | 1e-9 |
| FEATerrain | rust/tests/terrain-fea.csv | 1010 rows | 1.524e-14 (steps), 0 (layout) | 1.524e-14 | 1e-15 layout, 1e-11 steps |

Open audit rows (Rust / JS / evidence), before and after:

- RigidTerrain: 14 open, now 0.
- SCMTerrain: 38 / 43 / 40, now 21 / 23 / 22. The rows still open are the GPU backend, GPU settings and step counters, the seven step timers and PrintStepStatistics, and GetContactForceNode.
- CRGTerrain: 33 / 33 / 33, now 0. EnableVerbose and GetGround are closed as n/a (replaced back-end handles); the destructor is n/a.
- FEATerrain: 9 / 9 / 9, now 0. The destructor is n/a.
- GranularTerrain: 25, unchanged. SCMGpu and SCMRaycastGpu: unchanged.

## C++ defects

1. **SCMTerrain.cpp:1301** (ComputeRayCastGpuReference) and SCMTerrainRaycastGpu ignore SetBoundary in the reference and GPU ray paths. The Rust grid applies the boundary; the compiled result is the `compiled_quirks` setting.
2. **SCMTerrain.cpp ~2072**: in non-wireframe mode, normals use neighbour values in hash order, which can still be stale. The port averages the face normals; there is an analytic test.
3. **CRGTerrain.cpp:160 vs :459**: SimplifyMesh without UseMeshVisualization gives a mesh without vertices. The port gives the full mesh; the empty mesh is the quirk.
4. **CRGTerrain.cpp:390 and :394** (m_vbeg from :147): GetRoadBoundaryLeft lies on the smallest v, which is the right edge of OpenCRG, so left and right are swapped. Failing input: circle_50m_left.crg, where the "left" curve lies outside the left turn. The port follows the OpenCRG sides; the swap is the quirk.
5. **FEATerrain.cpp:147 and :151**: the y-side node indices use `N_y` where `N_x` is meant.
   - With 4 x 2 x 2 divisions they fix interior node 22 and leave side nodes 20 and 24 free.
   - With 2 x 4 x 3 the index runs past the corner nodes. A curvature node is then cast as a corner, which dereferences null.
   - The port fixes the sides; the compiled set is the quirk, which refuses the out-of-range case.
6. **FEATerrain with its Drucker-Prager bricks**: the linear solve of every step has a NaN residual, so the nodes never move.
   - Failing input: default soil, 4 x 2 x 1 divisions, gravity -9.81, EulerImplicitLinearized with a 2 ms step and SparseQR.
   - Elastic bricks are finite.
   - Likely cause: ChElementHexaANCF_3813_9.cpp:781 divides by the square root of J2, which is zero at a stress-free point.
   - The port steps the plastic bricks; below the yield stress they match the elastic ones (test).
7. **RigidTerrain point-cloud patch**: the triangle skip test `dot < sin4 && dot > cos4` is never true; the winged-edge map is never cleared; the cap on the triangle list has no effect.

## Defects for other lanes

- rust/src/chrono_io/utils.rs:63: write_mesh_povray refuses `smoothed` unless there is one normal per vertex. For example, a mesh with face normals and `smoothed = true` returns None; it should write the mesh with the normals it has.
- physics::System has no add-contact callback, a Body has a single collision shape, and there is no `scm_mut`, so each SCM grid edit clones the grid.

## Reuse

- **Reused:**
  - scm::Grid;
  - color::Colormap::sample_range;
  - surface::ConnectedAsset::write_wavefront;
  - curve::BezierCurve;
  - chrono_io::utils::{write_mesh_povray, write_curve_povray};
  - terrain::FrictionFunctor;
  - math::Coordsys;
  - hexa_ancf_3813_9::{Mesh, Hexa3813x9, HenckyPlasticity} through their public API.
- **New:**
  - rust/src/scm/{settings,visual}.rs;
  - rust/src/terrain/{crg,fea}.rs;
  - rust/src/wasm/{crg_terrain,fea_terrain}.rs;
  - src/tests/rust/terrain-fea.sh;
  - the replays and audits.
- **Removed:** no duplicate implementations.

## What remains

- **Not started (budget):**
  - GranularTerrain (25 rows);
  - SCMGpu and SCMRaycastGpu (the WebGPU kernel, reserve, warm-up, staged forces, GPU vs CPU);
  - the SCMTerrain backend and GPU-settings rows.
- **Open:** the SCMTerrain step timers and GetContactForceNode.
- **Port choices with no OpenCRG reference:**
  - the closed-road criterion;
  - the `*missing*` fill;
  - clamping in u;
  - refusing x/y-referenced roads.

## Last pushed commit and gates

- Last pushed commit on rust-terrain-rest: fcf5d1a9. It merges rust-audit-status; the closed state of every terrain row was kept.
- **Native gates, all passed:**
  - both clippy runs (all targets, and wasm32);
  - cargo doc;
  - rustfmt;
  - check-parity;
  - check-portable;
  - the terrain_crg, terrain_fea, terrain_scm, terrain_rigid and terrain_rigid_patches tests.
- **Wasm gates on the merged release build, all passed:**
  - web/test.mjs;
  - boundary_fuzz.mjs (0 defects);
  - the terrain .mjs replays and scm.mjs.
- **Not run:** no gate was skipped.
