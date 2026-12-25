READY: 5bfe2d7f45

# Lane core-utils2

Branch `rust-core-utils2`, last pushed commit `5bfe2d7f45`. The gate ran on top of origin/main
8c40914b0a. origin/main moved to b7f73f4b7f during the gate and is not merged: see "Merge with main".

## Open rows of src/chrono/utils

| Header | At the start | Now |
| --- | ---: | ---: |
| ChBodyGeometry.h | 69 | 0 |
| ChUtilsGenerators.h | 34 | 0 |
| ChUtilsSamplers.h | 25 | 0 |
| ChUtilsCreators.h | 23 | 0 |
| ChBenchmark.h | 23 | 0 |
| ChForceFunctors.h | 15 | 0 |
| ChValidation.h | 11 | 0 |
| ChFilters.h | 1 | 0 |
| All | 201 | 0 |

The area `utils` reads Complete in rust/PARITY.md. All audits together: 4598 open entries.

## Ported, with fixture, samples and largest error

Errors are relative to max(1, |C++|).

| Classes (C++) | Fixture | Samples | Native | Wasm |
| --- | --- | --- | --- | --- |
| ChValidation state, seat logger GeneratePlotFile | utils-validation-state.csv, utils-seat-plot.txt | 29 rows, 1 file | equal | equal |
| ChBodyGeometry, ChTSDAGeometry | utils-body-geometry.csv | 36 geometries | 4.108e-15 | 4.108e-15 |
| ChUtilsCreators | utils-creators.csv | 78 creators | 4.108e-15 (one bound with the row above) | 4.108e-15 |
| ChPDSampler, ChPDGrid, ChPDLayerSamplerBox, sampleTruncatedDist, SetSeparation | utils-poisson.csv | 42 calls, 3185 points | 0 | 3.162e-16 double, 1.192e-7 float |
| ChGenerator, ChMixtureIngredient | utils-generators.csv | 16 calls, 1781 bodies | 3.281e-16 | 3.281e-16 double, 1.768e-7 float columns |
| ChForceFunctors, translational | utils-force-functors.csv | 392 forces, 35 texts | 1.366e-15, texts equal | 1.366e-15, texts equal |
| ChBenchmark | utils-benchmark.csv | 6 reports, 5 sums | 0 | 0 |

The float columns differ in Wasm because its logarithm differs from glibc in the last digit.
Largest Wasm memory of one call: 82.9 MiB (2^14 bodies in a system), below the bound of 96 MiB.

## C++ defects

The documented behaviour is the default. Where "quirk" is written, `compiled_quirks` gives the C++ result.

ChBodyGeometry.cpp
1. l.359: `A.cwiseAbs();` discards its result, so a rotated box gets a wrong, possibly inverted, extent. Quirk.
2. l.140: CreateVisualizationAssets with COLLISION draws nothing for a body without collision shapes, against
   ChBodyGeometry.h:162-171, and skips the hulls. Quirk.
3. l.419: HasVisualizationPrimitives ignores vis_meshes. Quirk.
4. l.445-512: Combine drops hulls and lines (TODO in the source), resets colors, sets the mesh radius to 0.01, loses the
   interior point and indexes `mat[-1]` for a shape without a material. Quirk, except
   the index, which is refused.

ChUtilsCreators.cpp
5. l.255-268 and from l.333: the convex decompositions apply the frame twice, for any pos or rot other than identity. Quirk.
6. l.398-452: the split version applies the frame again, does not scale the mass by total_mass (only the inertia) and
   keeps only the diagonal of the inertia. Quirk.
7. l.535-555: AddTorusGeometry ignores rot, steps by the integer angle / segments (no end for segments > angle,
   division by zero for segments 0) and turns the capsules along a wrong axis. Quirk, except the endless cases, which are refused.
8. l.96: AddBiSphereGeometry does not rotate its offset. AddConvexCollisionModel (l.247) leaves the original mesh
   at the identity frame. Quirk.

ChUtilsSamplers.h
9. l.212: ChPDGrid::Resize keeps the old cells, so a second Resize finds points of the first. Quirk.
10. l.500: ChGridSampler::SetSeparation does not change GetSeparation. Reproduced.
11. l.185-188 with l.283-291: a cylinder along Y that is thinner than the separation keeps only its axis. Reproduced.

ChUtilsGenerators.cpp
12. l.328-331 (also 379, 397, 415, 432): `SetSeparation(GetSeparation())` replaces a spacing for each axis by that of X.
    Spacing (0.3, 0.5, 0.6) in a unit half box: 512 bodies instead of 160. Quirk.
13. l.593: GetTotalNumBodies counts refused points: 125 with 50 bodies made. Quirk.

ChForceFunctors.cpp (reproduced, except where noted)
14. l.187: LinearDamperForce(c, preload) ignores preload.
15. l.467-482: exportJSON of MapSpringDamperForce leaves out the data (TODO) and writes Stops, which evaluate ignores.
16. l.34: a second enable_stops, or own stop curves that share an abscissa with the default points, throws after the
    lengths have changed. The port refuses the call with the functor unchanged.
17. l.420: MapSpringDamperForce::evaluate with fewer than two deformations or speeds reads outside its arrays. The port
    gives no value.

ChBenchmark.h
18. l.157 with l.121: CH_BM_SIMULATION_LOOP with SKIP_STEPS 0 has no test and calls Simulate through a null pointer.
    The port makes a test.
19. l.169: the counter "Step Setup" has a space where the others have an underscore. Kept.

## What remains

- No row of src/chrono/utils is open.
- `ForceFunctor::law` gives no `ForceLaw` for overlapping stops, for stops with an empty curve and for a map without data;
  `evaluate` works for the first two. JavaScript has no call that takes a functor of `createForceFunctors` to `addTsda`:
  give `addTsda` the same tables.
- A `System` has no phase timers (open rows of ChSystem.h), so the phases of a benchmark are zero unless the model
  measures them. The Google benchmark library's choice of the number of iterations is not ported.

## Reused, removed, changed, written new

- Reused: ForceLaw of tsda.rs for the functors, the JSON writer of torque_functors.rs, the grid and HCP samplers, the
  body, shape and material types.
- Removed: the hash-map Poisson sampler with its own random numbers. The granular terrain and the granular co-simulation
  nodes now draw the C++ stream, so their default beds change and are those of the compiled classes.
- Existing functions changed: `ForceLaw::force` calls the new `force_from`, and a table without points now gives 0, as
  ChFunctionInterp does, instead of NaN; the JSON writer of torque_functors.rs is shared; noise.rs has `normal` and `sign`,
  moved from sensor/noise_model.rs.
- New: utils/{body_geometry, body_shapes, creators, generators, benchmark}.rs, sampling/poisson.rs, force_functors.rs,
  their Wasm modules, six generators in src/tests/rust, and in JavaScript createBodyShapes, createGenerator,
  createForceFunctors and createBenchmark.

## Gates

| Gate | Result |
| --- | --- |
| cargo fmt --check | pass |
| cargo doc, warnings denied | pass |
| cargo clippy --all-targets | pass |
| cargo test --no-fail-fast | pass: 1071 binaries, 6644 passed, 0 failed, 1 ignored |
| cargo clippy, wasm32 | pass |
| package.sh --runtime and the commands of check-wasm.sh | pass: 962 of 962, with boundary_fuzz (0 defects) and web/test.mjs |
| commands of "Prepare standalone package" | pass |
| check-portable.sh | pass |
| check-parity.mjs | pass |

- The two known Linux failures, `wheeled_sync` and `vehicle_cosim_wheeled`, passed in this run.
- The runtime and package gates ran in an export of f55fb4c7b5. The commands of check-wasm.sh ran three at a time
  instead of through the script.
- cargo test ran on f55fb4c7b5. The last commit only adds assertions to utils_benchmark.rs and utils_benchmark.mjs; fmt,
  clippy and both replays were run again with it.
- Mutations (a changed sign, factor or branch): each one applied to the new modules was killed.

## Merge with main

A trial merge with origin/main b7f73f4b7f outside the branch has three conflicts:

- rust/PARITY.md and rust/audits/README.md: generated totals. Take either side, then `node rust/check-parity.mjs --write`.
- rust/tests/boundary_fuzz.mjs, the set COUNT: keep both additions, "generator_create" and "peri_remove_node".

With these, check-parity (4452 open: 4653 of main less 201), fmt, clippy of the library, the library tests (2095), the
native tests of this lane with tsda and terrain_granular, its Wasm replays, boundary_fuzz and web/test.mjs pass in a debug
build. The whole test suite, the package and check-portable did not run on the merged tree.

## Defects for other lanes

- `node rust/check-parity.mjs --rows` lists 147 findings in 122 rows outside src/chrono/utils: a test that does not name
  its item (146) or an item in another file (1). Most are in ChArchiveJSON.h (22), SphForceWCSPH.cu (21),
  ChShapeBuilderVSG.h (10) and ChUtilsYAML.h (8). None cites a file that this branch changed.
