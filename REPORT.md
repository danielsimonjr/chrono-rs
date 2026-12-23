# Lane report: sensor-rest

Branch `rust-sensor-rest`, last pushed commit `3588f5de`. This report replaces the first version on `report-rust-sensor-rest` (commit `d4015d18`), which went out before the last four commits.

## Classes ported, with their fixtures

Every comparison is exact. The tolerance declared before comparing is zero, or an f32 equality where both sides do the same f32 operations.

| Class (header) | Fixture (generator) | Samples | Largest error, native | Largest error, Wasm |
|---|---|---|---|---|
| ChSensorManager, ChSensor, ChFilter: stream keys, filter lists and stream indices, seeds, manager slots, setters, engine groups (OptiX AddSensor branch), launch schedule (ChOptixEngine::UpdateSensors), dynamic sensors through Update | sensor-manager.csv (sensor-manager.sh) | 237 rows | 0 | 0 |
| ChFsiSphRender: sprite instances of fsi_sph_render.cu, EstimateFsiSphRenderCount | fsi-sph-render.csv (fsi-sph-render.sh) | 189 rows (169 sprites, 14 counts) | 0 (f32 equal) | 0 |
| ChFilter::Initialize of all 35 filter classes and 16 access filters × 12 sensor classes × 19 input buffers (OptiX build compiled for the host) | sensor-graph.csv (sensor-graph.sh) | 11,628 rows | 0 | 0 |
| ChSensorUtils: the five AsString functions | sensor-names.csv (sensor-graph.sh) | 30 rows | 0 | 0 |
| Kdtree.h: insert, bounding box, kd_nearest_range in list order, kd_nearest with ties (210 queries halfway between grid points), cursor, clear | sensor-kdtree.csv (sensor-kdtree.sh) | 543 rows (158 ranges, 284 nearest) | 0 | 0 |

Each generator was rerun against the C++ build and gave a byte-identical CSV.

Mutation checks: each mutation below made a test fail.
- Engine rate tolerance changed to 0.0011.
- Sign of the 1e-7 slack in the schedule.
- Push order of PushFilterFront.
- Engine limit changed to ≤ 1000.
- Tie rule of kd_nearest changed from `<` to `<=`. This needed the 210 tie queries that were added for it.
- Reverting either graph.rs fix (25 and 44 rows fail).

One mutation survives, and it cannot change a result: the box pruning of kd_nearest from `<` to `<=` only visits more nodes, and those cannot hold a strictly nearer point.

## Step 1 (earlier review defects)

- **sensor_formulas tolerance:** tightened from 2e-6 relative to two f32 ulps, in both the .rs and the .mjs test. The largest measured difference is 1.79e-7 relative (1.5 ulps), in the vignette. The sigmoid response differs by 6.0e-8 and the other filters by 0. A one-ulp tolerance fails.
- **optix-camera.csv:** two fresh regenerations here are identical to each other. Both differ from the committed CSV in the same 119 of 10,049 rows, all `r` rows. The largest difference is 8.1e-6 absolute (4.4e-5 relative), printed values such as 0.27134603 against 0.271346. This points to a toolchain difference (GCC 13.3, glibc libm, Release -O3), not to nondeterminism. The CSV was not edited. The Rust tolerance COLOR = 1e-4 covers both.
- **Not done:**
  - the WebGPU denoiser in the browser
  - the heterogeneous volume
  - the medium boundary
  - the mutation run of the camera wrappers
  - a rerun of webgpu-rays.cjs (the camera-gaps lane ran it)

## C++ defects found (C++ sources not edited)

1. **Half-added sensor:** `ChSensorManager.cpp:325` assigns the RNG ordinal, and `:335` pushes the sensor to `m_sensor_list`, before the back-end initializes the filters. A filter that throws therefore leaves a sensor in the list.
   - Input: an access filter pushed in front of the GPS update filter.
   - C++: list size 4, ordinal 3, filter list unlocked.
   - Right result: the manager unchanged.
   - Rust: refuses with the state unchanged; `set_compiled_quirks(true)` gives the C++ state.
2. **Read past the device list:** `ChSensorManager.cpp:362` (also `:422` and `:463`) reads `m_device_list[m_engines.size()]` with no bound check.
   - Input: max engines 2, device list {0}, two rates.
   - C++: reads past the vector.
   - Rust: an empty device list is refused, and a sensor goes to engine 0 when no device entry is left.
3. **Infinite estimate gives one sprite:** `ChOptixEngine.cpp:82` returns 1 for an infinite estimate, but `size_t` max for a finite one at or above it.
   - Input: (5 markers, spacing 1e300, render spacing 1e-30).
   - C++: 1.
   - Expected: saturation, then the sprite limit.
   - The default still reproduces the C++ value. This is not yet split into a documented default plus `compiled_quirks`; it remains open.
4. **Strict plane test:** `Kdtree.cpp:156` searches the far side of a plane only while `fabs(dx) < range`, so a point at exactly the range behind a plane is lost. This table has such cases (extra > 0).
   - Rust: inclusive by default; `nearest_range_with(.., true)` gives the C++ test.
5. **Mismatched delete:** `Kdtree.cpp:98-101` releases a `new kdnode` with `delete[]` when the second allocation fails.
6. **Null read at the end of a list:** `Kdtree.cpp:313`, `kd_res_next` at the end of a list dereferences a null node.
   - Rust: `KdResults::advance` stays at the end.
7. **Wrong default name:** `ChFilterPhysCameraExpsrToDV.h:54` defaults the name to "Vignetting Filter in Phys Camera", a copy of the vignetting filter's name. Rust reproduces it.
8. **Inconsistent messages:** the update filter errors of `ChFilterGPSUpdate.cpp:60` and `ChFilterIMUUpdate.cpp:60,104,175` end with "\n"; the tachometer's does not. Reproduced.
9. **Unchecked rate:** `ChSensor.h:130`, SetUpdateRate accepts 0 and negative rates, which are later divided by. Rust refuses them and keeps the old rate.
10. **Unused fields:** `ChSensorManager.h:291` `m_num_keyframes` and `:310` `m_dynamic_sensor` are never used.

## Defects of this lane's Rust found by the new fixtures (fixed, with tests)

- **graph.rs, Save filter:** ChFilterSave was limited to rendered sensors. C++ accepts its five buffer types on any sensor.
- **graph.rs, update filter messages:** four of the messages lacked the C++ line break.
- **FSI sprite memory:** two scenes of 2^17 sprites took 117 MiB of Wasm memory, because a rebuild keeps the old scene until the new one exists. The limit is now 2^16, and the test rebuilds twice at that limit and reads `memory.buffer.byteLength`.
- **JS wrappers:** they returned 0/1 where they should return booleans. They also spread 2^16 arguments and overflowed the call stack, and refused usage 32 before Wasm could report the C++ error.

These were committed together with the tests that found them. There was no separate failing-test commit, because each fixture was new.

## Reused, removed, new

- **Reused:**
  - `DynamicsManager` and the noise models (the manager owns a DynamicsManager)
  - `Scene::from_system` and the CPU tracer
  - the CUDA/OptiX host headers of src/tests/rust/optix-host
  - the radar DBSCAN tests, which now run on `KdTree`
- **Removed:**
  - the duplicate state fields of `DynamicSensor`, which now holds the shared `Sensor`
  - the private k-d tree inside `radar/dbscan.rs`, replaced by `sensor::kdtree::KdTree`
  - the second `MAX_FILTERS` constant (json.rs re-exports the one in base.rs)
  - the `FILTERS` table of the Wasm file, moved to `FilterKind::NAMED`
  - the second f32 squared distance in `radar/dbscan.rs`, which now uses `kdtree::dist_sq`
- **Renamed:** `sensor::json::FilterKind` became `FilterSpec`, so that the name `FilterKind` is not used twice
- **New:**
  - `sensor::base` (Sensor, Filter, FilterKind, BufferKind)
  - `sensor::graph`
  - `sensor::manager` (SensorManager, RngUsage, make_rng_stream_id)
  - `sensor::fsi_render`
  - `sensor::kdtree`
  - `sensor::utils`
  - `wasm/sensor_manager.rs` and `wasm/sensor_kdtree.rs`
  - `createSensorManager` and `createKdTree` in chrono.mjs
  - four generators, five fixtures and their .rs/.mjs replays

## Audit rows

There are 58 headers in src/chrono_sensor/{., filters, sensors, utils}. Open means any column open, counted with the same rules as check-parity.

| | Open rows | Rows without a Rust item | Entries |
|---|---|---|---|
| Before | 628 | 397 | 1,002 |
| After | 418 | 319 | 1,050 |

- Open rows by folder, before and after: filters 275 → 174, sensors 254 → 215, utils 40 → 5, root 59 → 24.
- `node rust/check-parity.mjs --rows` lists no row of these headers after the last commits. Before them it listed 28 rows whose cited test did not name the item.
- The brief counted 457 rows without a Rust item at the start; the 397 here comes from the README columns.
- The entry count grew because the ChSensorManager audit now lists all 74 declarations.
- These headers are fully closed or closed with n/a reasons: ChSensorManager.h, ChFsiSphRender.h, ChFilter.h, Kdtree.h, Dbscan.h and ChSensorUtils.h. ChSensor.h is closed except GetMostRecentBuffer, which stays open as partial: only dynamic sensors keep buffers.
- 64 rows were closed as handles of a replaced back-end: the CUDA stream, cuRAND state and device buffer members of the 17 filters whose Apply already has a Rust item. Each row names that item. Filters whose Apply is not ported keep these rows open.

## What remains

- **Step 3:** the getters of each sensor class (FOV, lens, sizes) in ChCameraSensor.h (22 open), ChPhysCameraSensor.h (49), ChLidarSensor.h (16), ChRadarSensor.h (12), ChDepthCamera.h, ChNormalCamera.h and ChSegmentationCamera.h.
- **Step 4:**
  - the lag queues of ChFilterAccess for the rendered sensors (`GetMostRecentBuffer` of camera, lidar and radar)
  - the Apply rows of the image ops, camera noise, PC-from-depth and radar processing that are not yet named
  - the n/a rows of the CUDA stream, device buffer and NPP members
- **Step 5:** ChFilterVisualize (9 open) and ChFilterVisualizeGuards.h (9 open).
  - No browser page shows sensor buffers yet: color-camera.mjs and its siblings write PPM files. So a browser canvas does not replace the window yet, and these rows cannot name a replacement.
  - The Apply of the GLFW build converts R8 to grey, RGBDHalf4 by ToByte, Semantic by a hash colour, Depth, and so on. Once a canvas display ports these conversions, the Cocoa/GL guard and window rows become n/a.
- **Step 1 items listed above.**
- **C++ defect 3:** the documented default plus `compiled_quirks` split is still to do.
- **Not started:** the lidar getters of ChLidarSensor.h (GetHFOV, the elevation limits, GetMaxDistance, GetClipNear). These need public getters on `lidar::Lidar` and a C++ replay.
- **Commit split:** the ChSensorManager, ChSensor, ChFilter and ChFsiSphRender work is one commit, as are the k-d tree and the enum names, instead of one commit per class.

## Gates

- **Native and Wasm source:** `rust/src` has not changed since `f7eabac3`. On that tree these passed:
  - `cargo clippy --locked --all-targets -- -D warnings`
  - `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings`
  - `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps`
  - `cargo build --locked --release --target wasm32-unknown-unknown`
  - `node rust/web/test.mjs`
  - `node rust/tests/boundary_fuzz.mjs`: 0 defects
  - `bash rust/check-portable.sh`
- **Tests:** the commits after `f7eabac3` change only tests and audits.
  - `cargo clippy --all-targets` passed again after them.
  - These native tests pass on `3588f5de`: `--lib sensor::` and `radar::`; `--test sensor_manager`, `fsi_sph_render`, `sensor_graph`, `sensor_kdtree`, `sensor_formulas`, `sensor_dynamics`, `sensor_json`, `radar_process`.
  - The Wasm replays of the same eight tables pass. `sensor_manager.mjs` now also fills the pending pool (4,064 sensors) and the filter name budget (7,981 names of 4,096 bytes), goes one past each, and keeps Wasm memory under 96 MiB.
- **Format and parity:** `rustfmt --edition 2021` on lib.rs and the changed tests, and `node rust/check-parity.mjs`, both pass on `3588f5de`.

None were left unrun or failing.
