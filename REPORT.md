# Lane report: sensor-rest

Branch `rust-sensor-rest`, last pushed commit `404ecb8a`, which is also the head of pull request #331. This replaces the report of `3588f5de`. The review report on that commit stays valid for the earlier work.

**Not reviewed yet:** the five commits after `fe6e083d` were pushed to an open pull request: `563fca1d`, `7af84043`, `33cd0832` (merge of the remote head), `83f9896a`, `404ecb8a`.

## Ported since the last report

| Class | Fixture (generator) | Samples | Largest error, native | Largest error, Wasm |
|---|---|---|---|---|
| Constructors, setters and getters of ChCameraSensor, ChPhysCameraSensor, ChDepthCamera, ChNormalCamera, ChSegmentationCamera, ChLidarSensor, ChRadarSensor, ChVulkanCameraSensor | sensor-settings.csv (sensor-graph.sh) | 100 states | 0; tolerance of 2 f32 epsilons for the intrinsic matrix and the field of view of the physics-based camera | 0; same tolerance for that field of view, the matrix is not compared here |
| ChFilterAccess of the eleven ray-traced buffer types | sensor-access.csv (sensor-graph.sh) | 737 reads | 0 | 0 |
| ChFilterImageOps (both back-ends) and the image of ChFilterVisualize | sensor-image-ops.csv (sensor-image-ops.sh) | 196 images | 0 | 0 |

All five tables of the two generators regenerate byte for byte.

- `RenderedSensor::with_settings` and `set`; JavaScript `raySensor`.
- `SensorManager::deliver` and `most_recent_frame` on `LagQueue`, which replaces the private queue of the dynamic sensors; JavaScript `manager.deliver` and `mostRecentBuffer`, 48 MiB for all queues.
- `sensor::convert`; JavaScript `view` and `drawSensorImage`, a canvas in place of the GLFW window, checked in Chromium by `runtime-browser.cjs`.
- `inverse_radial` now follows the term order of CalcInvRadialModel, so its f32 values equal the compiled ones.

## Audit rows (58 headers of src/chrono_sensor, its filters, sensors and utils)

Open: 628 at the start of the lane, 413 after the review, 41 now (filters 34, sensors 4, utils 1, root 2).

## C++ defects found since the last report (sources not edited)

1. `ChFilterAccess.cpp:284-440` (OptiX build): Apply never copies `Beam_return_count`, `Dual_return`, `invalid_returns` or the clusters into the queue, so GetBuffer returns zeros. A dual lidar scan is copied by width times height elements, half of its data. The default keeps everything; `compiled_quirks` gives the compiled buffer.
2. `image_ops.cu`, cuda_RGBDhalf4_to_uchar: the gray depth image takes its range over all four channels, colors included. The default takes the depth alone; `compiled_quirks` gives the compiled image.

## What remains

- **Filters:** the point cloud windows (ChFilterVisualizePointCloud, ChFilterRadarVisualizeCluster, ChFilterRadarXYZVisualize), a JavaScript wrapper for ChFilterRadarXYZReturn and the file name of the save filters, eight default filter names without a C++ comparison, private angles and counters.
- **ChFilterImageResize on OptiX:** the linear resize is in the closed NPP library, so only the nearest pixel version of the other back-ends is ported.
- **Step 1:** the WebGPU denoiser in the browser, the heterogeneous volume, the medium boundary, the mutation run of the camera wrappers, a rerun of webgpu-rays.cjs.
- `compiled_quirks` for SetUpdateRate, which refuses a rate that is not positive.
- Outside the 58 headers: 37 rows in cuda, 50 in optix, 22 in metal, 1 in vulkan.

## Gates

On the content of `404ecb8a`:

- **Passed:** clippy native (all targets) and wasm32, cargo doc, cargo fmt, check-parity, all library tests (2,006), 18 sensor, lidar, radar and camera test files, 16 Wasm replays, web/test.mjs, boundary_fuzz (0 defects), runtime-browser.cjs.
- **Not run:** the rest of the integration tests on the merged tree, check-portable.sh, package.sh to its end (it began a rebuild and was stopped; the browser test used the tested Wasm file), mutation runs of the new code.
