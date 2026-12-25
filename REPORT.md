READY: cfdae858aa17cdff785a56817c88cff85b3ec346

# Lane sensor-rest2: src/chrono_sensor

Branch `rust-sensor-rest2`. Open audit rows of `src/chrono_sensor`: **151 in 46 headers before, 0 after** (1612 entries).
114 rows name a Rust item, a JavaScript item and a test; 37 rows are "n/a" with a reason. The area reads Complete.

## Ported, with fixture and largest error

| C++ | Rust, JavaScript | Fixture (rows) | Native | Wasm |
| --- | --- | --- | --- | --- |
| Raw buffer kernels of cuda/ (lidar clip, reduce, noise, point cloud, radar, blur, 16-bit average) | `sensor::scan`, `image::filter`; `createImageFilters` | sensor-cuda (216) | 1.41e-4 relative for the lidar noise (bound derived in sensor_cuda.rs), at most 2.7e-7 for the others | 1.41e-4 |
| Point cloud windows of three Visualize filters | `sensor::window`; `createSensorManager` | sensor-window (219) | 0 | below 1e-12 |
| Paths of the save filters, ChangeDataPath | `FrameFiles`; `createFrameFiles` | sensor-save-paths (11) | equal | equal |
| Default names of the filter constructors | `FilterKind::default_name`; `defaultName` | sensor-defaults (51) | equal | equal |
| Fog distance (ChOptixScene, ChMetalRTScene), sprite list, UpdateDeformableMeshes, ChNVDBVolume, ChNVDBShape | `Lighting::fog_scattering_from_distance`, `SensorManager::sprites`, `Scene::deform`, `sensor::volume`; `fogDistance`, `sprites`, `deformMesh`, `volume`, `volumeShape` | sensor-scene (27), sensor-nvdb-shape.txt | within 1.8e-7 relative (the C++ computes in f32), volumes within 1e-15 | 3.6e-8, volumes 2.2e-16 |
| SchlickPhase | `rays::schlick_phase`; `schlickPhase` | optix-phase (25) | 8.9e-7 relative at k = 0.99 (the C++ computes in f32; bound derived in optix_camera.rs) | within the same bound |
| Material of BSDFType::VDBVOL, whose shader is empty without NanoVDB | `Reflectance::VdbVol` on the CPU and in rays.wgsl; `reflectance: "vdbvol"` | optix-volume (1540 pixels, five images) | 0.136 of the color bound, 0 pixels outside | 0 of 616 pixels outside the bound; WebGPU 0 of 6144 |
| Scene epsilon | `Lighting::epsilon`; `epsilon` | optix-epsilon (936, two images) | 0.198 of the color bound, 0 pixels outside | 0 of 616 pixels outside the bound (both images of ray_camera.mjs) |

WebGPU against the CPU (`rust/tests/webgpu-rays.cjs`, SwiftShader): 39,900 rays with a deformed mesh and 6144 color pixels, 610 of them on a volume, 0 outside the bound. Native GPU (`rust/gpu/tests/camera.rs`, lavapipe): 33,648 pixels, 0 outside.

Repaired in the port, with a test: the memory limits of sensor frames, and the radial coefficients of a physics-based camera, which `raySensor` dropped for another lens. The alpha of a camera image now has one conversion in place of two.

## Rows that are "n/a"

- 17 of ChMetalRTShaderMSL.h (a shader source string) and 3 of ChOptixDenoiser: each names the Rust item that does the work. `Denoiser` is not the network of the OptiX library.
- camera_volumetric_shader.cuh (5: the body of CameraVolumetricShader and its locals) and `m_num_keyframes` (1): by the answers in LEAD.md. SchlickPhase and the VDBVOL material are ported.
- Two rows count as ported and are narrower than their C++: ChOptixEngine.h:164 nvdbVisualization and ChOptixGeometry.h:69 AddNVDBVolume, which exist only with USE_SENSOR_NVDB, map to the bounding box of `Volume`. No ray-traced scene of the port takes a volume.
- The others are payload pointers, kernels without a definition, and declarations of the CUDA random generator.

## Defects of the C++

File, input, and what the C++ does. The default of the port gives the right result; `compiled_quirks` gives the compiled one where the port has that function.

1. cuda/image_ops.cu:233: the blur weights do not sum to one. Factor 1 has one weight of 1.596 in each direction, so a gray image of 100 becomes about 254. :241-242 blur in place, so the result depends on the order of the threads, and an image smaller than the kernel is read outside its rows.
2. cuda/image_ops.cu:580: the 32-bit sum of the RGBA16 average wraps from factor 257 on (257² · 65535 > 2³²), for a white image.
3. cuda/image_ops.cu:523 takes the range of all four channels in place of the distance: distances of 2 to 4 m with colors of 0.5 are scaled from 0.5 to 4. An image with one value divides 0 by 0 at :501 and is white.
4. cuda/radarprocess.cuh:4 and :22: cuda_radar_angles and cuda_radar_pointcloud_from_depth have no definition; a call does not link.
5. ChFilterLidarReduce.cpp:195-215 (CUDA): there is no kernel for the last return. LAST_RETURN gives the mean; the other builds (:228) give the last return.
6. ChFilterSave.cpp:115 and :364: ChangeDataPath("new") adds no separator and writes `newframe_1.png` beside the directory.
7. ChFilterSavePtCloud.cpp:48-53 and ChFilterSave.cpp:338-346 (CUDA): `/data/run/` makes and uses `data/run/` below the working directory, and a file prefix becomes a directory.
8. ChFilterPhysCameraExpsrToDV.h:54: without a name argument the filter has the name of ChFilterPhysCameraVignetting.h:45.
9. ChFilterRadarXYZVisualize.cpp:131-133 and ChFilterRadarVisualizeCluster.cpp:124-127 index the buffer on the host; in the CUDA build it is a device buffer, so any radar with points reads an invalid address.
10. ChOptixPipeline.cpp:1205-1231: only the triangle count is checked. A mesh with the same triangles and one vertex or normal more than at its creation writes past the device buffer. The port refuses it.
11. ChOptixScene.h:277: GetSprite(n) of a list with n sprites reads outside the list. The port returns None.
12. optix/shaders/camera_volumetric_shader.cuh:80, 81, 113 name members and a type that do not exist, so USE_SENSOR_NVDB does not build; ChOptixDefinitions.h:330 `density_grid_ptr` is assigned nowhere; nvdb_vol_intersect.cu:60-112 never reports an intersection.
13. ChSensorManager.h:291: `m_num_keyframes` is never set or read.

Named in the brief as known, not examined again here: ChFilterAccess.cpp:284-440 and the blur of the physics-based camera that reads one row past its buffer. **Not confirmed:** ChNoiseModel.h:118 "uninitialized". Both constructors of ChNoiseRandomWalks (ChNoiseModel.cpp:74 and :92) set every number, and the two vectors start at zero (ChVector3.h:491).

## Reused, removed, new

- Reused: `Scene::set_objects` (refit), `Mesh::build`, `geometry::archive`, `Body::cuboid`, `Lighting`, the `optix-host` build of the generators.
- Removed: the second alpha conversion in `camera/physical.rs`.
- A new file pair optix-volume.csv and optix-phase.csv from optix-camera.sh; its files optix-epsilon.csv and optix-integrators.csv come out byte for byte the same.
- New files: `sensor/scan.rs`, `sensor/window.rs`, `sensor/volume.rs`, their tests and `sensor-cuda.sh`, `sensor-scene.sh`.

## Defects for other lanes

None found.

## Notes for the lead

- optix-camera.csv: the unedited generator gives 119 rows that differ from the recorded file in the last float digits with this compiler. The file is not regenerated.
- An `mjs` replay in a browser needs the release module: the 88 MB debug module closes the page of Chromium.

## Last gate

On Linux, with `origin/main` merged. The conflicts of that merge were in the generated totals only. The native suite, the replays, the packaged commands, clippy and doc ran at a9a1b04e. The READY commit adds one generated file, `rust/web/rays-shader.mjs`; the packages, runtime.mjs, parity, check-portable and all GPU and browser steps ran again with it, and the Wasm module is the same byte for byte.

| Step | Result |
| --- | --- |
| cargo fmt --check, cargo doc, clippy native (all targets) and wasm32 | pass |
| Whole native suite | 1046 test programs, 6497 tests passed, 0 failed; the documentation tests pass |
| package.sh --runtime and the suites of check-wasm.sh | pass: 935 replays, web/test.mjs, runtime.mjs, the fuzz with 0 defects |
| Commands of "Prepare standalone package", with the checkpoint and grains exchange | pass: 199 commands |
| check-portable.sh | pass |
| rust/gpu: shaders.mjs, fmt, doc, clippy, tests on lavapipe | pass: 67 tests |
| Browser steps in Chromium: runtime-browser, irrlicht-window, viewer, webgpu, render-gpu, controls, webgpu-rays, sph-webgpu, scm-webgpu | pass |

The test programs and the replays ran three at a time from the compiled files instead of one by one. `wheeled_sync` and `vehicle_cosim_wheeled`, known failures in LEAD.md, pass here. `deformMesh` with the largest mesh of a body (2^16 vertices and triangles) keeps the Wasm memory at 23.8 MiB.

Two tests of rust/gpu/tests/render.rs (sphere_outline_depth_and_shading, vulkan_perspective_frames_with_depth) fail on the SwiftShader driver and pass on lavapipe, the adapter of rust.yml. This lane changes no code of the renderer.

Not run: the jobs of rust/net and net-browser.cjs, macOS and Windows.
