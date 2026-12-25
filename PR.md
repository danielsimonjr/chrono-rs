# Port the remaining classes and shaders of Chrono::Sensor to Rust

This change ports the open items of `src/chrono_sensor`. The audit had 151 open rows in this folder. 113 of them now name a Rust item, a JavaScript item and a test, and 38 are "n/a" with a reason. In `ChMetalRTScene.h`, six more rows change from "n/a" to ported, and three rows change from "n/a" to open: the depth of field with a thin lens. The area stays partial for these three rows.

## Parts

| Part | Rust and JavaScript | Reference table (rows) | Largest error |
| --- | --- | --- | --- |
| Filters of `cuda/` for the lidar, the radar and the camera images | `sensor::scan`, `image::filter`; `createImageFilters` | sensor-cuda (216) | 1.41e-4 relative for the lidar noise, 2.7e-7 for the others |
| Image conversions of `ChFilterImageOps` | `sensor::convert`; `createImageFilters` | sensor-image-ops (295) | equal, or within the bound of each operation in the test |
| Windows of the three point cloud filters | `sensor::window`; `createSensorManager` | sensor-window (219) | 0 in Rust, below 1e-12 in WebAssembly |
| File names of the save filters | `sensor::FrameFiles`; `createFrameFiles` | sensor-save-paths (11) | equal |
| Default names of the filters | `FilterKind::default_name`; `defaultName` | sensor-defaults (51) | equal |
| Fog distance, sprite list, deformable meshes, NanoVDB volume body | `Lighting`, `SensorManager::sprites`, `Scene::deform`, `sensor::volume`; `fogDistance`, `sprites`, `deformMesh`, `volume` | sensor-scene (27), sensor-nvdb-shape.txt | 1.8e-7 relative, 1e-15 for the volumes |
| Phase function of a medium | `rays::schlick_phase`; `schlickPhase` | optix-phase (25) | 8.9e-7 relative |
| Material of the type VDBVOL, on the CPU and in WebGPU | `Reflectance::VdbVol`; `reflectance: "vdbvol"` | optix-volume (2185) | 0.136 of the color bound, no pixel outside it |
| Scene epsilon | `Lighting::epsilon`; `epsilon` | optix-epsilon (936) | 0.198 of the color bound, no pixel outside it |
| Exposure, vignette and noise of a scene of the Metal back-end | `camera::ScenePost`; `scenePost` | metal-post (18) | 0 without noise, 1.5e-8 with noise |

The generators compile the C++, CUDA and Metal source text of the repository for the host.

## Where the port differs from the C++ code

- The blur uses weights with the sum one and reads the original image. `compiled_quirks` gives the compiled weights.
- The 16-bit average keeps its mean for blocks of 257 pixels and more. `compiled_quirks` gives the 32-bit sum of the kernel.
- The depth image takes its range from the distance. `compiled_quirks` takes the four channels.
- The last return of a lidar gives the last return. The option `formulas: "cuda"` gives the mean, as the CUDA filter does.
- `ChangeDataPath` adds the separator. `compiled_quirks` gives the compiled names.
- A mesh with another count of vertices than at its creation is refused.
- The random numbers are not those of cuRAND. The statistics are the same.
- The f64 calculations of the port agree with the f32 calculations of the C++ within the bounds in the tests.

## C++ defects

1. `cuda/image_ops.cu:233`: the weights of the blur do not have the sum one. `:241`: the blur reads pixels that other threads have changed.
2. `cuda/image_ops.cu:580`: a 32-bit sum overflows for a white image from the factor 257.
3. `cuda/image_ops.cu:523`: the range of a depth image includes the color channels. `:501`: an image with one value divides 0 by 0.
4. `cuda/radarprocess.cuh:4` and `:22`: two declared functions have no definition.
5. `filters/ChFilterLidarReduce.cpp:195-215`: the last return gives the mean in the OptiX build.
6. `filters/ChFilterSave.cpp:115` and `:364`: `ChangeDataPath("new")` writes `newframe_1.png`.
7. `filters/ChFilterPhysCameraExpsrToDV.h:54`: the default name is the name of the vignetting filter.
8. `optix/ChOptixPipeline.cpp:1205-1231`: a mesh with more vertices than at its creation writes past a device buffer.
9. `optix/ChOptixScene.h:277`: `GetSprite(n)` does not check the index.
10. `optix/shaders/camera_volumetric_shader.cuh:80`, `:81` and `:113`: the code with NanoVDB uses names that do not exist.
11. `optix/ChOptixGeometry.cpp:276`: `AddNVDBVolume` stores its structure in the handle of the boxes.
12. `ChSensorManager.h:291`: a private field without a use.
13. `metal/shaders/ChMetalRTShaderMSL.h:97` and `:109-117`: the RADIAL lens and the environment image differ from the OptiX renderer. The port gives the OptiX result.

## Not ported

- The body of `CameraVolumetricShader`, `nvdbVisualization` and `AddNVDBVolume`: this code does not compile, and no ray reaches it.
- The network of the OptiX denoiser. The port has its own filter.
- Two CUDA functions without a definition, and `m_num_keyframes`.
- The Metal functions that have an OptiX function of the same purpose. The rows name both.
- The thin lens of `ChMetalRTScene::SetDepthOfField`. Its three rows are open. The port has only the blur filter of the physics-based camera.

junior chain run: no. Independent review with a fresh context instead.
