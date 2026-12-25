READY: 9cb05a77972d8f4d509c5d685df8d0743e994f09

# Review of the lane sensor-rest2 (src/chrono_sensor)

Branch `rust-sensor-rest2`, with `origin/main` merged. The author ended at `cfdae858`.
Open audit rows of `src/chrono_sensor`: 151 before, 3 after. The 151 rows are now 113 closed and 38 "n/a". In `ChMetalRTScene.h`, nine rows that main had as "n/a" had a false reason: six are closed now, and three are open. The area reads "Partial P1".

## Changed after the first version of this report

The first version said `READY: 1e37945e` and "0 open rows". The text of pull request 386 has this old state. Two sentences in it are wrong now; PR.md of this branch has the right ones:

- "Now it has none": three rows are open, the depth of field of `ChMetalRTScene.h`, and the area reads "Partial P1" (commit 3a00647c).
- The entry "The thin lens of SetDepthOfField" under "Not ported" must say that its rows are open.

The head of pull request 386 (`a12dd134`) contains `9cb05a77`. `check-parity.mjs` passes there with the three open rows, and the merge changed no file of the sensor, the rays, the cameras or `rust/gpu`. I did not run the whole gate on `a12dd134`.

## Defects that I repaired

| Place | Input | Wrong | Right | Commit |
| --- | --- | --- | --- | --- |
| `rust/src/sensor/formulas.rs` `missing()` | CUDA formulas, first and dual return, a hit at the range 0 with the intensity 0.5 | 1e10 m, as for no return | 0 m | 2dd83ddf |
| `rust/src/image/filter.rs` `downsample_u16` | white 16-bit image, factor 257 | no way to get the compiled result of 508 | default 65535, `compiled_quirks` 508 | d1f0a25f |
| `rust/audits/ChOptixEngine.h.tsv` `nvdbVisualization()`, `ChOptixGeometry.h.tsv` `AddNVDBVolume()` | - | closed by `Volume`, which is only a body with a box | "n/a": does not compile and no ray reaches it, both with file and line | b59a4f50 |
| `rust/audits/ChMetalRTShaderMSL.h.tsv` `cameraPost()` | exposure 2, vignette 0.5 | "n/a": "physical.rs Exposure and vignette do it". They do not: that vignette is the fourth power of a cosine and that exposure is a time | ported: `camera::ScenePost`, `scenePost`, `metal-post.csv` | 1e37945e |
| `rust/audits/ChMetalRTScene.h.tsv`, six rows of the exposure, the vignette and the sensor noise | - | "n/a" with the same false text (the rows are from main) | closed by `ScenePost` | 1e37945e |
| `rust/audits/ChMetalRTShaderMSL.h.tsv`, the other 16 rows | - | no name of the OptiX function; `camRayDir()` and `skycol()` said that the port does the same | each row names the OptiX function with its line and the Rust item; the two differences are stated | b59a4f50, 1e37945e |
| `rust/audits/ChMetalRTScene.h.tsv` `SetDepthOfField()`, `GetApertureRadius()`, `GetFocalDist()` | an aperture above 0 | "n/a": "physical.rs Defocus applies it" (rows from main). It blurs a finished image; the shader moves the ray origin on a lens (ChMetalRTShaderMSL.h:619) | open | 3a00647c |
| `rust/PARITY.md`, row `chrono_sensor` | - | my second merge of main took the old "Partial" row | the row of the lane, now with the three open rows | b59a4f50 |

Each code repair had its failing test first. `cameraPost()` is new code, so its test is the table of the compiled shader.

## Faults that I planted

69 faults in a scratch copy, one at a time, in the functions of the lane and in the new `ScenePost`. The WGSL fault is extra.

- 64 were found by the tests of the author or by the first form of my tests.
- Four were found by no test. I added a check for each and saw it fail:
  - `clear_fsi_sph_systems` that removes one source of two: `rust/tests/fsi_sph_render.rs`.
  - `Setting::Radial` that does not reach the traced physics-based camera: `rust/tests/sensor_settings.rs`.
  - The limit at zero of the vignette with a negative color, and the tail of the noise: `rust/tests/metal_post.rs`.
- One is still found by no test because it changes nothing: the first `shrink_to_fit` in `SensorFrame::new` (`for_access` shrinks again).
- WGSL: the light of one channel times 1 + 1/255 in `rays.wgsl` (`image[word] += share.x`): 29020 of 33648 pixels fail and two of the three tests of `rust/gpu/tests/camera.rs` fail. The color bound is 1e-4, so one color step of 1/255 is 39 times the bound.
- In WebAssembly, the faults 22, 24 and 26 of the first series pass the `.mjs` replays. The `.rs` tests find them.

## Sample of the closed rows

Seed 20261225, Python `random.sample` of 40 from the 110 closed rows at `b59a4f50` whose row on main is open, in the order of the files and of their rows. Every file, Rust item and JavaScript item exists.

| Folder | Rows in the sample | Failing rows |
| --- | --- | --- |
| `chrono_sensor` | 1 | 0 |
| `cuda` | 11 | 0 |
| `filters` | 8 | 0 |
| `metal` | 4 | 0 |
| `optix` | 12 | 0 |
| `optix/shaders`, `sensors`, `utils`, `vulkan` | 1 each | 0 |

I broke the item behind these 18 rows, and a test of the row failed each time (number of the row in the sample, item, fault):
2 `clip` 1, 2; 3 `fpn_seed` 52; 4 `Lighting::epsilon` 39; 7 `VolumeShape::from_archive` 24; 8 `rgba_tensor` 40; 13 and 30 `fog_scattering_from_distance` 18; 14 `schlick_phase` 21; 17 `Mesh::deformed` 23; 18 `Scene::deform` 22; 22 `CloudWindow::draw` 13 to 17; 24 `rgba8` 54; 25 environment intensity 51; 32 `Formulas::rgba16` 42; 33 `Radar::v_fov` 53; 34 `normal_rgba` 50; 35 `rgbd_image` 41; 37 `VolumeShape` 25.
For the other 22 rows I checked only that the items and the tests exist.
Two faults outside the sample passed all tests, see above: `clear_fsi_sph_systems` and the lens after `Setting::Radial`. Both have a test now. The false rows for NanoVDB, `cameraPost()` and the depth of field came from the reading of the code.

## Tables

I made each table again with my own reference build. Equal byte for byte: sensor-cuda, sensor-scene, sensor-nvdb-shape.txt, sensor-defaults, sensor-window, sensor-graph, sensor-names, sensor-settings, sensor-access, sensor-image-ops, sensor-save, sensor-save-paths, optix-integrators, optix-epsilon, optix-volume, optix-phase.
`optix-camera.csv` differs in 119 of 10049 rows in the last digits, largest difference 8.1e-6. The lane does not change this file, and the unedited generator gives the same 119 rows. I did not write a new file.

## Bounds

- Lidar noise: 1.41e-4 relative, 0.26 of its bound. The C++ takes `acos` of a rounded quotient near 1; four roundings of 2^-24 there become the square root of their size. This is right for `float`.
- SchlickPhase: 8.9e-7 relative at k = 0.99, 0.29 of its bound. `1 - k*k` and `1 - k*VdL` lose digits near 1; the bound counts these terms. This is right for `float`.
- `scenePost`: 0 without noise and 1.5e-8 with noise; the bounds are 6.0e-8 and 1.8e-7.

## GPU against the CPU

Mesa lavapipe with `CHRONO_GPU_REQUIRED=1`. `rays`: 7 tests pass, 739008 rays in four comparisons, 6 of them at an edge, no other difference. `camera`: 3 tests pass, 33648 pixels, none outside the bound.

## Limits in WebAssembly

Measured on the module of the last gate. No export trapped, and no call reached 96 MiB. Repeated calls do not grow the memory. The largest accepted size and one above it:

| Export | Largest accepted | Peak | One above |
| --- | --- | --- | --- |
| `image_scan` | 2^21 points | 83 MiB | refused |
| `image_cloud` | 2^21 points | 67 MiB | refused |
| `image_sample`, all modes with the new mode 5 | 2^21 pixels | 67 MiB | refused |
| `image_view` | 2^21 pixels, two images of 2^20 | 83 MiB | refused |
| `image_convert`, `image_resize` | 2^21 pixels | 67 MiB | refused |
| `camera_scene_post` | 2^21 pixels | 34.4 MiB | refused |
| sensor frames (`manager_deliver`) | 44 MiB | below 96 MiB, in `sensor_access.mjs` | refused |
| `rays_deform` | 65536 vertices | 23.8 MiB (measured by the author) | refused in `sensor_scene.mjs` |
| sprite list | 4096 | - | refused, the list stays |

Values that are not finite, sizes of 0 and of 2^32 - 1, bad volumes and bad radar windows are refused.

## C++ defects, each read by me in the C++ text

1. `cuda/image_ops.cu:233`: the weights of the blur do not have the sum one. `:241`: it blurs in place. Input: a gray image of 100 with the factor 1.
2. `cuda/image_ops.cu:580`: 32-bit sum. Input: a white image, factor 257.
3. `cuda/image_ops.cu:523`: the range of all four channels. Input: distances from 2 to 4 m with colors of 0.5. `:501`: 0 / 0 for an image with one value.
4. `cuda/radarprocess.cuh:4`, `:22`: no definition.
5. `ChFilterLidarReduce.cpp:195-215`: LAST_RETURN gives the mean with OptiX.
6. `ChFilterSave.cpp:115`, `:364`: `ChangeDataPath("new")` writes `newframe_1.png`.
7. `ChFilterSave.cpp:338-355`: the path `/data/run` makes `data/run` below the working directory; the file name keeps `/data/run/`, so a directory that does not exist stays missing. `ChFilterSavePtCloud.cpp:40-60` does the same, and makes a directory from a file prefix.
8. `ChFilterPhysCameraExpsrToDV.h:54`: the default name of the vignetting filter.
9. `ChOptixPipeline.cpp:1205-1231`: a mesh with the same triangles and more vertices writes past the device buffer.
10. `ChOptixScene.h:277`: `GetSprite(n)` with n sprites reads outside the list.
11. `camera_volumetric_shader.cuh:80`, `:81`, `:113`: names that do not exist.
12. `ChSensorManager.h:291`: `m_num_keyframes` has no use.
13. New: `ChOptixGeometry.cpp:276-299`: `AddNVDBVolume` stores its structure in `m_box_gas_id`; later boxes take it. No build reaches it.
14. New: `ChMetalRTShaderMSL.h:97`: the RADIAL lens multiplies by the polynomial, `camera_raygen.cu:84-90` by its inverse. The port gives the OptiX result.
15. New: `ChMetalRTShaderMSL.h:109-117`: the environment image as background is linear, `miss.cu` decodes it with 2.2. The port gives the OptiX result.

For 1, 2, 3, 5 and 6 the default is the documented result, an option gives the compiled one, and a test shows both. The last return uses `formulas: "cuda"` for this.

## Claims of the author that were wrong

- C++ defect 9 of the author (`ChFilterRadarXYZVisualize.cpp:131`, `ChFilterRadarVisualizeCluster.cpp:124`: "a device buffer, invalid address") is not a defect. The radar filters allocate this buffer with `cudaHostAlloc` (`ChFilterRadarProcess.cpp:182`, `ChFilterRadarXYZReturn.cpp:56`, `CudaMallocHelper.h:58-63`), which the host can read.
- C++ defect 7 of the author: the filter makes `data/run/` but does not use it for the files.
- "Two rows count as ported and are narrower than their C++": such rows are not ported.
- The reason of `cameraPost()`, `camRayDir()` and `skycol()`, see above.

## Not ported

- The body of CameraVolumetricShader with its locals, `nvdbVisualization`, `AddNVDBVolume`; `m_num_keyframes`; the two radar functions without a definition; the network of the OptiX denoiser; handles of OptiX and CUDA; 16 Metal functions with an OptiX counterpart.
- The random numbers of cuRAND.

## Rows that stay open

- `src/chrono_sensor/metal`: 3, all in `ChMetalRTScene.h`: `SetDepthOfField()`, `GetApertureRadius()`, `GetFocalDist()`. They wait for a thin lens in `ColorCamera`: an aperture and a focal distance on the CPU, in `rays.wgsl` and in `raySensors`, with a table of the ray start of `computeMain`.
- The other nine folders: 0.

## For the lead

- The three rows of the depth of field were accepted as "n/a" on main. I opened them by the rule of 2026-12-25 07:35. No code waits for this: if you accept the old reason, change the rows back.
- The audit of `ChMetalRTShaderMSL.h` has no row for `kernel void computeMain` (:376). The list of entries on main does not have it.

## Defects for other lanes

None found. No open branch has a second implementation of the code of this lane; the shared files are `boundary_fuzz.mjs`, `chrono.mjs`, `check-parity.mjs` and `regen-map.tsv`.

## Last gate

On Linux at `9cb05a77`, which contains `origin/main` at `fedce4d00b`. Later merges of main are not in this gate.

| Step | Result |
| --- | --- |
| `cargo fmt --check`, `cargo doc -D warnings`, `clippy --all-targets`, `clippy` for wasm32 | exit 0 each |
| Whole native suite | 1084 test programs, 6741 tests passed, 0 failed; documentation tests: 5 passed, 1 ignored |
| `package.sh --runtime`, parity, `runtime.mjs`, `web/test.mjs`, the self test of the fuzz | exit 0 each |
| Suites of `check-wasm.sh` | 973 replays, 0 failed |
| Step "Prepare standalone package" with the checkpoint and grains exchange | 206 commands. `resume.mjs` failed at first, because `target/replay.bin` of an earlier run was there and the script does not overwrite it. After I removed the file, it and its comparison passed; 0 failed |
| `check-portable.sh` | exit 0 |
| `rust/gpu`: `shaders.mjs`, fmt, doc, clippy, tests on lavapipe | exit 0, 67 tests passed |
| Chromium with SwiftShader: webgpu-rays, runtime-browser, irrlicht-window, viewer, webgpu, render-gpu, controls | exit 0 each; 39900 rays and 6144 color pixels, 0 at an edge |

How this differs from the literal order: `cargo test --no-run` built the programs, and I ran all of them three at a time with the working directory that cargo uses, in place of `cargo test --no-fail-fast`, which runs one at a time. The replays ran two at a time with the commands of `check-wasm.sh` in place of the script. The steps ran side by side, not one after the other. I did not clear `target/debug/incremental`; the build ran with `CARGO_INCREMENTAL=0`, which does not use it. `wheeled_sync` and `vehicle_cosim_wheeled`, known failures in LEAD.md, pass here.

## What I did not read or run

- The four commits of issue 360: I read their code as it is now, not each commit.
- `ChFilterSave.cpp`, `ChFilterAccess.cpp` and `ChOptixGeometry.cpp`: only the parts that the lane ports.
- The C++ of the closed rows outside the sample and outside the functions with a planted fault.
- No C++ with CUDA, OptiX or Metal hardware ran. All tables come from source text compiled for the host.
- Not run: the jobs of `rust/net` with `net-browser.cjs`, sph-webgpu and scm-webgpu, the .NET step, macOS, Windows, and a GPU that is not a software driver.
