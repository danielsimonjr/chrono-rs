# GPU kernels from one WGSL source

`chrono_gpu` runs Chrono kernels on native GPUs. It uses `wgpu`, the open-source WebGPU implementation, with Vulkan, Direct3D 12 and Metal. The browser modules in `rust/web` run the same WGSL with WebGPU. CUDA, OptiX and hand-written Vulkan are not necessary.

| Kernel | Shader | Native | Browser | CPU reference |
| --- | --- | --- | --- | --- |
| Rectangular matrix products | `shaders/matrix.wgsl` | `chrono_gpu::matrix::rectangular` | `rust/web/matrix-gpu.mjs` | `chrono_rs::multicore_math::Rectangular` |
| Granular dynamics | `shaders/dem.wgsl` | `chrono_gpu::dem::Dem` | `rust/web/dem-gpu.mjs` | `chrono_rs::dem::Dem` |
| Display scenes | `shaders/render.wgsl` | `chrono_gpu::render::Renderer` | `rust/web/render-gpu.mjs` | `chrono_rs::render::Scene` packs the buffers |
| Ray-traced sensors | `shaders/rays.wgsl` | `chrono_gpu::rays::Tracer` | `rust/web/ray-tracer.mjs` | `chrono_rs::rays::Scene` |
| Color camera denoiser (edge-avoiding à-trous, not the OptiX network) | `shaders/denoise.wgsl` | `chrono_gpu::denoise::denoise` | none (native only); `colorCamera({ denoise })` filters on the CPU in Wasm | `chrono_rs::camera::Denoiser` |
| SPH fluid rates and shifting | `shaders/sph.wgsl` | `chrono_gpu::sph::Sph` | `rust/web/sph-gpu.mjs` | `chrono_rs::sph::cfd`, `chrono_rs::sph::shifting` |
| SPH boundary extrapolation (Adami, Holmes) and kernel support | `shaders/sph.wgsl` | `chrono_gpu::sph::SphBoundary` | `rust/web/sph-gpu.mjs` (`gpuSphBoundary`) | `chrono_rs::sph::boundary` |
| SCM soil contact at hit nodes | `shaders/scm.wgsl` | `chrono_gpu::scm::contact`, `chrono_gpu::scm::step`, `chrono_gpu::scm::step_on` | `rust/web/scm-gpu.mjs` | `chrono_rs::soil::Node::step` |

```rust,no_run
use chrono_gpu::{dem::Dem, Gpu, Options};
use chrono_rs::math::Vec3;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let corner = Vec3::new(1., 1., 1.);
    let mut grains = chrono_rs::dem::Dem::new(
        0.05, 0.1, 10000., 20., -9.81 * Vec3::Z, -corner, corner,
    ).ok_or("invalid solver")?;
    grains.add_particle(Vec3::new(0., 0., -0.95), Vec3::ZERO).ok_or("invalid grain")?;

    let gpu = Gpu::new(Options::default())?;
    let mut grains = Dem::new(&gpu, grains)?;
    grains.run(0.0001, 100)?;
    println!("{:?} N on the floor", grains.state()?.wall_forces()[4]);
    Ok(())
}
```

The crate has its own workspace and lock file. The root workspace has no third-party packages and builds offline. The Rust version must support `wgpu` 31.

## Parts of a kernel

- **Shader:** `shaders/<name>.wgsl` is the only copy that you edit. Rust includes it with `include_str!`. `shaders.mjs` copies it to `rust/web/<name>-shader.mjs`.
- **Host half:** input checks, packing and the update from the readback belong in `chrono_rs`. The browser calls this code through Wasm. For the granular solver see `rust/src/dem/device.rs`.
- **Drivers:** the Rust module and the JavaScript module allocate buffers, record commands and read the result. They contain no solver option, validation rule or layout constant.

## Add a kernel

1. Write `shaders/<name>.wgsl`. Give the source file of the reference algorithm in a comment.
2. Run `node shaders.mjs --write`. Commit the generated module with the shader.
3. Put the host half in `chrono_rs` and add its unit tests there.
4. Add `src/<name>.rs`. Get pipelines from `Gpu::pipeline`, buffers from `Gpu::buffer` and results from `Gpu::read`. `Gpu` returns each validation error as an `Error`.
5. Add the driver in `rust/web`. Import the shader from the generated module.
6. Compare the native result with the CPU in `tests/<name>.rs`. State the tolerance and its reason.
7. Add the browser comparison to a test that the `browser` job of the workflow runs.
8. Add the generated module and the driver to `rust/package.sh`, `rust/tests/runtime.mjs` and `rust/README.md`.

The shader of the display scenes also runs with WebGL2. `tests/glsl.rs` derives
`rust/web/render-glsl.mjs` from it. After a change of the shader, run
`CHRONO_WRITE_GLSL=1 cargo test --test glsl` and commit the result.

### The ray tracer

`rays.wgsl` traces the rays of all sensors. It replaces the hierarchy, the shaders and the payloads of OptiX.

- The entry point of a sensor makes its rays, calls `search` for the nearest hit or for any hit, and calls `surface` for the normal and the material.
- `lidar` makes its rays from a cosine and a sine for each column, row and beam sample. `surfaces` serves the radar and the depth, normal and segmentation cameras. The host writes one direction and one time per ray, so the lens models and the random times run in f64. The image holds the range, the object, the material and the normal, and the host computes the values of the sensor from them.
- `trace`, `legacy` and `path` render colors in passes. `trace` searches the ray of each pixel. The kernel of the integrator shades the surface and makes the next ray: to a light, to another surface or from the lens. The state of the pixels stays in a storage buffer. Its first word counts the complete pixels, and the driver reads this word after each submission of 16 passes.
- The compilers of Direct3D need small kernels. The HLSL compiler copies each function into its callers, and its time grows with about the cube of the code size. The software adapter needs minutes for a loop that keeps many values. Call `search`, `surface`, `aim` and `values` one time in a kernel, and keep the state of a long loop in a buffer.
- WGSL has no recursion, so `legacy` keeps the rays that wait on a stack: first the ray through the surface, then the diffuse ray, and the mirror ray on top. The share of the diffuse ray depends on the light that the mirror ray finds. A ray holds its own copy of the random numbers, as the payload of OptiX does. The table holds the background, the fog, the lens, the lights, and the texels and cumulated luminances of a sky.
- The color camera has its own functions for sine, cosine and arctangent. The accuracy of the built-in functions depends on the GPU.
- A highlight uses the sine between the normal and the half vector. Near the center of the highlight, f32 keeps more digits of the sine than of the cosine.
- The node buffer holds the hierarchy of the objects first, then the hierarchy of each mesh. The first child of an inner node is the next node, and `link` is the second child. A leaf holds `count` items from `link`. Only the nodes of the objects and the object buffer change between two images.
- Positions are relative to the sensor at the start of the exposure. The host computes them in f64. The boxes grow by 10⁻⁶ of the coordinates to cover the rounding of a ray.
- A shape test projects onto the unit ray (sphere, cylinder) or compares signed areas (triangle). An area inside its rounding error counts as zero, so that a ray cannot pass between two faces of a closed mesh.
- WGSL permits an absolute error of 2⁻¹¹ for `sin` and `cos`. The host therefore uploads the cosines and sines of the angles.
- A submission has at most 2¹⁸ rays, because an operating system resets a GPU that does not respond.

## Buffer layout

- WebGPU buffers are little-endian. `f32_to_bytes` and `f32_from_bytes` in `chrono_rs::math` convert them.
- `vec3<f32>` has a size of 12 bytes and an alignment of 16 bytes. Use `vec4<f32>` in storage arrays and put a scalar in the fourth component.
- In a uniform buffer, the stride of an array and the offset of a nested structure are multiples of 16 bytes.
- Buffer sizes and copy offsets are multiples of 4 bytes. The offset of a storage or uniform binding is a multiple of 256 bytes. The present kernels bind whole buffers and pass offsets as parameters.
- An integer in an f32 parameter is exact up to 2²⁴.
- An automatic pipeline layout contains only the bindings that the entry point uses. Bind only these.

## Vulkan lifecycle check

The [Linux workflow](../../.github/workflows/vulkan-lifecycle.yml) pins the lavapipe ICD and records the runner, loader, Mesa, wgpu and ash versions. To run a short check from this directory, use the path printed by `cargo test --locked --lib --no-run` as `TEST_BINARY` and set `VK_DRIVER_FILES` to the lavapipe ICD manifest.

```sh
WGPU_BACKEND=vulkan CHRONO_GPU_ADAPTER=software LP_NUM_THREADS=2 \
  python3 lifecycle.py "$TEST_BINARY" results --controls 4 --runs 20
```

In each fresh process three producers transfer 60 devices in total through bounded channels to three consumers. Each consumer drops its only application handle. The test measures how many release intervals intersect an open inside the mutex. The control takes that mutex for releases too and must produce zero overlaps. These intervals cannot prove when the driver destroys an object.

The full run requests 20 controls and 1,000 transfers in separate processes. The JSONL reports retain failed and excluded attempts. A transfer process with no measured overlap is retried within a fixed budget. A signal counts as a failed process even if the last report is missing. An unavailable adapter, timeout, missing report or invalid count stops that series and fails the job. For zero crashes in `n` valid independent processes, the one-sided 95% upper bound on the per-process crash probability is `1 - 0.05^(1/n)`. This bound applies to the tested configuration only.

### Measured release behavior on lavapipe

[Run 52216124708](https://github.com/danielsimonjr/chrono-rs/actions/runs/52216124708/job/161471012540)
tested [8de6e0363](https://github.com/danielsimonjr/chrono-rs/commit/8de6e03639c1ec019166fc08220048cf08a871a6)
on 28 December 2026. Three producers opened devices under the existing mutex. Three consumers
released the application handles. The [test](src/device/lifecycle.rs) times opens inside the mutex,
excluding the wait for it. Each row below counts fresh processes, with 60 devices per process.

| Release policy | Valid processes | Crashes | Exclusions | Devices opened and released | Releases overlapping an open | One-sided 95% upper bound per process |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Also hold the open mutex during release | 20 | 0 | 0 | 1,200 | 0 | 13.91% |
| Ordinary release | 1,000 | 0 | 0 | 60,000 | 59,000 | 0.2991% |

The [artifact](https://github.com/danielsimonjr/chrono-rs/actions/runs/52216124708/artifacts/18022148165)
contains `control.jsonl`, `transfer.jsonl`, `summary.json` and `versions.txt` while retained by Actions.
Every transfer process recorded 59 overlaps. Every control recorded zero. All attempts exited
successfully, with no missing reports, timeouts or retries. The bounds assume independent processes.
Treating 60 releases in one process as independent trials would understate uncertainty.

The runner used Ubuntu 26.04.1 x86-64 image `20261214.36.1`, Rust 1.100.0, wgpu 31.0.1,
ash 0.38.0+1.3.281, libvulkan1 1.4.341.0-1 at `/usr/lib/x86_64-linux-gnu/libvulkan.so.1`
and Mesa 26.2.4-1ubuntu1~26.04.1 with LLVM 22.1.2. The ICD was
`/usr/share/vulkan/icd.d/lvp_icd.json`. The workflow used two lavapipe threads with `WGPU_DEBUG` unset.

**Decision for [#367](https://github.com/danielsimonjr/chrono-rs/issues/367).** Keep serialized opens.
The original crashes occurred with concurrent opens, a different experiment. These release
measurements give no evidence for adding a destructor lock. Application handles can outlive the
producer, and retained resources can delay driver teardown. Repeat the test if a release crash is
observed or the loader changes. Hardware Vulkan devices remain unmeasured.

[Loader report 2018](https://github.com/KhronosGroup/Vulkan-Loader/issues/2018) describes a related
`vkGetDeviceProcAddr` stack. The reporter withdrew it after checking the source revision.
The report does not establish a cause or a minimum safe loader version for Chrono.

## Guaranteed limits

The device always gets the default WebGPU limits, also when the adapter has more. A kernel that runs here thus fits each browser with a core WebGPU adapter.

Threads can call `Gpu::new` at the same time. The crate serializes opens after a [crash in vkGetDeviceProcAddr](https://github.com/danielsimonjr/chrono-rs/issues/367) during concurrent device creation. This mutex covers calls through this crate. It does not protect other Vulkan clients, independently retained resources or final destruction inside the driver.

| Limit | Value |
| --- | ---: |
| Bind groups | 4 |
| Storage buffers per shader stage | 8 |
| Uniform buffers per shader stage | 12 |
| Storage buffer binding | 128 MiB |
| Uniform buffer binding | 64 KiB |
| Buffer | 256 MiB |
| Workgroup storage | 16 KiB |
| Invocations per workgroup | 256 |
| Workgroup size in X and Y | 256 |
| Workgroup size in Z | 64 |
| Workgroups per dimension | 65,535 |

WebGPU compatibility mode permits less: 128 invocations per workgroup and 16 KiB per uniform binding.

An operating system can reset a GPU that works on one submission for some seconds. Divide long work into several submissions. `Layout::chunk` sets this division for the granular solver.

Direct3D 12 can compile through FXC. FXC rejects a write to a local vector through a variable index. Write the whole vector as an alternative.

## Tests

Run the native tests in this directory:

```sh
node shaders.mjs
cargo test --locked -- --nocapture
```

| Variable | Values |
| --- | --- |
| `CHRONO_GPU_ADAPTER` | `any`, `low-power`, `high-performance` or `software` |
| `WGPU_BACKEND` | `vulkan`, `dx12` or `metal` |
| `CHRONO_GPU_REQUIRED` | `1` makes a missing adapter a failure |

A test prints a reason and skips only when no adapter exists. The `gpu` job of the workflow sets `CHRONO_GPU_REQUIRED=1`. It uses Mesa lavapipe on Linux, WARP on Windows and Metal on macOS. A software adapter needs no window, display server or GPU.

Run the browser comparison from the root of the repository with Playwright and Chromium:

```sh
node rust/tests/webgpu.cjs dist
node rust/tests/webgpu-rays.cjs dist
```

They use SwiftShader. Set `HARDWARE=1` to use the GPU. `node rust/gpu/tests/dem-browser.cjs dist` records the browser results that the native tests compare in `tests/dem-browser.csv`.

## Precision and determinism

- The kernels calculate in f32. Compare them with the f64 reference through a tolerance, never through equal bits.
- WGSL rounds `+`, `-` and `*` correctly. Division has an error of up to 2.5 units in the last place. The accuracy of `sqrt` and other functions is also limited.
- A compiler can reorder or fuse operations. Two adapters, two drivers or two backends can thus give different last bits. Contact dynamics increases such differences with time.
- A device can flush subnormal numbers to zero. Reject positive inputs below the smallest normal f32.
- A shader can assume that no overflow, infinity or NaN occurs. A check in the shader is not sufficient. Check the readback on the host.
- The order of invocations is not specified. Do not add floats from several invocations through shared memory. The granular solver returns the load of each grain, and the host adds the loads in a fixed order in f64.
- The granular broadphase fills its hash grid with atomic counters, so the order of the grains inside a cell varies. Each grain sorts its partners by index before it adds their forces, which keeps the sum independent of that order.
- Equal input on one adapter with one driver normally gives equal bits, but WebGPU does not guarantee it.
