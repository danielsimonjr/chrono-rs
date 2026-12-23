# Chrono in Rust and WebAssembly

This experimental port runs the same Rust simulation on native platforms and in a browser or Node.js. It builds without third-party Rust dependencies, CUDA, CMake, a C++ compiler or a JavaScript build step. Existing CMake builds and bindings are unchanged.

See [distribution licenses](LICENSES.md) for the terms that apply to individual components. The application package includes the covered Rust QR source and notices in LICENSE.

See [port progress](PARITY.md#port-progress) for the developer inventory, paired C++ reference data and outstanding comparisons.

## Build and verify

To get just the Rust workspace, examples and data, download the `chrono-rust-source` artifact from the [Rust and WebAssembly workflow](https://github.com/danielsimonjr/chrono_rs/actions/workflows/rust.yml). Unzip the artifact, extract `chrono-rust-src.tar.gz` and enter `chrono-rs`. From the root of a full Git checkout, `sh rust/package-source.sh > chrono-rust-src.tar.gz` creates this archive from the current commit. Choose `chrono-wasm-runtime` for the [JavaScript API](#javascript-users) alone or `chrono-wasm` for the API with the browser viewer, examples and sample data.

On Linux, run `sh rust/check-portable.sh` after installing the Wasm target to check the standalone build. It copies the Rust library, embedded assets and JavaScript entry points into a temporary directory. Cargo builds both targets offline with an empty cache and C++, CMake and CUDA tools disabled. It checks native runtime dependencies with `readelf`, verifies the Wasm import list and checks a falling sphere, a color camera, deformable terrain, height maps, periodic flow, adaptive stepping, consistent gradients and Laplacians, density correction, particle diagnostics, particle shifting, fluid stabilization, granular attraction, moving planes, curved boundaries and triangle meshes in Node.js. This check uses GNU core utilities, binutils and the normal Rust host linker.

`rust-toolchain.toml` sets the Rust version, its components and the WebAssembly target for every machine and for CI. rustup installs that version at the first build.

From the repository root, with Rust installed through rustup and Node.js 20 or newer available, run

```sh
rustup target add wasm32-unknown-unknown
cargo test --locked
sh rust/package.sh --runtime
sh rust/check-wasm.sh dist-runtime
cargo doc --no-deps
```

The Wasm checks run the runtime smoke test and the JavaScript suites against the module in the specified package. This works with a custom `CARGO_TARGET_DIR`. To run one suite, pass that module directly, for example `node rust/tests/scm_bulldozing.mjs dist-runtime/chrono_rs.wasm`.

`rust/tests/boundary_fuzz.mjs` calls every export of the module with hostile arguments (NaN, infinities, `-0`, negative and huge integers, indices past the end, empty and very long text) after a valid scene exists. It reports a trap, a call that does not return, memory growth above a limit, a body state that becomes non-finite, and a call that reports a rejection but changes the checkpointed state. Each report names the seed and the smallest call list that reproduces it. A debug build keeps the function names, so the first frames name the Rust function. The default run uses fixed seeds and ends in under 60 seconds, and `check-wasm.sh` runs it with the other suites. For a deeper local run, use `--sweep 1490` (every export, every parameter, every hostile value), `--creators` (each `create*` function of `chrono.mjs` that works with only the module is a scene), `--scenes tests` (the end state of each test script is the scene; use a release module, the debug module is too slow) and `--grow-tests rust/tests` (each test runs again with `memory.grow` after every Wasm call, which detaches the views of `memory.buffer` that a wrapper keeps across a call). `--repro seed:iteration:mode` replays one iteration with a trace.

The build embeds the original palette CSV files in `data/colormaps` and HMMWV component files in `data/vehicle/hmmwv`. Native tests read the cube, beam, plate, torus, tire, terrain and vehicle path fixtures under `data`. Keep the repository layout when building from source.

## Browser viewer

Serve the extracted package with `python3 -m http.server 3000 --bind 127.0.0.1` and open [the viewer](http://127.0.0.1:3000/). The viewer draws a 512-triangle shell simulated by Rust in WebAssembly. It uses the renderer and the controls of the [display scenes](#display-scenes), with WebGPU or, without WebGPU, with WebGL 2. It opens paused at 0.220 s. Reset returns to the undeformed panel. Drag to rotate, drag with the right button to move and use the wheel to zoom. The arrow keys move the camera. M shows the panels. Play advances three 1 ms steps per display frame, so simulation time can differ from wall time.

Build the standalone package from the repository root with the Wasm target installed. The script compiles the module, creates a native checkpoint and copies the viewer, examples, license and data files into the selected directory.

```sh
sh rust/package.sh dist
```

With Playwright and Chromium installed, run `node rust/tests/viewer.cjs dist` to check the viewer. Set `CHROMIUM_PATH` to use a system Chromium. The test serves files through Playwright routing without starting a public server.

## JavaScript users

Extract the `chrono-wasm-runtime` artifact into your application, or build it from the workspace root with the Wasm target installed. The optional output directory defaults to `dist-runtime`. Use a fresh directory to keep the deployment separate from examples and data.

```sh
sh rust/package.sh --runtime dist-runtime
node rust/tests/runtime.mjs dist-runtime
```

Deploy the twenty files together. The entry point `chrono.mjs` imports `loads.mjs` and `image.mjs` at startup. `chrono-net.mjs` holds the network links of `createNetNode` and is not imported by `chrono.mjs`. Particle emission loads `emitter.mjs` on demand. Optional WebGPU acceleration uses `dem-gpu.mjs` and `dem-shader.mjs` for grains, `sph-gpu.mjs` and `sph-shader.mjs` for SPH fluid rates and shifting, and `matrix-gpu.mjs` and `matrix-shader.mjs` for rectangular products. `ray-tracer.mjs` and `rays-shader.mjs` trace the rays of `raySensors`. `render.mjs` holds the [display scenes](#display-scenes). `render-gpu.mjs` draws them with the shaders of `render-shader.mjs` and `render-glsl.mjs`. `controls.mjs` holds their panels, keys and mouse input. Keep `chrono_rs.wasm` and `LICENSE` alongside the modules. Provide your own input files for simulations that load models.

With Playwright and Chromium installed, `node rust/tests/runtime-browser.cjs dist-runtime rust/README.md` runs the following browser example and checks the optional imports without a GPU. Set `CHROMIUM_PATH` to use a system Chromium.

Serve the directory over HTTP. In an ES module in the same directory, run

```js
import { createSystem } from "./chrono.mjs";
const response = await fetch(new URL("./chrono_rs.wasm", import.meta.url));
if (!response.ok) throw new Error(response.statusText);
const system = await createSystem(await response.arrayBuffer(), [0, -9.81, 0]);
const anchor = system.addBody({ fixed: true });
const bob = system.addBody({ mass: 2, position: [0, -1, 0] });
system.addSpring(anchor, bob, 1, 100, 4);
for (let i = 0; i < 1000; i++) system.step(0.001);
console.log(system.time, system.state(bob).position);
```

Each call to `createSystem` instantiates an independent world. A compiled `WebAssembly.Module` can be shared. Node.js can pass the result of `readFile` directly. Body indices start at zero and are reused after `reset(gravity)`. Discard old indices on reset.

- `addBody({ mass, position, fixed, radius })` defaults to a unit mass at the origin with collision disabled. A positive radius enables sphere contacts. Use `box: [lengthX, lengthY, lengthZ]` instead for a centered cuboid with solid inertia. Box contact supports oriented boxes and external spheres, excluding spheres whose centers are embedded in the box. Sphere inertia defaults to unit principal moments independently of radius.
- `setOrientation(id, [w, x, y, z])` normalizes the quaternion. Select projected Barzilai–Borwein with `setJointSolver("bb")` (or `"minres"`, which stands for ChSolverMINRES) or use the default `"psor"`.
- `state(id)` returns position, velocity, orientation in scalar-first quaternion order and angularVelocity. Use `setVelocity`, `setAngularVelocity` and `setInertia` with three-component arrays.
- `setSpeedLimits(id, { enabled: true, linear: 2, angular: 3 })` limits the magnitudes of linear velocity in m/s and angular velocity in rad/s. `speedLimits(id)` returns all three settings. New bodies have limits disabled. Calling the setter enables them by default and replaces omitted thresholds with 0.5 m/s and 2π rad/s. Limits must be finite, nonnegative and representable at single precision. Zero stops the corresponding stored motion.
- Call `clampSpeed(id)` to apply enabled limits immediately. Otherwise a step limits incoming velocities before computing loads and caps outgoing velocities after advancing the pose. Acceleration and constraints can therefore produce a displacement larger than the speed limit times the time step. Limits can remove energy and alter joint motion.
- `setUseGyroTorque(id, false)` disables the gyroscopic term in Euler’s equations. Applied torques remain active. `usesGyroTorque(id)` defaults to true. Rust exposes `Body::clamp_speed()` and the fields `limit_speed`, `max_linear_speed`, `max_angular_speed` and `use_gyro_torque`. Checkpoints preserve these choices even when limits are disabled.
- `applyForce(id, vector)` and `applyTorque(id, vector)` accumulate world-space loads until the next successful step or `clearLoads(id)`.
- `addSpring(a, b, restLength, stiffness, damping)` connects centers. Spring constructors return an ID. Read `springState(id)` for length (m), extension velocity (m/s) and force (N, positive in compression). `addDistance(a, b, length, mode)` supports "rod", "min" and "max". `addDistanceAt(a, b, pointA, pointB, length, mode)` takes two world points at assembly and keeps each anchor fixed in its own body frame. `addGuide(id, axis)` constrains translation along a line through the current center.
- `sine(time, amplitude, frequencyHz, phaseRadians, shift)` returns the value and first three time derivatives.
- Use consistent units and a finite positive step small enough to resolve the fastest oscillation. Invalid steps or failed projections throw RangeError and preserve the previous state.
- The shared input buffers of the module (`input_buffer` for bytes and text, `mesh_values` for numbers, `render_bytes` for texture bytes) hold at most 64 MiB each; a larger input throws RangeError and leaves the buffer as it was ([wasm_buffers.mjs](tests/wasm_buffers.mjs)).

### Persistent force and torque accumulators

Give each load source its own slot on the body. For example, apply a 10 N force along local X at a point 0.2 m along local Y. This adds −2 N m about local Z. The second slot adds 1 N m about local Z independently.

```js
const world = await createSystem(source);
const body = world.addBody({ mass: 2 });
const thrust = world.addAccumulator(body);
const motor = world.addAccumulator(body);
world.accumulateForce(body, thrust, [10, 0, 0], [0, 0.2, 0], true);
world.accumulateTorque(body, motor, [0, 0, 1], true);
world.step(0.001);
world.emptyAccumulator(body, thrust);
world.step(0.001); // The motor torque remains active.
```

- The last argument selects body coordinates for both force and application point, or for a pure torque. Omit it or pass `false` for world coordinates. A local point is relative to the center of mass.
- `world.accumulator(body, slot)` returns `{ force, torque }`. As in ChBodyFrame, the force is stored in world axes and the moment about the center of mass in body axes. Conversion happens when the load is added. If the body rotates, the stored force keeps its world direction and the stored moment rotates with the body. For a thrust that follows the body, empty and refill the slot each step.
- Steps and `clearLoads(body)` leave the slots intact. `emptyAccumulator` zeros a slot for reuse. `accumulatorCount(body)` includes empty slots. Each body supports 65,536 slots with zero-based indices. Rust and Wasm checkpoints preserve all slots and indices.
- Rust callers use `Body::add_accumulator`, `accumulate_force`, `accumulate_torque`, `accumulator`, `empty_accumulator` and `accumulator_count`. Invalid additions leave the slot unchanged.

### Hertz smooth contact

Use `setHertz(true)` to calculate the elastic response from material properties and effective radius. Two spheres with radii 0.5 m, equal elastic constants and 1 cm overlap have a reduced radius of 0.25 m. With no initial motion and Poisson's ratio zero, these settings give a 100 N reaction on each sphere.

```js
const impact = await createSystem(source, [0, 0, 0]);
const left = impact.addBody({ radius: 0.5 });
const right = impact.addBody({ radius: 0.5, position: [0.99, 0, 0] });
for (const id of [left, right]) {
    impact.setHertzMaterial(id, { young: 300000, poisson: 0 });
    impact.setMaterial(id, { friction: 0.3, restitution: 0.5 });
}
impact.setHertz(true);
impact.step(0.00003);
const reaction = impact.contactLoad(right).force[0];
```

- Use `hertz()` and `hertzMaterial(id)` to inspect the model. In Rust use `System::set_hertz`, `System::hertz` and `Body::hertz_material` of type `physics::HertzMaterial`. Disable NSC before enabling Hertz and vice versa. Disable both to use the original linear penalty settings.
- Young's modulus defaults to 200,000 Pa and must be positive. Poisson's ratio defaults to 0.3 and must lie strictly between −1 and 0.5. Chrono combines material properties at single precision. Each surface defaults to friction 0.6 and restitution 0.4 in this mode. The lower value of each pair applies. Linear penalty stiffness, damping and global sliding parameters do not enter the Hertz law.
- The solver uses the geometry's `effectiveRadius`, both declared masses (including fixed bodies) and velocities at the witnesses. The normal force is clipped at zero during unloading. The OneStep tangential law uses the current timestep and slip speed, with a 0.0001 m/s threshold and Coulomb limit. Adhesion defaults to zero and rolling resistance is inactive in Hertz mode.
- The restitution input sets damping. The measured rebound can differ because the normal force cannot become tensile. Reduce the timestep to check convergence. Checkpoints include enabled Hertz mode and nondefault elastic properties. Default worlds preserve their previous checkpoint layout.

Run `node hertz.mjs chrono_rs.wasm hertz.bin > hertz.csv` from the viewer directory with fresh output filenames. Two 1 kg spheres approach at 1 m/s each. Compare the 41 samples and restart during compression from the source root with `cargo run --locked --example hertz -- path/to/hertz.bin path/to/hertz.csv`. With a reduced radius of 0.25 m and 30 µs steps, the input restitution of 0.5 gives a rebound speed of about 0.55014 m/s per sphere.

### Choosing a smooth contact law

Use `setSmc` for smooth rigid contact. The similarly named `setScm` configures deformable soil. The following two spheres have a geometric overlap of 0.0625 m. Under the prescribed Hooke law their normal spring contributes 62.5 N, damping adds 6 N and adhesion subtracts 2 N.

```js
const smooth = await createSystem(source, [0, 0, 0]);
const support = smooth.addBody({ mass: 2, fixed: true, radius: 0.5 });
const slider = smooth.addBody({ mass: 6, position: [0, 0, 0.9375], radius: 0.5 });
smooth.setSmc({ model: "hooke", useMaterialProperties: false });
for (const id of [support, slider]) {
    smooth.setSmcMaterial(id, { kn: 1000, kt: 500, gn: 16, gt: 4, adhesion: 2 });
}
smooth.setVelocity(slider, [0.125, 0, -0.25]);
smooth.step(0.01);
const load = smooth.contactLoad(slider); // force [-1.375, 0, 66.5] N
```

- `setSmc()` selects the default Hertz settings, equivalent to `setHertz(true)`. `smc()` returns all settings or `null`. Use `setSmc(null)` or `setHertz(false)` to clear smooth contact before enabling NSC. When both are off the legacy linear law applies.
- `model` accepts `"hooke"`, `"hertz"`, `"plainCoulomb"` and `"flores"`. With `useMaterialProperties: true` (default), set the elastic constants with `setHertzMaterial` and restitution with `setMaterial`. The Hooke model uses a characteristic `impactVelocity` of 1 m/s by default.
- With `useMaterialProperties: false`, use `setSmcMaterial(id, values)` to replace a surface's coefficients. Unspecified fields use defaults. Read them with `smcMaterial(id)`. Each pair averages its stiffness coefficients `kn` and `kt` (both default to 200,000) and damping coefficients `gn` and `gt` (40 and 20). Hooke scales damping by reduced mass. Hertz also scales stiffness and damping by effective radius times the square root of overlap. Plain Coulomb scales the normal coefficients by the square root of overlap and ignores the tangential coefficients.
- `oneStep` defaults to true. Turning it off removes the tangential spring displacement and retains damping. Plain Coulomb always scales friction by `tanh(5 × slip speed)` and the repulsive normal force before adhesion. Sliding begins at `slipThreshold`, default 0.0001 m/s.
- Pick `adhesion: "constant"` (default) for constant attraction in N or `"dmt"` for attraction proportional to the square root of effective radius. Each pair takes the smaller surface value of `adhesion` or `adhesionDmt` respectively. Both default to zero. Attraction acts only during penetration.
- The original sequential Chrono solver evaluates `model: "flores"` with Hooke coefficients and `adhesion: "perko"` with constant attraction. The port preserves these settings when reading them back or restoring a checkpoint. These are compatibility options. They do not implement distinct physical laws. For the C++ `MultiStep` fallback use `oneStep: true`. It retains no tangential history.
- `effectiveRadius` defaults to `null` for the radius reported by geometry. Supply a positive radius in metres to override it for force calculations only. Impacts can differ across collision backends that choose different radii.
- In Rust use `System::set_smc(Some(settings))` with `physics::Smc`, `SmcModel` and `SmcAdhesion`. Assign `physics::SmcMaterial` to `Body::smc_material`. Checkpoints with custom settings or coefficients require an SMC-aware reader.

### Loads between two nodes

`createPointNodeLoads(source)` evaluates the node-to-node loads of ChLoadsNodeXYZ for node positions `[A, B]` and velocities `[A, B]` and returns `[load on A, load on B]` in N; in Rust use `loads::NodeSpring`, `loads::NodeBushing`, `loads::node_pair_loads` and `loads::node_force`.

```js
const node = await createPointNodeLoads(source);
node.spring({ stiffness: 100, damping: 2, restLength: 1 }, [[3, 0, 0], [0, 0, 0]], [[1.5, 7, 0], [0, 0, 0]]); // [[-203, 0, 0], [203, 0, 0]]
node.bushing({ laws: [{ type: "ramp", values: [1, -10] }], damping: [1, 2, 3] }, [[0.5, 9, 1], [0, 0, 0]]);
node.force([1, -2, 3], { type: "ramp", values: [0.25, -0.75] }, 1.25); // ChLoadNodeXYZForceAbs::GetForce
```

- The spring acts along B→A with `-K (|r| - d0) - R (v · r̂)`. Coincident nodes push along +X, as `ChVector3::GetNormalized` does.
- Each bushing law is a function of the displacement along its world axis (constant, ramp or sine), minus the damping times the relative velocity on that axis. The defaults are zero.
- The table replays bit for bit natively and in Wasm. These are force evaluations: the node-to-body variants and stepping inside a mesh are not ported yet.

### Mass-independent smooth contact

ChContactForcePhysicalSMC evaluates a Hooke or Hertz contact force from the composite coefficients alone, without the masses of the two objects, which matters for deformable node clouds. `createPhysicalSmcForce(source).evaluate(input)` returns the force in N on object 2; in Rust call `physics::physical_smc_force`.

```js
const law = await createPhysicalSmcForce(source);
const force = law.evaluate({ law: "hooke", tangential: "oneStep", step: 0.01, kn: 1e5, gn: 10, kt: 2e4, gt: 5,
    mu: 0.5, delta: 1e-3, normal: [0, 0, 1], vel1: [0, 0, 0], vel2: [0.1, 0, -0.2] }); // [-20.5, 0, 102]
```

- The normal force is `s · max(0, kn δ − gn vn)` with `s = 1` (Hooke) or `√δ` (Hertz); the friction `min(s (kt h + gt) |vt|, μ · normal)` acts from the slip threshold on (default 1e-4 m/s, never below machine epsilon), with `h = step` for `"oneStep"` and 0 for `"none"`.
- The coefficients are rounded to float as in ChContactMaterialCompositeSMC. The call throws, in the C++ order, for a negative `mu`, a non-positive `kn`, a negative `gn`, `kt` or `gt`, any adhesion, rolling or spinning value, or `"multiStep"`. Inputs that are not finite throw as well.
- `world.setSmcForceLaw("hooke" | "hertz" | null)` after `setSmc` installs the law in the rigid SMC step, as `ChSystemSMC::SetContactForceTorqueAlgorithm` does (Rust: `System::set_smc_force_law`). Each body's `setSmcMaterial` coefficients combine to their means and the friction to the smaller value; `oneStep` and `slipThreshold` of `setSmc` choose the tangential model and threshold. A step with adhesion on both surfaces fails and leaves the state as it was. `bash src/tests/rust/smc-physical-step.sh BUILD OUT` writes the table of 2,000 compiled steps of a sphere on a box (sliding into rolling, rolling under tilted gravity, backspin, a 0.5 m/s threshold, a bounce); native and Wasm replays agree with it to 2.6e-12.

### Non-smooth rigid contact

The default contact model uses springs and dampers (10,000 N/m, 10 N s/m, no friction). It is not the default of ChSystemNSC or ChSystemSMC. For hard contact with static and sliding Coulomb friction, enable the impulse solver on a rigid world.

```js
world.setNsc({
    friction: Math.fround(0.6), restitution: Math.fround(0.4), bounceThreshold: 0.15,
    recovery: 1, maxRecoverySpeed: 0.6
});
```

- `setNsc()` uses the defaults above. Friction and restitution are those of the composite of two default `ChContactMaterialNSC` surfaces: the single-precision `0.6f` and `0.4f`, which `ChContactNSC` widens to 0.6000000238418579 and 0.4000000059604645 (`Nsc::default()` in Rust). Recovery follows `ChContactNSC::ContIntLoadConstraint_C`: the whole gap in one step (`recovery: 1`), clamped at the 0.6 m/s of `ChSystem::SetMaxPenetrationRecoverySpeed`. The minimum bounce speed of `ChContactContainerNSC` is never initialized in the C++ source (ChContactContainerNSC.h:149). The 0.15 m/s default is the value that `ChSystemNSC::SetMinBounceSpeed` documents. The compiled library reads the uninitialized member (valgrind reports the read) and finds 0 in every measured run, so a replay of a generator that does not call `SetMinBounceSpeed` passes `bounceThreshold: 0` (as `tire_rigid.rs` does). Pass every field to replay a C++ scene. `setNsc(null)` restores the previous penalty settings. Native Rust exposes `System::set_nsc(Some(Nsc::default()))` and `System::set_nsc(None)`. Rigid checkpoints preserve both sets of parameters. Files saved with NSC enabled require an NSC-aware reader.
- These settings supply the defaults for rigid pairs. The friction coefficient is nonnegative and the same for sticking and sliding. Restitution and recovery are fractions from zero to one. In the default solver a contact bounces when the rebound speed, restitution times the closing speed, is above the bounce threshold, as in ChContactNSC; the bounce then replaces the recovery. Otherwise recovery requests separation over one step by the selected fraction of the penetration, capped by the maximum recovery speed. As in ChContactNSC, the whole overlap counts: a resting face stays in the contact set through its collision envelope, the 0.03 m default of ChSystemNSC (the face stack of `nsc.rs`). All speeds are in m/s.
- `nsc-default` compares these defaults with a compiled ChSystemNSC whose materials are default `ChContactMaterialNSC` surfaces: a stack of three spheres with overlaps above and below the clamp, a sphere sliding into rolling and an oblique drop that bounces with restitution 0.4. The `chrono-psor` solver with its default settings (50 sweeps) and PSOR run to convergence match the C++ stack for 19 steps and the slide for 13 to 15 steps within 1e-11. The C++ Bullet works in single precision (`CH_USE_BULLET_DOUBLE` is off by default): at the impact of the drop it tilts the contact normal by 1.2e-7 rad. The normal impulse of 2.95 N s and the sticking condition in that tilted frame shift the velocity by 2.8e-7 m/s along x and 7.0e-8 m/s along z and the spin by 3.65e-7 rad/s, until the second landing (step 27). At step 19 of the stack the single-precision depth is 9.6e-9 m from the exact depth (1.2e-6 m/s at this step). The slide (steps 13 and 15) and the drop (step 27) part where Bullet with zero margin and zero envelope reports no contact for a sphere that overlaps the floor by 1.1 to 3.3 mm, after which the C++ sphere sinks into the floor; a new query at the same pose with a margin of 0.01 m finds the contact. A change of one unit in the last place of an initial position leaves the C++ table unchanged, so the windows do not end at a sensitivity of the C++ itself. The default solver projects friction on a disk at a fixed normal impulse instead of the cone of ChSolverPSOR and stops after 50 sweeps: it matches the converged stack within 1.3e-9.
- `nsc-default-envelope` runs the same scenes and solver modes for 100 steps each with the suggested envelope of 0.03 m and margin of 0.01 m. The Bullet path (`MeshContactMode::Scalar` with `chrono-psor`) matches all six blocks within 1.4e-14 (tolerance 1.4e-13), through the impacts, the rolling and the resting stack; the analytic `auto` mode parts from the stack by 3.4e-4. The replay parts from the table by 6.1e-7 or more in the first step without the envelope and by 3.6e-5 or more without the rounding of the floor box.
- `wheel-rig-drop` runs the compiled ChWheelTestRig in DROP mode with the HMMWV rigid tire: its ChSystemSMC with ChCollisionSystemBullet drops the wheel 0.01 m onto a rigid patch. The mechanism rebuilt from the table (two prismatic joints, a lock and the hub revolute) with the default contact path matches the free fall of 45 steps within 4.4e-14 and the step of the first contact. In that step Bullet reports one contact and the port two, and the hub speed then differs by 2.1e-3 m/s. The rig attaches the cylinder with a shape frame, so ChCollisionModelBullet makes it a compound child, which Bullet culls by its own bounds before the convex query; the port queries a single primitive as soon as the proxies overlap and keeps a point found 3e-4 m above the patch. Culling by the child bounds at the direct dispatch gives one contact and a difference of 6.2e-4 m/s.
- Each active contact adds a normal impulse and two tangential components. Without cohesion the solver limits their combined tangential magnitude to the friction coefficient times the normal impulse. The default `"psor"` and `"bb"` modes both use projected Gauss–Seidel for steps with active NSC contacts. They use their respective joint solvers on other steps. The projected Gauss–Seidel solver targets a maximum projected velocity residual of 1e-9 and accepts up to 1e-7 after 4,096 sweeps. Larger residuals fail the step without committing changes.
- Collision detection checks overlap at the beginning of a step. With zero envelopes the default solver requires overlap. Coupled NSC (`bb-contact`, `pjacobi`, `chrono-psor` and `apgd`) accepts exact sphere tangency against spheres, boxes and triangle meshes. Choose small steps to avoid missing fast impacts. Deep stacks and redundant constraints can converge slowly.
- Set rolling and spinning resistance on **both** bodies with `world.setContactResistance(id, { rolling: 0.01, spinning: 0.002 })` or Rust's `body.resistance = ContactResistance { rolling: 0.01, spinning: 0.002 };`. Read back the values with `world.contactResistance(id)`. Each setting is a length in metres. An omitted field resets to zero, and the smaller value on the two bodies applies independently to each mode. Checkpoints store nonzero settings even while NSC is disabled.
- Rolling resistance limits the magnitude of the torque in the tangent plane. Spinning resistance limits the absolute torque around the contact normal. Each limit equals its length times the normal force. Contact loads include the direct torque and the moment of the contact force. The default solver holds the normal impulse fixed during each torque projection. Chrono's coupled projection can increase that impulse when a torque reaches its limit, so saturated impacts can give different velocities.
- To use Chrono's coupled projection, select `world.setJointSolver("bb-contact")` or `world.joint_solver = chrono_rs::joints::Solver::BarzilaiBorweinContact;`. This runs unpreconditioned Barzilai–Borwein on active NSC contacts and joint rows together. In a [mixed stack](PARITY.md#rolling-and-spinning-on-a-four-face-floor), this mode reports and solves the sliding-only contacts before those with rolling or spinning resistance. Sliding, spinning and rolling projections can change the normal impulse. This can cause separation even with zero restitution. The mode also reproduces Chrono's special case when rolling resistance is positive and spinning resistance is zero. The spin impulse is then unrestricted and can stop spin entirely. Use the default solver to keep spin free in that situation. Older checkpoints keep their solver selection. Older readers reject the new solver identifier.
- Select `world.setJointSolver("apgd")` or `world.joint_solver = chrono_rs::joints::Solver::Apgd;` for sequential accelerated projected gradient descent on joint and NSC contact rows. The rigid solver starts from zero impulses and keeps the best trial. The default budget is 50 iterations with zero tolerance, so `converged` stays false on nonempty solves even if the residual reaches zero.
- Configure the solver independently of selection with `world.setApgdSettings({maxIterations: 100, tolerance: 1e-6})`. Read back with `world.apgdSettings()`. Omitted fields reset to defaults. Rust provides `set_apgd_settings` and `apgd_settings` with `chrono_rs::solver::Apgd` and requires `warm_start: false`. Use an integer budget of 1 through 100,000 and a finite nonnegative tolerance. Only nondefault settings add the `AP01` checkpoint section. Older readers reject that section even when APGD is inactive.
- Inspect `world.apgdSolveStats()` or `world.apgd_solve_stats()` for `iterations`, `residual` (the best projected gradient norm) and `converged`. Early success reports the zero-based index of the first trial below tolerance. NSC free flight without constraints reports zero iterations, zero residual and success. Restoring clears the diagnostics. Checkpoints use solver tag 4, which older readers reject. A detected contact can carry zero force. Inspect the reported load before treating contact as support.
- Select `world.setJointSolver("chrono-psor")` or `world.joint_solver = chrono_rs::joints::Solver::ChronoPsor;` for sequential joint and NSC contact updates. The default solver remains `Psor`.
- Select `world.setJointSolver("pjacobi")` or `world.joint_solver = chrono_rs::joints::Solver::PJacobi;` to solve joint and NSC contact rows together using projected Jacobi. Each step starts with zero impulses. Defaults are 50 sweeps, relaxation 0.2, sharpness 1 and tolerance 0. The solver accepts the final iterate even if residuals remain. For contacts with rolling or spinning resistance, see the [load reporting convention](#projected-jacobi-with-angular-resistance).
- Configure the solver separately with `world.setJacobiSettings({maxIterations: 12, omega: 0.4, sharpness: 0.75, tolerance: 0.001})`. Read settings with `world.jacobiSettings()`. Omitted fields reset to defaults. Rust exposes `set_jacobi_settings` and `jacobi_settings` with `chrono_rs::solver::PJacobi`. Rigid steps require `warm_start: false`. Use an integer sweep limit from 1 through 100,000, relaxation strictly between 0 and 2, sharpness in (0, 1] and finite nonnegative tolerance. Settings persist across solver changes. Older readers reject checkpoints with the optional `PJ01` section for nondefault settings.
- Inspect `world.jacobiSolveStats()` in JavaScript or `world.jacobi_solve_stats()` in Rust. The fields are the iteration count, the maximum violation entering the final sweep and the largest impulse change in that sweep. Only closing normal motion contributes to the contact violation, so check impulse changes too. In NSC free flight with no joint or shaft rows, both maxima are zero. Positive tolerance stops after one sweep. Zero tolerance uses the full iteration limit. Restoring a checkpoint clears the diagnostics. Checkpoints preserve the solver selection with tag 3. Older readers reject this tag.
- In `"bb-contact"`, `"pjacobi"`, `"chrono-psor"` and `"apgd"` the threshold applies to rebound speed (approach speed times restitution). A qualifying rebound replaces penetration recovery. Otherwise recovery uses the full overlap, with the configured fraction and speed limit. Set `recovery: 1` for Chrono's full correction or `recovery: 0` to disable correction.
- **Check convergence after each coupled step.** As in Chrono, `"bb-contact"` retains the best iterate even if all 300 iterations run without reaching the relative tolerance of 1e-11. Simultaneous rolling and spinning near their friction limits can leave a large residual. Inspect `world.contactSolveStats()` for `iterations`, `relativeResidual` and `converged`. Native Rust exposes `System::contact_solve_stats()` with `relative_residual`. In NSC free flight without joints or shaft rows, `bb-contact` reports one converged iteration with zero residual. The result is absent before stepping, after restoring a checkpoint or when the last successful step did not use coupled contact. A failed step preserves previous diagnostics.

After a coupled sliding contact, the solver retains the unnormalized quaternion and its derivative to preserve the angular state through separation and subsequent impacts. The public orientation remains normalized. Changing orientation or angular velocity invalidates the retained pair. To resume a trajectory, use a checkpoint. Recreating a body from the public pose and world spin can round the solver inputs differently.

Checkpoints use optional sections for angular state (`QD01`), triangle-pair order (`CP01`) and cached contacts between two-face meshes (`CM01`). A compound mesh against one triangle stores active face IDs and retained witnesses (`CS01`). Larger compound pairs store both face IDs with each retained manifold (`CC01`).

For scalar mesh contacts with `bb-contact`, `pjacobi`, `chrono-psor` or `apgd`, checkpoints also preserve the order in which contacts reach the solver.

| Section | What it preserves |
| --- | --- |
| `MB01` | Relative proxy creation order after a collision filter change. Omitted when body IDs already give that order. Older readers reject this optional section. |
| `MF02` | Ordered filter setter calls for bound mesh proxies, including repeated body IDs. Older readers reject this optional section. |
| `MF01` | Previous family and mask for bound mesh proxies whose filter has changed since the last accepted step. Older readers reject this optional section. |
| `MT03` | The previous tree and fixed slots when mesh bodies have been added since the last collision pass. The next pass inserts the pending bodies in ID order. |
| `MT01` or `MT02` | The broadphase tree, leaf bounds, optimization path and cleanup cursor. When two fixed meshes share a cached pair, `MT02` also stores its position among the moving pairs. Up to 1,048,576 fixed pairs can be cached. |
| `MP01`–`MP04` | The complete sequence of nearby body pairs. Single triangles use `MP01` for moving–fixed pairs or `MP02` if two movers also form a pair. The largest mesh in the recorded pairs selects `MP03` for two faces or `MP04` for more. |
| `MD01` | The order of body pairs with allocated contact manifolds. |
| `MD02` or `MD03` | The order of individual manifolds across those pairs, including empty slots. `MD03` uses 64-bit child IDs when any dispatched pair contains a mesh with more than two faces. |
| `RH01` | The live pair orders, child caches and fixed slots, written only when a body edit since the last step left entries that the sections above omit. It also keeps a committed tree that no longer fits the bodies, with its filters and queued filter edits: the next step reads them to find rebound bodies. The next step releases the stale entries in Bullet order, so the restored world steps exactly like the live one. |

Two-body scalar mesh worlds now save the tree so adding a third body preserves collision order. Older readers that require three tree leaves cannot read these checkpoints. Older checkpoints remain readable, but pair order alone cannot recover earlier interleaving. Readers must support all sections present in a checkpoint. See the [comparison with fresh C++ worlds](PARITY.md#restarting-both-implementations-from-the-same-state).

### Standalone accelerated projected gradient descent

Use `chrono_rs::solver::Apgd` in Rust or `solveApgd` in JavaScript for
the sequential Chrono solver. Supply a diagonal inverse mass, free
velocities and sparse constraint rows. For example, a unit mass
approaching a fixed surface at 2 m/s needs a normal impulse of 2 N s.

```js
import { solveApgd } from "./chrono.mjs";

const result = await solveApgd(module, [1], [-2], [
    { jacobian: [[0, 1]], unilateral: true },
], { maxIterations: 50, tolerance: 1e-8 });
// result.velocity[0] is 0 and result.lambda[0] is 2.
```

The row and friction formats match the projected Jacobi examples below.
Rust provides `solve`, `solve_contacts` and `solve_resistance`. Rust writes
the selected multipliers to the rows on success. JavaScript returns them
in `lambda`. With `warmStart: true` the solver uses the supplied multipliers
as its initial guess. Defaults are a cold start, 50 iterations and zero
tolerance.

`residual` is the smallest projected gradient norm seen during the solve.
Check `converged` before relying on a result. The solver retains the best
trial if the budget runs out. Chrono reports the zero-based iteration
index on early success, so `iterations` can be zero after one trial.
A nonempty solve with zero tolerance always reports the full budget and
`converged: false`. Empty input rows return the free velocities and
`converged: true`. This API solves supplied rows independently of the
world's joint solver.

### Sequential projected SOR in a rigid world

Use `world.setChronoPsorSettings({maxIterations: 20, omega: 0.875, sharpness: 0.75, tolerance: 0.01})` and read back `world.chronoPsorSettings()`. Omitted fields reset to 50 sweeps, omega 1, sharpness 1 and tolerance 0. Rust accepts a `solver::ChronoPsor` through `set_chrono_psor_settings` and exposes `chrono_psor_settings()`. For rolling and spinning contacts, see [how reported loads differ from applied impulses](#projected-jacobi-with-angular-resistance). Rigid steps always start with zero impulses. Warm starts are unsupported.

Each sweep updates velocities immediately for the next constraint. The solver stops when maximum violation falls strictly below tolerance or accepts the last iterate at the sweep limit. Zero tolerance runs the whole budget even during NSC flight. Read iterations, maximum violation and maximum multiplier change with `chronoPsorSolveStats()` or `chrono_psor_solve_stats()`. Diagnostics are absent after checkpoint restore. Settings persist independently of projected Jacobi. Older readers reject the new solver tag 5 or the optional `PS01` section used for nondefault settings.

### Sequential projected SOR for supplied rows

Use `chrono_rs::solver::ChronoPsor` in Rust or `solveChronoPsor` in
JavaScript to run the sequential updates from Chrono's `ChSolverPSOR`.
Each scalar row or group of three friction rows updates the velocity
before the next group sees it. In this chain the first impulse slows
the first mass and gives the second a speed of 1. The second impulse
then shares that speed with the third mass in the same sweep.

```js
import { solveChronoPsor } from "./chrono.mjs";

const result = await solveChronoPsor(module, [1, 1, 1], [2, 0, 0], [
    { jacobian: [[0, 1], [1, -1]] },
    { jacobian: [[1, 1], [2, -1]] },
], { maxIterations: 1 });
// result.velocity is [1, 0.5, 0.5] and result.lambda is [-1, -0.5].
```

The sparse rows, friction groups and result fields follow the projected
Jacobi examples below. Rust offers `solve`, `solve_contacts` and
`solve_resistance`. The defaults are 50 sweeps, relaxation 1, sharpness
1, tolerance 0 and a cold start. With `warmStart: true`, PSOR applies
the supplied multipliers to the free velocity before the first sweep.
Pass the unconstrained velocity to avoid counting those impulses twice.
The solver stops after a sweep if the maximum incoming violation over
its rows is strictly below tolerance. This standalone API leaves the
existing rigid world `"psor"` mode and Rust `Psor` settings unchanged.

### Lumped mass and constrained motion

Use `solveLumped` to compute acceleration from a diagonal mass matrix
and applied forces. Include penalty forces in the force vector. For a
constrained velocity solve, pass the mass diagonal and the assembled
momentum right-hand side to `solveLumpedPsor`. For example, two masses
with initial speeds of 3 and 0 m/s acquire the same velocity under a
bilateral constraint.

```js
import { solveLumped, solveLumpedPsor } from "./chrono.mjs";

const mass = [2, 4];
const acceleration = await solveLumped(module, mass, [6, -4]); // [3, -1]
const result = await solveLumpedPsor(module, mass, [6, 0], [
    { jacobian: [[0, 1], [1, -1]] },
], { maxIterations: 1 });
// result.velocity is [1, 1] and result.lambda is [-4].
```

Both calls require finite, strictly positive masses for active degrees
of freedom. The constrained solver also needs finite reciprocals. Its
row layout, friction groups, warm starts and diagnostics follow
`solveChronoPsor`. Rust exposes `solver::lumped_acceleration` and the
`ChronoPsor` methods `solve_lumped`, `solve_lumped_contacts` and
`solve_lumped_resistance`. These calls use the diagonal you supply and
leave the rigid world's mass model unchanged.

### Projected Jacobi for scalar constraints

Use `solver::PJacobi::solve` in Rust or `solvePJacobi` in JavaScript to
solve sparse rows against a diagonal inverse mass matrix. Each sweep
evaluates every row at the same velocity, projects the multipliers and
then applies all impulse changes. For example, one sweep on this chain
slows the first mass and speeds up the second. The third mass first
responds during the second sweep.

```js
import { solvePJacobi } from "./chrono.mjs";

const result = await solvePJacobi(module, [1, 1, 1], [2, 0, 0], [
    { jacobian: [[0, 1], [1, -1]] },
    { jacobian: [[1, 1], [2, -1]] },
], { omega: 1, maxIterations: 1 });
// result.velocity is [1, 1, 0] and result.lambda is [-1, 0].
```

Each pair gives a zero-based velocity index and coefficient. Indices
must be unique within a row. The residual is `J v + bias + compliance * lambda`.
Rows default to bilateral with zero bias and compliance. Use
`unilateral: true` to require nonnegative impulses, or set `lower` and
`upper` for a boxed impulse. A zero inverse mass fixes a velocity.

The defaults are 50 sweeps, `omega: 0.2`, `sharpness: 1`, `tolerance: 0`
and `warmStart: false`. Decrease omega for strongly coupled rows.
Sharpness blends the projected multiplier with its previous value.
With warm starts, Chrono retains each row's initial `lambda` and applies
only the changes to the supplied velocity.

The result includes velocities, multipliers, `iterations`, `maxDelta`
(the largest multiplier change on the final sweep), `maxViolation` and
`converged`. Rust writes multipliers into the rows on success. Chrono
measures violation before each sweep and stops after that sweep if
the value is strictly below tolerance. Zero tolerance runs the full
budget and leaves `converged` false. This also applies to an empty row
list, which returns the free velocity unchanged. With positive tolerance
an empty solve converges after one sweep. This standalone API leaves the
world's joint and friction solvers unchanged.

#### Projected Jacobi with sliding friction

Pass one nonnegative coefficient per contact in `options.friction`.
For each coefficient, append three rows in normal, tangent U, tangent V
order after any scalar rows. Use `unilateral: true` on the normal or
`lower: -cohesion` for a cohesive impulse limit. Leave both tangents
unbounded. In Rust, call `PJacobi::solve_contacts` with the scalar row
count and a slice of sliding coefficients after the three solve arguments.

```js
const impact = await solvePJacobi(module, [1, 1, 1], [-1, 2, 0], [
    { jacobian: [[0, 1]], unilateral: true },
    { jacobian: [[1, 1]] },
    { jacobian: [[2, 1]] },
], { friction: [0.5], omega: 1, maxIterations: 1 });
// Projection changes the trial impulse [1, -2, 0] to [1.6, -0.8, 0].
```

The three rows share their average effective inverse mass including
compliance. The solver projects the normal and tangents together before
smoothing. Only a closing normal contributes to the contact violation.
A positive tolerance can end the solve while friction is still changing.
Use a fixed sweep count to study tangential convergence.

#### Projected Jacobi with angular resistance

In JavaScript, `friction: [0.4, [0.5, 0.02, 0.01]]` describes a sliding
contact followed by a contact with sliding, rolling and spinning resistance.
Use `PJacobi::solve_resistance` in Rust with one `[slide, roll, spin]`
array per contact. A positive rolling or spinning length adds three
bilateral rows immediately after that contact's force rows. Supply
spin about the normal first, then rolling about U and V. The example
uses nine contact rows in total.

**Reported and applied normal impulses can differ.** Chrono's Jacobi
and sequential PSOR solvers record the velocity increment for the force rows before the
torque projection can revise their normal multiplier. The revised value
feeds the next sweep and the reported load. Rust and Wasm follow this
order. For momentum checks, use the body's change in momentum after
subtracting known external impulses. Multiplying the reported normal
force by the time step can overestimate the applied impulse.

Each three-row group uses its own average diagonal. The stopping test
includes negative residuals for the normal and spin rows. With positive
rolling resistance and zero spinning resistance, Chrono retains the
trial spin impulse without projecting it.

### Projected gradient diagnostics

Set `recordViolation` on `solveApgd` to obtain the per-trial histories
and solver error. In Rust use `Apgd::solve_recorded`. The converged trial
does not enter the original history. On an empty descriptor the solve
returns zero and the stored error remains at its initial 1e31.
`readApgdArchive` and `writeApgdArchive` preserve inherited settings.

### BB solver archives

`readBbArchive` and `writeBbArchive` use the same base solver fields as
the ADMM archive and preserve the BB line search controls. In Rust use
`chrono_archive::BbArchive`. The reader handles a single standalone
by-value or shared-pointer root. Supply the descriptor and any warm
start independently after reload.

### Mixed Barzilai–Borwein constraints

Use `solveBb` for scalar constraints followed by sliding contact triples.
Rust `Bb::chrono_default()` and `solve_chrono` support the C++ tolerance,
Armijo window and retry limit. Set `recordViolation` to inspect the
iteration histories. Use the dedicated contact wrapper for contact triples
alone.

### Krylov linear solvers of ChIterativeSolverLS

`linear::IterativeLsOptions::solve_descriptor` and the descriptor method
`solveIterativeLS` run ChSolverGMRES, ChSolverBiCGSTAB or ChSolverMINRES
on a `SystemDescriptor`. They follow the Eigen 3.4 iterations that Chrono
wraps and scatter the unknowns `[q; -lambda]`. Unset `maxIterations` and
`tolerance` keep the Chrono defaults: twice the dimension and the machine
epsilon. `solver_krylov.rs` replays 504 C++ solves. The table also
records how far C++ moves when the right-hand side moves by 4 units in
the last place. The 375 rows where C++ moves at most 1e-12 agree within
5.9e-13 with the same error and result, and with the same iteration count
where the error is above 1e-9 or the right-hand side is zero. The 42 other
finite rows stay within 26 times that C++ change. Below an error of 1e-9
the iteration count depends on the order of the sums: the same C++
compiled with `EIGEN_DONT_VECTORIZE` stops after 89 instead of 86
BiCGSTAB iterations on the contact stack and after 20 instead of 17
MINRES iterations on the KRM problem, where the replay takes 75 and 22.
On singular systems the replay diverges as C++ does. The report keeps
the Eigen estimate as `error` and adds `residual`, measured on the
returned iterate. After 500 iterations on a loop with a redundant joint,
C++ GMRES reports error 0 and success for unknowns near 1e29, whose
residual is above 1e12. By default such a solve is not `converged`: the
measured residual must also be at most the tolerance or 2^-26.
`compiledQuirks` gives the C++ result. A non-finite iterate is rejected
unless `compiledQuirks` is set: C++ returns NaN for MINRES on compliant
rows, whose preconditioner is negative.

### Exchanging ADMM solver settings

Rust `chrono_archive::AdmmArchive` and JavaScript `readAdmmArchive` and
`writeAdmmArchive` exchange a single version-zero Chrono solver root.
Both by-value and shared-pointer roots are supported. Loading starts in
BASIC mode with history recording off, as in a fresh C++ solver.
Supply warm velocities and multiplier seeds separately. A nested system
or an object graph with aliases still needs an application-specific loader.

### Inspecting ADMM convergence

Set `recordViolation` to obtain `violationHistory` and `deltaLambdaHistory`.
Rust `Admm::solve_recorded` returns the solution and its history. Read the
completed iteration prefix. The remaining entries are zero. BASIC and
NESTEROV use different violation measures. For physical row residuals,
use `evaluateDescriptor(source, velocity, rows, contacts)` or Rust
`evaluate_descriptor`. Complementarity here covers scalar unilateral rows.

### Reusing impulses after contact changes

`createAdmmSequence(source)` provides `solveContacts`, `solveBlocks` and `reset`.
Pass masses, free velocities, rows, keys and options to each solve. Rust callers
can use `AdmmWarmStart`. Supply stable joint and witness keys and consistent
world-space bases on the same body side. The next solve transfers each retained
contact impulse into its new basis and starts new or reappearing contacts at
zero. Reset after changing the order of the velocity variables. Applications
are responsible for identifying matching witnesses.

### Solve contact rows independently

Use `world.solveContactRows(inverseMass, freeVelocity, rows, friction, options)` to test a coupled Barzilai–Borwein solve without advancing the world or replacing its diagnostics. For example, this unit mass approaches a surface at 1 m/s and slides tangentially at 3 m/s.

```js
const rows = [
    { jacobian: [1, 0, 0] },
    { jacobian: [0, 1, 0] },
    { jacobian: [0, 0, 1] },
];
const result = world.solveContactRows([1, 1, 1], [-1, 3, 0], rows, [[1, 0, 0]]);
// result.impulses ≈ [2, -2, 0], result.velocity ≈ [1, 1, 0]
```

- Supply diagonal inverse masses and free velocities in the same coordinate order. Use zero inverse mass to fix a coordinate. For rigid bodies use world translation followed by local rotation in principal axes.
- Each row supplies a dense `jacobian` and optional `bias`, nonnegative `compliance`, initial impulse `lambda` and nonnegative `cohesion` (normal row only). All four default to zero. The residual is the row times velocity plus bias and compliance times impulse.
- Each friction triple gives sliding, rolling and spinning coefficients. Provide one normal and two tangent rows per contact. If rolling or spinning is positive, append the spin row and the two rolling rows for that contact.
- The defaults are `{ maxIterations: 300, tolerance: 1e-11, warmStart: false }`. Read `iterations`, `relativeResidual` and `converged` alongside the returned `Float64Array` values. With warm starting enabled, the solver projects the supplied impulses before iterating.
- Wasm accepts 1 to 4,096 coordinates, up to 4,096 rows, at most 1,048,576 Jacobian entries and 1 to 10,000 iterations. Include at least one contact. Invalid input throws `RangeError`.
- Native Rust exposes `solver::Bb::solve_contacts`. It takes sparse constraints and allows leading joint rows. Set `max_iterations` and `tolerance` explicitly to match the JavaScript defaults. The solution writes impulses into the constraints. The [reference replay](PARITY.md#replaying-the-coupled-solver) preserves all Jacobian entries including zeros to match the C++ summation order.

### NSC collision envelopes

Use `world.setCollisionEnvelope(id, metres)` and `world.collisionEnvelope(id)` or set `Body::collision_envelope` in Rust. Each body starts with the 0.03 m that ChSystemNSC suggests to every collision model (`Body::NSC_ENVELOPE`, ChSystemNSC.cpp:41). Checkpoints preserve this finite, nonnegative distance even when NSC is disabled; a checkpoint without the field restores zero. Penalty and SMC contact ignore it, as the zero envelope of ChSystemSMC. A replay of a C++ scene that changes the suggested envelope sets the field of each body.

Boxes and cylinders also start with the Bullet rounding of the suggested safe margin of 0.01 m (`Body::SAFE_MARGIN`, ChSystemNSC.cpp:42), which the mesh and scalar contacts and the ray test use. Bullet rounds by the margin as suggested and clamps it only for the reporting distance: a tenth of the shortest box side, a fifth of the smaller of cylinder radius and half-height (ChCollisionModelBullet.cpp:137 and :147, ChCollisionSystemBullet.cpp:252). A box or cylinder whose shortest half-extent does not exceed the margin, where the Bullet core vanishes, takes the clamp instead. `Body::set_safe_margin` applies a suggested margin with these rules; `Emitter::set_particle_collision` sets both values of the particles that an emitter creates.

The two distances add. For a positive sum, sphere–sphere and sphere–box pairs include the outer limit. Connected triangle pairs and all pairs of boxes, capsules and cylinders require a gap strictly smaller than the sum. The witnesses of these pairs lie on the original shapes. If the nearest features are two corners or edges, the normal is the direction between them. Mesh sweep radii still define the physical surface. Witnesses and signed depth exclude the envelope. A stationary, noncohesive pair at a positive gap experiences no repulsion. A closing pair can receive an impulse before overlap to limit closure during this step. Fast bodies can still cross the entire detection range between steps.

#### Cohesion in non-smooth contacts

Set the tensile impulse on both surfaces. For a force limit in newtons, multiply by the step duration in seconds and update the setting when the duration changes. For example, a 25 N limit per contact at 0.01 s gives 0.25 N s.

```js
const dt = 0.01;
for (const id of [floor, ball]) world.setCohesionImpulse(id, 25 * dt);
world.step(dt);
```

Use `world.cohesionImpulse(id)` to read the value or `Body::cohesion_impulse` in Rust. Both use N s, matching the quantity passed into Chrono's contact projection. Values must be finite, nonnegative and representable in single precision. The smaller surface value applies at each detected contact. Zero disables cohesion. A positive collision envelope can sustain attraction across a small gap. Checkpoints store the value even with NSC off.

For normal impulse N and cohesion C, the sliding disk has radius μ(N + C). The default solver caps tensile impulses at −C and uses only positive normal impulses for rolling and spinning resistance. The optional `"bb-contact"` mode follows Chrono's coupled projection. Excessive tension can reset the normal impulse to zero and rolling or spinning rows can remove a tensile response. Check `contactSolveStats()` for convergence when a bond breaks. To reproduce [Bullet’s cohesion trials](PARITY.md#nsc-cohesion), use `world.setMeshContactMode("scalar")` with `"bb-contact"` and `world.setMeshBoxMargin(floor, 0.01)`. Small changes in contact points can affect convergence near the tensile limit.

#### Non-smooth contact compliance

To model a flexible surface, set compliance on either or both bodies. The default is zero. This example gives a 20 N resting load a total displacement of about 1.22 mm.

```js
world.setNsc({ friction: 0.5, recovery: 1 });
for (const id of [floor, ball]) {
    world.setContactCompliance(id, { normal: 1 / 32768, damping: 1 / 64 });
}
```

Read the coefficients with `world.contactCompliance(id)`. In Rust use `Body::compliance` and `chrono_rs::physics::ContactCompliance`. Each setter call replaces all five values. Omitted fields become zero. Values must be nonnegative and finite in single precision. Positive inputs must remain positive after conversion. The original double-precision inputs persist in checkpoints, even when NSC is off.

| Setting | Units | Pair rule |
| --- | --- | --- |
| `normal`, `tangential` | m/N | Add the two surfaces |
| `rolling`, `spinning` | rad/(N m) | Add the two surfaces |
| `damping` | s | Use the smaller time constant |

Both NSC solvers combine coefficients in single precision as Chrono does. For timestep h and damping time α, an active compliance C contributes C / [h(h + α)] to its constraint diagonal. Positive normal compliance replaces fractional penetration recovery with overlap / (h + α), capped at `maxRecoverySpeed`. Tangential compliance also requires positive normal compliance. A rebound above the speed threshold disables both linear terms for that step. Angular compliance requires angular resistance rows and remains active during rebound.

Run `node incline.mjs > incline.csv` to compare 15° and 35° inclines with friction coefficient 0.5. The first block should stick. The second should accelerate downhill at about 1.609 m/s². The example starts with a 10 µm overlap and disables recovery to isolate friction.

### Predicting impact between mesh bodies

`world.meshImpact(first, second, dt, tolerance)` and Rust `System::mesh_impact`
query the first hit of two indexed meshes under constant world velocities.
The bodies need a positive combined sweep radius. The time tolerance is a
fraction of the horizon and defaults to `1e-9` in JavaScript. The returned
`lower` and `upper` are seconds from the current state. The result includes
face indices and both center-of-mass poses at `upper`. Where the closest
points define a normal, the witness gives surface points, a normal from A to B,
depth and the velocity of B relative to A. The query respects collision filters
and speed limits. It ignores changes from forces and leaves the world untouched.

### Inspecting and editing an indexed mesh

Use `meshConnectivity(source, mesh)` to get neighbors across AB, BC and CA,
the first two faces of each edge and the edge-manifold flag. Flat index
arrays use −1 for an absent neighbor. `weldMesh(source, mesh, tolerance)`
chooses the first retained vertex strictly within tolerance. Zero keeps
all vertices. `offsetMesh(source, mesh, distance)` fits incident normal
constraints in the least-squares sense. See the [offset comparison](PARITY.md#connectivity-before-collision)
for a case where the vertex positions differ from C++.

`meshMassProperties(source, mesh, bodyCoordinates, scale)` integrates a
closed consistently wound surface. Set `bodyCoordinates` for inertia about
the centroid. Scale applies to mass and inertia. Reversed winding produces
negative signed mass. Rust exposes these operations on `surface::TriangleMesh`.

### Splitting mesh edges and exporting geometry

Use `transformMesh` for a full matrix and translation, and `mergeMeshes` to
combine meshes while keeping their original vertices separate. In Rust these
operations are `TriangleMesh::transformed` and `TriangleMesh::merge`.

`splitMeshEdge(source, mesh, face, edge, fields)` numbers the local edges
AB, BC and CA from zero. It inserts one midpoint and splits both incident
faces at an interior edge. Nonmanifold splits are rejected. Scalar and vector
attributes use the mean, integer attributes use the maximum and flags use
logical OR. Recompute adjacency with `meshConnectivity`. `writeObj` and
`writeStl` export geometry only. The latter rejects coordinates that
overflow or collapse when converted to single precision.

### Refining selected faces

`refineMeshEdges(source, mesh, marked, maxLength, options)` runs one
conforming pass. Rust provides `TriangleMesh::refine_edges` and
`refine_edges_by`. Feed the returned mesh, marked faces and interpolated
fields into the next pass. A marked face can cause a longer edge of
an unmarked neighbor to split. Supply a row-major `metric` to measure
transformed edge lengths or `maxSplits` to limit work.

### Applied loads

`world.appliedLoad(id)` returns generalized force in world axes and
torque about the center of mass in body axes. The first read caches
all bodies until the next successful step. Read before editing the model.
The comparison covers gravity, accumulator loads, gyroscopic moments,
springs and compliant contact. Constraint reactions are excluded.
Independent checks of mounted wheels and terrain are pending.

Use `world.stepLinearizedHydraulics(dt)` for linearized implicit
Euler on free and fixed bodies with diagonal inertia, no contacts
and up to 48 independent revolute or spherical rows. See the
[pressure error measurements](PARITY.md#hydraulic-beam-and-mesh-comparisons)
for the coupled crane. Each circuit uses the previous incoming command, stroke and
stroke rate after initialization. The optional HY02 checkpoint block
preserves these values across restarts. Adding a mount, setting pressures
externally or switching integrators successfully clears that history.
Older readers cannot restore HY02 records.

For hydraulic actuators on free or fixed bodies, call
`world.stepImplicitHydraulics(dt, maxIterations = 50, tolerance = 1e-8)`.
This advances both the mechanical state and the valve and pressure
equations. The return value counts corrections. Failed convergence or
unsupported assemblies leave the state and time unchanged. The implicit
step accepts direct revolute and spherical joints up to 48 independent
constraint rows. Contacts and other joint types are unsupported.
After a successful implicit step, `world.hydraulicJointReaction(id)`
reports world force and torque on body A at its anchor. Ordinary steps
and checkpoint restore clear these reports. To supply an
externally integrated state use `world.setHydraulicState(id, state)` with
`spool` and a three-entry `pressure` array. Regular stepping retains RK4.

### Contact power and work

`world.contactWrench(id)` returns `force`, `torque` and `couple`.
The torque is the moment of the contact forces about the accepted
body center, as in `ChBody::GetContactTorque`. Direct rolling and
spinning couples are separate. Add the two moments for the total.


Call `world.setContactWorkEnabled()` before stepping. Read
`world.contactWork(bodyId)` for power in watts and accumulated work
in joules, separated into force and couple terms. `world.contactPowers()`
uses the contact report order and separates normal, sliding, rolling and
spinning contributions. Positive power adds energy to a body. Integrating
end-of-step power can differ from the kinetic energy change on impact.
The `CW01` checkpoint section restores work and clears instantaneous
power. Disabling the meter discards its totals.

### Mechanical work at motor supports

Use `world.setMotorWorkEnabled(handle)` on a supported speed motor,
then `world.motorWork(handle)` to read effort, measured marker speed,
power and accumulated work. Positive power supplies the two bodies.
Suffixes A and B identify the support and driven body. Work integrates
the accepted end-of-step power. The optional `MW01` checkpoint section
preserves active meters. Disabling a meter discards its totals.

### Groups of swept meshes

Use `world.stepLoadedMeshGroup(dt, maxContactStep, maxSteps)` for two
to sixteen swept meshes under applied forces and torques. Select scalar
mesh contact and `bb-contact` first. This advances discrete substeps
without a free-flight shortcut. It checks surface travel before and
after impulses and rolls back on budget exhaustion. For faces that
start and end a trial separated, a swept interior
crossing triggers a retry with half the interval. Only the discrete solver
applies impulses. Tangencies, winding and contacts at a step boundary
still depend on the discrete collision rules. Sample changing loads at each outer call. On a mesh
body, `inertiaXY: [xy, xz, yz]` supplies signed off-diagonal entries
alongside the local `inertia` diagonal at the center of mass. Read the
original axes with `referenceFrame` after principal-axis conversion.

Loaded groups accept rolling and spinning resistance. Call
`world.stepLoadedMeshGroupWithBalance(dt, maxContactStep, maxSteps)`
to include `bodyImpulses` in body order. Entries contain `linear` and
`angular` contact impulses in world coordinates summed over accepted
substeps. Moments use each pre-step center of mass and include contact
couples. Fixed supports receive reactions. Applied forces and gravity
are excluded. See the [16-step comparison](PARITY.md#mesh-pair-reference-check)
for the effect of exhausting the BB iteration budget on longer runs.

Use `world.setBbContactSettings({maxIterations: 50, recordViolation: true})`
to trace the last accepted coupled BB substep. `contactSolveTrace()`
returns the one-based `bestIteration`, running `relativeResiduals` and
`deltaLambda`. Read `contactSolveStats().converged` separately. The limit
is 1 to 4,096 sweeps with a default of 300. Tracing is off by default.
The optional `BC01` checkpoint section stores nondefault settings.
Restoring a checkpoint clears the trace.

Use `world.stepMeshGroup(dt, maxContactStep, maxSteps)` or Rust
`System::step_mesh_group` for two to sixteen bodies subject to the pair
restrictions below. Among eligible pairs the earliest upper time wins,
with exact ties broken by ascending body IDs. Later steps bound surface
travel across every eligible pair. Simultaneous contacts share one solve.

The result includes `first`, `steps` and chronological `impulses`. Each
entry gives `bodies` in ascending order, the substep start `time` relative
to the call and the world `impulse` on the higher ID. A pair can recur.
The call rolls back on failure, including exhaustion of the 4096 step or
65,536 impulse limits.

### Stepping an isolated mesh pair

For two swept meshes, use `world.stepMeshPair(dt, maxContactStep, maxSteps)`
or `System::step_mesh_pair`. Set scalar mesh contact, `bb-contact` and NSC
with zero gravity and envelopes. Both sweep radii must be positive. At least
one body must move freely. Moving bodies need isotropic inertia. Omit other
mechanisms, external loads, cohesion, compliance and rolling or spinning
resistance. Ordinary `step` remains available for broader scenes.

The first flight ends at the predicted contact or at `dt`. Subsequent
discrete steps limit surface travel and respect `maxContactStep` in seconds.
The step budget includes free flight and ranges from 1 to 4096. The result
reports `first`, `steps`, `loadedSteps` and the total world `impulse` on body 1
in N·s. Last-step reports cover the final substep alone. A failed call
leaves time, loads, reports and solver state intact.

### Continuous translation of triangles and meshes

Use `geometry::triangle_sweep(first, second, travel, radii)` or
`await triangleSweep(source, first, second, travel, radii)`. Give each
triangle as three world points and `travel` as two world displacement
vectors over the step. Use nonnegative sweep radii with a positive sum.
A hit returns the first time fraction from 0 to 1. A miss returns
`Ok(None)` or `null`. The query treats both faces as two-sided and
keeps orientations fixed. It leaves the simulation unchanged.

For indexed meshes use `CollisionMesh::sweep_translation(&other, frames,
travel, radii)` or `await meshSweep(source, first, second, travel, radii)`.
Each JS mesh accepts `vertices` and `triangles`, or flat `positions` and
`indices`, with optional initial `position` and `rotation` (WXYZ). A hit
returns `{fraction, faces}` with zero-based face indices in input order.
Exact ties select the lowest pair in lexicographic order. Invalid geometry
or exceeding the traversal budget returns an error. A miss returns
`Ok(None)` or `null`. Neither query applies an impulse.

For rotating triangles call `geometry::rotating_triangle_sweep` or
`await rotatingTriangleSweep(source, first, second, travel, spin, radii, tolerance)`.
Each JS shape has three local `vertices` and optional initial `position`
and WXYZ `rotation`. The two world rotation vectors in `spin` give total
radians about the translating origins. A hit returns `{lower, upper}` in
step fractions. The upper sample touches or overlaps. The JS default
width tolerance is 1e-9. Unresolved grazing and exhausted subdivisions
raise `RotationSweepError::NonConvergence` or a JS error with code
`SWEEP_NON_CONVERGENCE`. A certified miss returns `Ok(None)` or `null`.

Use `CollisionMesh::sweep_rotation` or
`await rotatingMeshSweep(source, first, second, travel, spin, radii, tolerance)`
for indexed surfaces with the same motion. The result adds `faces`,
the two original indices at the earliest confirmed upper time. Equal
upper times select the lowest index pair. Contacts closer together than
the requested tolerance may have ambiguous ownership. Each traversal
allows up to 262,144 subdivisions with a per-pair limit of 16,384.

### Surface materials and collision filters

Run `node materials.mjs > materials.csv` to slide three blocks over a common floor with friction coefficients 0.1, 0.3 and 0.6. The example compares each speed and stopping distance to the constant-deceleration solution.

```js
world.setNsc({ friction: 1 });
world.setMaterial(block, { friction: 0.3, restitution: 0.2 });
world.setMaterial(floor, { restitution: 0.6 });
world.setCollisionFilter(block, 1, 1 << 0);
world.setCollisionFilter(floor, 0, 1 << 1);
console.log(world.surfaceSettings(block), world.contacts());
```

- `setMaterial(id, options)` replaces all overrides on a body. Omit the options to clear them. Each omitted coefficient uses the current world setting. The pair takes the lower friction coefficient and, for impulse and Hertz contacts, the lower restitution. To enable bounce, both surfaces need a positive restitution, either explicitly or through the default.
- For linear penalty contacts, `stiffness` in N/m and `damping` in N·s/m combine by arithmetic mean. Defaults are 10,000 and 10 respectively. Use `setFriction` for the penalty friction default. All coefficients must be finite and nonnegative. Restitution cannot exceed one.
- `setCollisionFilter(id, family = 0, mask = 65535)` assigns one family from 0 to 15 and a 16-bit mask. A pair is eligible only if each mask includes the bit for the other family. A zero mask disables rigid collisions while leaving the shape visible to lidar. Filters do not disable joints or loads.
- `surfaceSettings(id)` returns the family, mask and explicit material overrides. Checkpoints only add records for bodies that differ from defaults. Files with overrides require a reader with support for this feature.
- `contacts()` returns an array of current geometric contacts, excluding fixed–fixed pairs. Each entry has body IDs `a` and `b`, a world `normal` from A toward B, witness points `pointA` and `pointB`, signed `depth` (negative during penetration, positive across a detected gap) and `effectiveRadius`. Multiple points can belong to one pair. Queries recompute geometry without stepping or applying forces.

Rust callers can set `Body::material`, `family` and `mask` directly. Use `physics::Material::default()` to inherit all coefficients. `System::contacts()` returns a borrowed slice of `physics::Hit` records on success.

### Contact material records and pair composites

`physics::contact_material` holds the single-precision records of ChContactMaterialNSC, ChContactMaterialSMC and ChContactMaterialData, and the pair composites ChContactMaterialCompositeNSC and ChContactMaterialCompositeSMC. The defaults are those of the C++ constructors: friction 0.6, restitution 0.4, and for SMC a Young's modulus of 2e5 Pa, a Poisson ratio of 0.3, kn = kt = 2e5, gn = 40 and gt = 20.

```js
const pair = await combineContactMaterials(wasm, "smc", { youngModulus: 2e7, kn: 1e5 }, { poissonRatio: 0.25 });
const custom = await combineContactMaterials(wasm, "nsc", { compliance: 1e-5 }, {}, { compliance: "min" });
const fromData = await createContactMaterial(wasm, "smc", { mu: 0.35, Y: 3.5e8 });
```

- The default strategy takes the smaller friction, cohesion, restitution, damping factor and adhesion multiplier, adds the NSC compliances in series and averages the SMC stiffness and damping coefficients. `E` and `G` invert the summed surface compliances `(1 - nu^2) / E` and `2 (2 - nu)(1 + nu) / E`.
- The SMC friction `mu` combines the static coefficients only.
- The `laws` argument replaces the law of a group by `min`, `max`, `sum` or `mean`, as a derived ChContactMaterialCompositionStrategy would. In Rust, implement `CompositionStrategy` for any other law.
- A negative or non-finite coefficient, a restitution above one, a Poisson ratio outside (-1, 0.5), a zero modulus and a composite that overflows single precision are rejected. ChContactMaterialData::CreateMaterial rejects data that makes such a material. The C++ stores these values.
- The rigid solver's NSC compliance and damping laws, its SMC effective moduli and its user SMC coefficient means call the same functions; its per-body `physics::Material` friction, restitution and penalty means remain f64 laws of their own. [core_contact_material.rs](tests/core_contact_material.rs) and [its Wasm replay](tests/core_contact_material.mjs) compare 102 rows with the compiled classes with zero tolerance.

### Object identity

Each `physics::Body` carries the ChObj identity (`physics::object::ObjectInfo`): an identifier from one counter starting at 1 (one per process natively, one per Wasm instance), the default name `_obj_<identifier>` and the default tag -1. `Body::clone` follows the ChBody copy constructor (a new identifier, tag -1, the same name), while the step and a clone of the whole system keep identities. `System::search_body` and `search_body_id` port `ChAssembly::SearchBody` and `SearchBodyID`; in JavaScript use `bodyIdentifier`, `bodyName`, `setBodyName`, `bodyTag`, `setBodyTag`, `duplicateBody`, `searchBody` and `searchBodyId`. Names are limited to 4096 bytes. Checkpoints keep names and tags that were set, not identifiers. [core_body_identity.rs](tests/core_body_identity.rs) replays a compiled ChSystemNSC exactly. ChUpdateFlags is not ported: C++ branches only on VISUAL_ASSETS, which refreshes visual models that the Rust system does not hold.

### Fixed and sleeping bodies

A fixed or asleep `physics::Body` is inactive (`Body::is_active`, ChBody::IsActive). As in ChAssembly, the step leaves it out of the dynamics: it keeps its pose and the velocities and accelerations it stores. Springs (ChLinkTSDA) and SMC contacts read those stored velocities, so a fixed floor with a velocity drives a sphere as a conveyor would. The NSC solver and the other force elements see the body at rest. A body released after being fixed continues with the velocity it had. `Body::sleep` (`physics::Sleep`) holds ChBody::SetSleeping and the float thresholds of ChBody::TrySleeping: 0.6 s, 0.1 m/s and 0.04 for twice the largest component of the quaternion rate. `System::set_sleeping_allowed` (`setSleepingAllowed`) runs ChSystem::ManageSleepingBodies before each step. The pass marks the bodies that have been slow for longer than the sleep time, wakes asleep bodies through springs and contacts, and puts the remaining candidates to sleep. As in C++, a spring to a fixed body keeps a body awake, and a contact with a fixed body does not. As in ChContactContainer::AddContact, a contact between two inactive bodies is dropped; a body put to sleep by the pass also loses its contacts in that step, where C++ still reports them. The state vectors (`state_gather` and the residual loads) leave inactive bodies out. The explicit and mesh steppers reject a world with sleeping allowed or a body asleep. With sleeping allowed, a step that has joints or torsion links fails with `Error::InvalidEnvironment`, because their waking is not modelled. A checkpoint is refused while sleeping is allowed or a body's sleep state differs from the defaults (ChBody::SupportsCheckpoint). JavaScript: `setAsleep`, `asleep`, `setSleepLimits`, `sleepingAllowed`. Reference: [core-inactive-body](tests/core-inactive-body.csv).

### NSC restitution

The NSC contact row follows ChContactNSC::ContIntLoadConstraint_C. A contact bounces when the rebound speed `e |vn|` is above `Nsc::bounce_threshold` (ChSystemNSC::SetMinBounceSpeed, in m/s) and the gap closes within the step at that speed (`gap + e vn h < 0`). A bounce asks for a normal speed of at least `e |vn|`. Other contacts settle: the speed may close a gap in one step, and an overlap is recovered at up to the recovery speed limit. The default threshold is 0.15 m/s, the value that ChSystemNSC.h documents. ChContactContainerNSC never initializes the member, and in the reference build it reads 0: set `bounce_threshold` to 0 (`setNsc({ bounceThreshold: 0 })`) to replay such a C++ scene. Reference: [core-nsc-restitution](tests/core-nsc-restitution.csv).

### Body frames

`Body::applied_force_local_to_wrench_parent` and `Body::applied_force_parent_to_wrench_parent` are the two wrench functions of ChBodyFrame: a force in N at a point in m, both in body axes or both in world coordinates, becomes the force and its moment about the body origin in world axes. `Body::point_local_to_parent`, `point_parent_to_local`, `direction_local_to_parent` and `direction_parent_to_local` map points and directions between the body frame and the world. `accumulate_force` and `accumulate_torque` use the same functions, so an accumulator keeps the force in world axes and the torque in body axes, as in C++. A copied body starts with no accumulators, as ChBodyFrame documents; a `System` clone keeps them. In Wasm, `world.bodyFrame(body, force, point)` returns the same values. [core_body_frame.rs](tests/core_body_frame.rs) and [core_body_frame.mjs](tests/core_body_frame.mjs) replay 9 poses with a tolerance of 1e-14 times (1 + |value|); Chrono rotates with the frame matrix and Rust with the quaternion.

### Link constraint masks

`physics::link_mask::LinkMask` and `createLinkMasks(source)` hold the ChLinkMask rows of a link with the ChConstraint flags. A row is active when it is valid and not disabled, redundant, broken or FREE; the flag is cached and recomputed by every setter, so a new row is active before it is valid, and `SetLockMask` on new rows leaves none active until `setValid`. Bilateral counts include FRICTION rows. A copy keeps every flag. The C++ copy leaves the active flags uninitialized, so the table holds no read of them. [core_link_mask.rs](tests/core_link_mask.rs) replays 15 steps.

### Measuring contact forces and torques

To measure the load on a fixed support, step the world and query the support body. Here a 1 kg ball hits a floor 0.25 m from its center at 2 m/s. With restitution 0.5 the impulse on the floor is −3 N·s along Z. Over a 1 ms step that gives a force of −3000 N and a moment of +750 N·m about Y.

```js
const world = await createSystem(source);
world.setNsc({ friction: 0, recovery: 0, restitution: 0.5 });
const floor = world.addBody({ fixed: true, position: [0, 0, -0.5], box: [2, 2, 1] });
const ball = world.addBody({ mass: 1, radius: 0.1, position: [0.25, 0, 0.099] });
world.setVelocity(ball, [0, 0, -2]);
world.step(0.001);
const { force, torque } = world.contactLoad(floor);
console.log(force, torque);
```

- `System::contact_load(id)` returns `Option<physics::ContactLoad>` in Rust. JavaScript's `world.contactLoad(id)` returns two three-component arrays and throws a `RangeError` for an unknown body.
- Both vectors use world axes. Torque is about the body's center of mass at the start of the step. Results sum rigid contacts, including friction. They exclude gravity, joints, applied loads and tire forces.
- Use `System::contact_reports()` or `world.contactReports()` for each rigid witness used by the last accepted step, in solver order. Force acts on body B in world coordinates. NSC reports impulse divided by dt. Torque is the direct couple on B, excluding the force moment. Geometry comes from the start of the step. Previews and rejected steps leave these reports intact. Restoring a checkpoint clears them.
- Use `System::contact_load_at(id, point)` or `world.contactLoadAt(id, point)` to take the moment about any world point. For Chrono’s post-step `GetContactTorque()` on the [sliding mesh](PARITY.md#rigid-mesh-slide-and-release), pass `world.state(id).position`. The shift adds `(startingCenter - point) × force` even if the body has since moved. Invalid points and overflowing moments return `None` or throw `RangeError`.
- The penalty model reports the forces applied at each body's surface point. NSC divides impulses by the step duration. The default solver uses the midpoint between witnesses. The coupled solver uses each body's surface point for both the contact Jacobian and the force moment, matching Chrono. Compare total torque with the C++ contact callback, including its direct torque.
- The last successful step determines the reading. A failed step or a fresh `contacts()` query leaves it intact. A step without contact resets it to zero. The reading is diagnostic and omitted from checkpoints. New and restored bodies start with zero readings.

Run `node contact-load.mjs > contact-load.csv` in the package to measure a tilted cylinder and its support under both contact models. Compare the results with native Rust using `cargo run --locked --example contact_load -- path/to/contact-load.csv` from the source tree.

### Capsule collisions

Use `world.addBody({ mass: 0.5, capsule: [0.1, 0.4] })` to create a solid with a radius of 0.1 m and a straight section of 0.4 m along local Z. The hemispherical ends bring the total length to 0.6 m. Radius must be positive. A zero straight length gives the inertia of a solid sphere. Choose only one collision shape per body. The native constructor is `Body::capsule(mass, position, radius, height)`.

Capsules interact with spheres, oriented boxes, flat-ended cylinders, other capsules and triangle meshes. Parallel contact can produce two contact points, each receiving a separate force or impulse. For nearly parallel capsules the solver projects both axes onto their bisector. Pairs with coincident closest centers can lack a unique normal and produce no force. Box contacts use a minimum translation direction for embedded centerlines. Use small time steps to avoid deep penetration. Capsule checkpoints require a reader with capsule support.

Run `node capsule.mjs > capsule.csv` in the package to track a horizontal capsule dropping onto a floor and slowing from 2 m/s until it rolls without slipping. The script checks the final speed against the prediction from angular impulse and axial inertia, and checks the indentation due to the compliant floor.

### Triangle mesh collisions

In a rigid system, a fixed or moving mesh can contact spheres, oriented boxes, capsules and flat-ended cylinders. By default this square gives one contact on its shared diagonal. With the default penalty law, 0.125 m of penetration produces 1,250 N on the ball during the first step.

```js
const shellWorld = await createSystem(source, [0, 0, 0]);
const floorMesh = shellWorld.addBody({
    fixed: true,
    mesh: {
        vertices: [[-1, -1, 0], [1, -1, 0], [1, 1, 0], [-1, 1, 0]],
        triangles: [[0, 1, 2], [0, 2, 3]],
    },
});
const testBall = shellWorld.addBody({ mass: 2, radius: 0.5, position: [0, 0, 0.375] });
const meshHits = shellWorld.contacts();
shellWorld.step(0.001);
const meshReaction = shellWorld.contactLoad(testBall).force[2];
```

- Supply body-local XYZ vertices and zero-based triangles as above, flat `positions` and `indices`, or the result of `await parseObj(source, text)`. The limit is 65,536 input vertices and 65,536 faces per mesh. Vertices at exactly equal coordinates are welded. For a moving mesh, set `mass` and `inertia` in its principal frame. The defaults are 1 kg and three unit moments in kg·m². The triangles do not determine mass.
- Choose how a rigid mesh contacts spheres, boxes, capsules and cylinders with `world.setMeshContactMode("auto")`, `"patch"`, `"per-triangle"` or `"scalar"`. Read the choice with `world.meshContactMode()`. In Rust set `System.mesh_contact_mode` to `physics::MeshContactMode::{Auto, Patch, PerTriangle, Scalar}`. The default is `scalar`, the Bullet path of ChCollisionSystemBullet, the default collision system of ChSystemNSC and ChSystemSMC. It applies to primitive pairs under NSC with a coupled solver (`bb-contact`, `chrono-psor`, `pjacobi`, `apgd`, and in Rust `Solver::ChronoBb`) and under SMC. With the spring-damper default law or the default `psor` solver, primitive pairs keep the analytic contacts and meshes contact per triangle. `auto`, the default of earlier versions, selects per-triangle contacts for coupled NSC and patches otherwise; checkpoints without a mode record restore it. An explicit choice persists across solver changes and checkpoints. The scalar BB mode also handles direct contacts between boxes and cylinders in supported mixed scenes, including pairs of the same shape. URDF link queries are unaffected.
- For two rigid meshes, `scalar` uses Bullet’s single-precision collision transforms and refreshes up to four contacts per triangle pair. Set a positive sweep radius on each mesh to give the manifold a nonzero breaking threshold. With zero sweeps and zero envelopes the meshes pass through each other. Envelopes alone can produce contacts while the surfaces are separated and still let a frictional plate fall through a narrow strip. Against a single triangle, a multi-face mesh allocates new contacts in Bullet’s spatial tree order. When a face leaves the overlapping region, the last active face takes its place. Checkpoints preserve this order. When both meshes have multiple faces, overlapping triangle pairs retain their reporting order across steps and checkpoints, even on a step with zero contacts. The general compound path supports up to 65,536 overlapping face pairs per body pair, subject to the mesh work budget. If the local bounding boxes separate while world bounds still overlap, the solver refreshes the previous witnesses. Rounding can make a near-tangent contact depend on body insertion order. For crossing edges, scalar mode reconstructs the two closest points using Chrono’s dot products and derives the normal from those points. The other three modes and the standalone mesh-pair query keep double-precision geometry and use cross products for near-parallel edges. See the [moving mesh comparison](PARITY.md#continuous-mesh-pair-impacts).
- Use `world.setCollisionFilter(body, family, mask)` or Rust’s `System::set_collision_filter` to preserve the order of filter changes on bound scalar mesh proxies. Each setter rebinds the proxy, even when restoring an earlier mask. Up to 65,536 calls can be pending before a successful step. Direct assignments to Rust body fields retain only net changes, applied by body ID after setter calls.
- Use `world.setFixed(body, true)` to fix a rigid body and `world.setFixed(body, false)` to release it. The setter preserves stored motion. In native Rust, edit `Body.fixed`. The scalar mesh tree keeps the existing proxy slots through these changes, including when saving before the next step.
- With smooth contact (SMC), `world.setMeshContactMode("scalar")` also tracks contact points between rigid primitives across steps. Both primitives need positive margins for scalar contact. Spheres and capsules use their radii. Boxes and cylinders use their configured rounding margins. A sharp box or cylinder keeps the analytical contact calculation. SMC ignores NSC envelopes and reports only penetrating points, including points that carry zero load during separation.
- For coupled NSC, use `world.setMeshContactMode("scalar")` with `world.setJointSolver("bb-contact")` to track contact order across mesh bodies. The global tree requires at least two colliders drawn from nonempty meshes, spheres, capsules, boxes and cylinders. Bodies without collision geometry, such as joint anchors, do not occupy tree leaves. Older readers cannot load the new `MT04` tree records for scenes containing those bodies. A [mesh with one box or cylinder](PARITY.md#a-box-and-cylinder-sharing-one-mesh) keeps its tree when another collider joins. Older readers reject checkpoints with these two-body tree records. Earlier versions also reject primitive-only tree checkpoints. For the [rolling and sliding sphere replay](PARITY.md#sustained-mixed-friction), set `world.setMeshBoxMargin(floor, 0.01)` and keep both envelopes at zero. The tree supports [all pairings of boxes, cylinders, spheres and capsules](PARITY.md#direct-contacts-with-spheres-and-capsules). Collision masks control which pairs can make contact. The [rounded stack tests](PARITY.md#rounded-stacks-on-a-four-face-floor) compare free motion and simultaneous contacts against C++ over 3,584 steps. The tree also supports a single mesh with [one sphere or capsule](PARITY.md#moving-mesh-with-a-sphere-and-a-capsule). Older readers cannot load the mixed tree records. Meshes with a zero collision mask still influence tree order without producing contacts. Older readers reject tree records containing those meshes. A fixed-only scene also preserves the tree for later insertions. Fixed compound meshes retain child manifolds without producing solver hits. Older readers that require a mover cannot load fixed-only tree records or dispatcher entries for two fixed meshes. Meshes can have different face counts. Two faces meeting at a seam may each report the same corner. Combining those contacts or grouping them by body pair changes the solver rows. In eight [four-face floor replays](PARITY.md#stack-impacts-on-a-four-face-floor), native Rust and Wasm match all 15,790 ordered C++ contacts and all 8,192 iteration counts. Other mixed scenes use approximate global order.
- Use `world.setMeshContactMode("scalar")` or `system.mesh_contact_mode = MeshContactMode::Scalar` to reproduce scalar Bullet contacts between a mesh and spheres, capsules, boxes or cylinders. Each step generates and refreshes at most one candidate per triangle, then passes the reported contacts to the active solver. For a new contact on a multi-face mesh, the primitive and triangle bounds must overlap in both mesh and world coordinates. The two faces of a two-triangle mesh are visited in reverse insertion order. For larger meshes, the local bounding-volume tree determines the initial order. Single precision can change whether a near-tangent contact survives. Single triangles follow body order and compound triangles dispatch mesh first. For spheres and capsules, scalar mode includes the collision envelope in the radius and uses Bullet’s single-precision contact refresh. The `auto` mode retains the analytical distance tests. Each visited triangle replaces its previous contact. A triangle skipped by the local tree can keep a contact while its world bounds still overlap the primitive. Steps and checkpoints preserve [the order of overlapping triangles](PARITY.md#scalar-boxes-and-cylinders-on-a-four-face-fan), including empty slots. Older readers cannot load checkpoints with the new `PC01` section.
- To reproduce the motion of a Chrono NSC scene with the Bullet collision system, set the scalar mode and a coupled solver (`chrono-psor`, `apgd`, `pjacobi` or `bb-contact`); the default envelope `0.03` and rounding margin `0.01` are those of the C++ scene (`setCollisionEnvelope`, `setMeshBoxMargin`, `setMeshCylinderMargin` change them). Bullet reports one witness per pair and keeps up to four in a persistent manifold. On a tire-sized cylinder on a box floor this setting equals the compiled C++ contacts to 2e-16 on 30 static poses and on every step of two rolling sequences of 120 steps ([cylinder-floor](PARITY.md#reference-replays)); like ChCollisionModelBullet, the collision uses the quaternion of a body as set, not a normalized copy and, with the compiled NSC material described below, follows the C++ drop of a tilted cylinder, including its topple, to 3.7e-15 until step 1000 ([cylinder-drop](PARITY.md#reference-replays)). The default `auto` mode with the default solver reports one witness per corner of the contact patch (two at the rim of a cylinder on its side, up to four on a flat face). Its rest heights equal the C++ values (0.467009 against 0.467000 m for the cylinder, 0.474899 against 0.474900 m for a 12-sided prism wheel), and a cylinder dropped with its axis tilted by 0.3 rad topples as in C++, with or without an envelope. Its position differs from the C++ position by up to 1.8e-2 m until step 500. Unlike Bullet, this mode has no rounded rim and keeps no older witnesses.
- `bullet-pairs` replays the Bullet contacts of every ordered pair of sphere, box, capsule and cylinder with the default envelope and margin and nothing else set: 1,280 static poses (faces, edges, corners and sides, over the middle and the edge of the fixed body, from penetration to separation), a trajectory of 20 steps per pair and insertion order that fills the persistent manifold with up to four points, a tilted thin cylinder whose clamped margin, not its rounding, sets the reporting distance, and a sphere that rolls over the fixed sphere, where Bullet clears the sphere manifold in every pass and reports one point. A plate 0.01 m thick, under twice the margin, has a negative core in the compiled class (ChCollisionModelBullet.cpp:136-139); the port clamps its rounding to a tenth of the side, as the header documents, which keeps the counts, distances and face height and moves the point of a flat face along that face by up to 6.3e-4 m. Count, points, normals and distances equal the compiled C++ to 2.2e-16 in Rust and Wasm.
- `bullet-compound` compares a cylinder that a body carries with a shape frame, which Bullet puts in a compound of one child, with the same cylinder added centered. The compiled compound runs the child pair only while the world boxes of the child and of the other shape touch, without the contact breaking threshold of the broad phase. `Aabb::overlaps_inclusive` is that test; on the boxes of `System::model_bounds` it predicts every framed pose without contact. The compound also refreshes its manifold with the transform of the body, so the framed cylinder keeps one contact per step. The physics step does not apply either rule yet.
- With these settings and the material that ChSystemNSC really uses (friction 0.6f and restitution 0.4f, which ChContactMaterialNSC inherits from ChContactMaterial, full recovery, and a rebound threshold of zero), the rigid HMMWV tire that falls 0.01 m onto a box patch ([wheel-patch](PARITY.md#reference-replays), 100 steps of 1 ms) follows the compiled run. ChSystemNSC.h:51 documents a default threshold of 0.15 m/s, but no constructor of ChContactContainerNSC sets `min_bounce_speed` (ChContactContainerNSC.h:149): the compiled threshold is whatever the memory held, and the generator reads zero in each case, which the tilted drop confirms with a bounce at 0.065 m/s. `Nsc::default()` keeps the documented 0.15 m/s; the replays set `bounceThreshold: 0`. The collision uses each quaternion as ChBody stores it: as set, and after a step the product q_old * rel_q of ChBody::IntStateIncrement without a normalization. Tilted, with one contact in each step, the tire matches all 100 steps through the bounce and the second landing: state 4.4e-16, contact point, normal and distance 2.2e-16, force 2.8e-15 relative. Flat, with a persistent manifold of three witnesses, it matches all 100 steps: points 2.2e-16, force 9.8e-14 relative. Tilted with a spin of 50 rad/s about Z it matches all 100 steps (state 4.3e-13), which fixes the instant of the collision. Rolling, it matches until step 89; at step 90 the single witness on the flat side moves 1.3e-5 m along the contact line, less than the C++ moves it itself when the spin of step 46 changes by one unit in the last place. The contact count equals the C++ count on all 400 steps.
- For smooth contact with Chrono’s independent triangle children, use `world.setMeshContactMode("per-triangle")`. Each penetrating triangle contributes a force with a reported effective radius of 0.1 m. The SMC radius override still takes precedence for forces. A sphere centered over a shared edge can receive two forces. Use `patch` to merge shared supports. Only NSC admits contacts at zero or positive gaps.
- Against a primitive, both faces of the surface can collide. A body entirely inside a closed shell can move freely until it touches the surface. Choose a short enough step to avoid crossing a thin surface between samples. The mesh is body A, and penetration gives a negative `depth`. By default a box or cylinder can receive up to four contacts per connected coplanar patch. On concave patches the shared normal is approximate. The mesh witness is offset from the triangle by any applicable physical sweep.
- For spheres, `sweepRadius` offsets both sides of the mesh and rounds the perimeter. Patch mode merges shared witnesses and uses the sphere radius as the effective radius. Per-triangle mode tests each triangle independently, includes exact tangency under NSC, and uses Chrono’s default effective radius of 0.1 m. A square split into two triangles can give two contacts on the diagonal in that mode. With overlapping triangle and sphere bounds, per-triangle NSC can also admit oblique contacts beyond the nominal detection range. Bullet’s extra distance is 30% of the smaller of the mesh sweep plus its envelope and the sphere radius plus its envelope.
- For boxes the mesh sweep offsets the physical triangle, and the NSC envelope extends detection without enlarging the box. Per-triangle mode selects one contact per active triangle. Its choice of contact point on a flat face can depend on body order. With a positive sweep or envelope, per-triangle NSC admits exact tangency at the outer limit. If child bounds overlap, the extra breaking distance is 30% of the smaller of the mesh sweep plus its envelope and the box rounding plus its envelope.
- Use `world.setMeshBoxMargin(boxId, metres)` to round a box’s edges and corners for mesh contact. Read it with `world.meshBoxMargin(boxId)` or use `Body::mesh_box_margin` in Rust. The default is zero. The radius must be finite, nonnegative and smaller than the shortest half-length. Rounding shrinks the inner box by this distance on each face and adds a spherical layer of the same radius. This preserves the overall dimensions and moves tilted corner contacts inward. It applies to both penalty and NSC mesh contacts. Checkpoints preserve the setting. The scalar BB mesh tree uses this rounding for box–cylinder contacts. Two boxes use their full dimensions for face clipping and their margins for retaining contacts. Inertia, rendering and sensor geometry retain the original box.
- Use `world.setMeshCylinderMargin(cylinderId, metres)` to round a cylinder’s rims for mesh contact. Read it with `world.meshCylinderMargin(cylinderId)` or use `Body::mesh_cylinder_margin` in Rust. The default is zero. The value must be finite, nonnegative and smaller than both the radius and half-height. The solver reduces the core radius and half-height by the margin and adds a spherical layer of that thickness. Checkpoints preserve this setting. The scalar BB mesh tree also uses this rounding for box–cylinder contacts. Inertia, rendering and sensors retain the original cylinder.
- Fixed pairs and collision masks are respected. Each detection pass allows 2²⁴ mesh vertices for bounds and 2²⁴ units of mesh work across candidate pairs. Primitive queries charge vertices and faces. Swept mesh pairs charge surface preparation, spatial searches and candidate triangle tests. Box, capsule and cylinder queries also limit adjacency and sorting work to 2²² operations per pair.
- LiDAR, radar and cameras see the same surface from either side. Triangle winding determines shading normals. Soil contact uses the surface unless you supply a separate SCM mesh. The granular DEM solver has its own prescribed mesh API.
- Rust callers construct `geometry::CollisionMesh::new(surface)` from a `surface::TriangleMesh` and assign it to `Body.mesh` with no primitive shape. `Body::new` initializes `mesh` to `None`. Clones share the immutable geometry. Checkpoints store welded meshes in a new body record (tag 4). Older readers reject this record. Primitive records retain their original format.

Run `node mesh-contact.mjs chrono_rs.wasm mesh-contact.bin > mesh-contact.csv` in the example package to roll a sphere along a six-panel channel. Compare all 41 samples and the restart from the source tree with `cargo run --locked --example mesh_contact -- path/to/mesh-contact.bin path/to/mesh-contact.csv`.

### Generating a triangle contact

Use `geometry::TrianglePair::scalar_contact` or `world.scalarTriangleContact` for one triangle against a box or Z cylinder. This query follows the scalar Bullet distance and penetration tests, including exact core tangency. For the distance test alone, `separated_contact` and `world.separatedTriangleContact` take the same inputs and require separated cores.

```js
const primitiveFrame = { position: [0.5, 0.5, 0.203125] };
const hit = world.scalarTriangleContact({
    triangle: [[0, 0, 0], [2, 0, 0], [0, 2, 0]],
    primitiveFrame, half: [0.25, 0.125, 0.1875], meshMargin: 0.03125
});
if (hit) console.log(hit.pointA, hit.pointB, hit.normalOnB, hit.distance);
```

- Supply three mesh-local vertices and the bare core half dimensions in metres. For a cylinder set `cylinder: true` and use `[radius, radius, halfHeight]`. The two world poses `meshFrame` and `primitiveFrame` default to identity. Use unit quaternions.
- Set `meshMargin` and `primitiveMargin` to the respective outer layers including the collision envelopes. Both margins and the breaking `threshold` default to zero. Set `meshFirst: false` for a manifold with the primitive as A. Dispatch order affects rounding and the point selected on a flat feature.
- The returned points are in world coordinates before refresh. The normal points from B toward A. A negative distance indicates penetration including margins. A null result means no contact was found in range. The distance-only query can also return null for touching or intersecting cores. Neither query applies broad-phase culling or changes the system's contact solver.

### Refreshing a cached contact

Use `geometry::ManifoldPoint::from_world` and `refresh` or the corresponding Wasm queries to replay a single Bullet contact. Pass the collision frames in manifold order. The unit normal points from B toward A and stays in world axes. Positions, the breaking threshold and the sum of both safe margins are in metres.

```js
const a = { position: [0, 0, 0] };
const b = { position: [0, 0, 1] };
const cached = world.manifoldPointFromWorld(
    [0, 0, 0.49], [0, 0, 0.5], [0, 0, 1], a, b);
const moved = { position: [0.002, 0, 1] };
const hit = world.refreshManifoldPoint(cached, a, moved, 0.005, 0);
console.log(hit.distance, hit.transverseSquared, hit.retained, hit.reported);
```

The cache stores `localA`, `localB` and `normalOnB`. Refresh returns the new world points, signed normal distance and squared sideways displacement. Bullet retains a point when both normal distance and sideways displacement are at most the breaking threshold. Chrono reports a retained contact only when its signed distance is strictly below the combined safe margin. A zero threshold can discard a penetrating contact due to single-precision rounding. Supply the original witness coordinates and normal for replay. These queries leave the system and its normal collision detection unchanged.

### Updating a four-point manifold

Use `geometry::ContactManifold` or `world.updateContactManifold` to track an ordered pair of collision objects. Each `CachedContact` combines a `ManifoldPoint` with its last signed distance. In JavaScript, pass the returned array into the next call. A null candidate refreshes the existing points without inserting a new one.

```js
const a = {}, b = {};
const candidate = {
    localA: [0, 0, 0], localB: [0, 0, 0.01],
    normalOnB: [0, 0, 1], distance: -0.01
};
let points = world.updateContactManifold([], a, b, candidate, 0.005);
points = world.updateContactManifold(points, a, { position: [0.01, 0, 0] }, null, 0.005);
// The sideways displacement now exceeds the threshold, leaving an empty array.
```

Keep the same body order across calls. A nearby candidate replaces the nearest local anchor on A. When the cache is full, Bullet compares stored depths and patch areas before refreshing the points. This query tracks geometry only. Chrono clears its triangle-versus-convex and triangle-versus-triangle manifolds on each collision pass, so the rigid mesh solver rebuilds those contacts.

### Mesh-to-mesh collision

By default, give one or both meshes a nonnegative `sweepRadius` in metres. The triangle winding defines the outward face for this query. Orient the faces toward each other. A positive gap smaller than the sum of the radii produces a negative contact depth. Two zero-radius surfaces can pass through each other without a contact. Each triangle pair retains up to four contacts. A shared edge can contribute contacts from both of its triangles. Prefer two positive radii when comparing with Bullet. With only one positive radius, Rust retains contacts that Bullet can drop due to roundoff during zero-tolerance refresh. Use small enough timesteps to resolve the contact band before the underlying triangles cross.

```js
const pair = await createSystem(source, [0, 0, 0]);
pair.addBody({ fixed: true, mesh: {
    vertices: [[-8, -8, 0], [8, -8, 0], [0, 8, 0]],
    triangles: [[0, 1, 2]], sweepRadius: 0.125,
} });
pair.addBody({ position: [0, 0, 0.15625], mesh: {
    vertices: [[0, 0, 0], [0, 1, 1], [1, 0, 1]],
    triangles: [[0, 1, 2]], sweepRadius: 0.0625,
} });
const contact = pair.contacts()[0]; // depth = -0.03125 m
```

In Rust set `Body.mesh_sweep_radius` or call `CollisionMesh::mesh_contacts` with the two frames and radii. The sweep radius applies to mesh pairs, spheres, boxes, capsules and cylinders. Sensor geometry and soil rays still use the original surface. A positive sweep radius uses checkpoint tag 5. Zero preserves the previous mesh record.

Run `node mesh-pair.mjs chrono_rs.wasm mesh-pair.bin > mesh-pair.csv` in the viewer directory with fresh filenames. From the source root compare the trace and midpoint restart using `cargo run --locked --example mesh_pair -- path/to/mesh-pair.bin path/to/mesh-pair.csv`.

### Self-contact within a mesh

Use `CollisionMesh::self_contacts(radius)` in Rust or
`world.meshSelfContacts(mesh)` in JavaScript to inspect a surface at its
current vertex positions. This query works in mesh-local coordinates
and leaves the simulation unchanged. A rigid body does not apply contact
forces to itself.

```js
const hits = world.meshSelfContacts({
    vertices: [[-2,-2,0], [2,-2,0], [0,2,0],
               [0,0,1/32], [0.5,0,0.5], [0,0.5,0.5]],
    triangles: [[0,1,2], [3,4,5]],
    sweepRadius: 1/32,
});
console.log(hits[0].faces, hits[0].depth); // [0, 1], -0.03125
```

Each result identifies two zero-based face indices in ascending order.
The normal points from the first face toward the second. Both faces use
the same sweep radius. A zero radius returns no contacts. The query
skips pairs sharing any vertex after exact coordinate welding. This can
also exclude separate parts that have coincident vertices. Each pair
can return up to four witnesses. Invalid inputs and queries exceeding
the work or output limits return `None` in Rust or throw in JavaScript.

### Rolling on a triangle mesh

Lay a cylinder and a capsule across the shared diagonal of two triangles. The dimensions are the radius and the length of the straight section. Local Z runs along each body. The quarter turn about X places both axes parallel to the surface.

```js
const rollers = await createSystem(source, [0, 0, 0]);
rollers.addBody({
    fixed: true,
    mesh: {
        vertices: [[-1, -1, 0], [1, -1, 0], [1, 1, 0], [-1, 1, 0]],
        triangles: [[0, 1, 2], [0, 2, 3]],
    },
});
const wheelId = rollers.addBody({ cylinder: [0.25, 0.75], position: [-0.3125, 0, 0.1875] });
const pillId = rollers.addBody({ capsule: [0.25, 0.75], position: [0.3125, 0, 0.1875] });
for (const id of [wheelId, pillId]) {
    rollers.setOrientation(id, [Math.SQRT1_2, Math.SQRT1_2, 0, 0]);
}
const supports = rollers.contacts();
rollers.step(0.001);
const loads = [wheelId, pillId].map(id => rollers.contactLoad(id));
```

Each body has two contacts, one at either end of the straight section. Each contact contributes 625 N at the default stiffness, for 1,250 N total upward force and zero net torque on each body. You can inspect the individual points in `supports` and the resultant forces and torques in `loads`.

- In Rust, use `CollisionMesh::cylinder_contacts(mesh_frame, body_frame, cylinder)` and `CollisionMesh::capsule_contacts(mesh_frame, body_frame, capsule)`. The mesh is body A in both cases. These direct geometry queries group coplanar triangles so shared edges do not add extra supports.
- Rigid capsules include the mesh sweep on both sides of a triangle. Patch mode keeps both extremes of a parallel support interval. Per-triangle mode handles each triangle separately with an effective radius of 0.1 m and includes exact tangency under NSC. For a parallel interval it uses Bullet’s support search to locate a single contact. Insertion order can change this point and the resulting spin on a single triangle. Multi-triangle meshes dispatch each child mesh-first.
- Rigid cylinders use the physical mesh sweep on the cap, barrel and rim. Per-triangle mode tests triangles separately with an effective radius of 0.1 m. With overlapping child bounds the extra NSC detection distance is 30% of the smaller of the mesh sweep plus its envelope and the cylinder rim margin plus its envelope.
- A capsule with zero straight length behaves like a sphere. For a capsule axis that crosses a triangle, the solver selects one penetration exit. A cylinder has flat circular ends and can rest on an end with up to four contacts on a broad planar patch.
- Mesh contact uses a length tolerance of 128 times double-precision machine epsilon times the larger of radius and half the straight length. Avoid extreme aspect ratios and relying on exact tangency after a transform. A nonzero-length capsule with radius at or below this tolerance is rejected by the mesh query.
- Run `node rolling-mesh.mjs chrono_rs.wasm rolling-mesh.bin > rolling-mesh.csv` in the full package to compare two bodies with the same mass, radius and overall length on a slope. The capsule has less inertia about its axis and accelerates faster. From the source tree, run `cargo run --locked --example rolling_mesh -- path/to/rolling-mesh.bin path/to/rolling-mesh.csv` to check the restart and all 41 samples against native Rust.

### Flat-ended cylinders

Use `world.addBody({ cylinder: [radius, height] })` or `Body::cylinder(mass, position, radius, height)`. The height spans the two flat ends along local Z. Both dimensions must be finite and positive. The principal moments are `m(3r² + h²)/12` across the axis and `mr²/2` about it. `geometry::Cylinder` also provides volume, unit-mass inertia, rotated bounds and contact queries in Rust.

This example puts a small sphere 10 mm into the tread of a wheel with the dimensions of a RoboSimian wheel. The sphere starts at rest and moves outward after one penalty step.

```js
const world = await createSystem(source);
const wheel = world.addBody({ fixed: true, cylinder: [0.12, 0.123] });
const ball = world.addBody({ mass: 1, position: [0.13, 0, 0], radius: 0.02 });
const [hit] = world.contacts();
world.step(0.0001);
console.log(hit.depth, hit.pointA, hit.pointB, world.state(ball).velocity);
```

- The cylinder touches the sphere along +X. The two surface points are at X = 0.12 m and 0.11 m. For a sphere centered inside the cylinder, Rust chooses the nearest exit, favoring a flat end on a tie. The C++ primitive query skips embedded centers.
- In the scalar BB mesh tree, pairs of boxes and cylinders keep up to four points across steps. When both shapes have the same type, the lower body ID comes first. Older checkpoint readers cannot read the optional `PD01` record for these points. Avoid teleporting one body through the other. As in C++, the dispatcher can [retain a stale contact after a jump](PARITY.md#direct-boxcylinder-contacts-on-the-fan) even when the bodies are far apart. Outside that tree, cylinders parallel to a box axis use analytical contacts. Outside the tree, parallel cylinders and capsules also use analytical contacts. A wheel resting on a plane can have two contacts, and a disk resting on a flat face can have four. Other orientations of these primitive pairs use a bounded expanding polytope algorithm with a single contact. This differs from Chrono’s Minkowski portal refinement. Deep overlaps and nearly degenerate geometry can reduce accuracy. Start solids separated and use a small step.
- Sensors see the cylindrical wall and both flat ends. Cylinders use a new body record in checkpoints. Older readers reject these records. Existing sphere, box and capsule records keep their original layout.

Run `node cylinder.mjs chrono_rs.wasm cylinder.bin > cylinder.csv` in the package to compare a rolling wheel and a disk on its flat face. Both start 10 mm above the floor. Friction slows the wheel from 1.5 m/s to a rolling speed of 1 m/s. From the Rust source tree run `cargo run --locked --example cylinder -- path/to/cylinder.bin path/to/cylinder.csv` to compare all 201 samples and resume the checkpoint at 0.25 s.

### Hydraulic cylinders and valves

Run `node hydraulic.mjs > hydraulic.csv` in the package to extend and retract a cylinder lifting a 150 kg mass. The command reverses at 0.12 s. The script checks the spool response against the exact first-order solution, compares two time steps and checks the load impulse against the change in momentum.

```js
import { createHydraulic } from "./chrono.mjs";
const actuator = await createHydraulic(source);
const load = { mass: 150, force: -150 * 9.81, stiffness: 1e5, damping: 4000 };
let state = actuator.initial();
for (let i = 0; i < 1200; ++i) {
    state = actuator.step(state, 0.6, 0.0001, load);
}
console.log(state.stroke, state.speed, actuator.evaluate(state, 0.6).force);
```

- `initial()` returns an independent state. Stroke and speed start at zero. Positive motion extends the rod. The normalized spool starts at zero and the piston, rod and optional line pressures start at 3.3 MPa, 4.4 MPa and zero. Supply all three pressure entries in pascals even when the line is inactive.
- `evaluate(state, command)` returns cylinder force in N, two valve flows and throttle flow in m³/s, spool rate in 1/s and three pressure rates in Pa/s. A positive first flow enters the piston chamber. A positive second flow leaves the rod chamber. Commands are clamped to the interval from −1 to 1.
- `step(state, command, dt)` advances stroke in metres at the supplied constant speed in m/s and integrates the pressures and spool. Passing a fourth argument couples a translating mass in kg. External force in N is positive for extension. A spring in N/m opposes displacement from zero stroke and a damper in N·s/m opposes velocity. All three load terms default to zero.
- Set `pump`, `tank`, `oilBulk`, `hoseBulk` and `cylinderBulk` in Pa and `hoses` as three volumes in m³. The optional `cylinder` object accepts `pistonDiameter`, `rodDiameter` and two initial chamber `lengths` in metres. The last 8 mm of travel engage the end dampers. Steps that close either chamber completely are rejected.
- The `valve` object accepts `frequency` in Hz, normalized `deadZone`, `nominalFlow` in m³/s, `nominalDrop` and linearization `limit` in Pa. The default is a 35 Hz valve rated at 24 L/min at 35 bar. The dead zone uses the C++ constructor value of 0.000001.
- The default model follows `ChHydraulicActuator2`. Set `throttle: true` for `ChHydraulicActuator3` or pass an object with `diameter` in metres, oil `density` in kg/m³, pressure `limit` in Pa and dimensionless `discharge`. As in the C++ equations, the third pressure responds to the valve and throttle flow imbalance without changing the first two pressure rates.
- Both modes use explicit fourth-order Runge–Kutta with a constant command during each step. Stiff hydraulic lines may require very small steps. Check convergence by halving the time step. The model has no cavitation or pressure relief and can produce negative pressures.

Native Rust exposes `hydraulic::Actuator`, `State`, `Load`, `Cylinder`, `Valve` and `Throttle`. Pass stroke and speed separately to `evaluate`, `step` and `step_mass`. The prescribed-speed method returns only the hydraulic state. The coupled method returns the updated hydraulic state, stroke and speed. The native integration tests use eight C++ reference cases for each actuator variant.

#### Hydraulic actuation of rigid bodies

Run `node crane.mjs > crane.csv` to lift and lower a 100 kg payload with a hinged 500 kg boom. This adapts the geometry and loading of `demo_MBS_hydraulic_crane.cpp` to a shorter valve cycle. The script checks joint alignment, angular impulse, spool motion and cylinder kinematics.

```js
const world = await createSystem(source, [0, 0, -9.81]);
const base = world.addBody({ fixed: true });
const piston = world.addBody({ mass: 150, position: [0, 0, 1] });
const lift = world.addHydraulic(base, piston, {
    anchorA: [0, 0, 0.2], anchorB: [0, 0, 0],
    pressure: [4.163e6, 3.461e6, 0], spool: 0,
});
world.setHydraulicCommand(lift, 0.35);
world.step(0.0001);
const { stroke, speed, force, pressure, spool } = world.hydraulicState(lift);
```

Each anchor is a local offset in metres from its body's center of mass. Defaults are zero. Use distinct bodies and separated anchors. The initial separation defines zero stroke. Positive force pushes the anchors apart. Both hydraulic APIs accept the same circuit options, initial `spool` and three-entry `pressure` array. A mounted actuator holds its command until changed, starting at zero.

Rust provides `System::add_hydraulic`, `set_hydraulic_command` and `hydraulic_state`. Each step applies equal and opposite forces at the anchors using the initial pressure and speed, including the moments about both centers of mass. The circuit advances by RK4 at that speed while the rigid solver handles gravity, contacts and joints. This explicit coupling is first-order overall. Halve the time step to check convergence. A failed step preserves the previous state, including when the resulting pose would empty a chamber. Standalone rigid checkpoints preserve the anchor geometry, reference length, circuit, command and fluid state. Older readers cannot load checkpoints containing hydraulic mounts.


### Quaternion values and standalone JSON records

`createQuaternionOps(source)` works on scalar-first `[w, x, y, z]` values.
It exposes algebra, angle and rotation-vector conversions, Cardan angles and
the named Chrono constants. Rust uses `Quat::ZERO` for the null quaternion
and `Quat::default()` for the identity.

Use `loadMathArchive(source, text)` and `writeMathArchive(source, name, kind, value)`
to exchange one named `vector2`, `vector`, `quaternion`, `frame` or `movingFrame` by value.
Rust uses `chrono_archive::MathArchive`. Standalone quaternions may have arbitrary
finite components. Frames need unit rotations. Moving frames can preserve raw
quaternion derivatives or be written with parent-axis angular rates.
The reader supports version-zero double-precision Chrono JSON records in the
tested GCC and Clang spelling.

Use `loadFrameArchive(source, text, ["links", "anchors"])` to read
multiple named arrays of shared moving frames in Chrono extraction order.
Each result has a `name` and a `frames` array with nullable entries.
References point to the same JavaScript object across arrays. Pass the
array of groups to `writeFrameArchive(source, groups)`. Rust uses
`chrono_archive::FrameArchive` and zero-based indices into `frames`.
The writer allocates new Chrono IDs in first-use order. Forward references,
external IDs and heterogeneous arrays are unsupported.

### Archive formats and text writers

`chrono_serialization::xml` converts between ChArchiveXML text and the JSON
archive text, so every class that reads and writes JSON archives also reads and
writes XML. `_type` and the ID members are attributes, and array elements are
children named `0`, `1`, and so on. XML stores no scalar types: a text that reads
as a number or `true` or `false` becomes one, unless its member is in
`XmlOptions::string_keys`. An empty element is an empty array, or an empty
object when its member is in `XmlOptions::empty_object_keys`. The writer escapes
`&`, `<` and `>`, which C++ does not. A member name that is not an XML name,
such as one with a space, is rejected. In JavaScript use `xmlArchiveToJson` and
`jsonArchiveToXml`.

`chrono_serialization::model` is the name-value model of `ChArchive.h`: a
`NameValue` (`ChNameValue`) holds a `Value` (`ChValue`: the ten scalar types, an
`EnumMapper`, a `GetSet` pair, a container, an object by value, a shared or raw
`Pointer`, or a `VersionWrite` call), and the `ClassObject`s of an `Archive`
carry the typeid name, the registered name and version, `GetTag`, `SetTag` and
`ArchiveContainerName`. `ArchiveOut` walks a value as `ChArchiveOut` does: object
IDs from 1,000,000,001, `cut_all_pointers`, `cut_shallow_pointers`,
`cut_pointers`, `empty_shallow_containers`, `unbind_external_pointer`,
`external_tags`, `use_gettag_as_id` and clustered class versions. The heads are
`ascii::ArchiveOutAscii` (the exact text of ChArchiveOutASCII),
`explorer::ObjectExplorer` (ChObjectExplorer: `fetch_value`, `fetch_values` with
`*`, `?` and quoted user names, `is_object`) and `utils::PointerMap` and
`utils::SetUniqueTags` (ChArchiveUtils). `compiled_quirks` reproduces the
compiled classes where they contradict their documentation or crash: the tag ID
without its documented negative sign, the tag read through a null pointer, the
explorer that never finds a `bool`, stops at the first string, returns spurious
inner containers and follows null pointers, and the unique tags that test the
by-value flag for pointers. A walk visits at most `MAX_STEPS` values. In
JavaScript `archiveAscii`, `exploreArchive`, `archivePointerMap` and
`archiveUniqueTags` take the JSON form of `model_json` (`rust/tests/archive_model.rs`, `.mjs`).

`chrono_serialization::archive_in::ArchiveIn` is `ChArchiveIn` with the reader of
`ChArchiveInJSON`: `read_json` reads a ChArchiveOutJSON document into the values
of a model as the `ArchiveIn` functions of its classes do, with the exception
texts of the compiled reader. A pointer written in full creates a copy of a
template of `templates` (the class factory for a registered `_type`, else `new T`
of the static type), `_reference_ID` and `_external_ID` bind objects read before
or rebound with `rebind_external_pointer`, and an object whose ID is external is
read and dropped when `on_external_conflict_rebind` is set
(`counter_external_conflict_rebind`). After `try_tolerate_missing_tokens(true)` a
missing member keeps its value, except standard containers, which are cleared;
`ArchiveIn::binary()` has the tolerance of ChArchiveInBinary, which cannot
tolerate. A refused read leaves the model and the reader unchanged. A `std::map`
sorts its pairs by key and keeps the last value of a repeated key; a
`std::unordered_map` keeps one pair per key and a `std::unordered_set` the first
of equal items; other items keep the order of the document. The C++ standard does
not specify the order of hashing; libstdc++ iterates int keys inserted as 1, 2, 3, 7, 4
in the order 4, 7, 3, 2, 1, which the port does not reproduce. A repeated JSON key is kept and the first is
read, as RapidJSON does. Documents are at most 1 MiB. In JavaScript use `readArchiveJson`
(`rust/tests/archive_in.rs`, `.mjs`).

`ArchiveIn::xml()` with `read_xml`, and `readArchiveXml` in JavaScript, are
`ChArchiveInXML`: a ChArchiveOutXML document is parsed as `rapidxml::parse<0>`
parses it and each text is read by the C++ type of its value
(`chrono_serialization::rapidxml`, `number_text`). The compiled reader is lenient, and
the port reads what it reads: text behind a number is ignored (`12abc` is 12), a
minus sign wraps an unsigned number, an empty text and `t` are true, `</c>` closes
`<b>`, and a string ends at its first child element or NUL. The members and items
are found by name, so their order does not matter. Use `xml_to_json` instead for a
strict reader that needs no model.

`chrono_serialization::binary` reads and writes ChArchiveOutBinary streams.
The layout is little endian with a 64-bit `size_t`: one byte for `bool` and
`char`, four bytes for `int`, `unsigned int`, `float` and enums, eight bytes for
`double`, a `size_t` count before each array and a `size_t` length before each
string. The width of `unsigned long` is four bytes on Windows and eight bytes on
Linux and macOS: pass `LongWidth`. A stream has no names and no types, so each
class needs a `Shape` with its member order and C++ types. The shapes that exist
are ChVector2d, ChVector3d, ChQuaterniond, ChCoordsysd, ChFramed and
ChFrameMovingd. Their streams equal the C++ bytes. Pointers, tracked objects and
system classes are not encoded: use JSON or XML for them. A truncated stream,
extra bytes, a nonfinite number, a count larger than the bytes left and a wrong
class are rejected as a whole. In JavaScript use `writeMathArchiveBinary` and
`readMathArchiveBinary`.

`chrono_io::csv::CsvWriter` follows ChWriterCSV and `chrono_io::utils` writes the
ChUtilsInputOutput text: body checkpoints, `WriteMeshPovray` and
`WriteCurvePovray`. `chrono_postprocess::gnuplot::GnuPlot` builds the ChGnuPlot
script. These types return text and never write files or start processes.
`cxx_text` prints reals as `ostream` and `std::to_chars` print them. In
JavaScript use `writeCsv`, `writeMeshPovray`, `writeCurvePovray` and
`writeGnuPlot`.

Every ChGnuPlot command matches the compiled class byte for byte
(`gnuplot_script.rs`). The compiled `SetColorSequence(2)` sets linetype 6
twice and never linetype 7; `GnuPlot::set_compiled_quirks(true)`, or the
program line `compiled_quirks 1`, writes it so. A rejected output call keeps
the script and the pending plots.

### HDF5 files without the HDF5 library

`hdf5::File::parse` reads an HDF5 file held in memory: superblock versions 0 to 3,
symbol-table groups and compact link messages, compact, contiguous and
chunked datasets (version 1 B-tree, single-chunk, implicit and unpaged
fixed-array indexes), the deflate and shuffle filters, integers and IEEE floats
of either byte order, fixed and variable-length strings, compound types and
attributes. Anything else, such as dense link storage (groups of more than 8
links written with `libver` v108 or later), soft links or szip, is refused with
`hdf5::Error::Unsupported` naming the structure. The bytes are untrusted: every
offset and count is checked against the file length, decoded data is limited to
16 MiB per data set (and to 2 Mi elements, so that the `f64` copy is
bounded too), and loops in headers and B-trees are refused. The chunks of a grid
are visited one at a time with one bit each to find a chunk stored twice, so a
grid of one-element chunks costs no more than its data
([hdf5_limits.mjs](tests/hdf5_limits.mjs): 18 MiB of Wasm memory for 16 MiB of
data, 74 MiB before). A float type must place its sign at the top bit, and
`Value::to_i64` refuses an unsigned 64-bit value above `i64::MAX`
([hdf5_limits.rs](tests/hdf5_limits.rs)).

`chrono_io::utils_hdf5` holds ChUtilsHDF5's `ReadDouble`, `ReadVector` and
`ReadMatrix`. The C++ sizes its buffers from a two-element `dims` array, so a
scalar or rank-1 dataset gives an empty result after a buffer overrun. Here such
a dataset is a vector or a one-column matrix; `Quirks { compiled: true }` returns
the empty C++ result. In JavaScript use `readHdf5(source, bytes, path, { kind })`.

`hdf5::Writer` writes the files that libhdf5 1.10 writes by default: superblock
0, symbol-table groups, contiguous datasets of doubles and of compound records,
and double and variable-length string attributes. `chrono_io::output_ascii` and
`chrono_io::output_hdf5` are ChOutputASCII and ChOutputHDF5 in `FRAMES` and
`SERIES` mode. A `Components` record holds the values the C++ getters return,
so any simulation can fill it. The text equals the C++ stream byte for byte;
h5diff and h5py find the HDF5 files equal to those of the C++ library. C++
writes every component set after the first into the first set's data set and
writes four uninitialized padding bytes after each record identifier. Here each
frame holds every set and the padding is zero; `compiled_quirks(true)` keeps the
compiled data sets. A channel or component count that changes in `SERIES` mode
is refused, where C++ aborts or reads past its buffers. Run
`bash src/tests/rust/output-hdf5.sh BUILD OUT [RUST]`. In JavaScript use
`createOutput(source, { format, mode })`, then `write` and `finish`. The
`exchange-output` tables (two meshes, one unnamed, an unsupported node left
out, `-0` reactions, three frames) replay through the same writer, byte for
byte. One write holds at most 16384 component sets, components, nodes and
channels and 65536 violations, the `SERIES` buffers at most 2^20 numbers, a
`FRAMES` text or HDF5 file at most 16 MiB, and a Wasm write document at most
8 MiB and 2^19 JSON values, counted before it is parsed (enough for 4096 bodies
or 16000 FEA nodes with 17-digit numbers); a write past a limit is refused with
the database unchanged (`tests/output_limits.rs` and `.mjs`, which also read the
Wasm memory).

`exchange_povray::PovRay` writes the ChPovRay files: the main script, the
ini file, the asset file with materials and shapes (spheres, ellipsoids,
cylinders, boxes and triangle meshes), and for each frame the scene script,
the particle data and the contacts. Items are plain records with ids that
name the POV macros. The template text is copied as given, with assets
embedded in each frame every frame defines the materials it uses, and every
shape instance is placed at its own frame; set `compiled_quirks` to get the
C++ files, where the template loses its white space, frames after the first
call material macros they do not define, a shared shape keeps the frame of
its first instance, the cylinder loses its position, the ellipsoid scales its
centre and loses its rotation, the mesh loses its frame, and the up vector
of an item camera is moved by the item position (ChPovRay.cpp:688 transforms
it as a point; by default it only turns with the item). In
JavaScript use `writePovRay(source, program)`.

### JSON motor archives

`chrono_archive::SystemArchive` reads initial `ChSystemNSC` JSON documents
following the flywheel example in `demo_CH_archive.cpp`. Pass the JSON
text to the Wasm wrapper. In this example the motor uses a constant speed.
Find the speed function by object ID so an edit also reaches any other
motor referring to the same function.

```js
import { loadSystemArchive } from "./chrono.mjs";

const model = await loadSystemArchive(source, text);
const { functionId } = model.motors[0];
const [speed] = model.sample(functionId, 0);
model.setConstant(functionId, -speed);
const edited = model.toJson();
const { time, bodies, torques } = model.step(1 / 128);
```

`bodyIds` follows assembly order. Each motor has `id`, `first`, `second`
and `functionId`. `state()` returns time, world body positions, WXYZ rotations,
linear and angular velocities and motor torques in link order. Positive
speed rotates the first body relative to the second around joint Z.
`reset()` and successful constant edits restart at time zero. `toJson()`
always writes the initial assembly including edits. The simulation clock
and the current body state stay out of that document.

In Rust, call `SystemArchive::parse(text)`, then `simulation()` to obtain
an independent rigid system. Earlier simulation instances retain their
commands when the archive changes. This example writes JSON suitable for
`ChArchiveInJSON`. Append a constant function ID and speed after `--`
to update a command before export.

```sh
cargo run --locked --offline --example system_archive < rust/tests/core-archive-0.json > flywheel.json
```

- The reader accepts up to 4 MiB of UTF-8, with positive signed 32-bit
  object IDs and the version tags in the [Linux C++ fixtures](PARITY.md#system-archive-exchange).
  It rejects duplicate IDs, unresolved or mistyped references, unsupported
  versions and unknown fields. Object key order can change on export.
- The supported assembly starts at rest. Bodies have positive mass and
  diagonal inertia. Speed and angle motors and passive Z hinges form
  trees. Each rotor has
  exactly one path to a fixed support and can drive other rotors.
  Local markers may be displaced. Their world
  positions, orientations and quaternion signs must agree at setup, and
  marker Z may be inclined to the body inertia axes. Incident axes on
  each moving body must be parallel. Live checkpoints retain orbital
  velocity and the actual separation of the markers. The reader checks
  the previous step’s constraints, including clamped drift recovery.
  Attached `ChForce` records may apply forces and moments with world or
  body coordinates. `appliedLoad(index)` on the archive simulation sums
  these records for the zero-based body index. It excludes gravity and
  reactions. For a nonstiff `ChLinkRSDA` aligned with a supported motor
  or passive hinge, `springState(index)` returns the unwrapped angle,
  deformation, speed and torque. Relative increments must stay below
  half a turn. For a torque motor use `torqueMotorState(index)` to
  read the command and spindle reaction separately. `linearSpringState(index)`
  reads a nonstiff `ChLinkTSDA` between distinct attachment points.
  For collision-free `ChSystemSMC` assemblies, `smc()` reads the
  contact settings and the settings editor exposes `setSmc`. An
  imported law can be tested independently on a sphere pair.
  Custom torque functions, collisions, visual models,
  shafts and meshes are excluded.
- `sample(id, time)` returns the value and three derivatives for constants,
  ramps, sines, polynomials, Poly23, Poly345, cycloidal, constant
  acceleration and operator graphs. Use `set_polynomial` or `setPolynomial`
  to supply 1–64 coefficients in ascending powers. Use `set_height` or
  `setHeight` for the signed displacement of the other four new profiles.
  Initial graph edits apply to every alias. For the whole motor tree,
  `step(dt)` evaluates each speed command at the start of
  the step. Only the current value is needed. If any command is undefined,
  the step fails and leaves the time, motion and torques unchanged.
  `setConstant` accepts a constant command or a constant operand in a graph.

#### Angle commands

Initial systems can mix `ChLinkMotorRotationAngle` and
`ChLinkMotorRotationSpeed` and share a command between them. In link
order, `SystemArchive::motor_kind(index)` returns `Some(MotorKind::Angle)`
or `Some(MotorKind::Speed)`. The corresponding JS method
`motorKind(index)` returns `"angle"` or `"speed"`. For an angle motor,
`sample` gives radians before addition of `rot_offset`. Keep the initial
`mrot` zero. The signed quaternion error matters, so adding a full turn
to the command can change the Jacobian. The step rejects a singular
error quaternion (absolute scalar component at most 1e−12) without
advancing. JSON export preserves the original phase and shared references.
Both motor kinds support live checkpoints, including mixed systems.
The reader validates the last angle step by unwinding its rotation.
A single increment of at least half a turn makes the turn count
ambiguous. Such a last step fails import. During a live run it disables
further checkpoint export until reset. Many smaller steps may accumulate
multiple turns.

#### Resuming a motor checkpoint

Use `SystemArchive::from_checkpoint(text)` in Rust or
`loadSystemCheckpoint(source, text)` in JavaScript for a C++ JSON
checkpoint saved after a completed step. The same restrictions on the
assembly apply. The reader checks the saved angle against the joint
frames and the spin against the command at the start of the last step.
The [shared ramp checkpoint](tests/core-resume-3.json) is an example.

```js
import { loadSystemCheckpoint } from "./chrono.mjs";

const resumed = await loadSystemCheckpoint(source, text);
const restored = resumed.state();
const next = resumed.step(1 / 128);
const forChrono = resumed.checkpointJson();
const continued = await loadSystemCheckpoint(source, forChrono);
```

The restored state includes the clock and velocities. Torques start at
zero until the next successful solve. `reset()` returns to the saved
state. Checkpoints reject command edits. `toJson()` writes the loaded
checkpoint with the signed angle in each speed motor’s `rot_offset` field and
unchanged angle command offsets for
the [C++ restart](PARITY.md#system-archive-exchange). Steps taken after
loading leave that document unchanged.

Use `Simulation::checkpoint_json()` in Rust or `checkpointJson()` in
JavaScript to save the **current** state. Each successful step updates
the clock, last time step, step count and signed angle of every motor,
including complete turns. Save after at least one successful step since
loading, resetting or editing. A failed step leaves the last successful
state available. The writer validates the new checkpoint before returning
it. It returns `None` in Rust or throws `RangeError` in JavaScript if
the state cannot be saved. The document limit is 4 MiB and the largest
step count is 4,294,967,295.

The example accepts `--save STEPS DT` with `DT` in seconds. These commands
save the ramp after four steps, then continue for two more and save again.
Use `--resume` alone to correct a checkpoint without stepping.

```sh
cargo run --offline --locked --example system_archive -- --save 4 0.0078125 < rust/tests/core-archive-3.json > step4.json
cargo run --offline --locked --example system_archive -- --resume --save 2 0.0078125 < step4.json > step6.json
```

### Industrial robots

Use a joint trajectory to sample a six-axis arm halfway through a move.
Lengths are in meters, joint angles in radians and durations in seconds.
The tool frame contains XYZ position and a WXYZ quaternion.

```js
import { createIndustrialArm, createJointTrajectory, createSphericalArm } from "./chrono.mjs";

const arm = await createIndustrialArm(source, { lengths: [0.18, 0.25, 0.317, 0.258] });
const move = await createJointTrajectory(source, {
    duration: 2, law: "poly345",
    waypoints: [Array(6).fill(0), [0.2, 0.4, -0.6, 0.1, 0.3, -0.2]],
});
const q = move.evaluate(1);
const { tool, centers, compensation } = arm.sample(q);
const kinematics = await createSphericalArm(source, {
    frames: arm.frames, verticalAngles: [0, Math.PI / 2],
});
const pose = kinematics.forward(q);
```

The arm dimensions are shoulder height, upper arm, forearm and tool length.
The optional `base` is a frame with unit rotation. The six moving bodies
default to 1 kg each. Supply `masses` in shoulder-to-tool order to change
them. `sample(q, gravity)` returns the world tool frame, six world centers
of mass and the six motor torques in N·m needed to **hold** that
configuration. Gravity defaults to `[0, -9.81, 0]` in m/s². The calculation
excludes inertial loads, external forces and contact.

To include inertia, use `IndustrialArm::inverse_dynamics` or
`arm.inverseDynamics(q, rates, accelerations, gravity, wrench)`. The six
angles use radians and derivatives use seconds. The optional wrench has
world `force` in N, world `moment` in N·m and a tool-local `offset` in m
from the tool center. In Rust use `inverse_dynamics_loaded` with
`ToolWrench`. Motor torques are in shoulder-to-tool order. The fixed-base
model uses unit isotropic central inertia for each arm link.

Use `arm.with_payload(mass, offset, inertia)` or pass
`payload: { mass: 2.75, offset: [-0.12, 0.08, 0.155], inertia: [0.04, 0.065, 0.085] }`
to `createIndustrialArm`. Use a positive mass in kg and give the center of
mass and diagonal central inertia in tool axes (m and kg·m²). Omitting
inertia in JS gives a point payload.

- `createScaraModel(source, { lengths, base, masses })` takes dimensions
  `[H, L1, L2, D, L3]`. It rotates the optional base from Z-up to Y-up.
  The five optional masses include the fixed base. Pass three angles and
  screw travel in meters to `sample(q, gravity)` for body and marker frames,
  tool pose, combined center of mass, potential energy and compensation
  (three torques and one force). The SCARA loads come from gravity alone.
- `createScara(source, { frames: model.frames, lengths: model.lengths })`
  exposes `forward(q)` and `inverse(target, rightElbow = true)`.
  The spherical arm also exposes `link(q, index)` for frames 0 through 6.
  Both analytical solvers clamp unreachable positions. SCARA uses rotation
  magnitude and a world Z offset. The spherical solver fixes the sixth
  angle at wrist lock and can change orientation at negative wrist lock.
  Always compare `forward(inverse(target))` with the requested pose.
- `createNumericalArm(source, frames)` takes absolute home frames for
  1–64 revolute joints followed by a tool frame. Use `forward(q, link)`
  or `inverse(target, initial, { tolerance, maxIterations, substeps })`.
  Defaults are 1e-6, 10 and 0. Positive substeps allow a retry with
  interpolated targets. For more than six joints the first six Jacobian
  columns must be independent and the remaining angles retain their
  initial values. Failure raises a RangeError. C++ can return the seed.

Both trajectory constructors accept `duration`, `waypoints`, optional
positive segment `durations` summing exactly to the total, and a `law`
of `linear`, `poly345`, `constAcc` or `cycloidal`. Automatic timing weights
segments by distance and requires distinct consecutive positions.
For a pure rotation, set durations explicitly.

- `createJointTrajectory` returns displacements **relative to the first
  waypoint**. Add the first configuration for absolute angles.
  `sample(t)` includes velocity, acceleration and jerk for each axis.
- `createPoseTrajectory` accepts frame waypoints and combines
  `position` (`line`, `bspline2`, `bezier`) with `rotation` (`bspline1`,
  `bspline2`, `squad`). Use unit quaternions and at least three poses for
  quadratic splines. Chrono uses the rotation timing law for both channels.
  Set `piecewise: true` to repeat the profile on each leg. `parameter(t)`
  returns the curve parameter and `evaluate(t)` returns the pose.

The final boundary is excluded. At the end of the sequence, joint
displacements return to zero and tool motion returns to its first pose.
See the [reference comparisons](PARITY.md#industrial-robot-comparisons).

### Robot actuation

`createRobotActuation` follows `ChRobotActuation`. It drives the motors of a
robot from text tables. Each table line holds a time in seconds and one value
per motor.

```js
import { createRobotActuation } from "./chrono.mjs";

const driver = await createRobotActuation(source, {
    motors: 3, start, cycle, stop, repeat: true, offsets: [0.5, 0.75],
});
for (let t = 0; t <= 8; t += 1 / 16) {
    const { phase, change, actuation } = driver.update(t);
    if (change) console.log(t, change.from, "to", change.to);
}
```

- The phases are `pose`, `hold`, `start`, `cycle` and `stop`. `pose` scales the
  first table line by a logistic function. `hold` keeps that line.
  `start` and `cycle` interpolate linearly. `stop` keeps the last interval.
- `cycle` is required. `start` and `stop` are optional. A table must have two
  lines or more, the same number of values on each line, finite numbers and
  increasing times. The constructor rejects other tables.
- `offsets` is `[pose, hold]` in seconds. The default is `[1, 1]`.
- `repeat: true` restarts the cycle table at its end. `change` then has
  `from` and `to` equal to `cycle`.
- `setDrivingMode(true)` and `setActuation(values)` replace the table values
  with external actuations. `setPhase(name)` forces a phase.
- A table that ends in a newline ends the stream one read later than a table
  without one. The driver reproduces this effect.

Native Rust provides `robot::RobotActuation`. See the
[reference comparison](PARITY.md#reference-replays) `robot-actuation`.

### Turtlebot

`createTurtlebot` builds the Turtlebot 2 of `TurtleBot`: 26 bodies, 40 links
and two wheel speed motors. The mass, center of mass and inertia of each body
come from its OBJ mesh at the part density. The eight meshes together take at
most 8 MiB of text (1.6 MB in the data files); the largest accepted input needs
18 MiB of Wasm memory ([wasm_import_limits.mjs](tests/wasm_import_limits.mjs)).

```js
import { createTurtlebot } from "./chrono.mjs";

const robot = await createTurtlebot(source, { chassis, activeWheel, passiveWheel, rodShort, rodLong, plate1, plate2, plate3 },
    { position: [0, 0, 0.05], gravity: -9.81 });
robot.setMotorSpeed(-Math.PI, "left");
const state = robot.step(1 / 512);
console.log(state.left.speed, robot.parts()[0].mass, robot.links().length);
```

- Each mesh option holds the text of a file in `data/robot/turtlebot`.
- `parts()` lists the bodies in C++ order with the mass, reference frame,
  center of mass and world inertia. `links()` lists the 40 links with their
  world frames.
- `step(dt)` advances the robot with a PSOR solver and returns the wheel and
  chassis motion. `setSolverSweeps(n)` sets the PSOR sweeps (2000 by
  default). The rigid joints are redundant, so an unconverged iterate depends
  on the row formulation: at 2000 sweeps the C++ itself moves by 5e-4 when
  the sweeps rise. Both converge to one result: at 80000 sweeps 64 steps
  match the C++ to 2.2e-11. The replay uses 20000 sweeps, 2.3e-9 from that
  result.
- Collision shapes are not modeled.

Native Rust provides `robot::turtlebot::Turtlebot`.

### Curiosity and Viper rovers

`createCuriosity` and `createViper` build the rovers of `Curiosity` and
`Viper`: the bodies with their mass properties, the links with their world
frames, and the driver `Update` of the C++ classes. Mesh parts take their
mass from the collision meshes at the part density, with the polynomial
surface integrals of the C++ mesh class.

```js
import { createViper } from "./chrono.mjs";

const rover = await createViper(source, { chassis, wheel, upperLeft, upperRight, lowerLeft, lowerRight, uprightLeft, uprightRight },
    { position: [0, 0, 0.5], drive: "speed", ramp: 1, speed: Math.PI });
rover.setSteering(0.2);
const command = rover.update(0.5);
console.log(command.drive[0], command.steer, rover.parts().length, rover.links().length);
```

- Each mesh option holds the text of a file in `data/robot/viper/col` or
  `data/robot/curiosity/col`, at most 4 MiB in all. Curiosity reads only
  the rocker, bogie and differential meshes; its chassis, uprights and
  wheels have fixed masses.
- `drive` is `"speed"` (a ramp to `speed` over `ramp` seconds), `"direct"`
  (`setDriveSpeed`) or `"dcMotor"`, which returns a load for each drive shaft
  from the shaft speeds passed to `update`.
- `update(time)` returns each drive setpoint with its two backward
  derivatives, the steering angles after the limit (85 degrees for
  Curiosity, 30 for Viper), the Viper lift angles and the shaft loads.
- Curiosity steers its back wheels through the bogie motors. The C++
  `SetSteering(angle, C_LB)` writes past its four-element array instead.
- Stepping, terrain contact and collision shapes are not modeled.

Native Rust provides `robot::curiosity::Curiosity` and `robot::viper::Viper`.

### RoboSimian

`createRoboSimian` builds the quadruped of `RoboSimian`: the chassis, the
optional sled and the ten bodies of each limb with their tabulated mass
properties, the welds and joint motors with their world frames, and the
driver part of `DoStepDynamics` over the 32-motor tables of
`data/robot/robosimian/actuation`.

```js
import { createRoboSimian } from "./chrono.mjs";

const robot = await createRoboSimian(source, { position: [0, 0, 1], sled: true, wheelMode: "speed" });
await robot.setDriver({ start, cycle, stop, repeat: true, pose: 1, hold: 0.5 });
const { phase, motors } = robot.update(0.25, 0.005);
console.log(phase, motors[0], robot.masses().robot, robot.links().length);
```

- `update(time, step)` advances the `ChRobotActuation` phases and returns
  the value and the two backward derivatives of each motor function, eight
  per limb in FR, RR, RL, FL order. Each motor receives the negated table
  value, as `RS_Limb::Activate` sets it.
- With `wheelMode: "angle"` the wheel speeds of the tables are integrated
  into wheel angles. The C++ writes those angles into the actuation vector
  of the driver, so after the start-to-cycle change, each cycle restart,
  the end of a cycle table that does not repeat and in driving mode
  (`setDriver({ drivingMode: true })` or `setDrivingMode`) it integrates
  the last angle instead of the speed; `setCompiledQuirks(true)`
  reproduces that.
- The C++ `GetMass` crashes without the sled; `masses()` leaves the sled
  out. Tables are limited to 16 MiB of text and 65536 lines.
- `step(dt)` runs `DoStepDynamics` in the air: the driver, the motor
  functions and one step of the bodies, welds and joint motors, with gravity
  along -z (`setGravity`, `setChassisFixed`). `state()` returns every body;
  `translate(shift)` moves them all, as `Translate` does.
  Without a driver 400 steps match the C++ to 1e-11. With the driving
  tables they do too, except near the fastest swing of the pose phase and
  at the change from Hold to Start, where they stay within 7.0e-10.
  `motorAngles()` gives `GetMotorAngles` and `GetMotorOmegas`. An angle
  motor, and in angle mode the wheel, reaches at most 3 rad.
- `overrideContact(a, b, material)` applies the NSC composite material
  override of the C++ callback (sled friction for the sled, else wheel
  friction for a wheel, with cohesion, restitution and compliance cleared);
  `defaultContactMaterial("nsc" | "smc")` gives the material of all parts.
  Contact itself and the collision shapes are not modeled.

Native Rust provides `robot::robosimian::RoboSimian`.

### Copter

`createCopter` builds a multirotor of `Copter<nop>`: a chassis and one
propeller body per rotor on speed motors. The default model is `Little_Hexy`
with six propellers. A custom model gives the chassis mass and inertia, the
propeller data and the propeller positions.

```js
import { createCopter } from "./chrono.mjs";

const hexy = await createCopter(source, {
    position: [0, 0, 3], drag: { coefficient: 0.5, surface: 0.4 },
    air: { initialAltitude: 100, groundTemperature: 290, temperature: 290 },
});
hexy.controlIncremental([0.5, 0.5, 0.5, 0.5, 0.5, 0.5]);
const state = hexy.step(1 / 256);
console.log(state.thrusts, state.altitude, state.chassis.position);
```

- `controlIncremental(values)` adds to the fraction of the maximum speed of
  each propeller and `controlAbsolute(values)` sets it. Both clamp to [-1, 1]
  and reject a wrong length or a non-finite value.
- `step(dt)` sets the thrust `Ct rho rps^2 Dp^4`, the back torque
  `Cp rho rps^2 Dp^5 / 2 pi` and the drag from the current speeds, and then
  advances the copter. A load acts from the next step, as a force object of the
  C++ does. `laws({ speeds, velocity, position })` evaluates the same laws for
  given motor speeds without a step.
- The air density stays at 1.225 kg/m^3 as in the C++. Temperature and
  pressure follow the altitude.
- The propeller motors are `ChLinkMotorRotationSpeed` joints
  (`Joint::rotation_speed`): the mate rows and the rotation rows on a frame
  that turns back by the integrated motor angle, so angle drift is corrected
  as in the C++.
- The C++ never attaches the drag force to the chassis (`Copter.h:258-261`),
  so its drag is reported and does not act. Here it acts unless
  `compiledQuirks: true` (`set_compiled_quirks(true)` in Rust).
- The replay against the C++ covers the assembly, the laws and 240 stepped
  steps of the motor speeds and the chassis motion with the compiled quirk.

Native Rust provides `robot::copter::Copter`.

### URDF robot kinematics and dynamics

Run `node robot.mjs > robot.csv` in the package to exercise the 47 links and 32 moving joints of RoboSimian. The example prescribes an eight-second motion and checks the velocities of all four limb tips against centered differences of their world poses. It also checks the total mass, center of mass and central inertia at the home pose.

```js
import { parseUrdf } from "./chrono.mjs";
const xml = await (await fetch("./rs.urdf")).text();
const robot = await parseUrdf(source, xml);
const q = new Map([["limb1_joint1", 0.2]]);
const state = robot.forward(q, { position: [0, 0, 1], rotation: [1, 0, 0, 0] });
console.log(state.poses.get("limb1_link8"), state.mass, state.com);
const columns = state.jacobian("limb1_link8", [0, 0, 0.1]);
console.log(columns.get("limb1_joint1"));
```

- `source` is the Wasm module or its bytes. The result includes the robot name, root link name, and maps of links and joints in declaration order. A joint reports its parent, child, kind, origin, local axis, positional limits, effort and speed limits, damping and friction. The reader accepts fixed, continuous, revolute and prismatic joints. Revolute and prismatic joints require explicit lower and upper limits.
- `forward` takes a map of joint names to radians or metres, with missing coordinates set to zero. Fixed joints require zero. Values outside positional limits fail. The optional root pose defaults to identity. Rotations use unit quaternions in wxyz order. Only the time stepper enforces speed and effort limits.
- Poses use link frames. The combined center of mass and row-major 3×3 inertia about it use world axes, including each inertial frame’s offset, rotation and products of inertia. Massless links contribute zero. If the whole tree is massless, JavaScript returns null for the center and inertia.
- `jacobian(linkName, localPoint)` returns one column per joint. Multiply each column by its joint speed and sum to get world linear XYZ and angular XYZ velocity. The point defaults to the link origin. A saved evaluation remains usable after later calls to `forward`.
- The reader supports element-only UTF-8 XML with ASCII element and attribute names. Limits are 8 MiB, 100,000 elements and 64 nested levels. DTDs, external entities, mimic joints and disconnected trees are rejected. Visuals and transmissions are ignored. No external resources are opened automatically.

Native Rust provides `urdf::Robot::parse`, `forward`, `jacobian` and `mass_properties`. Pass a coordinate for every joint in declaration order, including fixed joints. Use the returned poses in link order for mass properties and Jacobians. Native mass aggregation returns an error for a massless robot.

#### Fixed-base dynamics

Run `node gravity.mjs > gravity.csv` to compute RoboSimian holding torques in four poses. The example checks each torque against the change in gravitational potential per radian of joint rotation.

```js
const velocity = new Map([["limb1_joint1", 0.4]]);
const acceleration = new Map([["limb1_joint1", 1.2]]);
const effort = state.inverseDynamics({ velocity, acceleration });
const recovered = state.accelerations({ velocity, effort });
console.log(recovered.get("limb1_joint1")); // approximately 1.2 rad/s²
```

The root stays stationary at its supplied pose. Velocities, accelerations and efforts use maps keyed by joint name. Omitted entries default to zero and fixed joints require zero. Gravity defaults to `[0, 0, -9.81]` in world axes (m/s²). Use radians for rotations and metres for translations.

- `inverseDynamics({ velocity, acceleration, gravity })` uses recursive Newton–Euler dynamics to return the required net torque (N·m) or force (N) per joint. Calling it with no arguments gives gravity compensation.
- `massMatrix()` returns a row-major Float64Array in declaration order with zero rows and columns for fixed joints. The dense matrix supports up to 512 total joints.
- `accelerations({ velocity, effort, gravity })` solves for joint accelerations using the moving rows and columns of that matrix. It supports up to 256 moving joints and rejects singular systems.
- `passiveEffort(velocity)` returns viscous damping and sliding friction, both zero at rest. Add these values to actuator efforts before solving for accelerations, or subtract them from inverse dynamics to get the actuator command. Neither solver automatically applies passive loads, contact forces or joint stops.

Native Rust exposes the same calculations through `Robot::inverse_dynamics(root, q, qd, qdd, gravity)`, `mass_matrix(root, q)`, `accelerations(root, q, qd, effort, gravity)` and `passive_effort(qd)`. Use full slices in declaration order.

#### Simulating robot motion

Run `node servo.mjs > servo.csv` to move a RoboSimian shoulder through 0.4 radians and hold it under a disturbance. The controller uses inverse dynamics for gravity and motion compensation, plus feedback from measured position and speed.

```js
let motion = { position: new Map(), velocity: new Map() };
for (let i = 0; i < 100; ++i) {
    const pose = robot.forward(motion.position);
    const command = pose.inverseDynamics(); // support against gravity
    const joint = "limb1_joint2";
    command.set(joint, command.get(joint) + 12);
    motion = pose.step(0.001, { velocity: motion.velocity, effort: command });
}
const energy = robot.forward(motion.position).energy({ velocity: motion.velocity });
console.log(energy.kinetic, energy.potential);
```

- `step(dt, { velocity, effort, gravity })` takes a positive time step in seconds and returns new position and velocity maps. Each call starts from the saved pose. Pass the same stationary root to every `forward` call. Omitted speeds and commands default to zero.
- Supply actuator commands directly. The solver caps each command at the joint effort limit and applies damping and Coulomb friction implicitly. Avoid adding `passiveEffort` again. Friction can hold a stationary joint up to its sliding friction magnitude.
- Semi-implicit Euler updates position with the new speed. The solver bounds that speed by both the joint speed limit and the remaining travel divided by the time step. Stops affect coupled joints through the mass matrix. The solver does not locate impacts within a step or model rebound. Use small steps and check convergence by halving the step size.
- `energy({ velocity, gravity })` returns kinetic and gravitational potential energy in joules. Potential includes the fixed root and uses the world origin as its zero.
- Rust provides `Robot::step(root, q, qd, effort, gravity, dt)` returning a `JointState` and `Robot::energy(root, q, qd, gravity)` returning a pair of energies. Stepping has the same size and inertia requirements as `accelerations`. Invalid inputs or failure of the coupled velocity solve return an error and leave the input state unchanged.

#### Floating-base motion

Run `node freefall.mjs > freefall.csv` to launch RoboSimian with a moving shoulder. The example checks that the base reacts to the actuator while the center of mass follows the discrete free-fall trajectory. It records the error in linear velocity and the angular momentum about the center of mass. Semi-implicit Euler uses the updated velocity for displacement, so the reference gravity term after time `t` is `g t (t + dt) / 2`.

```js
let flight = {
    root: { position: [0, 0, 3] }, linear: [1, 0, 0], angular: [0, 0, 0],
    position: new Map(), velocity: new Map(),
};
for (let i = 0; i < 100; ++i) {
    const pose = robot.forward(flight.position, flight.root);
    flight = pose.stepFloating(0.005, {
        linear: flight.linear, angular: flight.angular, velocity: flight.velocity,
        effort: new Map([["limb1_joint2", i < 40 ? 14 : 0]]),
    });
}
console.log(flight.root, flight.position.get("limb1_joint2"));
```

- `stepFloating` takes the same commands, joint velocities and gravity as `step`. Supply world linear velocity at the root link origin in m/s and world angular velocity in rad/s. Both default to zero. The result includes the updated root pose, both base velocities and both joint maps. Pass all five fields into the next evaluation as shown above.
- `floatingMassMatrix()` is row-major. Its first six rows and columns correspond to world linear XYZ and angular XYZ at the root origin. All joints follow in declaration order. The first six entries of the matrix times the velocity vector give linear momentum and angular momentum about the root origin. The fixed-base `energy` calculation omits base motion.
- The solver eliminates the six base velocities, solves the constrained joint problem and recovers base motion from the joint impulses. It requires nonsingular base and reduced joint inertia. A massless base with a single movable child may be singular. Gravity is uniform. Ground contact and self-collision are optional. Arbitrary external wrenches are unsupported.
- Native Rust exposes `urdf::FloatingState` with `root`, `linear`, `angular` and `joints: JointState`. Use `Robot::step_floating(&state, effort, gravity, dt)`, `floating_mass_matrix(root, q)` and `floating_bias(root, q, qd, angular, gravity)`. The bias contains the base force and moment followed by joint efforts at zero generalized acceleration.

#### Landing on a compliant plane

Run `node landing.mjs > landing.csv` to drop RoboSimian from a clearance of about 31 mm. The example checks impact timing, ground force, penetration and vertical momentum over 400 one-millisecond steps.

```js
const ground = { height: 0, stiffness: 30000, damping: 800, friction: 0.4, slipSpeed: 0.1 };
const low = robot.forward(new Map(), { position: [0, 0, 1.21] });
const loads = low.groundLoads({ ground });
console.log(loads.contacts, loads.maxDepth, loads.force);
const lifted = low.stepFloating(0.001, { ground });
```

- Each link's `collisions` array lists local origins and shapes in XML order. A sphere has a radius, a box has full XYZ side lengths in `size`, and a cylinder has a radius and length along local Z. Dimensions are in metres. Mesh references have kind `mesh`. Unresolved meshes and shapes marked `unsupported` contribute no contact. All collision groups participate.
- Pass `ground` to `stepFloating` to enable the plane. Omitting it preserves free flight. The required positive `stiffness` is in N/m per sample. World Z height in metres, damping in N·s/m and the friction coefficient default to zero. The positive slip speed defaults to 0.01 m/s.
- `groundLoads({ ground, velocity, linear, angular })` evaluates the current pose without stepping. It returns world `force` and `torque` about the root origin, joint `effort`, the count of penetrating samples and maximum depth in metres. The stepper applies these forces separately from actuator limits. Avoid adding them to the command.
- Contact samples are the sphere bottom, all eight box vertices and eight points per cylinder rim including the lowest point. Each penetrating sample contributes an upward force of `max(0, stiffness * depth - damping * verticalSpeed)`. Sliding friction opposes horizontal motion, increasing linearly up to the Coulomb limit at `slipSpeed`. Penetrating samples count even when separating with zero force.
- These explicit forces depend on sample count and allow some penetration. Reduce the time step for stiff contact, high damping or light links. Check step convergence before interpreting peak forces. The query limits the number of penetrating samples times the link count to four million.
- Rust provides `Robot::ground_loads(&state, ground)` and `Robot::step_ground(&state, effort, gravity, dt, ground)`. Supply a `urdf::Ground` with all five parameters, using `slip_speed` for slip speed. The first six entries of `GroundLoads::effort` give the root force and moment, followed by joint efforts.

#### Contact between robot links

Run `node self-contact.mjs > self-contact.csv` to collide two unequal sliders on a rail. The example checks momentum conservation and rebound speed against the analytical spring and damper response, including the point where the force falls to zero during separation.

```js
const selfContact = { pairs: robot.selfPairs(), stiffness: 100, damping: 2, friction: 0.1 };
const folded = robot.forward(new Map([["limb1_joint2", -1]]));
const internal = folded.selfLoads({ selfContact });
console.log(internal.contacts, internal.maxDepth, internal.effort.get("limb1_joint2"));
const moved = folded.stepFloating(0.001, { selfContact });
```

The packaged RoboSimian starts with no self-contact. At the folded pose above, the wheel on limb 1 overlaps all three cylinders on link 6 of limb 2. The adjacent link on limb 1 adds one more contact. The deepest penetration is about 80.6 mm. This deliberately overlapping pose exercises collision queries.

- `robot.selfPairs()` returns candidate link-name pairs in declaration order. It skips links without geometry, links with any mesh or unsupported collider, rigidly connected links and clusters joined by just one moving joint. It includes siblings. Inspect the candidates for intended overlaps before enabling contact. A custom array of pairs can include neighbors. Repeated pairs in either order and pairs with identical names are rejected.
- `selfLoads({ selfContact, velocity })` returns the number of penetrating contact points, maximum depth in metres and a map of joint efforts. Each point contributes equal and opposite forces at the midpoint of the two surface points. Common rigid motion cancels. The penalty stiffness, damping, friction and slip speed use the same units and defaults as the ground model.
- Pass `selfContact` to `step` or `stepFloating` to apply those loads separately from actuator effort. Floating steps can also include `ground`. Omitting `selfContact` disables internal contact. Resolve impacts with small time steps. There is no continuous collision detection.
- Spheres, oriented boxes and flat-ended cylinders share the rigid-body contact routines. Short cylinders keep their full radius and both flat ends. This changes self-contact results for some robot models that previously used inscribed capsules. Ground contact still uses sampled support points. Coincident centers may lack a unique normal. Two mesh colliders cannot contact one another.
- Candidate generation accepts up to 707 eligible links. A load query allows 250,000 link pairs and 250,000 collider combinations, with a four-million-link budget for contact Jacobians.
- In Rust, `Robot::self_pairs()` returns link indices. Supply a `urdf::SelfContact` to `self_loads(root, q, qd, &config)`, `step_self(root, &joints, effort, gravity, dt, &config)` or `step_contacts(&state, effort, gravity, dt, ground, &config)`. The last method takes an optional ground plane.

#### Supplying collision meshes

Run `node sled.mjs > sled.csv` to lower RoboSimian onto its sled with the limbs raised. The demo compares the primitive-only model and the model with the sled attached, then checks the contact forces and moments against an independent reading of the binary STL.

```js
const sled = await (await fetch("./robosim_sled_coll.stl")).arrayBuffer();
const assets = new Map([["./stl/robosim_sled_coll.stl", sled]]);
const equipped = await parseUrdf(source, xml, assets);
console.log(equipped.links.get("sled").collisions);
```

- The optional third argument maps **exact collision filenames** in the XML to OBJ, STL or COLLADA (.dae) data. Pass a string for text or use a Uint8Array or ArrayBuffer. The JavaScript loader selects the format by extension and accepts up to 8 MiB per supplied asset. It rejects unknown keys, unsupported formats and invalid geometry. It does no path resolution or network access.
- A mesh entry reports `filename`, local `origin`, XYZ `scale` and `vertexCount`. An omitted asset has zero vertices. Repeated references share the same input, each with its own nonzero scale applied before the local transform. Negative components mirror the geometry.
- Ground contact samples each distinct position referenced by a triangle once per instance. The robot supports 250,000 mesh samples in total. Finer tessellation can increase the total force at a given penetration. For contact between links, use the triangle surfaces described below.
- Native Rust accepts `robot.attach_mesh(filename, &mesh)` with a `surface::TriangleMesh` from `from_obj(text)`, `from_stl(bytes)`, `from_collada(text)` or `new(vertices, faces)`. Replacement affects all matching references and validation errors leave the previous samples intact.

#### Mesh contact between robot links

After supplying the collision files to `parseUrdf`, use `robot.selfPairs({ meshes: true })` to include links with attached triangle meshes. The default `robot.selfPairs()` keeps the primitive-only selection. You can also name specific link pairs directly in `selfContact.pairs`. The contact routines accept a mesh on either link against a sphere, box or flat-ended cylinder on the other.

This static load example places a sphere over the shared diagonal of a square. A penetration of 0.125 m produces one contact. The `bottom` joint carries −125 N and `top` carries +125 N. Add inertial properties before using a moving model.

```js
const plate = "v -1 -1 0\nv 1 -1 0\nv 1 1 0\nv -1 1 0\nf 1 2 3 4";
const press = await parseUrdf(source, `<robot name="press">
  <link name="rail"/>
  <link name="pad"><collision><geometry><mesh filename="pad.obj"/></geometry></collision></link>
  <link name="ball"><collision><geometry><sphere radius="0.5"/></geometry></collision></link>
  <joint name="bottom" type="prismatic">
    <parent link="rail"/><child link="pad"/><axis xyz="0 0 1"/>
    <limit lower="-1" upper="1"/>
  </joint>
  <joint name="top" type="prismatic">
    <parent link="rail"/><child link="ball"/><axis xyz="0 0 1"/>
    <origin xyz="0 0 0.375"/><limit lower="-1" upper="1"/>
  </joint>
</robot>`, new Map([["pad.obj", plate]]));
const pressPairs = press.selfPairs({ meshes: true });
const jawLoad = press.forward().selfLoads({
    selfContact: { pairs: pressPairs, stiffness: 1000 },
});
```

- Each mesh uses its declared scale, including reflections, followed by its collision origin and link pose. Both sides of a triangle can contact a primitive. Connected coplanar triangles share contact points. A closed shell has no solid interior. Contacts are discrete in time.
- For mesh pairs and mesh contacts with spheres, boxes or cylinders, pass a fourth argument to `parseUrdf`, for example `{ meshSweepRadii: new Map([["left_jaw", 0.002], ["right_jaw", 0.002]]) }`. Each radius applies to every collision mesh on that link and is measured in metres after mesh scaling. These link contacts use the swept surface. Ground samples use the original surface. In Rust use `Robot::set_mesh_sweep_radius(link_index, radius)` and `Robot::mesh_sweep_radius(link_index)`.
- Automatic selection skips a link if any of its colliders is unsupported or missing its rigid collision surface. For meshes on both links, automatic selection requires a positive combined sweep radius. Explicit requests for two unswept link meshes still raise an error. An explicit pair requiring unsupported geometry fails, even when those colliders are far apart. Reversing a valid pair gives the same joint efforts.
- A surface may use up to 65,536 distinct referenced positions and 65,536 faces. Equal filenames and scales share the surface. Each robot can retain 250,000 vertices and 250,000 faces across distinct surfaces. The loader processes scales in declaration order when attaching a file. An oversized asset, a degenerate scaled triangle or exhausted surface capacity can leave only ground samples available. The number of samples in `vertexCount` describes ground contact. Each self-contact query allows 2²⁴ units of mesh work. Count both vertex lists even when bounds are disjoint. Overlapping swept meshes also charge surface preparation, spatial searches and candidate triangle tests.
- In Rust, call `Robot::attach_mesh` before `Robot::self_pairs_with_meshes()`. Replacing a file refreshes all matching instances. If you directly change a collider's scale or sampled positions, attach the file again so its surface matches. The public `Shape::Mesh` fields are unchanged.
- Run `node mesh-gripper.mjs > mesh-gripper.csv` in the full package. Two jaws close a 1 mm gap under opposing 10 N drives. The script checks the force against a critically damped spring, momentum balance and energy dissipation. From the source tree, compare 41 samples with `cargo run --locked --example mesh_gripper -- path/to/mesh-gripper.csv`.

#### COLLADA gripper example

Run `node gripper.mjs > gripper.csv` to point R2D2’s gripper at the ground and measure the load as both jaws open. Each DAE mesh is used twice. The example checks the force and joint torques against a separate calculation using the transformed vertices.

```js
const r2d2 = await (await fetch("./r2d2.urdf")).text();
const fingers = new Map();
for (const file of ["l_finger.dae", "l_finger_tip.dae"]) {
    fingers.set("meshes/" + file, await (await fetch("./" + file)).arrayBuffer());
}
const gripper = await parseUrdf(source, r2d2, fingers);
```

The static COLLADA reader resolves local triangle geometry in the selected visual scene. It applies nested translations, rotations in degrees, scales and affine matrices, then converts the declared units and up axis to metres with Z up. Defaults are metres and Y up. A reflection reverses triangle winding. With no scene the reader imports each library geometry once. URDF mesh scaling and link placement follow the scene conversion.

The loader accepts UTF-8 XML up to 8 MiB, with at most 250,000 vertices and 250,000 triangles after instancing. Triangulate polygons before import. Skinning, animation playback, external geometry references and instance nodes are unsupported. Materials and textures are ignored.

### Rigid assemblies

Run `node pendulum.mjs > pendulum.csv` in the package to reproduce the double pendulum from `utest_CH_double_pend.cpp`. Two 1 kg bodies pivot about parallel Z axes. The output records positions, velocity, mechanical energy and the gap at the moving hinge every 2 ms. The native integration test checks both joint solvers against an independent two-angle model over 5,000 steps.

```js
const world = await createSystem(source, [0, -10, 0]);
const support = world.addBody({ fixed: true });
const arm = world.addBody({ position: [0.5, 0, 0] });
world.addRevolute(support, arm, [0, 0, 0], [0, 0, 1]);
world.addTorsion(support, arm, [0, 0, 1], 5, 0.1);
world.step(0.0002);
console.log(world.pointToWorld(arm, [0.5, 0, 0]));
```

- `addSpherical(a, b, point)` keeps two anchors coincident, its residual in world axes; `addLockSpherical(a, b, point)` is ChLinkLockSpherical (or ChLinkMateSpherical), its residual in the axes of a marker on body b. `addRevolute(a, b, point, axis)` also restricts rotation to the hinge axis. Specify both point and axis in world coordinates at assembly. `addWeld(a, b)` locks the current relative pose; `addWeld(a, b, point)` is ChLinkLockLock (or ChLinkMateFix) at a world point, its residual in the axes of marker B (world axes at assembly, then fixed to body b), so a weld or a ball joint on a turning body follows the C++ while it removes an error ([joint_weld_turning.rs](tests/joint_weld_turning.rs), 6.4e-13 against the compiled classes). Use small steps to limit drift from linearized projection.
- `addLinearSetpointMotor(a, b, point, axis, recoverySpeed)` and `addAngleSetpointMotor(a, b, point, rotation, travel)` are ChLinkMotorLinearPosition (FREE guide) and ChLinkMotorRotationAngle driven by a ChFunctionSetpoint; command them with `setPositionSetpoint(handle, metres)` and `setSteering(handle, input)` before each step. By default the step corrects toward the setpoint of the last step while it follows the new rate, as DoStepDynamics alone does without contacts (`Drive::set_stale_residual`, on for every setpoint drive); `setStaleResidual(handle, false)` corrects toward the new setpoint, the order of a caller that runs ChSystem::Update after the command ([motor_setpoint_residual.rs](tests/motor_setpoint_residual.rs), 7e-15 against the compiled motors).
- `addLockRevolute(a, b, point, orientation)` follows Chrono's `ChLinkLockRevolute`. The scalar-first quaternion sets the world orientation of both markers. Their local Z axis is free to turn. For a hinge along world Y, use `[Math.SQRT1_2, -Math.SQRT1_2, 0, 0]`. Rust takes the same world pose as `Joint::lock_revolute(a, b, frame, world.bodies())`.
- Use `addRevolute` for `ChLinkRevolute`. The direct joint measures pivot separation in world axes. The Lock formulation measures it in marker B's rotating axes, so keep the original body order when reproducing a model. Both accept simple brakes. Checkpoints with a Lock hinge store both local marker rotations and require a reader that supports anchored subtag 4.
- `addSpringAt(a, b, localA, localB, length, stiffness, damping)` uses attachment points in each body's local frame. `addTorsion(a, b, axis, stiffness, damping, preload = 0)` uses a world axis that subsequently follows A and takes the current angle as rest. Positive preload applies torque to B along the axis. Pair it with a hinge for coaxial motion. Keep relative rotation below π per step for turn counting.
- `setFriction(coefficient, slipSpeed = 0.2)` enables sliding friction for the penalty model. Tangential force magnitude is proportional to the normal force and tanh of tangential speed divided by slip speed in m/s. The default coefficient is zero. There is no static friction history.
- `applyForceAt(id, force, point)` accumulates a load for the next step. `applyImpulseAt(id, impulse, point)` immediately changes velocities. Both take world coordinates. Constraints are enforced at the next step.
- Use `pointToWorld`, `pointToLocal`, `directionToWorld` and `directionToLocal` with a body ID and vector. `velocityAt(id, point)` takes a world point. `linearMomentum(id)`, `angularMomentum(id)` about the body center and `kineticEnergy(id)` use the current velocities.
- `massProperties()` combines every body including fixed supports. It returns total mass, center, world inertia about that center, ascending principal moments and corresponding axes as matrix columns. Rust's `composite::with_voids` also supports subtracting components.

### Accelerations and moving points

- `acceleration(id)` and `angularAcceleration(id)` return world vectors in m/s² and rad/s². In Rust read `Body.acceleration` and `Body.angular_acceleration`. New bodies start at zero. `setAcceleration(id, vector)` and `setAngularAcceleration(id, vector)` set the values for queries. They do not apply loads.
- Each successful step replaces both values. The solver differences incoming and solved velocities, including contact and constraint impulses, before limiting outgoing speeds. It computes angular acceleration in principal axes and reports it at the updated orientation. Fixed bodies return zero after stepping. Failed steps preserve previous readings.
- `pointVelocity(id, localPoint)` and `pointAcceleration(id, localPoint)` return world vectors for a point fixed on the body. `velocityAt(id, worldPoint)` and `accelerationAt(id, worldPoint)` take a world position instead.
- For a moving point use `velocityToWorld(id, p, v)` and `accelerationToWorld(id, p, v, a)` with local position, velocity and acceleration. The inverse methods `velocityToLocal` and `accelerationToLocal` take all inputs in world coordinates. Acceleration includes the tangential, centripetal and Coriolis terms. The equivalent Rust methods on `Body` use snake case.
- Checkpoints include nonzero accelerations in an optional `AA01` section. Earlier checkpoints load with zero acceleration until the next step. Older runtimes cannot read the new section.

### Bézier paths in Chrono JSON

Use `loadBezierArchive(source, text, closed)` or Rust
`BezierCurve::from_json(text, closed)`. Supply closure separately because
the archive omits it. Inspect the knots and both control handles with
`knots()`, edit them with `setPoints(rows)` and export with `toJson(name)`.
`seedSegment(point)` selects an initial segment. `trackSegment(i, point)`
uses the local projection to follow the path. See the
[C++ reader limitation](PARITY.md#core-numerics) before reloading a file.

### Dense and sparse matrices

`createDenseMatrices(source)` takes matrices as `{rows, columns, data}`
with flat logical rows. `fromColumnMajor` and `toColumnMajor` convert
storage. When reading a dense Chrono archive, supply the original storage
order because the JSON omits it. Rust `matrix::DenseMatrix` accepts
up to 262,144 elements. `streamOut(matrix, precision)` uses six significant
digits by default. Sparse `streamOut(oneIndexed, precision)` emits COO
triplets. JavaScript accepts precisions from 0 through 17.

For a fixed pattern use `createSparsity` and `pasteMatrix`. The whole block
must fit the learned pattern. For a growing matrix use
`createSparseMatrix(source, {rows, columns, complex})`. Rust
`sparsity::SparseMatrix` sorts real values by row and complex values by
column. Structural zeros survive clearing and JSON exchange. Use
`to_fixed()` for a snapshot of a real matrix.

### Paths and linked functions

`data_path::DataPaths` and `await createDataPaths(source, {readText,
createDirectory})` keep paths local to the caller. `getDataFile(name)`
concatenates the configured prefix exactly. Use `resource(name)` for
portable relative names. The JavaScript host supplies file contents with
`readText` and handles directory creation with a synchronous callback.
`loadPath` and `loadObj` parse these contents inside Wasm.

Link `createDerivative` and `createIntegral` with a callable operand.
The derivative exposes `setOrder` and `setOperand` for live edits.
Use Rust `function_operator::Derivative` and `integral::LinkedIntegral`
for the corresponding operations.

### Timers and deadlines

`timer::Timer` takes explicit nanosecond readings. `WallTimer::realtime()`
starts a native monotonic timer. In JavaScript, `await createTimer(source,
{realtime: true})` starts immediately. Omit the options for a stopped timer.
Use `start(true)` to clear completed intervals. While running, `read()`
reports the current interval. After `stop()` it reports the accumulated total.
A reset leaves the start of an open interval intact.

Native `spin` waits on the calling thread. JavaScript `await timer.spin(dt)`
yields between polls, then starts the next interval when at least `dt` seconds
have passed. A custom `now()` must return a monotonic BigInt in nanoseconds
and advance independently or through `wait(seconds)`. Stopped timers reject
step requests.

### Mesh, motor and solver interfaces

- `parseConnectedObj` and `parseConnectedStl` return indexed geometry in
  `mesh`. The OBJ reader preserves independent normal and UV indices,
  with −1 for a missing corner. Use `loadUV: true` to request UVs. Geometry
  edits on `mesh` alone leave the original attribute buffers unchanged.
- `train.addDrivenMotor(a, b, mode, law)` takes a constant, ramp or sine.
  Use `setMotorFunction` to change the command during motion. The speed
  drive keeps integrating when drift correction is disabled.
- `createVariables` creates a dense or diagonal mass block. Its version-zero
  JSON contains metadata only. The caller supplies the mass, inverse,
  state and force after loading. `solvePJacobi` and `solveChronoPsor`
  accept `recordViolation: true` to return the violation and multiplier
  change at each sweep.
- `createArchiveRegistry` looks up known Chrono tags and versions. Its
  `casts` property resolves directed upcasts. Use `casts.path(from,to)`
  to get an array of class names or `null`. Call `casts.register(from,to)`
  to add an inheritance edge in this registry only. Cycles are rejected.
  `casts.print()` lists direct edges in lexical order.
  `casts.convert(from,to,value)` preserves the value and throws when the
  requested tag has no path. The caller supplies the actual source tag.
  This checks tag compatibility only. It cannot inspect C++ pointers or
  install constructors. In Rust the equivalent is `chrono_archive::CastingMap`.

### Shared functions and solver settings

`createFunctionLibrary(source)` manages names, aliases and constructors
for nine scalar classes. Use `registerClass` to introduce a local alias
and `cast` to check scalar or concrete type identity. Load a document
with `library.load(name, json, bindings)`. Each binding is a pair of
the external Chrono ID and a name already present in this library.
Passing the same bindings to `toJson` preserves those links. Omitting
bindings exports a self-contained graph. Cycles are unsupported.

`loadSystemSettingsArchive` reads a shared PSOR, PJacobi, BB, APGD or
ADMM solver inside an initial NSC motor assembly. A sibling HHT record
is optional. Use `solverJson` and `setSolver` to change settings while
retaining aliases. The C++ reader requires explicit `CH_UPCASTING`
registrations for the four non-PSOR classes, as shown in the
[generator](../src/tests/rust/archive-settings.sh). The system archive simulator accepts projected Jacobi for independent
centered speed motors with fixed sweeps and zero tolerance. Warm restart
loses the stored multipliers as in Chrono, which changes the first torque
after reload.

### Newmark, trimmed surfaces and window input

- `newmarkParameters` clamps finite gamma and beta. The Chrono defaults
  are 0.6 and 0.3. Existing linear models initialized without explicit
  weights still use average acceleration. Use `stepNewmark` for a fixed
  step on a slider pendulum or assembly. The constrained solver needs
  positive beta. Use `readNewmarkArchive` and `writeNewmarkArchive` for
  the matching Chrono settings.
- On a NURBS surface, `tessellate({loops, levels, reverse})` accepts
  an outer polygon and optional holes in normalized UV coordinates.
  Omit the closing vertex. Empty loops select the full patch. Curved
  boundaries must be sampled before calling this method.
- `createPathView` exposes `renderMarkers` and `bindCanvas`. Space
  pauses, N advances one step, R resets and Escape releases the binding.
  The software pass draws opaque 5 × 5 markers. It covers the marker
  layer of the paths demo, including X11 input and frame comparisons.

A `ChLinkMateGeneric` with translation XYZ and rotation XY constrained
acts as a passive Z hinge. Read `hinges` for link and body IDs, then
`hingeReaction(index)` for force and moment on body 2, expressed in
the second marker frame at its origin. Hinges have their own indices.
Each uses five constraint rows and counts against the solver budgets.
This reader does not accept other generic masks or a `ChLinkRevolute`
record. PJacobi still requires centered speed motors.

BB, BASIC ADMM and APGD solve the whole motor tree together. Separate
branches rooted on a fixed support can have different axis directions.
A loop, multiple paths
to supports or a free-floating component prevents stepping or restarting.
BB and APGD accept up to 128 motors.
ADMM accepts up to 16, with iterations times the squared motor count
limited to 40,000. The [two-rotor replay](tests/archive_multi.rs)
includes deliberately truncated solves. Six [reference restarts](tests/archive_orbit.rs)
resume in C++ after Rust and Wasm export. Two displaced APGD examples
fail to converge sufficiently in C++ and both ports. Their live motion
can be inspected, but the inconsistent checkpoints are rejected.

Both slider factories provide `assemble(level, options)` for a position,
velocity or acceleration correction. Use bits 1, 2 and 4 in combination.
The report distinguishes the last zero-based iteration from the number
of solves. The acceleration calculation uses a linearized velocity step
if velocity projection is also requested.

For system-level assembly use `doAssembly(level, options)`. Check the
reported accuracy flag separately from the termination of the position
iterations. For kinematics call `doStepKinematics(stepSize, options)`
or `doFrameKinematics(frameTime, stepSize, options)`. Each increment
advances time and assembles the constraints, leaving free coordinates
unintegrated. When less than 1.3 nominal steps remain the frame call
uses the remaining interval.

The full slider assembly supports `doStepDynamics(dt, type, options)`
and `doFrameDynamics(end, dt, type, options)`. The default is
`EULER_IMPLICIT_LINEARIZED`. Use `stepSize` and `numSteps` to read
the system counters, and `resetNumSteps()` to clear the count.
A failed frame rolls back. Each frame is limited to 10,000 steps.

Use `"HHT"` with `doStepDynamics` or `doFrameDynamics` for adaptive
integration. Pass the returned `control` back in the options to retain
the step size and success streak. Read the resulting time after each
frame as the last internal step can overshoot the requested time.

For relaxation call `doStaticRelaxing(stepSize, numIterations, type, options)`.
The default uses 10 iterations of linearized implicit Euler. The result
retains the relaxed configuration, reactions and work counters while
restoring the initial time.

On an XYZ finite element mesh, `doStaticLinear(links)` and
`doStaticNonlinear(maxIterations, links)` return the active coordinates,
reactions, correction count and convergence flag. `doStaticAnalysis`
exposes residual and correction tests. For incremental static solves
use `doIncrementalStatic` with a synchronous `onLoadScaling` callback
returning nodal loads. These methods retain the final finite iterate
on exhaustion. A callback error or singular solve leaves the original
state intact. See the [incremental example](tests/incremental_static.mjs).

For equilibrium with imposed motion, `doRheonomicStatic` accepts
a callback for nodal velocities and accelerations. Alternatively use
`doAutomaticRheonomic` with constant `constraintTimeDerivatives` for
node links. The result includes accelerations, velocities and reactions.

### Explicit integration and retained Jacobians

`createExplicitStepper(module, {position, velocity, acceleration, timestepperType})`
accepts `EULER_EXPLICIT_I`, `EULER_EXPLICIT_II`, `EULER_SEMI_IMPLICIT`,
`RUNGE_KUTTA`, `HEUN` and `LEAPFROG`. Provide the initial acceleration
for leapfrog. Use `step(dt, accelerationCallback)` with a synchronous
function of time, position, velocity and optional penalty data.
`setConstraintsAsPenalty({stiffness, damping})` supplies the coefficients.
The callback computes forces and may set the penalty error. The integrator
can restore its own state on failure. External callback side effects persist.
Use `readExplicitArchive` and `writeExplicitArchive` to exchange settings.

Slider assemblies can select `NEVER` or `AUTOMATIC` using
`setJacobianUpdate`. Use `forceSetup()` to request a new factorization.
After restoring a checkpoint the next step rebuilds the factors.

On slider models `constraintBias(interval, lookAhead)` evaluates the
acceleration bias. `stepExplicit(dt, timestepperType, options)` accepts
optional `stiffness` and `penalty`. Omit the penalty for a direct
constrained solve. With a penalty the original diagonal acceleration
path uses stiffness alone, even if a damping coefficient was supplied.
The full assembly retains the previous constraint rows when evaluating
LinkLock reactions at consecutive explicit stages.

For velocity projection call `stepProjected(dt, timestepperType, options)`.
Select the predictor from the same six explicit methods. Configure the
lumped PSOR correction in `options.solver`. `readProjectedExplicitArchive`
and `writeProjectedExplicitArchive` exchange the wrapper penalty.
Supply predictor and projection controls separately.

### Implicit methods and flexible cables

On either slider model call `stepImplicit(dt, method, options)` with
`EULER_IMPLICIT`, `EULER_IMPLICIT_LINEARIZED`, `EULER_IMPLICIT_PROJECTED`,
`TRAPEZOIDAL` or `TRAPEZOIDAL_LINEARIZED`.
Projected Euler reports the correction multipliers separately from
the physical reactions in the state. Use `readImplicitArchive` and
`writeImplicitArchive` for the standalone Chrono timestepper settings.

`createAncfCable(module, {nodes, diameter, density, young, damping})`
creates a uniform circular cable from 2 to 512 initially stationary
nodes. Each node supplies `position` and `slope` as triples. Set `fixed`
to hold both. Use `step(dt, gravity, forces)` with an empty force array
or one force per node. The returned node states include support forces
and reactions conjugate to slope. The [reference](tests/ancf_cable.rs)
checks two 96-step trajectories. The largest sampled position error was
5.25 × 10⁻¹⁰ m and the largest support force error was 1.53 × 10⁻⁵ N.

`createCableYamlMotion(module, scene, catalog)` advances the two cables
and moving supports in the YAML example. Use `state()` and `step(forces)`.
Loads are optional and last one step. Supply one `[fx, 0, fz]` triple per
node. The solver uses sparse LU for the planar system. It does not
reproduce C++ MINRES iteration counts.

For spatial loads use `createSpatialCableYamlMotion(module, scene, catalog)`.
It accepts oblique cables, XYZ forces and moving supports with offset
centers of mass. Initial support inertia axes must align with world axes.
The [96-step comparison](tests/parser_cable_spatial.rs) raised the
C++ MINRES limit from 200 to 2,000 and tightened its tolerance to 10⁻¹³.
The previous limit left about 5.5 × 10⁻⁶ m difference from sparse LU.
With the tighter solve the largest node position error was below
5 × 10⁻¹² m. A C++ sparse QR solve independently confirmed the motion.

### Modal problems and rigid-body modes

`createModalEigen(source)` returns `rigidBodyModes(system)` and
`modalProblem(system, options)`. A system holds `size`, `constraints`
and the triplet lists `mass`, `stiffness`, `damping` and `jacobian`.
Units are SI. Frequencies are in rad/s.

`rigidBodyModes` finds the motions without elastic force, as
`ChRigidBodyModes` does. It uses block subspace iteration with the same
start vectors as `std::mt19937`. The result has the count, the lowest
frequencies, the rounding error and the modes. Compare modes as subspaces.

`modalProblem` scales the coordinates to unit mass and the constraints
to unit rows, as `ChModalProblem` does. It returns the scale factors,
a shifted constrained solution and the multipliers of a mode. Multipliers
of redundant constraints are not unique. Compare the constraint force.

### Undamped modes by Krylov-Schur

`modal.undampedModes(system, options)` solves `(K + λ M) u + Cqᵀ μ = 0`
with `Cq u = 0` and `λ = -w²`, as `ChGeneralizedEigenSolverKrylovSchur`
does. `options.requests` lists `[count, frequency]` pairs with the base
frequency in Hz, the `ChFreqSpan` of `ChModalAnalysis` (`modal_eigen::ModeRequest`
in Rust). The module turns it into the angular frequency `2π frequency` that
the C++ eigensolvers take, as `ChModalAnalysis::GetRequests` does
(`ModeRequest::angular_frequency`). Each request returns the modes with
eigenvalues closest to `-(2π frequency)²`, rigid-body modes included.
Overlapping requests return each mode once. The [test](tests/modal_krylov.rs)
finds the upper mode of a two-mass chain from a request at `√3 / 2π` Hz with
the three solvers. Requests were in rad/s before: divide an older request
frequency by 2π. [modal-analysis-hz](tests/modal_analysis_hz.rs) solves the
matrices of a real assembly with the Hz spans of a compiled
`ChModalAnalysisUndamped` and finds its modes.

The result holds eigenvalues and vectors as `[re, im]` pairs, by
increasing `|λ|`. A vector holds the positions, then the multipliers
unless `positionsOnly` is set. The solver rejects a mode that does not
satisfy the equations of the system.

The iteration uses the start vectors and restarts of Chrono, but
rounding differs. Compare eigenvalues, residuals and subspaces. Do not
compare signs, phases or the basis of a repeated eigenvalue.

### Undamped modes by the Lanczos method

`modal.lanczosModes(system, options)` takes the arguments and returns the
result of `undampedModes`, for symmetric mass and stiffness matrices, as
`ChGeneralizedEigenSolverLanczos::SolveUndamped` does. The eigenvalues are
real and the vectors real, orthonormal in the mass matrix. Chrono relies on
Spectra for the iteration; here a thick-restart Lanczos method with full
reorthogonalization replaces it, so compare eigenvalues, residuals and
subspaces, not iterates.

In Wasm, `undampedModes`, `lanczosModes` and `dampedModes` accept an
eigenproblem of at most 400 unknowns (`size + constraints`, or
`2 size + constraints` when damped), at most 100 modes over all requests
and at most 10⁶ iterations; the largest accepted problems with factors
that fill in take a few seconds ([modal_generic.mjs](tests/modal_generic.mjs)).

### Generic eigenvalue problems

`modal.genericModes({ size, a, b }, options)` finds the `numModes`
(at most 100, for a size of at most 1000 in Wasm) eigenpairs of
`A x = λ B x` closest to `shift` (`[re, im]`), as
`ChGeneralizedEigenSolverKrylovSchur::Solve` does, or with
`solver: "lanczos"` (symmetric `A`, semidefinite `B`, real shift) as
`ChGeneralizedEigenSolverLanczos::Solve` does. Natively these are
`KrylovSchurSolver::solve` and `LanczosSolver::solve`. Unknowns that `B`
does not multiply have infinite eigenvalues and are left out, which caps
the number of modes. `sort: false` keeps the order of the iteration
(`SetSortRitzPairs`). Chrono starts the Krylov-Schur iteration from a
`std::rand` vector, so eigenvectors agree up to a complex factor; a shift
on an eigenvalue fails.

### Component mode synthesis

`reduceCms(source, model, options)` reduces a flexible part as
`ChCmsAssembly::DoModalReduction` does and replays reduced states on it;
natively `cms::CmsAssembly::reduce` (modes from `KrylovSchurSolver`) or
`reduce_with_modes` (given modes). The model holds the full mass and
stiffness matrices and the constraint Jacobian in the frame of the items
(6 coordinates per item, boundary items first, at most 120 items and 720
constraints in Wasm), the item positions and rotations and the floating
frame F0. Options choose the Craig-Bampton or Herting basis, the static
correction mode, the update of the internal nodes, automatic gravity (on
by default, as in `ChCmsAssembly`) and one of the damping models of `ChCmsDamping` (`none`, `rayleigh`,
`factor-rmm`, `factor-rayleigh`, `reduction-r` with a full damping
matrix, `custom`). Each state sets the reduced positions and velocities
(boundary items, then modal coordinates) and the loads on the internal
items; the result gives the floating frame and its residual, the local
deformations, quadratic velocity terms, reduced forces, tangent matrices
with corotation and gyroscopic terms, and the full state recovered from
the reduced one. `compiledQuirks` rejects the damping inputs on which
Chrono reads past its vectors; `reset(true)` keeps Chrono's
`SetFullStateReset`, which does nothing in the reduced state.

The floating frame comes from Chrono's Newton iteration, whose Jacobian
takes the rigid-body modes of the boundary: it is exact at the root of a
rigid motion and converges in a few increments even for a rotation of
2.5 rad. Its full increments overshoot when the rotational block is
nearly singular: for the clamped shell rotated by 0.3 rad in one step,
compiled Chrono stops with a residual of 4.5e9 and keeps that frame. When
Chrono's iteration does not converge, the port restarts from the frame of
the last update with the exact Jacobian (the inverse right Jacobian of
SO(3) at the elastic rotation) and halved increments, and reports a frame
that still does not converge as an error. `compiledQuirks` keeps Chrono's
iteration alone. A reduced beam moves in time as its full linear model
(`reduced_beam_moves_as_the_full_model`): with all modes the node
positions agree to 2.4e-7 of the elastic amplitude, with 6 modes to
2.1e-4.

### Damped modes by Krylov-Schur

`modal.dampedModes(system, options)` solves
`(λ² M + λ R + K) u + Cqᵀ μ = 0` with `Cq u = 0`, as
`ChGeneralizedEigenSolverKrylovSchur::SolveQuadratic` does. The system
holds `mass`, `damping`, `stiffness` and `jacobian` triplets, and the
options are those of `undampedModes`. An undamped mode with angular
frequency `w` has eigenvalue `i w`.

The result lists the eigenvalues with non-negative imaginary part by
increasing magnitude, with the natural frequency `|λ| / 2π`, the damped
frequency `Im λ / 2π` (Hz) and the damping ratio `-Re λ / |λ|` of each
mode. A vector holds the positions or, unless `positionsOnly` is set,
the state `[u; λ u; μ]`, normalized.

### Shaft solver sweeps

`createShaftSystem` provides `stepSweep(dt, options)` with `solver` set
to `"psor"` or `"pjacobi"`. Use `warmStart` to seed multipliers from
the last reactions. `variables` contains active shafts in descriptor
order and omits fixed or sleeping shafts. A zero tolerance uses the
full iteration count and reports `converged: false`.

In `createShaftCoupledSystem`, `step(dt, {warmStart: true})` uses
previous shaft and coupling reactions scaled by the incoming step.
Select `chrono-psor` or `pjacobi`. Other joint and contact rows start
cold. Automatic transmissions and active direct-linear clutches cannot
use this mode. The coupled solver keeps raw gearbox coefficients to
preserve Chrono's absolute stopping criterion.

For a speed motor, `train.motorReference(id, dt)` previews the auxiliary
phase, rate and incoming speed correction. `train.setMotorReference(id,
phase, rate)` changes the two auxiliary values without moving the shaft.
A nonzero auxiliary rate uses train checkpoint tag 13. Existing tag 12
records load with zero rate.

### Packed position and velocity states

For standalone rigid worlds, `world.stateGather()` and
`world.stateScatter(...)` transfer active bodies in insertion order.
Fixed bodies occupy no slots. Use COM positions, WXYZ rotations, world
linear rates and local angular rates. The packed, acceleration and
derivative scatter calls apply speed limits and validate before writing.
Use the latest checkpoint reader for `QD02` records after pose changes.
`loadResidualF` evaluates current loads, `loadResidualFApplied` isolates
body loads and `loadResidualMv` and `loadLumpedMassMd` apply the mass
operators. The queries leave queued loads intact. The examples in
[system_state.mjs](tests/system_state.mjs) and
[system_residuals.mjs](tests/system_residuals.mjs) show array layouts.

Use `createStateLayout(module, {velocitySize, bodyOffsets})` to describe
additive entries and rigid blocks. Each body offset indexes the velocity
vector. A position block has XYZ and a quaternion in WXYZ order. Its
six-component increment uses world translation and local rotation.
See [state operations](tests/core_state.mjs) for split and combined
states, update order and differencing.

### Cosserat sections

`createCosseratSection(module, options)` returns a linear section
law with `evaluate(strain, rate)`, stiffness and damping. A mesh
section uses Y/Z vertices, triangle indices and either one material
or one per vertex. `vertexStresses(strain)` returns elastic xx, xy
and xz stresses in pascals. Overlapping triangles contribute repeatedly.
Use `createCosseratInertia(module, definition)` for moment transport,
coupling and inertial tangents. A material point created with
`section.plasticity(options)` stores its own history. Use `trial` to
preview and `advance` to commit a successful correction. The 13 values
from `checkpoint()` require the same section and law on restore.
See the [section examples](tests/cosserat_section.mjs).

### Three-dimensional Euler beams

Use `setMemberOptions(i, options)` on a beam to replace the four
settings `corotate`, `geometricStiffness`, `symmetricStiffness` and
`numericalTangent`. The defaults are true, true, false and false.
`memberTangent(i, dt)` returns the 12 by 12 effective matrix
M + dt R + dt² K before constraints. Numerical differentiation uses
24 probes at fixed element axes and quaternion derivative.


Use `frame.setHingeSpring(i, {stiffness, damping, restAngle, actuatorTorque})`
to add a rotational spring. `hingeSpring(i)` follows the unwrapped rotation
of B relative to A. Its sign is opposite the revolute mate angle.
Enable the implicit stiffness and damping terms with
`setHingeSpringStiff(i, true)` and inspect `hingeSpringJacobians(i)`.


For a revolute release pass `hinges` to `createEulerFrame`. Each entry
has `nodes: [a,b]` at distinct indices and an optional WXYZ `rotation`
for the initial world joint frame. For separated nodes, supply the
initial world `position` of the pivot. `frame.hingeEnds(i)` returns
both attachment positions and each reaction about its node origin.
The joint permits rotation about local Z. Read angle, speed,
acceleration, force and torque with `frame.hinge(i)`.


For one step of prescribed support motion, use
`beam.stepWithSupports(dt, supports, gravity, loads)`. Each support
specifies a fixed `node` and optional `velocity` in world coordinates
and `spin` in the incoming local axes of that node. After the step
`beam.supportPower(node)` returns its work rate.


Use `createEulerFrame(module, {nodes, members, fixed})` for branches
and closed frames. Give each node a world `position` and an optional
WXYZ `rotation`. Each member supplies `nodes: [a,b]`, `up` and `section`.
Members at a shared node transmit forces and moments through one rigid
joint. Inspect the reference and current frames with `memberFrames(i)`.


`createEulerBeam(module, {start, end, up, elements, fixed, diameter, density, young, shear})`
builds a straight circular beam at rest. Use `fixed: [0]` for a clamped
first node. `step(dt, gravity, loads)` takes one load per node or an empty
list. Force is in world coordinates. Torque and spin use local node axes.
The [regression](tests/euler_beam.rs) includes a damped rectangular
section and reversing loads. Use the beam constructor directly.
The original YAML parser throws for `EULER_SIMPLE`.

Optional `rotation`, `centroid` and `shearCenter` select a rotated or
offset section. `createGenericEulerBeam` takes explicit `ea`, `gj`,
`eiy` and `eiz` rigidities, `massPerLength`, `polarInertiaPerLength`
and an optional `massCenter`. The transverse coordinates are local Y
and Z. For Rayleigh inertia, supply `transverseInertiaPerLength` as
`[Jyy, Jzz, Jyz]` at the mass center. The polar value must equal
`Jyy + Jzz`. This configuration uses physical values with no artificial
inertia correction.

`beam.station(element, eta)` returns the world pose and local elastic
force, torque, displacement and small rotation. The element coordinate
`eta` runs from −1 to 1. Use `pointLoad(element, eta, load)` or
`distributedLoad(element, perUnitLength)` for the equivalent pair
of endpoint loads. The uniform rule samples the midpoint.

### Frictional bins

`createMulticoreSliding(module, {spheres, boxes, friction, partitions})`
uses a normal pass followed by sliding APGD. Supply a position, mass
and radius per sphere, with optional velocity and angular velocity.
Boxes take `center` and `half` triples plus optional scalar-first
orientation and constant velocity. `step(dt)` returns the updated state,
contacts, iteration counts and residual. Rust assembles contacts in
up to eight workers. Wasm processes the same partitions serially.
The [native comparison](tests/multicore_bin.rs) replays the same 271
rows with `SystemNsc` from shapes to motion, with a largest error of
4.4 × 10⁻¹⁶. The [Wasm comparison](tests/multicore_bin.mjs) still replays this older
step. The solver uses one friction
coefficient. Optional `angularVelocity` rotates each box about its
translating center. Add `resistance: {rolling, spinning, iterations}`
for a third APGD pass. `angularImpulse` is the direct contact couple
on a sphere and excludes the moment of the force. Omit `resistance`
to disable these couples. In Chrono's spinning mode a zero spinning
coefficient leaves the twist impulse unclamped.

Supply `dynamicBox` instead of `boxes` to couple a single free box to
the spheres. Add positive `mass` and a diagonal `inertia` triple to the
shape. Optional `inertiaXY` supplies signed local XY, XZ and YZ entries.
The complete inertia must be positive definite. See the [144-step
comparison](tests/multicore_inertia.rs) for angular impulse balance.

For several free boxes use `dynamicBoxes` with one to 64 entries
and an optional sphere batch. Supply only one box representation.
In `boxContacts`, witness coordinates use incoming poses. Impulses
act on the second listed box. The angular impulse excludes force arms.

### Multicore primitive narrowphase

`collidePrimitives(module, pairs, {compiledQuirks})` runs the PRIMS
narrowphase of the multicore collision system on up to 4096 shape pairs.
Natively, call `collision::prims::prims_collision`. Spheres pair with
spheres, capsules, cylinders, rounded cylinders, boxes, rounded boxes and
triangles. Capsules pair with capsules and boxes, and boxes pair with
boxes and triangles. Box pairs yield up to 24 contacts (at most 8 in the
table). Each contact has a normal from the first shape to the second
(from the triangle to the box for a box and a triangle, as in Chrono), a
point on each shape, a signed depth (negative for penetration) and an
effective curvature radius.
`separation` reports gaps up to that distance. The multicore system passes
twice the collision envelope. `edgeRadius`, default 0.1 m, sets the
curvature at edges and corners. The box and triangle routine
returns its contacts with `handled: false`, as in Chrono, whose dispatch
then discards them or falls back to MPR.

The [C++ comparison](tests/collision_prims.rs) replays 1089 pairs in both
orders with 970 contacts. With `compiledQuirks` it matches every value
exactly. The default differs from Chrono in four places. For parallel
capsules with disjoint axes, the default uses the nearest cap of the
second capsule. Chrono indexes that cap by the lateral offset. For a box
and a triangle, the default normalizes the separating axis
`[0, 1, 0] × edge` correctly. For two boxes whose witness points coincide
at exact tangency, the default takes the separating axis as the normal.
Chrono normalizes the roundoff difference. For a box and a triangle whose
points coincide, the default takes the triangle normal. Chrono divides by
zero. Each case has a unit test, and the table holds rows of the first and
third case. The multicore sphere
and box contacts of `multicore_contact` use these routines.

`collideConvex(module, pairs, {compiledQuirks})` runs the MPR narrowphase
(Minkowski portal refinement) of the same system, natively
`collision::mpr::mpr_collision`. It also accepts ellipsoids, cones, convex
hulls with local points and tetrahedra with global nodes. The envelope is
swept around both shapes. A pair gives no contact or one contact with a
normal, a point on each shape and a signed depth. The [C++
comparison](tests/collision_mpr.rs) replays 853 pairs, 556 with contact,
and matches every value exactly with `compiledQuirks`. Chrono's support
function puts the capsule segment on local X. Chrono documents capsules
along local Z, and the PRIMS routines use Z, so the default uses local Z.

`gridBroadphase(module, {grid, bodies, shapes}, {compiledQuirks})` runs
the uniform-grid broadphase of the same system (`ChBroadphase`), natively
`collision::broadphase::grid_broadphase`. The grid spans the AABBs of
shapes on colliding bodies, inflated by 1e-3 of its size, with a fixed
resolution, a fixed bin size or a fixed density of shapes per bin. It
returns the grid and the candidate shape pairs in Chrono's order: pairs of
different bodies that both collide, at least one active, whose families
pass each other's masks and whose AABBs overlap or touch. The [C++
comparison](tests/collision_grid.rs) replays 31 scenes with 1198 pairs and
matches every pair and bin exactly in both modes. The last scene is a
lattice of touching boxes on a grid with four bins in z. With `compiledQuirks`
a flat AABB lying exactly on a bin boundary is stored in no bin and loses
its pairs, as in Chrono; the default bins it where it lies (unit test in
`collision::broadphase`). Requests are limited to 65536 shapes, 2^24 bins,
2^20 shape–bin intersections and 2^20 shape pairs sharing a bin.

### Multicore collision system and ray test

`collisionSystem(module, {algorithm, envelope, grid, activeBox, bodies,
models, rays}, {compiledQuirks})` runs the whole multicore collision system
(`ChCollisionSystemMulticore`), natively `collision::system::CollisionSystem`
with `collision::ray::ray_hit`. A model is the shape list of one body, with
its family bits and mask; shapes are spheres, ellipsoids, boxes, rounded
boxes, cylinders, rounded cylinders, capsules, cones, convex hulls,
triangles and triangle meshes in the body frame, as `Populate` stores
them. A run computes the AABBs with the envelope, puts bodies outside the
active box to sleep, runs the grid broadphase and the MPR, PRIMS or hybrid
narrowphase (PRIMS with fallback on MPR) and returns the contacts in
Chrono's order: bodies, shapes, normal, points, signed distance and
effective radius. Rays walk the grid from bin to bin and test spheres,
boxes, cylinders, capsules and one-sided triangles; other shapes are never
hit, as in Chrono.

The [C++ comparison](tests/collision_system.rs) runs a `ChSystemNSC` with
this collision system on seven scenes: a cluster of 30 shapes of every type
on 12 bodies with each algorithm, with fixed bodies, family masks, an
active box and a density grid, a box turned on a box on a mesh floor and
offset hulls and capsules. It compares 311 contacts, every AABB, pair and
active flag, and 54 rays; with `compiledQuirks` every value matches
exactly, natively and in Wasm. The default differs from Chrono where
Chrono contradicts itself: a capsule keeps half its height as half-length
(Chrono stores the radius) and its AABB lies along Z; a hull AABB uses the
pose of the narrowphase; `SetBroadphaseGridSize` selects the bin size; a
ray reports the closest shape, keeps walking while a closer hit may lie in
a later bin, puts cylinders and capsules on Z with their half-height, hits
capsule caps and gives unit normals. A segment of zero length misses
(Chrono never ends). Unit tests cover each case. Requests take at most
65536 shapes and bodies, 2^18 hull points, 2^17 contacts, 65536 rays,
2^26 ray bin steps, 2^28 ray shape tests (rays times shape–bin entries)
and, in Wasm, 2^20 input values.

### Multicore smooth contact forces

`createMulticoreSmc(module, {bodies})` returns `forces(settings, states,
contacts)`, `step(settings, states, contacts)` and `reset()`: the contact
force kernel of
`ChIterativeSolverMulticoreSMC` (`function_CalcContactForces`); natively
`multicore_contact::smc::contact_forces` and the per-body totals of
`ProcessContacts` in `body_forces`. Settings name the force model (`hooke`,
`hertz`, `plainCoulomb`, `flores`), the adhesion model (`constant`, `dmt`,
`perko`), the tangential displacement (`none`, `oneStep`, `multiStep`),
whether coefficients come from material properties, the characteristic,
slip, rolling and spinning thresholds and the step. A state is the mass
(kg), position, rotation, velocity and local angular velocity of a body; a
contact gives the bodies, shapes, composite friction, moduli (Pa),
adhesion, restitution, user coefficients, both points, the unit normal, the
signed depth and the effective radius in SI units. Each result is the force
on body A in the absolute frame and both torques in body frames. The
multistep model keeps 20 history slots per body between calls and counts
contacts that find none, as the kernel does. `forces()` keeps every slot.
`step()`, natively `body_forces`, is one `ProcessContacts` step: it clears
the touch flags, sums the forces and torques of each body in contact, and
frees each slot that no contact of the step touched, so a contact that ends
or separates starts again with a fresh history.

The [C++ comparison](tests/multicore_smc.rs) calls the exported kernel 508
times: every force model with each adhesion model, user and material
coefficients and no or one-step displacement, four multistep histories over
40 steps with Coulomb clipping of the stored displacement and a separation,
and a body whose 20 slots overflow; at least 40 calls (181 at present) need
rolling or spinning resistance. Both replays use a relative tolerance of
1e-11; native results currently match exactly and Wasm within 1e-14.
Analytic tests check the Hertz and Hooke closed forms, the Coulomb bound and
the per-body sums. The [step comparison](tests/multicore_smc_history.rs)
runs the compiled `ProcessContacts` for 12 steps of Hertz, Hooke and Flores
multistep histories on 24 bodies, where contacts end, start again, separate
and overflow the 20 slots of one body; it compares the per-body totals, the
overflow counts and every slot in use at 1e-11 (native results match
exactly). A request takes at most 16384 bodies and 65536 contacts;
invalid input is rejected with the history unchanged. So are the inputs
for which Chrono computes a NaN or infinite result: Flores with a
characteristic velocity of 0 (it divides by it), Hooke from material properties with
E = 0, and user coefficients with kt = 0 and gt > 0 under the multistep
model (the Coulomb clipping of the history divides by kt). Plain Coulomb
friction at zero slip speed with a zero slip threshold gives the limit, no
tangential force, where Chrono divides 0 by 0. The full SMC
time step and its stack remain.

### Multicore iterative solvers

`multicore_contact::solver` ports the iterations of Chrono::Multicore on one
rigid contact Schur problem N = D^T M^-1 D + E: ChSolverMulticoreAPGD,
APGDREF, BB, SPGQP, Jacobi, GS (Gauss-Seidel), CG and MinRes, with the
product of ChSchurProduct (including the sub-block products of a stage below
the layout) and the projection of ChConstraintRigidRigid. `SchurProblem`
takes D^T and M^-1 D as entries in Eigen storage order; `solveMulticoreContacts`
is the Wasm entry point. The dense sums follow Eigen's two-lane packet order
and the sparse sums the storage order, so every branch on a scalar goes the
compiled way: the [C++ comparison](tests/multicore_solvers.rs) runs each
solver for 1, 10 and 100 iterations on the problem of one compiled
ChSystemMulticoreNSC step in the NORMAL, SLIDING and SPINNING layouts (72
solves, with the residual histories and the early exits at step × tolerance)
and at the stages below the layout from a nonzero start (24 solves),
and native and Wasm results match bit for bit under a declared bound of 1e-12.
The sliding APGD scenes call the same APGD, and the sphere step the same Jacobi. The compiled quirks are kept and
documented: the APGD and APGDREF step estimates read a product that cleared
its own input (L = 1), the Armijo test of BB never backtracks below 10e29,
and CG returns its unset iteration member (0); its convergence norm reads a
partial last triple past the end of the vector, which the port pads with
zeros. APGDREF without iterations returns ones (its gamma_hat), as compiled. A problem takes at most
65536 contacts (2048 through Wasm), 24576 velocities, 2^20 entries per matrix
(2^18 through Wasm) and 10000 iterations; invalid input leaves the impulses
unchanged. Jacobi and Gauss-Seidel do not store N: each row is formed when
it is applied, in the accumulation and column order of the stored product,
so the replay stays bit for bit, and their work (iterations times
`SchurProblem::row_work`, the multiply-adds of one pass) is bounded by 2^32.
[1,513 small spheres on one large sphere](tests/multicore_balls.rs), whose
N would have 2.3e6 entries (36 MiB), take one step of 16 Jacobi iterations
in 0.28 s and 3.75 MiB of Wasm memory; 468 iterations, the most the bound
admits for that scene, take 9.4 s, and 469 are refused.
`multicore_contact::settings` holds the defaults of `solver_settings` and
`solver_measures`, one test each.

`multicore_contact::constraints::RigidRigid` builds the rows of
ChConstraintRigidRigid from the contacts of the multicore collision system
(`RigidContact`) and the body states: `Build_D` with `Orthogonalize`, b and E
of `Build_b` and `Build_E`, the inverse mass matrix with the full or the
diagonal inertia tensor, M^-1 D, `M_invk = v + M^-1 hf`, `R_full` and the
velocity of `ComputeImpulses`. On the same three compiled steps every entry of
D^T and M^-1 D, b, E, `M_invk` and `R_full` matches bit for bit, and the
built problem gives the same APGD result as the compiled one;
`buildMulticoreContacts` returns them in Wasm and feeds
`solveMulticoreContacts`; given the impulses it adds the contact forces of
`ChSystemMulticoreNSC::CalculateContactForces` (Fc = D γ / h, the values of
`GetBodyContactForce` and `GetBodyContactTorque`), bit for bit on the same
steps. A build takes at most 65536 contacts (2048 through Wasm) and 4096
bodies. Of 44 one-line mutations of the solvers, the sum order, the Jacobian
and the mass terms, 42 fail a test. Of the two that passed, the restart of
CG every 100 iterations now fails the
[restart table](tests/multicore-cg-restart.csv): CG runs of 100, 101, 150
and 400 iterations on a lattice of 100 spheres of alternating mass (780
constraints; the run of 400 meets the tolerance after the restart) agree
bit for bit natively and in Wasm. The product has no sub-block of a
SPINNING stage below its layout, so the other mutation cannot change a
result.
`ComputeImpulses` has no Wasm export.

### Multicore NSC time step

`multicore_contact::system::SystemNsc` is the time step of
ChSystemMulticoreNSC: `UpdateRigidBodies` (the velocity read through Gl of
the stored quaternion derivative, hf with gravity and the gyroscopic torque),
the multicore collision system, the composite material of
`ChContactContainerMulticoreNSC::AddContact` (the default composition laws),
the rows of ChConstraintRigidRigid, the NORMAL, SLIDING and SPINNING stages
of `RunTimeStep` with `SetR`, `ComputeImpulses` and the scatter with
`VariablesQbIncrementPosition` and `VariablesQbSetSpeed`. The
[C++ comparison](tests/multicore_nsc.rs) replays 50 compiled steps of a stack
of three boxes and two spheres that settles and 50 of a sphere with rolling
and spinning friction, a spinning box with a full inertia tensor and a second
sphere on a slope; contacts, iterations, residual and every position,
quaternion and velocity agree bit for bit, natively and through
`createMulticoreSystem` in Wasm. ChSettings.h documents `solver_type` as the
solver of the step, but the compiled step runs the solver of the last
`ChangeSolverType` (APGD by default); the port follows the field unless the
system is built with `compiled_quirks`, and accepts CG and MINRES, for which
`ChangeSolverType` creates no solver. A step that fails leaves the system
unchanged; contact forces of the last step follow `CalculateContactForces`.
A Wasm step takes at most 8192 contacts: 2048 boxes on a floor use 39.6 MiB.
Bilateral constraints, shafts, motors and 3-DOF containers are not part of
the step.

### Multicore SMC time step

`multicore_contact::system::SystemSmc` is the time step of
ChSystemMulticoreSMC: `Setup` (the collision envelope kept at zero and, with
the MultiStep model, 20 contact history slots per body, freed by any other
model), `UpdateRigidBodies` as in the NSC step, the composite material of
`ChContactContainerMulticoreSMC::AddContact`, `ProcessContacts` with the
force kernel of `multicore_contact::smc`, `host_AddContactForces`
(hf += h F), `v = v + M^-1 hf` and the same scatter. The
[C++ comparison](tests/multicore_smc_step.rs) replays 50 compiled steps of a
stack of three boxes and two spheres (Hertz from material properties,
MultiStep, constant adhesion), 50 of a sphere, a spinning box with products
of inertia and a second sphere on a slope (Hooke from user coefficients,
OneStep, DMT adhesion, diagonal inertia) and 50 of two spheres that bounce
off a floor (Flores, Perko adhesion, the history freed in the first step
without contacts). Contacts, history overflows, every position, quaternion
and velocity and `GetBodyContactForce` and `GetBodyContactTorque` of every
body agree bit for bit natively; through `createMulticoreSmcSystem` in Wasm,
whose math functions come from another library, the largest
difference is 4.4e-16. In the compiled kernel all contact points of one
shape pair share one history slot, so a box on a floor counts its contact
duration and tangential displacement once per point; the port keeps that
behavior. A step that fails leaves the system unchanged. A Wasm step takes
at most 8192 contacts: 2048 boxes on a floor use 14.6 MiB.

### Multicore link constraints

`SystemNsc::set_bilaterals` and `SystemSmc::set_bilaterals` take the link
constraints of the system descriptor as `ChConstraintBilateral` reads them:
two body indices, `Cq_a` and `Cq_b` (world linear and body-frame angular
columns) and the right-hand side that `ConstraintsBiLoad_C` and
`ConstraintsBiLoad_Ct` left. The rows follow the contact rows, with the
columns of the lower body index first and zero compliance; every stage
keeps their right-hand side, no projection acts on them, the sub-block
products add their block last, Jacobi and Gauss-Seidel update them after the
contacts, and `PerformStabilization` runs MINRES on the stored product
D_b^T M^-1 D_b of `ChSchurProductBilateral` before the contact stages (the
NSC step) or alone (the SMC step). `CalculateContactForces` leaves the joint
impulses out. The [C++ comparison](tests/multicore_bilateral.rs) replays 200
compiled steps of a chain of two boxes and a sphere on spherical and
revolute joints that swings onto a floor, each from the state before it with
the rows the links injected: APGD after a NORMAL stage with 100
stabilization iterations, BB in SPINNING without stabilization or clamp,
Gauss-Seidel with diagonal inertia, and the SMC step with 50 stabilization
iterations. Contacts, iterations, residual, every state and the Lagrange
multipliers agree bit for bit natively and through `setBilaterals` of
`createMulticoreSystem` and `createMulticoreSmcSystem` in Wasm. Link
kinematics stay with the caller: the rows of ChLinkLock, ChLinkMate or
ChLinkDistance are computed outside the step. Rows of shafts and motors are
not part of the port. A step takes at most 16384 rows.

### Multicore contact reports

`SystemNsc::report_contacts` and `SystemSmc::report_contacts` give the
contacts of the last step as `ChContactContainerMulticore::ReportAllContacts`
passes them to its callback: the two bodies, the points on both shapes, the
contact plane (`SetFromAxisX` of the normal with Y suggested), the distance,
the effective radius, and the force and torque in the contact frame. The NSC
force is the normal impulse and, past the NORMAL stage, the two sliding
impulses divided by the step; the torque the spinning and rolling impulses
in SPINNING. The SMC force and torque are those the kernel applied to body
B, the torque moved to the contact point. `contact_forces` gives the force
(world frame) and torque (body frame) of every body as
`GetContactableForce` and `GetContactableTorque`. The C++ container reads
the torque of body B in the frame of B after the step, while the kernel
computed it at the start of the step (ChContactContainerMulticore.cpp:130):
by default the port uses the frame at the start of the step, and
`SystemSmc::with_quirks(true)` gives the compiled result. The
[C++ comparison](tests/multicore_nsc.rs) checks 216 reports and the
per-body forces every 10 steps of two NSC and two SMC scenes bit for bit
natively and through `contacts` and `contactForces` of
`createMulticoreSystem` and `createMulticoreSmcSystem` in Wasm. Contact
callbacks (`RegisterAddContactCallback`), contacts added outside the
collision system and the collision measures are not part of the port.

### Multicore solver settings

`SystemNsc` keeps what the measures and the solver object of Chrono::Multicore
keep between solves (`solver_memory`): the step length that APGD (L), BB
and SPGQP (α) leave after every solve in the slot of `solver_mode`, the
largest eigenvalue estimate `lambda_max` and the vector of the power
iteration. `cache_step_length` starts APGD, BB and SPGQP from the slot;
`use_power_iteration` from `LargestEigenValue`, warm started from the last
estimate (L = λ for APGD, α = 1.95 / λ for BB and SPGQP);
`update_rhs` rebuilds the normal part of the right-hand side after every
APGD iteration that does not stop (`UpdateR` with `Build_s`); `compute_N`
uses the product of the stored N at the stage of `solver_mode`. Every stage
of a step uses the slot of `solver_mode`, as compiled. The compiled
`UpdateR` dereferences a pointer the solver never receives
(ChSolverMulticore.cpp:34), so the C++ step crashes; the port runs the
documented update, and `compiled_quirks` refuses the step. The power vector
starts from ones on first use, after `change_solver_type` and after a change
of the constraint count, where the C++ code reads uninitialized memory
(ChSolverMulticore.cpp:52, :55). The [C++ comparison](tests/multicore_settings.rs)
replays nine scenes of 50 steps continuously, each flag with the solvers
that read it, bit for bit natively and through the `cacheStepLength`,
`powerIteration`, `updateRhs` and `computeN` options and `measures()` of
`createMulticoreSystem` in Wasm.

### Multicore fluid kernels

`multicore_contact::fluid_kernels` holds the smoothing kernels of
ChFluidKernels.h: the cubic B-spline weight `N` of the MPM grid, the cubic
spline (the SPH module's) and its gradient, poly6 with its gradient and
Laplacian, spiky and its gradient, the unnormalized spiky pair that the
fluid constraints use, the viscosity kernel and its Laplacian, and the
constraint-fluid kernel. The compiled poly6 has no cutoff
(ChFluidKernels.h:91) and the compiled `grad_spiky` is the gradient times
the distance (ChFluidKernels.h:102); by default poly6 is zero past h and
`grad_spiky` is the gradient, and `compiled_quirks` gives the compiled
values. The [C++ comparison](tests/multicore_fluid_kernels.rs) checks 81
points at three smoothing lengths, the boundaries h and 2 h included.
Natively the functions written after the header agree bit for bit and the
SPH cubic spline within 2.3e-15 of the largest value of its column; through
`multicoreFluidKernels` in Wasm, where the math functions differ in the
last bits, every value is within 2.3e-15. The 3-DOF containers that use them are not
part of the port: they need the particle passes of the multicore
narrowphase.

### Blender scene options

To show mate axes, provide `frameLinks` with a list for each frame.
Each entry has two `bodies` and two local `anchors`. An anchor accepts
`position` and WXYZ `rotation`. Set a positive `linkSize` to adjust
the symbol size. The default is 0.04.


Pass `frameBodies` to `exportBlender` to select owners at each frame.
An empty selection hides every owner. Supply all poses, including those
of hidden bodies. Use `frameMeshes` for deforming triangle meshes.
Each frame supplies the same ordered list of mesh IDs, with `positions`,
`indices` and optional `colors` and `uv` for each `mesh`. Selected owners
sharing a mesh also share its geometry changes.


`model.exportBlender(frames, {owners, scene})` accepts `resolution`,
`wireframeThickness`, `cameras` and `lights` in the scene. Each camera
uses `position`, `aim` and `angleDeg`. Each point light uses `position`
and `energy` in watts. Add `body` to either to follow a visual owner.
Use `itemAxes` and `assetAxes` for axis lengths. Only import trusted
export scripts into Blender.

The ChBlender command hooks take Python text, written verbatim:
`customScript` goes to the assets script, `frameData[i]` to frame `i`
before the first owner, and `frameCommands[i][body]` after the state of
a selected owner (`BlenderExport::set_custom_commands`). `background`
is the RGB world colour, white by default. The compiled ChBlender never
writes it although its header says so; `compiledQuirks: true` leaves it
out as the C++ does. Each text holds at most 1 MiB and all texts 4 MiB.

Pass `frameContacts` containing `world.contactReports()` from each frame.
Set `contactStyle.type` to `"arrow"`, `"bar"` or `"sphere"`. Use lengths
in metres or `{perNewton: factor}`. Contact force glyphs omit pure couples.
Enable the add-on's contact display. Sphere output intentionally fixes
the original exporter setting that produces arrows.

### Native thread limits

`parallel::ThreadTeam::default()` uses up to eight native threads.
`set_num_threads(n)` changes that team's default. `map(Some(n), run)`
overrides it for one call. Each worker supplies its index, count and
a disjoint range via `partition(len)`. Use `Operation::apply_with_team`
for matrix batches. `ThreadTeam::serial()` and the Wasm build reproduce
the non-OpenMP path. `createMatrixBatch(module).threadInfo` is available
after awaiting the batch constructor and reports one Wasm worker.
The [comparison](tests/thread_team.rs) compiles the original queries
with and without OpenMP. Host processor counts are machine dependent.

### Rectangular matrices and mesh previews

- `createRectangularBatch(module, {backend: "wasm", precision: "f64"})`
  accepts up to 65,536 column-major 3 × 2 matrices. Use `multiplyVector`,
  `symmetricMultiply`, `transposeProduct` or `conjugate`. For WebGPU use
  `{backend: "webgpu", precision: "f32", device}`. Await all work before
  `dispose()`. The ordinary matrix batch also provides `mixedSvd` and
  `mixedPolar` with f32 storage and f64 arithmetic.
- On a visual model call `bindVsg([{tag: 7, dynamic: true}])` with one
  entry per mesh instance. Call `updateVsg(parent)` after changing the
  geometry or pose. Toggle a tag with `setVsgVisible(7, false)` and
  read RGBA bytes with `renderVsg(width, height, halfExtent)`. This
  unlit preview uses world X and Y, with negative Y at the top. Rebind
  after adding instances or editing UVs. For reversed depth and clipping
  call `renderVsgPerspective(width, height, camera)`. Supply `eye`, `target`
  and `up` triples together with `fovYDeg`, `near` and `far`. The result
  contains `rgba` and `depth` arrays. Both modes omit lighting and textures.

### Display scenes

A display scene holds the shapes, materials, poses and lights of `chrono_vsg` and packs them for a
GPU. Import the scene from `render.mjs`:

```js
import { createRenderScene } from "./render.mjs";
import { createRenderer } from "./render-gpu.mjs";
const scene = await createRenderScene(module);
const steel = scene.material({ diffuse: [.6, .6, .65], metallic: 1, roughness: .4 });
const wheel = scene.shape("cylinder", [.3, .1], steel);
scene.setObject(wheel, { pose: { position: [0, 0, .3], rotation: [1, 0, 0, 0] } });
const renderer = await createRenderer(scene, { canvas });
renderer.render({ width: 800, height: 600, camera: { eye: [2, -2, 1], target: [0, 0, 0] } });
```

- Use `shape` for boxes, spheres, ellipsoids, cylinders, capsules, cones, barrels and rounded
  shapes. All sizes of a unit shape share one vertex buffer.
- Use `mesh` for triangles and `lines` for segments. Add an `object` for each place of a mesh.
- Use `setPoses` for the poses of a time step. A pose changes only the instance buffer.
- Use `setParticles` to draw one object for each particle of a cloud.
- `createRenderer` uses WebGPU, and WebGL2 where WebGPU is not available. `backend` selects one.
  Without a `canvas`, `render(settings, { read: true })` gives the pixels of an offscreen image.
- `renderer.lost` is a promise of a message when the browser drops the GPU context. `render` throws
  after that. Create a new renderer for the same scene on a new canvas to draw again.
- `samples: 4` smooths outlines. The default is one sample, as in Chrono.
- Lights are `sun` and a list of ambient, directional, point and spot `lights`. `sun: { shadows: true }`
  adds shadow maps.
- `symbols` shows frames, centers of mass, contacts and link loads of a system. `segments` stretches
  a segment, spring or cylinder between two points.
- `elements` builds a mesh of tetrahedra, hexahedra, beams and shells with a color for each value,
  or updates it. `legend` gives the texts of the color bar.
- `orbitCamera` applies mouse and key input. `chaseCamera` follows a body with the modes of the
  Chrono vehicles. Both give the `camera` for `render`.
- `pick` finds the object under a pixel ray. `dragPoint` gives the point that a dragged point follows.
- `forceNetwork` draws many segments with one draw call and a fixed capacity. `modes` moves bodies
  in a vibration mode. `flexibleBody` shows a reduced body with its deformation, stress or beam loads.
- `png` makes an image file from the pixels of `render`.
- `scene.gallery(name, width, height)` loads one of the examples in `scene.layout.gallery`.
- `pack` writes the view uniform, the shadow views, the instances and the draw list. `buffer`
  returns them in place. Copy a buffer before the next call.
- `project`, `ray` and `pick` convert between pixels and world points and find an object.
- A camera far from the world origin keeps its precision: the packed positions are relative to a
  point near the camera.

`controls.mjs` connects a page to a scene. It makes plain HTML elements without styles:

- `createControls({ parent, canvas, scene, camera, actions, moved, changed })` adds the panels of the
  Chrono windows and handles the keys and the mouse. Call `update()` for each image to get the camera,
  `show(statistics)` for the counters and `labels(items)` for texts over the image.
- `symbolOptions(controls.options)` gives the options for `scene.symbols`.
- `modesPanel` and `flexiblePanel` are the panels of `modes` and `flexibleBody`. `colorBar` shows a
  color map with its labels, `recorder(canvas)` records a video and `form` makes other panels.

| Input | Effect |
| --- | --- |
| Left drag, right drag, wheel | Rotate, move, zoom |
| Shift and left drag | Select a point of an object and drag it (`moved`) |
| Arrow keys, page up, page down | Move the camera. With a `chaseCamera`: turn, zoom and raise |
| 1 to 5 | Mode of a `chaseCamera` |
| F2, F4, F3 | Rotate left, rotate right, stop |
| M, N, I, O | Show the panels, the camera, the options, the statistics |
| Space, F6, F7, F8, Escape | Actions `flag`, `matrices` (once, each image), `archive`, `quit` |

`node rust/tests/controls.cjs dist-runtime` checks the controls in Chromium.

In Rust, use `chrono_rs::render` for the scene and `chrono_gpu::render::Renderer` for native images.
Both browser back-ends and the native renderer run `rust/gpu/shaders/render.wgsl`. The material model
follows the physically based and Phong shaders of `chrono_vsg`. To compare the back-ends, set
`CHROMIUM_PATH` and run `node rust/tests/render-gpu.cjs dist-runtime`.

The capsule has hemispheres at its ends for all sizes. The C++
scales one unit capsule, so its ends are ellipsoids unless the length is two times the radius.

### Checkpoints, co-simulation and tracked motion

- `saveInternalState` and `loadInternalState` exchange the implicit step
  size and success streak. `createSliderAssembly` additionally exposes
  `saveCheckpoint` and `loadCheckpoint` for matching Chrono ASCII systems.
  Reuse the returned control values with the same model and solver options.
- `createMulticoreSpheres` steps a frictionless open bin. Native Rust
  distributes contact work across workers. Wasm uses the same partition
  order on a single thread.
- `trialImplicit` on a sphere drop stages an exchange window. Use `accept`
  or `reject` to commit or roll back the window. `createInterfaceMap`
  transfers kinematics and sums loads at nearest reference vertices.
- `createCarrierRig` models a wheel with free vertical motion and prescribed
  longitudinal slip. `createM113Track` simulates either the left or right
  full single-pin chain on a fixed chassis without terrain or gravity.

### Sparse solves, vehicle drivers and broadcasts

- `createDirectSolver` accepts `symmetricLower: true` to mirror lower
  triangle entries. An optional `permutation` gives the new zero-based
  position of each original variable for both rows and columns.
  After factorization, `factorInfo()` gives numerical pivot rows,
  determinant sign and the natural logarithm of its absolute value.
- `createClosedLoopDriver(source, path, {targetSpeed})` uses a Bezier
  path and the full chassis reference motion. Call `reset(frame)`,
  then `advance(frame, time, dt)` for steering, throttle and braking.
  Save the driver separately when checkpointing the vehicle.
- `createWheeledReceiver(source, {rank, ranks})` exchanges size-prefixed
  SynFlatBuffers packets for wheeled state and quit. Call `exchange`
  with a packet from each rank in rank order. The host supplies transport.
  A malformed batch leaves the previous remote state intact.

### Controlled motion and vehicle interfaces

- `addTrackedLinearMotor` follows a commanded speed between two anchors.
  Use a prismatic guide separately. `linearMotorTarget` reports the integrated
  command, including after restart. The motor’s own recovery limit
  bounds its correction. Use `world.setMaxPenetrationRecoverySpeed(speed)`
  to set the global Euler recovery clamp. Pass `null` to restore
  the previous per-joint behavior of the motors and NSC contacts.
- The rows of every joint clamp each position correction C/dt at the
  recovery speed of the system, 0.6 m/s by default, as
  `ChLink::IntLoadConstraint_C` does with the linearized implicit Euler
  of `ChSystem` (`Qc_do_clamp`). A body 0.01 m off a universal joint
  moves back at 0.6 m/s in a step of 1 ms, not at 10 m/s
  ([joints-recovery-clamp](tests/joints_recovery_clamp.rs)). A unilateral
  distance row keeps all of its positive slack.
- `convergence()` reports the final accepted Newton trial. Inspect residual
  and weighted update checks independently. An undefined rate is `null`.
- `world.m113Components({chassis, left, right})` gives world hardpoints,
  mass and inertia and suspension loads at prescribed travel. The shoes
  retain the nominal layout under arm and idler motion.
- `createRosVehicle` schedules decoded steering and pedal commands and
  publishes single-return LaserScan packets to local subscribers. The
  host handles discovery, transport and decoding of driver messages.
- `createFmiVehicle` simulates a free chassis with four driven wheels,
  direct steering torques and rigid mounts. Run the same model with
  [FMI 2.0](fmi2/README.md) on Linux. The optional `--vehicle` argument
  selects the model in the FMU packager and C++ reference generator.

### Profiling and step policies

`profiler::Profiler` takes monotonic microsecond timestamps. JavaScript
`await createProfiler(source)` uses the host performance clock by default.
Use `start(name)` and `stop()` around a scope. `snapshot()` lists nested
samples in depth-first order, newest sibling first. Recursive entries
count each call and time the outermost one. `reset()` keeps the tree and
clears its counters. `clearNodes()` frees child records. Both operations
require all scopes to be closed.

Use `profiler.sample("solve", callback)` for a synchronous JavaScript
scope. In Rust keep the `ProfileSample` guard returned by
`profiler.sample("solve", &mut clock)` alive during the operation.
`cursor()` selects the root and its newest child. In JavaScript,
`state()`, `next()`, `first()`, `enterChild(index)` and `enterParent()`
return `{parent, current}` with a null current at the end of a list.
An invalid child index exhausts the list without changing parents.
Create a new cursor after starting another sample or clearing nodes.
`dump()` returns the text report and `cursor.dump(spacing)` restricts it
to the selected subtree. Output is limited to 16 MiB and indentation
to 4,096 characters.

An explicit `policy` on `stepControlled` sets the adaptive factors, the
successful step threshold and how fixed steps handle nonconvergence.
With non-dividing factors, Chrono can advance past the requested endpoint.
Check the returned time. Calls without an explicit policy retain exact
interval clipping.

### Visual assets and contact queries

Nested visual nodes accept caller-supplied poses. UVs and normals can have
separate corner indices. Diffuse texture references store paths only.
`BlenderExport::with_uvs` and `frame_with_materials` write texture references
and animated material values for the host importer.

`stepWaveTank` reports piston and fixed wall forces and optionally bins
the free surface. `meshContacts` and `particlesKineticEnergy` expose DEM
contact witnesses and grain energy. For peridynamics,
`contact.fragmentEnvelopes` configures node and wall detection distances
and a box safety margin. The reference uses frictionless scalar contacts.

### Granular simulation units

`parseDemJson(source, text)` and `dem::json::parse_json(text, &mut params)` read the settings files of the DEM demos (`data/dem/*.json`) as `ParseJSON` of ChDemJsonParser.h: comments are allowed, a member of another type is skipped, `float` members are rounded to single precision, and an unknown enumeration name rejects the file. The C++ writes the members before an unknown name and wraps a negative `psi_T`; the port rejects such a file with the parameters unchanged. `rust/tests/dem_json.rs` compares all 42 members with the compiled parser.

`demSphereDecomposition(source, obj, { scaling, offset, radius })` and `dem::decomp::sphere_decomposition` cover the triangles of a mesh with sphere centres in rows parallel to one edge, as `MeshSphericalDecomposition<float>` of ChDemSphereDecomp.h. `rust/tests/dem_sphere_decomp.rs` matches every centre of the compiled template exactly, with the coordinates of the mesh rounded to single precision as tinyobjloader stores them. The C++ loops have no bound: the row loop ends only when a row is at most 1.5 radii wide, and on a flat obtuse sliver the width falls by about 26 radii per row and grows again past the apex, so at most radii no row lands in that window and the C++ allocates until `std::bad_alloc`. The sliver ends at radius 0.2358 and 0.2853 and runs out of memory at 0.2357 and 0.2854, in the C++ and in the port; the port rejects such a mesh at 2^20 centres (about 8 ms through WebAssembly).

`createDemUnits(source, options)` and `dem::units::SimulationUnits` derive
the scaled units of the C++ granular solver: the mass, time and length of
one simulation unit in user units, the step, radius, gravity and contact
coefficients in those units, and the partition of the box into an even
number of subdomains of about 3.5 diameters. `local(position)` returns the
owner subdomain and the integer offset inside it, and the float position
that C++ reads back. Zero gravity and positions outside the box are
rejected. `compiledQuirks` takes the wall compliance of the material law
from the Poisson ratio of the spheres, as the compiled base class does.
The Hertz length unit takes a cube root of its own, within 0.6 ulp and
with the same bits on every platform and in Wasm. The `cbrt` of a C library
can differ from it in the last bit, so the units of such a build differ by
a few ulp; integer positions and counts stay equal.
`local(position).query` gives the coordinates that the C++ height queries
compare. On a solver, `particleRange(axis)` and `countAtOrAbove(axis,
value)` answer `GetMaxParticleZ` and `GetNumParticleAboveZ` along any axis,
and `contactCount()` the touching grain pairs of the last step.

### Granular solver on WebGPU

The WebGPU backend of `createDem` and `chrono_gpu::dem::Dem` bin the grains
in a hash grid each step, so the cost grows linearly with the grain count.
A grain keeps one tangential spring per partner, up to twelve partners as
in the C++ solver; a step in which a grain touches more fails and leaves
the state unchanged. Fixed grains never separate, so at most 256 of them
may share one cell, as the C++ solver bounds the spheres of one subdomain;
with more, a step on the CPU fails with `Crowded` and the GPU refuses the
scene. A box away from the world origin is simulated
relative to its centre. A grain position is an integer cell of the hash grid
and an f32 offset inside it, as the C++ solver keeps integer positions inside
subdomains, so contacts between grains and with the box faces keep the
resolution of one cell in boxes that reach up to 2²³ cells from the
device origin. Curved boundaries,
planes, spheres and meshes see an f32 position in the frame of the box
centre. With
multi-step friction both copies of the shear history must fit in 64 MiB,
which by the row size allows about 116,000 grains without boundaries.
Through WebAssembly one call moves at most 16 MiB (the shear history, a
batch or a readback), so that the Wasm memory stays below 96 MiB: up to
87,381 grains without boundaries, 58,254 with multi-step friction and
13,797 with 64 planes. A larger scene is refused before anything is packed.

### Matrix diagnostics and settings

`SystemDescriptor::diagnostic` produces Chrono-compatible text. In
JavaScript, `matrixBlocks(oneIndexed)` returns `H`, `Cq`, `E`, `f` and `b`.
`matrixFiles(oneIndexed, fromProducts)` returns `Z` and `rhs`. Both default
to one-based indices. Either assemble directly or set `fromProducts` to
true for an independent column-by-column reconstruction. This slower
diagnostic supports up to 2,048 unknowns in Wasm. The caller chooses
filenames and storage. Descriptor `metadataJSON()` contains a version only.

`readHhtArchive` and `writeHhtArchive` exchange HHT settings by value
or by owning pointer. Saved settings exclude the integrable model,
time and current state. `hhtParameters` applies Chrono's damping limits.

### Imported models and loads

- `parseCableYaml` takes a wrapper and a catalog of YAML strings. It
  supports initially horizontal cables and the first vertical gravity
  response from rest. Node and body IDs are zero-based after import.
- `tessellateStep(source, text, index, { deflection, relative, angular })`
  meshes the shape at a preorder index, with its components, as
  ChCascadeMeshTools with ChCascadeTriangulate (defaults 0.05 m, absolute,
  0.5 rad). Apply its shape frame to move local metre coordinates into
  world space. Every face type that the reader measures is meshed: planes,
  cylinders, cones, spheres, tori, extrusions, revolutions and rational
  B-splines with line, conic and spline trims. A loop may close at, or
  run through, a pole of a sphere or a cone apex; a revolution or B-spline
  face that would close at a pole of its own is refused. A hole may touch
  its outer wire at a vertex. Faces share the vertices of their edges, so
  a solid's mesh is closed, unlike Chrono's, which gives each face its own
  vertices. The surface lies within the deflection of
  each triangle at seven probes per triangle; the test measures this on
  exact primitives and bounds the volume of every data-file mesh by area ×
  deflection. A cavity faces inward. A shell used several times is meshed
  once. More than 262,144 vertices or triangles are refused.
- `arm.torqueDrive(gravity)` starts a fixed-base six-axis arm from rest.
  Pass six motor torques in N m to `step(dt, torques)`. The payload needs
  three positive principal moments. One JavaScript drive can be active per arm.
- `createRm3Heave` simulates a float and a spar in regular waves with
  radiation history and optional power take-off damping. Results are
  ordered float first and spar second. Up is positive.

### Scalar Schur systems

`createDescriptor` and Rust `SystemDescriptor` use each variable's local
inverse when there are no extra blocks. For additional mass blocks, supply
the entire active inverse in row-major order with `setMassInverse`. Blocks
with stiffness or damping disable Schur operations. Check `supportsSchur`
after setting the inverse.

`schurRhs()` writes inverse mass times force into the state.
`schurProduct(lambda, true)` returns the product and reciprocal diagonal.
The local path overwrites the state with the correction when rows are active.
The external inverse path leaves the state intact. `schurIncrement(base)`
uses stored multipliers. Without a supplied base the local path starts at the
current state and the external path starts at zero. `schurIncrementBy(lambda)`
adds to the current state in either case. Supply one multiplier per active row.
`feasibility()` follows Chrono by evaluating disabled constraints as well.

### Curve and surface editing

`elevateDegree()` and `removeKnot(u)` return new rational curves. Use the
stored knot value for `u`. On a surface supply the axis first, for example
`await patch.elevateDegree("u")`. Removal checks that reinsertion recovers
the geometry. Strict tolerances can reject valid high-degree changes.
The C++ reference evaluates the original geometry and derivatives.
The edit algorithms are Rust extensions.

### More simulation interfaces

- `createSliderAssembly` reuses a Jacobian within each trial by default.
  Specify `jacobianUpdate: "EVERY_ITERATION"` to rebuild at each correction.
- `simulateSlewingBeam` models a planar, full-order Euler chain. It reports
  motor torque and tip displacement during spin-up and steady rotation.
- `stepThermoelastic` on a parsed mesh advances temperature and then solves
  for displacement on linear tetrahedra. Deformation does not change heat flow.
- `world.scanHost` uses the CPU renderer's nearest-hit and clipping order.
  A surface closer than the near limit can hide a farther object.
- `createEmitter` accepts a moving box `collector` and reports the reaction
  and family counts. Dense packing with persistent contact is unverified.

### Reading collision debug lines

Call `world.collisionLines(flags, normalScale)` on a standalone rigid
system to obtain `{from, to, color}` triples. Use 1 for outlines, 2 for world bounds and 4
for contact normals. Combine flags with bitwise OR. Normal scale defaults
to 1. Use `System::collision_lines` in Rust. Sphere, box, capsule and
cylinder outlines include the active envelope. Triangle mesh outlines
show each original face without sweep padding.

For persistent drawing, register a function with
`world.registerVisualizationCallback((from, to, color) => ..., scale)`.
Calling `world.visualize(flags)` adds nonzero modes to the active set
and returns the number of lines. Zero skips a frame. Replace the
callback to start a fresh set or pass `null` to unregister.

### Registering collision callbacks

Call `world.contactManifolds()` for a snapshot of dispatcher slots
with body IDs `a`, `b` and an array of `contacts` in model order. In
Rust, `System::contact_manifolds()` returns solver hits and slots.
Use `slot.witness(hits, index)` to orient a contact for that slot.
The query does not run user callbacks. Scalar coupled scenes include
empty manifolds. A compound body pair can occupy several slots.

Use `world.registerBroadphaseCallback((a, b) => boolean)` and
`world.registerNarrowphaseCallback(hit => boolean)` with `world.step(dt)`.
The pair callback runs once per dispatcher slot. A false result
skips every point in that slot. The getters `getBroadphaseCallback()` and `getNarrowphaseCallback()`
return the installed functions. Pass `null` to unregister. In Rust use
`register_broadphase_callback` and `register_narrowphase_callback`
with shared closures. Native clones share these closures. Reset and
checkpoint restore clear registrations. A per-step filter takes their
place for a single call.

The registered narrowphase callback may edit `pointA`, `pointB`,
`depth`, `normal` and `effectiveRadius` before returning true.
Negative depth means penetration. A non-unit normal or a negative
radius invalidates the step. Body IDs cannot be reassigned.
The [mesh callback tests](tests/mesh_filter.mjs) show both APIs.

### Filtering a rigid step

Use `world.stepFiltered(dt, {broadphase, narrowphase})` on a standalone
rigid system. Both functions are optional. Return a synchronous boolean
from each. The first receives two body IDs once per pair with a witness.
The second receives a contact as returned by `contacts()` for each
accepted pair. Return `false` to omit a pair or a point from the solve.
Geometry history survives vetoes. In Rust use
`System::step_filtered(dt, pair, point)`. The JS wrapper checks time and
the complete witness list again before stepping. Callbacks should be
read-only. Mutations made by user code remain in effect. Editing a copy passed to `stepFiltered`
does not change the solve. Use a registered editor for that operation.

### Reporting overlapping bodies

Call `world.collisionProximities()` for an independent query or use
`world.updateProximities()` once per sample to retain broadphase history.
Both return ordered pairs of body IDs, including overlapping fixed bodies.
Expanded bounds can overlap even when the surfaces are separated. Use
`world.proximities()` to read the last update and
`world.reportProximities((a, b) => ...)` to scan it. Returning `false`
stops the scan and the return count includes that pair.
Use `world.registerAddProximityCallback((a, b) => ...)` for ordered
notifications on every successful update. Fresh queries do not notify.
Pass `null` to unregister. `world.clearProximities()` discards report
history. A checkpoint keeps the report, its tree and the pending filter
edits, so a restored world refuses the same edits as the live one
([test](tests/proximity_checkpoint.rs)). Restore clears callbacks.
Use `setCollisionFilter` to preserve filter edit order. Direct edits in
Rust are reconciled in body order. Normal stepping does not sample this
independent tree.

### Casting a segment through rigid bodies

`world.rayHit(from, to, {body, group, mask})` finds the nearest
entry along a world-space segment. The optional filter defaults to
all bodies, group 1 and mask 65535. In Rust call `System::ray_hit`
with `RayFilter::default()`. Meshes, boxes, spheres, capsules and
cylinders participate. The query returns `null` on a miss in JS and
`Ok(None)` in Rust. It rejects invalid IDs and endpoints that collapse
at scalar precision.

The result contains `body`, `point`, `normal` and `fraction`. The
fraction measures distance to the envelope as a proportion of segment
length. The world point is shifted inward along the normal by the
envelope width. The ray excludes the far endpoint and ignores entry
into a layer containing the start. Body insertion order breaks ties
between models. This query uses the current reference pose without advancing
time. Bodies sharing a mesh reuse a local triangle tree when their
envelope and sweep agree. Query `world.modelBounds(id, local = false)`
for one rigid model and `world.collisionBounds()` for the union. The
latter includes fixed and filtered bodies, excluding historical
broadphase expansion. Local bounds include unused vertices.

### Inspecting collision assets

For Bullet-compatible approximate hull triangulation use
`bulletConvexHull(module, positions, {density: 1})` or Rust
`HullPoints::bullet_solid`. Degenerate data can produce a fallback box.
`createBulletQueries(module)` provides `projectLine`, `pointBox`,
`linePlane`, `segmentBox` and `segmentCylinder`.


Use `parseConvexHulls(module, text)` for a vehicle `.chulls` file.
Pass a group's flat positions to `createConvexHull(module, positions,
{density: 1})` for the mesh, source indices, mass properties, support
and containment queries. Degenerate clouds are rejected. The mesh is
available for triangle collision. This API does not add a convex shape
to a world.


`splitConnectedEdge` and `refineConnectedMesh` preserve independent
corner data, including normal, color and texture seams. To weld a
connected asset use `repairConnectedMesh(module, asset, tolerance, options)`.
Optional flags `dropCollapsed`, `dropDuplicates` and `orient` default to
false. Inspect the returned vertex remap and original face IDs before
transferring other data. Orientation is determined per component.
Nested cavities and self-intersections are not detected.


To use the nonzero-area triangles emitted by the Chrono OBJ reader,
choose `surface::ObjSurface::from_obj` or `parseChronoObjSurface`.
This is an explicit alternative to strict import. It preserves emitted
triangles from crossing or incomplete polygons and reports those lines.
`sourceFaces[i]` is the original triangle ID for collision face `i`.
`degenerateFaces` lists removed IDs. Authored normals and UV corners
follow the retained faces. An empty surface is an error.

```js
const asset = await parseChronoObjSurface(module, bytes, {loadUV: true})
const {sourceFaces, degenerateFaces, crossingLines, incompleteLines} = asset
console.log({degenerateFaces, crossingLines, incompleteLines})
if (!crossingLines.length && !incompleteLines.length) {
    world.addBody({fixed: true, mesh: {...asset.mesh, sweepRadius: 0.001}})
}
```


`surface::ObjReport::from_obj` and `await inspectConnectedObj(source, bytes,
{loadUV: true})` preserve the C++ reader’s triangle order before collision
validation. Check `degenerateFaces` for zero-based triangle IDs and
`crossingLines` and `incompleteLines` for one-based source lines. The raw
buffers can include faces unsuitable for contact. Use `parseConnectedObj`
to obtain a validated mesh. The raw reader still rejects invalid indices,
nonfinite values and inputs beyond the polygon work budget.

`readMeshArchive` and `writeMeshArchive` exchange a version-zero by-value
mesh using Chrono’s Linux GCC type names. Scalar, vector, quaternion and
color properties are supported. Filename metadata does not trigger file
access. References and aliases in mesh archives remain unsupported.

### Motion and support loads

`createSliderAssembly` models a planar slider and pendulum with either
`lock` or `mate` constraints. `stepControlled` reports adaptive HHT
substeps. Use `createBeamInertia` to query local section forces and
tangents. The Euler section uses Chrono’s polar-only quadratic torque and
full inertia damping matrix. These can differ under finite differencing.

Use `createLaneChangeMonitor` to filter speed, lateral acceleration and
steering. Its 500-sample speed window and two independent 2 Hz filters
follow the double lane change example. On a coupled shaft system,
`setShaftDirection` and `setShaftPoint` update local attachment data.
`shaftBodyState` distinguishes the Chrono reaction sign from the load
applied to the body.

### Time-domain filters and seat loggers

These functions port `ChFilters.h`. Each filter works on one sample at a
time and keeps its own history. A nonfinite input raises a `RangeError`
and leaves the history unchanged.

- `createFilter(source, kind, parameters)` builds one filter. The kinds are
  `integral`, `derivative`, `pt1`, `pd1`, `pdt1`, `lowpass`, `highpass`,
  `wk`, `wd`, `wf`, `absorbedPower`, `transition`, `transitionF3`,
  `upwardStep` and `shockHorizontal`. The parameter names follow the C++
  arguments (`step`, `ti`, `td`, `t1`, `gain`, `poles`, `fc`, `f3`, `f4`,
  `q4`). Call `filter(u)` and `reset()`.
- `createRunningAverage(source, span)` returns the mean of the last `span`
  samples. `stdDev()` uses the stored samples only. `reset()` clears them.
- `movingAverage(source, data, halfSpan)` smooths an array over
  `2 * halfSpan + 1` points. The window shrinks at both ends.
- `weightVertical(source, data)` applies the ISO 2631-5 vertical shock
  weighting to a series sampled at 160 Hz.
- `createMotionFilter(source, {order, vmax, amax, jmax, step})` limits the
  velocity, acceleration and, for order 3, jerk of a set point.
  `filter(position, velocity, acceleration)` returns the filtered state.
- `createShockLogger(source, step)` collects seat accelerations.
  `se()` gives the equivalent static spine stress and `legacyAz()` the
  legacy vertical limit. `createSeatLogger` reports the ISO 2631-1 metrics.

In Rust, use the `filters`, `shock` and `vibration` modules. The C++
classes divide 0 by 0 for the crest factor and severity when the start ramp
holds the input at zero. The Rust logger returns 0 in that case.

### Point samplers

`sampling::grid`, `sampling::hcp` and `sampling::poisson` port ChGridSampler,
ChHCPSampler and ChPDSampler for boxes, spheres and cylinders along X, Y or Z,
with sizes measured from the center. The grid adjusts the spacing on each
axis to reach both faces. The acceptance test uses the C++ fuzz and
formulas, so the grid and HCP points equal the C++ points exactly. The
Poisson sampler uses a local seeded generator, so its points differ from
the C++ global engine. In JavaScript use `samplePoints(source, { sampler,
center, volume, separation, seed })`; one call accepts at most 2²⁰ grid or
HCP sites and 2¹⁶ Poisson cells in the bounding box.

### Validating results against reference data

`utils_validation` ports utils::ChValidation. `Data::parse` reads a data
file (leading `#` comment lines, a header line, then space-separated rows)
and `Data::from_columns` takes columns, time first. `Validation::compare`
gives the L2, RMS and infinity norms of the differences of every column
after time over the common rows; the time columns must agree to 1e-10 in
the L2 norm. `Validation::of` gives the norms of the columns themselves, and
`passes(kind, tolerance)` is ChValidation::Test. The sums of squares follow
Eigen's SSE2 reduction order (`eigen_sum`), so the norms equal the C++ values
bit for bit. Empty, ragged, non-finite or malformed tables are rejected. In
JavaScript use `validateData(source, sim, reference)` with file text or
column arrays.

### Steering controllers, speed controller and drivers

These functions port `ChSteeringController.h`, `ChSpeedController.h`,
`ChAdaptiveSpeedController.h`, `ChPathFollowerACCDriver.h`, `ChAIDriver.h`,
`ChHumanDriver.h`, `ChDataDriver.h` and `ChVehiclePath.h`. A frame
has a position, a rotation and, where the controller needs it, a velocity in
world axes. Lengths are in metres, speeds in m/s, angles in radians and times
in seconds. A nonfinite input or a nonpositive step raises a `RangeError` and
leaves the state unchanged. The Rust types return `None` or `false` in the same
cases.

- `createPathController(source, path, {type, ...})` builds the XT, SR,
  Stanley or pure-pursuit controller (`type` is `xt`, `sr`, `stanley` or
  `pp`). Call `reset(frame)` and `advance(frame, time, dt)`. The result has the
  sentinel and target points, the error, the raw output and the clipped
  steering. The options are `closed`, `rear`, `lookahead` and the gains and
  limits of the type. In Rust, use `PathSteeringXt`, `PathSteeringSr`,
  `PathSteeringStanley` and `PathSteeringPp` in `controller`.
- `vehiclePath(source, kind, options)` builds the reference paths of
  `ChVehiclePath.h` in the ISO world frame and returns the path API of
  `parsePath`: `"straight"` (`start`, `end`, `intermediate` knots),
  `"circle"` (`start`, `radius`, `run`, `left`, `turns`) and `"laneChange"`
  (`start`, `ramp`, `width`, `length`, `run`, `left`). `toText()` gives the
  text that `createPathSteering` reads. In Rust use `straight_line_path`,
  `circle_path` and `double_lane_change_path` in `driver`. A line of zero
  length is rejected (the C++ code divides by zero).
- `createDataDriver(source, data, {automatic, sorted, compiledQuirks})` is
  `ChDataDriver`. `data` is the text of a driver file or an array of
  `[time, steering, throttle, braking, clutch]` rows. A file has four columns
  with an automatic transmission and five otherwise. As in Chrono, the first
  line that does not hold these numbers ends the read, the rows before it are
  kept, and the values are not clamped. Empty lines are skipped, also the
  empty line of a file with CRLF line ends, as the C++ comment states and as
  Chrono reads the file on Windows. On Linux that line keeps its `\r`, and
  the C++ read stops there; `compiledQuirks` gives that result. With `sorted` (default `true`, as in C++) the
  entries keep their order; with `false` they are sorted by time, and equal
  times keep their order (C++ `std::sort` does not keep it for more than 16
  entries). `synchronize(time)` interpolates with the `std::lower_bound`
  search and holds the end rows. At most 2^18 entries. In Rust use
  `DataDriver::parse(text, automatic, sorted)`,
  `DataDriver::parse_with(text, automatic, sorted, compiled_quirks)` or
  `DataDriver::from_entries(entries, sorted)`.
- `createSpeedController(source, {gains})` is `ChSpeedControllerPID`.
  `advance(frame, targetSpeed, time, step)` returns the unclamped output, the
  forward speed, the error, its derivative and integral. With
  `startDataCollection()` each advance appends the line of the C++ data file,
  up to 2^17 lines, and `outputText()` returns that text. In Rust use `driver::SpeedController`;
  the closed-loop, path-follower and AI drivers use it too.
- `createAdaptiveSpeedController(source, {gains})` keeps a time gap to the
  vehicle ahead. `advance(frame, {targetSpeed, followingTime, minDistance,
  distance}, dt)` returns the unclamped output and the forward speed.
- `createAccDriver(source, path, options)` joins the PID path steering and the
  adaptive speed controller. `set({...})` changes the target speed, the time
  gap, the minimum distance and the distance to the vehicle ahead.
- `createClosedLoopDriver(source, path, {controller: {type, ...}})` uses
  one of the four controllers above in place of the PID steering.
- `createAiDriver(source, gains)` gives pedals from a commanded acceleration.
  `synchronize(time, longAcc, frontAngle, rearAngle, steering)` takes the
  steering from the caller. `configure(gains, threshold)` sets the speed PID.
- `createHumanDriver(source, path, options)` steers and sets the speed from
  a preview of the path and the road borders. `statistics()` returns the
  distance, the average, maximum and minimum speed and the extreme lateral
  accelerations. `advance(frame, speed, acceleration, dt)` takes the lateral
  acceleration in chassis axes.

Each constructor reads the JSON file of its C++ file constructor when you
give the text as `json`: the steering controllers (`createPathController`,
`createPathSteering`), the speed controller, the AI driver and the human
driver. `createAccDriver` takes the text of the steering file as
`steeringJson` and the gains of the speed file as numbers.

The documented behaviour replaces these defects of the C++ classes. Each
has an analytic test, and `rust/tests/control_defects.rs` reproduces each one
through the compiled class (generator `src/tests/rust/control-defects.sh`, replays `rust/tests/control_defects.rs` and `rust/tests/control_defects.mjs`).

- The pure-pursuit controller never tracks its target, and its angle is the
  area of a cross product. The port tracks the target and uses the signed angle.
- The SR reset clears the gains. The port keeps them.
- A closed SR path that holds no projection of the sentinel loops for ever.
  The port stops after one lap.
- The XT heading error tests the length of a normalised velocity against
  1 m/s. The port tests the horizontal speed.
- The Stanley 30 s timer clears the last error but not the integral. The port
  clears both.
- The adaptive speed controller scales the distance in a way that contradicts
  its comment, and it divides by a time gap of zero. The port follows the
  comment and rejects a time gap that is not positive.
- The longitudinal search of the human driver does not end on some closed
  courses. The port stops after one pass over the path points.

`ChPathFollowerDriverSR` passes its arguments to the wrong parameters of the SR
controller, and `ChPathFollowerDriverPP` builds the defective pure-pursuit
controller. The replay uses `ChClosedLoopDriver` with the intended controller.
The port has no data collection, no POV-Ray path export and no file output.

### Assembly and attached mesh data

Use `await createDescriptor(module)` or `SystemDescriptor::default()`
for an empty descriptor. This allows inspection and insertion before
any variables exist. Assembly and explicit layouts still need active
degrees of freedom. `variables()` and `constraints()` return independent
copies of all entries, including disabled ones. Call `beginEdit()` to
stage changes to the current `variables`, `blocks` and `constraints`
arrays. Apply them with `endInsertion()`. The commit validates dimensions
and references, repacks active offsets and drops stale inverse masses and
friction groups. A failed edit leaves the old descriptor intact.
Rust exposes `begin_edit()` with mutable slices on the transaction.

`createDescriptor` takes a snapshot of variable blocks, KRM blocks
and scalar constraints with zero-based indices. To replace the layout,
call `beginInsertion()` on the descriptor. On the returned batch call
`insertVariables`, `insertKrmBlock` and `insertConstraint`, then
`endInsertion()`. Variable indices start at zero in each batch. Validation
failure leaves the old system intact. A successful replacement retains
the mass factor and clears the supplied inverse and any friction groups.

`setFrictionAveraging([1, 5])` averages the Schur diagonal in stored rows
1–3 and 5–7. Each group must have three active rows on the same pair of
variables. Use `[]` to disable averaging. Only the local inverse uses this
preconditioner. The product and scalar projection rules stay unchanged.

Pass an ordered list of rules to `projectMultipliers(values, rules)`
or `projectUnknowns(values, rules)` to override scalar projection.
`{row: 2, lower: -0.5, upper: 0.25}` sets an interval.
`{row: 3, friction: 0.5, cohesion: 0.125}` groups a normal and two
tangents. A positive `rolling` or `spinning` coefficient adds three rows
for spin and both rolling directions. Index rules by stored row. Values
use active order. Invalid groups leave the multipliers unchanged.

A direct solver also exposes `solveRefined(rhs, options)`. Options
include `transpose`, `maxRefinements` (default 2, maximum 100) and
`tolerance` for backward error. Corrections reuse the current factors
and must reduce the residual without increasing backward error.

Choose `readLumpedArchive` or `readLumpedPsorArchive` explicitly for
standalone by-value JSON. Both Chrono solvers report `CUSTOM`.

`transformConnectedMesh` transforms the authored normals with the input
matrix and normalizes them, following Chrono. `mergeConnectedMeshes` offsets
the independent index channels. C++ drops material IDs and user properties
during a merge. Rust keeps IDs in a shared material namespace and requires
the same ordered property schema across parts.

Use `setCapacityCurve` and `setTorqueRatioCurve` to adjust the converter
during motion. `setTorqueCurve`, `setLossCurve` and `setThrottle` control
the thermal engine.

### Editing a live motion sequence

Use `insert(index, segment)` and `remove(index)` with zero-based indices.
Insertion and interior removal recompute sequence timing. Removing the
first or last node keeps cached intervals and endpoints until `setup()`.

On `createSequence`, inspect `node(i)` with zero-based indices. Each node
reports the interval, weight, continuity flags and offsets. `setStart` changes
the declared start. Call `setup()` to recompute node timing and continuity.
A changed callback affects the clamped tail immediately using the previous
offsets. `setNode(i, patch)` and Rust `Sequence::configure` update the
sequence and recompute offsets together. Editing a regular node can reduce
its duration to zero. Automatic fillets still require positive durations.

### Text output and function sampling

Use `formatMathValue(source, kind, value, precision)` with `vector2`, `vector`,
`quaternion`, `coordsys` or `frame`. Rust implements `Display` on the matching
types. Output follows the classic C++ locale with six significant digits
by default and two spaces between components. A frame splits the position
and rotation across two lines. Use JSON to preserve full precision.

`createFunctionLambda(source, f, overrides)` accepts analytic `first`,
`second` and `third` derivatives. Missing orders difference the previous
method. Rust exposes `functions::ScalarFunction`. Use `outputAscii` on
`createFunctionAnalysis` for eight-digit tables. `createIntegral` supports
changing the integrand and interval through `setup`. The stored order is
metadata and the integration is performed once.

### Tensor components and multibody matrix layout

`createTensorTools` supports physical component edits and upper-triangle
construction. `principalValues` follows the C++ values-only order of
largest, smallest and middle. The direction-based result pairs axes with
ascending eigenvalues. Rust uses `Tensor::principal_values` for the first
convention. Use `fromColumnMajor43` and `toColumnMajor43` on
`createMbdMatrices` to exchange 4-by-3 column-major data.

### Raw matrix operations, splines and distributions

`createMbdMatrices` exposes `fromRawQuaternion`, `fromRawAngleAxis` and
`fromRawAxis` for inputs that must retain the C++ coefficients.
`selfAdjointEigen` reads the lower triangle. Compare the reconstructed
tensor when signs or repeated eigenvalues make the eigenbasis ambiguous.

`createCubicSpline` supports `setLeftBC` and `setRightBC` on an existing
spline. Pass `{type: "first", value: 2}` for a slope, `{type: "second", value: -1}`
for a curvature or omit the argument to reset the endpoint. On the object
returned by `createRandom`, `setSeed(value)` truncates a finite input in
[0, 2³²). Construction and `reseed` still require integers. Distribution
getters retain original samples and weights before normalization.

### Coordinate systems and rotation rates

`createCoordsysOps(source)` works on raw XYZ positions and WXYZ rotations.
Rust `math::Coordsys::NULL` has a zero quaternion. The planar projection
sets position Z and quaternion X and Y to zero and preserves the remaining
coefficients. Inverse operations use transpose and conjugation, so they
give true inverses only for unit rotations. A named `coordsys` archive
preserves raw coefficients, including a null or projected rotation.

`createRotation(source)` includes `angleAxisFromQuat` with a full-turn
angle range, `quatFromVec2Vec` and quaternion derivatives from axis,
Rodrigues or angle rates. The finite differences follow the signed C++
branches and their original step scaling. A sign jump at a chart boundary
can dominate those differences.

### Integrating multiple components

Functions returned by `createQuadrature(source)` accept scalar, vector and
rectangular matrix samples of consistent shape. Use `lineRules(first,last)`
or `lineRule(n)` to inspect the one-dimensional nodes. `triangleRule(n)` and
`tetrahedronRule(n)` expose weights normalized to sum to one. Integration
includes the reference area or volume. Rust `QuadratureValue` also supports
fixed-size arrays, including arrays of arrays, and `Vec3`. See the
[high-order comparison](PARITY.md#core-numerics) for accuracy limits.

### Static frame and wrench operations

`createFrameOps(source)` operates on poses with XYZ position and WXYZ rotation.
Rust `math::Frame` transforms points, directions and `math::Wrench` values.
A wrench transformation includes the moment of the force about the new origin.
Use the inverse transformation to bring that moment back to local axes.

### Moving frames

`createMovingFrames(source)` composes motions with `toWorld` or `toLocal`.
Use `fromLocalRates` for local angular rates or `fromDerivatives` for signed
quaternion derivatives. Rust `kinematics::MovingFrame` also evaluates the
first and second rotation-matrix derivatives and motion of a relative point.

A moving frame describes a pose plus linear and angular velocity and acceleration. Each vector uses the parent axes. For example, a camera mounted on a spinning arm has an offset from the arm center. If the camera also pans, its spin axis turns with the arm.

```js
const armMotion = world.movingFrame(arm);
const camera = world.frameToWorld(arm, {
    position: [0.5, 0, 0.1],
    angularVelocity: [0, 0, 1.2]
});
const localCamera = world.frameToLocal(arm, camera);
const armInSupport = world.relativeFrame(support, arm);
```

- `movingFrame(id)` returns a snapshot with `position`, `orientation` (scalar-first quaternion), `velocity`, `angularVelocity`, `acceleration` and `angularAcceleration`. These queries leave the simulation unchanged.
- `frameToWorld(id, local)` composes a relative motion with the body. Omitted vectors default to zero and orientation to identity. An offset alone describes a rigid attachment. Inputs also accept `rotation` in place of `orientation`, so a chassis mount works directly with `world.frameToWorld(chassis.body, chassis.reference)`. The transformation includes Coriolis acceleration and the change of the relative spin axis as the parent turns.
- `frameToLocal(id, worldFrame)` reverses that transformation. `relativeFrame(referenceId, targetId)` expresses the target body’s motion in the reference body’s axes. Use `frameToLocal(id, {})` for the motion of the world origin and axes relative to that body.
- In Rust, `Body::moving_frame()` returns a `kinematics::MovingFrame`. Use `to_world`, `to_local` and `inverse` to compose and invert motion. Convert a static `math::Frame` with `MovingFrame::from`. A chassis also provides `reference_moving_frame(&world)` and `driver_moving_frame(&world)` for its mounts.

### Auxiliary body reference frames

The simulation evolves each body at its center of mass (COM). Collision shapes use a rigid reference frame (REF), initially coincident with COM. This lets a mesh keep its authored origin while the solver applies forces and torques about COM.

```js
// Place the mass center 25 cm above the mesh origin in REF axes.
world.setComToReference(body, { position: [0, 0, 0.25] });
world.setReferenceToWorld(body, { position: [1, 2, 0] });
const mount = world.referenceToCom(body); // REF pose in COM coordinates
const motion = world.referenceFrame(body); // REF motion in world coordinates
```

- `setComToReference` relocates COM and preserves REF pose, velocity and acceleration. `setReferenceToCom` moves the shape while keeping COM motion fixed. Each takes the pose of the first frame expressed in the second. Omitted positions default to zero and rotations to identity.
- `setReferenceToWorld` places REF while preserving COM velocities and accelerations in world axes. C++ pose setters preserve raw quaternion derivatives, which can change reported angular rates when you replace a rotation.
- Configure the offset before attaching joints, local loads or sensors. These stay COM-local, as do explicit SCM mesh overrides. Supply principal moments about COM. Changing the offset leaves inertia and previously saved chassis mounts unchanged.
- Rust exposes `Body::reference_to_com`, `collision_frame()`, `reference_moving_frame()` and the corresponding snake-case setters. Nonidentity offsets add an optional `RF01` checkpoint section. Older readers reject this section. Legacy checkpoints load with identity offsets and retain any chassis geometry previously transformed into COM axes.

### Persistent loads and bushings

Run `node bushing.mjs > bushing.csv` to compare a harmonically driven isolation mount with the analytical displacement and transmitted force over five cycles.

- `system.addLoad(body, { force, local, point, pointLocal, modulation })` registers a force in newtons sampled at the start of every step. The vector uses world axes unless `local: true`. The application point defaults to the body origin and uses body coordinates unless `pointLocal: false`. For a torque, supply `torque` in N·m instead of `force`. An optional `reaction` body receives the opposite torque. A torque with a `reaction` body is `ChLoadBodyBodyTorque` (`BodyLoad::body_body_torque` in Rust), with the loaded body as C++ body B: a local torque acts in the axes of B, a world torque as given. The compiled class keeps the frame of B at construction, so its torque turns with `R_B(t) R_B0^T`: `compiledQuirks: true` (`compiled_quirks`) gives that result, and the [replay](tests/loads_body_torque.rs) matches four compiled scenes to 9.4e-14.
- `modulation` multiplies the vector. Supply a constant number (default 1), `{ type: "ramp", intercept, slope }`, `{ type: "sine", amplitude, frequencyHz, phase, shift }` or `{ type: "sineStep", start, end, from, to }`. Times are seconds. Sine phase in radians and vertical shift default to zero.
- `system.addBushing(a, b, { position, rotation, stiffness, damping, neutralPosition, neutralRotation, preload, yieldForce })` captures a common world attachment frame and returns its index. Rotations are quaternions in wxyz order. Each matrix accepts a six-entry diagonal or 36 row-major entries ordered translation XYZ then rotation XYZ. Optional neutral offsets adjust relative displacement. The six-component preload is subtracted from the spring and damping wrench.
- `yieldForce: [fx, fy, fz]` enables perfectly plastic translations with positive yield limits. Use positive translational stiffness, nonnegative translational damping, and zero rotational terms, coupling terms and preload torques.
- `world.step(dt)` throws a `RangeError` if it cannot satisfy the joints, loads and contacts, and the state stays the one before the step. The message names the cause: `Failed simulation step: the contact solver did not converge`. The other causes are a joint, a shaft coupling or a contact without valid rows (with its index), a singular system matrix, a solver that does not support stiff loads, joint rows that no velocity satisfies, and a result that is not finite. In Rust, `System::step` returns `Error::ConstraintFailure`, and `System::step_failure()` returns the cause as a `StepFailure`. After a failed `Couplings::step`, read the cause from the same world. An invalid argument keeps the general message.
- `consistentDamping: true` lets the damping matrix act once in a step. The default is the motion of Chrono: `ChTimestepperEulerImplicitLinearized` applies the damper of a stiff load at the start velocity and again at the end velocity, so the mount dissipates twice as much as its coefficients state, and a smaller step does not remove this error.
- `compiledQuirks: true` (`Bushing::compiled_quirks`) evaluates the bushing where the compiled class leaves it. `ChLoadBase::Update` (ChLoad.cpp:45-51) calls `ComputeQ` at the state, then `ComputeJacobian`, whose last forward difference (ChLoad.cpp:449-457) calls `ComputeQ` at the angular velocity of B about its own z axis plus 1e-8 rad/s and is not undone. The step then applies that `Q`, and `bushingState` reports that wrench. The Jacobians are still taken at the state. The default evaluates at the state. The difference is the damping column of that coordinate times 1e-8, and it can be observed. [loads_update_state.rs](tests/loads_update_state.rs) and [loads_update_state.mjs](tests/loads_update_state.mjs) check it in closed form: a damper `c` about z between a fixed body and a body at rest turns the body by `-dt c 1e-8 / (I + dt c)` in one step (within 1e-12 relative), while the default leaves it at rest. The same offset in GetContactForce of a stepped ChShaftsElasticGear is matched against C++ in [shafts-elastic-gear-step](tests/shafts-elastic-gear-step.csv).
- `system.bushingState(index)` returns copies of `displacement`, `rate`, `wrench` and accumulated translational `plastic` deformation. The wrench contains force and torque on B in B's attachment frame.
- `system.bushingJacobians(index)` (`Bushing::jacobians` in Rust) returns `ChLoadCustomMultiple::ComputeJacobian` of the bushing at the current state: `q`, the generalized force (per body, the world force in N, then the torque in N·m in the body frame), and `stiffness` K = -dQ/dx and `damping` R = -dQ/dv as 12 rows of 12, by forward differences of 1e-8 with the rotation incremented in the body frame. The implicit step adds `dt R + dt² K` from the same matrices. The [replay](tests/loads_body_jacobian.rs) compares the spherical, mate, generic (coupled, with neutral force, torque and displacement) and plastic bushings with the compiled matrices in one moving state: Q within 1.9e-14 relative, K and R within 1.6% of a declared bound of `64 eps S L / 1e-8` (S the largest stiffness, L = 1 m), which is the rounding of Q divided by the difference step.

The mount measures A relative to B in B’s attachment axes. It adds the neutral translation and postmultiplies the relative rotation by the neutral rotation. The last three displacement components use the shortest rotation vector. The corresponding rates are relative angular velocities. Use small rotations. The matrices can be any finite linear matrices. The caller checks passivity.

A step solves `(M + dt R + dt² K) v = M v0 + dt f` with the joints, shafts and contacts of the world, as `ChTimestepperEulerImplicitLinearized` does. `K` and `R` are forward differences of the bushing force, for elastic and plastic mounts. The step size therefore does not have to resolve the stiffest mode. The bilateral rows have a direct solution. The solver of the world finds the impulses of limits and contacts only: `"bb-contact"` and the default solver converge on the reference scenes, `"chrono-psor"` needs a relaxation factor of about 0.5 for wheels on a suspension, and `"apgd"` fails the step, because it needs a symmetric matrix. In Chrono, contacts and stiff bushings work with `ChSolverADMM` only: PSOR, PJACOBI, APGD and BARZILAIBORWEIN throw an exception. `src/tests/rust/bushing-contact.sh` makes the reference table: a table that lands on three bushed feet, a bushed HMMWV axle with rigid balls on the ground, and a plastic mount. The replays agree within 5e-9 m, 4e-7 m/s and 0.021 N of 15 kN over 400 steps.

Native Rust exposes `loads::BodyLoad`, `Modulation` and `Bushing` through `System::add_load`, `add_bushing` and `bushing`. Querying a mount leaves its plastic history unchanged. A successful step commits that history. Rigid checkpoints include these load definitions and history in an optional section. Older readers can still open new files when no persistent loads or bushings are present.

### Sliding and compound joints

Run `node cardan.mjs > cardan.csv` from the package to drive two shafts through a universal joint at a 30° bend. The input turns at 1 rad/s. For input angle θ and bend β, the expected ratio of output to input speed is cos(β) / (1 − sin²(β) sin²(θ)). The example checks the ratio, the separation of the shaft ends and the perpendicularity of their pins at every step over one revolution.

Joint geometry uses world coordinates at assembly. Each point or direction then follows its own body. The native constructors take the same arguments as their JavaScript counterparts plus a final slice of bodies, available through `system.bodies()`.

| JavaScript method | Rust constructor | Relative motion of B with respect to A |
| --- | --- | --- |
| `addPointLine(a, b, point, axis)` | `Joint::point_line` | A point on B moves along a line on A. Rotation is free. |
| `addPointPlane(a, b, point, normal)` | `Joint::point_plane` | A point on B stays in a plane on A. Rotation is free. |
| `addCylindrical(a, b, point, axis)` | `Joint::cylindrical` | Translation along the axis and rotation about it. |
| `addScrew(a, b, point, axis, lead)` | `Joint::screw` | Couple axial travel to rotation. The signed lead gives metres per revolution. |
| `addPlanar(a, b, point, normal)` | `Joint::planar` | Translation in the plane and rotation about its normal. |
| `addRevolutePrismatic(a, b, point, slide, hinge)` | `Joint::revolute_prismatic` | Translation along the slide and rotation about a perpendicular hinge. Both directions follow A. |
| `addUniversal(a, b, point, axisA, axisB)` | `Joint::universal` | Rotation around two perpendicular axes at a shared point. |
| `addRevoluteSpherical(a, b, pivot, axis, ball)` | `Joint::revolute_spherical` | A massless link holds a ball on B at a fixed radius from a pivot on A. The ball travels in a circle and B can spin freely. |

Use distinct bodies and nonzero directions. Universal joint axes must start perpendicular. For a revolute-spherical joint, the initial pivot-to-ball vector must be nonzero and perpendicular to the pivot axis. When A rotates, the Rust implementation differentiates the moving axis in the plane constraint. Its angular Jacobian differs from the expression in `ChLinkRevoluteSpherical.cpp`, so moving-base results can differ. All six joints support rigid checkpoints. Older readers cannot load the new joint tags.

The screw follows ChLinkLockScrew, with B as the nut (ChLinkLock body 1) and A as the screw. The lead is `SetThread`: travel in metres per positive turn, negative for a left-hand thread. ChLinkLockScrew defaults to 0.05 m. Rust has no default and rejects zero, subnormal and nonfinite leads. In [joint-screw](PARITY.md) gravity drives a nut along four threads for 0.5 s each with `ChronoPsor`. The fourth nut starts 2 mrad off the thread, so the joint must correct the coupling error. Rust and Wasm match C++ to 1.25e-11.

### Particle emission

Use `Emitter::from_families` or set `familyMode` to `"count"` or `"mass"`
to balance cumulative births. Use positive family weights. Independent
sampling remains the default. `chronoFlow: true` separately selects the
inclusive step quota. The seeded mixed-family replay uses the GCC draw
order for constant creators. Other compilers and privately seeded
distributions can produce different sequences.

For separate removal and detection use `Emitter::set_box_remover` or
combine `trigger: { shape: "rectangle", size: [5, 2], margin: 0.5 }` with
`remover: { shape: "outsideBox", size: [6, 2, 3] }`. Existing particles
are removed before checking crossings. A particle needs consecutive
observations within the detector margin. New particles enter the detector
on the next step. Read `eventCount`, `eventMass`, `removedCount` and
`removedMass` from each result. Removal frees active slots and preserves
the cumulative emission budget.

Both packages include `emitter.mjs`. Run `node emission.mjs > emission.csv` from the full example package to drop a seeded mixture of spheres and boxes through a rectangular counter. The demo checks particle counts, masses and orientations.

```js
const emitter = await createEmitter(source, {
    seed: 42, rate: 20, countLimit: 24, position: [0, 0, 1],
    source: { shape: "rectangle", size: [0.6, 0.6] },
    velocity: { direction: [0, 0, -1], speed: [1, 2] },
    families: [
        { shape: "sphere", radius: 0.012, density: 7800, weight: 2 },
        { shape: "box", size: [0.02, 0.016, 0.024], density: 2700 },
    ],
    trigger: { shape: "rectangle", size: [1, 1], remove: true },
});
const snapshot = emitter.step(0.001);
```

The first argument accepts Wasm bytes or a compiled module. Each instance has a separate random stream and rigid-body system. Use SI units, full side lengths and quaternions in `[w,x,y,z]` order.

- `source.shape` accepts `point` (default), `rectangle` (XY size), `disk` (XY radius) and `box` (XYZ size). With `step(dt)`, the source stays at its configured `position` and `rotation`. Gravity defaults to `[0,0,-9.81]`.
- For a moving outlet, call `emitter.step(dt, { position, rotation, velocity, angularVelocity, inheritSpeed: true })` with the owner’s world pose and velocities at the start of each step. The configured outlet pose is local to that owner. In Rust use `Emitter::step_moving(dt, SourceMotion)`. A `MovingFrame` converts using `.into()`. Velocity inheritance adds the owner’s point velocity at birth and its spin. Turning it off keeps the motion term in birth jitter. Existing particles continue independently.
- Set `chronoFlow: true` or construct `particle::flow::Flow::chrono` for Chrono’s inclusive quota. An exact tie emits one more particle if reservoirs permit, even on the first step at zero rate. The next step accounts for the excess. Fractional credits remain the default.
- Supply a local velocity vector, a direction and speed interval, or just a speed interval for isotropic motion. Local `angularVelocity` is in rad/s. Particles inherit world `ownerVelocity` and `ownerAngularVelocity` at birth. Set `uniformRotation` for random alignment or `jitter` for a randomized offset along the velocity during emission.
- Set `rateMode` to `count` (particles/s) or `mass` (kg/s). Optional `countLimit` and `massLimit` stop emission when either is reached. One whole particle can overshoot the mass limit. A step permits up to 2,048 active bodies before removal.
- Supply one to four families with nonnegative selection weights, density in kg/m³ and optional uniform `scale: [min, max]`. For capsules use `{ shape: "capsule", radius, height }`. Flat-ended cylinders use `{ shape: "cylinder", radius, height }` with positive height. Their axis follows local Z. Chrono’s C++ particle generator uses local Y. Scaling multiplies both dimensions. The default family is a 0.01 m radius sphere of density 1,000 kg/m³.
- An optional trigger has its own `position`, `rotation` and `size`. A `rectangle` detects crossings toward negative local Z. `insideBox` and `outsideBox` test each step. Set `remove: true` to discard matching particles.
- `step(dt)` returns `time`, cumulative `totalCount`, `totalMass`, `eventCount`, `eventMass`, and a copied array of active `particles`. Each particle has `mass`, `position`, `velocity`, `orientation`, `angularVelocity`, `shape` and `radius` for spheres, `size` for boxes or `radius` and `height` for capsules and cylinders.

Native Rust exposes `particle::Emitter`, `Config` and a separate `event::MassDistribution` histogram for rectangular detectors. Seeded sampling uses SplitMix64 and uniform orientations. Results are repeatable within a build but differ from Chrono’s C++ random sequence. Use a small time step for the explicit penalty contacts, particularly with light particles. An oversized batch fails without advancing time or consuming random samples.

### Constrained HHT and joint reactions

For small constrained systems implement `constrained_hht::Model<N, M>`
with constant positive diagonal inertia, forces and independent position
constraints. Supply each constraint value and Jacobian row. Call
`state.step(&model, dt, settings)` to get the next `State<N, M>` on
convergence. The fixed-step iteration updates forces and Jacobians
without their derivatives. Reduce the step for stiff loads. Limits are
256 scalar coordinates and at least one bilateral constraint.

```js
const pendulum = await createSliderPendulum(source, { stiffness: 1000, alpha: -0.2 });
const next = pendulum.step(1 / 512);
const [cartX, bobX, bobY, angle] = next.position;
```

The native example is `constrained_hht::SliderPendulum`. Use
`model.initial(cart_x, angle)` for a cold start. The four coordinates
use meters and radians (counterclockwise from +X). The returned
`velocity`, `acceleration`, `multipliers`, `energy` and pivot `drift`
use SI units. A failed step preserves the current state. See the
[LinkMate and LinkLock comparison](PARITY.md#constrained-hht-refinement).

After a successful rigid step, `System::universal_reaction(id)` and
`world.universalReaction(id)` return the world force and moment on A
about its joint anchor. Use the ID returned by `addUniversal`.
`System::distance_reaction(id)` and `world.distanceReaction(id)` return
signed tension in N. Compression is negative and an inactive limit
reports zero. Use the handle returned by `addDistance` or `addDistanceAt`.
Use `System::distance_reactions(id)` or `world.distanceReactions(id)`
for both endpoint loads. Positive tension pulls the anchors toward each
other along their updated line. Each result stores the world anchor,
force, zero moment at the anchor, mass center and moment about that
center. As with `universalReactions`, the poses come from the last
accepted step. Read loads before changing the joint order.
These reactions are unavailable immediately after a restore.

For constrained adaptive HHT use `constrained_hht::State::step_controlled`.
In JS, pass the result back on the next call to keep the accepted step
size and convergence history. Each result contains the accepted substeps
and retry counts. The controller measures Newton convergence. Check
motion accuracy separately by reducing the outer step.

```js
const slider = await createSliderPendulum(source, { alpha: -0.2 });
const previous = slider.stepControlled(1 / 32, {
    relativeTolerance: 1e-5, stateTolerance: 1e-8, multiplierTolerance: 1e-8,
});
const stiff = slider.stepControlled(1 / 32, { ...previous, stiffness: 8000 });
```

### Motors and sliders

Run `node lead-screw.mjs > lead-screw.csv` to back-drive two frictionless screws with 100 N of axial thrust. The screws have leads of +20 and −20 mm per revolution. They travel the same distance and spin in opposite directions. The example compares spin and travel against constant-acceleration motion, accounting for the position error from the 1 ms semi-implicit Euler step.

The initial pose sets zero travel and twist. A positive turn follows the right-hand rule about the supplied axis on A. The solver corrects drift to the nearest thread, so a displacement jump exceeding half a lead can change which turn the joint follows. Use a nonzero lead and keep steps small enough to resolve rotation. The joint models an ideal thread without friction, backlash or end stops.

Run `node crank.mjs > crank.csv` in the package for one complete revolution of a slider crank. The crank starts from rest and an ideal motor immediately imposes π rad/s. The first torque sample therefore includes the startup impulse divided by the 1 ms step. The script compares the piston position and speed to an analytical solution throughout the cycle.

- `addPrismatic(a, b, point, axis)` fixes relative orientation and allows sliding along an axis attached to A. Enter the point and axis in world coordinates at assembly. The returned joint ID selects `world.prismaticReaction(id)` or `System::prismatic_reaction(id)`. The reaction acts on guide A. Force and torque use world axes, with the moment taken about the updated guide anchor. It includes the lever arm to the slider center. Use `world.prismaticReactions(id)` or `System::prismatic_reactions(id)` for both anchors in guide, slider order, including moments about both mass centers. Loads rotate with the guide through the accepted step. Before a successful step or after restoring a checkpoint, Rust returns `None` and JS throws `RangeError`.
- `addRotationMotor(a, b, axis, speed, maxTorque)` controls B relative to A in rad/s. Pair it with a revolute joint for a supported shaft. `addLinearMotor(a, b, point, axis, speed, maxForce)` sets the rate of separation along A’s axis in m/s. Pair it with a prismatic joint for a guided slide. Each motor enforces only one velocity component. Omit the final argument for unlimited effort. With a limit, the motor can fall short of its target.
- `addGear(a, b, axisA, axisB, ratio)` on a rigid system constrains projected angular velocities to ωB = ratio × ωA. Use world axes at assembly. The signed ratio represents an ideal transmission with no tooth geometry or phase correction.
- `addRackPinion(a, b, shaft, direction, radius, pressure = 0, helix = 0)` couples pinion A to rack B at the pitch point. Use the body origins for the pinion center and a point on the rack line. Supply world directions at assembly and a positive pitch radius in metres. With shaft +Z and rack direction +X, a rack below the pinion (−Y) moves at +radius × ω, while one above moves at −radius × ω. The rack direction must have a component perpendicular to the shaft and the rack must lie on a definite side of the shaft. Add a revolute bearing and prismatic guide separately. The ideal model enforces velocity only and reports tangential force on B in newtons. Run `node rack-pinion.mjs > rack-pinion.csv` to check a loaded drive through a reversal.
- Motors and gears return joint handles. Use `setMotorSpeed(handle, speed)` before stepping to change a motor target. After stepping, `driveReaction(handle)` reports the signed effort on B in N or N·m along its positive drive direction. Discard handles on reset.
- `await createPid(source, kp, ki, kd)` provides `update(error, time)`, `terms()`, `setGains(kp, ki, kd)` and `reset()`. Supply absolute simulation time in seconds. Repeated times reuse the previous output, initially zero. A backward timestamp clears the history. The three weighted terms use trapezoidal integration and a backward difference. Apply actuator limits separately.

### Rigid chassis and connectors

Use `world.addChassis(json, options)` on a rigid system or the `world` of a shaft-coupled system. Supply the text of a Chrono `RigidChassis` or `RigidChassisRear` file. Components contribute their rotated inertia and parallel-axis terms. A void subtracts material. A non-diagonal total inertia rotates the simulation body into its principal axes while preserving the vehicle frame.

- `position` and `rotation` place the vehicle reference frame, defaulting to the origin and an identity scalar-first quaternion. Initial `speed` in m/s is along reference X and defaults to zero. A fixed chassis requires zero speed.
- The result contains a `body` ID and body-local mounts. The `reference` and `driver` frames each have `position` and `rotation`. The `front` and `rear` connectors are points. A primary chassis has no front connector and a rear chassis has no driver. Missing fields of these two kinds return `null`. A missing rear connector defaults to the reference origin.
- For a single `MESH` contact shape, supply OBJ text under the exact collision filename, for example `world.addChassis(json, { parts: { "vehicle/VW_microbus/van_chassis_col.obj": objText } })`. The loader applies `Location` in the reference frame. It supports one material at index 0, zero contact radius and no separate shape rotation. Visualization files are ignored. Missing geometry and unsupported collision layouts fail unless you set `omitContact: true` to load just inertia and mounts.
- The rigid solvers use friction and restitution, with normal stiffness and damping for penalty contact (defaults 200,000 N/m and 40 N·s/m). The loader validates optional elastic properties and tangential coefficients. These values do not enter the current force law.
- `world.addRearChassis(parent, rearJSON, connectorJSON)` places a dynamic rear section with aligned reference axes, coincident hitch points and zero initial relative motion. Supply the parent chassis result. The rear part must omit contact geometry. Keep the returned `chassis`, `joint` and optional `actuator` with your checkpoint.

| Connector template | Relative motion |
| --- | --- |
| `ChassisConnectorHitch` | Spherical joint at the trailer hitch |
| `ChassisConnectorFifthWheel` | Universal joint allowing yaw and pitch |
| `ChassisConnectorTorsion` | Roll about reference X with linear stiffness K and damping K/100 |
| `ChassisConnectorArticulated` | Driven yaw about reference Z. Positive input turns the rear clockwise relative to the front |

The package includes an articulated vehicle example with two free chassis sections and no gravity.

```js
const world = await createSystem(source);
const part = async name => (await fetch(`./ACV_${name}.json`)).text();
const front = world.addChassis(await part("FrontChassis"));
const { chassis: rear, actuator } = world.addRearChassis(
    front, await part("RearChassis"), await part("Connector"));
for (let i = 1; i <= 500; ++i) {
    world.setSteering(actuator, 0.25 * (1 - Math.cos(Math.PI * i / 500)));
    world.step(0.001);
}
const angle = world.steeringState(actuator).displacement; // radians
const hitch = world.pointToWorld(rear.body, rear.front);
```

Rust callers use `chassis::ChassisSpec::from_json_with_parts(text, &parts)` with a `BTreeMap<&str, &str>` to resolve collision geometry. The original `from_json` reads the inertial description only. Existing literals need `contact: None` and callers that copied specs by value must now clone them. Use `spec.install(&mut world, frame, speed, fixed)`. Use `install_without_contact` to explicitly omit shapes. Query the vehicle pose with `chassis.reference_frame(&world)`. Pass a parsed `chassis::ConnectorSpec` to `rear_spec.attach(&mut world, &front, connector)` for a rear section.

Run `node articulated.mjs chrono_rs.wasm articulated.bin > articulated.csv` with a new checkpoint filename. The sweep checks hitch alignment and conservation of the overall center of mass. From the repository root run `cargo run --locked --example articulated -- path/to/articulated.bin path/to/articulated.csv` to replay the last 61 samples.

`ChassisSpec::from_json` reads every RigidChassis and RigidChassisRear file of
`data/vehicle`; `src/tests/rust/rigid-chassis.sh` prints the body mass, COM,
inertia, driver frame and connectors that the real classes keep, and the replay
matches them to 1.4e-13. In JavaScript `world.chassisSpec(json)` reads a file
without installing it.

### Vehicle base classes

`vehicle_core` holds the numbers of the base classes in `src/chrono_vehicle`. JavaScript reaches them through `await createVehicleCore(source)`.

- Object tags: `generate_tag(vehicle, part)` puts the vehicle tag in the upper 16 bits and the part tag (`vehicle_core::part_tag`) in the lower 16 bits, as `VehicleObjTag::Generate` does. A vehicle tag of 0x8000 or more gives a negative tag. `extract_vehicle_tag` and `extract_part_tag` decode it. In JS use `generateTag(vehicle, part)` and `extractTag(tag)`.
- Inertia: `transform_inertia_matrix(moments, products, vehicle_rot, body_rot)` is `ChPart::TransformInertiaMatrix`. `InertiaSum::add(&PartInertia { mass, com, inertia, transform })` adds a part's mass, its mass-weighted COM and its tensor about the global origin, as `AddMass` and `AddInertiaProperties` do. JS `composeInertia(parts)` returns the totals after each part. It takes at most 1024 parts.
- World frame: `WorldFrame::iso()`, `WorldFrame::y_up()` and `WorldFrame::from_rotation(matrix)` replace the global `ChWorldFrame`. Each simulation holds one value. `from_rotation` is never ISO, even for the identity. It rejects a matrix that is not a proper rotation. JS `worldFrame(location, { yUp, rotation })` returns the frame data and the base terrain queries at `location`.
- Base terrain: `BaseTerrain { world, compiled_quirks }` has height 0, the world vertical as normal and friction `DEFAULT_FRICTION` (the float 0.8). By default the point is the projection onto the horizontal plane of the world. With `compiled_quirks` it is the compiled `(x, y, 0)`. The two differ only outside an ISO world.
- Gears: `GearBox::new(TransmissionKind::Automatic, &forward, reverse)` is the gear state machine of `ChTransmission`. Gear -1 is reverse, 0 neutral and 1 to `max_gear()` forward. The neutral ratio is `NEUTRAL_GEAR_RATIO` (1e20) and a positive reverse ratio is negated. `set_gear`, `shift_up`, `shift_down` and `set_drive_mode` return the `ShiftEvent` of the C++ callback: `Unchanged`, `Gear` or `Neutral`. An automatic box shifts by hand only with `ShiftMode::Manual` in forward drive. A manual box shifts through neutral to reverse. A gear outside `-1..=max_gear` is rejected; the compiled class stores it. `powertrain::ConfiguredPowertrain` keeps its map transmission gear in a `GearBox`. In JS use `await createGearBox(source, { manual, forward, reverse })`.
- Chassis queries: `ChassisKinematics` holds the motion of the chassis COM frame and the REF frame relative to it, as a `ChBodyAuxRef` does. `ChassisKinematics::initialize(&world, position, rotation, speed, com_in_reference)` and `initialize_rear(&front, front_connector, rear_connector, com)` place the chassis as `ChChassis` and `ChChassisRear` do. The queries follow `ChChassis` and `ChVehicle`. `speed`, `com_speed`, `drag_force` and `slip_angle` use the COM axes. `point_acceleration` is in the REF axes, not the world axes. `roll_pitch_yaw(&world, compiled_quirks)` gives the Cardan angles of the REF rotation seen from the ISO frame, so a Y-up world gives the same angles as an ISO world. With `compiled_quirks` it gives the C++ angles of the raw REF rotation, which in a Y-up world include the world rotation. `roll_pitch_on(normal)` gives them relative to a terrain normal. For an installed `chassis::Chassis` use `chassis.kinematics(&system)`. In JS use `initializeChassis`, `initializeRearChassis` and `chassisQueries` of `createVehicleCore`.
- Driver inputs: `DriverCommands` holds the steering, throttle, braking and clutch of `ChDriver`. The setters clamp as `ChDriver` does (steering to [-1, 1], the others to [0, 1]) and reject NaN with the state unchanged. `log_line(time)` gives the line of `ChDriver::Log` after `LOG_HEADER`. `checkpoint_text()` and `read_checkpoint(text)` follow the ASCII checkpoint; the reader reads each number as `std::istream >> double` does (the reader of `driver::DataDriver`) and takes four finite numbers or changes nothing. In JS use `createDriverCommands`.
- Data files: `data_path::DataPaths` holds the vehicle prefix of `ChVehicleDataPath` (`set_vehicle_data_path`, `vehicle_data_path`, `vehicle_data_file`, default `../data/vehicle/`). In JS use `setVehicleDataPath`, `getVehicleDataPath` and `getVehicleDataFile` of `createDataPaths`.

### Wheels, Fiala tires and rigid terrain

Use a rigid system or the `world` of a shaft-coupled system. The wheel and tire arguments are the text of Chrono `Wheel` and `FialaTire` files. The package includes both HMMWV definitions.

```js
const world = await createSystem(source, [0, 0, -9.81]);
const rim = await (await fetch("./HMMWV_Wheel.json")).text();
const tire = await (await fetch("./HMMWV_FialaTire.json")).text();
const spindle = world.addBody({ mass: 343.6, position: [0, 0, 0.45] });
world.setVelocity(spindle, [4.5, 0, 0]);
world.setAngularVelocity(spindle, [0, 10, 0]);
const wheel = world.addWheel(spindle, rim, tire);
world.addWheelPatch([2, 0, 0], 1, 3, 0.25);
console.log(world.wheelState(wheel).force[2]); // 3477 N at 20 mm compression
world.step(0.00025);
```

- `addWheel(spindle, rim, tire, offset = 0)` adds mass and principal inertias to the spindle once, leaving its center of mass fixed. Multiple wheels may share a spindle. The signed offset in metres follows its local Y axis, positive to the left. Omit the tire or pass `undefined` for a bare wheel. Mounting a wheel creates no rigid collision shape.
- `wheelState(wheel)` returns the wheel center's position, orientation, velocity, angular velocity (`angularVelocity`), local Y spin (`omega`, rad/s), penetration (`depth`, m), force (N) and moment about the wheel center (N·m). Vectors use world coordinates. Queries have no side effects. Each step samples the loads once and transfers them to the spindle.
- The tire uses Chrono’s one-point disc projection, sampling terrain below the lowest point and again at the projection for friction, normal and contact location. The contact axes are normalized for camber. Horizontal discs and centers at or below the first terrain sample have no contact. The vertical force table takes precedence over linear stiffness and continues with the last segment's slope. The patch clamps friction to 0.1–1.
- The model uses instantaneous slip. Mounted tires treat longitudinal speeds up to 1e-10 m/s in magnitude as stationary to suppress residual joint motion. At rest, slip is zero even for a spinning wheel. Start a driven test with some forward speed and use small time steps, particularly near rest. The HMMWV JSON specifies a different vertical force curve and damping from the built-in `tireContact` calibration.

All fitted tires initially sample the same terrain. These surfaces apply only to the wheel model. Rigid and shaft-coupled checkpoints preserve the surfaces, overrides and tire definitions.

| Method on `world` | Effect |
| --- | --- |
| `resetWheelTerrain(height = 0, friction = 0.8)` | Clear shared patches and set the horizontal fallback surface. |
| `addWheelPlane(point, normal, friction = 0.8)` | Add an infinite plane with an upward normal. |
| `addWheelPatch(center, length, width, friction, rotation)` | Add a rectangle. The optional quaternion uses wxyz order. |
| `addWheelHeightfield(center, length, width, friction, columns, heights)` | Add a triangulated grid with at least two rows and columns. Enter heights relative to center Z, starting at the −X, −Y corner with X varying fastest. |
| `wheelTerrain(x, y)` | Return height, friction and normal of the highest matching patch. The first wins ties. The fallback applies only outside all patches. |
| `setWheelRoad(wheel, point, normal, friction)` | Override one tire with a stationary plane. Defaults are the origin, +Z and 0.8. |
| `useWheelTerrain(wheel)` | Remove that tire’s override. |

Native Rust provides `wheel::WheelSpec::from_json`, `wheel::FialaTire::from_json` and `System::add_wheel(spindle, spec, offset, Some(tire))`. Use `wheel_terrain_mut()` to edit shared terrain, `set_wheel_road` and `use_wheel_terrain` for overrides, and `wheel_state` for the current response.

Run these examples from the extracted package.

- `node wheel.mjs chrono_rs.wasm wheel.bin > wheel.csv` records a bouncing and braking wheel. Use a fresh checkpoint filename. From the repository root, run `cargo run --locked --example wheel -- path/to/wheel.bin path/to/wheel.csv` to compare all 241 samples and resume from the WebAssembly checkpoint mid-braking.
- `node rolling-road.mjs > rolling-road.csv` drives four wheels on two generic rigid suspensions through the HMMWV shaft powertrain and then brakes while crossing a low-friction strip. A longitudinal guide holds the chassis at a fixed height. The example checks the tire impulse against the change in speed and replays a checkpoint on the strip.

### SCM on WebGPU (design note)

Chrono's `SCMTerrainGpu.cpp` and `SCMTerrainRaycastGpu.cpp` move two loops of `SCMLoader` to CUDA or HIP. A WebGPU port in `rust/gpu` keeps their contracts and replaces the device code with WGSL. The per-hit soil law of the contact loop is implemented; the ray cast and the body force reduction are not.

- **Soil contact kernel.** `rust/gpu/shaders/scm.wgsl` (`soilContact`) evaluates `soil::Node::step` for many hit nodes in f32: Bekker pressure with the k_c term, the elastic and plastic split, separation, damping and the Mohr–Coulomb and Janosi shear. `soil::device` packs the hits and checks the readback; `chrono_gpu::scm::contact` and `gpuSoilContact(host, dt, hits)` in `rust/web/scm-gpu.mjs` run it, with `host = await createSoilNode(source, soil)`. `host.stepMany(dt, hits)` is the f64 CPU form for the same hits, each from its own history; a batch holds at most 262,144 hits. `rust/gpu/tests/scm.rs` (llvmpipe) and `rust/tests/scm-webgpu.cjs` (SwiftShader) compare 3000 hits of each soil with the CPU, through separation, elastic reloading, plastic loading, damping and shear (the native test also unloads with k_phi above the elastic modulus, loads a hit above a raised plastic sinkage and reaches 1.24 m of sinkage): the largest error is 2.6e-6 of the largest value of each output, within the stated 1e-5. The bound holds for soils whose elastic modulus E keeps E s / p below some 170 at sinkage s and pressure p: the plastic sinkage is stored in f32, so the elastic sinkage is off by up to 2^-24 s, and a soil with E / k_phi = 50,000 loses 1.5e-3 of it. `rust/tests/scm_gpu_host.mjs` tests the Wasm host half, its limits and its memory. `Grid::step_with(bodies, dt, law)` steps a grid outside a `physics::System` with any batch soil law in place of `Node::step`: it finds the hits and patches in f64, calls the law once for each soil of the hit nodes, applies the body loads and commits the node history; `Grid::body_load` reads the load of the last step. `chrono_gpu::scm::step(gpu, grid, bodies, dt)` is that step with the kernel as the law: for a plate pressed 9 mm into the soil while it slides along +X for 40 steps, each force and torque stays within 3.7e-6 of the largest component of the f64 step (test bound 1e-5). The Wasm build has no such step: `System.step` is synchronous, and the WebGPU readback is not.

- **Ray cast** (`ComputeRayCastGpu`, `scm_raycast_kernel`). Inputs: per-body local meshes (vertices, faces, collision margins), uploaded again only when the set of candidate bodies changes, and one rigid transform plus world AABB per body per step. One workgroup handles one ray: each node of the active domain casts a segment along the SCM normal, the threads of the workgroup stride over the faces of every body whose AABB the segment overlaps, and a workgroup reduction keeps the smallest hit fraction with its point, normal and body slot. The CUDA kernel uses 256 threads per ray (`kThreadsPerRay`); in WGSL this is a compute shader with `@workgroup_size(256)`, storage buffers for queries, vertices, faces, transforms and results, and `var<workgroup>` arrays for the reduction. Nodes outside every body's footprint in the SCM plane are culled on the host before upload, as the C++ does.
- **Contact forces** (`ComputeContactForcesGpu`, `scm_compute_forces_kernel` and `scm_reduce_body_forces_kernel`). The host packs one record per hit node (levels, plastic sinkage, shear history, yield stress, normal and tangent, speeds, body slot); one invocation per record evaluates the Bekker, Mohr-Coulomb and Janosi law of `scm_compute_one`; a second pass sums force and torque per body. CUDA uses `atomicAdd` on doubles. WGSL has only 32-bit integer atomics, so the reduction must be a deterministic segmented sum: sort or bucket the records by body slot on the host, then reduce each segment in a workgroup. This also makes the sum independent of scheduling, which the atomic version is not.
- **Precision.** WGSL has no `f64` in core WebGPU. The C++ already defaults to FP32 kernels (`raycast_fp64` is opt-in) and reports 0–0.12 % per-wheel force differences against its CPU reference. A WebGPU port would be FP32 throughout, with node levels kept relative to the SCM frame to limit cancellation, and the CPU path (`scm::Grid`) as the reference.
- **Formulation.** The header of `SCMTerrainRaycastGpu.cpp` records that its formulation does not reproduce Bullet's hits (5.5 cm against 4.3 cm sinkage on the Viper demo), that its CPU reference of the same algorithm agrees with the kernels to 0.09 %, and that the collision margin accounts for only 4.7 mm of the gap. A WebGPU port should therefore port the Bullet-faithful triangle test of `geometry::ray` (margin-inflated triangles in single precision, as replayed by `mesh-ray` and `terrain-rigid`) rather than the CUDA test, so that the CPU and GPU paths agree.
- **State.** Bulldozing, erosion and the visualization mesh stay on the CPU, as in Chrono: only the hit records and per-node updates cross the boundary each step.

### Flat and rigid terrain patches

`createRigidTerrain(source, {height, friction})` ports `FlatTerrain` and the patch queries of `RigidTerrain`. Without patches it is a plane at `height`; the defaults are RigidTerrain's miss values (height 0, float friction 0.8).

```js
const terrain = await createRigidTerrain(source);
terrain.addBox({ position: [0, 0, 0] }, 20, 10, Math.fround(0.9));
terrain.addMesh(objText, { position: [3, -2, 0.25], rotation: [0.98, 0, 0, 0.199] });
terrain.addHeightMap(grayLevels, 64, { position: [40, 0, 0] }, { length: 30, width: 20, hMin: -0.5, hMax: 1.5 });
const { hit, height, point, normal, friction } = terrain.query([12, 1, 5]);
```

- Each query returns `RigidTerrain::FindPoint` (`hit`) and `GetProperties`. The highest patch wins and the first wins a tie. Box patches intersect their top plane whatever the query height. Mesh and height-map patches cast a ray down from the query point through the same single-precision Bullet triangle test as Chrono, so a point below a mesh misses it.
- `addMesh` reads Wavefront text in single precision, as Chrono's tinyobj loader does. The reader is more lenient than tinyobj: a face corner with an empty normal index, such as `f 1 2 3//` or line 101 of `test_terrain_irregular.obj`, makes `CreateFromWavefrontFile` fail, and `RigidTerrain::AddPatch` then dereferences the null mesh; the port loads the face. `addHeightMap` takes gray levels in reading order: a `Uint16Array` as STB returns them, or a `Uint8Array` whose level `g` reads as `257 g`.
- `loadJSON(json, meshes)` replaces the patches with a RigidTerrain JSON description; `meshes` maps each `Mesh Filename` to its Wavefront text. Height-map files are read only by native `Terrain::from_rigid_json`, which takes the decoded gray levels from a callback.
- A terrain holds at most 4096 patches and 524288 mesh triangles. One mesh or height-map patch holds at most 65536 vertices and triangles, as every collision mesh of the port: a height map has at most 182 × 182 levels.
- Point-cloud patches, unconnected mesh soups, friction functors, visual assets and collision bodies are not ported.

Native Rust provides `terrain::Terrain::{add_patch, add_mesh_patch, add_height_map_patch, from_rigid_json, find_point, query}`. `Terrain::sample(x, y)` probes mesh patches from above their highest vertex. `rust/tests/terrain_rigid.{rs,mjs}` replay `src/tests/rust/terrain-rigid.sh`.

### Random road surfaces

`createRandomSurfaceTerrain(source, {length, width, height, friction})` ports Chrono's `RandomSurfaceTerrain`: a plane at `height` with an uneven lane from X = 0 to `floor(length)` m and |Y| ≤ `ceil(width / 2)` m. Length and width are limited to 1000 m: the cosine synthesis grows as the square of the length (2·10⁸ terms at 1000 m). Two tracks follow ISO 8608 spectra as cosine sums whose phases come from libstdc++'s `std::default_random_engine`, so a surface matches Chrono built with GCC.

```js
const road = await createRandomSurfaceTerrain(source, { length: 120, width: 4 });
road.initialize({ preset: "ISO8608_C_CORR", trackWidth: 1.6 });
const { height, normal } = road.query(42.5, -0.8);
console.log(road.summary().rms); // RMS of the node heights of both tracks, metres
```

- `initialize` takes `{preset}` (a `SurfaceType` name or index), `{unevenness, waviness}` (m³, clamped to classes A to H) or `{iri}` (mm/m), with optional `trackWidth` and `correlation`. Correlation applies to classes A to E.
- `mesh()` returns the `GenerateMesh` vertices, normals and faces, and `curves()` the boundary knots of the LINES visualization.
- `mesh()` vertices and `curves()` knots include the height offset; the left curve lies on the +Y edge, with one knot per node.
- Each generation starts a new spectrum, and FLAT clears the RMS and IRI. `compiledQuirks: true` (or `setCompiledQuirks(true)`) reproduces the compiled class instead: spectral lines accumulate across generations, the correlated unevenness overload uses the previously stored unevenness and waviness, FLAT keeps the old statistics, and the mesh and curves drop the offset (the curves also swap sides and drop the end node). With compiled quirks a generation that would pass 32768 spectral lines or 10⁸ cosine terms (lines × nodes) is rejected, so repeated calls stay bounded.

Native Rust provides `terrain::RandomSurface`. `rust/tests/terrain_random_surface.{rs,mjs}` replay 40 terrains from `src/tests/rust/terrain-random-surface.sh`.

### Tire inertia estimate

`tire::estimate_inertia` is the static `ChTire::EstimateInertia`: the
principal moments (kg m^2, spin about Y) of a rubber tire from its width
(mm), aspect ratio (%), rim diameter (inch) and mass (kg). The sidewall
thickness grows in steps of 1 µm until the tread and both sidewalls reach the
mass. Chrono computes the spin inertia of the tread with the inner radius
r - 2t while its mass and tipping inertia use r - factor·t; the documented
mode uses the factor in all three, and `compiled_quirks` gives the compiled
moments. The documented mode rejects a mass that a solid tire of that size
cannot reach; Chrono's search then runs on through negative volumes (315 mm,
80 %, 22.5 in and 180 kg give a sidewall thicker than the section and, with
factor 1, a negative spin inertia), which `compiled_quirks` reproduces up to
a 10 m sidewall. Widths above 5000 mm are rejected.
`estimateTireInertia(source, {width, aspectRatio, rimDiameter, mass,
thicknessFactor, compiledQuirks})` exposes it. `tire-estimate-inertia.sh`
compares 48 tires with factors 1 to 3 exactly in the compiled mode and,
where the mass is reachable, with the default factor in both modes.

### Pac89, Pac02 and TMsimple tires

The handling tires of Chrono mount on the same wheel and rigid terrain as the Fiala and TMeasy tires. The tire description is the text of a `Pac89Tire`, `Pac02Tire` or `TMsimpleTire` file. Its `Template` selects the model.

```js
const wheel = world.addHandlingWheel(spindle, rim, tireJSON, { side: "left" });
world.setWheelRoad(wheel, [0, 0, 0], [0, 0, 1], 0.8);
const load = world.wheelState(wheel);          // force and moment at the wheel center
const slip = world.handlingKinematics(wheel);  // slip, radius, camber, loaded flag
const bristles = world.handlingBristles(wheel); // Dahl tread deflection in metres
```

| Call | Result |
| --- | --- |
| `addHandlingWheel(spindle, wheelJSON, tireJSON, { offset, side, tir, compiledQuirks })` | Mount a tire on a new wheel. `side` is `"left"` or `"right"`. |
| `fitHandling(wheel, tireJSON, { side, tir, compiledQuirks })` | Fit a tire to a bare wheel, for example a vehicle assembly rim. |
| `handlingKinematics(wheel)` | Contact flag, loaded flag, depth, effective radius, spin, internal slip and angle, slip angle, camber and nominal slip. |
| `handlingBristles(wheel)` | Committed longitudinal and lateral bristle deflection. |

Native Rust provides `wheel::HandlingModel::from_json`, `System::add_handling_wheel(spindle, spec, offset, model, side)` and `System::fit_handling`. A `Pac02Tire` JSON file that names a TIR file needs the text of that file: pass it as `tir` in JavaScript, or as the loader of `HandlingModel::from_json_with` in Rust (the second argument is `compiled_quirks`). The reader follows the `ChPac02Tire` TIR parser, including its unit conversion and its fixed-length line buffer.

- `compiledQuirks: true` reproduces the Pac02 library as built. Camber does not reach the force formulas, `[TIRE_CONDITIONS]` is ignored so the pressure terms and `QSY1` are zeroed, `PDX3` is not read from a TIR file, and the vertical force uses the state of the previous step.
- `compiledQuirks: false` (the default) applies the documented behaviour: camber, the pressure terms and `PDX3` act, and the vertical force uses the present state.
- A wheel with exactly zero vertical force gives no force instead of the division by zero of the C++ code. At zero slip the documented Pac02 mode leaves the friction ellipse out of the force; the compiled mode gives a NaN force and the wheel state is rejected.
- The replays against the compiled C++ are `tests/tire_handling.{rs,mjs}` (sweeps of 346, 865 and 1903 rows for Pac89, TMsimple and Pac02) and `tests/tire_rigid.{rs,mjs}` (RigidTire). A rigid wheel needs the NSC contact method (`setNsc()`): the default penalty contact of the system has a stiffness of 1e4 N/m and does not hold a wheel at rest.
- Mounted tires keep their bristle history in checkpoints.

`addRigidWheel(spindle, wheelJSON, tireJSON, { offset, mesh, compiledQuirks })` mounts a `RigidTire`. The tire has no force law: it adds its mass and inertia to the spindle and gives the spindle a cylinder, or the triangle mesh in `mesh` (Wavefront text) when the description has a `Contact Mesh` section. The solver of the world then makes the wheel load, and `wheelState` reports zero force. The spindle takes collision family 1 and the contact material of the tire. A spindle that already has a collision shape is rejected. In Rust use `RigidTire::from_json(text, mesh_loader)` and `System::add_rigid_wheel(spindle, spec, offset, tire, mesh)`. The cylinder centre is `offset` along the spindle Y axis. `compiledQuirks: true` places it along the spindle Z axis, as `ChRigidTire` does in the library as built. A mesh moves by `offset` along Y only when the offset exceeds 1 mm.

### Deformable FEA tires

`tire_fea` builds the meshes of the deformable tires of Chrono::Vehicle: `ANCFTire` (4-node `ChElementShellANCF_3423` or 8-node `ChElementShellANCF_3833` shells), `ReissnerTire` (`ChElementShellReissner4`, with the lugs of `ChElementHexaCorot_8` and their `ChLinkNodeFace` stitches), `ANCFToroidalTire`, `ReissnerToroidalTire`, and the HMMWV classes `HMMWV_ANCFTire`, `HMMWV_ANCF4LumpedTire` and `HMMWV_ReissnerTire`. `TireSpec::from_json` reads the JSON files; `TireSpec::build(frame, compiled_quirks)` creates the nodes (positions, slopes or frames, velocities of the moving wheel), the elements with their bead, sidewall and tread layers, and the rim nodes of `GetConnectedNodes`. `analysis::mass_properties` is `ChMesh::ComputeMassProperties`, `analysis::pressure_forces` the generalised loads of `CreatePressureLoad`, `analysis::internal_forces` the internal forces of the shells.

```js
const tire = await createFeaTire(wasm, "hmmwv-ancf4");   // or the text of an ANCFTire / ReissnerTire file
tire.setDivisions(30, 2, 4, 6);                            // fewer elements around the tire
tire.build({ position: [0, 0, 0.5], angularVelocity: [0, 10, 0] });
const { mass, inertia } = tire.mass();
const load = tire.pressure(200e3);                        // N and N m per node coordinate
```

- `tests/tire_fea.{rs,mjs}` replay `tests/tire-fea.csv` from `src/tests/rust/tire-fea.sh` (5315 rows, ten tires in a rotated, moving wheel frame): node states, element layers and lengths, rim nodes, lug links, mass and inertia, node and element masses, the pressure load at 150 kPa and the internal forces at a perturbed state (for the full-size HMMWV tires a band of 100 perturbed nodes). The largest difference is 3e-13 relative to the largest value of a tire.
- Each lug node is stitched to the triangle of smallest fit, with the arithmetic of `utils::PointTrianglePlaneDistance` (the normal is scaled by the reciprocal of its length, as `ChVector3::operator/` does). Lug points in the mirror plane of two triangles fit both equally to 1e-14, so a plain division picks the other triangle; all 40 lug links of the small tire and all 400 of the full-size `HMMWV_ReissnerTire.json` match the compiled triangles natively. The Wasm sine and cosine differ by an ulp and flip five of the 400 full-size ties; the Wasm replay accepts the mirror triangle only when it shares an edge with the compiled one and fits equally within 1e-12.
- Defaults that differ from the compiled library (`compiled_quirks: true` restores it): the node frames of `ReissnerTire` and `HMMWV_ReissnerTire` turn with the wheel; Reissner tires have the mass of their lumped shell mass matrix and of their lug hexahedra (`V rho / 8` per node) where `ChMesh::ComputeMassProperties` gives zero; every Reissner layer is damped with its own stiffness where the shared `ChDampingReissnerRayleigh` keeps the matrix of its first layer.
- Limits: 512 circumferential and 256 transversal divisions, 20000 nodes, 16 layers per section, 64 materials, 4096 profile points, 4096 lug points and 4096 lug ribbons (copies included), 1 MiB of JSON. The largest mesh stays below 96 MiB of Wasm memory.
- Not ported: `SolidFEATire` and `ChSolidFEATire` (Abaqus mesh, `ChMeshSurface` pressure), the contact surfaces and rim links in a running system, `ChVehicleCosimTireNodeFlexible`, and a tire pressed on a plane.

### Vehicle model classes

The tire classes of `chrono_models/vehicle` set their numbers in code, and the files of `data/vehicle` do not always hold the same numbers (`HMMWV_FialaTire` has a vertical damping of 75 N·s/m, `hmmwv/tire/HMMWV_FialaTire.json` 7500). `src/tests/rust/models-tires.sh` reads the parameters of each compiled class after `Initialize` and writes them in the JSON schema of its template. The table is `src/vehicle_models/tires.tsv`: 35 Fiala, TMeasy, TMsimple, Pac89 and Pac02 classes and 14 rigid tires of the models below, for example HMMWV Fiala, TMeasy, TMsimple, Pac89, Pac02 and rigid and Generic Fiala, TMeasy, TMsimple, Pac89, Pac02, rigid and rigid mesh.

```js
const models = await createVehicleModels(source);
models.classes();                                 // [{ vehicle: "artcar", name: "ARTcar_TMeasyTire" }, ...]
const tire = models.json("Sedan_TMeasyTire");     // for addWheel, fitTMeasy, addHandlingWheel or addRigidWheel
const wheel = world.addHandlingWheel(spindle, rim, models.json("CityBus_Pac02Tire"),
    { tir: models.tir("citybus/tire/CityBus_Pac02Tire.tir"), compiledQuirks: true });
```

In Rust, `vehicle_models::json(class)` returns the text for the existing readers (`FialaTire::from_json`, `TMeasyModel::from_json`, `TMsimpleTire::from_json`, `Pac89Tire::from_json`, `Pac02Tire::from_json_with` with `vehicle_models::tir`, `RigidTire::from_json`). The generator checks every description: the C++ template built from it gives the values of the class to 2.8e-14 (G500_TMeasyTireFront), and to 2.1e-13 for the FEDA springs fitted again. `HMMWV_FialaTire` extrapolates its curve with twice the slope of the last segment, which the template cannot express; the description carries that slope as one more curve point 0.05 m past the table. `tests/models_tires.{rs,mjs}` replay the 27 force-element tires of the ten models, the 8 of the four below and the 8 of the MAN, mrole and UAZBUS models on the sweep of `tire-handling-rig.h` (7439 rows), at depths past the curves and onto the bottoming springs (516 rows), and the Pac02 tires on the right side (865 rows). The largest difference is 8.4e-14, relative to the value or, for a force or a moment, to the wheel load. The Pac02 classes replay the library as built. The tests also compare the mass, inertia and size of all 49 mounted tires and the contact material of the rigid tires.

Engines and gearboxes come from `src/tests/rust/models-powertrain.sh` into `src/vehicle_models/powertrain.tsv`, as `EngineSimpleMap`, `EngineSimple` and `AutomaticTransmissionSimpleMap` descriptions for `ConfiguredPowertrain::from_json` and `createPowertrain`:

```js
const power = await createPowertrain(source, models.json("CityBus_EngineSimpleMap"),
    models.json("CityBus_AutomaticTransmissionSimpleMap"));
```

The templates read speeds in RPM, so each knot and shift point passes through one RPM conversion; the C++ template built from a description gives the sweep of the classes to 1.2e-14. `tests/models_powertrain.{rs,mjs}` replay a `ChPowertrainAssembly` sweep of 24 engine and gearbox pairs and the HMMWV CVT (the ten models, the four below, then the HMMWV, MAN, mrole and UAZBUS pairs) with 417 automatic shifts, reverse, neutral and negative shaft speed (8908 rows, largest relative error 5.7e-14, gears exact), and 816 rows with the engine speed 1e-9 (relative) on each side of every shift point.

`src/tests/rust/models-parts.sh` writes the chassis, wheel, simple brake and shaft brake classes into `src/vehicle_models/parts.tsv` as `RigidChassis` (one component at the center of mass), `Wheel`, `BrakeSimple` and `BrakeShafts` descriptions for `ChassisSpec::from_json`, `WheelSpec::from_json`, `SimpleBrakeSpec::from_json`, `BrakeSpec::from_json`, `addChassis` and `addWheel`. `tests/models_parts.{rs,mjs}` compare the 661 values that the readers return (the ten models, the four below and the MAN, mrole, UAZBUS, CityBus and HMMWV block) with the public getters of the classes: they agree to 1.4e-15 relative, the rounding of the chassis inertia that the reader combines from its component (2.7e-15 for the inertia that the Wasm world reports).

Twelve of the 28 HMMWV, Sedan and CityBus tire, powertrain, chassis, wheel and brake descriptions hold the numbers of their file in `data/vehicle`: the three Pac02 tires, the HMMWV rigid tire, the CityBus transmission, the HMMWV and CityBus chassis, the HMMWV and Sedan wheels and the three brakes. The others differ or have no file: for example the Sedan chassis has 1515 kg in the class and 1550 kg in the file.

The generators cover ARTcar, BMW E90, CityBus, FEDA, Gator, G500 (folder `gclass`), Generic, HMMWV, Jeep Cherokee (folder `jeep`) and Sedan, then MAN, mrole and UAZBUS (folder `uaz`) in a later block of each table (see below), each kind of class in alphabetical order of the folder. A class that holds the parameters of a left and a right class takes the name of its header (`ARTcar_Wheel`). Four conventions keep one template per kind:

- `FEDA_TMeasyTire` and `FEDA_TMsimpleTire` fit a quadratic vertical spring from a curve and keep the coefficients only; their descriptions hold ten points of the fitted parabola at 0.01 to 0.1 m as `Tire Spring Curve Data`, which the template fits again (2.1e-13 relative in the C++ round trip).
- The one-gear boxes of `ARTcar_AutomaticTransmissionSimpleMap` and `Gator_AutomaticTransmissionSimple` have no shift points: `ChAutomaticTransmissionSimpleMap::Initialize` asks for shift bands only with more than one forward gear. Their descriptions hold an empty `Shift Points Map RPM`, which the C++ template and `ConfiguredPowertrain::from_json` accept.
- `Generic_ShockForce` is the law of `HMMWV_ShockForce` and takes the same port keys; `BMW_E90_DoubleWishbone` scales its stops as the Sedan does.
- The tire rig writes the deflection of a loaded tire only: `Generic_FialaTire`, with a damping of 7500 N·s/m, leaves contact without load at 10 m/s of separation.

Left out for now: the ARTcar double wishbones: the `DoubleWishbone` reader takes products of inertia, as the `wishbone-products` case of axle-double shows, but `models-wishbones.sh` does not print them yet, so the ARTcar files themselves are not compared; `FEDA_Pac02Tire`, whose 40 psi TIR file gives NaN forces at standstill in C++; the FEDA double wishbones (air spring with bistops, shock with an internal state) and `Gator_SimpleDriveline`, which have no template.

The same generators also read the parts of the MAN 5t, 7t and 10t, mrole and UAZBUS models and the rest of the HMMWV. Their rows follow the earlier rows of each table:

- `models-parts.sh`: the MAN 5t, 7t and 10t, mrole and UAZBUS chassis, the MAN 5t, mrole and UAZBUS wheels and simple brakes, and the shaft brakes of CityBus, HMMWV, MAN 5t, mrole and UAZBUS (18 classes; the table holds 78).
- `models-tires.sh`: MAN TMeasy, TMsimple and rigid, mrole TMeasy (road, soil and sand) and rigid, UAZBUS TMeasy front and rear, Pac02 (`uaz/tire/UAZBUS_Pac02Tire.tir`) and rigid. The replay grows to 43 force-element tires (7439 rows, 2.7e-14 relative).
- `models-powertrain.sh`: the map and simple engines and gearboxes of MAN 5t and 7t, mrole and UAZBUS, and `HMMWV_EngineSimple` with `HMMWV_ATSimpleMap`. `MAN_5t_AutomaticTransmissionSimple` and `MAN_7t_AutomaticTransmissionSimple` have one forward gear. `HMMWV_AutomaticTransmissionSimpleCVT` is a `ConfiguredPowertrain` CVT description, with the driveshaft speeds and gear ratios of its two ramp knots and its efficiency, replayed 1e-9 on each side of both knots (8908 rows of the table, 5.7e-14).
- `models-tracked-powertrain.sh`: `HMMWV_EngineShafts`, `HMMWV_AutomaticTransmissionShafts`, `mrole_EngineShafts` and `mrole_AutomaticTransmissionShafts`, whose parameters equal the `ShaftPowertrainSpec` of their descriptions.
- `models-drivelines.sh`: the 2WD and 4WD shaft drivelines of mrole and UAZBUS, `MAN_5t_Driveline4WD`, the simple drivelines of MAN 5t and mrole, and their `SimpleDrivelineXWD` classes with the differential bias (`SimpleDriveline::Xwd`). The Wasm test checks the torque share `bias/(1+bias)` under slip.
- `models-steering.sh`: `mrole_PitmanArm`, `mrole_RackPinion1` and `2`, `MAN_5t_RotaryArm`, `MAN_10t_RotaryArm2`, `UAZBUS_RotaryArm` and `mrole_PitmanArmShafts`. The column of each `PitmanArmShafts` class is in the port keys `Steering Column|Gear Ratio`, `Inertia` and `Compliance`, read by `vehicle_models::pitman_column`.
- `models-leafsprings.sh`: `UAZBUS_LeafspringAxle` and the toe-bar axles of CityBus and UAZBUS (`ToeBarSpec`), with their knuckles, draglink and tierod in `models-leafsprings-steering.csv` (the layout of the toe-bar axles of the four models above), and `UAZBUS_SAELeafspringAxle` as an `SAELeafspringAxle` description for `SaeSpec::from_json` and `addSaeAxle`. Its leaf stiffness, bias and preload are read back from the four rotational spring functors of the class, and the generator stops if the template cannot rebuild them. The 48 torques of the four left springs that `SaeSpec` installs equal those of the class (4.4e-16 relative).
- `models-reduced.sh`: `HMMWV_DoubleWishboneReducedFront` and `Rear` and `mrole_DoubleWishboneReducedFront` and `Rear` as `DoubleWishboneReduced` descriptions for `ReducedSpec::from_json`. The 212 values equal the getters. These classes do not hold the numbers of `hmmwv/suspension/HMMWV_DoubleWishboneReduced*.json`.

- `models-vehicles.sh` (the same generator and table as the Duro, Kraz, MTV and U401 vehicles below, variants 5 to 11): `CityBus_Vehicle`, `HMMWV_VehicleFull` (AWD, Pitman arm, simple brakes; and RWD, rack and pinion, shaft brakes as `HMMWV_VehicleFull_RWD_Shafts_RackPinion`), `HMMWV_VehicleReduced`, `mrole_VehicleReduced` and `UAZBUS_Vehicle` (simple brakes; shaft brakes as `UAZBUS_Vehicle_Shafts`) as `WheeledVehicle` descriptions. The generator builds and initializes each C++ vehicle and reads its parts from the object: each `Input File` is the class of the part, and the locations, wheel separation and driven axles come from the object. `vehicle_models::input_files(name)` returns the part catalog that `ShaftVehicleSpec::from_json` and `addWheeledVehicle` take. Installed at the origin, the 30 spindle and wheel positions, the steering link position and the mass of all bodies equal the C++ vehicle (1.5e-16 relative), the driven axles are those of the class, and each brake has the kind and capacity of the class brake (with the compiled quirks below). `UAZBUS_Vehicle.cpp:125-127` connects both differentials of the 4WD driveline to the rear axle, as `Duro_Vehicle` and `U401_Vehicle` do; the description drives axles 0 and 1, the two axles that a 4WD driveline connects, and `vehicle_models::compiled_json(name, true)` gives the compiled [1, 1], which the readers refuse because a driveline drives each axle once. `UAZBUS_Vehicle.cpp:89-90` and `95-96` also put the front brake classes (1600 N·m) on the rear axle, where `UAZBUS_SAEVehicle` has the rear classes (1500 N·m); the description has the rear classes, and `vehicle_models::compiled_json(name, true)` (`compiledJson(name, true)` in JavaScript) gives the compiled brakes. The compiled values are rows of their own (`V` for the driven indexes, `S` for the rear brake classes). `mrole_VehicleReduced::GetWheelbase` returns 4.225 m, the value of the four-axle mrole (mrole_Vehicle.h), while its axles are 3.378 m apart; the description holds the axle distance and `compiled_json(name, true)` the compiled 4.225 m. The bodies of each vehicle are in `models-vehicles-bodies.csv` (variants 5 to 11) and match the installed bodies one by one.

Not in the tables: the MAN suspensions (`MAN_10t_Front1Axle`, `MAN_10t_Front2Axle`, `MAN_5t_BellcrankSolid3LinkAxle`, `MAN_5t_Solid3LinkAxle`, `MAN_7t_Solid3LinkAxle`) and `mrole_DoubleWishbone`. Their shocks use the four-argument `DegressiveDamperForce`, which has separate compression and expansion coefficients; `tsda::Response::Degressive` holds one. `mrole_Driveline6WD` and `8WD` have no C++ JSON template and no reader. `CityBus_SolidAxleFront` and `Rear` are abstract: they do not override the trackbar getters of `ChSolidAxle`. `mrole_VehicleFull`, the MAN vehicles and `UAZBUS_SAEVehicle` need those suspensions; the top-level wrappers (`HMMWV`, `CityBus`, `UAZBUS`, `mrole`, `MAN_5t` and the others) add an engine, a transmission and tires, which no reader combines with a vehicle. `UAZBUS_SAEToeBarLeafspringAxle` damps its rotational springs at 0.05 times their stiffness, and its lateral B spring at 0.05 times the stiffness of A (`UAZBUS_SAEToeBarLeafspringAxle.cpp:219`). The C++ template and `SaeSpec` hard-code 0.01 and have no key for it.

Drivelines, steering mechanisms and double wishbones come from three more generators (the counts below are those of the ten models; the next section adds the classes of the Duro, Kraz, MTV and U401 models):

- `src/tests/rust/models-drivelines.sh` writes `src/vehicle_models/drivelines.tsv`: six `ShaftsDriveline2WD` classes (for example `HMMWV_Driveline2WD` and `BMW_E90_Driveline`), six `ShaftsDriveline4WD` classes (for example `HMMWV_Driveline4WD` and `G500_Driveline4WD`) and `Generic_SimpleDriveline` and `HMMWV_SimpleDriveline` (`SimpleDriveline`), for `ShaftSpec::from_json`, `SimpleDriveline::from_json`, `addDrivelineJSON` and `simpleDriveline`. `tests/models_drivelines.rs` installs each shaft driveline and reads its inertias, gear axes and ratios and clutch limits back from the train: they equal the class getters. `tests/models_drivelines.mjs` spins each one for a step under a driveshaft torque and compares the speeds with the rigid-train value built from the class numbers (1.04e-10 relative, the iterative shaft solve), and the torque split of the simple driveline (exact to 1e-12).
- `src/tests/rust/models-steering.sh` writes `src/vehicle_models/steering.tsv`: four `PitmanArm` classes (ARTcar, FEDA, Generic, HMMWV; the ARTcar steering link has a product of inertia, and the link body takes the principal frame of its tensor), six `RackPinion` classes (BMW E90, CityBus, Gator, Generic, HMMWV, Sedan), three `RotaryArm` classes (CityBus, G500, `Cherokee_Steering`), and `HMMWV_PitmanArmShafts`, which has no template: its arm is a `PitmanArm` with the arm limit, 780 degrees at the wheel over the gear ratio 26, and its column is in `hmmwv::pitman_arm_shafts`, which reads the arm from this description. The values that the readers return equal the getters (557 with the classes added below). The class limits differ from the files: the Sedan rack turns its pinion 0.08/0.03 rad (152.8 degrees) and the CityBus rack 5.5 rad, where both files say 15.5 degrees. `tests/models_steering.mjs` installs each mechanism and checks its mass, center and full-lock target (1.1e-14 relative).
- `src/tests/rust/models-wishbones.sh` writes `src/vehicle_models/wishbones.tsv`: `BMW_E90_DoubleWishbone` (with tierod bodies), `Generic_DoubleWishbone`, `Generic_DoubleWishboneFront` and `Rear`, `HMMWV_DoubleWishboneFront` and `Rear` and `Sedan_DoubleWishbone` for `DoubleSpec::from_json` and `addDoubleWishbone`, with the springs and shocks of `models-tsda.h`. The 616 geometry values equal the getters. Two force laws have no key of the C++ JSON template and take port keys of `tsda`: `Sedan_DoubleWishbone` scales its stop curve to twice the spring rate (`set_stops`), written as `Bump Stop Curve Data` and `Rebound Stop Curve Data`, and `HMMWV_ShockForce` switches to its hydraulic bump rates outside 12.76 to 16.48 in, written as its six constructor arguments (`Midstroke Compression Coefficient` to `Bumpstop Maximum Length`, read as `tsda::Response::Banded`). `tests/models_wishbones.{rs,mjs}` compare 590 spring and shock forces with the class functors, at each stop and window length and the next double on each side and at 15 m/s (2.8e-16 relative). The C++ template, which ignores the stop tables and gets the midstroke rates as a damping curve to 10 m/s, differs from the class at 218 of them.
- `src/tests/rust/models-multilink.sh` writes `src/vehicle_models/multilink.tsv`: `Generic_MultiLink` and `Sedan_MultiLink` for `MultiLinkSpec::from_json` and `addMultiLink`. Their linear springs and dampers have JSON forms, so the 192 geometry values and the 60 force samples of `tests/models_multilink.{rs,mjs}` equal the class exactly.
- `src/tests/rust/models-leafsprings.sh` writes `src/vehicle_models/leafsprings.tsv`: `CityBus_LeafspringAxle` for `LeafSpec::from_json` and `addLeafspringAxle`. Its shock is the formula of `DegressiveDamperForce` and takes those keys. Its spring is linear with bump and rebound stops whose curve ends at 12500 N for 0.05 m, written in the port keys `Bump Stop Curve Data` and `Rebound Stop Curve Data`. `tests/models_leafsprings.{rs,mjs}` compare the 33 geometry values (exact) and 65 forces of each class with the class functors (2.2e-16 relative over the four leaf spring classes added since; the SAE class adds one sample, 1.4e-12 N at its minimum length, where the template differs). The C++ template applies its default curve, which rises to 125000 N at 0.06 m, and differs from the class at the 10 samples of each class more than 0.05 m past a stop, by up to 112500 N.
- `src/tests/rust/models-tracked.sh` writes `src/vehicle_models/tracked.tsv`: the tracked parts of the M113 and Marder models, one description per side where the classes differ by side (`M113_SprocketSinglePinLeft`, `M113_Idler_Right`), for the track readers and exports: sprockets of the three pin layouts (`TrackSprocket::from_json`, `trackSprocket`), idlers (`Idler`, `trackIdler`), idler and road wheels and the Marder support rollers (`TrackWheel`, `trackWheel`), suspensions (`DamperSuspension`, `trackDamperSuspension`), single-pin, double-pin (one and two connectors) and band-bushing shoes (`TrackShoe`, `BandShoe`, `trackShoe`, `trackBandShoe`), brakes and drivelines, chassis, track assemblies and the `M113_Vehicle_SinglePin`, `M113_Vehicle_DoublePin`, `M113_Vehicle_BandBushing` and `Marder_Vehicle` vehicles. An `Input File` names the description of the part, so `TrackAssemblyDescription::load(vehicle_models::json)` and `TrackedVehicleDescription::load(vehicle_models::json)` read a whole vehicle from the table; in JavaScript pass each named description in the `parts` of `trackAssembly` or `trackedVehicle`. The tensioner, torsion spring, shock and RSDA functors of the classes are sampled and written as the coefficients of the template, and a law that is not linear stops the generator. The table also holds the variants with track bushings and RSDA (`M113_TrackAssemblySinglePinBushingsRSDALeft`), the two-connector double-pin chain, the BDS driveline and the brakes that the assemblies do not build. Every M113 assembly builds `M113_BrakeSimple` and every Marder assembly `Marder_BrakeShafts`, whatever its `brake_type` argument; the table names the brake of `BrakeType::SIMPLE`, the default of `M113` and `Marder`. `vehicle_models::tracked_json(name, brake, compiled_quirks)` (`trackedJson` in JavaScript) gives the brake of the requested `BrakeType`, as `SetBrakeType` documents; with `compiled_quirks` it gives the brake that the classes build. `tests/models_tracked.{rs,mjs}` compare 1612 values (1548 through Wasm) with the getters and functors of the classes: masses, inertias, points, profiles, contact materials and shapes, tensioner forces, spring torques and shock forces at sign changes and zero rate, the track offsets, and the sprocket and idler wheel positions of each vehicle after `Initialize` at the origin; they agree exactly. The 127 shoes of `M113_Vehicle_SinglePin` after `Initialize` at the origin equal the single-pin chain that `TrackAssemblyParts::single_pin_spec` lays out from the table at the track offsets (`singlePinTrack` in JavaScript) to 1.8e-15 m. `TrackedVehicleParts::bodies` (`trackedVehicleBodies` in JavaScript) places every body of a vehicle read from the table; `tests/models_tracked.{rs,mjs}` compare the mass, centre of mass and pose of the 654 bodies of the four vehicles after `Initialize` at the origin with the C++ classes (7.3e-15 relative, `models-tracked-bodies.csv`), including the Marder chain, whose rollers do not enter the layout. The 211 band shoes and their web segments have no port layout. The suspension bushings of `M113_Suspension` have no key in the C++ template and the ANCF band shoe and assembly have no reader, so neither is in the table.
- `src/tests/rust/models-tracked-powertrain.sh` writes `src/vehicle_models/tracked-powertrain.tsv`: the M113 and Marder engines and transmissions as `EngineSimple`, `EngineSimpleMap`, `EngineShafts`, `AutomaticTransmissionSimpleMap` and `AutomaticTransmissionShafts` descriptions for `ConfiguredPowertrain::from_json`, `ShaftPowertrainSpec::from_json`, `createPowertrain` and `addShaftPowertrain`. `M113_AutomaticTransmissionSimple` and `Marder_AutomaticTransmissionSimple` have one forward gear and no shift points (`ChAutomaticTransmissionSimpleMap::Initialize` asks for bands only with more than one forward gear); their description holds an empty `Shift Points Map RPM`, which the C++ template reads and `ConfiguredPowertrain::from_json` accepts for one forward gear only. `tests/models_tracked_powertrain.{rs,mjs}` replay each simple pair in a `ChPowertrainAssembly` on the sweep of `models-powertrain.h` and around every shift point (1504 rows, 1.2e-15 relative), and compare every parameter of the shaft classes with the spec read from their descriptions (exact); the Wasm test installs and drives the shaft pairs.

With these parts the HMMWV 4WD, the Sedan and the CityBus of `data/vehicle` assemble with class descriptions for every part that the table holds; the CityBus toe-bar front axle still comes from the files in that test (the table now holds `CityBus_ToeBarLeafspringAxle`), and the Sedan file has double wishbones on both axles where `Sedan_Vehicle` has `Sedan_MultiLink` at the rear. To build a vehicle, take the manifest from `data/vehicle`, give the class descriptions where the table has the class, then fit the tires:

The same generators then cover the Duro, Kraz (tractor and trailer), MTV (FMTV front, LMTV and MTV rear) and Unimog U401 (folder `unimog`) models, appended to each table after the ten models above:

- `models-parts.sh`: the chassis, wheels and brakes, the rear chassis of the Kraz trailer, LMTV and MTV as `RigidChassisRear`, the LMTV and MTV torsion connectors (`ChassisConnectorTorsion`) and the Kraz fifth wheel (`ChassisConnectorFifthWheel`), for `ChassisSpec::from_json`, `ConnectorSpec::from_json`, `addChassis` and `addRearChassis`.
- `models-powertrain.sh`: the Kraz, FMTV and U401 simple engines and gearboxes, and the Duro and FMTV shaft engines and gearboxes (`models-powertrain-shafts.csv`). `FMTV_AutomaticTransmissionShafts` fills its torque converter capacity factor map with the engine torque map; `ShaftPowertrainSpec::from_json` refuses it, and the tests compare the FMTV gearbox with the Duro capacity map in its place.
- `models-drivelines.sh` and `models-steering.sh`: the 2WD and 4WD shaft drivelines, `FMTV_SimpleDriveline` and the four rotary arms.
- `models-tires.sh`: the TMeasy, TMsimple and Fiala tires and the rigid tires of the four models.
- `models-leafsprings.sh`: the tube axles of seven templates (`LeafspringAxle`, `ToeBarLeafspringAxle`, `DeDionAxle`, `ToeBarDeDionAxle`, `PushPipeAxle`, `ToeBarPushPipeAxle`, `SolidThreeLinkAxle`) for `LeafSpec`, `GuidedSpec` and `TruckSpec`, with the drag link point of a toe-bar knuckle signed by the side that the class actuates.
- `models-subsystems.sh` writes `src/vehicle_models/subsystems.tsv`: `FMTV_AntirollBarRSD` (`AntirollBarSpec`, `addAntirollBar`) and `MTV_Balancer` (`BalancerSpec`, `placeBalancer`).
- `models-vehicles.sh` writes `src/vehicle_models/vehicles.tsv`: `Duro_Vehicle` and `U401_Vehicle` (`ShaftVehicleSpec`, `addWheeledVehicle`), `Kraz_tractor` with its twin rear wheels (`MultiAxleSpec`, `addMultiAxleVehicle`), `Kraz_trailer` (`TrailerSpec`, `addTrailer`) and `MTV_Vehicle` with the walking beam (`WalkingBeamSpec`, `addWalkingBeamVehicle`). Each is a `WheeledVehicle` (or `WheeledTrailer`) description whose `Input File` keys name the part classes, so the parts map is the table itself:

```js
const parts = Object.fromEntries(models.classes().map(({ name }) => [name, models.json(name)]));
const truck = sim.addWalkingBeamVehicle(models.json("MTV_Vehicle"), parts, { position: [0, 0, 0.5] });
```

`tests/models_vehicles.{rs,mjs}` install the five vehicles and compare the mass, the chassis center of mass and the spindles with the C++ vehicles after `Initialize` (3.3e-16). They also compare the steering limits, and the mass of every body against `models-vehicles-bodies.csv`, one by one natively and as a sum through Wasm. `Duro_Vehicle` and `U401_Vehicle` pass the driven suspension indexes [1, 1] to their 4WD driveline, which connects both differentials to the rear axle (`models-vehicles-run.csv`, 200 compiled steps of settle, throttle and steering: the front spindle torques stay 0), and their `GetWheelbase` returns 2.3 m with the axles 3.88 m and 1.72 m apart. The descriptions hold the front and rear axles [0, 1] and the axle distance; `vehicle_models::compiled_json(name, true)` (`compiledJson(name, true)`) gives the compiled [1, 1] and 2.3 m from the upper case rows of the table, and the reader refuses [1, 1]. The same function gives the compiled converter map of `FMTV_AutomaticTransmissionShafts`. `ChPushPipeAxle` and `ChToeBarPushPipeAxle` leave their Panhard rod out of `GetMass`, so `ChVehicle::GetMass` of `U401_Vehicle` is 30 kg short of the bodies it adds; the tests compare the bodies. The roll stabilizer that `Duro_Vehicle::Initialize` adds (two rockers and four rods, 90 kg, outside every subsystem) is not installed. `LMTV_Vehicle` and `MTV_Vehicle` with leaf springs are left out: no reader takes a rear chassis on a torsion connector with a steering subsystem and plain axles, or leaf spring axles on a rear chassis. The wrappers `Duro`, `Kraz`, `LMTV`, `MTV` and `U401`, which pick a vehicle, a powertrain and tires by option, have no port.

With these parts the HMMWV 4WD, the Sedan and the CityBus of `data/vehicle` assemble with class descriptions for every part that the table holds; the CityBus toe-bar front axle still comes from the files, and the Sedan file has double wishbones on both axles where `Sedan_Vehicle` has `Sedan_MultiLink` at the rear. To build a vehicle, take the manifest from `data/vehicle`, give the class descriptions where the table has the class, then fit the tires:

```js
const car = system.addWheeledVehicle(manifest, { ...files,
    "sedan/chassis/Sedan_Chassis.json": models.json("Sedan_Chassis"),
    "sedan/wheel/Sedan_Wheel.json": models.json("Sedan_Wheel"),
    "sedan/brake/Sedan_BrakeSimple.json": models.json("Sedan_BrakeSimple") });
for (const wheel of car.wheels) system.world.fitTMeasy(wheel, models.json("Sedan_TMeasyTire"));
```

The descriptions leave out the contact shapes of the chassis, the `use_mesh` option of the rigid tires, the collision cylinder that `HMMWV_Wheel` adds for the rim, and the visualization meshes.

### Rigid suspensions and pivoting axles

On a shaft-coupled system, `addRigidAxle` reads a Chrono `RigidSuspension` or `RigidPinnedAxle` definition and installs both sides together. The first attaches two spindle hinges directly to the chassis. The second connects them to a tube that rolls about a longitudinal pin on the chassis. Both models omit steering, springs, dampers and collision shapes.

```js
const system = await createShaftCoupledSystem(source, [0, 0, -9.81]);
const chassis = system.world.addBody({ fixed: true, position: [0, 0, 0.45] });
const json = await (await fetch("./RigidPinnedAxle.json")).text();
const axle = system.addRigidAxle(chassis, json, [0, 0, 0], [0, 0]);
const wheels = axle.spindles.map(id => system.world.addWheel(id, rim, tire));
system.world.addWheelPatch([0, axle.track / 2, 0.01], 2, 1, 0.8);
system.step(0.0005);
```

- Use the wheel and tire file text from the preceding example. The last two axle arguments default to zero. Supply the suspension origin in chassis coordinates and relative left and right wheel speeds about local +Y in rad/s. The assembly inherits chassis motion at each center. Each shaft follows its spindle’s absolute angular velocity about local −Y.
- `track` is the separation of the spindle centers in metres. `spindles`, `hubs`, `shafts` and `couplings` hold IDs in left, right order. Use the hub joint IDs for simple brakes, shaft IDs for shaft brakes and drivelines, and coupling IDs for reaction torques. `tube` and `pin` identify the pivoting body and joint, or are both `null` for a direct mount. Keep the IDs alongside the system checkpoint.
- Native Rust uses `axle::RigidAxleSpec::from_json` followed by `spec.install(&mut world, &mut train, &mut couplings, chassis, location, spin)`. The resulting parts advance with `Couplings::step`.

Run `node articulation.mjs chrono_rs.wasm articulation.bin > articulation.csv` in the package with a new checkpoint filename. The left tire starts on a 10 mm step. Follow the axle roll and the load at each tire for 0.3 s. From the repository root, run `cargo run --locked --example articulation -- path/to/articulation.bin path/to/articulation.csv` to resume the moving axle in native Rust and compare the remaining samples.

### Reduced double wishbone suspension

Use a Chrono `DoubleWishboneReduced` definition with a linear spring and damper. Each side has an upright, a spindle, a revolute hub, a shaft and five massless rods. Two rods represent each control arm. The fifth connects the upright to the chassis or a steering link. The package includes the HMMWV front and rear definitions.

```js
const system = await createShaftCoupledSystem(source, [0, 0, -9.81]);
const { world } = system;
world.setJointSolver("bb");
const chassis = world.addBody({ fixed: true });
const front = await (await fetch("./HMMWV_DoubleWishboneReducedFront.json")).text();
const axle = system.addReducedAxle(chassis, front);
world.applyForce(axle.spindles[0], [0, 0, 2000]);
system.step(0.00025);
const { length, velocity, force } = world.springState(axle.shocks[0]);
```

- The optional arguments after the JSON text are the chassis-local suspension origin, initial left and right wheel speeds in rad/s and the steering link body ID. The first two default to zero. Install the suspension with the link at its neutral position.
- `spindles`, `hubs`, `shafts`, `couplings` and `track` follow the rigid axle conventions. Use `uprights` as shaft brake supports. Each side of `rods` lists the upper front, upper rear, lower front, lower rear and tie rod joint IDs. `shocks` holds two spring IDs. Supply collision geometry or tires separately.
- In Rust use `axle::ReducedSpec::from_json`, then `spec.install(&mut world, &mut train, &mut couplings, chassis, location, spin, steering)`. Use `None` for chassis-mounted tie rods. Read spring loads with `world.spring_state(id)`.

Run `node wishbone.mjs chrono_rs.wasm wishbone.bin > wishbone.csv` in the package with a new checkpoint filename. The example applies a 2 kN pulse at the left spindle and checks all ten rod lengths. From the repository root, run `cargo run --locked --example wishbone -- path/to/wishbone.bin path/to/wishbone.csv` to replay the final 51 samples in native Rust.

### Double wishbones with rigid control arms

`system.addDoubleWishbone(chassis, json, location, spin, steering)` uses the same optional arguments as `addReducedAxle`. Each arm has its own mass and inertia. The two inner hardpoints define the pivot axis on the chassis, and the outer hardpoint defines a ball joint on the upright. The spring and shock attach separately to the lower arm.

```js
const system = await createShaftCoupledSystem(source, [0, 0, -9.81]);
const { world } = system;
world.setJointSolver("bb");
const chassis = world.addBody({ fixed: true });
const json = await (await fetch("./HMMWV_DoubleWishboneFront.json")).text();
const axle = system.addDoubleWishbone(chassis, json);
system.step(0.00025);
const spring = world.springState(axle.springs[0]);
const damper = world.springState(axle.shocks[0]);
```

- Read `upper`, `lower` and `uprights` for body IDs. Each pair is in left, right order. For `hinges`, `bushings` and `balls`, select the side first and then the arm, upper first. Each chassis pivot has either a hinge or a bushing ID. The other is `null`. Read a bushing with `world.bushingState(id)`. Spindles, hub joints, shafts, couplings and track use the reduced axle conventions.
- Native Rust uses `axle::DoubleSpec::from_json` and `spec.install(&mut world, &mut train, &mut couplings, chassis, location, spin, steering)`. The upright and both arms read moments and products of inertia in their own body frames, or in the chassis frame when `"Vehicle-Frame Inertia"` is true (`ChPart::TransformInertiaMatrix`). A body with a full tensor takes the principal frame of that tensor, so its world inertia matches Chrono while its body axes differ; an indefinite tensor is rejected. Arm pivots can use revolute bushings. Tie rod bushings are unsupported.
- Massless tie rods use distance joints in `tierods`, with `links` set to `null`. A tie rod `"Mass"` makes a body and then requires `"Inertia"` and `"Radius"`, as `DoubleWishbone::Create` does; each rod has a body, an inboard universal joint and an outboard ball joint. Use `links[side].body`, `links[side].universal` and `links[side].ball`. In this case both `tierods` entries are `null`.
- Stiff bushings enter the step as implicit terms. Run `node pivots.mjs > pivots.csv` in the package to compare 10 µs and 5 µs steps over a 20 ms steering ramp. The file reports left spindle motion, damper load and upper pivot displacement for the HMMWV bushing and shock map variants. The last column measures the distance between spindle positions at matching times.
- Run `node double-wishbone.mjs chrono_rs.wasm double-wishbone.bin > double-wishbone.csv` in the package. A 6 kN pulse acts on the left spindle. The example checks tie rod lengths and computes the expected spring and damper loads from the original curves. Replay with `cargo run --locked --example double_wishbone -- path/to/double-wishbone.bin path/to/double-wishbone.csv` from the repository root.

### Spring and damper curves

Use `world.addTsda(a, b, localA, localB, json)` to attach a translational spring and damper between two body-local anchors. Supply JSON text for a single Chrono spring, shock or combined force law. The ID works with `world.springState(id)`. In Rust, pass the result of `tsda::ForceLaw::from_json` to `world.add_tsda`.

```js
const law = JSON.stringify({
    "Free Length": 0.4, "Minimum Length": 0.3, "Maximum Length": 0.5,
    "Spring Curve Data": [[-0.1, -1200], [0, 0], [0.1, 900]],
    "Damping Curve Data": [[-1, -150], [0, 0], [1, 250]]
});
const shock = world.addTsda(a, b, [0, 0, 0], [0, 0, 0], law);
```

Each row gives extension from free length in metres or extension speed in m/s, followed by force in newtons. Curves interpolate linearly and hold the nearest endpoint outside the table. Total force is preload minus the two curve values plus the bump or rebound stop force. Stops use absolute lengths and Chrono’s standard force curve. For a linear law supply `Spring Coefficient` or `Damping Coefficient` or both. A spring needs `Free Length` and may include `Preload` and both stop lengths. The parser rejects mixed coefficient and curve fields.

- A spring with stops can replace the default stop curve with `Bump Stop Curve Data` and `Rebound Stop Curve Data`, both `[travel past the stop in metres, force in newtons]` tables, as `SpringForce::set_stops` does. The C++ JSON reader has no such keys; the class descriptions of `vehicle_models` use them.
- For the damper of `HMMWV_ShockForce` supply `Midstroke Compression Coefficient`, `Midstroke Rebound Coefficient`, `Bumpstop Compression Coefficient` and `Bumpstop Rebound Coefficient` in N·s/m and `Bumpstop Minimum Length` and `Bumpstop Maximum Length` in metres, and no other key. Between the two lengths, both included, the midstroke rates act, elsewhere the bump rates; the rebound rate acts at zero and positive speed. The C++ JSON reader has no such keys.
- For a degressive damper supply `Damping Coefficient`, `Degressivity Compression` and `Degressivity Expansion`. The force opposes extension speed and is divided by one plus the stroke’s degressivity times the absolute speed.
- For a shock map, supply `Deformation` as increasing lengths in metres and `Map Data` as rows of increasing velocity in m/s followed by one force in newtons per length. Each axis needs at least two entries. The map uses bilinear interpolation and extrapolates from edge cells. The JSON convention sets the free length to zero, so the map uses the actual length. The force equals `Preload` (default zero) minus the mapped value. Omit free length, stop lengths and other force laws for a map.

### MacPherson struts and multi-link suspensions

Use either suspension on the front or rear axle. Both take the chassis body ID, a JSON string, the chassis-local suspension offset, two initial spindle rates in rad/s, and an optional steering link. If you omit the steering link the tie rods attach to the chassis. Both models use rigid pivots, diagonal inertias and massless tie rods.

```js
const system = await createShaftCoupledSystem(source, [0, 0, -9.81]);
const { world } = system;
world.setJointSolver("bb");
const part = async name => (await fetch("./" + name + ".json")).text();
const mount = world.addBody({ fixed: true });
const arm = world.addPitmanArm(mount, await part("PitmanArm"),
    [1.1, 0, -0.4], [0.98699637, 0, 0.16074256, 0]);
const front = system.addMacPhersonStrut(mount, await part("MacPhersonStrut"),
    [1.25, 0, -0.21], [0, 0], arm.link);
const rear = system.addMultiLink(mount, await part("MultiLink"), [-1.25, 0, -0.21]);
for (let i = 1; i <= 80; ++i) {
    world.setSteering(arm.actuator, 0.02 * (i / 80) ** 2);
    system.step(0.0001);
}
const springForces = [front, rear].map(axle => world.springState(axle.springs[0]).force);
```

- The MacPherson strut slides and rotates in a cylindrical guide on the upright. A universal joint anchors its top to the chassis. Read the body IDs in `struts`, the guide IDs in `cylinders` and the lower control arms in `lower`.
- The multi-link model uses an upper arm and separate lateral and trailing links. Read their IDs in `upper`, `lateral` and `trailing`. Both the spring and damper attach to the trailing link. Their hardpoints may differ.
- Read `springs`, `shocks`, `tierods` and `spindles` in left and right order. Use `lower` for the strut's anti-roll bar supports and `trailing` for the multi-link axle.
- Native Rust provides `axle::StrutSpec` and `axle::MultiLinkSpec` with the same `from_json` and `install` arguments as `DoubleSpec`. To select the suspension by the file's template, use `wheeled::SuspensionSpec::from_json`.

Run `node independent.mjs chrono_rs.wasm independent.bin > independent.csv` in the package to compare two front axles under the same steering command and 3,500 N left spindle load. From the repository, run `cargo run --locked --example independent -- path/to/independent.bin path/to/independent.csv` to verify the steering angles, left-right height differences and suspension forces across a checkpoint.

### Independent rear suspensions and anti-roll bars

Use `system.addThreeLinkIRS(chassis, json, location, spin)` or `system.addSemiTrailingArm(chassis, json, location, spin)` on a shaft-coupled system. The mounting location is relative to the chassis body. Both the location and the pair of initial spindle rates in rad/s default to zero. Each suspension returns left and right `spindles`, `hubs`, `shafts`, `couplings`, `arms`, `springs` and `shocks`, plus the track width in metres.

- A three-link suspension has a trailing arm, an upper link and a lower link per wheel. The `upper` and `lower` arrays hold body IDs. Each side has three `balls` at the arm and two `universals` at the chassis.
- A semi-trailing arm pivots around the line through its inner and outer chassis mounts. Use `hinges` for the two revolute joint IDs. Both models support initial toe and camber, separate spring and damper forces, and rigid pivots.
- `world.addAntirollBar(chassis, supports, json, location)` installs an `AntirollBarRSD` with two rigid half arms, a central torsional spring and damper, and two massless droplinks. Pass the two trailing arms, lower control arms for full wishbones, or uprights for reduced wishbones. The result contains `arms`, `hinges` (chassis and center), and `droplinks`. Signed width and height locate the rods relative to the bar mount.

The packaged Polaris example uses the vehicle reference origin as the fixed chassis origin and loads the left wheel.

```js
const system = await createShaftCoupledSystem(source, [0, 0, -9.81]);
const { world } = system;
world.setJointSolver("bb");
const chassis = world.addBody({ fixed: true });
const part = async name => (await fetch(`./Polaris_${name}.json`)).text();
const rear = system.addThreeLinkIRS(chassis, await part("Rear_TrailingArm"), [0, 0, 0.07]);
const bar = world.addAntirollBar(chassis, rear.arms, await part("Antirollbar"),
    [-1.999488, 0, 0.4318]);
for (let i = 0; i < 240; ++i) {
    if (i >= 80) world.applyForce(rear.spindles[0], [0, 0, 2500]);
    system.step(0.0001);
}
const loads = rear.springs.map(id => world.springState(id).force);
```

In Rust parse the part with `axle::ThreeLinkSpec::from_json` or `axle::SemiSpec::from_json`. Call `spec.install(&mut world, &mut train, &mut couplings, chassis, location, spin)`. Use `antiroll::AntirollBarSpec::from_json` and `bar.install(&mut world, chassis, supports, location)` for a bar.

Run `node three-link.mjs chrono_rs.wasm three-link.bin > three-link.csv` in the package to measure the bar twist and suspension forces. Run `cargo run --locked --example three_link -- path/to/three-link.bin path/to/three-link.csv` in the repository to check the results in native Rust.

### Suspension replays against chrono_vehicle

`axle-assembly.sh` loads each suspension data file with `ReadSuspensionJSON`, mounts it on a fixed chassis with a tilted pose and writes one table per family. `axle_replay.rs` and `axle_replay.mjs` read the same data file with `SuspensionSpec::from_json`, install it with `SuspensionSpec::install` and compare:

- Assembly: body count, total mass, each body's center, rotation and principal moments, each joint's type, anchor and hinge axis, each rod length, and each spring-damper's anchors and rest length. The largest difference is 2e-15 in every family.
- Four load phases of 40 steps with 0, 2000, −1000 and 3500 N at each wheel center: spindle position, rotation, velocity, track, toe, camber, and the length, rate and force of every spring-damper. The bounds are 1e-6 m, 1e-3 m/s and 0.1 N. The largest differences are 3e-7 m (bushed leaf axle) and 1.5e-2 N.

Run the generator with `bash ref.sh src/tests/rust/axle-assembly.sh OUT [family]`. The browser replay compares body and spring states only, because the browser API does not report joints. Chrono caches the force of a `ChLoadBodyForce` until the next `Update`, so the generator calls `Update` after it sets the force. The family `unsolved` holds two data files. `HMMWV_DoubleWishboneFront_bushings.json` has stiff bushings, which Chrono integrates implicitly: the step solves `(M + dt R + dt² K) v = M v0 + dt f`, with `R` and `K` from forward differences of the bushing force. Rust solves the same unsymmetric system (`joints/implicit.rs`) and agrees with Chrono over all 160 steps, within 1.6e-8 m, 8e-6 m/s and 7e-3 N. `van_SemiTrailingArm.json` has a spring of 55 kN/m and a damper of 8.3 kN s/m on a 3 kg arm. Both codes diverge there after step 3, so only the first steps are comparable and a test checks that the speeds grow in Rust as in Chrono.

### Steering replays against chrono_vehicle

`steering-assembly.sh` builds ChRackPinion, ChPitmanArm and ChRotaryArm from their data files with `ReadSteeringJSON`, and HMMWV_PitmanArmShafts, mounts each on a fixed chassis with a tilted pose at a rotated steering frame and writes one table per family. `steering_replay.rs` and `steering_replay.mjs` read the same files with `RackSpec`, `PitmanSpec` and `RotarySpec`, install them and compare:

- Assembly: body count, total mass, each body's center, rotation and inertia tensor, and each joint's type, anchor and axis. The Pitman and rotary hinge is a rotation motor in Chrono; the linear actuator of the rack is the drive of the Rust rack.
- 160 steps of 1 ms: the steering input ramps to 0.5, holds, ramps to full lock and returns, while 0, 400, −250 and 600 N act at a body point of the steering link. The tables hold the position, rotation, velocity and angular velocity of the link and of the Pitman arm at steps 1, 10 and 40 of each phase.

The rack, the Pitman arms and the rotary arms follow Chrono to 5e-13 m, 5e-13 rad, 2e-10 m/s and 5e-10 rad/s. The position rows of an arm hinge turn with the arm, as in ChLinkMotorRotationAngle.

A Pitman or rotary steering follows a `ChFunctionSetpoint`: in each step the arm holds the setpoint of the step plus the backward difference of the setpoint times the step, and the residual is removed at no more than 0.6 per second (`ChLinkMotorRotationAngle`). A rack follows a constant displacement, so its target is the position at the end of the step, and the correction is clamped by `set_rack_speed_limit(…, Some(0.6))`. Run the generator with `bash ref.sh src/tests/rust/steering-assembly.sh OUT [family]`.

`ColumnSpec::install` (`addPitmanColumn` in the browser) replaces the motor of a Pitman arm by the shafts of ChPitmanArmShafts: a position motor turns shaft C1 against the fixed shaft C, a rigid gear or a torsion spring joins C1 to A1, a reduction gear joins A1 to A, and A turns with the arm. `hmmwv::pitman_arm_shafts` holds the numbers of HMMWV_PitmanArmShafts and mrole_PitmanArmShafts. `PitmanColumn::set_steering` (`setColumnSteering`) sets the input of the next step. The replay follows Chrono to 6e-13 m, 5e-12 rad, 4e-11 m/s and 2e-10 rad/s, and the shafts to 2e-13 rad and 8e-11 rad/s.

`setJointSolver("minres")` stands for ChSolverMINRES and the direct solvers: the bilateral rows are solved with the projection of `"bb"`, as the YAML models that name MINRES are. `pitman-solvers.sh` steps the HMMWV Pitman arm once by 10 ms with the input 0.01 and each Chrono solver; [pitman_solvers.rs](tests/pitman_solvers.rs) and [pitman_solvers.mjs](tests/pitman_solvers.mjs) replay ChSolverSparseQR and ChSolverMINRES with `"minres"` to 9.6e-13 m and 9.6e-11 m/s or rad/s (where the projection stops) and ChSolverPSOR with `"chrono-psor"` to 1.2e-16 m and 5.6e-14 m/s. The mounting rotation of the fixture is a unit quaternion: Chrono uses a rotation of another norm as it is and Rust normalizes it, which moves the step by 5e-9 m and 2.6e-6 m/s for every solver. ChSolverAPGD stalls at its first iterate in Chrono, with the same step at 50 and 1000 iterations; the Rust APGD runs on rows of another scale and sign and is not matched.

Two rules of the C++ class limit its use:

- Chrono gives the coupling of shaft A the arm axis in world coordinates, but ChShaftBodyRotation reads it in the axes of the arm. The arm then turns too far when the chassis has a roll or a pitch angle. Rust uses the axes of the arm. The replay sets the axis of Chrono to compare the two.
- Shaft C is fixed in the world, so the column holds the absolute angle of the arm. A chassis that turns about the arm axis leaves the arm behind. Rust has the same rule. Use `PitmanSpec::install` on a vehicle that turns.

### Trailer replays against chrono_vehicle

`trailer-assembly.sh` builds a `WheeledTrailer` from its data file (`ultra_tow/UT_Trailer.json` and `utv_trailer/UTV_Trailer.json`), attaches it to a fixed, tilted `HMMWV_Chassis` and compares the assembled bodies, joints and spring-dampers, then 160 steps of 1 ms with 0, 2000, -1000 and 3500 N at each spindle of the first axle. A second table replaces the hitch connector by a fifth wheel. `TrailerSpec` in `rust/src/wheeled/trailer.rs` reads the manifest from text and a map of part texts, mounts the rear chassis at the connector of the front chassis and assembles the axles; `addTrailer` exposes it through Wasm. The replays run in `axle_replay.rs` and `axle_replay.mjs`.

The assembly agrees to 1e-15. Under load the hitch trailer differs from Chrono by 6.8e-9 m at the spindle, 1.2e-9 m and 5.0e-9 rad at the trailer chassis and 4.7e-7 m/s in velocity; the fifth wheel agrees to 6.2e-10 m and 6.7e-10 rad. A hub brake is a torque element in Rust and a link in Chrono, so the comparison counts it and skips its anchor. A rear chassis whose reference frame is rotated away from the front chassis is rejected.

### Balancer subchassis

`BalancerSpec` in `rust/src/wheeled/balancer.rs` is `ChBalancer` read from a
`Balancer` file: two walking beams hinged to the chassis, with a pitch stop.
`placeBalancer(source, chassisJson, balancerJson, {position, rotation, speed,
location, compiledQuirks})` places it on a chassis and returns both beams with
their hinge point and axis. `vehicle-balancer.sh` compares the placement on
three chassis poses, at rest and moving, to 2.2e-15. The compiled class
creates the beams at rest on a moving chassis and applies the chassis rotation
twice to the hinge axis; `install` keeps the beams moving with the chassis and
the hinge in chassis axes, and `install_with(..., true)` or `compiledQuirks`
gives the compiled result. The stop is a maximum distance between beam and
chassis anchors on a chord of the beam, where Chrono limits the hinge rotation.
Both bound sin(pitch / 2), so the stop angle is the same: `vehicle-balancer-stop.sh`
swings a beam into each stop on a fixed chassis and agrees to 7.1e-16 in the
rotation and 1.4e-13 rad/s in the pitch rate. The rows differ in scale (the
chord is `size.x` times sin(pitch / 2)), so the recovery speed clamp acts
differently: a beam that starts 0.3 rad past a 0.14 rad stop returns at a
pitch rate 0.35 rad/s lower than in Chrono. On a free chassis the impact
differs by up to 1e-2 rad/s.

`Balancer::inertia_properties` gives the composite mass, center of mass and
inertia of both beams in the subchassis frame, as
`ChBalancer::InitializeInertiaProperties` and `UpdateInertiaProperties`
report them after the vehicle updates its chassis; `balancerInertia` takes
the options of `placeBalancer`. `vehicle-balancer-inertia.sh` compares the
twelve placements to 1.9e-12 kg m^2 in both modes.
`AntirollBar::inertia_properties` does the same for the two arms of a
`ChAntirollBarRSD`; both use `wheeled::part_inertia`, which expresses the
composite of a list of bodies in a subsystem frame. The world method
`antirollInertia(bar, chassis, location)` exposes it, and
`antiroll-inertia.sh` compares the arms and the composite of the bar of
`Vehicle_DoubleWishbones_ARB.json` on three chassis poses to 6.7e-15.

### Rack-and-pinion steering

Mount a Chrono `RackPinion` steering link before attaching a reduced front suspension. The example uses the front suspension origin as the chassis origin. Both the rack position and its optional scalar-first quaternion are chassis-local.

```js
const system = await createShaftCoupledSystem(source);
const { world } = system;
world.setJointSolver("bb");
const chassis = world.addBody({ fixed: true });
const part = async name => (await fetch(`./HMMWV_${name}.json`)).text();
const rack = world.addSteering(chassis, await part("RackPinion"), [-0.25, 0, 0.054]);
const front = await part("DoubleWishboneReducedFront");
const axle = system.addReducedAxle(chassis, front, [0, 0, 0], [0, 0], rack.link);
for (let i = 1; i <= 100; ++i) {
    world.setSteering(rack.actuator, 0.05 * (1 - Math.cos(Math.PI * i / 100)));
    system.step(0.00025);
}
const { input, target, displacement, velocity } = world.steeringState(rack.actuator);
```

- The rack returns a `link` body, a prismatic `guide` and an `actuator` joint. Command a value from −1 to 1. The ideal actuator tries to reach its target in one step. Ramp commands smoothly to avoid large forces.
- Travel along the mount’s local Y axis equals the negative of input times the signed pinion radius times the maximum angle in radians. The parser converts degrees. The CityBus model uses a negative radius. Read target and actual displacement in metres, speed in m/s and `world.driveReaction(rack.actuator)` in newtons.
- In Rust call `steering::RackSpec::from_json`, then `spec.install(&mut world, chassis, frame)`. Pass `Some(rack.link)` when installing the front axle. Use `steering::set_steering` and `steering::steering_state` with the actuator ID. Checkpoints preserve the neutral position and any pending command.

Run `node steering.mjs chrono_rs.wasm steering.bin > steering.csv` with a new checkpoint filename. The test sweeps the rack in both directions and records the two spindle headings. Run `cargo run --locked --example steering -- path/to/steering.bin path/to/steering.csv` from the repository root to check the last 61 samples against native Rust.

### Moving chassis measurements

Use `System::wheel_alignment(wheel, mount_body)` or
`world.wheelAlignment(wheel, mountBody)` to read the wheel center and
velocity relative to the rotating mount reference frame. The angles are
in radians. Yaw uses the mount frame and camber uses the world frame.

Use `world.setRackSpeedLimit(actuator, 0.6)` to limit rack position
correction to 0.6 m/s, or pass `null` to remove the limit. The Rust
equivalent is `steering::set_rack_speed_limit(&mut world, actuator, Some(0.6))`.
The limit survives checkpoints. Without a limit the old format is retained.

### Pitman arm steering

Use `world.addPitmanArm(chassis, json, location, rotation)` with a Chrono `PitmanArm` file. The mount is chassis-local and defaults to the identity frame. The arm pivots on the chassis, a universal joint connects the arm to the steering link and a revolute-spherical joint constrains the opposite end to the circle traced by the massless idler. Both rigid parts require diagonal inertias in their own frames.

This example puts the front suspension origin at the chassis origin. The steering mount uses the difference between the two locations in `HMMWV_Vehicle_4WD.json`.

```js
const system = await createShaftCoupledSystem(source, [0, 0, -9.81]);
const { world } = system;
world.setJointSolver("bb");
const chassis = world.addBody({ fixed: true });
const part = async name => (await fetch(`./HMMWV_${name}.json`)).text();
const pitman = world.addPitmanArm(chassis, await part("PitmanArm"),
    [1.24498 - 1.688965, 0, 0.101322], [0.98699637, 0, 0.16074256, 0]);
const front = system.addDoubleWishbone(chassis, await part("DoubleWishboneFront"),
    [0, 0, 0], [0, 0], pitman.link);
for (let i = 1; i <= 100; ++i) {
    world.setSteering(pitman.actuator, 0.1 * (1 - Math.cos(Math.PI * i / 100)));
    system.step(0.0002);
}
const { target, displacement, velocity } = world.steeringState(pitman.actuator);
```

- The result contains two body IDs, `link` and `arm`, and four joint IDs, `hinge`, `actuator`, `universal` and `idler`. Install the suspension when steering is neutral. Its tie rod hardpoints define the physical attachment locations.
- The actuator takes normalized input from −1 to 1. Positive input turns the HMMWV wheels left. Chrono prescribes the chassis angle relative to the arm. The reported arm angle relative to the chassis therefore equals the negative of the input times the maximum angle. Target and displacement are in radians, speed in rad/s and drive reaction in N·m. Ramp the input smoothly.
- In Rust use `steering::PitmanSpec::from_json` and `spec.install(&mut world, chassis, frame)`. The steering functions and checkpoint API are shared with the rack.

Run `node pitman.mjs chrono_rs.wasm pitman.bin > pitman.csv` to sweep through both steering directions. Run `cargo run --locked --example pitman -- path/to/pitman.bin path/to/pitman.csv` from the repository root to compare all 101 samples with Rust, including a restart during the sweep.

### Rotary-arm steering

`world.addRotaryArm(chassis, json, location, rotation)` reads a `RotaryArm` file and returns `link`, `hinge`, `actuator` and `draglink`. The position and scalar-first orientation are chassis-local. The arm center lies midway between the pivot and the drag link connection. Use `world.pointToWorld(arm.link, arm.draglink)` to locate that connection in world coordinates. The drag link itself belongs to the suspension.

Use the same normalized steering commands and angular readout as for Pitman steering. The model supports signed off-diagonal inertia in the steering frame. Native callers use `steering::RotarySpec::from_json` and `spec.install(&mut world, chassis, frame)`.

### Assemble a vehicle from JSON files

`system.addWheeledVehicle(manifest, parts, options)` loads a two-axle Chrono `WheeledVehicle` in a shaft-coupled system. Supply the manifest as JSON text and a JavaScript object mapping each exact input filename to its JSON text. The loader never opens files or fetches URLs from the manifest. A missing part or rejected assembly leaves the world, train and couplings unchanged.

This example loads the packaged 4WD vehicle. The package stores all files in a single directory. Keys in the catalog preserve the original paths from the manifest.

```js
const system = await createShaftCoupledSystem(source, [0, 0, -9.81]);
system.world.setJointSolver("bb");
async function read(name) {
    const response = await fetch("./" + name + ".json");
    if (!response.ok) throw new Error(name);
    return response.text();
}
const names = [
    "chassis/HMMWV_Chassis", "steering/HMMWV_PitmanArm",
    "suspension/HMMWV_DoubleWishboneFront", "suspension/HMMWV_DoubleWishboneRear",
    "brake/HMMWV_BrakeSimple_Front", "brake/HMMWV_BrakeSimple_Rear",
    "wheel/HMMWV_Wheel", "driveline/HMMWV_Driveline4WD",
];
const parts = Object.fromEntries(await Promise.all(names.map(async name =>
    [`hmmwv/${name}.json`, await read(name.split("/")[1])])));
const car = system.addWheeledVehicle(await read("HMMWV_Vehicle_4WD"), parts, {
    position: [0, 0, 0.466], speed: 4.5, spin: Array(4).fill(4.5 / 0.44),
    tire: await read("HMMWV_FialaTire"),
});
const power = system.addShaftPowertrain(car.chassis.body, car.line.drive,
    await read("HMMWV_EngineShafts"), await read("HMMWV_AutomaticTransmissionShafts"));
system.controlShaftPowertrain(power, 1, "auto");
system.step(0.00025);
```

- Set the reference frame with `position` and scalar-first `rotation`. The default is the identity pose. Forward speed in m/s and initial wheel spin in rad/s default to zero independently. Specify a realistic height and spin for the chosen tires. Omitting `tire` installs bare wheels. A supplied Fiala tire applies to every wheel, including both rims on a shared spindle.
- The result includes the chassis mounts in `chassis`, steering handles in `steering`, axle handles in `front` and `rear`, and driveline handles in `line`. The `driven` indices select front (0), rear (1) or both axles. When the manifest omits `Wheelbase`, `wheelbase` defaults to the difference in the local suspension X coordinates in metres. Arrays `wheels`, `brakes` and input `spin` use front left, front right, rear left, rear right order. Store component handles alongside a checkpoint.
- Single-chassis shaft models use a rigid chassis with diagonal aggregate inertia and no contact geometry, one rack, rotary or Pitman steering subsystem, one or two rims and a hub or shaft brake per corner, and a 2WD or 4WD shaft driveline. Both axles accept single wishbones, reduced or full double wishbones, MacPherson struts, multi-link suspensions, bell-crank solid axles and solid axles with a toe bar. The rear can also use an unsteered leaf-spring, push-pipe, Panhard or De Dion axle, a rigid or pinned axle, a three-link suspension or semi-trailing arms. An independent axle can specify a separate anti-roll bar mount. Read the front and rear handles in `bars`, with `null` for an absent bar.
- Put the chassis collision OBJ text in the same parts catalog as the JSON. For the VW bus use `parts["vehicle/VW_microbus/van_chassis_col.obj"] = objText`. To exclude the chassis shape, pass `omitContact: true`. Rust provides `VehicleSpec::from_json_without_contact` for this option. It leaves wheel contact enabled.
- Rust callers pass a `BTreeMap<&str, &str>` to `wheeled::ShaftVehicleSpec::from_json(manifest, &parts)` for either brake type. The original `wheeled::VehicleSpec` returns integer brake handles and accepts only hub brakes. Set `spec.tire` if needed and call `spec.install(&mut world, &mut train, &mut couplings, frame, speed, spin)`. Attach a powertrain to `car.chassis.body` and `car.line.drive`.

Run `node hmmwv-json.mjs chrono_rs.wasm hmmwv-json.bin > hmmwv-json.csv` in the package. The regression suite compares the checkpoint and all 201 telemetry samples byte for byte with the built-in full vehicle.

### Stepping a JSON vehicle as ChWheeledVehicle

`wheeled::WheeledVehicle` steps a vehicle that `VehicleSpec::install` builds the way `ChWheeledVehicle::Synchronize` and `Advance` do. `WheeledVehicle::install(&spec, Some(&power), (&mut world, &mut train, &mut couplings), frame, speed)` installs the vehicle with its spindles at rest, then a `ChPowertrainAssembly` of shaft engine and transmission files (`ShaftPowertrainSpec::install_assembly`). The engine and the transmission keep their own motorshafts and blocks, and the transmission its own driveshaft, as in C++. Each `synchronize(&mut world, &mut train, &driver)` exchanges the previous step's values: the engine torque goes to the transmission motorshaft, the transmission motorshaft speed to the engine, the driveline speed to the transmission driveshaft and the gearbox torque to the driveline input. It then passes the steering input to the actuator and the braking input to the four hub brakes. `advance` takes one coupled step, in which the automatic gearbox shifts with its latency clock. `disconnect_driveline` disables the axle differentials and their clutches. `ref_frame`, `speed`, `mass`, `inertia` (an `InertiaSum` over the vehicle bodies), `spindle_omegas` (axle shaft speeds, negative forward) and `gear` are the queries. `DriverCommands` supplies the clamped inputs.

`System::set_tire_force_lag(wheel, true)` applies the loads of a TMeasy or handling tire one step late. `ChWheel::Synchronize` does this: it applies the force of the previous `ChForceElementTire::Advance`, expressed in the present contact frame. Set it on every wheel to compare with a compiled vehicle. Without it, the chassis height of the replay below is off by 5e-4 m after 80 ms; with it, by 1e-7 m.

[wheeled-sync](tests/wheeled-sync.csv) compares the HMMWV of `HMMWV_Vehicle_4WD.json` with the compiled `WheeledVehicle`. The run uses the shaft engine and automatic transmission, TMeasy tires and a flat rigid patch. It lasts 2.6 s in 1 ms steps, from rest, with throttle, a steering sine, an upshift to second gear and braking. Rust uses `Solver::ChronoBb` with 150 iterations and a recovery clamp of 0.6 m/s. The driver reads the time as a sum of steps, as `ChSystem::GetChTime` does. Until steering starts at 0.4 s, the largest differences are 2.4e-5 m in position and 2.9e-4 m/s in speed; the compiled vehicle with 150 and with 2000 iterations differs by only 4e-7 m there, so the departure starts in the settling, not with steering. Over the whole run, the position is within 0.022 m of 7.8 m, the speed within 0.027 m/s, the wheel speeds within 1.1 rad/s, the shaft speeds within 0.37 rad/s and the output torque within 336 N·m. The gear matches on every row. The upshift comes 3 steps after the compiled one: the ingear shaft gains only 0.033 rad/s per step at the threshold, and the speed error of the drift is larger. Shifted on the compiled step, the 200 steps after the upshift match to 0.92 rad/s at the wheels and 47 N·m in torque. With 2000 iterations on both sides the difference stays the same. That compiled run itself shifts 144 steps earlier than the 150-iteration run, because the ingear speed stays near the shift threshold.

```js
const system = await createShaftCoupledSystem(source);
system.world.setJointSolver("chrono-bb");
system.world.setBbContactSettings({ maxIterations: 150 });
system.world.setMaxPenetrationRecoverySpeed(0.6);
const car = system.addSyncedWheeledVehicle(manifest, parts, { engine, transmission, position: [0, 0, 0.5] });
for (const wheel of car.wheels) {
    system.world.fitTMeasy(wheel, tmeasyJson);
    system.world.setTireForceLag(wheel, true);
}
car.synchronize({ throttle: 1, steering: 0.2 });
car.advance(1e-3);
const { position, speed, gear } = car.state();
```

`min_turning_radius` and `max_steering_angle` (JavaScript `car.limits()`) are `GetMinTurningRadius` and `GetMaxSteeringAngle`. The two-axle spec keeps `Minimum Turning Radius` as `turning_radius`, 20 m when the file has none, and `Maximum Steering Angle (deg)` in radians as `steering_angle`. Without a declared angle, the install estimates it as `asin(wheelbase / (radius - track / 2))`, where the track is the lateral distance between the installed front spindles in the chassis reference frame. That is `GetWheeltrack(0)`, which `WheeledVehicle::Create` reads. When the ratio exceeds 1, the compiled class returns NaN; the query returns None and `limits()` returns a null angle. [vehicle-steering-limits](tests/vehicle-steering-limits.csv) compares the shipped HMMWV file and four edits of it with the compiled values: the radius and declared angle exactly, the estimate within 1e-14 rad. The edits drop the radius, the angle or both, or set a 2 m radius without an angle. The multi-axle and walking-beam specs still check these keys without keeping them.

### Multi-axle vehicles and shared steering

Use `system.addMultiAxleVehicle(manifest, parts, options)` to install two to four axles on one rigid chassis. One rack can steer several axles. A separate entry in `Steering Subsystems` creates a separate actuator, even if two entries use the same part file. This example loads the independent dual-front model from the package and moves its two racks in opposite directions.

```js
const system = await createShaftCoupledSystem(source);
system.world.setJointSolver("bb");
const read = async name => {
    const response = await fetch("./" + name + ".json");
    if (!response.ok) throw new Error(name);
    return response.text();
};
const names = ["chassis/Chassis", "suspension/SolidAxle", "steering/RackPinion",
    "wheel/WheelSimple", "brake/BrakeSimple", "driveline/Driveline2WD"];
const parts = Object.fromEntries(await Promise.all(names.map(async name =>
    [`generic/${name}.json`, await read(name.split("/")[1])])));
const car = system.addMultiAxleVehicle(await read("Vehicle_DualFront_Independent"), parts);
for (const [i, rack] of car.steering.entries()) {
    system.world.setSteering(rack.actuator, i === 0 ? 0.0001 : -0.0001);
}
system.step(0.0001);
const travel = car.steering.map(rack => system.world.steeringState(rack.actuator).displacement);
console.log(car.steeringIndices, car.driven, travel);
```

- `Vehicle_DualFront_Independent` reports `[0, 1, null]` in `steeringIndices`. Switch to `Vehicle_DualFront_Shared` for one rack and `[0, 0, null]`. Both drive only the third axle. Their declared wheelbase is 3.25 m, with 4.25 m between the first and last axles. When omitted, the wheelbase defaults to the first suspension X coordinate minus the last.
- List axles from front to back in descending X order. The shaft driveline drives one or two axles in ascending index order. Every steering entry must serve at least one axle. This loader excludes rear chassis, subchassis and analytical drivelines.
- `axles`, `bars` and `outerWheels` follow manifest order. Supply two `spin` values per axle, left then right, or omit the array for zero spin. The `wheels` and `brakes` arrays follow the same order. The Rust equivalents are `wheeled::MultiAxleSpec::from_json` and `install`, with a slice of spindle speeds.
- For a standalone `SolidAxle`, use `system.addSolidAxle(chassis, json, location, spin, steeringLink)` or `axle::SolidSpec` in Rust. Four longitudinal links and a transverse trackbar guide the tube. A bell crank couples the drag link to the tie rod. Omit the steering link to attach the drag link to the chassis. The two legacy CityBus solid-axle files lack a required trackbar. The CityBus vehicle uses leaf springs.

Run `node tandem.mjs chrono_rs.wasm tandem.bin > tandem.csv` for three MacPherson axles under drive torque. The first two receive power and the third rolls freely. From the Rust source directory, run `cargo run --locked --example tandem -- path/to/tandem.bin path/to/tandem.csv` to compare the native and Wasm traces across a checkpoint.

### Three-link truck axles and XWD drivelines

The MAN 5t vehicle uses a weighted four-wheel split through `addSimpleVehicle`. For the MAN 7t, MAN 10t and generic 6×4 truck use `addXwdVehicle`. Their `SimpleDrivelineXWD` sends the same fraction of the torque command to each selected axle. Each axle's differential then favors its slower wheel. The two systems use different rules for small commands. Every XWD command, including zero, replaces the previous loads.

This example loads the MAN 10t from the package. Different wheel speeds on the first two axles show how the differential bias works.

```js
const system = await createShaftCoupledSystem(source);
system.world.setJointSolver("bb");
const read = async name => {
    const response = await fetch("./" + name.split("/").pop());
    if (!response.ok) throw new Error(name);
    return response.text();
};
const json = await read("MAN_10t_Vehicle_8WD.json");
const manifest = JSON.parse(json);
const parts = Object.create(null);
for (const part of [manifest.Chassis, ...manifest.Axles,
                    ...manifest["Steering Subsystems"], manifest.Driveline]) {
    for (const [key, name] of Object.entries(part)) {
        if (key.endsWith("Input File")) parts[name] ??= await read(name);
    }
}
const car = system.addXwdVehicle(json, parts, { spin: [2, 4, 4, 2, 3, 3, 3, 3] });
const { speed, torques } = system.applyXwdDrive(car.line, 2400);
system.step(0.0002);
system.releaseXwdDrive(car.line);
console.log(speed, torques);
```

- The initial drive speed is −3 rad/s because the shaft and wheel axes point in opposite directions. Each axle receives 600 N·m. The initial spindle torques from front to back are `[400, 200, 200, 400, 300, 300, 300, 300]` N·m. Reapply the command before each step to account for changing shaft speeds. `releaseXwdDrive` clears the loads only on driven shafts.
- The MAN 7t file is labeled 6×4, but its `Suspension Indexes` select all three axles. The generic `truck_Vehicle.json` selects only axles 1 and 2. Supply `parts["vehicle/truck/truck_chassis_col.obj"]` for that truck to load its collision surface. The three MAN files load with default options.
- Use `addTruckAxle(chassis, json, location, spin, steeringLink)` for a standalone `SolidThreeLinkAxle` or `SolidBellcrankThreeLinkAxle`. A triangular guide and two longitudinal links locate the axle tube. Omit the steering link on the plain axle. The bell-crank model returns its steering joints and bodies in `steering`. The standalone loader rejects the invalid spindle inertias in the two MTV rear axle files.
- Rust callers can use `axle::TruckSpec`, `wheeled::XwdVehicleSpec` and `wheeled::XwdDrive`. The multi-axle interfaces share their assembly code. The `line` field of the XWD specification holds the maximum differential bias. Keep the installed drive handle with the checkpoint to continue applying commands after a restore.

Run `node truck.mjs chrono_rs.wasm truck.bin > truck.csv` from the package to steer both front axles under load and then coast. Use `cargo run --locked --example truck -- path/to/truck.bin path/to/truck.csv` from the Rust source tree to compare the native run and resume at 9.6 ms.

### Walking-beam suspension on the MTV

The MTV has a steered leaf-spring axle on the main chassis. A torsion connector lets the rear chassis roll. The two driven axles share a pair of walking beams. Each beam pivots independently up to ±0.14 rad. The springs move with the beam on their own side, while the dampers attach to the rear chassis.

The two rear suspension files list spindle moments of [0, 1.035, 0] kg·m², which would give singular inertia tensors. The default loader rejects them. This example explicitly supplies the moments used in Chrono's `MTV_Solid3LinkAxle1.cpp` and `MTV_Solid3LinkAxle2.cpp`. The option applies only when both plain three-link axles have zero X and Z moments and a positive Y moment. Omit it for a catalog with valid inertia.

```js
const system = await createShaftCoupledSystem(source);
system.world.setJointSolver("bb");
const read = async name => {
    const response = await fetch("./" + name.split("/").pop());
    if (!response.ok) throw new Error(name);
    return response.text();
};
const json = await read("MTV_Vehicle_WalkingBeam.json");
const manifest = JSON.parse(json.replace(/\/\/.*$/gm, ""));
const parts = Object.create(null);
for (const part of [manifest.Chassis, ...manifest["Rear Chassis"],
                    ...manifest.Subchassis, ...manifest.Axles,
                    ...manifest["Steering Subsystems"], manifest.Driveline]) {
    for (const [key, name] of Object.entries(part)) {
        if (key.endsWith("Input File")) parts[name] ??= await read(name);
    }
}
const car = system.addWalkingBeamVehicle(json, parts, {
    rearSpindleInertia: [0.2700752, 0.4822912, 0.2700752],
});
system.train.setTorque(car.line.drive, 600);
system.world.applyForce(car.axles[1].spindles[0], [0, 0, 50000]);
system.step(0.0002);
const roll = system.world.torsionState(car.connector.torsion).angle;
console.log(roll, car.balancer.beams);
```

- Keep the `rearChassis`, `connector` and `balancer` handles with the other vehicle IDs. Beam, hinge and pitch limit IDs are ordered left then right. The 4.1 m wheelbase runs to the tandem midpoint. The first and last axle centers are 4.8 m apart.
- Rust exposes `wheeled::WalkingBeamSpec::from_json`, `from_json_with_spindle_inertia` and the standalone `wheeled::BalancerSpec`. The vehicle loader requires a torsion connector, two rigidly pinned beams and a shaft driveline driving axles 1 and 2. Chassis collision geometry and compliant balancer pins are unsupported.
- Three mounting choices differ from the C++ implementation in this tree. `ChSolidThreeLinkAxle.cpp` passes the left beam for both sides. Rust attaches the right spring to the right beam. `ChBalancer.cpp` rotates an already transformed pin direction during hinge placement. Rust applies the chassis reference rotation once. The walking-beam axles also use the rear chassis transverse axis to orient the longitudinal link joints. The C++ world Y reference becomes parallel to these links at a 90° heading.

Run `node walking-beam.mjs chrono_rs.wasm walking-beam.bin > walking-beam.csv` from the package to steer under drive torque and pulse the left spindle of the middle axle. Use `cargo run --locked --example walking_beam -- path/to/walking-beam.bin path/to/walking-beam.csv` from the Rust source tree to compare the native results and resume at 9.6 ms.

### SAE leaf springs and generic suspensions

The UAZ bus has two SAE vehicle files. `UAZBUS_SAEVehicle.json` builds each axle from hardpoints and spring rates. `UAZBUS_SAEVehicle_replica.json` defines the front axle as a graph of named components. Both use the same SAE rear suspension. This example reads the bending moment on the front half of the left rear leaf.

```js
const system = await createShaftCoupledSystem(source);
system.world.setJointSolver("bb");
const read = async name => {
    const response = await fetch("./" + name.split("/").pop());
    if (!response.ok) throw new Error(name);
    return response.text();
};
const json = await read("UAZBUS_SAEVehicle_replica.json");
const manifest = JSON.parse(json);
const parts = Object.create(null);
for (const part of [manifest.Chassis, ...manifest.Axles,
                    ...manifest["Steering Subsystems"], manifest.Driveline]) {
    for (const [key, name] of Object.entries(part)) {
        if (key.endsWith("Input File")) parts[name] ??= await read(name);
    }
}
const bus = system.addWheeledVehicle(json, parts);
const link = bus.rear.sides[0].vertical[0];
const { bodies, torques } = system.world.torsionState(link);
console.log(bodies, torques[1]); // clamp and leaf IDs, torque on the leaf in N·m
system.step(0.0001);
```

- Use `system.addSaeAxle(chassis, json, location, spin, steeringLink)` or Rust's `axle::SaeSpec` for `SAELeafspringAxle` and `SAEToeBarLeafspringAxle`. Omit the steering link on the plain axle. Each side has a shackle and two leaf halves, ordered front then rear. Each clamp has one vertical and one lateral rotational spring. Auxiliary springs can have overlapping bump and rebound stops, as in the UAZ files.
- Use `system.addGenericAxle(chassis, json, location, spin, steeringLink)` or `axle::GenericSpec` for `GenericWheeledSuspension`. Supply a steering link when an element references `Steering`. An unused steering link or two identical antiroll supports are rejected. The arrays `bodies`, `joints`, `distances`, `springs` and `torsions` follow file order with mirrored entries expanded left then right. The two spindles and their hinges have separate IDs in `spindles` and `hubs`.
- `world.addTorsion` returns a rotational spring ID. `world.torsionState(id)` reports its unwrapped angle in radians, both body IDs and the two world-space torque vectors in N·m. In Rust, use `System::torsion` with `Link::angle` and `Link::loads`.
- Generic suspension rotational springs use the reference frame and signed angle of `ChLinkRSDA`, including when a spherical joint lets the bodies tilt. Their checkpoints store this angle convention. Earlier readers reject these new records. The current reader preserves the original convention when restoring older coaxial links.
- The generic model supports rigid joints, distance constraints, translational spring and damper laws and linear rotational elements. Bushings, subchassis attachments and nonlinear rotational laws are unsupported. Visualization primitives do not create collision shapes.
- The UAZ replica follows the C++ generic suspension's axis reflection. Mirroring a purely lateral rotational spring produces a zero axis, which Chrono resolves to world X at assembly. This differs from the bending axis of the hardpoint model. Use the hardpoint file for symmetric leaf bending.

Run `node replica.mjs chrono_rs.wasm replica.bin > replica.csv` from the package to compare the standard and generic HMMWV front suspensions under steering and a 9 kN spindle load. From the source tree, run `cargo run --locked --example replica -- path/to/replica.bin path/to/replica.csv` to check both traces against native Rust and restart the generic model at 9.6 ms.

### Hendrickson PRIMAXX

Load `Vehicle_HendricksonPRIMAXX.json` with `system.addWheeledVehicle` or use `system.addGenericAxle` for one axle. Rust callers can pass the suspension file to `axle::GenericSpec::from_json`. The tie rods connect to the steering link when supplied and otherwise to the chassis.

The C++ template in this repository is incomplete. Its transverse beam is a free body. Both translational elements connect the chassis to the axle housing, including the one named `Shock Lower Beam`. Their installed lengths set the neutral lengths, 0.25 m and 0.347 m for the supplied part. The Rust model preserves those choices. Treat it as a test of the supplied mechanism.

The first two `bodies` are the housing and transverse beam. The remaining six are the knuckle, torque rod and lower beam on the left and then the right. `springs` lists the housing and lower-beam elements on the left followed by the same pair on the right.

### Leaf springs and dual wheels

The UAZ bus, UAZ 469 and CityBus use a rotary steering arm, a `ToeBarLeafspringAxle` in front and a `LeafspringAxle` at the rear. The axle tube rolls about the chassis X axis. Its slide follows the tube's local Z axis, so the tube can also shift sideways as it rolls and moves up or down. A drag link steers one knuckle and a tie rod connects it to the other. The UAZ 469 steers from the right. The buses steer from the left.

Load the packaged CityBus files and measure the gap between the left rear wheel centers.

```js
const system = await createShaftCoupledSystem(source);
system.world.setJointSolver("bb");
const read = async name => {
    const response = await fetch("./CityBus_" + name + ".json");
    if (!response.ok) throw new Error(name);
    return response.text();
};
const entries = [
    ["chassis", "Chassis"], ["steering", "RotaryArm"], ["wheel", "Wheel"],
    ["suspension", "ToeLeafspringAxle"], ["suspension", "LeafspringAxle"],
    ["brake", "BrakeSimple"], ["driveline", "Driveline2WD"],
];
const parts = Object.fromEntries(await Promise.all(entries.map(async ([folder, name]) =>
    [`citybus/${folder}/CityBus_${name}.json`, await read(name)])));
const bus = system.addWheeledVehicle(await read("Vehicle"), parts);
const y = id => system.world.wheelState(id).position[1];
const separation = y(bus.outerWheels[1][0]) - y(bus.wheels[2]);
system.world.setSteering(bus.steering.actuator, 0.0001);
system.step(0.0001);
const spring = system.world.springState(bus.front.springs[0]);
```

- CityBus has six rims on four spindles. Each pair sits 0.33528 m apart, with offsets of ±0.16764 m along spindle-local Y. The two rims share spin and a brake. Each contributes its own mass, inertia and optional tire load.
- `wheels` holds the single or inside rims. `outerWheels` contains front and rear entries, each either `null` or a left and right pair. Rust uses `AxleSpec::dual` for the optional `DualWheels` definition and `VehicleAssembly::outer_wheels` for the IDs.
- Build a standalone axle with `system.addLeafspringAxle(chassis, json, location, spin, steeringLink)` or Rust's `axle::LeafSpec::from_json` and `install`. Omit the link for a plain axle. A toe bar without a link anchors its drag link on the chassis. Read the tube, guide, spring and shock IDs on the axle. The optional `steering` record includes the knuckles and the actuated side (0 left, 1 right).
- Some leaf spring files specify a minimum length above the maximum. Chrono applies bump and rebound forces independently where the ranges overlap. At the UAZ bus's initial length of 0.20 m, these forces cancel. The standalone force-law JSON parser still requires increasing limits.

Run `node uaz.mjs chrono_rs.wasm uaz.bin > uaz.csv` in the package to apply a 9 kN upward pulse to the left front spindle while steering. From a Rust checkout, `cargo run --locked --example uaz -- path/to/uaz.bin path/to/uaz.csv` compares steering, spring travel and forces across 41 samples and resumes the checkpoint at step 64.

### Panhard rods and Watt linkages

The package includes three more two-axle vehicles. Each uses a rotary steering arm and a toe bar at the front. Their rear axles use the same guidance mechanisms without steering.

| Manifest | Lateral guidance | Other connections |
| --- | --- | --- |
| `UAZBUS_VehicleT.json` | Panhard rod with a ball at each end | A push pipe pivots on the chassis. |
| `G500_Vehicle.json` | Panhard rod with a ball at each end | A planar guide allows roll and motion in the transverse plane. Two anti-roll arms connect through a torsional spring and damper. |
| `duro_vehicle.json` | Watt linkage with two side links and a central rocker | A De Dion tube pivots on the chassis. Both ends of the front drag link use spherical joints. |

To test a single axle, fix the chassis and apply an upward force to the left spindle. In this example `height` is the difference in height between the G500 rear spindles, in metres.

```js
const system = await createShaftCoupledSystem(source);
const { world } = system;
world.setJointSolver("bb");
const chassis = world.addBody({ fixed: true });
const response = await fetch("./G500_RearAxle.json");
if (!response.ok) throw new Error("G500 rear axle unavailable");
const axle = system.addGuidedAxle(chassis, await response.text());
const [left, right] = axle.spindles;
for (let i = 1; i <= 128; ++i) {
    if (i > 32) world.applyForce(left, [0, 0, 9000]);
    system.step(0.0001);
}
const height = world.state(left).position[2] - world.state(right).position[2];
const armIds = axle.guidance.bar.arms;
```

- `system.addGuidedAxle(chassis, json, location, spin, steeringLink)` uses the same mount, spin and optional link conventions as `addLeafspringAxle`. For a Panhard rod, `guidance` holds `rod`, `balls` and an optional `bar`. The G500's built-in bar belongs to the axle. Separate anti-roll bars stay in the vehicle's `bars` array.
- A De Dion axle exposes `center`, `sides`, `pivot`, `centerBalls` and `chassisBalls` in `guidance`. Its steering record uses `draglinkKnuckleBall` in place of `draglinkUniversal`. Like the C++ templates, the model uses a world-X rocker hinge and an off-center pivot for the rear axle. The optional stabilizer point does not attach another linkage.
- Rust callers use `axle::GuidedSpec::from_json` and `install`. The result groups common handles in `base` and linkage IDs in `guidance`. The Rust toe-bar joint ID is now `draglink_knuckle` (formerly `draglink_universal`) to cover both joint types.

Run `node guided.mjs chrono_rs.wasm guided.bin > guided.csv` in the package. This compares the three rear suspensions under the same 9 kN pulse. In a Rust checkout, `cargo run --locked --example guided -- path/to/guided.bin path/to/guided.csv` checks all 41 samples and resumes the checkpoint after step 64.

### Single wishbones and shaft brakes

The Gator combines rack steering, single front wishbones, a rigid rear suspension and rear-wheel drive. Each wishbone pivots about a longitudinal hinge. A second hinge lets the upright steer. The spring and damper share a single force element between the chassis and the arm.

```js
const system = await createShaftCoupledSystem(source);
system.world.setJointSolver("bb");
async function read(name) {
    const response = await fetch("./Gator_" + name + ".json");
    if (!response.ok) throw new Error(name);
    return response.text();
}
const names = ["Chassis", "SingleWishboneFront", "RigidSuspensionRear",
               "Wheel", "BrakeShafts", "RackPinion", "Driveline2WD"];
const parts = Object.fromEntries(await Promise.all(names.map(async name =>
    [`gator/json/Gator_${name}.json`, await read(name)])));
const car = system.addWheeledVehicle(await read("Vehicle"), parts);
system.train.setTorque(car.line.drive, 160);
for (let i = 0; i < 120; i++) system.step(0.00025);
system.train.setTorque(car.line.drive, 0);
for (const brake of car.brakes) system.train.setModulation(brake.clutch, 0.06);
system.step(0.00025);
const rearTorque = system.brakeTorque(car.brakes[2]);
```

This zero-gravity example spins the bare rear wheels. The Gator's 800 N·m shaft brakes give 48 N·m each at 6% modulation while slipping. The manifest declares a 2.776 m wheelbase and places the axles 1.94 m apart.

- A shaft brake returns `{shaft, clutch, coupling}`. The brake shaft reacts against the chassis supporting that axle. A hub brake returns a number for `system.world.setBraking`. The two types can coexist. In Rust match `WheelBrake::Shaft` and `WheelBrake::Hub`.
- For a standalone axle use `system.addSingleWishbone(chassis, json, location, spin, steeringLink)` or `axle::SingleSpec::from_json` and `install`. Read `arms`, inner `hinges`, outer `kingpins`, `tierods` and `shocks` in left-right order. This model supports rigid pivots and massless tie rods. The physical spring force and damping force are combined in `world.springState(id).force`.

Run `node gator.mjs chrono_rs.wasm gator.bin > gator.csv` in the package to drive, coast and brake while steering. From a Rust checkout, use `cargo run --locked --example gator -- path/to/gator.bin path/to/gator.csv` to check the recorded response and resume the checkpoint.

### Articulated vehicles with two rigid axles

The same `addWheeledVehicle` loader can attach a single rear chassis to the main chassis. In the ACV manifest the front axle belongs to chassis index -1 and the rear axle to index 0. Each suspension origin is relative to its own section. An omitted axle chassis, steering or subchassis index defaults to -1, meaning main chassis, no steering linkage or no subchassis respectively. The declared `wheelbase` is 1 m. The two chassis origins are 2 m apart, so the spindle centers on the same side are 3 m apart at zero yaw.

```js
const system = await createShaftCoupledSystem(source);
async function read(name) {
    const response = await fetch("./ACV_" + name + ".json");
    if (!response.ok) throw new Error(name);
    return response.text();
}
const names = ["FrontChassis", "RearChassis", "Connector", "RigidSuspension",
               "Wheel", "BrakeSimple", "Driveline2WD"];
const parts = Object.fromEntries(await Promise.all(names.map(async name =>
    [`articulated_chassis/ACV_${name}.json`, await read(name)])));
const car = system.addWheeledVehicle(await read("Vehicle"), parts);
system.train.setTorque(car.line.drive, 60);
for (let i = 1; i <= 120; i++) {
    system.world.setSteering(car.steering.actuator, 0.25 * Math.sin(Math.PI * i / 240) ** 3);
    system.step(0.001);
}
const yaw = system.world.steeringState(car.steering.actuator).displacement;
```

The connector sets the steering limit to 30°. At quarter input the rear chassis rotates clockwise by 7.5° relative to the front. Use `car.rearChassis` for its body and local mounts, `car.steering.joint` for the hinge and `car.steering.actuator` for the prescribed angle. Native Rust returns `car.rear_chassis` and `wheeled::Steering::Articulated` from `VehicleSpec::install`.

Run `node acv.mjs chrono_rs.wasm acv.bin > acv.csv` in the package to sweep the joint while driving the front wheels in zero gravity. Check the hitch gap, wheel speeds and differential torques in native Rust with `cargo run --locked --example acv -- path/to/acv.bin path/to/acv.csv`.

### Simple driveline vehicles

For a two-axle `SimpleDriveline` with both axles driven, use `system.addSimpleVehicle(manifest, parts, options)`. The same catalog and initial conditions apply. Supply drive torque directly at each step. The model splits it between four wheel shafts using the front fraction, gear ratios and differential bias from the input file.

This example spins up the packaged Polaris in zero gravity with bare wheels, releases the drive load and applies the four shaft brakes.

```js
const system = await createShaftCoupledSystem(source);
system.world.setJointSolver("bb");
async function read(name) {
    const response = await fetch("./" + name + ".json");
    if (!response.ok) throw new Error(name);
    return response.text();
}
const names = ["Chassis", "Front_DoubleWishbone", "Rear_TrailingArm", "Antirollbar",
               "PitmanArm", "Wheel", "BrakeShafts", "DrivelineSimple"];
const parts = Object.fromEntries(await Promise.all(names.map(async name =>
    [`Polaris/Polaris_${name}.json`, await read("Polaris_" + name)])));
const car = system.addSimpleVehicle(await read("Polaris"), parts);
for (let i = 0; i < 96; i++) {
    system.applySimpleTorque(car.line, 180);
    system.step(0.0001);
}
system.releaseSimpleTorque(car.line);
for (const brake of car.brakes) system.train.setModulation(brake.clutch, 0.04);
system.step(0.0001);
```

- `applySimpleTorque` returns the signed drive speed in rad/s and four spindle torques in N·m as `{speed, torques}`. Forward wheel spin gives negative shaft speeds. **Any command below 20 N·m in magnitude, including zero, keeps the previous shaft loads** and returns `torques: null`. Use `releaseSimpleTorque` to coast.
- Shaft brakes return handles with a `clutch` field. For the simple HMMWV's hub brakes, pass each integer handle to `system.world.setBraking(handle, fraction)`. Keep the returned handles and line parameters with your checkpoint.
- The Polaris manifest omits the wheelbase. Chrono's fallback uses the difference between the two suspension mount X coordinates, which is zero here. The actual spindle spacing is 2.71526 m.
- In Rust use `wheeled::SimpleVehicleSpec::from_json` and `install` as above, then `car.line.apply(&mut train, torque)` or `car.line.release(&mut train)`. Match each brake against `wheeled::WheelBrake::Shaft` or `Hub`.

Run `node polaris.mjs chrono_rs.wasm polaris.bin > polaris.csv` in the package. From a Rust checkout, run `cargo run --locked --example polaris -- path/to/polaris.bin path/to/polaris.csv` to check the recorded spin and brake response after the checkpoint.

### Full and reduced HMMWV in three dimensions

`addHmmwvReduced` installs a free chassis with two reduced double wishbone suspensions, rack steering, Fiala tires, simple hub brakes, a four-wheel shaft driveline, an engine and an automatic transmission. It reads `HMMWV_Chassis.json` and uses the attachment points from `HMMWV_VehicleReduced.cpp`.

`addHmmwvFull` uses 19 rigid bodies. It replaces the rack with a Pitman linkage and models the eight control arms as rigid bodies. The steering mount and suspension origins follow `HMMWV_Vehicle_4WD.json`. Both constructors embed the component definitions and use the same assembly code as the JSON loader. They include the shaft powertrain and Fiala tires.

```js
const system = await createShaftCoupledSystem(source, [0, 0, -9.81]);
const { world } = system;
world.setJointSolver("bb");
const car = system.addHmmwvFull({ speed: 4.5 });
system.controlShaftPowertrain(car.power, 1, "auto");
for (let i = 1; i <= 600; ++i) {
    world.setSteering(car.pitman.actuator, 0.06 * (1 - Math.cos(Math.PI * i / 600)));
    system.step(0.00025);
}
const loads = car.wheels.map(id => world.wheelState(id).force[2]);
```

- `position` defaults to `[0, 0, 0.466]` metres for the full vehicle or `[0, 0, 0.44]` metres for the reduced vehicle and `rotation` to an identity quaternion, scalar first. They locate the vehicle reference frame. The chassis body is centered at the local offset `[0.056, 0, 0.213]` metres. The tires start loaded on the default horizontal road. Allow time for the suspension to settle.
- `speed` defaults to zero along vehicle X in m/s. Override `spin` to set four wheel speeds in rad/s. Otherwise each uses the initial speed divided by an assumed rolling radius of 0.44 m. Wheel and brake IDs are ordered front left, front right, rear left, rear right.
- Keep the returned `chassis`, `pitman` (or `rack` for the reduced model), `front`, `rear`, `wheels`, `brakes`, `line` and `power` IDs with the checkpoint. Change the throttle and gear through `controlShaftPowertrain` and call `world.setBraking` for each brake. The tires interact with the shared wheel terrain. The chassis has no collision shape.
- Native callers use `hmmwv::HmmwvFull::install` or `hmmwv::HmmwvReduced::install(&mut world, &mut train, &mut couplings, frame, speed, spin)` with explicit wheel speeds. Set `world.joint_solver` to `joints::Solver::BarzilaiBorwein` and advance with `couplings.step`. Use small steps for the stiff dampers.

Run either model with a new checkpoint filename.

```sh
node hmmwv-full.mjs chrono_rs.wasm hmmwv-full.bin > hmmwv-full.csv
node hmmwv-reduced.mjs chrono_rs.wasm hmmwv.bin > hmmwv.csv
```

The driver accelerates into a turn, selects neutral at 0.6 s and applies all four brakes. The CSV reports chassis motion, Pitman angle or rack travel, front steering angle, tire loads and shock compression. From the repository root run `cargo run --locked --example hmmwv -- path/to/hmmwv.bin path/to/hmmwv.csv` to replay the final 100 ms in native Rust. Pass the corresponding pair of files for the full vehicle.

### M113 single-pin track geometry

Use `driveline::track::SinglePinSpec::m113(true)?.assemble()` for the
left chain and `false` for the right; the chain is read from the
`M113_Vehicle_SinglePin` description of `vehicle_models`. In JavaScript call
`world.singlePinTrack("left")` or `world.singlePinTrack("right")`.
Each shoe joins two consecutive `pins`. Check `missingDistance` and
`closureError` before connecting the last shoe of a custom assembly.

`world.m113SprocketProfile()` returns ten drawing sectors.
`world.m113SprocketContacts(gear, shoe, lateral = true)` and Rust
`m113_sprocket_contacts` take world poses and return ordered roller
and optional guide contacts. Each record includes the normal and both
world witnesses. Positive signed gaps within the roller envelopes can
appear. These queries leave the simulation unchanged.

### Double-pin sprocket profile and contacts

`driveline::track::DoublePinSprocket::m113()` reads, from the
`M113_SprocketDoublePin` description of `vehicle_models`, the seven numbers of a
ChSprocketDoublePin gear: teeth, addendum radius, arc radius, arc center
height, arc center offset, assembly radius and lateral backlash.
`profile()` returns seven pieces per tooth as `line_path::Piece` values.
`contacts(&shoe, gear, &bodies, lateral)` returns the candidates of
SprocketDoublePinContactCB for one `DoublePinShoe`: the front and rear cap
of each connector shape against the two concave arcs, the two flanks and
the seat, then the guide pin. A one-connector shoe tests its single body
twice, with the shapes offset by half the shoe width.

In JavaScript call `world.doublePinSprocketProfile("m113")` and
`world.doublePinSprocketContacts("m113", "m113", gear, { shoe,
connectorLeft, connectorRight }, lateral = true)`. Pass an object with the
same fields as the Rust types to describe another gear or shoe. Each hit
names its `feature`.

The compiled C++ never reports the right concave arc, because its call
passes the arc center as an end point. The Rust query reports that arc
and tags it `arcRight`. Remove those hits to obtain the compiled behavior.
A cap center that lies exactly on a flank or seat segment divides by zero in
Chrono, and the query returns nothing for it.

### Double-pin track geometry

Use `driveline::track::DoublePinSpec::m113(true).assemble()` for the left
M113 double-pin chain and `false` for the right. In JavaScript call
`world.doublePinTrack("left")` or `world.doublePinTrack("right")`, or pass
an object with `count`, `topology`, `teeth`, `sprocketRadius`, `idlerRadius`,
`wheelRadius`, `shoeLength`, `connectorLength`, `width`, `height`,
`sprocket`, `idler` and `roadWheels`. Each shoe has the poses of its shoe
body and connector bodies. A one-connector shoe places its single connector
midway between the two connector locations. Each shoe also reports the four
pin locations that Chrono's `Connect` joins. Check `missingDistance` and
`closureError` before connecting the last shoe of a custom assembly.
`world.doublePinJoints(topology, bushings, index)` returns the joint kinds.
Without bushing data, the first one-connector shoe uses a spherical joint
and a universal joint.

Chrono lays a clockwise chain, with the idler ahead of the sprocket, by the
same code. Its source says that case needs fixes, and the Rust layout
reproduces it as compiled. Chrono also writes past its shoe list when fewer
than one plus half the teeth of shoes exist, and the Rust call returns
nothing for that count.

### Track damper suspensions

`driveline::track::DamperSuspension::from_json` reads a Chrono
RotationalDamperSuspension or TranslationalDamperSuspension file: the trailing
arm, the torsional spring with its free angle, preload and constant or curve
data, and the shock as a rotational damper or a translational damper between
two points. `arm_pose(chassis, location)` places the arm. Its x axis runs
from the chassis pin to the wheel pin, and the joint frame has z along the
suspension Y axis. `loads(angle, angle_rate, shock_rate)` returns the spring
torque, including the optional spring damper of the translational type, and
the shock torque or force.

In JavaScript call `world.trackDamperSuspension(json, chassisPose, location)`
and `world.trackDamperLoads(json, angle, angleRate, shockRate)`. A curve holds
its end values outside its range. An arm of zero length, or along the suspension
Y axis, has no direction, and the call fails where Chrono substitutes the X axis.
The arm and joint are not solved here, so the carrier angle is an input.

### Track idlers and wheels

`driveline::track::Idler::from_json` reads a Chrono DistanceIdler or
TranslationalIdler file. `carrier_pose(chassis, location)` places the carrier,
the wheel centre, the joint frame and the two tensioner points. A distance
idler turns on a revolute pin, and `actuator_distance(initial, t)` ramps the
linear actuator from its assembled length to the final distance in the ramp
time. A translational idler slides on a prismatic joint, pitched from the X
axis, and `tension(length, rate)` gives `preload - k (length - free) - c rate`,
or the table form. A file mixes a spring coefficient with damper curve data
only as a pair of coefficients or a pair of tables, as Chrono reads it.

`driveline::track::TrackWheel::from_json` reads a DoubleTrackWheel or
SingleTrackWheel file. `pose(chassis, location)` returns the wheel frame, the
joint frame and the contact cylinders in world axes. A single wheel has one
cylinder of the full width. A double wheel has two cylinders of width
`(width - gap) / 2` at `+-(width + gap) / 4`. A gap that is not below the
width is rejected.

In JavaScript call `world.trackIdler(json, chassisPose, location)`,
`world.trackIdlerTension(json, length, rate)`,
`world.trackIdlerExtension(json, initial, t)` and
`world.trackWheel(json, chassisPose, location)`. The joints and the idler
wheel file name are not solved or read.

### Track shoe, sprocket and assembly files

`driveline::track::TrackShoe::from_json` reads a TrackShoeSinglePin or
TrackShoeDoublePin file into a `SinglePinShoe` or a `DoublePinShoeSpec`: mass
properties, guide pin, sprocket-contact material and the contact materials and
collision shapes of the shoe body. Each shape names its material by index, and
`ShoeContact::ground_shapes` returns the shapes that touch the ground. A shape
of unknown type, or a material index out of range, is rejected where Chrono
ignores the shape or reads past the list. `TrackSprocket::from_json` reads a
SprocketSinglePin, SprocketDoublePin or SprocketBand file: teeth, gear and axle
inertia, backlash, profile radii or tooth widths and contact material. `TrackSprocket::double_pin`
returns the gear that `DoublePinSprocket::contacts` uses.

`TrackAssemblyDescription::from_json` reads a TrackAssemblySinglePin or
TrackAssemblyDoublePin file: the part files and their locations, the
suspension flags, the rollers, the shoe count, the `RSDA Data` of the bending
spring and the `Bushing Data` between shoes. `load` reads every part through a
file reader that the caller supplies and checks that the sprocket and the shoe
have the pin layout of the assembly. `TrackAssemblyParts::single_pin_spec` and
`double_pin_spec` build the chain specification of an assembly at a location in
the chassis frame; a track with rollers or with road wheels of different radii
has none. `TrackBrake::from_json` reads a TrackBrakeSimple or TrackBrakeShafts file. No separate road wheel assembly class exists in this
Chrono release: a suspension file names its road wheel, and `TrackWheel`
reads it. Every `to_numbers` method returns the flat list that the generator
`src/tests/rust/track-parts.sh` prints for the real C++ object.

`TrackAssemblyDescription::from_json` also reads a TrackAssemblyBandBushing file;
`load` then expects a TrackShoeBandBushing shoe and a SprocketBand sprocket.

In JavaScript call `world.trackShoe(json)`, `world.trackSprocket(json)`,
`world.trackBrake(json)` and `world.trackAssembly(json, parts)`, where `parts` maps each file name that the
assembly names, and each file that those files name in turn, to its text. The
visualisation sections and the `Output` flags are checked and dropped.


### Band track parts

`driveline::track::BandShoe::from_json` reads a TrackShoeBandBushing file: belt
width, tread and web mass properties, tooth sizes, the web segments, the guide
pin, the bushing data and the four contact materials. `tooth_arcs` gives the
centres and angles of the two concave tooth flanks, `profile_points` the nine
outline points with their normals and `contact_boxes` the three contact boxes of
the tread, guide pin and web. Where the tooth arc radius cannot join the base and
tip points of a flank, Chrono returns NaN from `CalcCircleCenter`; the Rust
functions return `None`. `TrackSprocket::band_profile` builds the outline of a
SprocketBand gear: for each tooth the two concave arcs, the tip segment and the
arc along the outer radius, and `None` when a tooth does not fit the gear.
`BendingSpring::torque` is the spring of a segmented track: Chrono maps an angle
below -pi to its opposite, and the Rust method wraps it by 2 pi as the comment
of Chrono says. The ANCF band shoe, the band sprocket contact callback and the
band track assembly motion are not ported: the web mesh needs
ChElementShellANCF_3833 for the eight-node shoe and the node constraints of the
mesh for both shoes.

In JavaScript call `world.trackBandShoe(json)`, `world.trackBandProfile(json)`
and `world.trackBendingTorque(stiffness, damping, preload, angle, rate)`. The
generator `src/tests/rust/track-band.sh` runs the real classes: the shoe and the
sprocket come from the real file constructors, the tooth arc and contact lines
are copied from `ChTrackShoeBand.cpp` by `sed`, and the bending spring is the
real functor.


### Track test rig drivers

`driveline::track::TestRigDataDriver` is `ChTrackTestRigDataDriver`: it reads a
table of time, one displacement for each post and the throttle, sorts it by time,
and interpolates each column with a cubic spline that starts one second before the
first row at zero. `TestRigRoadDriver` is `ChTrackTestRigRoadDriver`: it reads a
road profile and moves it past the posts at a constant speed. `synchronize` sets
the inputs for a time, and `inputs` returns the displacement and speed of each
post, the throttle and the started and ended flags. The road driver gives each
speed as the rate of change of the displacement, and zero off the profile. The C++
code gives the slope of the road instead, and keeps the last slope off the profile;
`compiled_quirks` (`compiledQuirks` in JavaScript) selects those values. Chrono reads an empty
container for an empty table, a table with equal times or a profile that does not
increase; the Rust constructors reject these. The rig itself, with its posts and
actuators on a moving track assembly, is not ported.

In JavaScript call `world.trackRigData(text, posts, delay, times)` and
`world.trackRigRoad(text, speed, delay, locations, times, options)`. The generator
`src/tests/rust/track-rig.sh` runs the real classes on the rig files of the
M113 and M113_RS vehicles.

`TrackTestRig` is the layout and input stage of `ChTrackTestRig`. `new` places
one post under each road wheel of a loaded track assembly, below the lowest wheel
by the wheel radius (and the shoe height plus 0.2 m with a track), and gives the
driver the post locations along X. `set_initial_ride_height`,
`set_displacement_limit`, `set_displacement_delay` and `set_max_torque` follow
the C++ setters. `advance` turns the driver inputs read before the driver's
synchronization into the actuator setpoints, ramped to the ride-height offset
during the delay, the inputs and the sprocket axle load. During the delay the
throttle and displacement inputs are zero; the C++ code overwrites them with the
driver values, which `compiled_quirks` keeps. The rig dynamics are not part of it.
In JavaScript call `world.trackTestRig(json, parts, steps, options)`.
`src/tests/rust/track-test-rig.sh` advances the real rig with its dynamics.

`RigDynamics` is the solved rig. `SinglePinAssembly::install` builds a single-pin
assembly in a `physics::System` in the body order of `ChTrackAssembly::Initialize`:
the gear on its revolute with the axle shaft coupled about -Y, each trailing arm on
its revolute with the torsional spring and the shock, the idler carrier on its
prismatic guide with the tensioner, the wheels on their revolutes, and the shoes
joined pin to pin (a spherical joint, a universal joint, then revolutes). As in
`ChLinkLockPrismatic`, the guide of the idler turns with the carrier (marker 2). The rig
adds the fixed chassis, the posts on prismatic guides with position motors, and the
solver of `ChVehicle`: `Solver::ChronoBb` (ChSolverBB, 150 iterations, also in steps
without contacts). The bodies have no collision shapes; the contacts of a step come from
`System::set_custom_contacts`, the equivalent of a custom collision callback (like those
contacts, they skip the broadphase and narrowphase callbacks).
`src/tests/rust/track-rig-dynamics.sh` runs the C++ rig with the Bullet collision system
of `demo_VEH_TrackTestRig` (case 0 of `track-test-rig.sh` has none, so no contact). The
construction matches every body to 2.8e-17 m, and one step from rest with the 209 C++
contacts matches every body to 1.2e-15 m, 6.6e-13 m/s and 4.2e-12 rad/s, though ChSolverBB
stops far from convergence. `src/tests/rust/track-rig-moving.sh` takes three steps in a
row, with shoes that bounce on the wheels: after step 1 the rig matches to 4.1e-8 m/s and
7.0e-7 rad/s, after step 2 to 1.9e-6 m/s and 2.9e-5 rad/s. The largest errors of steps 1 and 2 are on
shoes 0 and 1, the shoes of the spherical and universal joints (the `ChLinkLockSpherical`
of shoe 0 is built in world axes without the -omega_2 x C term of `ChLinkLock`; that this
is the cause is not shown). Step 3 does not match: from the exact C++ state after step 2
it differs by 0.12 m/s, because the normal forces of the four contacts between the idler
wheel and shoe 49 differ by up to 6,100 N; with zero restitution the same step differs by
3.2e-5 m/s. The cause is open.
In JavaScript call `world.trackRigStep(json, parts, options)`: up to 64 steps in a row with
up to 4,096 contacts in all.

`TestRigInteractiveDriver` is `ChTrackTestRigInteractiveDriver`, the keyboard
driver of the rig. `next_post` and `previous_post` cycle the active post;
`increase_post`, `decrease_post`, `increase_throttle` and `decrease_throttle`
move the active post or the throttle by one step (1/250 and 1/50 by default) and
clamp it to [-1, 1]. The post count is a constructor argument and must be at least
one: Chrono divides by an unset count in `NextPost` before `Initialize`. The info
message names the active post; the C++ message always names post 0, which
`compiled_quirks` keeps. In JavaScript call
`world.trackRigInteractive(posts, delay, script, options)` with a list of
`{ action, count, arg }` runs. `src/tests/rust/track-rig-interactive.sh` runs the
real class through the same script.

### Interactive driver

`driver::InteractiveDriver` is `ChInteractiveDriver`: key presses move a target for
each input (steering in [-1, 1], throttle, braking and clutch in [0, 1]) and
`advance` moves the inputs toward their targets with `input' = gain (target -
input)`, integrated by explicit Euler sub-steps of at most the internal step and
clamped as the setters of `ChDriver` clamp them. In the cumulative keyboard mode a
press nudges a target by its increment (a throttle press also lowers the braking
target by three braking increments; at zero throttle a release press raises it); in
the held mode the targets follow `set_key_state`. The lock mode freezes the inputs
and the joystick mode is refused, as Chrono refuses it without a joystick. An
internal step that is not positive is rejected; Chrono's `Advance` loops forever
with it. In JavaScript `runInteractiveDriver(source, script)` runs a script of key
actions. `src/tests/rust/interactive-driver.sh` runs the real class; the replay
matches every number exactly.

### Suspension test rig drivers

`wheeled::SuspensionRigDataDriver` is `ChSuspensionTestRigDataDriver`: it reads a
table of time, steering and the left and right post input of each axle (further
columns are ignored, a row with too few numbers ends the read), sorts it by time and
interpolates each column with a cubic spline that starts one second before the
first row at zero. Before the delay every input is zero; after the last row the
inputs keep their last values with zero rates and the driver has ended for good.
The steering is not clamped. `SuspensionRigInteractiveDriver` is
`ChSuspensionTestRigInteractiveDriver`: key presses step the steering (1/250) and
the posts of the active axle (1/100), clamped to [-1, 1]. `SuspensionRigInputs`
holds the inputs of both and the clamped setters of `ChSuspensionTestRigDriver`;
`log_line` gives the text of `Log`, whose columns (time, steering, then left and
right per axle) do not follow the header that `LogInit` writes. An empty table, equal
times, a time before the first knot and a clamp range whose minimum is above its
maximum are rejected with the state unchanged.

In JavaScript call `world.suspensionRigData(text, axles, delay, times)` and
`world.suspensionRigInteractive(axles, delay, script)`. The generator
`src/tests/rust/suspension-rig-drivers.sh` runs the real classes; the replay matches
every number exactly.

`wheeled::SuspensionTestRig` is the layout and input stage of
`ChSuspensionTestRigPlatform` and `ChSuspensionTestRigPushrod` (`SuspensionRigKind`).
`new` takes the tested axles at the design configuration (spindle positions and tire
radius), the displacement limit and the ride height; with a ride height above zero the
delay is 0.5 s and each actuator offset brings the left post (platform: the spindle
less the tire radius) to minus the ride height, or the spindle to the tire radius
less the ride height (pushrod). A setpoint is the documented upward displacement;
`actuator_motion` gives the motion of the post or spindle. `advance` turns the driver inputs read before the
driver's synchronization into the steering passed to the vehicle and the actuator
setpoints and rates, ramped to the offsets during the delay. `wheel_travel`,
`ride_height` and `terrain_height` follow `GetWheelTravel`, `GetRideHeight` and the
terrain under the tires. Chrono's `Advance` appends the spindle heights of the delay
phase behind the design heights, so `GetWheelTravel` measures from the design
configuration and the list grows by one entry per axle and step of the delay; the rig here measures from the heights
at the end of the delay, and `compiled_quirks` keeps the C++ reference. The compiled
motors also move the post or spindle down for a positive setpoint, against the comment
of `UpdateActuators` (the HMMWV platform rig settles at 0.4918 m for a ride height of
0.5 m), and the C++ pushrod offset is the tire radius less the ride height, a height
and not a displacement; `compiled_quirks` keeps both.
`SuspensionRigSpec::from_json` reads a `SuspensionTestRig` file. The vehicle on the
rig, its dynamics and the actuator forces are not part of it (see below). In JavaScript call
`world.suspensionTestRig(kind, axles, steps, options)`, `world.suspensionRigSpec(json)` for a rig
file and `world.suspensionRigLog(time, steering, left, right)` for the line of
`ChSuspensionTestRigDriver::Log`, which matches the text of the compiled class;
`src/tests/rust/suspension-test-rig.sh` advances the real rigs with their dynamics,
and the input stage matches every number exactly. `tests/suspension_rig_dynamics.rs`
builds the pushrod rig in `physics::System` (the HMMWV front double wishbone and Pitman
arm on a fixed chassis, a `Drive::linear_position` from the chassis to each spindle,
the data driver and this input stage) and compares 200 steps with the compiled rig of
`src/tests/rust/suspension-rig-dynamics.sh`. Chrono's linearized implicit Euler stepper
corrects each motor toward the setpoint of the previous step (the residual of the last
update), so the test gives the drive the last setpoint with the new rate. Without
steering the spindle motion, camber and spring and shock forces match; the wheel spin,
the reported actuator force and the Pitman motor with steering do not (numbers in
`PARITY.md`). The platform rig with tire contact is not built.

### Tracked vehicle files

`TrackedVehicleDescription::from_json` reads a Chrono `TrackedVehicle` file: the
chassis file, the left and right track assembly files with the lateral offset of
each assembly, and the driveline file. `load` reads every part through a file
reader, as for a track assembly, and returns `TrackedVehicleParts` with the
chassis, both assemblies and a `TrackDriveline` (`SimpleTrackDriveline` or
`TrackDrivelineBDS`). `placed` gives the world positions of each sprocket gear and
idler wheel for a chassis reference frame, as `TrackedVehicle::Initialize` places
them. The ANCF band assembly is not read. In JavaScript call
`world.trackedVehicle(json, parts, chassis)`. `src/tests/rust/track-vehicle.sh`
loads the M113 files with the real file constructor.

### Track contact managers

`TrackContactManager` is `ChTrackContactManager`. It reads the contacts that a
contact container reports, as `ReportedContact` values with body indices, points,
contact plane axes, signed distance and the force and torque in the plane axes,
and keeps those of the chassis, the sprockets, the idlers and one monitored shoe
per side, selected by the `flag` bits. `process_vehicle` and `process_rig` take
the time, the `TrackParts` body indices and the frame of each body; a rig clears
the chassis flag and the flags of the other side. `in_contact`,
`sprocket_resistive_torque` and the collected `rows` follow the C++ class: a
contact with a positive distance or a zero force is ignored, the stored force and
torque act on body B whether the part is body A or body B, and the wheel and
roller flags select nothing. `sprocket_resistive_torque` is the torque on the
sprocket: the force and torque change sign where the sprocket is body A. The C++
code adds them unchanged, so its sum depends on the body order;
`compiled_quirks` keeps it. A shoe index past the chain monitors no shoe, and a
side without a sprocket has no torque; Chrono reads a null pointer in both cases.
Monitored parts must be distinct bodies.

`TrackCollisionManager` is the narrow-phase filter `ChTrackCollisionManager`: it
keeps collisions of shoes with idlers, road wheels or the ground for a custom
contact (the shoe always as body B) and lets lateral guide-pin collisions, with a
normal component above 0.8 along the Y axis of the other body, through to the
container. Implement `TrackCustomContact` (`ChTrackCustomContact`) for the forces;
each force method receives the collision and the `ContactBody` states of its two
bodies. `custom_contact_forces` gives the loads of `ApplyForces`: the opposite
force on body A and the force on the shoe, with no load on a fixed ground.
`step_with_custom_contact` advances a `physics::System` by one step with them, as
`ChTrackedVehicle::EnableCustomContact` does: the kept collisions make no contact
in the solver, and their forces act on both bodies at the collision points. It
takes the part tag of each body. Collision detection runs once on a copy of the
system and once in the step, and the registered collision callbacks of the system
do not run in that step.

In JavaScript call `world.trackContactManager(setup, steps)` and
`world.trackCollisionManager(kinds, bodies, rounds, forceOf)`.
`src/tests/rust/track-contact.sh` runs the real classes on the M113 single-pin
vehicle of its JSON file and on three real `ChTrackTestRig` assemblies. Pass
`compiledQuirks: true` in the setup for the sprocket torque of the C++ code. The
system step has no JavaScript function.

### Wheel and track hub brakes

Attach a simple brake to a revolute joint in a rigid world or the `world` of a shaft-coupled system. The hub axis follows the first body. The second body is the wheel or sprocket. For a wheel with optional locking, use

```js
const hub = world.addRevolute(mount, wheel, center, [0, 1, 0]);
const brake = world.addSimpleBrake(hub, brakeJSON, true);
world.setBraking(brake, 0.25);
```

- Pass the text of a `BrakeSimple` or `TrackBrakeSimple` definition. Omit the third argument for an unlocked brake. Track brakes always run unlocked. A brake adds no shaft inertia.
- The command ranges from 0 to 1. Use `world.brakeState(brake)` for the current `modulation`, sliding torque `capacity` in N·m and `locked` flag. After a step, read `world.driveReaction(brake)` for the signed torque on the second body. A wheel with locking enabled enforces zero relative spin when the command exceeds 0.99. The locking impulse can exceed the sliding torque rating.
- An unlocked brake samples relative spin at the beginning of each step. As in ChLinkLockBrake, positive spin gives negative torque and zero or negative spin gives positive torque. This can reverse the wheel during a step and cause oscillation near rest. Use a shaft brake for friction that can hold at rest up to a specified torque.
- In Rust, call `brake::SimpleBrakeSpec::from_json`, then `install` with the hub joint index. Use `brake::set_braking` and `brake::brake_state` with the returned brake joint index. Both joint indices survive checkpoint restore.

Run `node simple-brake.mjs chrono_rs.wasm hub.bin > hub.csv` in the package with a fresh checkpoint filename. The HMMWV hub slides, locks under load and then spins in reverse after release. Compare with Rust using `cargo run --locked --example simple_brake -- path/to/hub.bin path/to/hub.csv` from the repository root.

### Rack tooth forces

The optional angles use radians. Supply a pressure angle from zero up to but excluding π/2 and a signed helix angle strictly between −π/2 and π/2. In Rust, call `with_rack_angles(pressure, helix)` on the drive returned by `Drive::rack_pinion`. The helix parameter follows the sign of Chrono’s `SetPitchAngle`.

For a unit shaft axis **z**, let **x** be the normalized rack direction projected perpendicular to **z**, and **y** = **z** × **x**. Orient **y** toward the rack for a separating force. With tangential reaction F, the force on the rack has components

- F along **x**
- s F tan(pressure) / cos(helix) along **y**
- F tan(helix) along **z**

The previous step selects the tooth flank. The sign s is −1 for a negative previous reaction and +1 otherwise. At startup or reversal the pressure component can point inward for one step. The model assumes continuous engagement without backlash, tooth separation or friction. Without guides, radial and axial motion also affect the rolling constraint.

Run `node rack-loads.mjs > rack-loads.csv` to compare forces inferred from rack momentum with the analytical projection in 80 combinations of angles and loads.

### Save and resume

Run `node resume.mjs replay.bin > replay.csv` in the extracted package. The example reads the bundled native checkpoint, advances a motor lifting a 1 kg rack, a left-handed screw and a pendulum from 1.2 to 1.5 seconds in Wasm, and saves the result with a pending torque. Choose a new output filename each time or omit it to print only the CSV.

```js
const saved = world.checkpoint();
const branch = await createSystem(source);
branch.restore(saved);
branch.step(0.001);
```

- Standalone rigid systems, shaft trains, coupled shaft and rigid systems, and PID controllers provide `checkpoint()` and `restore(bytes)`. The returned Uint8Array is an independent copy. Restore replaces the entire model and its state after validation. Use body, joint, shaft and link IDs from the saved model. Invalid data throws a RangeError and leaves the instance unchanged.
- Rigid snapshots include joints, drives, winding history, pending loads, contact settings and previous drive reactions. Saving a rigid system temporarily rebuilds a second system to validate the file. Shaft snapshots preserve the unloaded phases and clutch settings. PID snapshots retain gains, integral history and cached output.
- On the Wasm granular backend, use `const replay = await resumeDem(source, grains.checkpoint())` after the current batch finishes. The checkpoint includes parameters, particle spins, fixed flags, boundary motion, reactions, sphere and mesh torques, local mesh geometry, the integration method and any stored accelerations or tangential spring history. Older readers can open files that omit extensions introduced after those readers were built. The separate `snapshot()` method returns only particle coordinates and velocities. WebGPU and coupled simulations have no checkpoint API for their full state.
- Native Rust provides `checkpoint` and `from_checkpoint` on `physics::System`, `dem::Dem` and `controller::Pid`. Use `shaft::checkpoint::save_train` and `shaft::checkpoint::load` for trains. The original `save` accepts shafts, links and reactions only. The Rust port uses a versioned little-endian binary format distinct from C++ Chrono's ASCII checkpoints. A CRC-32 detects accidental damage. Use trusted checkpoint sources because the checksum does not authenticate files.
- To verify the exchange from the repository root after building Wasm, run

```sh
cargo run --locked --example checkpoint -- save target/native.bin
node rust/tests/checkpoint.mjs target/wasm32-unknown-unknown/release/chrono_rs.wasm target/native.bin target/wasm.bin
cargo run --locked --example checkpoint -- verify target/wasm.bin
```

The final command checks the returned state and another 80 native steps against an uninterrupted reference. Cross-platform trigonometric rounding can produce small differences.

### Nonsymmetric sparse systems

Run `node transport.mjs > transport.csv` in the package to solve steady advection and diffusion on four grids. The example compares restarted GMRES and BiCGSTAB against an analytical concentration profile and checks flux balance. From the source root, run `cargo run --locked --example transport -- path/to/transport.csv` to compare the WebAssembly profiles with native Rust.

```js
import { solveSparse } from "./chrono.mjs";
const result = await solveSparse(source, {
    entries: [[0, 0, 4], [0, 1, -1], [1, 0, 2], [1, 1, 3]],
    rhs: [2, 8], initial: [0, 0],
    method: "gmres", restart: 30, precondition: true,
    tolerance: 1e-10, maxIterations: 1000,
});
console.log(result.x, result.iterations, result.relativeResidual); // x ≈ [1, 2]
```

- Supply zero-based row, column and value triplets for a real square matrix. The right-hand side determines its size. Duplicate entries add together. Both solvers accept an optional initial vector. The zero right-hand side returns a zero solution.
- The example shows the defaults. Set `method: "bicgstab"` for a fixed number of workspace vectors. GMRES retains up to `restart` basis vectors, with the iteration budget shared across restarts. Right diagonal preconditioning uses unit scaling when a diagonal magnitude is at most 10⁻⁹, following `ChIterativeSolverLS.cpp`.
- The returned relative residual is the Euclidean norm of `rhs - A*x` divided by the norm of `rhs`, with zero defined for a zero load. Invalid inputs, numerical breakdown and iteration exhaustion throw a RangeError. BiCGSTAB can break down even for nonsingular matrices. Try GMRES in that case.
- The WebAssembly interface accepts up to 100,000 unknowns, 1,000,000 triplets and 100,000 iterations. GMRES allows a restart size from 1 to 256 and up to 4,000,000 entries in the basis, counting the smaller of restart size, dimension and iteration budget.
- Native Rust exposes `linear::CsrMatrix::from_triplets` and `solve_krylov(rhs, initial, options)` with `KrylovOptions`, `KrylovMethod` and `KrylovSolution`. Existing conjugate gradient and MINRES methods still check symmetry.

### Reusing a sparse LU factorization

Run `node influence.mjs > influence.csv` to calculate how a tracer release at each interior grid point affects a downstream sensor. One transposed solve gives the sensor response for every source. The example checks those predictions against individual forward solves using the same factors.

```js
import { factorSparse } from "./chrono.mjs";
const lu = await factorSparse(source, {
    size: 2, entries: [[0, 1, 2], [1, 0, 1], [1, 1, 3]],
});
const x = lu.solve([4, 7]);           // [1, 2]
const adjoint = lu.solveTranspose([2, 8]); // [1, 2]
console.log(lu.storedEntries);
```

- Each call to `factorSparse` creates an independent Wasm instance. Both solve methods are synchronous and return a fresh Float64Array. In Rust use `CsrMatrix::factor_lu()` followed by `SparseLu::solve` or `solve_transpose`.
- The factorization is left-looking (Gilbert-Peierls: a depth-first search finds the rows that each column reaches, so the work follows the arithmetic) with partial row pivoting in natural column order. Fill-in can substantially increase storage. `storedEntries` counts the nonzero factor entries, excluding the implicit unit diagonal of L. The optional `maxEntries` budget applies to the stored factors as they grow; the factors keep their columns, so no second packed copy is made.
- Rust's `CsrMatrix::factor_lu_ordered` first applies `linear::minimum_degree_order`, an approximate minimum degree order (Amestoy, Davis and Duff) of the pattern of `A + Aᵀ` that merges the coordinates of one node and orders dense rows last, and pivots on the diagonal while it is at least `ORDERED_PIVOT_THRESHOLD` (10⁻³, UMFPACK's symmetric value) times the largest candidate. On a 40 × 40 grid the order removes 44 % of the fill of the natural order. The Wasm default and maximum are 1,000,000 entries, in addition to index and workspace memory. The input limits match `solveSparse`. Native Rust offers `factor_lu_with_limit` for a caller-specified budget.
- Singular pivots, nonfinite arithmetic and storage exhaustion return errors. Near-singular matrices can still give inaccurate results. Check the residual for sensitive applications.

### Sparse harmonic response and complex systems

Run `node resonance.mjs > resonance.csv` to sweep the driving frequency of a 512-mass chain fixed at both ends. The example compares the computed motion with the analytical response of a single vibration mode.

```js
import { factorHarmonic, factorComplex } from "./chrono.mjs";
const model = await factorHarmonic(source, {
    size: 2, frequency: 3, alpha: 0.2, beta: 0.001,
    stiffness: [[0, 0, 800], [0, 1, -400], [1, 0, -400], [1, 1, 800]],
    mass: [[0, 0, 1], [1, 1, 1]],
});
const { real, imaginary } = model.solve([1, 0]);
const amplitude = Math.hypot(real[1], imaginary[1]);
const phase = Math.atan2(imaginary[1], real[1]); // radians

const a = await factorComplex(source, { size: 1, entries: [[0, 0, 2, 1]] });
const x = a.solve([3], [4]);       // (2 + i) x = 3 + 4i
const y = a.solveAdjoint([3], [4]); // (2 - i) y = 3 + 4i
```

- `factorHarmonic` forms K − ω² M + i ω (α M + β K) with ω = 2π times the frequency in Hz. Both damping coefficients default to zero. Supply all nonzeros as zero-based triplets, including both triangles of symmetric matrices. The caller is responsible for physical consistency, including symmetry and positive mass. Reuse the factor for new loads at the same frequency.
- `factorComplex` accepts general square matrices as `[row, column, real, imaginary]` entries. Both interfaces sum repeated coordinates. The second argument of each solve is the imaginary load and defaults to zero. The adjoint solves the conjugate transpose system.
- Rust exposes `harmonic::factor_sparse` and `linear::ComplexLu::from_triplets`. The solver interleaves real and imaginary coordinates in a real system of twice the order. Each complex entry can produce four real entries before fill-in. Wasm accepts up to 50,000 complex unknowns and 250,000 input entries in total. Both `storedEntries` and `maxEntries` count real entries under the sparse LU convention above. Near an undamped resonance, check the residual and sensitivity to small frequency changes.

### Sparse least squares

Run `node calibration.mjs > calibration.csv` to fit stiffness, damping and preload from two synthetic force records. Both trials share the same 80 displacement and speed samples. From the source root, run `cargo run --locked --example calibration -- path/to/calibration.csv` to refit the measurements in Rust and compare the rigid-body spring's restoring force with every WebAssembly prediction.

```js
import { factorSparseQr } from "./chrono.mjs";
// Fit an intercept and slope to three points at t = 0, 1, 2.
const qr = await factorSparseQr(source, {
    rows: 3, columns: 2,
    entries: [[0, 0, 1], [1, 0, 1], [1, 1, 1], [2, 0, 1], [2, 1, 2]],
});
const { x, residualNorm } = qr.solve([1, 3, 5]); // x ≈ [1, 2]
```

- Supply at least as many rows as columns. Each synchronous `solve` takes one value per row and returns one coefficient per column. Reuse the factor for any number of measurement vectors. `residualNorm` is the Euclidean norm of the trailing coordinates of the rotated measurement vector. It is zero by construction for square systems. Recompute the residual from the original matrix to check roundoff.
- Sparse Givens rotations eliminate entries below each pivot in input column order. The factorization reports rank deficiency if a column has no pivot or its remaining norm is at most the original column norm times the row count times machine epsilon. No minimum-norm solution is computed for dependent columns.
- The Wasm interface allows up to 100,000 rows and 1,000,000 triplets. `maxEntries` limits the number of nonzeros plus stored rotations during elimination and defaults to the maximum of 1,000,000. `storedEntries` reports this count for the final factor.
- Native Rust offers `linear::SparseQr::from_triplets`, `from_triplets_with_limit` and `CsrMatrix::factor_qr`. The returned factor's `solve` method yields `LeastSquares { x, residual_norm }`.

### Truss analysis

Use an independent mesh for pin-jointed bars. This example loads a node restrained in all three directions.

```js
import { createMesh } from "./chrono.mjs";
const mesh = await createMesh(await (await fetch("./chrono_rs.wasm")).arrayBuffer());
const joint = mesh.addNode([0, 0, 0]);
for (const point of [[-1, 0, 0], [0, -1, 0], [0, 0, -1]]) {
    const support = mesh.addNode(point, true);
    mesh.addBar(joint, support, { area: 0.01, density: 1000, young: 1e6 });
}
mesh.setLoad(joint, [1, 2, 3]);
mesh.solveStatic();
console.log(mesh.node(joint).position); // [0.0001, 0.0002, 0.0003] m
```

Give an XYZ node its own mass in kilograms with
`mesh.addNode(position, fixed, mass)` or Rust
`Mesh::add_node_with_mass(position, fixed, mass)`. For example,
`mesh.addNode([0, 0, 1], false, 2)` creates a free 2 kg point mass.
The mass must be finite and nonnegative. Omitting it in JavaScript
or using Rust `add_node` starts the node at zero mass. Bars and
tetrahedra add their lumped contributions. The reported node mass
includes both the point mass and element contributions.

Read or replace the concentrated part with `mesh.pointMass(id)` and
`mesh.setPointMass(id, kg)` in JavaScript or `Mesh::point_mass` and
`Mesh::set_point_mass` in Rust. The new value takes effect immediately.
Position, velocity and applied loads stay unchanged. Changing mass at
nonzero velocity therefore changes momentum. Setting the point mass
to zero leaves all element contributions intact. Nonlinear networks
already created from the mesh retain their own snapshots.

Gravity follows Chrono's `ChMesh`, whose automatic gravity is on by
default (`setAutomaticGravity(true)`): only point masses and tetrahedra
contribute weight. Bars contribute inertia but no weight, because
`ChElementBar` is not a `ChLoadableUVW` and its gravity force is zero.
Pass `false` to `mesh.setAutomaticGravity` or
`mesh.set_automatic_gravity` to disable mesh gravity. Both settings
preserve applied loads and gravity on coupled rigid bodies. Nonlinear
networks capture the setting at creation.

Read the setting with `automaticGravity()` or `automatic_gravity()`:
`true` (`Some(true)`) by default, `null` (`None`) after
`useLumpedGravity()` or `use_lumped_gravity()`. That lumped mode, which
ChMesh does not have, applies gravity to the entire lumped mass, bars
included.

Move a free or fixed node to a world position in metres with
`mesh.setPosition(id, [x, y, z])` or Rust `Mesh::set_position(id, position)`.
The edit preserves the reference geometry, velocity, loads, mass and
time. Bar strain and tetrahedron stress use the new position immediately.
Tracked contact queries see the changed geometry on their next pass.

For a group of connected nodes, use `mesh.setPositions([[a, pa], [b, pb]])`
or Rust `mesh.set_positions(&[(a, pa), (b, pb)])`. Use each ID once.
A batch checks the final geometry and applies every edit together.
A collapsed bar, invalid ID or nonfinite element response rejects the
whole batch. The small-strain tetrahedron model does not test for
inversion of the deformed element. Position edits do not sweep the
path between the old and new locations.

To stop the mesh without changing its reference geometry, call
`mesh.forceToRest()` or Rust `Mesh::force_to_rest`. To also adopt current
positions as references, call `mesh.relax()` or Rust `Mesh::relax`.
Both clear all nodal velocities, including speeds retained while fixed.
They preserve time, applied loads, fixed flags and masses. Read a node's
reference in JavaScript with `mesh.referencePosition(id)` or in Rust
with `mesh.node(id).unwrap().reference`.

Relaxation follows Chrono's distinction between the original setup and
the current reference. A bar's elastic force uses the distance between
the new reference positions. Its reported rest length, strain and stress
still use the original setup length. For example, a 1 m bar relaxed at
2 m reports zero force and strain 1. The stiffness and damping coefficients
stay unchanged. A linear tetrahedron retains its original shape gradients
and stiffness. A degenerate tetrahedron rejects the entire relaxation.
When Rust creates a new nonlinear network from a relaxed mesh, the
snapshot rebuilds tetrahedron gradients and stiffness from the new
references and keeps the original mass and material constants. Existing
network snapshots stay independent.

Use `mesh.tetraCorotated(id)` or Rust `Mesh::tetra_corotated` to inspect
a live tetrahedron without stepping. The result contains element-frame
`strain` (engineering shear) and `stress` (Pa), both in xx, yy, zz, xy,
yz, xz order, and four world-space elastic `forces` (N) in input node
order. The rotation uses the original shape gradients even after
`relax()`, so a relaxed rotation can leave residual stress. The query
rejects collapsed elements. An inverted element gets the negated
reflection of the polar factor, as ChElementTetraCorot_4::UpdateRotation,
and so the forces of a compressed one. It leaves linear stress and
the mesh stepping law unchanged.

Call `mesh.setCorotated(true)` or Rust `Mesh::set_corotated(true)` to use
those elastic forces for every tetrahedron at each explicit stage,
including projected and coupled rigid contact steps. Read the setting
with `mesh.corotated()`. New meshes default to linear forces. Relaxation
preserves the setting. Pass `false` to return to linear forces.

An invalid rotation at a trial stage or after contact projection rejects
the step and preserves the accepted state. Position edits remain available
to repair invalid geometry.

The same setting applies to `implicit` and `chronoImplicit` steps. Both
evaluate the incoming elastic forces and hold the polar rotation fixed
while assembling and solving for the new velocity. They reject an
inverted result before updating time or nodes. The two methods differ
in how they treat incoming bar and tetrahedron damping. Static methods select their own force law.

Set Rayleigh damping per element with
`mesh.setTetraDamping(id, { alpha: 0.5, beta: 0.02 })` or Rust
`mesh.set_tetra_damping(id, Rayleigh { alpha: 0.5, beta: 0.02 })?`
using `chrono_rs::tetra::Rayleigh`. Both values must be finite and
nonnegative. Both default to zero. The mass term uses only the
element's lumped nodal mass and α (1/s). The stiffness term uses β (s)
and the linear or rotated stiffness selected by the mesh. Relaxation
preserves the coefficients and clears velocity.

Read the four world-space damping forces in newtons with
`mesh.tetraDampingForces(id)` or Rust `mesh.tetra_damping_forces(id)?`.
Add them to the elastic forces from `tetraCorotated` when corotation
is enabled. Rust `Network::from_mesh` copies the coefficients.
`Network::from_damped_mesh` overrides them, with an empty slice
selecting zero solid damping.

Set a free node's current world velocity in m/s with
`mesh.setVelocity(id, [vx, vy, vz])` or Rust `Mesh::set_velocity`.
You can do this before assembly or between steps. The edit preserves
position, load, mass and time. It immediately changes velocity-dependent
bar forces and supplies the incoming velocity for the next step. Fixed
nodes accept only zero velocity.

Pin an XYZ node with `mesh.setFixed(id, true)` in JavaScript or
`Mesh::set_fixed(id, true)` in Rust. Query `mesh.isFixed(id)` or the
Rust node's `fixed` field. Pinning stops the node at its current position,
equivalent to Chrono `SetPosDt(VNULL)` followed by `SetFixed(true)`.
For Chrono's `SetFixed` alone, use `mesh.setFixedPreservingVelocity(id, true)`
or `Mesh::set_fixed_preserving_velocity(id, true)`. This leaves the
stored velocity intact. The position stays fixed, but bar damping uses
the stored velocity. Passing `false` to either method releases the node
with its stored velocity. Both methods retain mass and applied load.
A static solve clears all velocities.

A static solve keeps pinned positions and uses each support's displacement
from its reference position when calculating the free nodes' equilibrium.
A link between two pinned nodes is invalid. Release one endpoint or
omit that link before stepping.

Free nodes need positive total mass to advance. An isolated point
mass can move under gravity, loads or link reactions. Static analysis
still requires enough constraints to resist the applied forces.

Use SI units. Optional bar `damping` is the stiffness-proportional coefficient in seconds. Loads persist until replaced. `bar(i)` reports length, restLength, force, strain, stress and mass. Force includes damping and is positive in tension. Stress is elastic.

For nonlinear equilibrium, call `mesh.solveStaticNonlinear(50, 1e-10)`
or Rust `mesh.solve_static_nonlinear(50, 1e-10)?`. The arguments are the
maximum correction count and absolute force tolerance in newtons.
JavaScript defaults to the values shown. The return value counts
corrections, including zero if already at equilibrium.

The solve starts at the current positions, uses corotated tetrahedra
and updates bar directions. It leaves the dynamics mode and time
unchanged. Free velocities become zero. Fixed nodes retain their
positions and velocities, so their speeds can contribute damping.
Every free force component must be below tolerance. A failed solve
preserves the original state, including velocities. Apply large loads
in smaller increments if a full correction would collapse a solid.

To advance linked nodes together by one linearized implicit Euler step,
call `mesh.stepChronoLinks(dt, [[a, b]])` or Rust
`mesh.step_chrono_links(dt, &[[a, b]])?`. Supply the pairs each step.
The returned array contains one world force (N) per pair, acting on
the first endpoint. Reversing a pair reverses the reported force.
Initial gaps close at up to 0.6 m/s per world coordinate. The solver
uses the incoming element forces and solves the link impulses together
with the free velocities. An empty list runs the ordinary Chrono
implicit step. Errors leave the nodes and clock unchanged.

To hold two nodes at the same position during equilibrium, call
`mesh.solveStaticLinks([[a, b]], 50, 1e-10)` or Rust
`mesh.solve_static_links(&[[a, b]], 50, 1e-10)?`. The links apply only
to this solve. JavaScript returns `{ corrections, forces }` and Rust
returns `(corrections, forces)`. Each world XYZ force (N) acts on the
first node of its pair. The second node receives its opposite.
The residual tolerance applies to individual force components (N)
and position differences (m). Initial gaps are allowed.

Link pairs must form a forest with at most one fixed node per connected
component. Duplicate links, cycles and multiple fixed anchors would
make the reactions indeterminate. An empty list is equivalent to
the free-node residual solve and returns no reactions.

Use `mesh.solveStaticFaces([{ node, face: [a, b, c], area: [0.25, 0.5], offset: 0.125 }])`
to attach a node to a moving triangle during equilibrium. In Rust pass
a slice of `chrono_rs::truss::FaceLink` to `mesh.solve_static_faces`.
The solver controls and return format follow the node-pair API above.

The two area coordinates weight vertices b and c. The remaining weight
belongs to a. Coordinates outside the triangle extrapolate. The signed
offset in metres follows the current unit normal defined by the winding
a, b, c. JavaScript defaults the offset to zero. All four node IDs must
be distinct and the triangle must have nonzero area. The returned force
acts on the attached node. It has the opposite sign to Chrono's
`ChLinkNodeFace::GetReactionOnNode()` in the tested version.

For one linearized implicit Euler step with these attachments, call
`mesh.stepChronoFaces(dt, links)` or Rust `mesh.step_chrono_faces(dt, &links)?`.
Supply the same face records each step. Both return world forces in
newtons on the attached nodes in input order. The solver uses the
incoming triangle and includes the change of its normal in the velocity
constraint. Each coordinate corrects gaps at up to 0.6 m/s. A collapsed
triangle or singular constraint system leaves the mesh and time unchanged.

Use `mesh.solveStaticFrames([{ node, position, rotation, axes: [true, false, true] }])`
to let a node slide along a fixed frame's local Y direction. The absolute
attachment position is in metres. The optional WXYZ quaternion defaults
to the identity. Each true flag locks that local coordinate to zero.
Omit `axes` to lock all three. Supply one frame per constrained free node
and enable at least one axis. The solver normalizes finite quaternions
with a norm of at least the smallest positive normal double.

Rust accepts a slice of `chrono_rs::truss::FrameLink` through
`mesh.solve_static_frames`. Use an absolute `math::Frame` for the
attachment. Both APIs use the same solver controls and world force
output as the node-pair solve. The frame stays fixed during the solve.

For a single movable rigid body, call
`mesh.solveStaticBody(body, links, 50, 1e-10)`. Supply a positive
`mass` (kg), centre of mass `position` (m), optional WXYZ `rotation`,
and optional world `force` (N) and `torque` (N m) about the centre.
The solver adds gravity. Attachment positions and rotations are
**body-local** for this call. Each link constrains selected axes of
one fixed or free node. The supports must restrain all six body modes.

JavaScript updates the mesh and returns the new world `position` and
`rotation` alongside `corrections` and world `forces` on the nodes.
Use the returned pose to start the next solve. The input body is unchanged.
Rust `mesh.solve_static_body(&mut body, &links, 50, 1e-10)?` updates
the `truss::StaticBody` and mesh together and returns the correction
count and forces. Neither API advances time or commits a failed solve.

For multiple bodies, call `mesh.solveStaticBodies(bodies, links, 50, 1e-10)`.
Each link has a zero-based `body` index. The result includes `poses`
in body order, `forces` in link order and a single `corrections` count.
Each pose has a world `position` and WXYZ `rotation`. Links may be
interleaved. Different bodies can share a node. Supply only one link
per body-node pair.

Rust `mesh.solve_static_bodies(&mut bodies, &links, 50, 1e-10)?`
accepts `(usize, FrameLink)` pairs. The solver checks forces, moments
and attachment gaps before committing. Failure preserves every pose
and the mesh.

For one linearized implicit Euler step, use
`mesh.stepChronoBodies(dt, bodies, links)` with seconds and the same
indexed links. Each body also requires positive local inertia diagonals
`inertia` (kg m²). Optional world `velocity` (m/s) and local
`angularVelocity` (rad/s) default to zero. Force and torque are world
vectors. An empty link list allows free flight.

For a full symmetric inertia tensor, supply `inertiaXY: [Ixy, Ixz, Iyz]`
in the same local frame and units as `inertia`. These are signed matrix
entries in Chrono's `SetInertiaXY` order. Omitted entries default to
a zero vector. The combined tensor must be positive definite. In Rust
use `mesh.step_chrono_bodies_with_inertia_xy(dt, &mut bodies, &links, &off)?`
with one `Vec3` per body, including zeros for diagonal tensors.

The mesh advances in place. Merge each entry in the returned `states`
into its corresponding input body before the next step to carry forward
position, WXYZ rotation and both velocities. The returned `forces` act
on nodes in link order, in world coordinates at the start of the step.
Rust `mesh.step_chrono_bodies(dt, &mut bodies, &links)?` updates the
`DynamicBody` slice directly and returns those forces. A failed solve
leaves the mesh, time and body states unchanged.

To use Chrono's default correction test, call
`mesh.solveStaticCorrection()` or Rust
`mesh.solve_static_correction(20, 1e-4, 1e-8)?`. The arguments are the
correction budget, relative tolerance (nonnegative), and absolute
tolerance in metres (positive). For each free XYZ component, divide
the actual change in position by `absolute + relative * abs(newPosition)`.
The solve accepts the updated state when the root mean square of these
ratios is strictly below one. With free nodes, even an equilibrated
mesh takes a correction. Choose the residual test when the remaining
force must meet a specific bound.

`solveStatic()` computes linear displacements from the reference shape and zeros velocities. Restrain all mechanisms before solving. For dynamics, choose a method from the table below. The sparse solver requires a symmetric positive definite matrix. Buckling or insufficient supports can cause failure. Failed solves preserve the mesh state. Each mesh has its own clock and gravity, with no automatic rigid-body coupling.

| JavaScript | Rust method on `fea::Mesh` | Position update |
| --- | --- | --- |
| `step(dt)` or `step(dt, "explicit")` | `step(dt)` | Semi-implicit Euler uses the updated velocity |
| `step(dt, "euler")` | `step_with(dt, ExplicitMethod::Euler)` | Forward Euler uses the incoming velocity |
| `step(dt, "heun")` | `step_with(dt, ExplicitMethod::Heun)` | Heun averages the incoming and predicted velocities |
| `step(dt, "rk4")` | `step_with(dt, ExplicitMethod::RungeKutta)` | Classical Runge–Kutta combines four stages |
| `step(dt, "implicit")` | `step_implicit(dt)` | Implicit Euler with free-node damping evaluated at the new velocity |
| `step(dt, "chronoImplicit")` | `step_chrono_implicit(dt)` | Chrono linearized implicit Euler with incoming bar and tetrahedron damping in the force residual |

Both implicit methods include the damping tangent in the matrix and
use the stored speed of a fixed endpoint. Choose `chronoImplicit` for
comparisons with `ChTimestepperEulerImplicitLinearized`.

Import `ExplicitMethod` from `chrono_rs::fea`. The first four methods
use lumped nodal masses. Heun and RK4 recompute the forces at every
stage, including the effects of changing bar directions and damping.
Choose a time step that resolves the fastest vibration and damping time
scales. Check the trajectory again with half the step size.

### Joining structural nodes during an explicit step

Use `mesh.stepProjected` to join coincident ends of independently
meshed parts. Each ordered pair supplies three constraints. For example,
to link nodes 1 and 2 and measure the force on node 1 in world axes, use the following call.

```js
const [force] = mesh.stepProjected(1 / 128, [[1, 2]], {
    method: "heun", stabilization: 0.75, maxRecoverySpeed: 1 / 256, maxIterations: 4,
});
```

Pass the pairs every step. Node 2 receives the opposite force. Each pair
needs distinct node IDs and at least one free endpoint. The result has
one XYZ force in newtons per pair, in input order. An empty list gives
the ordinary explicit step.

The method defaults to `"explicit"` (semi-implicit Euler) and also accepts
`"euler"`, `"heun"` and `"rk4"`. After prediction, lumped PSOR corrects
velocities once, then adjusts each predicted position by the velocity
change times the step size. The velocity target recovers a fraction
`stabilization` of each predicted position difference (0 to 1, default
0.8), limited per axis by `maxRecoverySpeed` in m/s. The default limit
of zero enforces matching velocities without recovering position drift.
Supply a positive limit to reduce gaps. The cold solver defaults to
50 sweeps, `omega` and `sharpness` of 1, and `tolerance` of 0.

In Rust use `fea::Mesh::step_projected(dt, method, &links, settings)`
with `fea::ExplicitMethod` and `fea::Projection`. Invalid inputs or failed
steps preserve the accepted mesh and time.

### Sliding structural nodes on planes

Use `stepProjectedContacts` to keep a free node above a floor. Here
the floor acts on node 1 at z = 0.125 m, with sliding friction 0.5.

```js
const floor = { node: 1, normal: [0, 0, 1], offset: 0.125, friction: 0.5 };
const [reaction] = mesh.stepProjectedContacts(1 / 128, [], [floor], {
    stabilization: 0.75, maxRecoverySpeed: 1 / 256, maxIterations: 4,
});
```

In Rust, use `Mesh::step_projected_contacts(dt, method, links, planes, settings)`
with a slice of `fea::NodePlane` values. The normal points into the allowed
half-space. The offset measures signed distance from the origin along
the unit normal. A node on or behind the plane at the start of the step
participates in the solve. A node crossing from above can penetrate for
one step before detection. Use a positive recovery speed to correct
penetration.

Each solver sweep processes the node links first, then active contacts
in input order. A contact projects the normal and both tangential impulses
together onto the Coulomb cone. The result lists the link reactions followed
by the world force on each specified node, with zero for inactive planes.
By default the planes are stationary and impacts have zero restitution.

For a moving belt, add a prescribed world velocity to the plane.
The following belt travels along X at 0.5 m/s.

```js
const belt = { ...floor, velocity: [0.5, 0, 0], restitution: 0.4, bounceThreshold: 0.1 };
const [beltForce] = mesh.stepProjectedContacts(1 / 128, [], [belt]);
```

Use `Mesh::step_projected_surfaces` and `PlaneContact::from(floor)` in
Rust. The plane velocity affects both friction and the relative normal
speed. Set the offset at the start of each step. For a rising floor with
normal +Z, increase the next offset by its vertical speed times the step
duration. The mesh does not advance the plane or apply reactions to it.

Restitution ranges from 0 to 1. The predicted closing speed relative to
the plane times restitution must strictly exceed `bounceThreshold`
(default 0.1 m/s) to trigger a bounce. Otherwise the recovery settings
apply. The friction cone can change the final normal impulse during slip.

### Projecting structural nodes against finite triangles

Use `stepProjectedTriangles` for a spherical node against a fixed
triangle. The free node below has a contact radius of 0.125 m. As it
passes the right edge, the normal turns toward the node center.

```js
const obstacle = {
    node: 1, vertices: [[1 / 32, -1, 0], [1 / 32, 1, 0], [-1, 0, 0]],
    radius: 1 / 8, friction: 0.25,
};
const [force] = mesh.stepProjectedTriangles(1 / 128, [], [obstacle], {
    stabilization: 0.75, maxRecoverySpeed: 1 / 256, maxIterations: 4,
});
```

Rust accepts a slice of `fea::NodeTriangle` values in
`Mesh::step_projected_triangles(dt, method, links, triangles, settings)`.
Use three noncollinear world vertices, a positive radius and nonnegative
friction. Both sides can contact. At zero center distance the winding
determines the normal. Detection uses the nearest face, edge or vertex
at the start of the step. Each supplied pair contributes a separate
constraint if touching or overlapping. Shared features are not merged.
Results list link forces first and then one force on the node for each
triangle, with zero for a miss. The triangles have no motion or restitution.

### Contact with a deforming structural face

Use `stepProjectedFaces` when the three corners are nodes in the same
structural mesh. For example, a spherical node 0 can press on a face
formed by nodes 1, 2 and 3.

```js
const pair = { node: 0, face: [1, 2, 3], radius: 1 / 8, friction: 0.5 };
const [tipForce] = mesh.stepProjectedFaces(1 / 128, [], [pair], {
    stabilization: 0.75, maxRecoverySpeed: 1 / 256, maxIterations: 4,
});
```

Use `Mesh::step_projected_faces` with `fea::NodeFace` in Rust. Supply
candidate pairs every step, using four distinct node IDs per pair.
The spherical node must be free. Each face node may be free or fixed.
The solver uses the incoming face shape to find the contact point and
its barycentric coordinates. Those weights determine how much of the
opposite contact force acts on each corner. The moving corners also
contribute to relative velocity and effective mass. The returned array
lists link reactions followed by forces on the spherical nodes.

Use a positive radius and a nondegenerate triangle. Faces with twice
their area below 10⁻¹⁰ m² are rejected. Contacts are two-sided.
Explicit pairs are evaluated independently.

For rebound, pass `{ ...pair, restitution: 0.5, bounceThreshold: 1 / 256 }`
to `stepProjectedFaces` in the pairs array. In Rust, wrap each pair in
`fea::FaceContact` and use `Mesh::step_projected_face_impacts`. Restitution
ranges from 0 (default) to 1. Bounce requires an outgoing relative normal
speed strictly above the nonnegative threshold (default 0.1 m/s).
The solver evaluates the face velocity at the original contact point
using the predicted corner positions and velocities.

To select contacts automatically, supply the probing node IDs and the
triangle connectivity. Repeat the query before each step as the mesh
moves. The query leaves the mesh and its clock unchanged.

```js
const hits = mesh.nodeFaceContacts([0], [[1, 2, 3], [2, 1, 4]], 1 / 8, 0.5);
const forces = mesh.stepProjectedFaces(1 / 128, [], hits);
```

Rust exposes `Mesh::node_face_contacts(&nodes, &faces, radius, friction)`.
Both APIs return touching or overlapping pairs in the supplied node order,
then face order. Each probe must be free and unique. Faces must be unique
even under reversed winding. A probe skips faces that contain its own ID.

A shared edge or vertex produces one pair when all eligible incident faces
select it. The first face in input order owns that pair. If a neighboring
face selects a closer feature, the query drops the redundant boundary
contact. Connectivity uses node IDs, so coincident but separately indexed
corners stay independent. Wasm accepts up to 100,000 probes and 100,000
faces, at most 10 million combinations and 33,333 returned pairs.

### Contact between deforming edges

Use `Mesh::step_projected_edges` with `fea::EdgePair` in Rust or supply
the same fields to `stepProjectedEdges` in JavaScript.

```js
const edges = { first: [0, 1], second: [2, 3], radius: 1 / 8, friction: 0.5 };
const [force] = mesh.stepProjectedEdges(1 / 128, [], [edges]);
```

Each pair needs four distinct nodes. Use the sum of the two sweep
radii for `radius`. Resupply the pairs each step. After any link forces,
the result contains the total world force on each first edge. The second
edge receives the opposite force. Each edge divides its load between
its endpoints according to the closest point along the segment.

Each pair contributes at most one contact. Restitution defaults to zero.
For rebound, pass `{ ...edges, restitution: 0.5, bounceThreshold: 1 / 256 }`
as an edge record in `stepProjectedEdges` or `stepProjectedMixed`. In Rust
use `fea::EdgeContact` with `Mesh::step_projected_edge_impacts` or
`Mesh::step_projected_mixed_impacts`. Convert a selected pair with
`EdgeContact::from` for the defaults.

Restitution ranges from 0 to 1. The outgoing relative normal speed must
exceed the threshold (default 0.1 m/s). A single `radius` splits the total
equally between segments. For different segment thicknesses, supply
`radii` in the order of the two edges.

```js
const contact = {
    first: [0, 1], second: [2, 3], radii: [1 / 32, 3 / 32],
    friction: 0.5, restitution: 0.5, bounceThreshold: 1 / 256,
};
const [upperForce] = mesh.stepProjectedEdges(1 / 128, [], [contact]);
```

Each record accepts exactly one of `radius` and `radii`. Both radii must
be nonnegative and their sum must be positive and finite. In Rust use
`fea::SweptEdgeContact` with `Mesh::step_projected_swept_edges` or
`Mesh::step_projected_swept_mixed`. For automatic selection, use
`Mesh::swept_edge_contacts` or `mesh.sweptEdgeContacts` as shown below. The sum determines contact activation. The solver uses each
radius to locate its surface point and projects both points onto the
predicted lines to measure relative speed.
A collapsed predicted segment rejects an active rebound step.

For parallel overlaps the first eligible point along the first edge
wins. Zero-length edges, coincident closest points and contacts with
no movable endpoint carrying weight reject the step. Avoid duplicate
pairs or adjacent edges sharing the same contact.

To find contacts within an edge list, call `Mesh::edge_contacts` in
Rust or `edgeContacts` in JavaScript before each step.

```js
const hits = mesh.edgeContacts([[0, 1], [1, 2], [3, 4]], 1 / 8, 0.5);
const reactions = mesh.stepProjectedEdges(1 / 128, [], hits);
```

Supply each undirected edge once. The query leaves the mesh unchanged.
It returns touching and overlapping pairs in input order, skipping pairs
that share a node and contacts whose participating endpoints are fixed.
At a shared vertex, an eligible neighboring edge pointing toward the
other contact point suppresses the vertex contact. The earliest pair
owns a repeated contact at the same feature. WebAssembly accepts up to
10 million possible pairs before filtering and 33,333 returned pairs.

For edges of different thickness, pass one nonnegative radius per edge.
The returned pairs include both radii in segment order.

```js
const edges = [[0, 1], [2, 3], [4, 5]];
const hits = mesh.sweptEdgeContacts(edges, [1 / 32, 3 / 32, 0], 0.5);
const reactions = mesh.stepProjectedEdges(1 / 128, [], hits);
```

Two zero-radius edges are skipped. A zero-radius edge can still contact
one with positive radius. At a shared endpoint the largest combined
radius wins, then the earliest pair in input order. A thinner neighboring
segment cannot suppress a thicker endpoint just by pointing toward the
opposite segment. Selected pairs default to zero restitution.

### Solving face and edge contacts together

When a spherical node also belongs to a contacting edge, query both
sets on the same configuration and advance time once. For example,
node 0 can press on a triangle while its segment crosses a second edge.

```js
const { faces, edges } = mesh.mixedContacts(
    [0], [[1, 2, 3]], [[0, 4], [5, 6]], 1 / 8, 0.5,
);
const forces = mesh.stepProjectedMixed(1 / 128, [], faces, edges);
const faceForces = forces.slice(0, faces.length);
const edgeForces = forces.slice(faces.length);
```

In Rust use `Mesh::step_projected_mixed` with slices of `fea::FaceContact`
and `fea::EdgePair`. Convert selected node-face pairs with
`fea::FaceContact::from` for zero restitution. Each solver sweep processes
links, faces and edges in that order. The output follows the same order,
including zero forces for separated pairs. An invalid pair rejects the
entire step.

Use `Mesh::mixed_contacts` or `mesh.mixedContacts` when the node radius
and combined edge radius are equal and friction is shared. The query
returns separate face and edge lists. If an edge endpoint and a spherical
node describe the same contact with a triangle boundary, the node-face
pair owns it. When two probes select each other as vertices, the earlier
probe owns the contact. Matching uses node IDs, so nearby interior
contacts remain distinct. WebAssembly counts both searches toward the
same 10 million candidate and 33,333 output limits.

For separate face and edge settings use `Mesh::mixed_contacts_with` with
two `fea::ContactSettings` values, or call `mixedContactsWith` in JavaScript.

```js
const contacts = mesh.mixedContactsWith(
    [0], [[1, 2, 3]], [[0, 4], [5, 6]],
    { radius: 1 / 8, friction: 0.5 },
    { radius: 1 / 8 + 1 / 1024, friction: 0 },
);
mesh.stepProjectedMixed(1 / 128, [], contacts.faces, contacts.edges);
```

The first radius is the spherical node radius. The second is the sum of
the edge sweep radii. At the same boundary feature the larger radius
gives the deeper penetration, so its pair supplies the contact and
friction. Equal radii give priority to the face. The solver still handles
faces before edges. For individual segment radii, use
`Mesh::swept_mixed_contacts` or `mesh.sweptMixedContacts`.

```js
const hits = mesh.sweptMixedContacts(
    [0], [[1, 2, 3]], [[0, 4], [5, 6]], [1 / 32, 3 / 32],
    { radius: 1 / 8, friction: 0.5 }, 0.25,
);
mesh.stepProjectedMixed(1 / 128, [], hits.faces, hits.edges);
```

In Rust, convert the returned node-face pairs with `FaceContact::from`
and pass them alongside the selected edges to `step_projected_swept_mixed`.
Each edge pair competes with faces using its own sum of radii. The same
depth and tie rules apply.

### Contact between two structural triangle surfaces

Use `Mesh::surface_pair_contacts` or `mesh.surfacePairContacts` when
both surfaces use nodes of one structural mesh. Supply two lists of
triangle triples with disjoint node IDs, one sweep radius for each
surface and a friction coefficient. Repeat before each time step.

```js
const upper = [[0, 1, 2]];
const lower = [[3, 4, 5]];
const { faces, edges } = mesh.surfacePairContacts(
    upper, lower, [1 / 16, 1 / 16], 0.5,
);
const forces = mesh.stepProjectedMixed(1 / 128, [], faces, edges);
```

The query tests free vertices of each surface against the other
surface. Fixed vertices can support faces and edges. Edges are
extracted once in first occurrence order. An interior crossing
qualifies when every incident triangle on both edges slopes away
from the opposing edge. Vertex contacts take precedence at endpoints.
The query excludes within-surface pairs. Either radius may be zero,
and their sum must be positive and finite.

The result uses the same format as `sweptMixedContacts`. Face forces
act on the probing node. Edge forces act on the first surface. The
query uses the current geometry and does not detect tunnelling between
steps. WebAssembly accepts at most 100,000 triangles per surface,
666,666 possible triangle pairs and 33,333 returned contacts.

### Smooth contact between deforming triangles

Recompute witnesses on the incoming mesh before each linearized implicit
Euler step. For example, with two disjoint lists of triangle node IDs:

```js
const hits = mesh.bulletSurfaceContacts(upper, lower, [1 / 16, 1 / 16], 0.5);
const forces = mesh.stepSmcContacts(1 / 128, hits, {
    kn: 1024, kt: 512, gn: 0, gt: 0, adhesion: 0,
});
```

Rust uses `mesh.step_smc_contacts(dt, &hits, material)?` with
`physics::SmcMaterial` and zero `adhesion_dmt`. This path uses explicit
Hooke stiffness coefficients (N/m), damping rates (1/s), constant
adhesion (N, default zero in JavaScript) and one step of tangential
displacement. The friction coefficient comes from each hit. As in
Chrono, each triangle proxy has a contact mass of 1 kg for damping.
The structural solve retains actual nodal masses.

Each result is a world force in newtons on the second triangle.
Nonnegative gaps produce zero force. The solver interpolates speeds at
both witnesses and distributes equal and opposite forces using each
triangle's barycentric weights. Fixed corners contribute their retained
speeds and absorb their share without redistributing it to free corners.
Forces apply only to this step. Existing node loads persist. Empty hit
lists advance the ordinary Chrono implicit step.

For independent surface properties and a choice of contact law, use
`stepSmcPair` with the hits from the same incoming mesh. Choose one step
method per timestep.

```js
const surfaces = [
    { restitution: 0.5, elasticity: { young: 8192, poisson: 0.25 } },
    { restitution: 0.75, elasticity: { young: 16384, poisson: 0.375 } },
];
const reactions = mesh.stepSmcPair(1 / 128, hits, { model: "hertz" }, surfaces);
```

In Rust pass `physics::Smc` and two `truss::SmcSurface` records to
`mesh.step_smc_pair(dt, &hits, settings, surfaces)?`. The surfaces must
follow the order of the triangle lists used to query contacts. Each
hit supplies the combined friction coefficient. Both APIs return forces
on the second triangle of each hit.

The default uses material-based Hertz contact. Set `useMaterialProperties`
to false to use each surface's `coefficients` with `kn`, `kt`, `gn` and `gt`.
Models are `"hertz"`, `"hooke"`, `"plainCoulomb"` and `"flores"`. Set
`adhesion: "dmt"` in the settings to use `coefficients.adhesionDmt`
(N/√m). Otherwise the constant attraction uses `coefficients.adhesion`
(N). As in this C++ version, Flores follows Hooke and Perko follows
constant adhesion. The default effective radius is 0.1 m, independent
of the sweep radii. Override it with `effectiveRadius` in metres.
Turning off `oneStep` suppresses tangential displacement while retaining
damping. Plain Coulomb uses its own velocity law.

To include node pairs and face attachments in the same step, use
`mesh.stepSmcLinked(dt, hits, settings, surfaces, links, faces)` or
`mesh.step_smc_linked(dt, &hits, settings, surfaces, &links, &faces)?`
in Rust. Pass the same pairs as `stepChronoLinks` and the same face
records as `stepChronoFaces`. Any of the three lists can be empty.
Recompute contacts and resupply the constraints before each step.

The solver evaluates contact forces on the incoming triangles, then
solves the mesh velocities and both sets of bilateral reactions together.
The result has three arrays in input order. `contacts` acts on second
triangles, `links` on first endpoints and `faces` on attached nodes.
All are world forces in newtons. Dependent constraints or a failed solve
leave the time, nodes and persistent loads unchanged.

### Bullet contact points on deformable triangles

For two disjoint sets of XYZ nodes, recompute the contacts before each step.

```js
const contacts = mesh.bulletSurfaceContacts(
    upper, lower, [1 / 16, 1 / 16], 0.5,
);
const reactions = mesh.stepProjectedMeshContacts(1 / 128, [], contacts);
```

The Rust equivalents are `Mesh::bullet_surface_contacts` and
`Mesh::step_projected_mesh_contacts`. The Rust implementation uses
Bullet's scalar precision for contact geometry and requires no Bullet
library. With zero envelope, exact tangency produces no contact.
A penetrating contact can round to zero distance and still carry load.
Keep these records when stepping. At least one sweep radius must be positive.

Each record contains two node triples (`first`, `second`), swept world
points (`pointA`, `pointB`), a unit `normal` directed from first to second,
signed `distance` and `friction`. The solver projects each point onto its
own triangle and distributes the impulse using all six barycentric weights.
Link reactions come first, followed by the force on each second triangle.
Restitution defaults to zero. To enable rebound, set the coefficient
and minimum rebound speed on each contact before stepping.

```js
const impacts = mesh.bulletSurfaceContacts(upper, lower, [1 / 16, 1 / 16], 0.5)
    .map(hit => ({ ...hit, restitution: 0.75, bounceThreshold: 1 / 128 }));
mesh.stepProjectedMeshContacts(1 / 128, [], impacts);
```

In Rust, wrap each record in `fea::TriangleImpact` and call
`Mesh::step_projected_mesh_impacts`. Converting with
`TriangleImpact::from(contact)` sets restitution to zero and
`bounce_threshold` to 0.1 m/s. The coefficient must be in [0, 1].
The rebound speed must exceed the nonnegative threshold and cover
more than the signed gap over one time step. Otherwise the solver
uses the usual gap stabilization.

To detect approaching surfaces before they touch, pass two nonnegative
envelopes in metres after friction. Omitted envelopes default to zero.

```js
const nearby = mesh.bulletSurfaceContacts(
    upper, lower, [1 / 16, 1 / 16], 0.5, [1 / 256, 1 / 128],
);
mesh.stepProjectedMeshContacts(1 / 128, [], nearby);
```

The Rust equivalent is
`mesh.bullet_surface_contacts_with_envelopes(&upper, &lower, radii, envelopes, friction)`.
For self-contact use `mesh.bulletSelfContacts(faces, radius, friction, envelope)`
or `mesh.bullet_self_contacts_with_envelope(&faces, radius, envelope, friction)`.

Reported points lie on the physical swept surfaces. A positive distance
means separation. Keep these contacts in the projected step because a
closing pair can carry load before penetration. The query samples the
current configuration and can miss motion beyond the envelope in one step.

Adjacent triangles on one side may share nodes. For example, a lower
patch `[[3, 4, 5], [4, 6, 5]]` receives contributions from both faces
at nodes 4 and 5. Query the patch together and pass all returned
contacts to one step. Stepping each face separately advances time twice
and prevents the solver from coupling the reactions.

For self-contact, pass one list of faces and a common positive sweep
radius to `Mesh::bullet_self_contacts` or its JavaScript equivalent.

```js
const selfHits = mesh.bulletSelfContacts([...upper, ...lower], 1 / 16, 0.5);
mesh.stepProjectedMeshContacts(1 / 128, [], selfHits);
```

The query reconstructs Bullet's initial contact order from the current
geometry. Keep the returned sequence when stepping. Motion that changes
the tree topology can yield a different order from a persistent C++ world.

Each unordered pair is considered once, with the earlier face first.
Faces sharing even one node ID are excluded. Distinct nodes at the same
position remain separate. Pass the entire contact list to the solver in
the returned order so that contacts sharing nodes interact in each
solver iteration. WebAssembly accepts up to 1,155 faces for self-contact
and 33,333 returned contacts.

### Measuring the reaction on a fixed support

Use fixed mesh nodes for a stationary triangular support. In this example
the floor is the first surface and the deforming patch is the second.
The two results contain world forces in N and torques in N·m about the
same world point.

```js
const hits = mesh.bulletSurfaceContacts(floor, patch, [3 / 32, 1 / 32], 0.5);
const reactions = mesh.stepProjectedMeshContacts(dt, links, hits);
const [support, moving] = mesh.triangleReactions(
    hits, reactions.slice(links.length), [0, 0, 0],
);
```

In Rust, `fea::triangle_reactions(&hits, &reactions[links.len()..], origin)`
returns one `(force, torque)` tuple per side. Pass one force on the
second triangle per contact, in the original order. The helper uses
the original swept points even after the nodes have moved. Forces
cancel across the pair. The moments can differ in magnitude when
tangential forces act at separated points. The helper reports loads
without advancing a rigid body.

### Coupling a freely moving rigid triangle to a deformable mesh

Use `Mesh::step_rigid_triangle` in Rust or `stepRigidTriangle` in
JavaScript to advance both the mesh and one rigid triangle in the same
semi-implicit step. Pass the rigid sweep radius first. For a mesh with
a deformable face on nodes 0, 1 and 2, a movable support can be defined
as follows.

```js
let support = {
    vertices: [[-1, -1, 0], [2, -1, 0], [-1, 2, 0]],
    mass: 8,
    inertia: [2, 2, 2],
};
const result = mesh.stepRigidTriangle(
    1 / 128, support, [[0, 1, 2]], [3 / 32, 1 / 32], 0.5,
    { stabilization: 0.75, maxRecoverySpeed: 1 / 256, maxIterations: 4 },
);
support = result.body;
```

Vertices are in the body's local principal frame centered on its mass.
Inertia contains three positive principal moments in kg·m².
Position and velocity are world vectors. Rotation is the local-to-world
unit quaternion in w, x, y, z order. Angular velocity is local in rad/s.
The JavaScript defaults are the identity rotation and zero vectors.
Pass the returned body into the next step. Rust updates the supplied
`fea::RigidTriangle` in place. Failed steps preserve both states.

Each contact supplies the mesh face IDs, incoming rigid and deformable
points, normal toward the mesh, signed gap and force on the mesh.
To obtain the reported rigid load, use
`mesh.triangleReactions(result.contacts, result.contacts.map(h => h.force), support.position)[0]`.
Use the incoming center for the angular impulse. Mesh gravity applies
to both systems.

For earlier contact detection use `Mesh::step_rigid_triangle_with_envelopes`
or add `envelopes: [1 / 64, 1 / 128]` to the JavaScript options. These
nonnegative distances in metres expand the rigid and deformable searches
respectively. Both default to zero. A positive gap means the physical
surfaces are still separated.

Use `Mesh::step_rigid_triangle_impact` or set `restitution: 0.5` and
`bounceThreshold: 1 / 256` in the JavaScript options to enable rebound.
The coefficient ranges from 0 to 1 and defaults to 0. The threshold
defaults to 0.1 m/s. Rebound requires a speed above the threshold and a
signed gap smaller than the rebound speed times the step duration.
The solver includes the body's rotation when evaluating point velocity.

This step accepts no additional body loads or links. WebAssembly allows
up to 65,536 deformable faces. The coupled steps below share a solver
limit based on active contacts, described under rigid stacks.

### Several independently moving triangles

Use `Mesh::step_rigid_triangles` with a mutable slice of
`fea::RigidTriangle` and one `fea::RigidTriangleHistory::default()`
per simulation. JavaScript accepts the same triangle objects as
`stepRigidTriangle`. For a mesh with a face on nodes 0, 1 and 2, try
two separate supports with different masses and moments of inertia.

```js
let supports = [
    { vertices: [[-1, -1, 0], [1.125, -1, 0], [-1, 1.125, 0]],
      mass: 8, inertia: [2, 2, 2] },
    { vertices: [[1.125, -1, 0], [1.125, 1.125, 0], [-1, 1.125, 0]],
      mass: 12, inertia: [4, 4, 4] },
];
const step = mesh.stepRigidTriangles(
    1 / 128, supports, [[0, 1, 2]], [3 / 32, 1 / 32], 0.5,
    { envelopes: [1 / 64, 1 / 128], stabilization: 0.75,
      maxRecoverySpeed: 1 / 256, maxIterations: 4 },
);
supports = step.bodies;
```

The solver advances all bodies and nodes once. Rust returns
`(body_index, contact)` pairs. JavaScript includes `bodyIndex` on each
entry in `step.contacts`. Indices are zero-based. Keep body order stable
and reset history with `history.clear()` or `mesh.clearRigidHistory()`
when reassigning indices. A failed step preserves all participants and
the last successful contact history.

Use 1–256 bodies with one triangle each and shared contact settings.
Only contacts between the supports and the deformable mesh are solved.
For several faces on a single body, use the connected
mesh API below.

### Coupling a connected rigid mesh

Use `Mesh::step_rigid_mesh` with `fea::RigidMesh` or JavaScript
`stepRigidMesh` for multiple triangles on one moving body. Reuse vertex
indices on shared edges. Each triangle must be nondegenerate and unique
even when the winding is reversed. The mass and principal moments describe
the whole body.

```js
let plate = {
    vertices: [[-1, -1, 0], [1.125, -1, 0], [-1, 1.125, 0], [1.125, 1.125, 0]],
    faces: [[0, 1, 2], [1, 3, 2]],
    mass: 8,
    inertia: [2, 2, 2],
};
const step = mesh.stepRigidMesh(
    1 / 128, plate, [[0, 1, 2]], [3 / 32, 1 / 32], 0.5,
    { envelopes: [1 / 64, 1 / 128], stabilization: 0.75,
      maxRecoverySpeed: 1 / 256, maxIterations: 4 },
);
plate = step.body;
```

Each contact identifies the zero-based rigid face index (`rigid_face`
in Rust or `rigidFace` in JavaScript) and the deformable node triple
(`face`). The solver applies all contact impulses to one rigid body.
The same envelope, friction and restitution settings apply to every face.
This method recomputes contacts each step. Bullet can retain unloaded
contact points after separation, so reported contact counts may differ.
The Wasm solver limit applies to the resulting contacts.

To keep compound contact points through separation, replace
`stepRigidMesh` with `stepRigidMeshTracked` on every step, including steps
with no contacts. JavaScript keeps one rigid history per mesh. Call
`mesh.clearRigidHistory()` before switching bodies or restarting.
`mesh.reset()` also clears it. In Rust, create a separate
`fea::RigidHistory::default()` per pair and pass it by mutable reference
as the last argument of `Mesh::step_rigid_mesh_tracked`. Use
`history.clear()` to restart.

Changing the rigid vertices, either face list, the radii or the envelopes
starts a new history on the next successful tracked step. Failed steps
leave both participants and the previous history intact. The stateless
methods leave the stored history untouched. Retained contacts can have
a positive gap beyond the combined envelopes and carry zero force.
When several deformable faces touch one rigid mesh, the tracked step
preserves Bullet's shared contact order across steps. A returning face
can be processed after a face that stayed in contact. Use the returned
face IDs to associate loads with triangles, as the array order can change.

### Several independently moving rigid meshes

Use `Mesh::step_rigid_meshes` with a mutable slice of `fea::RigidMesh`
and one `fea::RigidTriangleHistory` for the batch. JavaScript accepts
an array of the indexed bodies shown above. For example, starting from
the initial plate geometry, give the second plate its own mass and spin
and split it along the opposite diagonal.

```js
let plates = [
    plate,
    { ...plate, mass: 12, inertia: [4, 4, 4],
      vertices: plate.vertices.map(([x, y, z]) => [x, y - 1 / 8, z]),
      faces: [[0, 1, 3], [0, 3, 2]], angularVelocity: [0, 0, 0.1] },
];
const result = mesh.stepRigidMeshes(
    1 / 128, plates, [[0, 1, 2]], [3 / 32, 1 / 32], 0.5,
    { envelopes: [1 / 64, 1 / 128] },
);
plates = result.bodies;
```

For each JavaScript contact, `plates[hit.bodyIndex].faces[hit.rigidFace]`
identifies the rigid triangle and `hit.face` identifies the deformable
nodes. Rust returns the body index alongside each `RigidContact`.
Keep the same body order between steps and clear history when changing
identities. A change to local geometry, either face list, radii or
envelopes starts fresh contact tracking.

Each of the 1–256 bodies can have one or more triangles. The batch
accepts up to 65,536 rigid vertices and 65,536 rigid faces in total.
All bodies share
contact settings. Rigid bodies exclude one another.
The default batch method skips self-contact.

Use `Mesh::step_rigid_meshes_with_self_contact` or
`mesh.stepRigidMeshesWithSelfContact` with the same arguments to
include contacts between deformable faces in the same velocity solve.
Rust returns `fea::MultipleContacts` with body-indexed `rigid` entries and
an `internal` list. JavaScript returns `{ bodies, contacts, selfContacts }`.
Internal contacts follow the same force convention and count toward
the same Wasm solver budget described below.

### Solving rigid contact and self-contact together

Use `Mesh::step_rigid_mesh_with_self_contact` or
`mesh.stepRigidMeshWithSelfContact` with the same arguments as the tracked
rigid step. This advances the mesh and rigid body once. The solver mixes
both kinds of constraints in Bullet dispatcher order. Pairs that share
a node are excluded from self-contact. Both sides of an internal contact
use the deformable radius and envelope. A zero deformable radius disables
self-contact. Friction and restitution apply to both kinds of contact.

In Rust, `CoupledContacts::rigid` contains rigid contact records and
`internal` contains pairs of a triangle contact and a force. JavaScript
returns `{ body, contacts, selfContacts }`. Each internal force acts on
the second face, with an equal and opposite force on the first. Use
only the rigid records to calculate the load on the rigid body.
Internal and rigid contacts share one Wasm solver budget.

### Separate rigid and deformable materials

Use `Mesh::step_rigid_mesh_with_materials` in Rust with two
`fea::SurfaceMaterial` values, rigid first. In JavaScript, pass two
material objects in place of the shared friction argument.

```js
const materials = [
    { friction: 0.05, restitution: 0.1 },
    { friction: 0.35, restitution: 0.4 },
];
const result = mesh.stepRigidMeshWithMaterials(
    1 / 128, plate, [[0, 1, 2], [3, 4, 5]], [3 / 32, 1 / 32], materials,
    { envelopes: [1 / 64, 1 / 128], bounceThreshold: 1 / 256 },
);
plate = result.body;
```

Both coefficients are required. Friction must be nonnegative and finite
in single precision. Restitution must lie in [0, 1]. Following Chrono's
default NSC material composition, the solver stores each coefficient
in single precision and takes the minimum of each pair independently.
Here the rigid interface uses 0.05 friction and 0.1 restitution, while
self-contact uses the deformable values of 0.35 and 0.4. The bounce
threshold applies to both. Return values and history handling are the
same as for `stepRigidMeshWithSelfContact`.

For several rigid meshes, use `Mesh::step_rigid_meshes_with_materials`
with a slice of materials or `mesh.stepRigidMeshesWithMaterials` with an
array. Provide one entry per body in registration order, then the material
for all deformable faces. For example, with two plates and six nodes:

```js
const surfaces = [
    { friction: 0.05, restitution: 0.6 },
    { friction: 0.5, restitution: 0.25 },
    { friction: 0.35, restitution: 0.4 },
];
const step = mesh.stepRigidMeshesWithMaterials(
    1 / 128, plates, [[0, 1, 2], [3, 4, 5]], [3 / 32, 1 / 32], surfaces,
    { envelopes: [1 / 64, 1 / 128], bounceThreshold: 1 / 256 },
);
plates = step.bodies;
```

The first plate uses friction 0.05 and restitution 0.4 against the
deformable surface. The second uses 0.35 and 0.25. Self-contact uses
0.35 and 0.4. The result includes both `contacts` and `selfContacts`.
The plates exclude each other.

### Rigid meshes carrying a deformable surface

Use `Mesh::step_rigid_stack` or `mesh.stepRigidStack` to include collisions
between rigid bodies in the deformable solve. The arguments match
`stepRigidMeshesWithMaterials`. Supply 1–256 indexed bodies, each with
one or more triangular faces. Keep the same body and face order across
steps to preserve contact history. Changing a mesh’s local vertices or
face list starts a fresh collision pass. The first radius and envelope
apply to all rigid bodies.
The second radius and envelope apply to the deformable faces. Provide
one material per body in registration order and the deformable material
last. Each rigid pair uses the smaller friction and restitution of its
own two materials, independently of the deformable material.

With one rigid body, `pairs` is empty. The surface still collides with
the body and can contact itself. Use a one-element array of bodies
and a one-element array of motion flags to drive a single plate. For
example, the following call assumes the mesh already contains two
deformable triangles and `plate` is an indexed rigid body.

```js
const faces = [[0, 1, 2], [3, 4, 5]];
const margins = [[3 / 32, 1 / 64], [1 / 32, 1 / 128], [1 / 32, 1 / 128]];
const materials = [0.4, 0.3, 0.2].map(friction => ({ friction, restitution: 0 }));
const step = mesh.stepRigidStackKinematic(
    1 / 128, [{ ...plate, velocity: [0, 0, 1 / 8] }], faces, margins,
    materials, [[0, 0x7fff], [1, 0x7fff], [2, 0x7fff]], [true],
);
plate = step.bodies[0];
```

For all coupled rigid and deformable steps, WebAssembly allows up to
100,000 solver rows and 100,000,000 rows multiplied by the configured
maximum iteration count. Each active contact uses three rows. A rigid
pair with active rolling or spinning resistance uses six per contact.
At 1,000 iterations this allows 33,333 ordinary contacts or 16,666
contacts with resistance. Early convergence does not raise the limit.
Separated, filtered and fully fixed pairs consume no solver rows.
Geometry traversal and contact cache limits still apply.
A rejected step leaves the state unchanged.

Rust returns `StackContacts` with the usual `MultipleContacts` in
`surface` and the rigid pair records in `pairs`. JavaScript adds `pairs`
to the usual `{ bodies, contacts, selfContacts }` result. For each pair,
`bodies` and `faces` identify the two participants in registration order.
Each face index is local to its body. For example, in JavaScript,
`step.bodies[hit.bodies[1]].faces[hit.faces[1]]` identifies the triangle
on body B for a record from `step.pairs`.
The normal points from A to B. Apply the reported world force to B at
`pointB` and its negative to A at `pointA` when calculating net loads.
Both impulses are already included in the updated motion.

### Tying deformable nodes during a stack step

Use `Mesh::step_rigid_stack_linked` or `mesh.stepRigidStackLinked` with the
same arguments as the shared-radius stack step and a list of node pairs
immediately after the deformable faces.

```js
const step = mesh.stepRigidStackLinked(dt, bodies, faces, [[0, 6]], radii, materials, options);
const forceOnNodeZero = step.linkForces[0];
```

Each pair ties the XYZ positions of two distinct nodes. At least one
endpoint must be free. Supply the pairs on every step in solver order.
Each sweep processes the ties before contacts, so a finite number of
sweeps can leave a residual. Each tie uses three Wasm solver rows.
Rust returns `(StackContacts, Vec<Vec3>)`. JavaScript adds `linkForces` to
the stack result. The vectors give world forces in newtons on the first
endpoint of each pair, in input order. The second gets the opposite force.

### Different sweep radii and collision envelopes

Use `Mesh::step_rigid_stack_with_margins` in Rust or
`mesh.stepRigidStackWithMargins` in JavaScript when the bodies need
different collision settings. Pass one `[radius, envelope]` pair in
metres per body, then a final pair for the deformable surface, in
the same order as the materials.

```js
const margins = [
    [1 / 8, 1 / 128],   // lower plate
    [1 / 16, 1 / 64],   // upper plate
    [3 / 64, 1 / 256],  // deformable surface
];
const result = mesh.stepRigidStackWithMargins(
    1 / 128, plates, [[0, 1, 2]], margins, surfaces,
    { bounceThreshold: 1 / 256 },
);
plates = result.bodies;
```

The sweep radius gives each triangle physical thickness on both sides.
The envelope extends contact detection. The reported contact points and
distance exclude that extra padding. Omit `options.envelopes` with this
method. Each value must be nonnegative and finite in single precision.
Each rigid radius plus the deformable radius must be positive. Changing
any margin resets contact tracking on the next successful step.

### Filtering collisions in a stack

Use `Mesh::step_rigid_stack_filtered` or `mesh.stepRigidStackFiltered`
to control which bodies collide. Pass a filter for each body and a
final filter for all deformable faces after the materials. A filter is
a Rust tuple or JavaScript array containing a family number (0–14)
and a 15-bit mask. Bit k allows collisions with family k. Both masks
must allow the other family. A zero mask disables all contacts for that
participant while it continues moving.

For example, the lower plate can ignore the upper plate while both
remain eligible to contact the deformable surface.

```js
const filters = [
    [1, 0x7fff & ~(1 << 2)],
    [2, 0x7fff],
    [0, 0x7fff],
];
const filtered = mesh.stepRigidStackFiltered(
    1 / 128, plates, [[0, 1, 2]], margins, surfaces, filters,
);
plates = filtered.bodies;
```

Clear the bit for the deformable surface’s own family to suppress
self-contact. Changing a body’s filter clears its cached contacts on
the next successful step. Changing the shared skin filter does the
same for every skin face. Other contacts retain their history but can
move in the reporting order. The solver compares consecutive filter
arrays and applies changes in body order, then skin face order. All
`[0, 0x7fff]` entries give the default unfiltered behavior. Filtered pairs
consume no Wasm solver rows.

Use Rust `step_rigid_stack_face_filtered` or JavaScript
`stepRigidStackFaceFiltered` to assign different filters to individual
deformable triangles. Supply one filter per rigid body followed by one
per face in input order. Materials and margins still have a single
shared entry for the deformable surface. Switching between equivalent
shared and per-face filters preserves contact history.

In this two-plate example, only the second face excludes the upper
plate. The two faces can still collide with each other.

```js
const faceFilters = [
    [0, 0x7fff], [1, 0x7fff], // plates
    [0, 0x7fff], [2, 0x7ffd], // deformable triangles
];
const result = mesh.stepRigidStackFaceFiltered(
    1 / 128, plates, [[0, 1, 2], [3, 4, 5]], margins, surfaces, faceFilters,
);
plates = result.bodies;
```

For different friction or restitution on each face, use Rust
`step_rigid_stack_face_materials` or JavaScript `stepRigidStackFaceMaterials`.
Both the material and filter arrays list the rigid bodies first, then
each triangle in input order. The margin array still ends with one
shared entry for the deformable surface, even when it has no faces.

```js
const faceMaterials = [
    { friction: 0.35, restitution: 0.25 },
    { friction: 0.35, restitution: 0.25 },
    { friction: 0.05, restitution: 0.60 },
    { friction: 0.50, restitution: 0.10 },
];
const contacts = mesh.stepRigidStackFaceMaterials(
    1 / 128, plates, [[0, 1, 2], [3, 4, 5]], margins, faceMaterials,
    faceMaterials.map(() => [0, 0x7fff]),
);
plates = contacts.bodies;
```

Each pair uses the smaller friction and the smaller restitution
independently. For contact between the two deformable triangles above,
the first supplies friction 0.05 and the second supplies restitution 0.10.
The solver rounds each coefficient to single precision as Chrono does.

To vary the sweep radius and collision envelope by triangle, use Rust
`step_rigid_stack_face_margins` or JavaScript `stepRigidStackFaceMargins`.
All three arrays now list one entry per rigid body followed by one per
deformable face. With no faces, supply only the rigid entries.

```js
const faceMargins = [
    margins[0], margins[1],
    [3 / 128, 1 / 256], [5 / 128, 1 / 128],
];
const next = mesh.stepRigidStackFaceMargins(
    1 / 128, plates, [[0, 1, 2], [3, 4, 5]], faceMargins, faceMaterials,
    faceMaterials.map(() => [0, 0x7fff]),
);
plates = next.bodies;
```

Every rigid body and deformable face must have a positive combined
sweep, even if filtered out. Two unswept faces skip self-contact.
Changing a margin resets the stack’s contact history. Expanding one
shared margin into identical face entries preserves it.

For adjacent triangles, reuse node IDs along the seam. With
`[[0, 1, 2], [1, 3, 2]]`, the first triangle owns vertices 1 and 2 and
their shared edge. When either shared vertex contacts a rigid plate,
the first triangle supplies the deformable side’s material, sweep and
envelope. Vertex 3 uses the second triangle’s properties. Filtering
out the first triangle does not transfer ownership to the second.
Keep face order stable between steps and reorder each per-face array
with its triangles if you change the mesh.

Ownership applies to the feature being tested. A rigid vertex projecting
exactly onto the diagonal can still contact both target triangles.

### Fixed rigid supports in a coupled stack

Use Rust `Mesh::step_rigid_stack_fixed` or JavaScript `stepRigidStackFixed`
with one Boolean per rigid body after the per-face filters. For example,
start with two plates at rest and hold the first one fixed.

```js
const supported = mesh.stepRigidStackFixed(
    1 / 128, plates, [[0, 1, 2], [3, 4, 5]], faceMargins, faceMaterials,
    faceMaterials.map(() => [0, 0x7fff]), [true, false],
);
plates = supported.bodies;
```

Fixed bodies require the usual positive mass and principal moments
and zero linear and angular velocities. They retain their exact pose
under gravity and contact loads. Prescribed motion is unsupported.
The solver omits contacts between two fixed bodies and between a
fixed body and a triangle with no movable weight at the contact point.

Rigid pair forces act on the second body. For a fixed first body,
negate each pair force and use the first witness to compute the moment
about its center. For direct contact with the deformable surface,
negate the force reported on the surface to obtain the support reaction.

### Moving a rigid support at a prescribed velocity

Use Rust `Mesh::step_rigid_stack_kinematic` or JavaScript
`stepRigidStackKinematic` with the same arguments as the fixed-support
API. A true flag now holds the body’s world linear velocity and local
angular velocity constant for the step. A zero velocity in both fields
keeps that support stationary. False flags leave bodies dynamic.

```js
plates[0] = { ...plates[0], velocity: [0.125, 0, 0], angularVelocity: [0, 0, 0] };
const driven = mesh.stepRigidStackKinematic(
    1 / 128, plates, [[0, 1, 2], [3, 4, 5]], faceMargins, faceMaterials,
    faceMaterials.map(() => [0, 0x7fff]), [true, false],
);
plates = driven.bodies;
```

The first plate advances 1/1024 m along world X per step. The solver
uses the support’s velocity at each contact point for friction and
rebound. Gravity and reaction forces do not change its commanded speed.
Use the returned poses for the next call and change velocities between
steps to follow a piecewise constant command. Pairs of prescribed
bodies generate no reaction. Positive mass and inertia remain required.

To spin the support about its own Z axis instead, set `velocity` to
`[0, 0, 0]` and `angularVelocity` to `[0, 0, 0.125]`. The orientation
advances by 1/1024 rad per step. For an initially unrotated support,
a point 1 m along positive X from its center starts moving along
positive Y at 0.125 m/s. The opposite point moves along negative Y.
For a tilted support, rotate the local angular velocity into world
coordinates before computing the cross product with a world-space
contact arm. For friction and the normal constraint, use
the incoming pose. For restitution, use the same world contact point
relative to the predicted center. The distinction matters when the
support translates and rotates simultaneously.

#### Compliant mesh contacts

Use `stepRigidStackCompliant` with the same arguments as
`stepRigidStackKinematic`. Each material may add `normal` and `tangent`
compliances in m/N and a `damping` time in seconds. All three default
to zero. The example below assigns the same compliance to both plates
and all deformable faces.

```js
const compliant = faceMaterials.map(material => ({
    ...material, normal: 1 / 32768, tangent: 1 / 65536, damping: 1 / 64,
}));
const settled = mesh.stepRigidStackCompliant(
    1 / 128, plates, [[0, 1, 2], [3, 4, 5]], faceMargins, compliant,
    compliant.map(() => [0, 0x7fff]), [true, false],
);
plates = settled.bodies;
```

Rust `Mesh::step_rigid_stack_compliant` takes an additional
`&[SurfaceCompliance]` immediately after the materials, ordered by
body then deformable face. Use finite nonnegative coefficients that
fit in a Chrono float. The solver adds each pair of compliances and
uses the smaller damping time. When a contact settles with positive
normal compliance, Chrono writes the scaled normal and tangent terms
into a constraint slot. A fresh slot starts with zero terms.

**Changing materials during a run** can leave residual compliance.
A bounce or a zero normal compliance leaves the previous terms in the
slot. Slots follow callback order, so changing collision filters can
transfer those terms to another pair. Changing the time step alone
does not rescale retained terms. A shorter contact list drops unused
slots after a successful step. A failed step preserves them.

Call `history.clear()` in Rust or `mesh.clearRigidHistory()` in JavaScript
to discard both the slots and the collision proxy order. Changing the
rigid geometry, deformable face indices, or collision margins also
starts fresh. Switching between stack methods with the same geometry
and margins preserves the slots.

#### Cohesion in mesh contacts

Use `stepRigidStackCohesive` with the same arguments as
`stepRigidStackCompliant`. Each material accepts an optional
`cohesion` impulse in N·s, defaulting to zero. Rust
`Mesh::step_rigid_stack_cohesive` takes a slice of impulses immediately
after the compliance records, in the same body and face order.

The smaller impulse applies to each pair. Both sides must have
positive cohesion for the contact to resist separation. To model a
fixed tensile force limit, multiply it by the step duration. For
example, at 128 steps per second, a 32 N limit gives 0.25 N·s.

```js
const dt = 1 / 128;
const bonded = compliant.map(material => ({ ...material, cohesion: 32 * dt }));
const result = mesh.stepRigidStackCohesive(
    dt, plates, [[0, 1, 2], [3, 4, 5]], faceMargins, bonded,
    bonded.map(() => [0, 0x7fff]), [true, false],
);
plates = result.bodies;
```

Cohesion acts only on contacts reported by collision detection. For
pure normal separation, a demand above the limit releases the bond
for that solve. The solver evaluates contact again on the next step.

#### Rolling and spinning resistance in mesh stacks

Use `stepRigidStackResistance` with the same arguments as
`stepRigidStackCohesive`. Add `rolling` and `spinning` lengths in metres
to each material. The smaller length on the two contacting bodies
sets each torque limit relative to the normal force. The optional
`rollingCompliance` and `spinningCompliance` values in rad/(N·m) add
across the pair. All four fields default to zero.

```js
const surfaces = bonded.map(material => ({
    ...material, rolling: 1 / 32, spinning: 1 / 64,
}));
const resisted = mesh.stepRigidStackResistance(
    dt, plates, [[0, 1, 2], [3, 4, 5]], faceMargins, surfaces,
    surfaces.map(() => [0, 0x7fff]), [true, false],
);
plates = resisted.bodies;
```

Rust `Mesh::step_rigid_stack_resistance` takes a slice of
`SurfaceResistance` after the cohesion impulses. Include one entry
per body and deformable face. XYZ faces have no rotational degrees
of freedom, so only rigid pairs can apply a direct torque.

Each rigid pair reports `torque` in world coordinates on body B.
Body A receives the opposite torque. To get the total moment on B,
add the cross product of its contact arm and `force`. The earlier
JavaScript methods retain their original output format. Rust callers
constructing `RigidPairContact` literals must now supply `torque`.

Chrono processes pairs with either resistance length positive after
ordinary contacts. Both angular constraints are then active. A zero
rolling length clears the rolling torque. With rolling enabled and
zero spinning length, Chrono skips the spin limit and the spin row
can still transmit torque. Set both lengths to zero to disable the
angular rows entirely.

To tie XYZ nodes while using per-face materials, collision filters or
prescribed motion, use `Mesh::step_rigid_stack_resistance_linked` or
`mesh.stepRigidStackResistanceLinked`. Insert the node pairs immediately
after the deformable faces in the resistance call. You can leave rolling
and spinning at zero when you only need sliding contact.

```js
const tied = mesh.stepRigidStackResistanceLinked(
    dt, plates, [[0, 1, 2], [3, 4, 5]], [[0, 6]], faceMargins, surfaces,
    surfaces.map(() => [0, 0x7fff]), [true, false],
);
plates = tied.bodies;
const reaction = tied.linkForces[0]; // World force on node 0 from node 6
```

This example requires an additional node 6. As in the shared-radius
linked step, Rust returns the contacts and a vector of reaction forces.
Each sweep solves the links first, then sliding contacts and finally
rigid contacts with angular resistance. The three rows per link count
toward the same Wasm budget as the contact rows.

### Tracking contact order across frames

For a pair of deforming surfaces that separate and return, keep one
history per pair. Query once per collision pass, even when the surfaces
are far apart. Keep face IDs and their order stable.

```js
// Inside the simulation loop
const hits = mesh.trackedBulletSurfaceContacts(upper, lower, [1 / 32, 3 / 32], 0.5);
mesh.stepProjectedMeshContacts(1 / 128, [], hits);
```

JavaScript keeps one history per mesh. Call `mesh.clearBulletHistory()`
to begin a new sequence. The optional final argument is the same pair
of envelopes accepted by `bulletSurfaceContacts`. In Rust, keep a
`fea::BulletHistory::default()` and call
`history.surface_contacts(&mesh, &upper, &lower, radii, envelopes, friction)`.
Use `history.clear()` to reset.

Changing either face list, either radius or either envelope starts a new
sequence. Changing friction preserves the order. Failed queries leave
the previous history intact. A successful query advances the history
independently of any subsequent solver step. The cache holds up to
65,536 overlapping proxy pairs, including pairs within each surface
that affect the order but do not produce cross-surface contacts.

### Solids, heat transfer and beams

All factories accept the same Wasm bytes or compiled module as `createSystem`. Node and element IDs start at zero. The linear mesh and heat solvers use four distinct, noncoplanar nodes per tetrahedron.

- A structural mesh can mix bars and tetrahedra. Call `mesh.addTetra([a,b,c,d], { density, young, poisson })` and read `mesh.stress(id)` in xx, yy, zz, xy, yz, xz order in Pa. Solid IDs are independent of bar IDs. The assembled model assumes small displacements. Rust also provides `Tetra::corotated` for evaluating a single element under large rotations.
- `await createThermalMesh(source)` creates an independent heat model. Use `addNode(position, temperature, fixed)`, `addTetra(ids, { conductivity, density, specificHeat })` and `setPower(node, watts)`. Call `step(seconds)` for backward Euler or `solveSteady()` with at least one fixed temperature per connected component. Read `temperature(node)` and `heatFlux(element)` in W/m². Fixed temperatures are prescribed throughout the solve.
- For repeated backward Euler steps, use `stepDirect(seconds)` or Rust's `ThermalMesh::step_direct`. The first call factors the thermal matrix using sparse LU with a limit of 1,000,000 stored entries. Later calls reuse those factors while the mesh and step size stay unchanged, even when nodal power changes. Adding nodes or elements invalidates the cache. The existing `step` method uses conjugate gradient.
- `await solveFrame(source, nodes, beams)` solves a static 3D Euler–Bernoulli frame. Each node supplies `position` and optional `fixed`, `force`, `torque`. Each beam supplies endpoint IDs `a`, `b`, an `up` vector defining local Y, and axial, torsional and bending rigidities `ea`, `gj`, `eiy`, `eiz`. The result contains translation in metres and small rotation in radians per node. Fully clamp enough nodes to remove rigid modes.

### Import meshes and export simulation results

Run `node compression.mjs > compression.vtk` in the standalone package. This loads the bundled TetGen beam, clamps the base, applies 1,000 Pa on the opposite end and solves a linear static compression test with zero Poisson ratio. Open the result in ParaView and use Warp By Vector with the displacement field to show the deformation. The grid stores reference coordinates, displacement in metres and the Y component of applied nodal force in newtons.

```js
import { parseMesh } from "./chrono.mjs";
const grid = await parseMesh(source, "tetgen", nodeText, elementText);
const top = grid.boundary().filter(face => face.every(i => grid.points[i][1] === 1));
const forces = grid.pressureLoad(top, 1000);
const vtk = grid.vtk({ scalar: { name: "load_y_N", values: forces.map(v => v[1]) } });
```

- Pass file contents as text. The result contains `points`, `tetrahedra`, `triangles` and a `sets` Map of named node lists. These are copies. Methods use the mesh as imported. IDs are zero-based in input order after removing unused points. Use consistent units and supply materials and supports separately.
- `"tetgen"` accepts 3D .node and four-node .ele tables with sparse labels. Nonzero boundary markers produce node sets such as `marker_1`.
- `"abaqus"` accepts a single .inp part with C3D4 or DC3D4 tetrahedra. C3D10 and DC3D10 elements are linearized using their four corners. Midside-only points are removed from sets. Node labels must precede references. Set names are uppercase. Assembly transforms and multiple parts are unsupported.
- `"medit"` accepts ASCII .mesh files with vertices, edges, triangles, quadrilaterals or tetrahedra. Quads split into triangles. Labels produce node sets such as `edge:3`. Two-dimensional coordinates use Z = 0.
- `boundary()` extracts outward-facing triangles of a tetrahedral volume and checks manifold connectivity. It does not detect intersections between unrelated cells. For shells use `triangles` directly. Positive `pressureLoad(faces, pressure)` acts opposite the winding normal and returns one XYZ force per point.
- `vtk({ displacement, scalar })` returns an ASCII VTK unstructured grid. Both fields are optional. Provide one displacement vector and one scalar value per point when enabled. Scalar names accept ASCII letters, digits, underscores, periods and hyphens. Node sets are omitted.
- Rust callers use `mesh_io::MeshData` with `tetgen`, `abaqus`, `medit`, `boundary`, `pressure_load` and `vtk`. The native mesh loader and Wasm wrapper use the same parsers.

### Harmonic analysis of imported solids

Run `node beam-harmonic.mjs > beam-harmonic.vtk` to drive the 208-point TetGen beam at 4 Hz. The example checks uniform compression at zero frequency and compares mean input power with Rayleigh damping losses at 4 Hz. The VTK file contains the in-phase displacement and the norm of each complex displacement vector in metres.

Using the beam grid and pressure forces above, clamp the base and solve for motion under a cosine load.

```js
const fixed = grid.points.flatMap((p, i) => p[1] === 0 ? [i] : []);
const { real, imaginary } = grid.solveHarmonic({
    young: 1e6, poisson: 0, density: 1000, fixed, loads: forces,
    frequency: 4, alpha: 1.5, beta: 0.001,
});
```

- Use either four-node or ten-node tetrahedra with a single isotropic material. The solver assembles reference stiffness and consistent mass from local element matrices. Supply at least one fixed point and leave at least one free. For static equilibrium, constrain all rigid modes on each component.
- Supply one XYZ force per point in newtons. Optional `imaginaryLoads` follows the same layout. At time t the force is `loads cos(ωt) − imaginaryLoads sin(ωt)` with ω = 2π times frequency in Hz. Both displacement arrays use this convention and include zeros at clamped points. Loads on clamps have no effect.
- Each JavaScript call factors the system once. Wasm permits 50,000 free coordinates. The `maxEntries` default and maximum of 1,000,000 bounds both the number of distinct assembled matrix positions and the number of real LU entries including fill. The solver orders free points along the axis with the largest span to reduce fill for elongated solids. Large meshes can exhaust this budget before reaching the coordinate limit.
- In Rust, call `MeshData::factor_harmonic` with a boolean clamp mask and `mesh_io::HarmonicOptions`. Reuse the resulting `HarmonicFactor` for `solve` and `solve_adjoint` with different nodal loads at the same frequency.

### Ten-node solids

Run `node quadratic.mjs > quadratic.vtk` from the package to compare dense and sparse compression results on six ten-node tetrahedra. The unit cube is clamped at Z = 0 and loaded at Z = 1. A pressure of 1,000 Pa with Young’s modulus 1 MPa and zero Poisson ratio gives 1 mm of shortening. The example checks displacements and stresses and exports VTK quadratic tetrahedra (cell type 24).

```js
const grid = await parseMesh(source, "abaqus10", input);
const top = new Set(grid.sets.get("TOP"));
const faces = grid.boundary().filter(face => face.every(i => top.has(i)));
const loads = grid.pressureLoad(faces, 1000);
const displacement = grid.solveStatic({
    young: 1e6, poisson: 0, fixed: grid.sets.get("BASE"), loads,
});
const output = grid.vtk({ displacement });
```

- `"abaqus10"` preserves C3D10 or DC3D10 connectivity. Each cell lists four corners followed by nodes on edges 01, 12, 20, 03, 13, 23. Each outward face has three corners and three edge nodes. Pressure integration uses the local normal and the quadratic basis. The importer checks corner geometry. Assembly checks for folded mappings at nodes, centroid and integration points. These samples can miss folds elsewhere.
- `grid.solveStatic` uses sparse conjugate gradients for homogeneous small-strain elasticity. Provide fixed node IDs that eliminate rigid motion on every component and a three-component load for every point. The defaults are a relative residual tolerance of 1e-9 and 5,000 iterations. The returned vectors include zero displacement at fixed points. Memory and convergence limit model size.
- `node tire-static.mjs > tire.vtk` runs a larger example with the bundled HMMWV geometry. Some cells in the original file reverse orientation near corners. This example explicitly selects `"abaqus10-straight"` to move each edge node to the midpoint on an in-memory copy, preserving quadratic displacement interpolation. It clamps BC_CONN nodes and applies 1,000 Pa on BC_INT faces. The assumed homogeneous material has Young’s modulus 100 MPa and Poisson ratio 0.3. This simplified example demonstrates the numerical solver and does not predict actual tire performance.
- Rust provides `MeshData::abaqus_quadratic`, `straighten_edges`, `quadratic_boundary` and `quadratic_pressure_load`. The `tetra10` module implements static, stiffness, mass and stress calculations. The formulations use reference geometry and small strains, without corotational updates.

### Corotational hexahedra and springs

`createHexahedra` wraps `ChElementHexaCorot_8` (`"hexa8"`, trilinear) and
`ChElementHexaCorot_20` (`"hexa20"`, serendipity quadratic). Each Wasm instance
holds one element and one mesh. Matrices are flat, row-major arrays. Units are
metres, pascals, kg/m³, newtons and seconds.

```js
const hexa = await createHexahedra(source);
const e = hexa.element("hexa8", corners, { young: 300, poisson: 0.3, density: 8, alpha: 0, beta: 0.01 });
const { volume, nodeMass, matrix } = e.stiffness();
const { rotation, forces } = e.state(positions, velocities); // world forces with Rayleigh damping
const { strain, stress } = e.strain([0, 0, 0]);             // element frame, engineering shear
const weight = e.gravity(1, [0, 0, -9.81]);                 // one Gauss point, as ChMesh gravity
const pressure = e.face(5, 2, 1e3);                         // four corner forces of face 5, total = pressure x area
const mesh = hexa.mesh([0, 0, -9.81]);
// mesh.addNode, mesh.addElement, mesh.setLoad, mesh.solveStatic, mesh.step, mesh.state
```

- The element frame is built from the average edge directions of the first eight nodes, not from a polar decomposition. The rotation is `A = R_current R_reference^T`.
- Mass is lumped, `V rho / n` on every node. Gravity integrates the shape functions with `detJ = V / 8`, so the 20-node element puts negative forces on its corner nodes when one Gauss point is used.
- `Mesh::solve_static_linear` is one linear step `K dx = F` at the current shape, as `DoStaticLinear`. `Mesh::step_chrono_implicit` is linearized implicit Euler. Both assemble sparse matrices and solve with Jacobi conjugate gradients.
- A second call of `ComputeStiffnessMatrix` doubles the matrix in Chrono. The Rust element builds the matrix once in its constructor.
- `ChHexahedronFace::ComputeNF` returns the face area as the Jacobian determinant of a rectangle, which is four times the true value for natural coordinates in [-1, 1], so a Chrono pressure load sums to four times the pressure times the area. `face` returns the correct load by default. `face(…, { chrono: true })` and Rust `Jacobian::Chrono` reproduce Chrono.
- `createMesh` bars are `ChElementBar`: `mesh.bar(i)` gives lengths, strain, stress and force, `mesh.barForces(i)` the two nodal forces and `mesh.barMatrix(i, k, r, m)` the 6 x 6 matrix with geometric stiffness and lumped mass. Rust rejects the negative Rayleigh ratios that Chrono accepts.
- `ancfMaterial` returns the 6 x 6 matrix of `ChMaterialHexaANCF`. `createSpring` wraps `ChElementSpring`. Its geometric stiffness divides by the rest length, as Chrono. Rust refuses a spring whose reference nodes coincide.

### ANCF cable element

`createCableElement` wraps one `ChElementCableANCF` with its
`ChBeamSectionCableANCF`. Rust: `beam::ancf::CableElement` and
`CableSection`; the chain integrator `createAncfCable` uses the same
internals. Coordinates are `[positionA, slopeA, positionB, slopeB]`; units
are metres, pascals, kg/m³ and seconds.

```js
const cable = await createCableElement(source);
const e = cable.element(cable.section(0.02, { young: 2e8, density: 7800, alpha: 0.01 }), reference);
const f = e.forces(q, v);                      // minus the force of the reference shape
const h = e.krm(q, v, 1, 0.1, 0.01);            // forward differences, step 1e-8
const { point, rotation, strain, curvature } = e.section(0.5, q, v);
const { forces, detJ } = e.load(0, [0, 0, -10]); // line load N^T F, detJ = L / 2
```

- `alpha` is `SetAlphaDamp`; damping is active when `|alpha| > 1e-10`, so a negative value gives negative damping, as compiled.
- `rayleighDamping` is stored but, as in Chrono, never used by the element.
- `strain` is `|r'|² - 1` (twice the Green strain), as `EvaluateSectionStrain`. `EvaluateSectionDisplacement` returns zeros and `EvaluateSectionForceTorque` is empty in Chrono; neither is ported.
- The tangent is a forward difference. On a straight cable `|r' × r''|` is rounding noise, so the curvature direction and the damping block of the tangent depend on rounding in Chrono as in Rust.

### Gravity and pressure loaders on tetrahedra

`element_load::Gravity` and `element_load::Pressure` integrate
`ChLoaderGravity` on a `ChElementTetraCorot_4` and `ChLoaderPressure` on
one of its `ChTetrahedronFace` faces with the tetrahedron and triangle
tables of orders 1 to 5. The results are four nodal forces in N.

```js
import { createElementLoads } from "./web/chrono.mjs";
const loads = await createElementLoads(source);
// Defaults of the C++ constructor: g = [0, -9.8, 0], one point, density -1.
const weight = loads.tetraGravity({ volume: 1 / 6, elementDensity: 7.5 });
// Face 3 (nodes 0, 1, 2) of the current shape, 2.5 Pa, three points.
const push = loads.tetraPressure([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]], 3, 2.5, { points: 3 });
```

- An overriding `density` keeps the element density when it is not
  positive, as the header documents. The compiled class also lets 0
  override and gives no load (ChLoaderGravity.cpp:31);
  `compiledQuirks: true` reproduces it.
- The pressure acts against the outward normal of the current positions,
  as `ChTetrahedronFace` documents. Its compiled normal follows the node
  order: outward on a left-handed element (negative
  `det[p1 - p0, p2 - p0, p3 - p0]`), and inward on a right-handed one.
  `ChMeshFileLoader` exchanges two nodes of each TetGen and Abaqus
  tetrahedron, which reverses the handedness of the file; all 450 TetGen
  tetrahedra of `data/fea/beam.ele` become left-handed. `compiledQuirks: true` reproduces the node-order normal
  on both. On an element that a step turns inside out, the default normal
  turns with the geometry and the compiled one keeps the node order.
  The C++ constructor leaves the pressure uninitialized; Rust starts at 0.
- Orders outside 1 to 5 are rejected; C++ only asserts the table size.
- [fea_element_load.rs](tests/fea_element_load.rs) and
  [fea_element_load.mjs](tests/fea_element_load.mjs) replay 118 compiled
  evaluations, pressure on a right-handed and a left-handed element with
  both normals and on two tiny elements, and match every value exactly.
- Lengths are `sqrt(x² + y² + z²)` as `ChVector3::Length`, not `hypot`:
  a face with edges below about 1e-77 m gets no load, as in C++, and a
  face whose squared normal overflows (edges above about 1e77 m) is
  rejected where C++ returns NaN.

### Loads on rotating FEA nodes

`fea::node_load` ports ChLoadsNodeXYZRot.h on `ChNodeFEAxyzrot` nodes, whose
state is `beam::euler::State`: `NodeForce` is `ChLoadNodeXYZRotForceAbs`,
`node_load` the abstract `ChLoadNodeXYZRot` with a force law, and
`NodeBushing` the spherical, plastic, mate and generic bushings between two
nodes (`ChLoadNodeXYZRotNodeXYZRot*`) or between a node and a rigid body
(`ChLoadNodeXYZRotBody*`). The bushing laws are those of `loads::Bushing`
(ChLoadsBody.cpp), applied to two rigid frames built from the states.

```js
import { createNodeLoads } from "./web/chrono.mjs";
const loads = await createNodeLoads(source);
const a = { position: [0.6, 0, 0], rotation: [1, 0, 0, 0] };
const b = { position: [0, 0, 0], rotation: [1, 0, 0, 0] };
const mount = loads.bushing("plastic", { position: [0, 0, 0], rotation: [1, 0, 0, 0] }, a, b,
    { stiffness: [100, 80, 60], damping: [1, 2, 3], yield: [3, 4, 5] });
const { q, force, plastic } = mount.evaluate({ ...a, position: [0.7, 0, 0] }, b);
```

- `q` holds per node the world force and the torque in node (or body) axes,
  as `load_Q`. `evaluate` is one `ComputeQ`: a plastic bushing moves its
  history there, as the C++ class does; `response` leaves it.
- A plastic law needs positive stiffness and yield force on each axis. The
  C++ class divides by a zero stiffness when the damping force alone
  reaches the yield limit; Rust rejects such a law and keeps the bushing.
- `beam::euler::Motion::add_node_bushing` puts a spherical, plastic, mate or
  generic bushing between two beam nodes (`addNodeBushing` and `nodeBushing`
  on `createEulerBeam` and `createEulerFrame` take the spherical and mate
  laws), as a
  stiff load in a `ChLoadContainer`: each step of the linearized implicit
  Euler method adds `Q` and `dt R + dt² K` of the forward differences of
  1e-8 of `ChLoadCustomMultiple::ComputeJacobian`. A plastic history moves
  once per step; the compiled class also moves it in the 24 perturbed
  `ComputeQ` calls of its Jacobian. The compiled load applies the `Q` of the
  last of those calls (angular velocity of B larger by 1e-8 rad/s), because
  `ChLoadBase::Update` does not evaluate `Q` again. The node bushing applies
  `Q` at the state; for bodies, `Bushing::compiled_quirks` gives the compiled
  `Q` (see the rigid bushings above). The bushings between a node and a body still act only on
  states that the caller passes.
- [fea_node_bushing_step.rs](tests/fea_node_bushing_step.rs) and
  [fea_node_bushing_step.mjs](tests/fea_node_bushing_step.mjs) replay 50
  steps of a cantilever of three Euler beams with a spherical and a mate
  bushing between nodes 1 and 3, with and without damping. The forward
  differences make each run sensitive to the last bit of its input: one ulp
  of the tip force moves the angular velocity by 4e-8 rad/s without damping
  and by 2e-6 rad/s with it. The largest errors against the compiled table
  are 3.4e-11 m and 1.4e-7 rad/s without damping, 8.5e-10 m and 4.7e-6 rad/s
  with it.
- `Clone()` of a stiff load copies the raw pointer `m_jacobians`
  (ChLoad.h:145) and the destructor of each copy deletes it (ChLoad.cpp:32):
  a clone of an updated bushing frees the Jacobian of the original, and the
  next step crashes in `ChLoadBase::LoadKRMMatrices`.
- `ComputeQ(nullptr, nullptr)` of `ChLoadNodeXYZRotNodeXYZRot` casts the
  nodes to `ChBody` (ChLoadsNodeXYZRot.cpp:106) and dereferences the null
  result: the generator records the crash. Rust always takes the states.
- [fea_node_loads.rs](tests/fea_node_loads.rs) and
  [fea_node_loads.mjs](tests/fea_node_loads.mjs) replay 264 compiled
  `ComputeQ` calls: two modulated forces, a force law, and the four laws on
  node pairs and on a node and a body, with relative rotations across pi,
  negated quaternions and yield on both signs of each axis. The largest
  error is below 1e-11.

### Corotational ten-node tetrahedron

`createCorotationalTetra10` wraps `ChElementTetraCorot_10` with its
`ChContinuumElastic` material. Rust: `tetra10::Corotational`. Nodes are the
corners, then the edges 01, 12, 02, 03, 13, 23.

```js
const tetra = await createCorotationalTetra10(source);
const e = tetra.element(reference, { young: 2e9, poisson: 0.3, density: 7800, rayleighBeta: 0.01 });
const { rotation, forces, matrix } = e.state(positions, velocities, 1, 0.1, 0.01);
const { strain, stress } = e.strain(positions, 0.25, 0.25, 0.25); // xx, yy, zz, xy, yz, xz
```

- The rotation is the polar factor of the corner gradient, negated for a reflection as in Chrono. Mass is lumped, `V rho / 10` per node.
- Chrono's Jacobian writes `zeta - 1 / 4`, an integer division, and reads the current node positions. Straight elements are unaffected, but a curved element fails the patch test and `GetStrain` mixes the current shape with reference displacements. Chrono also types the Gauss points with eight digits. The default is the isoparametric element with exact points; `{ compiledQuirks: true }` reproduces the compiled class.

### Polar decomposition

`createPolarDecomposition` wraps `ChPolarDecomposition`, the scaled Newton
iteration of Shoemake and Higham that the corotational tetrahedra use. Rust:
`fea::polar::polar_decomposition`.

```js
const { decompose } = await createPolarDecomposition(source);
const { q, s, det } = decompose([[1, 2, 0.5], [-0.3, 1.5, 0.2], [0.4, -0.7, 2]], { tolerance: 1e-12 });
```

- `q` is orthogonal with the sign of `det(M)`, so a reflection keeps `det(q) = -1`. `s = sym(q^T M)`.
- `det` is the determinant of the last iterate before its update, as Chrono returns it, not exactly ±1.
- `ChPolarDecomposition::Compute` drops its `tolerance` argument and always iterates to 1e-6. For a singular matrix it prints a warning and returns `Q = M`, `S = sym(M^T M)` and 0. Both are reproduced only with `compiledQuirks: true`; otherwise the tolerance is honored and a singular or non-finite matrix is rejected. The iteration stops after 100 steps.

### Dense LU of ChUtilsFEA

`fea::lu` ports `LU_factor` and `LU_solve` of ChUtilsFEA.h: Crout's LU
decomposition with implicit row scaling and partial pivoting on a fixed-size
matrix (`lu_factor::<N>` and `LuFactor::solve`). `luSolve` in
`web/chrono.mjs` takes orders 1 to 8.

```js
import { luSolve } from "./web/chrono.mjs";
const { solution, pivots } = await luSolve(source, [[0, 2, 1], [1, 1, 0], [3, 0, 1]], [3, 2, 4]);
```

- A zero row gives `None` (`null` in JavaScript), as `LU_factor` returns
  false. An exact zero pivot (a singular matrix) also gives `None`, as the
  header documents (ChUtilsFEA.h:33); the compiled function replaces it by
  1e-20 and returns true, which `lu_factor_with(a, true)` and
  `compiledQuirks: true` reproduce. The matrix with a zero column of the
  table is a failing input, and so is `[[1, 1], [1, 1 + 1e-16]]`, whose
  second pivot cancels to exactly zero: the compiled solution of `[1, 0]` is
  `[-1e20, 1e20]`. A pivot that is small but not zero (`[[1, 1], [1, 1 +
  1e-12]]`) is kept, and rows scaled by 1e10 and 1e-10 are solved as
  compiled: the header gives no threshold for "close to singular".
- The header does not compile as written: it includes the missing
  `chrono/core/ChMatrixNM.h` (ChUtilsFEA.h:24), and its `ChMatrixNM<T, N, 1>`
  arguments are row-major column vectors that Eigen rejects. The generator
  supplies a shim header and column-major vectors and keeps the algorithms.
- [fea_lu.rs](tests/fea_lu.rs) and [fea_lu.mjs](tests/fea_lu.mjs) replay 26
  compiled factorizations and solutions bitwise with the compiled quirks,
  check the default on each, and test the order limit of the export.

### Finite-rotation utilities

`fea::rotutils` ports `chrono::fea::rotutils` (ChRotUtils.h, adapted from
MBDyn), which the Reissner shell uses: the coefficients a to f of a rotation
vector, with a nine-term series below a threshold and the closed form above
it, the starred coefficients, `Rot`, `DRot`, `RotAndDRot`, `DRot_I`,
`DRot_IT`, `VecRot` and `Elle`.

```js
import { createRotationUtils } from "./web/chrono.mjs";
const utils = await createRotationUtils(source);
const { rot, drot, elle } = utils.evaluate([0.3, -1.2, 2.0], [0.3, -0.7, 1.1]);
const phi = utils.vecRot(rot);
```

- A count outside 1 to 6 is rejected; C++ indexes its threshold table out
  of bounds.
- `ChRotUtils.h` does not include the header of `ChStarMatrix33`, so it
  compiles only after another header has; the generator includes
  `ChMatrixMBD.h` first.
- [fea_rotutils.rs](tests/fea_rotutils.rs) and
  [fea_rotutils.mjs](tests/fea_rotutils.mjs) replay 125 rotation vectors
  with a largest error of 4.4e-16. The series and the closed form agree to
  rounding at each threshold, and both branches of `VecRot` agree on the
  table, so the replay does not show which one ran.

### Reissner shell

`createReissnerShell` wraps `ChElementShellReissner4`, the four-node shell with geometrically exact
kinematics, and the layer materials of `ChMaterialShellReissner`. Each Wasm instance holds one
element and one mesh. A node is `{position, rotation: [w, x, y, z], velocity, angularVelocity}` with the
angular velocity in the node frame. Matrices are flat, row-major arrays of 24 degrees of freedom (three
positions and three rotations about the node axes for each of the nodes A, B, C, D).

```js
const shell = await createReissnerShell(source);
const steel = { type: "isotropic", young: 2.1e11, poisson: 0.3, density: 7800, damping: 1e-4 };
const e = shell.element(nodes, [{ thickness: 0.01, material: steel }]);
const { forces, stiffness, damping, mass } = e.state(currentNodes); // forces first, then K, R, M of that state
const h = e.krm(1, 0, 0);                                        // Kfactor K + Rfactor R + Mfactor M
const mesh = shell.mesh(); // addNode, addElement, setLoad, setVelocity, solveStatic, step, state
```

- `Elasticity` has the isotropic, orthotropic (with the isotropic special case) and generic laws. `Material`
  adds the density and a stiffness-proportional Rayleigh coefficient.
- Chrono's `ChPlasticityReissner` is abstract and has no concrete model. In Rust a model implements the
  `shell_reissner::Plasticity` trait (`return_mapping`, and optionally `tangent` and `create_data`) and is passed to
  `Material::stress_with` and `Material::stiffness_with` with the `InternalData` of the point; without a model or data
  these give the elastic results, as `ChMaterialShellReissner` does. The default tangent is Chrono's forward
  difference with the step 1e-6 (`finite_difference_tangent`). `ChElementShellReissner4` never passes internal data
  to its layers, so the element itself stays elastic, in Chrono and here. No model crosses the Wasm boundary: the
  Wasm replay applies the test model in JavaScript on the elastic stress of the Wasm material.
- The isotropic law has two branches in Chrono, chosen by `z_inf == -z_sup`. They disagree by a factor 2 on
  the transverse-shear and drilling stiffness and by the sign of the Poisson coupling of the curvatures. Both
  are reproduced as compiled. Build layers with a bottom level of `-t/2` carefully: a rounding error flips the branch.
- Chrono caches the damping stiffness at the first call and, when the damping matrix is read first, uses an
  uninitialised matrix. Each Rust material owns its damping and caches at the first use of either.
- Like Chrono, the matrices use the orientations that the last force evaluation left. Call `state` first.
  The geometric stiffness has blocks that Chrono never fills, so `K` is not symmetric once the element is stressed.
- `Mesh::solve_static_linear` is one step `K dx = F`, and `Mesh::step_chrono_implicit` is linearized implicit
  Euler: the Reissner mesh is a view of the mixed mesh of `fea::step` (below), which solves its system densely with
  partial pivoting, and sparsely from 1024 unknowns. Rotations advance by right multiplication with the node-frame rotation vector.
- The enhanced assumed strain of the C++ class is compiled out there and not ported. The shell has no rigid-motion
  invariance on a warped element: the average rotation comes from the mean of the nodal rotation matrices.

### One mesh for every FEA node type

`fea::step::Mesh` (`ancf_core::Mesh` with the elements of `fea::step::Element`) is one `ChMesh` in a `ChSystemSMC`
with rigid bodies, advanced like `ChTimestepperEulerImplicitLinearized` with a direct solver (`ChSolverSparseLU`) or
`DoStaticLinear`. It holds xyz nodes (`ChElementTetraCorot_4`), xyzD nodes (`ChElementShellANCF_3423`), xyzDD nodes
(`ChElementShellANCF_3833` and the other ANCF elements of the solid kit), xyzrot nodes (`ChElementShellReissner4`)
and bodies (rotation nodes with a mass and an inertia tensor, with the gyroscopic torque of `ChBody`), and the links
`ChLinkNodeFrame`, `ChLinkNodeSlopeFrame` and `ChLinkMateFix` (an xyzrot node on a body) as rows of the same linear system, with the position recovery
`C / dt` clamped at 0.6 m/s. The ANCF meshes and the Reissner mesh are views of it.

```js
const mesh = await createMixedMesh(source, { gravity: [0, 0, -9.81] });
const body = mesh.addNode("xyzrot", { x: [0, 0, 1, 1, 0, 0, 0], v: [0, 0, 0, 0, 0, 0] });
mesh.setMass(body, 1, [[0.02, 0, 0], [0, 0.03, 0], [0, 0, 0.04]]);
// addNode("xyz" | "xyzD" | "xyzDD", { x, v }, fixed), addTetra, addShellAncf, addShell3833, addReissner
const link = mesh.addFrameLink(node, body);  // addSlopeLink (xyzD slope), addMateLink (xyzrot node)
mesh.addPressure(shell, 1500, 2);            // ChLoaderPressure, 2 Gauss points per direction
mesh.step(1e-3);
const { x, v } = mesh.node(node, "xyz"), force = mesh.reaction(link);
```

- The fixture `fea-mixed-step` steps a body on a tetrahedron and an ANCF 3833 shell, carrying an ANCF 3423 shell by
  two frame and two slope links, beside a loaded Reissner shell, for 40 steps: positions and velocities agree with
  the compiled library to 1e-10 and the reactions to 4e-10, natively and in WebAssembly.
  `fea-mixed-mate` holds the Reissner edge to the body by two `ChLinkMateFix` instead: 1.7e-10 on the states and
  3.6e-10 on the reactions. A finite-difference
  test checks every link row with offset frames, which `Initialize(node, body)` never builds.
- `addPressure(element, pressure, points)` (`Mesh::add_pressure`) adds a `ChLoaderPressure` on an ANCF 3423, ANCF
  3833 or Reissner shell, evaluated at the state of the step without a Jacobian. `fea-mixed-pressure` loads all three:
  1e-10 on the states and 3e-10 on the reactions; `fea-mixed-rows` checks the rows of one shell with one fixed node
  against the compiled `ChLoad`. `ChLoad::LoadIntLoadResidual_F` (`ChLoad.cpp:144-151`) advances its
  row counter only over active sub-blocks, so a free node receives the rows of an earlier node, shifted by the number
  of fixed nodes ahead of it (on the 3833 shell with fixed nodes 0, 3 and 7, a midside node receives a corner share);
  each node receiving its own rows is the default, `compiledQuirks` gives the compiled shift.
- `addBodySpring(node, body, { stiffness, damping, rest, stiff, application })` (`Mesh::add_node_body_spring`) adds a
  `ChLoadNodeXYZBodySpring` between an additive node (xyz, or with slopes) and a body, and `addBodyBushing(node, body, { kind, position, rotation,
  ... })` (`Mesh::add_node_body_bushing`) a spherical, mate or generic `ChLoadNodeXYZRotBodyBushing*` between an
  xyzrot node and a body, as loads of a `ChLoadContainer`: `Q` at the start of the step and, for a stiff load, the
  backward differences of `ChLoadCustomMultiple::ComputeJacobian` (increments of 1e-8) in the matrix of the step and
  in the sparse pattern. `fea-mixed-loads` hangs a tetrahedron by three springs (two stiff) and two rotation nodes by
  a mate and a generic bushing from a free, spinning body for 60 steps: 8.3e-9 on the states and 6.2e-9 on the load
  outputs natively (5.1e-9 in WebAssembly), where the differences of 1e-8 magnify the last bits of `Q` by 1e8. The
  plastic bushing, whose history moves at each differenced call in Chrono, is refused. `ChLoadNodeXYZBody` reads
  the body pose from coordinates 3 to 9 of its loadable state (`ChLoadsNodeXYZ.cpp:192-193`, `220-224`), which on a
  `ChNodeFEAxyzD` (six coordinates) are the slope and the body position: a spring on an xyzD node takes the slope as
  the body position and puts the body force on the slope rows. The mesh accepts springs on xyz nodes only.
- `addFacePressure(element, face, pressure, points, { stiff, compiledQuirks })` (`Mesh::add_face_pressure`) adds a
  `ChLoad<ChLoaderPressure>` on a `ChTetrahedronFace` of a tetrahedron (`element_load::Pressure`), with the
  backward-difference Jacobian of `ChLoad::ComputeJacobian` when stiff. `fea-mixed-face` loads two tetrahedra with
  a stiff and a plain face pressure for 50 steps: 1.7e-15 on the states, natively and in WebAssembly. The compiled
  `ChTetrahedronFace` reads the stored node positions in `ComputeNF` and `ComputeNormal` and ignores the differenced
  state (`ChTetrahedronFace.h:139-141`, `161-163`), so `SetStiff(true)` adds a zero Jacobian, and its node-order
  normal points into a right-handed element. The outward normal and the Jacobian of the load are the default;
  `compiledQuirks` gives both compiled results.
- `addSurfaceForce(element, u, v, force, compiledQuirks)` (`Mesh::add_surface_force`) adds a
  `ChLoad<ChLoaderForceOnSurface>` at the surface coordinates `(u, v)` of an ANCF 3423, ANCF 3833 or Reissner shell:
  `ChLoaderUVatomic::ComputeQ`, `N(u, v)^T F` of the same `ComputeNF` as the pressure, without an area factor. As a
  `ChLoad` it shares the row shift of `addPressure` behind fixed nodes. `fea-mixed-surface` puts three point forces
  on an ANCF 3423 and a Reissner shell with two fixed nodes each for 40 steps: 2.5e-12 on the states with the
  compiled shift.
- `ChElementShellReissner4` takes `detJ = lx ly / 4 * thickness` over the volume coordinates in [-1, 1]
  (`ChElementShellReissner4.cpp:1228-1229`), so the automatic gravity of `ChMesh` gives it twice its weight. The
  weight is the default; `ReissnerShell::with_compiled_quirks` (`compiledQuirks`) gives the compiled force.
- A mesh holds at most 131072 unknowns (velocity coordinates plus the rows of the links: three for a frame link, two
  for a slope link, six for a mate) and 65536 elements natively, 16384 and 1024 in WebAssembly, where the shells of
  one mesh hold at most 1024 layers together. A link whose node and body are both fixed, or a second link of the
  same kind between the same node and body, is refused.
- Below 1024 unknowns the step solves its system densely with partial pivoting; from there it assembles compressed
  rows on the pattern of the elements and links and solves them with the sparse LU of `linear` after its
  approximate minimum degree order (`setLinearSolver("automatic" | "dense" | "sparse")`,
  `Mesh::set_linear_solver`). Both replay the three tables above within the same bounds (sparse: 9.4e-11 on the
  states, 3.6e-10 on the reactions). Measured on grids of ANCF 3423 shells with one edge fixed, natively: 20 × 20
  nodes (2400 unknowns) 0.18 s per step dense and 0.08 s sparse, 26 × 26 (4056) 0.73 s and 0.16 s with 133 MB and
  40 MB of peak memory, 50 × 40 (12000) 0.86 s and 129 MB, a strip of 1001 × 2 nodes 0.17 s and 47 MB, 100 × 100
  (60000) 11.2 s and 715 MB. Before the order, the sparse LU took 28 s for one factorization of the 50 × 40 grid.
  The order also counts the fill of its Cholesky pattern, which the factors reserve at once.
- In WebAssembly the matrix of a step holds at most 786432 entries and its factors 3 Mi entries (32 Mi and 64 Mi
  natively); a larger step fails, before it allocates the matrix, with the mesh unchanged. The largest grid of 3423
  shells (32 × 32 elements, 6534 unknowns) steps in 0.41 s with 50 MiB of memory, the strip of 1001 × 2 nodes in
  0.24 s with 39 MiB, and a grid of 15 × 14 ANCF 3833 shells (779382 matrix and 2262096 factor entries), the largest
  of its kind, in 0.95 s with 55 MiB; 15 × 15 exceeds the matrix budget. The dense solver accepts at most 1536
  unknowns in WebAssembly and 4096 natively.
- On a node with slopes the body rows follow all coordinates of the node, so the body receives the opposite force and
  the torque (checked in closed form, `fea_mixed_gradient`). The compiled `ChLoadNodeXYZBody::ComputeQ` assumes three
  node coordinates: it reads the body pose at offset 3 of the state, which is the slope (ChLoadsNodeXYZ.cpp:192-193,
  in every update, ChLoad.cpp:39-45), and writes the body rows at the offsets 3 and 6 (ChLoadsNodeXYZ.cpp:220-224).
  The fixture `fea-mixed-gradient` records it: the compiled body turns free of the spring torque (the port matches
  that rotation to 5e-15), and with 300 N/m the compiled steps reach NaN within 9 steps. That compiled result is not
  ported: `compiled_quirks` is refused on a node with slopes.

### Node clouds of a mesh on rigid boxes

`Mesh::set_contact` turns on the smooth contact of `ChSystemSMC` with Bullet collision in the mixed mesh:
`add_node_cloud` adds a `ChContactSurfaceNodeCloud` (each node a sphere of the point radius, `ChCollisionShapePoint`)
and `add_contact_box` a `ChCollisionShapeBox` on a rotation node that stands for a `ChBody`, each with a
`ContactMaterial` (friction, restitution, Young's modulus, Poisson ratio). At the start of each step every pair whose
broad-phase boxes overlap goes through the single-precision Bullet query of `geometry` with its persistent manifold
(box first, as the body precedes the mesh), separated pairs are dropped as `ChContactContainerSMC::AddContact` does,
and the force of `ChContactSMC` (`physics::smc`, contact mass 1 for a cloud node and the body mass for the box)
enters the step explicitly: on the node translation, and as force and torque on the body.

```js
mesh.setContact({ envelope: 0.002, margin: 0.001 });
const material = { friction: 0.3, restitution: 0.8, young: 2e5, poisson: 0.3 };
mesh.addContactBox(body, [1, 1, 0.1], material);
mesh.addNodeCloud([0, 1, 2, 3, 4, 5, 6, 7, 8], 0.005, material);
mesh.step(1e-3);
const contacts = mesh.contacts(), { force, torque } = mesh.contactForce(body);
```

- The fixture `fea-mesh-contact` drops a tilted, sliding 2 × 2 grid of ANCF 3423 shells on the box of a fixed body
  for 100 steps of 1 ms. The number of contacts agrees at every step (none until step 10, up to nine), and before the
  first contact the states agree to 1.4e-12. From the first contact on, the witness points differ from Bullet's by
  one or two single-precision ulps: the scalar GJK of the port and `cbtGjkPairDetector` reach the box face through
  different simplices, with different f32 noise on the normal. Through the Hertz stiffness that changes the forces
  by about 1e-5 of their size: the largest errors over the 100 steps are 1.8e-7 m on positions, 8.3e-5 m/s on
  velocities, 1.2e-7 m on the points, 2.5e-5 on the normals, 3.2e-5 N on the contact forces and 8.0e-5 on the force
  and torque of the box, the same natively and in WebAssembly.
- The fixture `fea-mesh-contact-free` puts the box on a free body that rises at 0.3 m/s and turns: the body takes
  the opposite force of each node and its torque, within the same bounds (2.2e-7 m and 1.4e-4 m/s on the nodes,
  7.2e-5 on the resultant, 1.9e-8 m/s on the body).
- The compiled pair of a point and a box is the convex-convex GJK of Bullet: `USE_BUGGY_SPHERE_BOX_ALGORITHM` is not
  defined, so `cbtSphereBoxCollisionAlgorithm` is not registered (cbtDefaultCollisionConfiguration.cpp:273-283).
- A mesh holds at most 64 clouds and 64 boxes; a cloud lists distinct nodes. Invalid settings, surfaces or boxes,
  and surfaces before `set_contact`, are refused with the mesh unchanged; a failed step keeps the contact history.

### ANCF shell

`createAncfShell` wraps `ChElementShellANCF_3423`, the four-node layered shell with the position and one
slope vector at each node (24 coordinates), and the layer material of `ChMaterialShellANCF`. The element
has assumed natural strain for the thickness and transverse-shear strains, enhanced assumed strain with
five parameters per layer, structural damping and gravity. The module `ancf_core` holds the Gauss-Legendre
quadrature, the dense solver and the mesh that the other ANCF elements share.

```js
const shell = await createAncfShell(source);
const steel = { type: "isotropic", density: 7800, young: 2.1e11, poisson: 0.3 };
const e = shell.element(reference, { lengthX: 0.5, lengthY: 0.3, alpha: 0.01, layers: [{ thickness: 0.01, material: steel }] });
const { forces, stiffness, damping, mass, eas } = e.state(coordinates, velocities);
const h = e.krm(1, 0, 0);                                  // Kfactor K + Rfactor R + Mfactor M of that state
const mesh = shell.mesh([0, 0, -9.81]); // addNode, addElement, setVelocity, solveStatic, step, state
```

- Strain and stress use the order xx, yy, xy, zz, xz, yz. A layer lists thickness, fibre angle and material from
  the bottom to the top.
- Chrono keeps the EAS parameters and their Jacobians between evaluations: the next evaluation starts from
  them, and `krm` uses the geometry and EAS data of the last `state` call. Call `state` first.
- Chrono reads `strainD_til(5)` where the zz strain derivative of each column needs `strainD_til(5, ii)`. The
  port keeps this. It changes results only when the slope vector is not normal to the mid-surface, and then a
  rigid motion of a damped element gives a small force.
- `Mesh` solves one linear static step and advances the linearized implicit Euler scheme with dense systems.
  The generalised gravity force and the applied node forces are included. A fixed node keeps its state.

### ANCF shell 3443

`createAncfShell3443` wraps `ChElementShellANCF_3443`, the four-node layered shell with the position and three
slope vectors at each node (48 coordinates), a midsurface offset and structural damping. The layers use
`ChMaterialShellANCF` as in `createAncfShell`. The element is a `Solid` of `ancf_core::solid`, the continuum
evaluator that the next ANCF elements share: Green-Lagrange strain, a Kelvin-Voigt stress and Gauss integration over
groups of points. The `method` option `"continuous"` or `"pre"` selects the internal force style of Chrono; both
sum over the same points and agree to rounding. Chrono computes the mass matrix and the gravity force of a
multi-layer element with two different offsets (`ChElementShellANCF_3443.cpp:863` and `:867`); the Rust element
keeps that, so a laminate of two identical layers differs slightly from the single layer of the same thickness.

```js
const shell = await createAncfShell3443(source);
const steel = { type: "isotropic", density: 7800, young: 2.1e11, poisson: 0.3 };
const e = shell.element(reference, { lengthX: 0.5, lengthY: 0.3, alpha: 0.01, method: "pre", layers: [{ thickness: 0.01, material: steel }] });
const { forces, stiffness, damping, mass } = e.state(coordinates, velocities);   // 48 coordinates, row-major 48 x 48 matrices
const { stress, vonMises } = e.stress(coordinates, velocities, 0, [0, 0, 1]);      // layer 0 at layer coordinates
const mesh = shell.mesh([0, 0, -9.81]);                                          // nodes with 12 coordinates
```

### ANCF shell 3833

`createAncfShell3833` wraps `ChElementShellANCF_3833`, the eight-node layered shell with the position, the thickness
gradient and the thickness curvature at each node (72 coordinates). The nodes A, B, C, D are the corners in
counter-clockwise order and E, F, G, H are the mid-edge nodes of the edges AB, BC, CD and DA. The element is a
`Solid` of `ancf_core::solid`, like the shell 3443, with the same layers, damping, midsurface offset and
`method` option. The shape functions do not depend on the element lengths, so the element takes none. The mass
matrix of a multi-layer element and the `PreInt` damping Jacobian below the damping threshold follow Chrono
(`ChElementShellANCF_3833.cpp:923` against `:927`, and `:2472` against `:1554`).

```js
const shell = await createAncfShell3833(source);
const e = shell.element(reference, { alpha: 0.01, method: "continuous", layers: [{ thickness: 0.01, material: steel }] });
const { forces, stiffness, damping, mass } = e.state(coordinates, velocities);   // 72 coordinates, row-major 72 x 72 matrices
const mesh = shell.mesh([0, 0, -9.81]);                                          // nodes with 9 coordinates
```

### ANCF beams

`createAncfBeam3243` wraps `ChElementBeamANCF_3243` (two nodes with the position and three gradients, 24 coordinates)
and `createAncfBeam3333` wraps `ChElementBeamANCF_3333` (nodes A, B and the middle node with the position and two
gradients, 27 coordinates). Both use the material `ChMaterialBeamANCF`, which splits the elastic coefficients into a
diagonal part integrated on a full rule and a block for the Poisson effect integrated on a reduced rule, so each
element is a `Solid` of `ancf_core::solid` with two integration groups. The `method` option works as for the shells.
Line and volume loads, the section point and velocity and the axis tangent are available.

The material takes the shear correction factors `shearFactorY` and `shearFactorZ`. Chrono pairs them with the
shear moduli of `D0` the other way round than its documentation and than its own `Calc_E_eps`; this port follows
the documentation by default, so the results differ from Chrono only when the two factors differ. The material option
`shearPairing: "chrono"` (Rust: `MaterialBeamAncf::with_shear_pairing(ShearPairing::Chrono)`) reproduces the compiled
class: `D0(4) = G_xz k1` and `D0(5) = G_xy k2`. Chrono divides by zero for a
material whose `k` is zero (an isotropic one with `nu = 0.5`); this port refuses it.

```js
const beam = await createAncfBeam3243(source);
const steel = { type: "isotropic", density: 7800, young: 2.1e11, poisson: 0.3, shearFactorY: 0.83, shearFactorZ: 0.83 };
const e = beam.element(reference, { lengthX: 0.8, thicknessY: 0.05, thicknessZ: 0.03, alpha: 0.01, method: "pre", material: steel });
const { forces, stiffness, damping, mass } = e.state(coordinates, velocities);   // 24 coordinates, row-major 24 x 24 matrices
const { generalizedForce, jacobian } = e.lineLoad(coordinates, 0.2, [0, 0, -1, 0, 0, 0]);
const { d0, dv } = beam.material(steel);                                          // matrices of the material
```

`buildAncfBeam` of `createMixedMesh` is `ChBuilderBeamANCF_3243::BuildBeam` (`beam_ancf_3243::build_beam`, the
default `type: 3243`) and `ChBuilderBeamANCF_3333::BuildBeam` (`beam_ancf_3333::build_beam`, `type: 3333`); both lay
out the nodes with `beam_ancf::build_segment`. A 3243 beam of `count` elements from `a` to `b` has new xyzDDD nodes at
`a + (b - a) i / count` with the three `gradients` normalized as `ChVector3::Normalize`, and the element length
`|b - a| / count`. A 3333 beam has xyzDD nodes in the builder's order: `a`, then the middle and the end node of each
element. Its two `gradients` are the cross-section gradients `d r / d y` and `d r / d z`, which the builder calls the
"direction" and the "curvature"; an axis direction there makes the system singular in Chrono and is refused here.
The call returns the node and element ids. The mesh gravity stands in for the builders' gravity switch.
`fea-builder-ancf` builds four 3243 and three 3333 elements with the first node fixed and steps them 30 times under
gravity: the nodes are exact, and the states agree within 4.3e-13 and 1.0e-12.

```js
const mesh = await createMixedMesh(source, { gravity: [0, 0, -9.81] });
const { nodes, elements } = mesh.buildAncfBeam({ type: 3243, count: 4, a: [0, 0, 0], b: [1, 0.2, 0], height: 0.02,
    width: 0.03, gradients: [[1, 0.2, 0], [-0.2, 1, 0], [0, 0, 1]], density: 1000, young: 1e7, poisson: 0.3,
    k1: 0.83, k2: 0.83, alpha: 0.01, fixFirst: true });
mesh.step(1e-3);
const { x, v } = mesh.node(nodes[4], "xyzDDD");
```

### ANCF bricks

`createAncfHexa3843` wraps `ChElementHexaANCF_3843`: eight nodes (A, B, C, D of the bottom layer and E, F, G, H above
them, counter-clockwise) with the position and three position gradients each (96 coordinates, twelve per node). The
material is `ChMaterialHexaANCF` (see `ancfMaterial`), the element lengths `lengthX`, `lengthY` and `lengthZ` scale the
gradient shape functions, and the `method` option works as for the shells. The element is a `Solid` of
`ancf_core::solid` with one integration group on a 4 x 4 x 4 rule. Chrono has only the volume form of the load and no
sections, so `stress(x, v, 0, point)` takes the single section 0.

```js
const brick = await createAncfHexa3843(source);
const rubber = { type: "isotropic", density: 1000, young: 1e7, poisson: 0.3 };
const e = brick.element(reference, { lengthX: 0.4, lengthY: 0.2, lengthZ: 0.1, alpha: 0.01, method: "pre", material: rubber });
const { forces, stiffness, damping, mass } = e.state(coordinates, velocities);          // 96 coordinates, row-major 96 x 96 matrices
const { generalizedForce, jacobian } = e.load(coordinates, [0.2, 0.1, 0], [0, 0, -1, 0, 0, 0], { volume: true });
const mesh = brick.mesh([0, 0, -9.81]);                                                  // nodes with 12 coordinates
```

`createAncfHexa3813` wraps `ChElementHexaANCF_3813`: the same eight-node brick with three position coordinates per
node (24 coordinates), trilinear shape functions and the isotropic material `ChContinuumElastic`. Nine enhanced-assumed-strain
parameters belong to the element and carry from one force evaluation to the next, as `m_stock_alpha_EAS` does (`setEas`
writes them, `state` reports them). The stress law is linear elastic or Mooney-Rivlin (`law: { type: "mooneyRivlin", c1, c2 }`);
the Mooney-Rivlin tangent is a forward difference as in Chrono. The element is not a `Solid`: it implements `ancf_core::Element`
and runs in `ancf_core::Mesh`. The enhanced-strain iteration stops after 100 steps with an error where Chrono loops for ever.

```js
const hexa = await createAncfHexa3813(source);
const spec = { lengthX: 0.4, lengthY: 0.2, lengthZ: 0.1, young: 1e7, poisson: 0.3, density: 1000, beta: 0.002, law: { type: "linear" } };
const e = hexa.element(reference, spec);                                         // 24 reference coordinates
const { forces, stiffness, damping, eas } = e.state(coordinates, velocities);    // row-major 24 x 24 matrices, 9 parameters
const mass = e.krm(0, 0, 1);                                                     // available before the first state
const mesh = hexa.mesh([0, 0, -9.81]);                                           // nodes with 3 coordinates
```

`createAncfHexa3813x9` wraps `ChElementHexaANCF_3813_9`: the eight corners and a central node with the curvature vectors
`rxx`, `ryy` and `rzz` (33 coordinates). `formulation` selects the Green-Lagrange strain (the default) or the Hencky
(logarithmic) strain with J2, Drucker-Prager or Drucker-Prager-cap plasticity in principal stress space
(`plasticity::hencky`). As in Chrono, every force evaluation performs the return mapping of each Gauss point from its
stored state and stores the result, so a Newton iteration that evaluates forces several times in one step also advances
the plastic state; a failed evaluation of an element leaves its state unchanged, and a failed step of the Wasm mesh
restores the whole mesh. The native `Mesh` steps (`solve_static_linear`, `step_chrono_implicit`) do not: their force
evaluation stores the plastic state before the assembly or the solve can fail. `plasticState`, `checkpoint` and `restore` read and
write the plastic state (`SaveInternalState` / `LoadInternalState`); `mesh.addElement(nodes, spec, formulation)` takes the
same formulation. The Jacobian uses the elastic material matrix, as the
compiled C++ does. The Hencky branch measures strain from the box of the element dimensions, not from the reference
coordinates, so a skewed or curved reference is already strained there.

```js
const brick = await createAncfHexa3813x9(source);
const e = brick.element(reference, { lengthX: 0.2, lengthY: 0.2, lengthZ: 0.2, young: 2e8, poisson: 0.3, density: 7800 });
e.formulation({ strain: "hencky", law: "j2", yieldStress: 4e5, hardeningSlope: 2e6 });
const { forces, stiffness } = e.state(coordinates, velocities);   // updates the plastic state
const { alpha, ccpInverse, branches } = e.plasticState();          // per Gauss point
e.formulation({ law: "cap", yieldStress: 1e5, hardeningSlope: 1e6, iterations: 50, tolerance: 1e-8, friction: 30,
                dilatancy: 20, cone: 2, capBeta: 1.2, table: { x: [0, 0.02, 0.1], y: [5e5, 8e5, 1.2e6] } });
```

### Heat flow and electrostatics

Use `grid.solveField` on imported four- or ten-node tetrahedra.
Rust `Field::thermal_energy(&values)` and JS `thermalEnergy` report stored heat 1ᵀ C T including prescribed nodes. Use `mesh.directionalFlux(faces, q)` to obtain nodal powers for a world heat flux in W/m². With an outward normal n the inward heat density is −q·n. Reversing the winding changes the sign. Rust `MeshData` uses `directional_flux` for linear faces and `quadratic_directional_flux` for six-node faces.

Thermal capacity defaults to the consistent matrix. For four-node cells
select `capacityMode: "lumped"` in JavaScript or
`Field::with_capacity_mode` with `CapacityMode::Lumped` in Rust.
Each node receives one quarter of its cell’s heat capacity. Quadratic
lumping is rejected because row summation would give negative corner
weights. Supply materials and loads explicitly. The importer ignores Abaqus step and material definitions. The separate `createThermalMesh` API still uses four-node cells.

For a homogeneous dielectric without volume charge, use
`field::electrostatics(&mesh, 1., &[("IMPV1", 0.), ("IMPV2", 21.)], 1e-12, 5000)`
or call the following method on a mesh returned by `parseMesh`.

```js
const result = grid.solveElectrostatics({
    permittivity: 1, electrodes: new Map([["IMPV1", 0], ["IMPV2", 21]]),
    tolerance: 1e-12, maxIterations: 5000,
});
```

Use disjoint, nonempty sets and constrain each connected component.
Remaining boundaries are insulated. The returned potentials (`values`, V),
nodal `reactions` (C), per-electrode `charges` (C) and `energy` (J)
use absolute permittivity in F/m. The negative potential gradient
(`electricField` in JS, `electric_field` in Rust) is constant in each linear
tetrahedron and sampled at the reference centroid in quadratic elements.
See the [line ending and electrode check](PARITY.md#electrode-comparison).

- Run `node electrostatics.mjs > electrostatics.vtk` to reproduce the geometry and boundary conditions in Chrono’s electrostatics demo. It uses the corner nodes of the DC3D10 mesh, unit permittivity and electrodes at 0 and 21 V. The script checks charge balance and compares field energy with half the product of voltage and electrode charge. Use `node electrostatics.mjs --quadratic > quadratic-field.vtk` to retain all 34,147 nodes and compare the effect of element order.
- Run `node heating.mjs > heating.vtk` to heat a quadratic unit cube from 300 K with an inward flux of 4 W/m² at the top and a fixed base at 300 K. After 150 backward Euler steps the script checks the temperature against the steady solution 300 + 2z K.

```js
const prescribed = new Map(grid.sets.get("BASE").map(i => [i, 300]));
const sources = grid.surfaceFlux(topFaces, 4);
const previous = new Float64Array(grid.points.length).fill(300);
const { values, reactions } = grid.solveField({
    coefficient: 2, capacity: 4, prescribed, sources, previous, dt: 0.1
});
const vtk = grid.fieldVtk(values, "temperature_K", "heat_flux_W_m2", -2);
```

- Use a uniform positive `coefficient` for conductivity in W/(m·K) or permittivity in F/m. For transient heat flow, supply positive volumetric heat capacity in J/(m³·K), previous nodal temperatures and a time step in seconds. Pass the returned `values` as the next step’s `previous`. The mesh caches the most recent material matrices.
- Omit `previous` and `dt` for steady problems. Prescribe at least one value per connected component using zero-based node indices. Optional `sources` are integrated nodal loads in W or C. `surfaceFlux` integrates a uniform flux over selected faces, positive inward for either winding. Solver defaults are `tolerance: 1e-9` and `maxIterations: 5000`.
- `reactions` gives the additional nodal loads needed to enforce prescribed values. The returned `energy` is half the quadratic form of the conductivity or permittivity matrix. This represents electrostatic energy in joules. For heat flow, stored heat depends on the capacity matrix instead.
- `grid.gradients(values, bary)` samples each cell at the specified four barycentric coordinates, defaulting to its centroid. `fieldVtk` writes point values and scaled centroid gradients. Its default scale of −1 gives the electric field. Use negative conductivity for heat flux.
- Native Rust exposes `field::Field::new`, `Field::solve`, `diffusion::gradient` and the `MeshData` methods `surface_flux`, `quadratic_surface_flux` and `field_vtk`.

### Continuum stress materials

`field::stress::StressMaterial` holds the stress laws of the multiphysics
framework (ChMaterial3DStress): St Venant–Kirchhoff, Neo-Hookean, Ogden,
the linear and Newtonian viscous laws and parallel sums of two laws. Each
maps a deformation gradient F, and for viscous laws the spatial velocity
gradient l, to the second Piola–Kirchhoff stress in Pa, Voigt order
xx, yy, zz, yz, xz, xy. `tangent` returns C (dS = C dE) and the damping
tangent D (dS = D dĖ) on engineering strain. `energy` returns the strain
energy density of the hyperelastic laws, which the C++ classes lack; a unit
test differentiates it against the stress. det F ≤ 0, ν outside (−1, 0.5),
an Ogden term with μα ≤ 0, more than 64 Ogden terms and a missing l for a
viscous law are rejected. `thermoelastic` evaluates its stress through the
St Venant law.

```js
const { evaluate } = await createFieldStressMaterial(wasmBytes);
const r = evaluate({ kind: "neohookean", young: 1e6, poisson: 0.45 },
    [[1.1, 0.2, 0], [0, 0.95, 0], [0, 0, 1.05]]);
// r.stress, r.C, r.D, r.differenceTangent, r.energy
```

`compiledQuirks` reproduces two compiled defects: the P-wave modulus of
ChMaterial3DStressStVenant and ChMaterial3DStressNeoHookean multiplies by
(1 − 2ν) instead of dividing, and their constructors ignore the density
argument. The [field-materials](PARITY.md) replay compares 19,152 values
natively and through WebAssembly.

### Deformation on field elements

`field::deformation::internal_loads` and `krm` evaluate one element of
ChFEModelDeformation: the internal loads −Σ Bᵀ S w |J| and the Jacobian
k K + r R + m M of a four-node tetrahedron or an eight-node hexahedron with
any `StressMaterial`, at given positions and velocities. As in the class,
K holds only the material tangent Bᵀ C B (no geometric stiffness), so it is
exact at the reference state and approximate under stress. Elements with a
nonpositive reference Jacobian are rejected. In JavaScript call
`element(material, reference, positions, velocities, {k, r, m})` on
`createFieldStressMaterial`.

### Deformation models on meshes

`field::model::DeformationModel` assembles ChFEModelDeformation over
tetrahedra and hexahedra of field nodes with one material, fixed nodes,
nodal loads and the automatic gravity of the class (ChLoaderGravity with 1
to 5 points). `residual` gives the system residual per node.
`solve_static_linear` is DoStaticLinear: one solve K dx = F with the sparse
LU, so repeated calls converge as a modified Newton method.
`step_euler_implicit_linearized` is one step of
ChTimestepperEulerImplicitLinearized with the consistent mass. A failed
solve leaves the state unchanged. The sparse LU factors in the
approximate minimum degree order of the system, so its fill follows the
mesh and not the node numbers. At most 4,000 nodes, 2,000 elements and
2 million stored factor entries bound one solve. Through WebAssembly a
block of 70 × 4 × 4 hexahedra with the plastic material is accepted and a
cube of 11 × 11 × 11 is refused, both below 96 MiB
(`rust/tests/field_memory.mjs`), and one call of the Newton exports takes
at most 6e8 solves times the square of the unknowns. The
[field-model](PARITY.md) replay compares a static and two 50-step
transient runs of a compiled ChSystemNSC within 1e-11.

`solve_static` takes the `truss::StaticAnalysis` of ChSystem::DoStaticAnalysis:
the nonlinear variant is the Newton loop of ChStaticNonLinearAnalysis, with
the weighted RMS correction test of DoStaticNonlinear or the residual test,
and keeps the last iterate when it runs out of iterations.
`step_euler_implicit` is one step of ChTimestepperEulerImplicit: Newton
iterations on the velocity from the prediction x₀ + dt v₀, with the
absolute residual test and the iteration limit of `ImplicitSettings`; a
step that does not converge is kept, or refused with the state unchanged
when `accept_terminated` is off. Both return the solves and whether the
test passed. The tangent has no geometric stiffness, so the loops converge
linearly. The [field-newton](PARITY.md) replay matches the iteration
counts and converged flags of 67 compiled Newton loops exactly and the states
within 1e-11; `newton` in chrono.mjs runs a list of such operations.

A material with history keeps it in the point data of the model, one
range per element as the `matpoints_data` of ChFEModel:
`StressMaterial::Plastic` (`field::stress::plastic`) is St Venant–Kirchhoff
elasticity with von Mises flow on the Green–Lagrange strain, its plastic
strain stored per integration point and its tangent the elastic C. The
framework ships no plastic stress class, so the replay uses one written in
its generator through the hooks of ChMaterial3DStress: ComputeStress keeps
a trial and ComputeUpdateEndStep commits it. StateOnEndStep is documented
as called after the state has been updated (ChSystem.h:795), so each
commit holds the point data of the final state; the nonlinear statics also
commit after every iteration that does not stop the loop. The compiled
solvers commit the trial of their last residual instead, so a step that
ends without a fresh residual (a terminated implicit step, a linear or
linearized step, a correction test that stops) commits the state one
correction behind; `set_compiled_quirks(true)` (`compiledQuirks` in
chrono.mjs) gives that result, and the replay uses it. A solve whose final
state the material cannot evaluate is refused by default. `point_data` returns the committed
values; changing the quadrature order of an element resets them, where the
class keeps the arrays sized at the first solve and writes past them. At
most 2¹⁷ stored values (1 MiB committed, 1 MiB trial) bound one model. The
[field-point-data](PARITY.md) replay matches 50 compiled Newton loops and
the committed plastic strain of every point within 1e-10, with the plastic
part alone and on both sides of a parallel sum.

```js
const { model } = await createFieldStressMaterial(wasmBytes);
const states = model(material, nodes, elements, { fixed: [0, 1, 2, 3],
    loads: [[12, [0, -20, 5]]], gravity: { acceleration: [0, -9.81, 0], points: 1 },
    steps: 50, dt: 5e-3 });
// states[k].time, .positions, .velocities, .residual
```

### Thermal and thermo-deformation models

`field::thermal_model::ThermalModel` is ChFEModelThermal over the field
elements: hexahedra and tetrahedra of any quadrature order, one
`ThermalMaterial`, fixed temperatures and nodal heat in W.
`ThermoDeformationModel` is ChFEModelThermoDeformation: a
`DeformationModel` and a `ThermalModel` on the same nodes and elements,
coupled by the thermal stretch F_m = F / (1 + α (T − T₀)) of
`deformation::internal_loads_expanded` and `krm_expanded`; the element
conduction terms are in `field::conduction`. Both advance by
`step_euler_implicit`, the Newton loop of ChTimestepperEulerImplicit shared
with `DeformationModel`, with the temperature as a velocity-level state.
The class leaves out the cross blocks of the tangent, so each iteration
solves the thermal and the mechanical block at the same iterate, and the
stopping test takes the largest entry over both. The
[field-thermo-model](PARITY.md) replay matches the iteration counts of 60
compiled steps exactly, the states within 1e-11 and the compiled element
matrices, whose cross blocks are exactly zero. `model` and `thermoModel`
of `createFieldHeat` run them in chrono.mjs.

`ElementLoad` puts ChLoaderHeatFlux, ChLoaderHeatConvection and
ChLoaderHeatRadiation on a face, and ChLoaderHeatVolumetricSource in the
volume, of any element of a model, as a ChLoad in a ChLoadContainer: the
loaders are not stiff, so they enter the residual at each Newton iterate
and leave the tangent alone. `heat::hexa_face_load` and its companions are
ChFieldHexahedron8Face (node mapping, shape functions, area scale and
outward normal) with the Gauss rule of ChLoaderUVdistributed. The compiled
ChLoad scatter shifts the heat of a face past a fixed node onto the wrong
nodes; the default gives each node its own heat and `compiled_quirks`
repeats the compiled rows. The [field-faces](PARITY.md) replay compares the
six faces with three loaders and three orders within 1e-13 and a loaded
15-step model within 1e-11.

`field::builder::VolumeBox` is ChBuilderVolumeBox (one hexahedron per
cell) and ChBuilderVolumeBoxTetra (the six tetrahedra of a Kuhn
decomposition), placed by a frame, with the boundary faces of each side;
`add_to` puts the nodes and elements into any `VolumeModel` (the
deformation, thermal and thermo-deformation models) in the order of
AddToModel, so the side lists feed `ElementLoad::Face`.
`faces_from_node_set` and `faces_from_boundary` are the face searches of
ChSurfaceOfModel. The class keys each face for the boundary search by its
first node repeated, not its node set, so it keeps only faces whose first
node no other face starts with (14 of the 32 faces of a 3 × 2 × 2 box of
hexahedra); the default returns the whole boundary and `compiled_quirks`
the compiled set. The [field-builder](PARITY.md) replay compares both
builders, both searches and a loaded 8-step model within 1e-11;
`volumeBox` and `surfaceFaces` of `createFieldHeat` run them in
chrono.mjs.

`field::thermal_model::TemperatureLink` is ChLinkField (T(node) = offset +
rate t) and ChLinkFieldField (T(a) − T(b) = offset + rate t) on the
temperature field. The field is first order, so the link holds at the
velocity level: each Newton iteration of EULER_IMPLICIT adds dt Cqᵀ L to
the residual, tests dt |C| with it and solves the saddle-point system
[H Cqᵀ; Cq 0] for the change of temperature and multiplier; the multipliers
restart from zero each step. The fill-reducing order of the factorization
places the link rows: 2,000 nodes held by 2,000 chained links solve within
the factor limit (`field_memory.mjs`). `link_reaction` is the heat the link puts into
its node. Two reports of the class disagree with its own equations:
ChLinkField::GetReactionOnNode returns −react (the pair's node 1 gets
+react), and ChLinkFieldField::GetConstraintViolation adds the offset that
IntLoadConstraint_C subtracts, so a satisfied pair with offset 4 reports 8
(`link_violation(_, true)` repeats it). The [field-links](PARITY.md) replay
matches six steps within 1e-11 and the reactions within 1e-12; the `links`
option of `model` in `createFieldHeat` runs it in chrono.mjs.

### Thermal materials and heat loads

`field::heat` holds the conduction laws of the multiphysics framework:
`ThermalMaterial::linear` (ChMaterial3DThermalLinear, also the older
ChContinuumThermal) and `ThermalMaterial::nonlinear`, whose conductivity
and specific heat follow interpolated temperature curves. `Continuum` covers
ChContinuumPoisson3D and ChContinuumElectrostatics. `tetra_face_load`
integrates an imposed flux, convection or radiation over a tetrahedron face
with the triangle rules of ChLoaderUVdistributed and returns the heat of the
three face nodes; `tetra_volume_source` does the same for a volumetric
source. In JavaScript use `createFieldHeat`.

`compiledQuirks` reproduces two compiled defects: the Jacobian of
tetrahedron face 3 uses the edges of face 2, so a uniform flux on face 3 of
the unit tetrahedron integrates over an area of 0.5 instead of √3/2, and
radiation uses −εσ(T − T_env)⁴, which removes heat even when the
environment is hotter. The default follows the Boltzmann law that the class
documents, −εσ(T⁴ − T_env⁴). The volumetric source keeps the signed Jacobian
of the class, so a negatively oriented tetrahedron receives the opposite heat.

### Natural frequencies and transient motion

Run `node modes.mjs > modes.csv` from the extracted package to compare a 36-degree-of-freedom cantilever, its first vibration mode and the analytical solution. The two-metre beam starts with a 10 mm tip displacement in the first bending mode. That initial shape excites only the retained mode. For general loads, compare results with increasing mode counts to check convergence.

```js
import { createDynamics } from "./chrono.mjs";
const frame = await createDynamics(source, {
    nodes: [{ position: [0, 0, 0], fixed: true }, { position: [1, 0, 0] }],
    beams: [{ a: 0, b: 1, up: [0, 1, 0], ea: 2000, gj: 10, eiy: 8, eiz: 2,
              massPerLength: 2, polarInertiaPerLength: 0.02 }],
    modes: 3,
});
console.log(frame.modes.map(mode => mode.frequency));
frame.initialize({ dt: 0.001, alpha: 0.02 });
frame.step([0, -1, 0, 0, 0, 0]);
console.log(frame.state().displacement[1]);
```

- Supply one element family per model. Beams use the static frame properties plus mass per length in kg/m and polar mass moment per length in kg·m. For solids, replace `beams` with `tetrahedra`, each containing `ids` (four or ten node indices, same order throughout the model), `young` in Pa, `poisson` and `density` in kg/m³.
- For a solid, `stress(elementId, displacement, barycentric)` returns xx, yy, zz, xy, yz, xz in Pa. Use a free-coordinate vector from `state().displacement` or `harmonic(0).real`. The four barycentric coordinates default to the centroid.
- `dofs` counts free coordinates, up to 256 for these dense solvers. Skip fixed nodes in every vector. Use input node order with XYZ translations and then XYZ rotations per beam node. Solids use XYZ only. Each mode has a frequency in Hz and a mass-normalized shape. Zero-frequency rigid modes count toward the requested total. Omit `modes` to skip the eigensolve.
- `initialize({ dt, alpha, beta, hhtAlpha, displacement, velocity, load, retain })` starts at time zero with fixed step size in seconds. Initial displacement and velocity default to zero. Damping is αM + βK with α in 1/s and β in seconds, both zero by default. Set `retain` to a positive number of computed modes for modal superposition. The default uses the full system.
- `step(load)` takes the force and moment vector at the end of the step. When omitted at initialization or stepping, loads come from the original node forces and torques. `state()` returns time, displacement, velocity and acceleration in full coordinates even when modes are truncated.
- The model assumes small displacements, linear elasticity and constant matrices. The default uses consistent mass and neglects transverse shear and transverse rotary inertia. Both time integrators reuse the factorization for each step.
- In Rust, use `beam::assemble` or `solid_modes::assemble` to obtain row-major stiffness and mass matrices. Pass them to `modal::modes`, `reduction::Reduction` and `newmark::Newmark` as needed.

### High-frequency damping in transient analysis

The Hilber–Hughes–Taylor (HHT) method attenuates high-frequency numerical oscillations. Use `hhtAlpha` between −1/3 and 0 on a full model, a set of retained modes or a connected assembly. The default of zero gives Newmark average acceleration. More negative values introduce more numerical damping. Keep the time step small enough to resolve physical modes of interest.

```js
// Use the frame defined above. Apply a step load after starting at rest.
frame.initialize({ dt: 0.001, hhtAlpha: -0.25 });
for (let i = 0; i < 100; ++i) frame.step([0, -1, 0, 0, 0, 0]);
console.log(frame.state().velocity[1]);
```

- The separate `alpha` and `beta` options control physical Rayleigh damping. HHT weights the current and preceding endpoint forces, including elastic and damping forces. Supply the initial load at initialization and the new load at every step for a varying drive. The returned acceleration is the algorithmic acceleration used by the update.
- Rust callers use `newmark::Newmark::with_hht(stiffness, mass, alpha, beta, dt, hht_alpha)`. This implements fixed-step linear dynamics with constraints eliminated before integration. The Rust API rejects out-of-range HHT values. Chrono’s C++ timestepper clamps them and also supports nonlinear iterations and step control.
- Run `node hht.mjs > hht.csv` from the package to compare the energy of two cantilever modes under HHT and Newmark. From the source root, run `cargo run --locked --example hht -- path/to/hht.csv` to check the WebAssembly output against independent scalar mode equations.

### Nonlinear spring networks

Run `node duffing.mjs > duffing.csv` for a damped Duffing oscillator with a known sinusoidal trajectory. The example computes the external drive from the prescribed motion, then checks Newton convergence and second-order accuracy as the time step decreases.

```js
import { createSpringNetwork } from "./chrono.mjs";
const chain = await createSpringNetwork(source, {
    masses: [1.5, 1],
    springs: [
        { a: 0, stiffness: 80, cubic: 12000, damping: 1.6 },
        { a: 0, b: 1, stiffness: 100, damping: 0.2 },
    ],
    hhtAlpha: -0.2, tolerance: 1e-10, maxIterations: 20,
});
chain.initialize({ displacement: [0.02, 0] });
const substeps = chain.stepRamp(0.01, [0, 2]);
console.log(substeps, chain.state());
```

- Each mass moves along one axis. For extension d = xₐ − xᵦ the resisting force is k d + k₃ d³ + c (vₐ − vᵦ). Omit `b` or set it to null to connect to ground. Coefficients are nonnegative and default to zero. Use kg, m, s and N. Wasm allows up to 256 positive masses, 4,096 springs and 100 Newton corrections per step.
- The network starts at rest. `initialize({ displacement, velocity, load })` resets the clock and computes acceleration. Each omitted vector defaults to zero. `step(dt, load)` attempts a single step with the specified endpoint load, which defaults to zero. HHT numerical damping defaults to zero.
- `stepControlled(dt, load, control)` uses the previous acceleration to predict motion, then tests the force norm and weighted RMS acceleration update. It halves a failed step and tries doubling the step after five consecutive substeps of at most three corrections. Pass the returned object into the next call. It carries `stepSize`, `successfulSteps` and the options, plus `accepted`, `rejected` and total `iterations` for that interval. Defaults are `relativeTolerance = 1e-4`, `minStep = 1e-10` s and `maxAttempts = 256`. Rust uses `Network::step_controlled` with a mutable `StepControl`. Reset the controller after initialization. Loads interpolate linearly. The final step stops at the requested time. This controls Newton convergence and leaves the state unchanged if retries fail.
- `stepRamp(dt, load, maxHalvings = 6)` tries the whole interval first. If Newton fails to converge, it bisects the interval and linearly interpolates the applied force from the previous load. It returns the accepted substep count. The halving limit is 0 through 8 per branch. Any failure preserves the full prior state. Choose dt for accuracy independently of convergence.
- `state()` includes time, displacement, velocity, algorithmic acceleration, Newton correction count and maximum absolute force residual for the last accepted substep. The default tolerance is 1e-10 N and the default iteration limit is 20. Rust exposes `nonlinear::Network`, `Spring`, `Options` and `Network::step_ramp`.

### Large rotations in 3D trusses

Run `node truss-orbit.mjs > truss-orbit.csv` to rotate a stretched bar through a full circle. The example checks tension, energy, angular momentum and the predicted integration error at 80, 160 and 320 steps per turn.

```js
import { createTrussNetwork } from "./chrono.mjs";
const truss = await createTrussNetwork(source, {
    nodes: [{ position: [0, 0, 0], fixed: true }, { position: [1, 0, 0] }],
    bars: [{ a: 0, b: 1, area: 0.002, density: 1000, young: 55000 }],
});
truss.initialize({ displacement: [0.1, 0, 0], velocity: [0, 1.1 * Math.sqrt(10), 0] });
truss.step(0.001);
console.log(truss.bar(0).force, truss.state().displacement);
```

- Use the same integration settings, state and stepping methods as the scalar spring network. Pack displacement, velocity and additional load as flat XYZ triples for free nodes in input order. Displacement is relative to the original node position. Optional `gravity` and each node’s `load` persist across steps and resets.
- Both `createTrussNetwork` and `createSpatialNetwork` accept optional `mass` in kilograms and `velocity` in m/s on each node. Calling `initialize()` without arguments resets velocity to zero. You can omit elements when all free nodes carry their own positive mass.
- Each bar distributes half its mass to each end. Axial force uses the current direction and engineering strain. Optional `damping` in seconds multiplies the axial stiffness to give a viscous coefficient. `bar(i)` returns length, restLength, force (positive in tension), strain, elastic stress and mass.
- The solver recomputes the force derivative during each Newton iteration and uses pivoted LU for the resulting system. The derivative includes changes in the direction of the damping force. The model permits large rotations with linear axial elasticity. It omits bending, plasticity and contact. Coincident endpoints are invalid.
- Wasm accepts up to 4,096 nodes and 4,096 bars, with 1 to 85 free nodes. Each free node needs positive mass. In Rust, `nonlinear::Network::from_truss(&mesh, options)` snapshots a bar-only `fea::Mesh` including its current motion, starts a new clock at zero and leaves the original mesh independent. Use `truss_bar(i)` for the updated element state.

### Solids with large rotations

Use `createSpatialNetwork` for four-node tetrahedra alone or joined to bars at common nodes. The model separates rigid rotation from small elastic strain by polar decomposition. It recomputes the rotation and its derivative during the Newton solve.

```js
import { createSpatialNetwork } from "./chrono.mjs";
const model = await createSpatialNetwork(source, {
    nodes: [
        { position: [0, 0, 0], fixed: true },
        { position: [1, 0, 0], fixed: true },
        { position: [0, 1, 0], fixed: true },
        { position: [0, 0, 1] },
    ],
    tetrahedra: [{ ids: [0, 1, 2, 3], density: 1000, young: 1e6, poisson: 0.25,
        alpha: 0.8, beta: 0.001 }],
    hhtAlpha: -0.1,
});
model.step(0.001, [10, 0, -100]);
const { strain, stress, forces, dampingForces, totalForces, strainEnergyDensity } = model.solid(0);
```

- Use the truss network conventions for supports, loads, time stepping and state. Each tetrahedron contributes one quarter of its mass to each vertex. Optional `bars` add their own mass and forces. Wasm accepts up to 4,096 elements in total, 4,096 nodes and 85 free nodes.
- `solid(i)` uses the index within `tetrahedra`. Strain and stress are in the rotating element frame in xx, yy, zz, xy, yz, xz order, with engineering shear strains and stress in Pa. The arrays `forces`, `dampingForces` and `totalForces` contain the elastic forces, damping forces and their sum. Each holds four world XYZ vectors in connectivity order. Multiply `strainEnergyDensity` in J/m³ by the undeformed volume for elastic energy.
- Solids use small strains in the rotating frame. They are isotropic and elastic by default. Set an equivalent strain limit to enable perfect plasticity. Degenerate configurations cause an error and preserve the previous state. An inverted solid follows ChElementTetraCorot_4, which negates the reflection of its polar factor and continues; reduce the time step if an intermediate iterate reverses orientation.
- Native Rust exposes `nonlinear::Network::from_mesh`, `Network::solid_state`, `tetra::Corotated::strain_energy_density` and `Tetra::corotated_tangent`. The latter returns the response and the negative derivative of the restoring forces with respect to the twelve position coordinates.

Run `node solid-motion.mjs > solid-motion.csv` to simulate a regular tetrahedron rotated by 60 degrees and translating at constant speed. It expands and contracts uniformly. The example checks its stress, vertex forces, energy and motion at three time resolutions.

### Per-element Rayleigh damping

Set `alpha` in inverse seconds and `beta` in seconds on each tetrahedron in `createSpatialNetwork`. Both coefficients are nonnegative and default to zero. The mass term acts on absolute vertex velocities, so it also slows rigid translation. The stiffness term applies the reference stiffness to velocities in the rotating frame. The Newton solve accounts for changes in that frame. These physical forces are independent of the numerical damping selected by `hhtAlpha`.

Rust callers pass one `tetra::Rayleigh` value per tetrahedron to `Network::from_damped_mesh`. An empty slice gives the same undamped solids as `Network::from_mesh`. Bars keep their own damping coefficients. Use `Network::solid_damping_forces` for the viscous contribution and `Network::solid_state` for the elastic response.

Run `node solid-decay.mjs > solid-decay.csv` to compare the translating tetrahedron with analytical solutions for the decay of its center velocity and volumetric oscillation. The example disables HHT numerical damping and checks that the mechanical energy loss matches the work of the damping forces.

### Von Mises material point

Run `node plastic-cycle.mjs > plastic-cycle.csv` to preload a sample in shear, reverse the load and close a hysteresis loop. The example checks the area of the loop against plastic work and the analytical result of 1.92 MJ/m³.

```js
import { createVonMises } from "./chrono.mjs";
const point = await createVonMises(source, {
    young: 208e9, poisson: 0.3, elasticYield: 0.0015,
});
const candidate = point.trial([0, 0, 0, 0.004, 0, 0]);
const loaded = point.update(candidate.strain);
const unloaded = point.update(loaded.plastic); // unload to zero stress
console.log(unloaded.plastic, unloaded.dissipated);
```

- This standalone small-strain model follows the strain-based return mapping in `ChContinuumPlasticVonMises`. It represents perfect plasticity without hardening, rate dependence or fracture. The spatial mesh solver can use the same model for each four-node tetrahedron.
- Supply Young’s modulus in Pa, Poisson’s ratio and a positive equivalent strain limit. With shear modulus G, the corresponding yield stress is 2 G times `elasticYield`. The example gives 240 MPa. To start from a yield stress in Pa, divide it by 2 G.
- Supply **total** engineering strain in xx, yy, zz, xy, yz, xz order. Shear strains are twice their tensor components. `trial` leaves history unchanged, `update` commits a successful response, `state()` reads the last accepted state and `reset()` clears history.
- The response includes `strain`, `elastic`, `plastic`, `stress`, `equivalentStress`, `yieldStress`, `elasticEnergy` and cumulative plastic work `dissipated`. Energy densities use J/m³. The flat row-major 6 × 6 `tangent` gives stress derivatives with respect to total strain at fixed prior history. At the yield boundary the implementation uses the elastic branch.
- Rust provides `plasticity::VonMises` with the same operations and a `plasticity::State` with a two-dimensional tangent.

### Pressure-dependent yielding

Run `node confinement.mjs > confinement.csv` for a direct shear test at 0, 50 and 100 kPa of confining pressure. With zero dilatancy the normal strains remain fixed and the shear strength rises from 24.0 to 58.6 to 93.3 kPa.

```js
import { createDruckerPrager } from "./chrono.mjs";
const soil = await createDruckerPrager(source, {
    young: 50e6, poisson: 0.25, cohesion: 20000,
    phi: Math.PI / 6, inner: true, dilatancy: 0,
});
const sample = soil.update([0, 0, 0, 0.005, 0, 0]);
console.log(sample.stress[3], sample.meanStress, sample.radius, sample.yieldFunction);
```

The API shares the von Mises strain convention and history operations. Use `intercept` in Pa and dimensionless `alpha` for a direct cone, or supply Mohr–Coulomb cohesion in Pa and friction angle `phi` in radians from zero up to but excluding π/2. The inner fit (default) uses Chrono's denominator √3 (3 − sin φ). The outer fit uses √3 (3 + sin φ). Rust exposes `plasticity::DruckerPrager::new` and `from_mohr_coulomb`.

Tension is positive. The yield function is `sqrt(J2) + alpha * I1 - intercept`, where `radius` is √J2 and `meanStress` is I1/3. The equivalent von Mises threshold `yieldStress` changes with pressure. The dimensionless flow coefficient `dilatancy` ranges from zero (default) to `alpha` (associated flow). Nonassociated flow can produce a nonsymmetric tangent.

The surface and conversions follow `ChContinuumDruckerPrager`. Rust uses an implicit backward Euler correction on the cone face and a tensile cutoff at the apex even with zero dilatancy. Chrono's C++ incremental approximation can give different loading histories. The model has no hardening or fracture.

### Plastic deformation in tetrahedral meshes

Run `node plastic-impact.mjs > plastic-impact.csv` for a unit tetrahedron with a clamped base. The initial downward tip velocity drives the element beyond yield. The analytical loading and unloading curves predict 5 mm of peak compression, 1.33 mm of residual compression at zero axial force and 0.64 J of plastic work.

```js
import { createSpatialNetwork } from "./chrono.mjs";
const impact = await createSpatialNetwork(source, {
    nodes: [
        { position: [0, 0, 0], fixed: true },
        { position: [1, 0, 0], fixed: true },
        { position: [0, 1, 0], fixed: true },
        { position: [0, 0, 1] },
    ],
    tetrahedra: [{ ids: [0, 1, 2, 3], density: 1200, young: 1.2e6,
        poisson: 0.25, elasticYield: 0.002 }],
});
impact.initialize({ velocity: [0, 0, -0.3] });
for (let i = 0; i < 100; ++i) impact.step(0.0001);
const { material } = impact.solid(0);
console.log(material.plastic, material.dissipated);
```

- Assign `elasticYield` to individual tetrahedra using the strain convention above. For pressure-dependent yielding, supply `druckerPrager: { intercept: 24000, alpha: 0.23, dilatancy: 0 }` instead. Omit both options for elastic elements. The nested cone slope is independent of the element's Rayleigh coefficient `alpha`. Bars and Rayleigh damping remain available. The stiffness-proportional damping term uses the original elastic stiffness.
- Each tetrahedron has one constant strain field. `solid(i).strain` reports total engineering strain. A yielding material also exposes `solid(i).material` with the same history and tangent as the standalone point. Multiply `dissipated` by the reference volume to obtain plastic work in joules.
- Newton iterations use trial responses. A converged substep passes its plastic strain to the next substep. Failure anywhere in `stepRamp` restores the entire starting state. Calling `initialize` clears all previous history and applies the supplied initial deformation once.
- In Rust, call `Network::from_plastic_mesh(&mesh, options, &damping, &limits)` with one `Option<f64>` per solid. Use `None` for elastic elements. Pass empty slices to disable the corresponding feature across the mesh. `solid_state(i)` reports elastic strain for energy calculations. `solid_plastic_state(i)` provides the complete material response for elements with plasticity enabled.

- To mix laws in Rust, call `Network::from_material_mesh` with one `Option<plasticity::YieldLaw>` per solid. Choose `VonMises(limit)` or `DruckerPrager { intercept, alpha, dilatancy }`. Both return the common material state. The extra pressure diagnostics are available on the standalone Drucker–Prager point.

Run `node pressure-mesh.mjs > pressure-mesh.csv` to compare two tetrahedra sharing a fixed base. A downward velocity compresses the upper element and stretches the lower one. The example checks yield onset, axial forces and peak displacement against analytical predictions.

### Connected components and frequency response

Run `node components.mjs > components.csv` to split the cantilever into two three-element sections and connect them at the midpoint. Six shared coordinates and six internal modes per section replace the original 36 free coordinates. The example compares the amplitude and phase at the tip under a 1 mN cosine force from 0 to 1 Hz.

Both `createDynamics` and `createAssembly` expose `harmonic(frequency, { load, alpha, beta })`. Frequency is in Hz. The last argument is optional and uses the original nodal loads and zero damping by default. The returned `real` and `imaginary` vectors describe the steady displacement Re(x exp(iωt)). Use `Math.hypot(real[i], imaginary[i])` for amplitude and `Math.atan2(imaginary[i], real[i])` for phase in radians. Zero Hz gives static equilibrium. Singular systems, including exact undamped resonances, throw a RangeError. The solve leaves the time history unchanged.

```js
// left and right each contain nodes and beams. The left root is clamped.
const shared = [0, 1, 2, 3, 4, 5];
const model = await createAssembly(source, {
    modes: 4,
    parts: [
        { ...left, boundary: [12, 13, 14, 15, 16, 17], connect: shared, retain: 6 },
        { ...right, boundary: shared, connect: shared, retain: 6 },
    ],
});
const response = model.harmonic(0.12, { alpha: 0.05, beta: 0.002 });
const [leftReal, rightReal] = model.expand(response.real);
```

- Each part is a beam frame or tetrahedral mesh. List its local free coordinate indices in `boundary`. Match each to a global index in `connect`. Indices start at zero with no gaps globally. A global index may appear once per part. Shared indices enforce equality, so match the physical point, axis and units across parts.
- Craig–Bampton reduction retains the boundary coordinates and `retain` fixed-interface vibration modes. Zero modes gives static Guyan condensation. Fixing the boundary must restrain every interior mechanism. Truncation can change the response to interior loads. Increase the retained count to check accuracy.
- Each part before reduction and the final assembly support up to 256 coordinates apiece. Global vectors contain boundary coordinates by global index, then private modes in part order. `projectLoad([leftForce, rightForce])` converts full local load vectors to a global load, summing shared contributions. Apply a shared load once. `expand(globalVector)` returns one full free-coordinate vector per part.
- The top-level `modes` count requests frequencies and mode shapes of the assembled system. The same Newmark, HHT and modal superposition API applies to these global coordinates. Rust callers can use `cms::Component`, `assembly::Assembly` and `harmonic::solve`; `cms::CmsAssembly` is the floating-frame reduction of `ChCmsAssembly`.

### Bond-based peridynamics

For projectile impacts set `contact.projectileEnvelopes` to
`[nodeEnvelope, sphereEnvelope]` in metres. In Rust call
`System::set_projectile_envelopes` after setting contact and before
stepping. This enables scalar Bullet sphere queries on exposed nodes.
Approaching particles can receive impulses before overlap. Use
`sim.damage()` for counts of intact, fractured and broken bonds and
`firstFractureTime` and `firstBreakTime`. The fractured count includes
broken bonds. Times refer to accepted step ends and start as `null`.

Run `node fracture.mjs > fracture.csv` to compare two pairs of particles with different initial velocities. One pair oscillates for a full period and the other breaks in tension. The example checks the discrete analytical motion, force, recoverable energy and time of fracture.

```js
import { createPeridynamics } from "./chrono.mjs";
const sample = await createPeridynamics(source, {
    young: 12000, density: 1200, horizon: 0.15, damping: 0, maxStretch: 0.02,
    nodes: [
        { position: [0, 0, 0], volume: 0.001, fixed: true },
        { position: [0.1, 0, 0], volume: 0.001, velocity: [0.3, 0, 0] },
    ],
});
for (let i = 0; i < 200; ++i) sample.step(0.0001);
const { nodes, bonds, elasticEnergy } = sample.state();
console.log(nodes[1].position, bonds[0].broken, elasticEnergy);
```

- For solids, initial positions define the stress-free reference cloud. Every distinct pair at or within the horizon (m) gets a permanent index. Coincident initial points are invalid. Node mass equals density (kg/m³) times reference volume (m³). Fixed nodes have zero velocity. Wasm supports up to 100,000 nodes and 1,000,000 initial bonds or current liquid pairs.
- The modified micro-brittle law follows `ChMatterPeriBB` with Poisson's ratio 1/4. For initial length L, volumes V and neighborhood volumes W including each node itself, the stiffness is `6 E Va Vb (1/Wa + 1/Wb) / L²`. Axial damping equals stiffness times `damping` (default 0.001 s). The default relative tensile stretch limit is 1e30.
- By default, `step(dt, loads)` uses symplectic Euler. Choose a small stable time step in seconds. Optional loads are a flat XYZ force array in newtons per node. Gravity defaults to zero. The return value counts newly broken bonds.
- `state()` reports internal forces including fixed support forces, energy in joules and pending fractures. For explicit micro-brittle bonds, when the initial stretch of a step exceeds the limit, the bond exerts one final force before breaking. Both endpoints become boundary nodes and by default the next force evaluation excludes the broken bond from their neighborhood volumes. Broken bonds remain visible and never reconnect. Enable contact as described below to detect collisions between fragments.
- Rust exposes `peridynamics::System::new(nodes, material, horizon, gravity)`, `step(dt, loads)` with a slice of force vectors, and the cached `response()`. Invalid steps leave the full state unchanged.

#### Axial springs and dashpots

Run `node spring-chain.mjs > spring-chain.csv` to compare a nine-node chain against the discrete solution for two vibration modes. The example checks displacement, speed, force and stored energy at 401 sample times.

```js
const chain = await createPeridynamics(bytes, {
    nodes, density: 1000, horizon: 0.11,
    springs: { stiffness: 10000, damping: 10, maxStretch: 0.05 }
});
```

Rust exposes `System::new_springs(nodes, springs, horizon, gravity)` with a `peridynamics::Springs` material. Each initial neighbor pair follows `ChMatterPeriSprings`. Tension equals stiffness (default 100 N/m in JS) times extension plus damping (default 10 N·s/m) times axial relative speed. This explicit model uses constant bond coefficients. Omit `maxStretch` (Rust `max_stretch: None`) for unbreakable springs.

With a limit the springs follow ChMatterPeriSpringsBreakable. By default forces are in newtons and a broken spring drops only its own force. `System::set_compiled_quirks(true)` (JS `springs: { maxStretch, compiledQuirks: true }`) gives the compiled class: each spring force is divided by the volume of its node, although ChNodePeri documents F_peridyn as a force and ChPeridynamics applies it as one, and a spring that breaks sets the whole force of both endpoints to zero, including the forces that springs earlier in bond order put there. The C++ visits springs in its hash-map order, so with several springs per node its results depend on node addresses. One step after a break the C++ erases the bond inside its range loop (ChMatterPeriSprings.cpp:71); the compiled two-node run of [peri-springs-breakable](tests/peri-springs-breakable.csv) crashes there, so the table stops at the break. Native and Wasm replays agree with it to 6e-17 m, 2e-16 m/s and 6e-14 relative force.

When extension divided by rest length exceeds the limit, the spring immediately contributes zero force and energy. The next successful step commits the break and marks both endpoints as boundary nodes. Two details differ from C++ `ChMatterPeriSpringsBreakable`. Rust accumulates equal and opposite forces in newtons without dividing by particle volume, and breaking a spring preserves the forces from all other springs at both endpoints.

#### Experimental compressible liquid

Run `node liquid.mjs > liquid.csv` to follow three sliding layers of particles. The example disables pressure to isolate viscous dissipation. It checks density against a direct sum over all 27 particles, tracks momentum and compares the loss of kinetic energy with discrete viscous work.

```js
const fluid = await createPeridynamics(bytes, {
    nodes, density: 1000, horizon: 0.04,
    liquid: { viscosity: 0.01, pressureStiffness: 100 }
});
fluid.step(0.0001);
const fields = fluid.liquidState();
```

Rust exposes `System::new_liquid(nodes, Liquid { density, viscosity, pressure_stiffness }, horizon, gravity)` and `response().liquid`. Each particle reports current density (kg/m³), gauge pressure (Pa) and volume (m³). Mass stays fixed at reference density times initial volume. The values above show the JS defaults for dynamic viscosity (Pa·s) and pressure stiffness (m²/s²). Both must be nonnegative. Each explicit step rebuilds the neighbor list within the horizon. There are no permanent bonds. Choose a time step small enough to resolve pressure waves and viscous relaxation. The energy report excludes fluid compression energy.

The C++ `demo_PERI_fluid` disables its untested `ChMatterPeriLiquid` simulation, and its header marks the class as not ready. By default this adaptation makes several changes. The poly6 sum includes the particle itself and weights each neighbor by its own mass, keeping isolated densities positive. Pressure equals stiffness times the difference between local and reference densities, including negative pressures below the reference density. The pressure gradient uses a unit direction. Both pressure and viscosity multiply the two current particle volumes and apply equal and opposite forces in newtons. Viscosity opposes relative motion. These changes affect numerical results.

Set `compiled_quirks: true` (JS `liquid: { compiledQuirks: true }`) to reproduce the compiled class term by term: no self term in the density, each node's own mass in the sum, the spiky gradient times the unnormalized separation, endpoint forces that differ when volumes differ, and a viscous force along `v_a − v_b` on the lower-index node, which pushes velocities apart. A node with no neighbor has zero volume and no force; the C++ divides zero by zero when such a node keeps a stale bond. The C++ orders each pair by node address. [peri-materials](tests/peri-materials.csv) records that order and the replay sorts nodes by it.

[peri-materials](tests/peri-materials.csv) runs twelve semi-implicit Euler steps of the compiled ChMatterPeriSprings, ChMatterPeriLinearElastic (from Poisson's ratio and from the shear modulus), ChMatterPeriBB and ChMatterPeriLiquid on one twelve-node cloud with a fixed node and gravity. Native and Wasm replays agree with it to 2e-16 m in position, 6e-15 m/s in velocity and 4e-13 relative in force, with the liquid in `compiled_quirks` mode.

#### State-based linear elasticity

Run `node dilatation.mjs > dilatation.csv` to compare uniform expansion with a deformation that stretches one axis and compresses another. The eight-node cube oscillates at two distinct frequencies when the Poisson ratio differs from 0.25. Each case checks strain, force and energy against the discrete analytical solution.

```js
import { fillPeridynamics, createPeridynamics } from "./chrono.mjs";
const cube = await fillPeridynamics(source, {
    type: "box", lengths: [0.2, 0.2, 0.2], spacing: 0.1, horizonFactor: 1.2,
});
for (const node of cube.nodes) node.velocity = node.position.map(x => x * 0.5);
const solid = await createPeridynamics(source, {
    ...cube, young: 1.2e6, density: 1200, linearElastic: { poisson: 0.4 },
});
solid.step(0.00001);
const { weightedVolume, dilatation, elasticEnergy } = solid.linearState()[0];
```

- `linearElastic` selects the ordinary state-based model from `ChMatterPeriLinearElastic`. Supply a Poisson ratio strictly between −1 and 0.5. Bulk and shear stiffness then govern volume change and distortion independently.
- The influence of a neighbor is the horizon divided by its rest distance. Weighted volume sums the influence times squared rest distance and neighbor volume (m⁵). Dilatation is dimensionless. Isolated nodes have zero weight and zero elastic response.
- Chrono averages force densities from both endpoints. The reported nodal energy in joules follows that convention, including a volumetric contribution of `V K θ² / 4` for volume V, bulk modulus K and dilatation θ. The nodal energies sum to the system's elastic energy.
- This model uses explicit steps and fixed neighborhoods. It supports contact and obstacles. Omit `implicit`, `maxStretch`, nonzero damping and reference normalization. The C++ force routine does not apply viscous damping or initiate fracture.
- Rust callers use `System::new_linear(nodes, material, horizon, gravity)` with `LinearElastic { young, density, poisson }` or `LinearElastic::from_shear(young, density, shear)`. Read `response().fields` for the nodal results.

#### Generating particle clouds

Run `node fill.mjs > fill.csv` to inspect the original fracture-demo block and a rotated sphere. The block has 7,500 nodes, 2,210 exposed nodes and 61,499 bonds. Run `node block-impact.mjs > block-impact.csv` to simulate the initial 16 ms of the strike with the original block dimensions, material, sphere, floor and time step. The example checks the arrival time and momentum transfer. It uses the Rust contact solver and stops before floor impact. It does not establish numerical equivalence to the C++ trajectory.

```js
import { fillPeridynamics, createPeridynamics } from "./chrono.mjs";
const cloud = await fillPeridynamics(source, {
    type: "box", lengths: [3, 1.5, 3], spacing: 3 / 25,
    position: [0, -3.4, 0], horizonFactor: 1.6, collisionFactor: 0.4,
});
const block = await createPeridynamics(source, {
    ...cloud, young: 3e9, density: 1000, damping: 0.00001, maxStretch: 0.005,
});
```

The returned `nodes`, `horizon` and `contact` can be edited before creating a system. Node volumes sum to the full volume of the shape. Set density to total mass divided by total volume. Horizon and contact radius default to 1.6 and 0.3 times spacing. The optional `position` and scalar-first quaternion `rotation` transform local samples to world space.

| Type | Dimensions in meters | Sampling and boundaries |
| --- | --- | --- |
| `box` | Full `lengths` along X, Y and Z | Chrono's cell centers start half a spacing from each negative face. Counts truncate, leaving unused space at positive faces. The outer layers are exposed. |
| `sphere` | `radius` | Keep cell centers strictly inside. Expose centers less than 0.866025 spacings from the surface. |
| `cylinder` | `radius` and full `height` along local Z | The general grid sampler fits the bounding dimensions and clips to the cylinder. Set boundary flags manually. |
| `points` | Array of local XYZ `points` and total `volume` in m³ | Keep input order. Set boundary flags manually. |

Box `randomness` from 0 to 1 adds a positive random offset along each local axis, scaled by spacing. The 32-bit `seed` restarts the ported ChRandom stream as `ChRandom::SetSeed(seed)` does, and each node draws z, y, then x, the order in which GCC evaluates the C++ vector arguments. [peri-fill](tests/peri-fill.csv) replays FillBox (plain and jittered), FillSphere and Fill from the compiled class. Fill leaves the volume size at its 0.01 default and marks no boundary. Clouds are limited to 100,000 distinct nodes. Sphere and cylinder grids allow up to 800,000 candidates before clipping.

`Fill::layered_box(lengths, randomness, seed, thicknesses, compiled_quirks)` (JS `fillPeridynamicsLayers`) is the layered FillBox: the box nodes split along local x into layers of the given thicknesses, each node with its layer and, when its cell overlaps the end of its layer, the next layer, with half the node volume. The C++ keeps the full mass on such a node, while `System` derives mass from volume. By default the layer ends are the summed thicknesses and a cell must cross an end to be shared. `compiled_quirks` gives the compiled C++: the end of layer i is thickness i - 1 plus thickness i (ChPeridynamics.cpp:294), a cell that only touches an end is shared (ChPeridynamics.cpp:308), and nodes past every end keep the layer of the previous cell. A last-layer cell that reaches its end makes the C++ read past its layer list (ChPeridynamics.cpp:311), so that input is rejected. [peri-fill-layers](tests/peri-fill-layers.csv) replays three layers. `System::new_composite` runs the layers as one matter each.

`System::new_composite(nodes, masses, parts, horizon, gravity)` (JS `createPeridynamicsComposite`) runs several ChMatterPeriBB matters on one cloud, as `ChPeridynamics::AddMatter` does: each `Part` holds a micro-brittle `Material` and the indices of its nodes, and bonds only the pairs of its own nodes within its horizon (`Part::horizon`, the horizon of its nodes as `ChPeridynamics::Fill` sets it from the spacing, or else the system horizon), so a node shared by two parts (the interface of the layered FillBox) carries the bonds of both, a pair of shared nodes is bonded once per part, and nodes of different parts interact only through contact. Each part normalizes its stiffness with its own intact family volumes, and each node has its own mass in kg (FillBox keeps the full mass on a half-volume shared node); `Bond::material` and `System::parts` name the part of each bond. At most 64 parts. The C++ also lets two exposed nodes joined by an intact bond collide, which double-counts the compression the bond already carries; by default the port excludes such pairs, for one matter as for several, and `System::set_contact_quirks(true)` (JS `contact.compiledQuirks`) gives the compiled contact. The Wasm export takes at most 1,000,000 node indices in all parts together. The [test](tests/peri_composite.rs) replays 50 steps of four scenes against the compiled ChPeridynamics; the fourth fills two matters with horizons of 0.375 and 0.775 m. A composite has one contact material and one collision radius for all its parts, where the C++ keeps one contact surface per matter (a node shared by two matters takes the surface of the first matter added) and one collision radius per node.

Rust provides `peridynamics::Fill::new(spacing).generate(shape)` with `Shape::Box`, `Sphere`, `Cylinder` and `Points`. Pass the returned nodes and horizon to the system constructor. Use `cloud.collision_radius` when enabling contact.

#### Implicit bonds and partial fracture

Run `node implicit-bond.mjs > implicit-bond.csv` to compare a stiff damped oscillator with the analytical backward Euler and continuous solutions. The example separates energy lost to the damper from numerical damping. A large step can remain stable while significantly suppressing oscillations. Check accuracy by repeating with smaller steps.

Pass these options to `createPeridynamics` alongside the nodes and elastic properties.

```js
const damage = {
    maxStretch: 0.02,
    implicit: { breakStretch: 0.05, tolerance: 1e-10, maxIterations: 200 },
};
```

- Rust uses `System::new_implicit(nodes, material, horizon, gravity, options)` with `peridynamics::Implicit { break_stretch, tolerance, max_iterations }`. In JavaScript, `implicit: {}` defaults to complete breakage at `maxStretch` and the solver settings shown above.
- This mode follows the compliant constraints in `ChMatterPeriBBimplicit`. It fixes the bond direction for one step of length h. A bond of stiffness K and damping coefficient d uses compliance `1 / (K h (h + d))` and velocity bias `extension / (h + d)`. Projected successive over-relaxation solves for impulses. The tolerance is an absolute velocity residual in m/s. Failure to converge leaves motion, damage and time unchanged. [peri-bb-implicit](tests/peri-bb-implicit.csv) replays the compiled class (Euler implicit linearized, PSOR to 1e-15) on twelve nodes without fracture and through fracture and breaks; native and Wasm agree to 6e-17 m and 8e-16 m/s. The compiled run with breaks crashes one step later, where Setup erases broken bonds inside its range loop (ChMatterPeriBBimplicit.cpp:131); here broken bonds stay in the list.
- At the start of a step, stretching beyond `maxStretch` permanently removes tensile strength. The bond can still resist compression. Stretching beyond `breakStretch` removes its constraint altogether. Both transitions can happen together. With the default normalization, fractured neighbors drop out of the next neighborhood volume calculation. Only complete breaks mark boundary nodes and count toward the return value of `step`.
- `state()` adds `pendingBreaks` and a `fractured` flag per bond. A fully broken bond has both flags set. Forces are instantaneous estimates from current extension and axial velocity. They can differ from the average force exerted by the implicit impulse over a step.

#### Fragment contact

Run `node fragments.mjs > fragments.csv` to separate two particles, reverse their motion with a short force pulse and measure their rebound. The example checks the impulse against the analytical prediction from the masses, approach speed and restitution.

For a cloud with 0.1 m spacing, add the following option to `createPeridynamics`.

```js
const contact = {
    radius: 0.049, friction: 0.5, restitution: 0.8,
    bounceThreshold: 0.15, recovery: 0.2, maxRecoverySpeed: 0.6,
};
```

Contact is off by default. Set `boundary: true` on initially exposed nodes. Complete bond breaks automatically expose both endpoints starting with the next step. The solver checks touching or overlapping boundary spheres, skips fixed pairs and excludes pairs directly connected by any unbroken bond. Partially fractured bonds already provide compression. The model uses translational degrees of freedom only. The particles have no rotational degrees of freedom. Collision detection is discrete. Choose a step small enough to resolve approach and prevent tunneling.

- `radius` is in meters. Restitution defaults to zero. Other defaults match the example. Restitution applies above `bounceThreshold` in m/s. Overlap recovery ignores the first micrometer, corrects a fraction `recovery` per step and is capped at `maxRecoverySpeed` in m/s.
- The solver applies Coulomb friction and restitution alongside implicit bond constraints, or after computing the free velocity from explicit forces. Explicit mode allows 200 contact sweeps with a velocity tolerance of 1e-10 m/s. Implicit mode uses the supplied solver settings. Wasm allows 250,000 candidate boundary pairs per step.
- `impacts()` returns positive normal impulse contacts from the last accepted step. Each record contains node indices `a` and `b`, the normal from a to b, initial penetration in meters and the total impulse on b in N·s. The impulse on a is equal and opposite. These impulses are separate from the bond forces in `state()`. Failed steps preserve the previous records.
- Rust callers use `System::set_contact(Contact { radius, material }, &flags)` before stepping, with a `physics::Nsc` material. Supply one Boolean per node or an empty slice to use the nodes' existing boundary flags.

#### Sphere impact and fixed supports

Run `node striker.mjs > striker.csv` for a small version of the loading setup in `demo_PERI_fracture.cpp`. A heavy sphere strikes a 75-node block on a fixed floor. The example tracks the sphere's momentum against the contact impulses and checks the momentum of all moving bodies against gravity and the reaction from the floor.

Supply `obstacles` alongside `contact` in the options to `createPeridynamics`. The following dimensions are in meters.

```js
const obstacles = [
    { type: "sphere", position: [0, 0, 0.105], velocity: [0, 0, -5],
      radius: 0.03, mass: 0.5 },
    { type: "box", position: [0, 0, -0.025], lengths: [1, 1, 0.05] },
];
```

- Spheres have uniform density, mass in kg and inertia 2mr²/5. They respond to gravity, normal impulses and frictional torque. Initial velocity (m/s) and world spin (rad/s) default to zero. Boxes are fixed, with full side lengths and an optional scalar-first rotation quaternion.
- Boundary nodes interact with both shapes. Spheres also collide with each other and boxes. All pairs use the same contact material. `obstacles()` returns current states in insertion order. In `impacts()`, obstacle indices start at the node count. A reported impulse acts on endpoint b.
- In Rust, call `set_obstacles` with up to 256 `Obstacle::Sphere` or `Obstacle::Box` entries after configuring contact and before stepping. Wasm limits obstacle contacts to 250,000 per step.
- This scaled example uses its own material and loading parameters. Recomputing neighborhood volumes after fracture can increase the stiffness of surviving bonds and their stored energy. Check the energy balance for your parameters, especially with light damping.

#### Bond stiffness and mechanical energy

Run `node striker.mjs --compare > bond-energy.csv` to repeat the same lightly damped impact with two stiffness conventions. Both runs use 10 µs of stiffness-proportional damping, 20 µs time steps and 20% contact overlap recovery. The script independently reconstructs the energy from the bond geometry, motion and masses.

| `createPeridynamics` option | Neighborhood volume used for stiffness | Peak energy | Final energy |
| --- | --- | ---: | ---: |
| `normalization: "intact"` (default) | Current intact neighbors, following Chrono | 13.94 J | 12.94 J |
| `normalization: "reference"` | Original neighbors, fixed before stepping | 7.49 J | 5.44 J |

Both start at 7.49 J. The default law can raise a surviving bond's stored energy even at unchanged extension when neighboring bonds break. Reference normalization removes that source of energy gain. It changes the constitutive response and can change which bonds fail. Neither option guarantees monotonic energy under time integration or contact correction.

In Rust, call `system.set_normalization(Normalization::Reference)` before stepping. This setting applies to explicit forces and implicit constraints. Both Rust and JavaScript expose `energy()` with `translation`, `rotation`, `potential`, `elastic` and `total` in joules. Gravitational potential is zero at the world origin and includes fixed nodes. The total includes moving spheres and excludes accumulated external work and dissipated energy.

### Granular particles

Use `createDem` from `chrono.mjs` for equal spheres in a closed, stationary box. The six walls use the same compliant Hertz law and signed normal damping as the particles. Supply radius in metres and mass per particle in kg. Choose either explicit stiffness in N/m and damping in inverse seconds or elastic material properties. Choose a step small enough to resolve collisions.

```js
import { createDem } from "./chrono.mjs";
const source = await WebAssembly.compileStreaming(fetch("./chrono_rs.wasm"));
const grains = await createDem(source, {
    radius: 0.05, mass: 0.1, stiffness: 10000, damping: 20,
    min: [-1, -1, 0], max: [1, 1, 2],
    particles: [{ position: [0, 0, 0.05] }, { position: [0, 0, 0.148] }],
});
await grains.step(0.0001, 100);
console.log(grains.time, grains.particle(1));
grains.dispose();
```

#### Time integration and fixed grains

Select the method when creating the solver. Rust uses `Dem::set_integrator` and `dem::Integrator`. The method names below work on both Wasm and WebGPU.

| `integrator` | Position update over one step |
| --- | --- |
| `"centeredDifference"` (default) | Use the updated velocity, preserving the original Rust behavior. |
| `"forwardEuler"` | Use the starting velocity. |
| `"extendedTaylor"` | Add half the acceleration times the squared step to the Euler position. |
| `"chung"` | Use both the current and previous acceleration. Keep the step size constant. |

The first three methods advance velocity and spin with the current acceleration. Chung weights the current and previous accelerations by 1.5 and −0.5 for those updates, and by 28/27 and 1/2 − 28/27 for the position correction. Its history starts at zero. All four follow the time updates in `ChDemSMC.cuh` and use continuous SI coordinates without CUDA's integer position rounding.

Set `fixed: true` to keep a grain's center, velocity and spin constant. Its prescribed motion still drives friction on moving grains. Two fixed grains ignore each other. A fixed grain can still load a wall. This example drops a grain onto a spinning support.

```js
const bed = await createDem(source, {
    radius: 0.05, mass: 0.1, stiffness: 50000, damping: 600, integrator: "chung",
    min: [-0.5, -0.5, -0.5], max: [0.5, 0.5, 0.5],
    friction: { mode: "multi", coefficient: 0.3, stiffness: 15000, damping: 300 },
    particles: [
        { position: [0, 0, 0], fixed: true, angularVelocity: [0, 6, 0] },
        { position: [0, 0, 0.105], velocity: [0, 0, -1] },
    ],
});
await bed.step(0.00005, 200);
const speedX = bed.particle(1).velocity[0];
const spinY = bed.angularVelocity(1)[1];
console.log(bed.integrator, bed.isFixed(0), speedX, spinY);
bed.dispose();
```

Rust also allows `set_fixed(id, fixed)` and `is_fixed(id)` during a run. Switching to Chung resets acceleration history for all grains. Changing a grain's fixed flag resets its own history of acceleration. Native and Wasm checkpoints preserve the method, both Chung accelerations, fixed flags and active contact springs. The original format is unchanged when the new options are omitted.

Run `node integrators.mjs chrono_rs.wasm integrators.bin > integrators.csv` in the package to compare 41 samples across all four methods. Run `cargo run --locked --example integrators -- path/to/integrators.bin path/to/integrators.csv` from the source root to check the trajectories and resume the Chung run at 10 ms.

#### Moving boundary planes

Add infinite planes inside or outside the box. Planes, cylinders, cones, boundary spheres and triangle meshes share a limit of 64 additional boundaries. The normal points toward the allowed half-space and is normalized on insertion. The signed gap is the grain center's distance along that normal. A gap smaller than the radius activates contact. Set `velocity` in m/s and `spin` in rad/s about the normal through `position`, following the right-hand rule. Both default to zero.

```js
const lift = await createDem(source, {
    radius: 1, mass: 2, stiffness: 200, damping: 4, gravity: [0, 0, 0],
    min: [-5, -5, -5], max: [5, 5, 5],
    planes: [{ position: [0, 0, 0], normal: [0, 0, 1], velocity: [0, 0, 0.5] }],
    particles: [{ position: [0, 0, 0.75] }],
});
await lift.step(0.01);
const floor = lift.plane(0);
console.log(lift.planeCount, floor.position, floor.force);
lift.dispose();
```

The plane advances 5 mm. Its reaction is −27 N along Z, from 25 N of compression and 2 N of damping. Each step evaluates contacts at the starting position, then translates the plane. The returned force sums the reactions on that plane during the last step of the batch. Rejected batches leave positions, forces and history unchanged. `wallForces()` continues to report only the six box faces.

- In Rust use `Dem::add_plane(dem::Plane { position, normal, velocity, spin })`, `planes()` and `plane_forces()`. Plane IDs follow insertion order. Native and Wasm checkpoints preserve motion, geometry and reactions.
- Planes use the box wall material, adhesion and rolling resistance. Each contact has its own shear history. Surface translation contributes to tangential slip, and the projected contact point sets the lever arm for both slip and torque. Chrono's CUDA plane law omits tangential translation in slip and uses the full radius for shear torque. Spin about the surface normal only affects slip.
- Run `node platen.mjs chrono_rs.wasm platen.bin > platen.csv` in the package to compress three grains between rotating plates. At 40 ms the gap reaches 48 mm and the two reactions have opposite vertical components of 30.39 N each. From the source root use `cargo run --locked --example platen -- path/to/platen.bin path/to/platen.csv` to verify the samples and resume at 20 ms.

#### Cylindrical chambers and conical walls

Use `cylinders` and `cones` to add Z-axis boundaries. A single grain can load both at once. This example places a stationary grain 0.75 m from each surface. The outer cylinder spins, and the cone supports the grain from below.

```js
const chamber = await createDem(source, {
    radius: 1, mass: 2, stiffness: 200, damping: 4, gravity: [0, 0, 0],
    min: [-10, -10, -10], max: [10, 10, 10],
    friction: { mode: "multi", coefficient: 1, stiffness: 200, damping: 0 },
    cylinders: [{ center: [0, 0, 0], radius: 4, spin: 2 }],
    cones: [{ tip: [0, 0, 0], slope: 0.75, hmin: 1, hmax: 5 }],
    particles: [{ position: [3.25, 0, 3.375] }],
});
await chamber.step(0.01);
const barrel = chamber.cylinder(0);
const hopper = chamber.cone(0);
const velocity = chamber.particle(0).velocity;
console.log(barrel.force, hopper.force, velocity);
chamber.dispose();
```

The reactions are [25, −8, 0] N and [15, 0, −20] N. The grain leaves the first step with velocity [−0.2, 0.04, 0.1] m/s. Both boundaries accept an optional `velocity` in m/s and an `outward` flag that defaults to false. They use the wall contact parameters and adhesion. The six box faces remain active.

- **Cylinder.** The surface extends along the entire Z axis through `center`. Add planes for end caps. Contact requires the radial distance from the surface to be less than one grain radius on either side. The normal points inward for a chamber. Set `outward: true` for a solid core. `spin` is about positive Z in rad/s. The speed at the wall equals the radius times the spin. Rolling resistance uses relative angular velocity.
- **Cone.** Supply a finite nonzero slope, the rise in Z per unit radial distance from `tip`. The grain center must lie strictly between the world heights `hmin` and `hmax`, which translate with the tip. Contact projects onto the generator line through the tip, following `ChDemBoundaryConditions.cuh`. The normal points from the projection toward the grain. The `outward` flag reverses only the elastic force. Cone contacts have no shear or rolling resistance. On the axis the solver selects positive X as the radial direction. Exactly on the generator it chooses the normal with a positive Z component.
- **History and reactions.** IDs start at zero separately for each shape. Use `cylinderCount`, `coneCount`, `cylinder(id)` and `cone(id)`. In Rust use `add_cylinder(dem::Cylinder { center, radius, outward, velocity, spin })` and `add_cone(dem::Cone { tip, slope, hmin, hmax, outward, velocity })`. Read `cylinders()`, `cones()`, `cylinder_forces()` and `cone_forces()`. Native and Wasm checkpoints retain motion, reactions and active cylinder shear springs.
- **Differences from CUDA.** The port subtracts boundary translation in both contact laws, uses the projected lever arm for cylinder slip and torque, and counts each wall reaction once. The original cylinder material routine uses the absolute grain speed for damping. The port extends the material law to frictionless cones. Cylinder spin and the deterministic choices at singular points are also extensions.

Run `node chamber.mjs chrono_rs.wasm chamber.bin > chamber.csv` in the package to drive three grains around a stationary core with a rotating outer wall. This isolates the cylindrical boundary from Chrono’s mixer demo and omits the blade mesh. At 100 ms the grains travel at 0.299 m/s with a spin of 12.20 rad/s. The example verifies the initial normal and friction loads and checks for rolling at both surfaces. From the source root run `cargo run --locked --example chamber -- path/to/chamber.bin path/to/chamber.csv` to check all 41 samples and resume from 50 ms.

#### Dynamic boundary spheres

Use a boundary sphere to drop an impactor onto grains or to prescribe a spinning surface. Each sphere has its own positive radius and mass. It interacts with grains only. It can pass through box faces and other boundaries, including other boundary spheres. Use a grain for a ball that must collide with the box.

```js
const impact = await createDem(source, {
    radius: 1, mass: 2, stiffness: 200, damping: 0, gravity: [0, 0, 0],
    min: [-10, -10, -10], max: [10, 10, 10],
    spheres: [{ center: [0, 0, 0], radius: 3, mass: 6 }],
    particles: [{ position: [3.5, 0, 0] }],
});
await impact.step(0.01);
const speed = impact.particle(0).velocity[0];
const first = impact.sphere(0);
await impact.step(0.01);
const next = impact.sphere(0);
impact.dispose();
```

The grain gains 0.25 m/s along X. The first reaction is −50 N along X, while the sphere is still at rest. On the next step its X velocity reaches −1/12 m/s and its X coordinate reaches −1/1200 m.

- **State.** Supply `center` in metres, `radius` in metres and `mass` in kg. Optional world-space `velocity` and `angularVelocity` default to zero. Set `fixed: true` to hold the center, velocity and spin constant while using those rates in the contact law. Read `sphereCount` and `sphere(id)` for the current state, force in N excluding gravity and torque about the sphere center in N·m. In Rust use `add_sphere(dem::Sphere { center, radius, mass, velocity, angular_velocity, outward, fixed })` and read `spheres()`, `sphere_forces()` and `sphere_torques()`.
- **Timing.** Each free sphere first updates its velocity from gravity and the previous reaction, moves using that velocity and updates its spin using the previous torque and inertia `0.4 * mass * radius²`. Initial reactions are zero. Contacts with the grains then produce the next reactions. This order is independent of the grain integrator. For momentum balances with a constant step `dt`, include the pending linear impulse `dt * force` and angular impulse `dt * (center × force + torque)`. Native and Wasm checkpoints preserve these reactions and active shear springs.
- **Contact.** The normal points from the sphere center to the grain, with positive X for coincident centers. Leave `outward` false for ordinary repulsion. As in Chrono’s coefficient law, true reverses only the elastic term. For grain radius `r`, boundary radius `R` and center distance `d`, the coefficient law uses the grain mass and scales contact by `sqrt(2 * (r + R - d) / (r + R))`. The material law uses the grain radius and reduced mass, even for a fixed boundary. Both use wall adhesion, sliding friction and rolling resistance.
- **Differences from CUDA.** This port keeps continuous centers and applies the sign flag to both laws. It uses each body's angular velocity at a common contact point, a distance `d * R / (r + R)` from the sphere center. Tangential forces act at that point and rolling couples are equal and opposite. The original sphere routine uses the grain's linear velocity in one rotation term and different arms and torque signs. Expect differences for sliding and spinning contacts.

Run `node impactor.mjs chrono_rs.wasm impactor.bin > impactor.csv` in the package to bounce an 80 g sphere off two free grains. At 10 ms, the checkpoint retains 16.82 N of vertical force and 0.0373 N·m of torque about Y. From the source root run `cargo run --locked --example impactor -- path/to/impactor.bin path/to/impactor.csv` to check all 41 samples, including the restart during contact.

#### Prescribed triangle meshes

A mesh can act as a conveyor, paddle or support. Give it local vertices in metres, zero-based triangle indices and a positive mass in kg. You can also pass `{ ...asset, mass: 6 }` with an asset from `parseObj`, `parseStl` or `parseCollada`.

```js
const belt = await createDem(source, {
    radius: 1, mass: 2, stiffness: 200, damping: 4, gravity: [0, 0, 0],
    min: [-10, -10, -10], max: [10, 10, 10],
    meshes: [{ positions: [0, 0, 0, 4, 0, 0, 0, 4, 0], indices: [0, 1, 2], mass: 6 }],
    particles: [{ position: [1, 1, 0.75], fixed: true }],
});
await belt.step(0.01);
const resting = belt.mesh(0);
belt.setMeshMotion(0, {
    position: [0.25, 0, 0], rotation: [1, 0, 0, 0],
    velocity: [0, 0, 1], angularVelocity: [0, 0, 0],
});
await belt.step(0.01);
const lifting = belt.mesh(0);
belt.dispose();
```

Initially the mesh feels [0, 0, −25] N with moment [−25, 25, 0] N·m. Moving its origin 0.25 m along X and prescribing an upward speed of 1 m/s changes the load to [0, 0, −28] N and the moment to [−28, 21, 0] N·m. Both moments are about the current mesh origin.

- **Prescribed motion.** Following `ChSystemDemMesh::ApplyMeshMotion`, the frame stays at the supplied pose until you replace it. Velocity and angular velocity affect contact speed only. Supply world-space rates in m/s and rad/s. The quaternion order is [w, x, y, z]. Omitted initial values give an identity frame and zero rates. Between batches use `setMeshMotion(id, motion)` with all four fields. It keeps the previous reactions and contact springs. To drive a trajectory, set each pose before its step.
- **Geometry.** Point the right-hand winding normal toward approaching grains. A center within one grain radius of the face plane can make contact. For an interior projection, overlap equals radius minus signed height. Even a center behind the triangle sees its winding normal. An edge or vertex instead uses the distance and radial direction from the closest point, falling back to the winding normal at zero distance. Each touching triangle contributes separately. Two faces sharing an edge can both load the same grain.
- **Forces.** Mesh contacts use the wall coefficients, friction, adhesion, rolling resistance and material. Both contact laws use the grain radius and reduced mass. As in `ChDemSMCtrimesh.cu`, slip and rolling use the midpoint of overlap. The full grain radius sets the shear moment. Mesh torque sums each opposite force at the closest point on the triangle. This convention omits the opposite rolling couple. Triangles of a mesh share one tangential spring per grain, updated in face order. A step without contact clears it.
- **State.** Read `meshCount` and `mesh(id)` for pose, rates, mass, geometry counts, force and torque. In Rust use `Dem::add_mesh` with a `dem::Mesh` containing an `Arc<surface::TriangleMesh>`, mass, frame and rates. Use `set_mesh_motion`, `meshes()`, `mesh_forces()` and `mesh_torques()`. Native and Wasm checkpoints include the geometry, prescribed motion, reactions and contact history.
- **Limits.** All meshes together can contain up to 12,288 vertices and 4,096 triangles. Each mesh counts as one of 64 extra boundaries. The solver tests each grain against all triangle bounds. Use small meshes and choose a step that resolves contact. WebGPU requires triangles that stay nondegenerate in single precision. Boundary meshes only interact with grains.

Run `node mesh-roller.mjs chrono_rs.wasm mesh-roller.bin > mesh-roller.csv` in the package. A moving triangle drives a 100 g grain from rest. Its 0.4 m/s surface speed brings the grain to 0.11470 m/s with a spin of −5.73477 rad/s about Y. The example checks the slip, load, moment and restart during sliding. Compare all 41 samples from the source root with `cargo run --locked --example mesh_roller -- path/to/mesh-roller.bin path/to/mesh-roller.csv`.

#### Grain cohesion and wall adhesion

Set `cohesionRatio` for grain pairs and `adhesionRatio` for box faces, planes, cylinders, cones, boundary spheres and triangle meshes. Use finite, nonnegative ratios. A ratio of one attracts an overlapping particle with a force equal to its weight. Both ratios default to zero and can be used with either contact model. Gravity sets the magnitude. The force follows the contact normal even if gravity is perpendicular to it.

```js
const sim = await createDem(source, {
    radius: 1, mass: 2, gravity: [0, 3, -4], stiffness: 100, damping: 0,
    min: [-5, -5, -5], max: [5, 5, 5],
    cohesionRatio: 2, adhesionRatio: 3,
    particles: [-4.25, -0.875, 0.875, 4.25].map(x => ({ position: [x, 0, 0] })),
});
await sim.step(0.001);
const pairSpeed = sim.particle(1).velocity[0];
const wallForce = sim.wallForces()[0];
sim.dispose();
```

Here all three contacts have 0.25 m of overlap, giving a repulsive force of 12.5 N. Attraction contributes 20 N for the pair and 30 N at either wall. The left grain of the pair moves to the right at 0.00375 m/s, and the left wall feels 17.5 N to the right.

- The signed normal force is the Hertz load minus the attraction. Sliding and rolling use the net load for triangle meshes and the original Hertz load for all other contacts. Exact tangency, separation and zero gravity produce no attraction.
- Use `Dem::set_attraction(cohesion_ratio, adhesion_ratio)` in Rust. Changing the ratios preserves tangential history. Native and Wasm checkpoints store nonzero settings and preserve the older format when both are zero.
- Sphere cohesion follows `ChDemSMC.cuh`. The upstream API exposes a wall adhesion ratio, but the CUDA plane kernels leave it unused. The Rust and WebGPU implementations extend the same weight-based rule to all boundaries.

#### Material-based contacts

Run `node rebound.mjs > rebound.csv` to compare head-on sphere collisions and wall impacts at three restitution settings and two time steps. To use the material model, omit the explicit stiffness and damping options.

```js
const impact = await createDem(source, {
    radius: 0.05, mass: 0.2, gravity: [0, 0, 0],
    min: [-1, -1, 0], max: [1, 1, 1],
    material: { young: 1e8, poisson: 0.25, restitution: 0.8 },
    wallMaterial: { young: 2e8, poisson: 0.3, restitution: 0.6 },
    friction: { coefficient: 0.35 },
    particles: [{ position: [0, 0, 0.05], velocity: [0.1, 0, -1] }],
});
await impact.step(1e-6, 4000);
console.log(impact.particle(0));
impact.dispose();
```

- Young's modulus is positive in Pa. Poisson's ratio is strictly between −1 and 0.5. Restitution ranges from 0 to 1. The damping calculation uses the smaller restitution of the two materials, floored at 10⁻⁷ before taking its logarithm. Walls default to the sphere material.
- Hertz normal stiffness and Mindlin shear stiffness vary with overlap. The effective radius and mass are halved for pairs. A positive friction coefficient enables multi-step shear history with material-derived stiffness and damping. Omit friction for normal contact alone. Rolling resistance remains independently configurable and uses the same speed cutoff in both models.
- In Rust, pass two `dem::Material` values and a friction coefficient to `Dem::from_materials` or `set_materials`. Replacing materials clears shear history. `material_parameters()` returns the effective Young's modulus, shear modulus and damping parameter for each contact type. WebGPU uses the same values in single precision.

#### Sliding and rolling

Run `node rolling.mjs > rolling.csv` to compare a sliding sphere on a rough floor with a frictionless control. The example checks the transition to rolling against the impulse needed to eliminate slip.

Run `node coast.mjs > coast.csv` to compare two spheres that start in pure rolling. The script checks speed and angular impulse against the expected values with and without rolling resistance.

Run `node shear.mjs > shear.csv` to compare both friction laws after a small horizontal kick. With multi-step friction, the spring stores energy as the sphere slips and releases it when the slip reverses. The example checks three oscillations against the discrete solution.

- Sliding is frictionless by default. To enable single-step friction, add `friction: { coefficient: 0.35, stiffness: 5000, damping: 30 }` to the solver options. These are the Coulomb coefficient, tangential stiffness in N/m and tangential damping rate in inverse seconds. All three must be finite and nonnegative.
- Use `rollingResistance: { pair: 0.01, wall: 0.02 }` or Rust's `Dem::set_rolling_resistance(0.01, 0.02)` to apply Schwartz rolling resistance at sphere and wall contacts. Both dimensionless coefficients default to zero. The rolling torque opposes relative rotation in the contact plane. Its magnitude is the coefficient times the absolute normal load times the distance from the particle center to the contact. Twist about the normal is unaffected.
- To override just the triangle mesh coefficient, supply a third key `mesh` in `rollingResistance` or use `Dem::set_mesh_rolling_resistance(Some(k))`. Zero disables mesh resistance. Omit the key or pass `None` in Rust to inherit the current wall value. The independent setting survives checkpoints. WebGPU requires positive coefficients to be representable as normal single-precision numbers.
- As in `ChDemHelpers.cuh`, rolling resistance switches off below a rotational contact speed of 0.0001 m/s. Small time steps help avoid spin reversal near this cutoff. The Rust port also allows rolling resistance alone. Without sliding friction, the torque slows rotation but leaves the center velocity unchanged.
- Set a particle's optional `angularVelocity` to a world-space XYZ vector in rad/s and read it with `grains.angularVelocity(id)`. The default is zero. In Rust use `Dem::set_friction` with `dem::Friction`, `set_angular_velocity` and `angular_velocity`.
- Slip includes rotation at the midpoint of each pair or the projection of a center onto a wall. A single step uses slip times the step duration for tangential displacement, following the coefficient-based law in `ChDemHelpers.cuh`. The Hertz-scaled tangential spring and damper force is limited by the friction coefficient times the magnitude of the normal force, taken after adhesion for triangle meshes and before attraction otherwise. Both particles use solid-sphere inertia. The default `mode: "single"` discards spring displacement after each step.
- Set `friction: { mode: "multi", coefficient: 0.35, stiffness: 5000, damping: 30 }` for persistent contact springs. This requires positive tangential stiffness. Each step adds the slip increment to the previous displacement, projects it onto the current contact plane and adjusts it if the Coulomb limit clips the force. Separation clears the spring when the solver next evaluates contacts. Changing the law with Rust's `Dem::set_friction` or `Dem::set_multi_step_friction` also clears all springs.
- Rust and Wasm store only active contacts. With positive friction, WebGPU multi-step mode keeps two copies of a bounded history, so that a failed batch can roll back. Together they use `32 * n * (18 + p)` bytes for `n` particles and `p` additional boundaries. `createDem` refuses a scene whose history, batch or readback is larger than 16 MiB before it requests a device: 58,254 particles pass without extra boundaries. Use Wasm for larger history-dependent simulations.
- Await each batch of 1–4096 steps before starting the next. `snapshot()` copies XYZ positions followed by XYZ velocities per particle. The default Wasm solver uses double precision and a neighbor grid. `wallForces()` returns XYZ reactions in newtons for the lower and upper X, Y and Z walls in sequence.
- For WebGPU add `backend: "webgpu"` and optionally a `device` to the options. Serve both `dem-gpu.mjs` and `dem-shader.mjs` beside the wrapper on HTTPS or localhost. Wasm validates inputs. The shader works in single precision and finds the contacts in a hash grid, with linear work. Both backends report reactions on all boundaries. Initialization fails if WebGPU is unavailable. Disposal leaves a caller-provided device intact.
- Run `node rust/tests/webgpu.cjs dist` with Playwright and Chromium to compare the two backends on a particle bed, spinning pairs, sliding contacts, adhesive walls, planes, cylinders, cones, boundary spheres, prescribed meshes and fixed grains with all four integrators. The test enables software rendering.

#### The same kernels in browsers and native programs

One WGSL file per kernel serves both platforms. Browsers run it with WebGPU. Native programs run it with the [`chrono_gpu` crate](gpu/README.md), which uses the open-source WebGPU implementation `wgpu` with Vulkan, Direct3D 12 or Metal. No vendor toolkit is necessary. In both cases the CPU solver `dem::Dem` checks the scene and holds the state in f64, and the GPU runs the steps in f32.

In a browser:

```js
const grains = await createDem(source, {
    radius: 0.05, mass: 0.1, stiffness: 10000, damping: 20,
    min: [-1, -1, -1], max: [1, 1, 1],
    particles: [{ position: [0, 0, -0.95] }], backend: "webgpu",
});
await grains.step(0.0001, 100);
console.log(grains.wallForces().slice(12, 15));
```

In a native program:

```rust,ignore
let corner = Vec3::new(1., 1., 1.);
let mut grains = chrono_rs::dem::Dem::new(
    0.05, 0.1, 10000., 20., -9.81 * Vec3::Z, -corner, corner,
).ok_or("invalid solver")?;
grains.add_particle(Vec3::new(0., 0., -0.95), Vec3::ZERO).ok_or("invalid grain")?;

let gpu = chrono_gpu::Gpu::new(chrono_gpu::Options::default())?;
let mut grains = chrono_gpu::dem::Dem::new(&gpu, grains)?;
grains.run(0.0001, 100)?;
println!("{:?}", grains.state()?.wall_forces()[4]);
```

| Task | Browser | Native |
| --- | --- | --- |
| Granular solver | `createDem(source, { backend: "webgpu" })` | `chrono_gpu::dem::Dem` |
| Rectangular matrix products | `createRectangularBatch(source, { backend: "webgpu", precision: "f32" })` | `chrono_gpu::matrix::rectangular` |
| Ray-traced sensors | `system.raySensors({ backend: "webgpu" })` | `chrono_gpu::rays::Tracer` |
| Select an adapter | Pass a `GPUDevice` as `device` | `chrono_gpu::Options` |
| Checkpoint | Use the Wasm backend | `Dem::state` returns the CPU solver, which can save a checkpoint or continue the run |

The native crate has its own workspace. The main crate has no third-party packages.

### Fluid particles

```js
import { createFluid } from "./chrono.mjs";
const source = await (await fetch("./chrono_rs.wasm")).arrayBuffer();
const fluid = await createFluid(source, {
    h: 0.1, mass: 1, restDensity: 1000, soundSpeed: 20, viscosity: 0.001,
    gravity: [0, 0, -9.81],
});
fluid.addParticle([0, 0, 0], [0, 0, 0], 1001);
fluid.addParticle([0.1, 0, 0], [0, 0, 0], 1001);
fluid.step(0.0001);
console.log(fluid.time, fluid.particle(0));
```

Use a smoothing length `h` in metres, particle mass in kg, density in kg/m³, sound speed in m/s and dynamic viscosity in Pa·s. Particle velocity defaults to zero and density defaults to the reference density. The result includes position, velocity, density and pressure in Pa. Choose a step small enough to resolve acoustic and viscous time scales. Midpoint RK2 is the default. Use `step(dt, "euler")` for forward Euler.

Set `kernel` to "cubic" (default), "quadratic", "wendland" or "quintic". The first three have support radius 2h and the last has radius 3h. Set `eos` to "isothermal" (default) or "tait". Only Tait accepts nonzero `basePressure` in Pa. The fluid model uses equal-mass particles and defaults to free space.

#### Periodic flow and adaptive stepping

Use a periodic axis for a repeating channel or a wave that leaves one side of a box and reappears on the other. In this example two particles approach one another across the X boundary.

```js
const stream = await createFluid(source, {
    h: 0.125, mass: 2, restDensity: 1024, soundSpeed: 8,
    artificialViscosity: 0.1,
    periodic: { min: [0, -1, -1], max: [1, 1, 1], axes: [true, false, false] },
});
stream.addParticle([0.0625, 0, 0], [-1, 0, 0]);
stream.addParticle([-0.0625, 0, 0], [1, 0, 0]);
const wrappedX = stream.particle(1).position[0];
const limits = stream.timeStepLimits();
const used = stream.stepAdaptive(0.002, "euler");
const after = stream.particle(0);
```

The second particle starts at X = 0.9375 m after wrapping. The particles are 0.125 m apart across the boundary. The recommended step is about 3.757 ms. The requested cap limits it to 2 ms and the first particle slows to 0.993949 m/s.

- **Periodic domain.** Supply three finite, increasing pairs of bounds in metres. The optional `axes` array defaults to three true values. Each enabled axis must span at least three support radii, or 6h for the cubic spline and 9h for the quintic spline. Each particle wraps into `[min, max)` on insertion and at each integration stage. Other axes remain unbounded. A sparse 27-cell search uses the closest periodic image for pressure, viscosity, density, shifting and Adami wall extrapolation. The box introduces no pressure jump. Bodies and shells stay in world coordinates, including the moment arms used for reaction torques.
- **Viscosity.** Supply `viscosity` for laminar flow, or `artificialViscosity` for Chrono’s unilateral artificial viscosity. The latter takes precedence when both are present. Its dimensionless coefficient must be finite and nonnegative. A value of 0.02 matches Chrono’s default coefficient. Zero disables viscous forces. The artificial term damps only approaching particles along the line joining their centers. Separating particles and purely transverse motion generate no artificial damping. The port retains the measured separation for momentum and the Courant estimate, including below 0.01h where Chrono substitutes an X offset.
- **Time step.** `timeStepLimits()` estimates three durations in seconds at the current state without advancing it. The Courant limit is `h / (soundSpeed + u)`, where `u` is the largest `h |v · r| / (|r|² + 0.01 h²)` over fluid pairs using relative speed and separation vectors. The acceleration limit is `sqrt(h / maxAcceleration)` including gravity. It is infinite at zero acceleration. The recommended step is 0.3 times the smaller limit. These estimates use double precision. The CUDA acceleration calculation uses single-precision square roots.
- **Advancing.** `stepAdaptive(maxDt)` uses the smaller of the recommendation and your positive cap. It returns the accepted duration. The default is midpoint RK2. Pass `"symplectic"` as the second argument to select the symplectic scheme. The standalone API also accepts `"euler"`. At least one particle is required. A rejected update preserves the state. Reduce the cap and retry if density becomes nonpositive. The estimate cannot guarantee stability. To sample at a target time, advance repeatedly with a cap no greater than the remaining time.
- **Coupled systems.** Both `createCoupledSystem` and `createFlexibleSystem` accept the same periodic and viscosity settings. Call `fluidTimeStepLimits()` to include the current boundary markers in fluid acceleration. The Courant estimate uses fluid pairs only. `stepAdaptive(maxDt)` advances both systems with one shared duration and midpoint fluid integration by default. Set the cap to respect any structural stability limit.
- **Native Rust.** Call `Fluid::set_periodic_domain(min, max, axes)` before adding particles. `set_artificial_viscosity(Some(alpha))` enables unilateral damping and `None` restores the original laminar viscosity. Use `time_step_limits()` and `step_adaptive(max_dt, midpoint)` for particles alone. With prescribed markers use `time_step_limits_with_markers(markers)` and `step_markers_adaptive(max_dt, markers)`. The latter returns the duration and midpoint reactions. Both coupling types offer `fluid_time_step_limits` and `step_adaptive`.

Run `node periodic.mjs chrono_rs.wasm > periodic.csv` in the Wasm package to follow a compression pulse around a 1.2 m periodic channel. At 80 ms the density range is 7.082 kg/m³ with coefficient 0.1 and 8.000 kg/m³ with zero viscosity. Both runs conserve momentum. From the source root run `cargo run --locked --example periodic -- path/to/periodic.csv` to compare all 41 samples.

#### Consistent gradients and Laplacians

For well sampled flows, Chrono can correct the pressure gradient, velocity divergence and viscous Laplacian locally. The option is off by default. This example samples the velocity field `[x, x², 0]` on a 3 × 3 × 3 lattice.

```js
const flow = await createFluid(source, {
    h: 1, mass: 2, restDensity: 2, soundSpeed: 3, viscosity: 1,
    consistency: { spacing: 1 },
});
for (const z of [-1, 0, 1]) {
    for (const y of [-1, 0, 1]) {
        for (const x of [-1, 0, 1]) {
            flow.addParticle([x, y, z], [x, x * x, 0]);
        }
    }
}
const centerRate = flow.fluidDiagnostics({ spacing: 1 })[13];
```

At the center, `centerRate.densityRate` is approximately −2 kg/m³/s and `centerRate.acceleration[1]` is approximately 1 m/s². The divergence is 1, the Y component has a Laplacian of 2 and the kinematic viscosity is 0.5 m²/s.

- For standalone, rigidly coupled or shell-coupled fluid, pass `consistency: { spacing }` with the nominal initial particle spacing in metres. In Rust use `Fluid::set_consistency(Some(spacing))`, or `None` to restore the default. This enables both Chrono consistency flags together. The spacing passed to `fluidDiagnostics` controls only the reported position divergence and surface flag.
- The force calculation uses the current neighborhood at each integration stage. Like `CfdCalcRHS_D`, it applies corrections only when the nominal kernel sum including self exceeds 0.9 and both correction matrix determinants are strictly between 0.9 and 1.1. It retains the original pair rates elsewhere, including singular Laplacian systems. The two correction matrices pass through single precision before the determinant tests and field operations.
- Corrected particles use the dynamic viscosity divided by rest density. The corrected rates replace artificial viscosity and δ-SPH contributions locally. Boundary markers enter the local calculation through their Adami states. Reactions still use the original pair forces. Particle-specific corrections can break exact momentum balance, especially where corrected and uncorrected regions meet.

Run `node consistency.mjs > consistency.csv` in the Wasm package and `cargo run --locked --example consistency -- path/to/consistency.csv` from the source root. The example measures the decay of a periodic shear wave. After 39.0625 ms the continuum solution retains 49.57% of its amplitude, the standard discretization retains 52.30% and the consistent discretization retains 52.73%. This six-layer grid resolves the wavelength coarsely. A correction that reproduces a local polynomial need not reduce the error for a sinusoidal wave.

#### Density correction and particle diagnostics

To inspect a particle before filtering, call `fluidDiagnostics` on the current state. This example selects particle 0, predicts its density from particle 1 and updates both particles without advancing time.

```js
const sampleFluid = await createFluid(source, {
    h: 1, mass: 2, restDensity: 2, soundSpeed: 3, viscosity: 0,
    densityReinit: { interval: 2 },
});
sampleFluid.addParticle([0, 0, 0], [0, 0, 0], 2);
sampleFluid.addParticle([1, 0, 0], [0, 0, 0], 2.1);
const [probeDensity] = sampleFluid.fluidDiagnostics({ spacing: 1 });
const ids = sampleFluid.findParticlesInBox({ size: [1, 1, 1] });
const updates = sampleFluid.reinitializeDensity();
const refreshed = sampleFluid.particle(0).density;
```

Here `ids` is `[0]`, `updates` is 2 and `refreshed` equals `probeDensity.shepardDensity`, about 2.099997 kg/m³. The three fluid constructors accept these options, including systems coupled to rigid bodies or flexible shells.

- **Scheduling** is off by default. Pass `densityReinit: { method: "shepard", interval: 5 }` to filter after every five successful steps. The interval is an integer from 1 through 4294967295. Each accepted step counts once, including adaptive and two-stage steps. Manual `reinitializeDensity(method)` restarts the interval and returns the number of updated particles. A failed correction leaves the state and schedule unchanged.
- **Shepard filtering** is the default method. For each particle, it computes `sum(m W) / (1e-7 + sum(m W / rho))` over other fluid particles using their original densities. It skips particles with no positive neighbor weight. Chrono's `calcRho_kernel` would produce zero there. This port schedules by accepted steps because the CUDA caller counts force evaluations and can pass a positive counter to a kernel that writes only at zero.
- **Direct summation** uses `"summation"` to compute `sum(m W)` including self and Adami markers, following `ReCalcDensityD_F1`. Each marker contributes one fluid particle mass. Scheduled corrections predict the final marker locations from the starting position, velocity and acceleration. Manual corrections use current locations. Summation can underestimate density near an open surface. Both methods use a minimum distance of 0.01h, respect periodic boundaries and update pressure from the selected equation of state immediately.
- **Measurements** from `fluidDiagnostics({ spacing, threshold: 2.4 })` are in particle ID order. Each entry contains `acceleration` including gravity, `force` (mass times acceleration), `densityRate`, `fluidNeighbors` excluding self, `boundaryNeighbors`, `summedDensity` and `shepardDensity`. Use the nominal particle spacing in metres. The position divergence `positionDivergence` sums `-spacing³ r · grad W` over neighbors including walls. The flag `freeSurface` is true strictly below the threshold, which defaults to 2.4. Measurements leave time, density, the correction schedule and the last reaction loads unchanged.
- **Box selection** with `findParticlesInBox({ center, size, rotation })` takes full positive dimensions in metres and a nonzero quaternion in `[w, x, y, z]` order. The defaults are the origin and identity rotation. It includes faces and returns IDs in insertion order, using stored positions with no periodic copies.
- **Native Rust** exposes `Fluid::set_density_reinitialization(Some((DensityMethod::Shepard, 5)))`, `reinitialize_density`, `diagnostics` and `find_particles_in_box(frame, size)`. Use `None` to disable the schedule. For prescribed walls use `reinitialize_density_with_markers` and `diagnostics_with_markers`. Both coupling types provide `reinitialize_density` and `fluid_diagnostics` with their attached markers.

Run `node density.mjs > density.csv` in the Wasm package and `cargo run --locked --example density -- path/to/density.csv` from the source root. The 216 particles travel through a periodic box with alternating layer densities of 995 and 1005 kg/m³. The unfiltered gap stays at 10 kg/m³. After eight corrections over 40 midpoint steps the Shepard gap is about 0.00000372 kg/m³. Direct summation removes the gap but gives 997.958 kg/m³ for this spacing and kernel.

#### Particle shifting and symplectic stepping

Two particles move together at 1 m/s along Y. Particle shifting increases the gap along X while their physical velocities stay parallel.

```js
const pair = await createFluid(source, {
    h: 1, mass: 1, restDensity: 1, soundSpeed: 3, viscosity: 0,
    shifting: { method: "ppst", spacing: 1 },
});
pair.addParticle([0, 0, 0], [0, 1, 0]);
pair.addParticle([1, 0, 0], [0, 1, 0]);
const stepSize = pair.stepAdaptive(0.01, "symplectic");
const gap = pair.particle(1).position[0] - pair.particle(0).position[0];
const velocityX = pair.particle(0).velocity[0];
```

The step lasts 0.01 s. The gap grows from 1 m to about 1.001 m, and the X velocity stays zero. The correction affects transport only. Changing positions can affect pressure and other forces on later evaluations.

All three fluid factories accept an optional `shifting` object. Use a positive nominal particle `spacing` in metres, which can differ from the kernel smoothing length `h`. Choose one method and supply finite, nonnegative coefficients. Omitting the object keeps the previous behavior.

- `{ method: "ppst", spacing, push: 3, pull: 1 }` uses Chrono's pairwise particle shifting technique. It treats fluid neighbors as spheres of diameter 1.241 times the spacing. It pushes overlapping neighbors apart and attracts separated neighbors within 1.25 diameters, subject to kernel support. The shift is limited to about 5% of the distance traveled at the current speed. The limiter uses the accepted full timestep during both evaluations. The values shown for `push` and `pull` are the defaults. Boundary markers are excluded.
- `{ method: "diffusion", spacing, coefficient: 1, lower: 2, upper: 2.9 }` shifts down the concentration gradient. Both the gradient and the position divergence include Adami wall markers. The latter uses the cube of the nominal spacing as its volume. The correction is zero up to `lower`, ramps linearly to full strength at `upper` and stays there above it. The upper threshold must exceed the lower one. The values shown are the defaults. This free-surface taper can suppress shifting altogether in sparse clouds.
- Both methods use the physical speed at the evaluation stage. They can run alongside density diffusion (`deltaSph`) and velocity smoothing (`xsph`). The Rust solver adds the fluid-only XSPH correction when requested. In this checkout the CUDA `DIFFUSION_XSPH` branch omits the XSPH sum in `ShiftingAccumulateNeighborContrib`, so that combined mode can give different positions. For separations below 0.01h, the shifting terms follow Chrono's positive-X distance substitution in both directions.
- `step(dt, "symplectic")` and `stepAdaptive(maxDt, "symplectic")` select Chrono's two-stage symplectic fluid scheme for standalone, rigid and shell systems. After a half-step prediction it advances position by `dt * (initialVelocity + midpointShift) + 0.5 * dt² * midpointAcceleration`. Velocity and density use midpoint rates. Periodic coordinates wrap after both stages. The default remains midpoint RK2. Both schemes return midpoint reactions for coupled motion. Structural timestep limits still apply.
- In Rust call `Fluid::set_shifting(Some(Shifting::Ppst { spacing, push, pull }))` or use `Shifting::Diffusion { spacing, coefficient, lower, upper }`. Pass `None` to switch redistribution off. Choose `fluid::Integrator::{Euler, Midpoint, Symplectic}` with `step_with(dt, method)`, `step_adaptive_with(cap, method)`, `step_markers_with(dt, markers, method)` or `step_markers_adaptive_with(cap, markers, method)`. The two coupling types provide `step_symplectic` and `step_symplectic_adaptive` with the same arguments as their default counterparts.

Run `node shifting.mjs > shifting.csv` in the Wasm package and `cargo run --locked --example shifting -- path/to/shifting.csv` from the source root. A periodic 6 × 6 × 6 block drifts while falling under gravity. Alternating gaps start 15% above and below the nominal X spacing. After 62.5 ms the RMS spacing errors are 15% without shifting, 4.40% with PPST and 0.18% with diffusion. The example checks all 41 samples, momentum including gravity, and the height of a freely falling particle. The measured reduction depends on this particle distribution and parameter choice.

#### Density diffusion and particle transport

The fluid, rigid coupling and flexible coupling APIs accept two optional dimensionless coefficients from 0 to 1. Both default to zero. In native Rust, call `Fluid::set_stabilization(delta_sph, xsph)` before stepping.

- `deltaSph` enables δ-SPH diffusion of density differences between neighbors. It also uses the interpolated density of Adami boundary markers.
- `xsph` smooths the velocity used to advance particle positions. It averages only over other fluid particles. Pressure, viscosity and momentum use the physical velocities. At a midpoint stage, the new positions can change the subsequent forces.
- Both terms use Chrono's minimum separation of 0.01 times the smoothing length. The existing force and continuity calculations retain the actual displacement. Reduce the step size if density changes become too large.

Here two neighbors have a small initial density contrast and opposite transverse velocities. After one Euler step the contrast shrinks. The particles move less than 0.1 mm in Y while their transverse speeds remain 1 m/s.

```js
const liquid = await createFluid(source, {
    h: 0.1, mass: 1, restDensity: 1000, soundSpeed: 20, viscosity: 0,
    deltaSph: 0.1, xsph: 0.5,
});
liquid.addParticle([0, 0, 0], [0, 1, 0], 1010);
liquid.addParticle([0.1, 0, 0], [0, -1, 0], 990);
liquid.step(0.0001, "euler");
const left = liquid.particle(0);
const right = liquid.particle(1);
```

Run `node fluid.mjs chrono_rs.wasm > fluid.csv` in the Wasm package for a multi-step comparison with both terms enabled and disabled. In this 64-particle example, the final density range at 10 ms falls from 15.68 to 7.92 kg/m³ with stabilization. Both runs conserve total momentum. From the source root run `cargo run --locked --example fluid -- path/to/fluid.csv` to compare the same samples in Rust.

### Prescribed wave piston

In a standalone fluid use `Fluid::step_piston` or call the following
method after adding particles. Supply the same rest coordinates on every
step. A delayed cosine translates the moving markers along world +X.
Align a step boundary with the delay. Marker acceleration uses the
right-hand limit there and stays constant during the midpoint prediction.

```js
const { displacement, velocity, acceleration, force, impulse } =
    fluid.stepPiston(1 / 4096, {
        moving: [[0, 0, 0]], fixed: [[0.125, 0, 0]],
        delay: 0.125, stroke: 0.001, frequency: 2,
    });
```

The three scalars describe the start of this step in SI units. The vectors
are the midpoint fluid force and the impulse over this step on the moving
markers. Wall reactions are excluded. Use a stroke in metres and a positive
frequency in Hz. The defaults from the wave tank demo are 0.25 s, 0.2 m
and 1 Hz.

### SPH kernels, equations of state and grid helpers

`createSph` gives the pointwise functions of `SphGeneral.cuh` in 64-bit arithmetic. They need no fluid state.
A GPU port can compare each kernel against them. The functions follow the operation order of the C++ code,
including its truncated `INVPI`. The reference values come from the real header, compiled on the host.

```js
import { createSph } from "./chrono.mjs";
const sph = await createSph(source);
const w = sph.kernelValue("wendland", 0.04, 0.05);              // W3h, 1/m^3
const g = sph.kernelGradient("cubic", [0.02, 0, 0], 0.05);      // GradW3h, 1/m^4
const p = sph.pressure("tait", 1010, { restDensity: 1000, soundSpeed: 10 });
const c = sph.ferrariSpeed(1010, 1000, 2);                      // FerrariCi
const d = sph.distance(a, b, { periods: [5, 0, 0], minDistance: 0.001 });
const hash = sph.gridHash([7, -1, 2], { size: [6, 5, 4], periodic: [true, false, false] });
```

Kernels are `quadratic`, `cubic`, `quintic` and `wendland`. Equations are `tait` and `isothermal`.
`distance` returns the separation `a - b` and the moved marker `b`. A period of zero marks a non-periodic axis.
`gridCellId` returns `null` outside the grid, where the C++ code prints and returns the cell count.
An invalid input or a non-finite result throws a `RangeError`.

The granular (CRM) functions of the same object take plain arrays, so a GPU port can check each kernel alone:

```js
const parameters = { rheology: "mcc", viscosity: "bilateral", kernel: "cubic", d0: 0.02, h: 0.024,
    markerMass: 13.6e-3, restDensity: 1700, soundSpeed: 40, shearModulus: 7.7e5, bulkModulus: 1.67e6,
    poisson: 0.3, muS: 0.7, mu2: 0.95, i0: 0.04, diameter: 0.005 };
// Markers have position, velocity, density, pressure, code (-1 granular, 0 wall, 1 rigid),
// tauDiagonal, tauOffDiagonal and consolidation [pc, volumetric rate, specific volume].
// The lists of neighbors start with the marker itself.
const rates = sph.crmRates(parameters, markers, { start, list });   // CrmCalcRHS_D per marker
const next = sph.crmStressStep(parameters, { dt: 1e-4, rateDiagonal, rateOffDiagonal, densityRate,
    tauDiagonal, tauOffDiagonal, density, pressure, consolidation }); // TauEulerStep
```

`rheology` is `mu_of_i` or `mcc` and `viscosity` is `laminar`, `unilateral` or `bilateral`.
The upstream code writes some constants as `float` literals in 64-bit code and takes two square roots with `sqrtf`.
The port keeps those single-precision values. `effectiveViscosity` returns the capped value that the upstream
comment describes. Pass `{ upstream: true }` for the larger-of-two value that the compiled function returns.
The fluid (CFD) right-hand side has the same shape. `cfdRates(parameters, markers, { start, list })` runs
CfdCalcRHS_D on every marker and returns the acceleration, density rate, free-surface flag, position divergence and
the two time-step estimates. `viscosity` is `laminar` or `unilateral`; the upstream system rejects `bilateral` for
CFD. With `consistentGradient` and `consistentLaplacian` both set, the corrected operators replace the pair rates
where the stencil passes the upstream checks. `cfdCorrections` returns the matrices G and L (`null` for a marker
without neighbors outside one coordinate plane, where the C++ gives NaN). As in the C++ code, both matrices pass through `float` before use, and a fluid marker
without acceleration gets an infinite `accelerationStep`.
`shiftingVelocities(parameters, markers, neighbors)` gives the shifting velocity of Calc_Shifting_D for `ppst`, `xsph`,
`ppst_xsph`, `diffusion` and `diffusion_xsph`; the diffusion methods read each marker's `positionDivergence`. The
compiled `diffusion_xsph` drops its XSPH term; the documented sum of both methods is the default and `compiledQuirks: true` gives the
compiled result. `reinitializedDensities` gives the Shepard density that calcRho_kernel writes. Upstream the kernel
only writes when its counter argument is zero, which the solver passes only if the re-initialisation interval is zero.
`fluidUpdate(kernel, settings, markers)` runs the per-marker kernels of SphFluidDynamics.cu: `activity` (active domains
and the zombie test outside the fluid box), `euler` and `midpoint` (position, velocity and density with the equation of
state), `inlet` and `periodicX`, `periodicY`, `periodicZ`. As compiled, the inlet kernel zeroes the pressure of every
marker with x above `-inletX`: `inletX` is a negative position in a box that is symmetric about x = 0. Upstream has no
caller of the inlet kernel.

On WebGPU, `gpuSph(sph, parameters, shiftingParameters, markers, neighbors, device)` from `sph-gpu.mjs` runs the
same fluid rates and shifting in single precision (`sph-shader.mjs`, also the shader of `chrono_gpu::sph::Sph`):

```js
import { gpuSph } from "./sph-gpu.mjs";
const gpu = await gpuSph(sph, parameters, { method: "ppst", d0: 0.02, dt: 1e-4 }, markers, { start, list });
const rates = await gpu.rates();     // the form of cfdRates
const shifts = await gpu.shifts();   // shifting with the divergence of the last rates, or shifts(divergences)
gpu.dispose();
```

The Wasm module packs the buffers and checks the readback (`gpuPack`, `gpuRates`, `gpuShifts`). The consistent operators
are not available on the GPU and are rejected. A rate is a sum of pair terms that cancel. The shader adds an error of
some 10 roundings (6e-7) of the sum of their magnitudes. The rounding of the positions to f32 adds more when the state
is large: a block of 20 spacings has errors of 5e-6 of its largest rate, 2e-5 of its largest acceleration step and 4e-5
of its largest shift. Choose an origin near the markers.
`gpuSphBoundary(sph, method, problem, parameters, markers, neighbors, device)` from the same file runs `boundaryUpdate`
(`apply()`) and `boundarySupport` (`support()`) in single precision (`chrono_gpu::sph::SphBoundary` natively). Each
result is a weighted mean over the fluid neighbors; its error is some 30 roundings of the weighted mean of the magnitudes
of the terms, where a kernel value near the edge of the support counts with W(0) (`rust/gpu/tests/sph_boundary.rs`).
`boundaryUpdate(method, problem, parameters, markers, { start, list })` runs the Adami or Holmes
extrapolation on every boundary marker (`method` is `adami` or `holmes`, `problem` is `cfd` or `crm`) and returns the new
velocity, density, pressure and stress of each marker. `boundarySupport` returns the kernel support sums that the Holmes
method needs. A boundary marker has the code 0 (wall) or 1 (moving solid) and carries its acceleration.
Helpers: `strainRate`, `tensorNorm`, `symmetricTensorNorm`, `inertiaNumber`, `frictionCoefficient`,
`herschelBulkleyStress` and `herschelBulkleyViscosity`.

The boundary (BCE) markers of ChFsiFluidSystemSPH come from the same object. `bceShape(shape, options)` returns the
markers of a "plate", "container", "box", "sphere", "cylinder", "cone" or "annulus" in its local frame, `bceMesh(vertices,
faces, spacing)` the grid points inside a closed triangle mesh, and `bceCable` and `bceShell` the markers of a cable and a
shell with their element coordinates:

```js
const wall = sph.bceShape("cylinder", { radius: 0.4, height: 1, spacing: 0.1, layers: 3, exterior: true, polar: false });
const fiber = sph.bceCable(nodes, [{ nodes: [0, 1], owns: [true, true] }], { spacing: 0.1, layers: 3, pattern: "star" });
// fiber[i] = { position, coords: [t, y, z], element }
```

The generators repeat the upstream loops, so marker count and order match the C++ (`sph-bce` replays 110 clouds). A
length shorter than half the spacing where the C++ divides by its division count is rejected. The C++ returns NaN
markers there for a plate, an exterior box and a cylinder, cone or annulus height, an empty cloud for an annulus wall,
an exterior Cartesian cylinder radius and a Cartesian cone radius, and only the tip for a polar cone height. So is a mesh whose coordinates one spacing cannot advance (the C++ loops never end). On a Cartesian sphere
whose adjusted spacing times its count rounds above the radius (radius 0.457, spacing 0.1), the C++ takes the root of a
negative number at the pole level and loses both pole markers (an exterior sphere too, radius 0.48 with one layer); the port keeps them, and `{ compiledQuirks: true }` drops
them as compiled. A polar cone level without radial divisions gives no markers in both (the C++ casts a NaN ring count). One call returns at most
2^20 markers (2^19 for cables and shells).

`buildSphProblem(source, { grid, spacing, layers, ops })` builds the particle and wall grids of ChFsiProblemCartesian
(`grid: "cartesian"`) and ChFsiProblemCylindrical (`"cylindrical"`) from operations in the order of the C++ calls: `box`,
`boxContainer` and `heightMap` (16-bit gray levels in reading order), `cylinder` and `cylindricalContainer`, `domain` and
`body` (prune the particles within one spacing of its spheres, boxes and cylinders). It returns each particle and wall
marker with its grid point and position, the offsets, the boxes and the computational domain (`sph::problem::Problem`
natively; `Problem::from_description` builds the problem of a fluid file of `data/yaml/fsi`). `sph-problem` replays 16
problems of the real member functions; the C++ keeps its grid points in hash sets, the port sorts them by grid point.
`AddCylindricalContainer` gives its side-wall rings `round(2 pi ir)` points while `Grid2Point` divides the circle by
`floor(2 pi ir)`, so for ir = 2, 3, 6, ... the last point sits on the first; the port uses `floor`, and
`{ compiledQuirks: true }` keeps the coincident markers. The height map reads pixel `ceil(x / dx)` for its last column,
one past the image when `x / dx` rounds up (length 0.14 m, spacing 0.02 m, 8 columns: ceil(7 · 0.02 / 0.02) =
ceil(7.000000000000001) = 8); the port clamps it. A problem
holds at most 2^16 grid points in Wasm.

```js
const tank = await buildSphProblem(wasm, { spacing: 0.05, layers: 3, ops: [
    { op: "box", size: [1, 0.5, 0.4], pos: [0, 0, 0], sides: 0xffff & ~16 },  // no top wall
] });
// tank.sph[i] = { grid: [i, j, k], position: [x, y, z] }
```

Natively, `Problem::build_fsi(system, bodies, props, config, step)` is the rest of `ChFsiProblemSPH::Initialize` and
the `ChFsiSystemSPH` that couples the fluid with the multibody system: it removes the particles inside each `RigidBody`,
builds the explicit SPH step (`sph::run::System::from_problem`, with the particle shifting, the periodic axes and the
density re-initialisation of `config`) and adds a fixed ground body to the system. `sph::run::Config::from_description`
turns a fluid file of `ChParserSphYAML` into that configuration and refuses what the step does not have (the Holmes
boundary, the Verlet scheme, the variable time step, the consistent discretizations); an unknown enumeration word, such
as `shifting_method: DIFUSSION` in data/yaml/fsi/wave_tank, is refused with the word and the valid words. `fsi::FsiSystem::step` is `ChFsiSystem::DoStepDynamics`: with the CONCURRENT scheme of
`ChFsiSystemSPH` both phases advance from the data of the previous exchange, then the fluid loads go to a force
accumulator of each body and the body states (angular quantities turned into body axes) to the fluid; with SEQUENTIAL
the states go first, the fluid advances, its loads go to the bodies and the bodies advance. Each phase advances in steps
of its own size (the fluid at least 1e-6 s), cut at the end of the coupling step and stopped once less than 1e-6 of its
step remains; a coupling step of more than `fsi::MAX_SUBSTEPS` (2^16) steps of either phase is refused, since the C++
loop never ends once `t + h` rounds to `t`. `fsi-coupling`
compiles the real ChFsiSystem.cpp, ChFsiInterface.cpp and ChFsiFluidSystem.cpp with two free bodies of a ChSystemNSC and
a stub fluid whose load depends on the body states it was given; the port follows both schemes, the sub-steps, a
fluid step below 1e-6 s and a step that only the fluid takes to 4.7e-12 over 20 steps, natively and in Wasm
(`createFsiSpringCoupling`, the stub fluid `fsi::SpringFluid`). `sph_problem.rs` runs sphere_drop of `data/yaml/fsi` for 20
coupled steps with the sphere in the fluid and compares the first body force and its torque about the center of mass
with the Adami state and CfdCalcRHS_D of `sph::boundary` and `sph::cfd`. Each particle starts with the pressure of
DepthPressurePropertiesCallback, as AddSPHParticle stores it. The compiled `ForceSPH` passes its evaluation counter to
`calcRho_kernel`, which writes the density only for a zero counter, so the compiled re-initialisation changes nothing
unless `density_reinit_steps` is zero; the documented re-initialisation is the default and `compiled_quirks` gives the
compiled one. With the generic interface (`ChFsiSystemSPH(..., use_generic_interface = true)`) `GetFsiBodyForce` and
`GetFsiBodyTorque` stay zero, because only ChFsiInterfaceSPH stores the loads that it applies; `FsiSystem::body_load`
reports them, as ChFsiInterfaceSPH does.

`createSphRun(source, options)` is the explicit step of ChFsiFluidSystemSPH (`sph::run::System` natively, built by
`System::from_problem`): SphFluidDynamics::DoStepDynamics with the Euler, RK2 or symplectic scheme (`integrator: "symplectic"`: the RK2 half step, then
MidpointStep_D), or the implicit step of SphForceISPH (`integrator: "implicit"`, `implicit: { absTol, maxIter, beta,
densityProjection }`: the velocity and pressure equations solved by Jacobi iteration, then the velocity correction and
the shifting; `record("solves")` gives the iterations; at most 2^19 neighbor entries in Wasm; the compiled self term of
the shifting with `compiledQuirks`; `proximitySearchSteps: n` searches neighbors at every n-th step only, as
`num_proximity_search_steps`; `domain: { min, max, periodic }` is SetComputationalDomain with periodic axes, which
wrap the fluid after each Euler stage but, as compiled with `compiledQuirks`, not after the midpoint stage of SYMPLECTIC
(SphFluidDynamics.cu:164); `densityReinitSteps` is density_reinit_steps) for a fluid (`problem: "cfd"`) or
CRM granular material (`"crm"`, mu(I) or Cam-Clay), the Adami walls, the rigid-body markers of ProcessBody and the load
of CalcRigidForces_D on each body, on a ChFsiProblemCartesian box. `sph-run` composes the real kernels on the host and
the port follows them to rounding over 20 steps (8.7e-18 for the held sphere and bit for bit for the still block natively, 4.6e-13
relative at most with the wheel; every row of the table is checked natively, all but the 10 rows of the case above
the Wasm limit in Wasm), for the sphere of sphere_drop held in a tank
at three spacings and for a granular block, still and with a wheel driven through it (`setBody` before each step
sets the body state of SphBceManager: position, quaternion, velocity and acceleration, angular velocity and
acceleration in body axes). In its first step that sphere feels -5.8, 57.2 and 24.6 N at d0 = 0.04, 0.02 and
0.01 m against its 70.9 N of buoyancy, in the C++ as in the port, and the load does not settle within the 20 steps
(-13.8 N at 0.04 m, 36.2 N at 0.02 m). At the 0.025 m of sphere_drop the first load is 27.6 N, 39 % of the buoyancy
(`sph_problem.rs`). That is the load of the first force evaluation, which reads the depth pressure of
DepthPressurePropertiesCallback. ChFsiFluidSystemSPH::OnExchangeSolidForces hands on the rates of the last force
evaluation of the step, which reads the equation-of-state pressure of the half step: 28.1 N for RK2, in the explicit
step and in `build_fsi`, which both start from the depth pressure. ProcessBody removes the fluid within one spacing of
the body (`InsidePoint(..., m_spacing)` in ChFsiProblemSPH.cpp), so the fluid starts one to two spacings off the
outer body markers, at the edge of the kernel support of 2h with h = d0, and the load depends on how the lattice
meets the sphere. A system holds at most 2^15 markers in Wasm.

`createSphRunFromYaml(source, label, text, catalog, { reference, compiledQuirks })` builds the same system from a fluid
file of ChParserSphYAML and the model and solver files that it names (`Problem::from_description`,
`Config::from_description`), without bodies, and refuses the settings that the step does not have; on the 0.05 m
coarsening of sphere_drop it builds the system of `createSphRun` with the settings that the files name exactly.
`createSphFsiFromYaml(source, wrapper, catalog, ...)` is ChParserFsiYAML::CreateFsiSystem (`FsiDescription::sph_system`
natively): the multibody model of the wrapper, the explicit step of its fluid file and the coupling of
`fsi::FsiSystem`, stepped by `step()` with the co-simulation step of the wrapper. Of the SPH wrappers of
`data/yaml/fsi`, sphere_drop builds; the multibody builder refuses the off-center contact boxes of dam_break and
baffle_flow and the cylinder of cylinder_drop, the flexible cables need FSI meshes, and wave_tank names the shifting
method `DIFUSSION`, which ChParserSphYAML turns into XSPH without a message (the reader refuses it unless
`compiledQuirks` is set). `node sphere-drop.mjs chrono_rs.wasm` in `rust/web` drops the sphere of sphere_drop, coarsened
to 0.05 m, into its tank and prints the height, speed and fluid force of each coupling step.

With `patch: { buffer, shift, compiledQuirks }` the box is the moving patch of CRMTerrain
(`CrmTerrain::system` and `synchronize_system` natively), and `synchronize(bodyX)` before a step moves the walls, the
rear slab of particles and the computational domain ahead of the monitored body. `sph-run` drives a wheel over a
Cam-Clay patch that the real Synchronize moves twice; with `compiledQuirks: true` the port moves it as compiled, and
the step stays finite even though the second slab lands on particles of the first move. By default the moved
particles also lose their Cam-Clay state (pcEvSv), as the relocator functors of SphParticleRelocator.cu say they reset
every other marker property; as compiled they keep it, so a particle from the rear lands at another depth with the
consolidation pressure of its old place. The RK2 stages of a Cam-Clay system integrate the specific volume with the
strain rate of the evaluation whose rates they apply, as the comment of SphFluidDynamics::DoStepDynamics says; as
compiled (`compiledQuirks: true`, `System::set_compiled_quirks`) the half step reads the rate of the previous step and
the full step the rate of the first evaluation, because CrmCalcRHS_D writes the rate into the array that it evaluates
after `y_tmp` was copied. Run `node crm-wheel.mjs chrono_rs.wasm > crm-wheel.csv` in
the Wasm package to drive a wheel at 2 m/s over a 0.3 m mu(I) patch for 200 steps (two patch moves, the force and
torque on the wheel every 10 steps); `cargo run --locked --example crm_wheel -- crm-wheel.csv` runs the same steps
natively and compares the rows to 1e-9 (measured 5.6e-15).

```js
const run = await createSphRun(wasm, {
    problem: "cfd", spacing: 0.04, soundSpeed: 45, viscosityMethod: "artificialUnilateral", artificialViscosity: 0.03,
    densityDelta: 0.1, shifting: { method: "xsph", xsph: 0.5 }, layers: 4, zeroHeight: 0.5,
    box: { size: [0.4, 0.4, 0.5], sides: 0xffff & ~16 },
    bodies: [{ pos: [0, 0, 0.25], shapes: [{ kind: "sphere", radius: 0.12 }] }],
});
run.step(1e-4);
const { loads: [{ force, torque }] } = run.state();  // N, N m about the body position
```

`createCrmTerrain(source, { spacing, layers, rho0, mu0, size, buffer, shift })` is CRMTerrain with a moving patch
(`terrain::crm::CrmTerrain` natively): a block of granular particles with walls on every side but the top, built by the
same grid code. `synchronize(bodyX)` moves the walls, the computational domain and the rear slab of particles ahead of
the front once the monitored body comes within `buffer` of it, resetting the moved particles to `rho0`, `mu0`, zero
velocity and zero stress (`sph::relocator`, the functors of SphParticleRelocator.cu); `setParticle` writes the state that
a step leaves and `state()` reads the patch back. `crm-terrain` replays 13 synchronizations of the real class exactly.
Upstream, Synchronize moves walls and particles by `shift + 1` cells but advances its rear and front indices by `shift`,
so from the second move on the source slab starts one column behind the particles and the moved particles land on
occupied grid points (a 1 m patch, spacing 0.1 m, shift 0.3 m: 9 coincident particles after the second move); the port
advances the indices by `shift + 1`, and `{ compiledQuirks: true }` keeps the compiled update.

`createSplashsurf(source)` writes the input of the splashsurf surface reconstructor as ChFsiSplashsurfSPH does
(`sph::splashsurf` natively): `particleFile(positions)` is the JSON particle file of writeParticleFileJSON, each number in
the 6-digit stream format of the C++, and `command(settings, inFile, outFile)` the command line of
WriteReconstructedSurface, returned instead of run. `sph-splashsurf` compares both texts byte for byte. A file holds at
least one and at most 2^16 particles; the C++ reads the position at index -1 when there is none.

`neighborSearch(markers, active, grid)` replays the neighbor search of SphCollisionSystem.cu: the cell hash of each active
marker, a stable sort by cell (Thrust documents sort_by_key as not stable; the order in a cell rests on the stable radix
sort of its CUDA backend), the cell ranges and the neighbor list of each sorted marker, itself first. The lists use
sorted indices; `order` maps them back. The C++ code does not count a marker whose own cell lies more than one cell
outside a non-periodic axis, yet writes it into its list, so the last entry spills into the next list (on the device, a race with the next marker);
`{ compiledQuirks: true }` reproduces that in host order, the default lists every marker with all its neighbors. As in the C++ grid setup, a periodic
axis with fewer than 3 cells and a cell shorter than the support radius are rejected; one search runs at most 2^28
distance tests.

### Fluid boundaries and rigid bodies

Use `createCoupledSystem` for stationary walls and moving rigid bodies. The fluid options also set rigid-body gravity. Both systems share a clock and advance together. A failed step leaves both states and the previous reaction loads intact.

```js
import { createCoupledSystem } from "./chrono.mjs";
const source = await (await fetch("./chrono_rs.wasm")).arrayBuffer();
const tank = await createCoupledSystem(source, {
    h: 0.1, mass: 1, restDensity: 1000, soundSpeed: 20, viscosity: 0.001,
    gravity: [0, 0, -9.81],
});
const wall = tank.addBody({ fixed: true });
tank.attachShape(wall, { shape: "container", size: [0.6, 0.6, 0.6], spacing: 0.1, layers: 2 });
tank.seed({ shape: "box", center: [0, 0, -0.15], size: [0.4, 0.4, 0.1], spacing: 0.1 });
tank.step(0.0001);
console.log(tank.fluidLoad(wall));
```

- Both fluid factories provide `seed(options)`. Use full `size` for a box, `radius` for a sphere, or `radius` and full `height` for a Z-axis cylinder. Choose a `pattern` of "grid", "hcp" or "poisson". Optional fields include velocity, density and a 32-bit seed. Poisson uses a local random sequence that can differ from C++. In Wasm one fluid holds at most 65,536 particles and one rigid or flexible coupling (or one wave tank) at most 65,536 boundary markers; a fluid or DEM step whose neighbor search exceeds 2,097,152 pairs fails and leaves the state unchanged. With every limit reached, one coupled step measured 67.6 MiB of Wasm memory ([fluid_limits.mjs](tests/fluid_limits.mjs)). Native builds keep the 4,194,304-marker limit and no particle or pair limit.
- `attachMarker(id, localPosition)` adds one boundary point. `attachShape` accepts a "plate" with XY size, a "box" or "container" with XYZ size, a "sphere" with radius, a Z-axis "cylinder" with radius and height, a "cone" with radius, `tipRadius` and height (base at z = 0) or an "annulus" with `innerRadius`, radius and height. All dimensions are full lengths in metres. Layers default to one. Container face codes for X, Y and Z are −1 for negative, 1 for positive, 2 for both, 0 for neither. The default [2, 2, −1] leaves the top open. Generated points retain Chrono's shared-edge repetitions.
- Moving bodies use the same rigid-body operations as `createSystem`. Marker coordinates follow body motion. `fluidLoad(id)` gives world force and torque about the center. The explicit coupling uses previous accelerations to extrapolate wall pressure and midpoint fluid reactions to advance bodies. Use small steps for light bodies. Boundary markers do not add a rigid collision shape.

### Triangular shells

Call `await createShell(source, gravity)` and use `addNode(position, fixed)`, `setLoad(id, force)`, `step(dt)` and `node(id)` as for an explicit mesh. Add consistently wound triangles with `addTriangle([a,b,c], material)`. The material may be a single ply or an ordered array. Supply density, thickness, Poisson ratio as `poisson`, and either `young` or orthotropic moduli `ex`, `ey`, `gxy`. Optional `angle` is in radians relative to the first edge. `triangle(id)` reports area, normal, strain, curvature, force and moment resultants. The last four vectors use local xx, yy, xy order.

The default `exact` model wraps changes in dihedral angle at ±π and
uses the energy gradient at the current geometry. To reproduce
ChElementShellBST bending, call `shell.setBendingModel("chrono")` on a
standalone shell or `mesh.set_bending_model(chrono_rs::shell::BendingModel::Chrono)`
in Rust before stepping. Chrono uses reference edge projections with
current face normals and subtracts angles directly. Crossing ±π can
therefore cause a jump in curvature. Switching models changes subsequent
forces and triangle state queries without resetting positions or velocities.

Free edges have zero moment. The explicit solver requires small steps and does not model plasticity.

#### Contact forces on a shell

Use `shell.contactVelocity(face, point)` to sample motion at a world
point. Supply forces in newtons for one step with `stepWithContacts`.
For example, on an existing shell with triangle 0 you can apply a
downward force for one millisecond.

```js
const point = [0.25, 0.25, 0];
const velocity = shell.contactVelocity(0, point);
shell.stepWithContacts(0.001, [{ face: 0, point, force: [0, 0, -10] }]);
```

Both operations project the point onto the current triangle plane.
An outside point can give a node a negative share of the force.
The Rust equivalents are `shell::Mesh::contact_velocity` and
`step_with_contacts(dt, &[(face, point, force)])`. Contact forces add to
persistent loads for this step only. A failed step preserves time and
node state. The standalone Wasm shell accepts up to 65,536 entries per
step. Fluid-coupled shells advance through their coupled integrator.

To use [self-contact witnesses](#self-contact-within-a-mesh), build the
query from current world positions in the same face order. Supply the
two forces at their respective witness points. The caller chooses the
force law. See `rust/tests/shell_contact.mjs` for a momentum check.

#### Automatic shell self-contact

Use `mesh.set_velocity(id, velocity)` in Rust or
`shell.setVelocity(id, [vx, vy, vz])` in standalone Wasm to set a
node's world-space velocity in m/s. Fixed nodes accept only zero velocity.

Shells default to double-precision collision geometry. To match Bullet's
rounding of contact points and gaps, use `mesh.set_scalar_contacts(true)`
in Rust or `shell.setScalarContacts(true)` in JavaScript. This selects the
geometry for subsequent queries and steps. Pass `false` to switch back.
The shell integrator retains double precision. Scalar mode rounds each
witness independently, so the projected distance between them may differ
slightly from the reported depth.

For a standalone triangular shell, replace the ordinary step with
`stepWithSelfContact` to detect nonadjacent faces, calculate frictional
forces and advance the shell once. Supply a positive sweep radius in
metres on each face. The return value counts geometric contacts before
integration, including any whose force is zero.

```js
const count = shell.stepWithSelfContact(1 / 1024, {
    sweepRadius: 1 / 32,
    friction: 0.5,
    smc: { model: "hooke", useMaterialProperties: false },
    coefficients: { kn: 128, kt: 4096, gn: 0, gt: 0 },
});
```

In Rust use `mesh.step_with_self_contact(dt, shell::SelfContact {
sweep_radius: 0.01, ..Default::default() })`. Both APIs default to Hertz
with friction 0.6 and restitution 0.4. The JavaScript `smc`, `coefficients`
and `elasticity` options follow the rigid system's `setSmc`,
`setSmcMaterial` and `setHertzMaterial` settings. These properties apply
uniformly to the shell, independently of its elastic plies.

To inspect forces before advancing, call `shell.selfContacts(dt, options)`
or `mesh.self_contacts(dt, settings)` in Rust. The query uses the proposed
timestep for friction and leaves the shell unchanged. Each record contains
`faces` in A, B order, world points `pointA` and `pointB` in metres
(`point_a` and `point_b` in Rust), and the world `force` on B in newtons.
A receives the opposite force. The unit `normal` points from A toward B.
The signed separation `depth` is negative for penetration, in metres.
The geometric `effectiveRadius` (`effective_radius` in Rust) is in metres
and is independent of any radius override used to evaluate the SMC law.
Pair and group queries report these same fields.
A pair can have multiple contact points,
including points with zero force. Use the automatic step or replay the
forces once through `stepWithContacts`.

```js
const loads = shell.selfContacts(dt, options).flatMap(({ faces, pointA, pointB, force }) => [
    { face: faces[0], point: pointA, force: force.map(x => -x) },
    { face: faces[1], point: pointB, force },
]);
shell.stepWithContacts(dt, loads);
```

JavaScript replay supports up to 65,536 loads (32,768 contacts).
The search rebuilds from the current nodes each step. Shared node IDs
exclude a pair. Distinct nodes at the same position retain their identities.
The limits are 65,536 nodes, faces and output contacts each and the same
work budget as the mesh query. Use a step small enough to resolve the
elastic and contact response. Discrete detection can miss fast crossings.

#### Contact between two shells

Use `createShellPair` for two separately indexed deformable meshes in
one Wasm instance. Each side has the standalone shell API, its own
gravity (default zero), plies, loads and bending model. Build both
meshes before stepping. For example, after creating the triangles on
each side, inspect the current contacts and advance both shells once.

```js
const pair = await createShellPair(source);
// Populate pair.a and pair.b with addNode and addTriangle.
const options = { sweepRadius: 1 / 64, friction: 0.5 };
const hits = pair.contacts(1 / 1024, options, 3 / 64);
const count = pair.step(1 / 1024, options, 3 / 64);
```

For scalar geometry on a pair, call `pair.a.setScalarContacts(true)` and
`pair.b.setScalarContacts(true)`. Groups use the same rule for each pair.
If either shell uses the default, their shared contacts use double
precision. Each shell's self-contact follows its own setting. The flags
that enable self-contact and the family masks still apply.

In Rust call `a.contacts_with(&b, dt, settings, other_radius)` or
`a.step_with_mesh(&mut b, dt, settings, other_radius)`. The settings
provide A's sweep radius and the shared contact material. The final
argument gives B's sweep radius. Both radii must be positive. Face IDs
are local to A and B, and the reported force acts on B. Pair operations require equal simulation times. The ordinary
pair query and step exclude contacts within either mesh. A rejected step leaves both shells unchanged.

To give each shell its own material, pass a second options object
instead of the numeric radius. Only A specifies the system-wide
`smc` settings. B supplies its own radius and uses the usual defaults
for omitted surface properties.

```js
const lower = {
    sweepRadius: 1 / 64, friction: 0.5,
    smc: { model: "hooke", useMaterialProperties: false },
    coefficients: { kn: 128, kt: 4096, gn: 2, gt: 1 },
};
const upper = {
    sweepRadius: 3 / 64, friction: 0.125, restitution: 0.25,
    coefficients: { kn: 256, kt: 2048, gn: 6, gt: 3 },
};
const contacts = pair.contacts(1 / 1024, lower, upper);
pair.step(1 / 1024, lower, upper);
```

Rust exposes `a.contacts_with_materials(&b, dt, lower, upper)` and
`a.step_with_materials(&mut b, dt, lower, upper)`. Pass two `SelfContact`
values with identical `smc` settings. With direct coefficients, Chrono
averages each stiffness and damping coefficient and uses the lower
friction coefficient.

#### Combining self-contact and contact between meshes

Use `pair.stepCombined(dt, lower, upper, [true, true])` to include
self-contact on both sides. The flags select A and B independently.
Cross-mesh contacts are included when both family masks allow them. The third argument can also be
a numeric radius to share A's contact material. In Rust use
`a.step_with_combined_contacts(&mut b, dt, lower, upper, [true, true])`.

All forces use the same starting positions and velocities. Each shell
advances once, and the returned count includes cross-mesh contacts
and all enabled self-contacts. Each search has its own work and output
limits. Use this operation in place of separate steps to avoid advancing
either mesh twice.

#### Groups of deformable shells

Use `createShellGroup(source, count, gravities)` for 1 to 256 shells.
The optional third argument supplies one world gravity vector per shell.
All gravities default to zero. Build each mesh through its entry in
`group.shells`. The example uses the materials defined above.

```js
const group = await createShellGroup(source, 3);
// Populate each entry in group.shells with nodes and triangles.
const { smc, ...middle } = lower;
const contacts = group.step(1 / 1024, [lower, middle, upper], [true, false, true]);
```

Only the first options object specifies the system-wide `smc` law.
Each flag enables self-contact on the corresponding shell. Cross-mesh
contact is enabled when both family masks allow it. In Rust call
`Mesh::step_group(&mut meshes, dt, &settings, &flags)` with one
`SelfContact` per mesh and matching `smc` fields. All clocks must agree.
The step returns the total number of contacts. A failure preserves
every shell's position, velocity, persistent loads and time.

Inspect forces before stepping with `group.contacts(dt, options, flags)`
or `Mesh::group_contacts(&meshes, dt, &settings, &flags)`. The query
evaluates the same contact law and filters without advancing time.
Each record identifies the two shells in `meshes`. Equal IDs indicate
self-contact. Face IDs are local to their shells. The world force acts
on the second shell at its witness point. Apply the negative force to
the first shell at its own witness when replaying loads. JavaScript
records expose `faces`, `pointA`, `pointB` and `force` directly.
Rust stores those fields in `GroupContact::contact` as a `ShellContact`.

To reproduce a Chrono run in scalar mode, keep the shells in the order
they were added to the C++ system. Swapping the order can change which
witness Bullet reconstructs from the rounded gap. This can affect the
force even when the same faces stay in contact.

The group shares a budget of 2²⁴ triangle search work units and limits
of 65,536 nodes, faces and contacts each. Pairs with disjoint swept
bounds skip triangle testing.

#### Filtering shell collisions

Use `mesh.set_collision_filter(family, mask)` in Rust or
`shell.setCollisionFilter(family, mask)` in JavaScript. Each shell
starts in family 0 with mask 0xffff. Bit *i* permits family *i* (0–15).
Both masks must permit the other family. Self-contact also requires
the shell's own bit, even when the step enables self-contact.

For example, `group.shells[1].setCollisionFilter(2, 0xfffd)` assigns
family 2 and blocks contact with family 1. Read the current values
with `mesh.collision_filter()` or `shell.collisionFilter()`.
Changes apply to the next query or step. Excluded contacts generate
no automatic loads. Explicit loads and integration still run.

#### Rigid spheres on a deformable shell

Use `Mesh::sphere_contacts` to inspect forces and `Mesh::step_with_spheres`
to advance both systems. In JavaScript, create the pair in one Wasm instance.

```js
import { createShellSphereSystem } from "./chrono.mjs";

const dt = 1 / 1024, sweepRadius = 1 / 32, radius = 0.25, inertia = 0.025;
const options = {
    sweepRadius, friction: 0.5,
    smc: { model: "hooke", useMaterialProperties: false },
    coefficients: { kn: 128, kt: 4096, gn: 2, gt: 1 },
};

const pair = await createShellSphereSystem(module);
const { shell, world } = pair;
const nodes = [[-1,-1,0], [1,-1,0], [0,1,0]].map(p => shell.addNode(p));
shell.addTriangle(nodes, { young: 1000, poisson: 0, density: 60, thickness: 0.1 });
world.setSmc(options.smc);
const id = world.addBody({ mass: 1, radius, position: [0, 0, radius] });
world.setInertia(id, [inertia, inertia, inertia]);
world.setVelocity(id, [0.25, 0, -0.125]);
world.setMaterial(id, { friction: options.friction });
world.setSmcMaterial(id, options.coefficients);
const hits = pair.contacts(dt, options);
const count = pair.step(dt, options);
```

For Bullet-compatible contact points, call `world.setMeshContactMode("scalar")`
before the query or set `world.mesh_contact_mode = MeshContactMode::Scalar`
in Rust. The default uses the analytical closest point on each face.
Scalar mode retains the sphere orientation when converting contact points
between local and world coordinates. A spinning sphere can therefore
produce slightly different rounded forces even at the same center.
For simultaneous scalar shell self-contact, also call
`shell.setScalarContacts(true)` or `mesh.set_scalar_contacts(true)`.

Each hit reports the force on the sphere at `pointB`. The opposite load
acts on the triangle at `pointA`. The query leaves both clocks unchanged.
Advance through the pair to keep their clocks synchronized and use the
same SMC law on both sides. Family masks apply. Other rigid shapes still
interact within the rigid world. A rigid checkpoint saves only the rigid world.

By default the shell interacts only with spheres. To also resolve contact
between disconnected faces of the same shell, call
`Mesh::step_with_spheres_and_self_contact` or `pair.step(dt, options, true)`.
Use this in place of the standard step. Both sets of forces use the same
starting state and the shell and rigid clocks advance once. The returned
count includes sphere–shell and shell self-contacts, including zero-force
contacts, and excludes rigid-only contacts. Before stepping, inspect each
set separately with `pair.contacts(dt, options)` and
`pair.shell.selfContacts(dt, options)`. The shell's family mask must permit
its own family for self-contact.

#### Multiple shells and a shared rigid world

Use `Mesh::step_group_with_spheres(&mut meshes, &mut world, dt, &materials, &flags)`
to resolve contacts between shells, optional self-contact on each shell and
contacts with rigid spheres. Each participant advances once. A failed step
leaves every participant at its previous state.

In JavaScript, the following uses the module, material options, radius,
inertia and timestep from the sliding sphere example above.

```js
import { createShellSphereGroup } from "./chrono.mjs";

const group = await createShellSphereGroup(module, 2);
for (const [i, panel] of group.shells.entries()) {
    const z = i * 0.5;
    const ids = [[-1,-1,z], [1,-1,z], [0,1,z]].map(p => panel.addNode(p));
    if (i) [ids[1], ids[2]] = [ids[2], ids[1]];
    panel.addTriangle(ids, { young: 1000, poisson: 0, density: 60, thickness: 0.1 });
}
const { smc, ...surface } = options;
group.world.setSmc(smc);
const ball = group.world.addBody({ mass: 1, radius, position: [0, 0, radius] });
group.world.setInertia(ball, [inertia, inertia, inertia]);
group.world.setVelocity(ball, [0.25, 0, -0.125]);
group.world.setMaterial(ball, { friction: options.friction });
group.world.setSmcMaterial(ball, options.coefficients);
const materials = [options, surface];
const flags = [false, false];
const between = group.contacts(dt, materials, flags);
const upperHits = group.sphereContacts(1, dt, options);
const total = group.step(dt, materials, flags);
```

Only the first group material specifies the shared SMC law. Each
`sphereContacts` query takes one full material including that law.
`contacts` reports shell pairs and enabled self-contacts. The step counts
both kinds of shell contact plus sphere contacts, excluding rigid-only
contacts. The group shares a limit of 65,536 contacts and a budget of
2²⁴ candidate tests. Use the group step to keep all clocks synchronized.

#### Rigid triangle meshes on a deformable shell

Use `Mesh::rigid_mesh_contacts` to inspect the current contacts and
`Mesh::step_with_rigid_meshes(&mut world, dt, settings, false)` to advance.
Pass `true` to include shell self-contact in the same step. In JavaScript,
start with a compiled Wasm module and a fresh system.

```js
import { createShellRigidMeshSystem } from "./chrono.mjs";

const dt = 1 / 1024, d = 1 / 32, inertia = 0.025;
const options = {
    sweepRadius: d, friction: 0.5,
    smc: { model: "hooke", useMaterialProperties: false },
    coefficients: { kn: 128, kt: 4096, gn: 2, gt: 1 },
};

function panel(mesh, vertices) {
    mesh.addTriangle(vertices.map(p => mesh.addNode(p)),
        { young: 1000, poisson: 0, density: 60, thickness: 0.1 });
}

const system = await createShellRigidMeshSystem(module);
const { shell, world } = system;
panel(shell, [[-1, -1, 0], [1, -1, 0], [0, 1, 0]]);
world.setSmc(options.smc);
const vertices = [[0.125, 0.125, -0.25], [-0.125, 0.125, 0.25], [0.125, -0.125, 0.25]];
const id = world.addBody({
    mass: 1, position: [-0.5, -0.375, 0.25 + d], inertia: [inertia, inertia, inertia],
    mesh: { vertices, triangles: [[0, 1, 2]], sweepRadius: d },
});
world.setVelocity(id, [0.25, 0, -0.125]);
world.setMaterial(id, { friction: options.friction });
world.setSmcMaterial(id, options.coefficients);
const hits = system.contacts(dt, options);
const count = system.step(dt, options);
```

Each hit gives a rigid body ID, `faces` in shell and rigid mesh order,
two world-space witness points, a normal from shell to body, signed depth,
effective radius and the force on the body at `pointB`. The shell receives
the opposite force at `pointA`. The step uses the body's collision frame
and computes torque about its centre of mass. Family masks apply on both
sides. Only triangle mesh bodies interact with the shell in this system.
Rigid-only interactions still run in the world and are excluded from the
returned count. Use `system.step(dt, options, true)` for self-contact.

To reproduce Bullet's single-precision collision transforms and contact
points for a rigid triangle mesh against a shell, call
`world.setMeshContactMode("scalar")` or set
`world.mesh_contact_mode = MeshContactMode::Scalar` before the query or
step. Give both surfaces a positive sweep radius. The smaller radius
sets the contact breaking threshold. Scalar mode processes the rigid
mesh first, then returns the points and face IDs in shell-first order.
The solver rebuilds contacts from the current shell geometry each step.
The default mode keeps double-precision mesh geometry. The world setting
is independent of [shell self-contact](#automatic-shell-self-contact)
and contacts between deformable shells.

#### Rigid spheres and triangle meshes in the same step

Use `shell.step_with_rigid_bodies(&mut world, dt, settings, false)` for
one shell or `Mesh::step_group_with_rigid_bodies` for a group. Both paths
include spheres, capsules, boxes, cylinders and triangle meshes. A group also resolves shell pairs
and optional self-contact on each shell. All contact loads use the same
starting state and each clock advances once.

The JavaScript example reuses `panel`, `vertices`, `inertia`, `d`, `dt` and
`options` from the rigid triangle example. Use a group of one for one shell.

```js
import { createShellRigidGroup } from "./chrono.mjs";

const mixed = await createShellRigidGroup(module, 1);
panel(mixed.shells[0], [[-1, -1, 0], [1, -1, 0], [0, 1, 0]]);
mixed.world.setSmc(options.smc);
for (const shape of [
    { position: [-0.5, -0.375, 0.25 + d], mesh: { vertices, triangles: [[0, 1, 2]], sweepRadius: d } },
    { position: [0.375, -0.25, 0.25], radius: 0.25 },
]) {
    const body = mixed.world.addBody({ mass: 1, inertia: [inertia, inertia, inertia], ...shape });
    mixed.world.setVelocity(body, [0.25, 0, -0.125]);
    mixed.world.setMaterial(body, { friction: options.friction });
    mixed.world.setSmcMaterial(body, options.coefficients);
}
const triangles = mixed.rigidMeshContacts(0, dt, options);
const spheres = mixed.sphereContacts(0, dt, options);
const totalHits = mixed.step(dt, [options], [false]);
```

Each rigid query takes a shell index and its full material including the
SMC law. For the group step and `mixed.contacts`, specify the law only on
the first material. The latter query reports shell pairs and enabled
self-contact. The step counts all contacts involving a shell. Other shapes
still participate in rigid-only collisions.

#### Capsule contact on a shell

Use `shell.capsule_contacts(&world, dt, settings)` to inspect capsule
witnesses and `shell.step_with_rigid_bodies` to advance the system.
The capsule axis is local Z. The two dimensions in JavaScript are radius
and cylindrical length, excluding the caps. The following example reuses
the module, panel helper, timestep and material from the rigid mesh example.

```js
import { createShellRigidGroup } from "./chrono.mjs";

const caps = await createShellRigidGroup(module, 1);
panel(caps.shells[0], [[-1, -1, 0], [1, -1, 0], [0, 1, 0]]);
caps.world.setSmc(options.smc);
const cap = caps.world.addBody({
    mass: 1, capsule: [0.125, 0.25], position: [0, 0, 0.25],
    inertia: [0.025, 0.025, 0.025],
});
caps.world.setVelocity(cap, [0.25, 0, -0.125]);
caps.world.setMaterial(cap, { friction: options.friction });
caps.world.setSmcMaterial(cap, options.coefficients);
const capHits = caps.capsuleContacts(0, dt, options);
const capCount = caps.step(dt, [options], [false]);
```

Each report identifies the shell face and rigid body. The world-space
force acts at the capsule witness `pointB`. The shell receives the
opposite load at `pointA`. Queries leave both clocks unchanged. Use the
mixed group step even for a single capsule. The sphere-only and triangle
mesh-only steps exclude capsules from shell contact.

At a shared edge, both shell faces can report a contact for one capsule.
Use each face's force and witness when computing the net force and torque.
During separation, a contact can remain in the report with zero force.

For a capsule sliding on its side, several points along its axis may
be almost equally close to the same face. Their different moment arms
affect spin. To reproduce Chrono's choice, set
`world.mesh_contact_mode = MeshContactMode::Scalar` in Rust or
`caps.world.setMeshContactMode("scalar")` in JavaScript before querying
or stepping. This is a world setting and also affects rigid contacts.
For the horizontal example, start the capsule at `[0, 0, 0.125]` and set
`caps.world.setOrientation(cap, [Math.cos(Math.PI / 4), -Math.sin(Math.PI / 4), 0, 0])`.

Scalar mode uses single-precision Bullet contact geometry for each
deforming face independently. The rigid primitive is processed first. Reports still give the shell witness first.
No contact anchors carry over to the next step. A triangle that collapses
at single precision can cause the query to fail. The default analytical
path remains available for higher precision geometry.

#### Box contact on a shell

Use `shell.box_contacts(&world, dt, settings)` to inspect the current
contacts. The mixed step includes boxes automatically. Box dimensions
are full lengths. A positive `body.mesh_box_margin` rounds the corners
inside those dimensions and uses Bullet-compatible scalar geometry.
The default zero margin uses a sharp box with a geometric contact test
on each face. Both paths report force on the box at `pointB`.

This tilted cube uses the same panel helper, module, timestep and material
as the capsule example.

```js
import { createShellRigidGroup } from "./chrono.mjs";

const boxes = await createShellRigidGroup(module, 1);
panel(boxes.shells[0], [[-1, -1, 0], [1, -1, 0], [0, 1, 0]]);
boxes.world.setSmc(options.smc);
const cube = boxes.world.addBody({
    mass: 1, box: [0.25, 0.25, 0.25], position: [0, 0, 13 / 64],
    inertia: [0.025, 0.025, 0.025],
});
boxes.world.setMeshBoxMargin(cube, 1 / 128);
boxes.world.setOrientation(cube, [2, 1, 1, 0].map(v => v / Math.sqrt(6)));
boxes.world.setVelocity(cube, [0.25, 0, -0.125]);
boxes.world.setMaterial(cube, { friction: options.friction });
boxes.world.setSmcMaterial(cube, options.coefficients);
const boxHits = boxes.boxContacts(0, dt, options);
const boxCount = boxes.step(dt, [options], [false]);
```

For a box resting across two triangles, the contact point on either
triangle can move from one corner to another as the panel bends.
Recompute the moment arm for each report at each step. Use the box
center at the time of the query with the reported world-space `pointB`.

#### Cylinder contact on a shell

Use `shell.cylinder_contacts(&world, dt, settings)` to inspect the force
on each cylinder and its point of application. The mixed step includes
cylinders automatically. The dimensions are radius and full height along
local Z. A positive `body.mesh_cylinder_margin` rounds the rim inside
those dimensions using Bullet-compatible scalar geometry. The default
zero margin uses a sharp rim and tests each shell face geometrically.

This example reuses the panel and settings above. The cylinder starts
tilted so its lower rim contacts the panel.

```js
const drums = await createShellRigidGroup(module, 1);
panel(drums.shells[0], [[-1, -1, 0], [1, -1, 0], [0, 1, 0]]);
drums.world.setSmc(options.smc);
const drum = drums.world.addBody({
    mass: 1, cylinder: [0.125, 0.25], position: [0, 0, 11 / 64],
    inertia: [0.025, 0.025, 0.025],
});
drums.world.setMeshCylinderMargin(drum, 1 / 128);
drums.world.setOrientation(drum, [2, 0, 1, 0].map(v => v / Math.sqrt(5)));
drums.world.setVelocity(drum, [0.25, 0, -0.125]);
drums.world.setMaterial(drum, { friction: options.friction });
drums.world.setSmcMaterial(drum, options.coefficients);
const rimHits = drums.cylinderContacts(0, dt, options);
const drumCount = drums.step(dt, [options], [false]);
```

### Flexible boundaries

`await createFlexibleSystem(source, options)` combines the shell and fluid APIs in one instance, with the same options as `createFluid`. After adding nodes and triangles, call `attachMarker(triangleId, [a,b,c])` to place a fluid boundary marker on the shell midsurface. Barycentric weights are nonnegative and sum to one. Place shared-edge markers only once. Each `step(dt)` advances both systems or rolls both back. Read the latest world forces in newtons with `markerForce(markerId)` and `fluidLoad(nodeId)`. The same weights interpolate motion and distribute reactions. This explicit model assumes zero thickness for marker placement. The rigid and flexible coupling factories operate independently.

### Exchange and solver APIs

- `chrono_archive::SequenceArchive::from_json` and `loadSequenceArchive(source, text)` load standalone sequences of ramps, sines, constants, polynomials, Poly23, Poly345, cycloidal, constant acceleration and nested operations. `rampIds` includes shared operands inside expressions. Direct `ChFunctionFillet3` segments retain their endpoint data until `setup()` refits them. Nested sequences and fillets inside operators remain unsupported. `setRampSlope(id, slope)` changes every alias. Call `setup()` to recompute continuity corrections before calling `toJson()`.
- For archives with XYZ and rotation commands, `position_ids()` in Rust or `positionIds` in JS lists the scalar IDs. `positions(t)` returns position, velocity and acceleration in command order. The first X channel or rotation angle defines the shared sequence. A direct reference to a scalar law uses absolute time, while a segment uses local time.
- Use `insert_shared` in Rust or `insertShared(index, id, duration, weight, [c0,c1,c2])` in JS to reuse an existing function at a zero-based index. The three continuity flags select value, slope and curvature. Inserting at the segment count appends. `remove(index)` must leave a nonempty sequence. Removing the first or last segment preserves remaining event times until the next setup. Interior changes recompute them immediately.
- A `commands` array can store 1–4,096 rotation axes sharing one angle sequence. Read `axes` and sample `rotations(t)` for WXYZ quaternions and local angular rates and accelerations. `eventTimes()` lists the start and segment ends. `setDuration(index, seconds)` changes one segment and recomputes the joins. Rust callers use `axes()`, `rotations(t)`, `event_times()` and `set_duration`.
- `adams::Model::parse(text)` followed by `model.system()`, or `await parseAdams(source, text)`, loads the supported Adams parts and revolute, translational, cylindrical, spherical and Hooke joints. The JS result contains `name`, `gravity`, `parts`, `joints` and an independent `world`.
- `solver::Admm` and `solveAdmmContacts(source, inverseMass, freeVelocity, rows, { friction, acceleration: "basic", adaptive: true })` solve up to 256 rows. Put unbounded bilateral rows first, followed by one normal/U/V triple per friction coefficient. Use `rhoBilaterals` to set the fixed bilateral penalty (default 1e-9). For a repeated solve, preserve row and coordinate order, copy the previous impulses into each row’s `lambda` and pass the previous velocity as `warmVelocity`. In Rust use `solve_warm` or `solve_nesterov_warm`. Set `acceleration` to `"nesterov"` or call `solve_nesterov_contacts` for momentum and restart. Check `converged` before using the returned velocity and impulses. Exhausted solves can violate the friction cone. The primal and dual residuals describe the last trial before extrapolation. To enable Chrono diagonal scaling, pass `precondition: true` in JS or set the same field in `AdmmOptions` with `Admm::solve_with_options`. Warm velocities and impulses stay in physical units.
- For coupled inertia, use `Admm::solve_blocks` or `solveAdmmBlocks(source, blocks, freeVelocity, rows, options)`. Pass consecutive inverse mass blocks in velocity order, each a flat row-major symmetric positive definite matrix with up to 256 rows. The solve options and constraints are the same as for the diagonal API.
- Use `Admm::solve_with_steps` or `solve_blocks_with_steps` for explicit penalty policies. In JS omit `adaptive` and set `stepAdjustment: {policy: "balanced-fast", each: 5, threshold: 1.5, maxFactor: 50}`. Other policies are `"none"`, `"balanced-unscaled"` and `"balanced-range"`. The last requires positive primal and dual tolerances. The first adjustment follows the first solve. Bilateral penalties stay fixed.
- `plasticity::VonMises` and `createVonMises` accept engineering strain increments through `trial_increment` and `update_increment` in Rust or `trialIncrement` and `updateIncrement` in JS. Order the components xx, yy, zz, xy, yz, xz. Applying increments directly to elastic strain preserves tiny reversals that can disappear when accumulating total strain.
- `linear::DirectSolver::analyze` and `await createDirectSolver(source, { size, pattern })` retain a list of zero-based row and column pairs. Call `factor(values, pivotTolerance)` with numerical entries in the same order, then `solve(rhs, transpose)` or `solveMany(vectors, transpose)`. Use `errors(x, rhs, transpose)` to check the residual and backward error. The backend is portable sparse LU.
- `multicore_contact::ContactBatch` and `createContactProjector` evaluate supplied rigid contact bias, diagonal compliance and impulse projections. Native batches accept one to eight workers. Wasm uses one.
- `Terrain::disc_contact` and `world.discTerrainContact(center, axle, radius, width, method)` query a wheel disc without changing the system. JS methods are `"single"`, `"four-points"` and `"envelope"`. Mounted Fiala and TMeasy tires default to `"single"`. Use `world.setWheelDiscMethod(id, "four-points")` or `"envelope"` to change a sampler. Both methods persist across checkpoints.
- `wheel::TMeasyModel::from_json` and JS `world.addWheel(spindle, wheelJSON, tireJSON, offset)` support load-estimated and full-parameter tires. `TMeasyTire::from_json` retains the load-estimated interface. On a bare rim use `world.fitTMeasy(id, tireJSON)`. Read tread deflection in metres with `world.tmeasyBristles(id)`. Only an accepted step advances history. Geometric separation clears it. `world.tmeasyVertical(id)` returns the fitted vertical spring coefficients and load limits. WH01 flag `0x20` stores full tire parameters. This extension requires an updated reader. Alternate bristle integrators remain open.
- `wheel::WheelTestRig` is the logic of `ChWheelTestRig` for a wheel without a suspension: settings, the constant-slip ramps (`test_rig_ramp`, `test_rig_rot_speed`), the masses of `CreateMechanism`, terrain placement, the drop and measurement phases of `Advance` with the delayed motor functions, and the measured quantities with the 21 output channels. The carrier, slip body, motors, tire and terrain are the caller's multibody model. The C++ documents a default gravity of 9.81 m/s^2 and constructs 9.8; `WheelTestRig::new(true)` gives the compiled value. `createWheelTestRig(source, options)` gives it in JavaScript. `rust/tests/wheel_test_rig.rs` and `.mjs` feed the hub states of the compiled rig (HMMWV Fiala tire, rigid patch, five scenarios, 580 steps) to it: phases, delays and motor functions agree exactly, channel values exactly and angles within 4e-16 rad.
- `wheel::SlipRig` and `createSlipRig(source, tireJSON, { center, actuation: "linear", baseSpeed: 2.5, slip: 0.25, delay: 0.2, ramp: 0.5 })` support imposed motion at fixed height. Use m/s for linear actuation or rad/s for `"angular"`. Call `synchronize()` and `advance(dt)` on the JS rig to exchange contact loads and integrate work.
- `synchrono::WheeledChannel` and `createWheeledChannel(source, { key: [0, 1], wheelCount: 4, heartbeat: 0.01 })` track one owner. Pass timestamped chassis and wheel frames to `synchronize` in order. This is an in-process vehicle replica.
- `synchrono::messages` holds every SynMessage class: wheeled, tracked and copter states and descriptions, SCM terrain, SPAT, MAP with its approaches, the environment message and the simulation message. `encode_buffer` and `decode_buffer` write and read the size-prefixed buffer of SynFlatBuffersManager. The bytes equal the output of the C++ FlatBufferBuilder. In JS, `await createSynMessages(source)` gives `encode(messages)` and `decode(packet)` with plain objects as in `synchrono/messages_json.rs`. A top-level approach message (`Payload::Approach`, kind `"approach"`) encodes to the bytes of SynApproachMessage and decodes back (`rust/tests/synchrono_approach.rs`, `.mjs`); `decode_buffer_with(bytes, true)` and `decode(packet, { compiledQuirks: true })` refuse it, as the compiled SynMessageFactory does, which has no branch for it. A decoded tracked state carries `time`, which the C++ class drops.
- `synchrono::lanes` holds SynControllerFunctions: `distance_to_line`, `is_inside_box`, `barycentric`, `is_inside_quad`, `approach_lane` and `map_lane` (UpdateInsideBoxFromApproachMessage and UpdateLaneInfoFromMAP, first match in message order), `lane_color` (GetLaneColorFromMessage) and `proximity_to_point_cloud`. Degenerate shapes and unmatched lanes give `None` where C++ gives NaN or RED. `LaneMatch::Documented` tests half the lane width, as `ApproachLane` documents; `LaneMatch::CompiledQuirks` tests the full width, as IsInsideBox compiles and the SynChrono demos expect. In JS, `await createSynLanes(source)` gives the same functions over plain MAP, SPAT or environment messages.
- `synchrono::environment::EnvironmentAgent` is SynEnvironmentAgent: `add_lane` puts a lane in the MAP and its color in the SPAT with a schedule of durations in seconds (RED, GREEN, YELLOW, RED). `update_at(time)` changes each due lane once and measures the next change from that time, as the C++ class does, so a late update shifts the cycle. `set_color` changes a color without touching the schedules. `add_lane` refuses a lane that would take the MAP past `MAX_MAP_SLOTS` intersections and approaches, blank ones included. Its message encodes to the C++ bytes. In JS, `await createSynEnvironment(source)` gives `addLane`, `setKey`, `key`, `setColor`, `update`, `lanes`, `message` and `packet`. Every agent starts at key (0, 0) (`manager::AGENT_START_KEY`), as SynAgent does, and its messages carry the source (-1, -1) until `set_key` (`rust/tests/synchrono_agent_keys.rs`, `.mjs`); `Agent::key` and `Agent::id` give GetKey and GetID.
- `assets::BlenderExport` and `model.exportBlender(frames, { owners, up: "Y", startFrame: 0 })` produce shared meshes, materials and per-frame transforms. JS returns an array of `{ path, text }` records for the Chrono Blender add-on. Only run scripts generated from trusted input.

### Network groups, relay and ROS topics

The port replaces MPI, DDS and a ROS 2 installation with open web standards. The same code runs in a browser and in native Rust.

- `net::Node` is a state machine with no input or output. It gives `start_round` (all-gather in rank order, and the barrier as an empty round), `send` and `broadcast` to one peer or all, `publish` and `subscribe` by topic with the ChROSQoS presets (`Qos::DEFAULT`, `SENSOR_DATA`, `LATCHED`, `CLOCK`), a keepalive and timeout for every peer, two-phase late join (`join`) and disconnect handling. A message above the frame limit (16 KiB) is split and joined again. Every queue has a limit.
- A `net::Link` moves the frames of a node. `LocalHub` and `Runner` give in-process threads. `relay::WebSocketLink` connects through the relay. The WebSocket module (`net::websocket`) uses the standard library only (RFC 6455, SHA-1 and base64).
- The relay is `cargo run --example net_relay -- --bind 127.0.0.1:8765 --origin https://page.example`. It binds to the loopback address unless `--bind` says otherwise. It limits message, queue, client and room sizes, drops a client that does not read reliable data, ends idle clients, refuses malformed frames and carries the WebRTC signalling. It has no authentication and no TLS: every native client that reaches the address can join a room, because `--origin` limits browsers only. Bind it to another address only on a trusted network or behind a proxy that adds both.
- In JavaScript, `await createNetNode(source, { rank, founders })` gives the node. `chrono-net.mjs` holds the links: `createSabLink` (SharedArrayBuffer rings and Atomics, for cross-origin isolated Web Workers), `createPortLink` (postMessage, when the page is not isolated), `createWebSocketLink` (the relay) and `createWebRtcLink` (one reliable ordered data channel and one unordered channel without retransmits for each pair, the relay as signalling and as fallback). `new NetRunner(node, link)` moves frames and gives `allGather(payload)`, `barrier()` and `until(condition)`. No public STUN or TURN server is set by default: pass `iceServers` to use one.
- The chrono_ros handlers are message builders with the ROS 2 field layout, encoded as CDR (`ros::ClockHandler`, `BodyHandler`, `TfHandler`, `SensorHandler` for accelerometer, gyroscope and magnetometer, `GpsHandler`, `CameraHandler`, `LidarHandler`, `RobotModelHandler`, `DriverInputsHandler`, `ViperHandler` and `ImuHandler`). A handler returns a `Publication` with topic, type name, `Qos` and CDR bytes, and `ros::publish(&mut node, &publication)` sends it. A reliable topic uses the ordered reliable channel and a best-effort topic uses the unordered channel. In JavaScript, `await createRosHandler(source, { kind: "clock", rate: 10, topic: "/clock" })` gives `advance(call, payload)` and `receive(bytes)`. The schemas in `ros/interfaces.rs` match the public `.msg` files field for field: `DriverInputs` carries a header and a clutch, and the Viper command types are `ViperDriver` (at most four `ViperSteeringCommand`), `ViperMotorStallTorque` and `ViperMotorNoLoadSpeed`.
- `ros::RosManager` is ChROSManager on a `net::Node`: the node is the bridge. `register` and `initialize` subscribe the topics of the subscribing handlers (`RosHandler::subscription`) and join the group; `update(&mut node, advance)` delivers the received samples of those topics first, then calls `advance(index, handler, node)` in registration order and publishes what it returns. Other events stay queued on the node. `update` before `initialize` is an error (the C++ throws) and a node outside the group answers `Ok(false)`, as Update does when the ROS node died. Every handler has `update_rate()` and `tick_count()` (GetUpdateRate, GetTickCount); `Node::subscriber_count(topic)` is ChROSPublisher::GetSubscriptionCount before any publication. Node names follow the ROS 2 rules, default `chrono_ros_node`. In JavaScript, `await createRosManager(source, { nodeName, rank, founders })` gives `node`, `register(description)`, `initialize()` and `update(time, dt, inputs, payloads)`; camera and lidar handlers take the subscriber count of their topic from the node.
- `synchrono::zombie::Zombie` is SynAgentFactory::CreateAgent with InitializeZombie and SynchronizeZombie for wheeled, tracked, copter, SCM and environment agents. Each `ZombieBody` names its meshes (file and stem), says whether they are turned 180 degrees (odd wheels), and holds the absolute reference and COM frames; vehicle chassis have the COM 0.2 m below the reference. Sprockets, idlers and road wheels pair left and right meshes from both ends of the list; the middle body of an odd list has no meshes (C++ leaves a null pointer). A state with more poses than bodies is refused. A set of zombies holds at most `MAX_ZOMBIE_BODIES` bodies and `MAX_ZOMBIE_MESH_BYTES` bytes of mesh names (`Zombie::create_within`, used by the manager and by `create(packet)`): a description that would pass them is refused before anything is allocated, because its 32-bit counts come from a peer. An SCM zombie keeps the level of every node it was sent. In JS, `await createSynZombies(source)` gives `create(packet)`, `synchronize(packet)` and `zombies()`.
- `synchrono::agents` holds the owner side of the agents: `StateAgent` (wheeled, tracked or copter: a description and the state that `set_state` gives, which the C++ `Update` reads from the model) and `ScmTerrainAgent` (`record` the nodes that a terrain step changed; each message sends them once). `scm_parameters` gives the SCMParameters presets as a `soil::Soil`. Keep a handle with `Rc<RefCell<_>>`, which is an `Agent` too. Two- and three-node runs over threads (`NodeCommunicator`) and over Web Workers (`createNetNode`, `NetRunner.allGather`, `createSynZombies`) give the zombies of the C++ agent classes fed with the same packets.
- `synchrono::gps` ports SynGPSTools: `GpsTools::to_cartesian` maps latitude and longitude (degrees) to x east and y north (metres) about an origin, with a terrain height function added to z; `curve_from_gps` and `curve_from_text` give the Bezier path through waypoints or of a two-, three- or nine-column file. A three- or nine-column file honours `closed`; `compiled_quirks` ignores it, as the C++ code does. JS: `createSynGps`.
- `synchrono::multipath` ports ChMultiplePathSteeringController: a PID steering controller with one Bezier path tracker per lane (`change_path`, `add_path`) and one error state shared by the lanes. `reset` seeds every lane tracker; the compiled C++ reset dereferences a null path and crashes. JS: `createSynMultiPath`.
- `synchrono::manager::SynChronoManager` follows SynChronoManager: `add_agent`, `initialize` (descriptions in, zombies out through `Zombie::create`), `synchronize` at the heartbeat, `quit_simulation`. A `Communicator` (the `NodeCommunicator` over a `net::Runner`, or your own) replaces SynMPICommunicator.
- Native WebRTC lives in the separate crate `rust/net` (package `chrono_net`) so that `chrono_rs` keeps no third-party package.
- `chrono_net::WebRtcLink` is the native `Link` over WebRTC data channels. It follows `createWebRtcLink`: the relay carries the signalling and the fallback, the lower rank offers, each pair has an ordered `reliable` and an unordered `besteffort` channel, and queues are bounded. It binds to loopback, offers host candidates only and uses no STUN server unless `stun_servers` names one. A native peer and a browser page can be members of one group. See [net/README.md](net/README.md).
- A ROS 2 robot or a ROS 2 installation uses DDS. It needs a WebRTC peer on its side to exchange topics with this port.

### Vehicle co-simulation without MPI

`vehicle_cosim` ports the co-simulation nodes of `src/chrono_vehicle/cosim`: `ChVehicleCosimBaseNode`, the wheeled and tracked MBS nodes, the tire node with the bypass tire, the terrain node, the other node and the drawbar-pull rigs. Rank 0 is the MBS node, rank 1 the main terrain node and rank 2 + i tire i, as in Chrono.

- A node (`WheeledMbsNode`, `TrackedMbsNode`, `TireNode`, `TerrainNode`, `OtherNode`) is a state machine. After `initialize`, `synchronize(step, time)` or `advance(dt)`, call `poll` until it returns `None`. `Op::Send` is a buffered send, `Op::Recv` waits for one message from a source with a tag, and `Op::AllGather` is the node-type census. Answer with `deliver`. Messages have the order, sizes, MPI datatypes and tags of the C++ ranks: tag 0 during initialization, the step number afterwards. A message with the wrong datatype or count is refused and its receive stays posted. An input that the C++ rank would abort on (a census without one MBS node, a MESH interface on a terrain without MESH support, a negative count) aborts the node: it refuses every later call, as after `MPI_Abort`.
- The physics of a node sits behind a trait: `WheeledMbs`, `TrackedMbs`, `Tire` and `Terrain`. A model gives spindle or shoe states, takes forces and advances. `BypassTire` is the massless conduit of `ChVehicleCosimTireNodeBypass`. `CosimGeometry` encodes and decodes the contact geometry message by message (`SendGeometry`, `RecvGeometry`).
- `vehicle_cosim::serial` runs all nodes in one loop. `run::threads` gives each node a thread linked by `net::LocalHub`. In JavaScript each Web Worker owns one replay node of a recorded run (the Wasm exports hold no other node model) and one `createNetNode`; `createCosimReplay(source, trace, rank)` gives `poll`, `deliver`, `deliverGathered` and the three phases. `rust/tests/vehicle_cosim.mjs` shows the worker loop: sends go out with `send`, receives match the oldest message with the wanted source and tag, and the census is an `allGather`.
- `DbpRig` and `createDbpRig(source, { type: "slip", actuation: "SET_ANG_VEL", baseVel, slip })` hold the rig logic: imposed speeds, motor functions, slip, and running means of slip and drawbar pull. The MBS model supplies the carrier speed and the drawbar pull at each step. `raw_dbp` gives the pull of the imposed-angular-speed rig. A filter window below half a step or above 2^20 steps (`MAX_FILTER_SAMPLES`) and an imposed carrier speed with slip 1 are refused. `compiled_quirks` reproduces the C++, which starts the force ramp at 0.2 + 0.5 s whatever the ramping intervals.
- `RigidMeshTire::from_json(json, obj)` is the tire of `ChVehicleCosimTireNodeRigid`: its contact mesh, normals and material go to the terrain as Chrono sends them. `TireType::from_spec` reads the type of a tire file.
- `replay::rig_replay` builds the three nodes of a recorded single-wheel run from the trace of `src/tests/rust/vehicle-cosim.sh`. That script runs the real rig, rigid tire and rigid or SCM terrain nodes as three MPI ranks, and the rig with the bypass tire node on rigid terrain, and records every MPI call. `replay::ReplayTire` selects the rigid or bypass tire, and an extra rank of the trace replays as `OtherNode` (`RigReplayNode::other`). The replay takes the rig motion and the terrain forces from the trace; the messages, the tire node and the rig filters are computed.
- `TestRig` is the physics of `ChVehicleCosimRigNode` on `physics::System`: chassis and spindle on a speed motor, the carrier of the attached drawbar-pull rig on a vertical slide, and either a carrier speed motor (imposed slip) or a resistive force ramp (imposed angular speed), solved with the Barzilai-Borwein solver in Euler implicit linearized steps. A terrain force acts from the update that ends the step after the exchange, as `ChLoadBodyForce` does. `RigidTerrain` is `ChVehicleCosimTerrainNodeRigid` with SMC contact: the container box, and one proxy per tire with the received mesh, cylinder or sphere (the cylinder of the bypass tire node does not reproduce the C++ run: over `vehicle-cosim-bypass.csv` the normal force differs by up to 4307 N, 5641 N against 1334 N at exchange 299, and the ratio drifts from 1.7 to 3.1; the cause is not established); `RigidTerrain::from_json` reads a RIGID specification file (at most 64 KiB, no MultiStep tangential model). Fixed proxies keep the received velocity in the contact damping, as Chrono's fixed bodies do. With the rigid tire node they run the single-wheel rig without a recording: `rust/tests/vehicle_cosim_rig.rs` (one loop and threads) and `rust/tests/vehicle_cosim_rig.mjs` (one Web Worker per rank, `createCosimReplay` options `rig` and `rigidTerrain`) stay within 2e-12 m and 2e-9 m/s of the recorded spindle states and 1e-5 N of the recorded terrain forces over 300 steps.
- `RoverNode` is the physics of `ChVehicleCosimViperNode` and `ChVehicleCosimCuriosityNode` behind `WheeledMbsNode`: the rover of `robot::viper` or `robot::curiosity` at the initial location raised by the terrain height and turned by the initial yaw, its wheels as spindles in the C++ order, and the load (rover mass less the wheels) / wheel count on each tire node. The rover models do not step, so `advance` is an error and the node covers the initialization and the step-0 synchronization. `vehicle_cosim::Serial` runs the phases of `serial` one at a time. `rust/tests/vehicle_cosim_rover.rs` and `.mjs` (`cosimRoverExchange`) compute every rank (rover, rigid terrain, bypass tires) and reproduce all 108 and 154 recorded messages of the compiled runs within 8e-16. The C++ nodes pass a null driver to the rover without `SetDriver` and leave the initial yaw unset; here the drive mode defaults to direct and the yaw to zero.
- `ChronoTerrainType` and `spec_type` / `spec_size` are the type names and specification readers of `ChVehicleCosimTerrainNodeChrono`, the base of the Chrono terrain nodes: an unreadable text or one without "Type" or "Patch dimensions" gives UNKNOWN and a zero size, as in the C++; a "Type" or size entry of another JSON kind, on which rapidjson has no defined result, and a text above 64 KiB are errors. `RigidTerrain::from_json` and `ScmTerrain::from_json` read their type and patch size through the same functions. `createCosimTerrainTypes(source)` gives `typeName`, `typeFromString`, `typeFromSpec` and `sizeFromSpec` in JavaScript; `rust/tests/vehicle_cosim_terrain_types.rs` and `.mjs` compare them with the compiled class over the seven specification files and ten edge texts.
- `ScmTerrain` is `ChVehicleCosimTerrainNodeSCM`: the SCM grid of `SCMTerrain::Initialize(length, width, spacing)` centred at (length / 2, 0, 0) and a free proxy per tire; `ScmTerrain::from_json` reads an SCM specification file. The C++ soil rays meet a proxy mesh through `cbtChTriangleShape::rayTest`: the face moved by the proxy contact radius toward the ray, a cylinder around each edge and a sphere at each vertex (ChSystemSMC has no collision envelope). Here each face and two copies moved by the radius along both normals are ray-cast, which gives the C++ depth on faces; the edge cylinders and vertex spheres are not modelled. Over the recorded SCM run 97 of 5512 ray hits are on an edge cylinder, where the ray here meets the face itself 2.1 to 2.5 mm higher; three of them touch soil that is not already pressed deeper, and those exchanges differ by up to 21 %. The other 297 terrain forces agree within 1e-4 of the recorded force before the first of them and 3e-4 after it. Closed loop (`rust/tests/vehicle_cosim_scm.rs`, and `scmTerrain` in `rust/tests/vehicle_cosim_rig.mjs`) the spindle stays within 6e-5 m and 5e-3 m/s of the C++ run. Active domains are not used: the whole grid is tested.
- `GranularOmpTerrain` is `ChVehicleCosimTerrainNodeGranularOMP` with SMC contact: the open container, spheres of one radius and density generated on a grid, a close packing or a Poisson disk (in one volume or layer by layer), settling (`settle`, a fixed duration or a kinetic-energy threshold), the packing density, checkpoints, and one rigid proxy per tire or shoe with its boxes, spheres, cylinders and triangle meshes. Its system is `multicore_contact::system::SystemSmc`, the step of `ChSystemMulticoreSMC`; proxies enter it in collision family 1 without collisions among themselves (`add_body_in_family`). `SystemSmc` takes at most 4096 bodies, so a bed holds at most 3840 particles. A checkpoint keeps six digits, and the reader scales each rotation to unit length so that the restored bed can step. `rust/tests/vehicle_cosim_granular_omp.rs` and `.mjs` (`createGranularTerrain`) replay four beds of 63 to 135 particles over 50 steps of the compiled node with zero difference in every position, rotation, speed, contact count, energy and container force; `rust/tests/vehicle_cosim_granular_rig.rs` and `.mjs` (`createCosimReplay` option `granularTerrain`) run the node in the single-wheel rig for 150 steps: every terrain message of the open loop is equal to the recorded one, the closed loop stays within 2.1e-13 m, 3.0e-10 m/s and 3.7e-7 N. Under SMC the C++ system forces the collision envelope to zero, so the envelope of a tenth of the radius that the node sets has no effect; the mesh interface and NSC are not ported.
- `GranularDemTerrain` is `ChVehicleCosimTerrainNodeGranularDEM` on the CPU DEM of `rust/src/dem` in place of the CUDA `ChSystemDemMesh`: the domain centered at the origin, one meter higher than the bed, sampled in `float` as in the C++, settling, the packing density, checkpoints, and one triangle mesh per tire or shoe moved to the received state, which returns the contact force and the torque about its origin in the absolute frame. The C++ node needs a CUDA device; `rust/tests/vehicle_cosim_granular_dem.rs` and `.mjs` (`createGranularDemTerrain`) compare its host statements for five specifications: counts and contact coefficients exact, positions within one `float` unit (the port samples in `double` and rounds; `ChSampler<float>` computes in `float`). The generator cuts the methods out of the C++ source and compiles them against Chrono_core with a stand-in for the CUDA system, so a change of the C++ changes the table. `rust/tests/vehicle_cosim_granular_compare.rs` settles the same bed in this node and in `GranularOmpTerrain`: both floors carry the weight of the bed within 2.1e-6, and each grain overlap follows its own contact law; in the single-wheel rig the tire meets the DEM bed 2 steps before the OMP bed, whose settled surface is 1 mm lower, natively and through Wasm (`createCosimReplay` option `granularDemTerrain`). The DEM has one coefficient set for grain, wall and mesh contacts, so a proxy whose composite material differs from the terrain's is refused; obstacles and the mesh interface are not ported.
- `TrackedVehicleNode` (`rust/src/vehicle_cosim/tracked_vehicle.rs`) is `ChVehicleCosimTrackedVehicleNode` over a `TrackedVehicleModel`: the vehicle placed at the initial location raised by the terrain height with the initial yaw, the shoes of both tracks, the ground contact geometry and mass of a shoe, shoe forces cached until the next step, driver inputs taken before the driver synchronizes (throttle 0.5 without a driver), and with a DBP rig the driveline disconnected and both sprockets driven at the rig's motor speed. `InitialTrackedVehicle` provides the model from the port's tracked vehicle files at the initialized configuration. The port has no stepped `ChTrackedVehicle` (free chassis, two track assemblies, driveline, powertrain; `driveline::track::RigDynamics` steps one track assembly on a fixed chassis), so it refuses to step: `rust/tests/vehicle_cosim_tracked.rs` and `.mjs` (`replayTrackedVehicle`) replay the initialization and step 0 of the compiled M113 node beside the rigid terrain node within 1.8e-15 and stop at the next step.
- `DbpRig::output_line(time)` is one line of `DBP.dat` as `ChVehicleCosimWheeledMBSNode::OutputData` writes it (seven values in `std::scientific` with precision 7, each followed by two spaces), `None` before the time delay; `dbpOutputLine(time)` of `createCosimReplay` returns it in JavaScript. `results.dat` and the frame files of the nodes are not written.
- The C++ rigid terrain reader tests "Hertz" twice, so "PlainCoulomb" in a specification file keeps the Hertz model; `RigidTerrain::from_json(text, true)` reproduces that, `false` selects plain Coulomb.
- The C++ rigid tire node reports a tire mass of 0 kg, because the co-simulation never initializes the tire's `ChPart` mass. The rigid and SCM terrain nodes send a path of three points along the patch length of the specification file, which `SetDimensions` does not change. Both behaviours appear in the traces.

- `WheeledVehicleNode` is the model of `ChVehicleCosimWheeledVehicleNode`: a `VehicleSpec` with an optional `ShaftPowertrainSpec`, stepped by `WheeledVehicle` on a node system with the Chrono Barzilai-Borwein solver (100 sweeps) and a 0.6 m/s recovery clamp. `InitializeMBS` places the vehicle at `init_loc` above the terrain height with `init_yaw` and gives each spindle a quarter of the vehicle mass as its load. `ApplyTireInfo` mounts the node's dummy tire, which adds the tire mass and 0.1 kg·m² per axis to each spindle. Each step applies the received spindle forces through the spindle accumulators and drives with throttle 0.5. `createCosimWheeledVehicle(source, manifestJson, parts, { engine, transmission, initLoc, initYaw })` exposes it in its own instance, with `initialize(height)`, `applyTireInfo`, `step(forces, h)` and `state()`. The drawbar-pull rig of this node is not ported. `tests/vehicle_cosim_wheeled.rs` and `.mjs` replay `vehicle-cosim-wheeled.csv` from `src/tests/rust/vehicle-cosim-wheeled.sh`, which runs the node sequence without MPI, with spindle forces from a stand-in terrain law. The law pulls each contact point against its slip velocity with `0.8 Fz tanh(slip / 1 m/s)`. Over 1.5 s the forward speed (4.0e-3 m/s), spindle speeds (0.038 rad/s) and gearbox output torque (16 N·m of up to 1191) stay within the spread of Chrono runs with 100 to 300 solver sweeps. The pose and the engine speed depart beyond that spread: by 6.9 mm and 5.1e-3 rad in yaw, against 1.8e-4 m and 4.9e-5 rad between the Chrono runs, and by 3.5e-2 rad/s on the engine. The same yaw drift appears in the wheeled-sync replay of the stepped vehicle.

### ROS 2 CDR streams

`ros::CdrWriter` and `ros::CdrReader` are core::CdrWriter and core::CdrReader:
little-endian XCDR1 with the 4-byte encapsulation header (`new`) or without it
(`without_encapsulation`), alignment counted from the first byte of the body,
strings with their NUL, `bytes`, `blob` (a uint32 length and the bytes),
`bytes_written`, `position`, `remaining` and `skip`. A string of length 0 reads
as the empty string, as in C++. `string_bytes` gives the bytes that C++ keeps (a
NUL inside, text that is not UTF-8); `string` refuses only text that is not UTF-8.
A string without its NUL is refused with the position after its length. In
JavaScript `rosCdrWrite(source, [[type, value]])` returns the stream in
hexadecimal and `rosCdrRead(source, hex, [[type]])` the values with their
positions (`stringBytes` reads a string as hexadecimal bytes); 64-bit integers are
decimal strings; one call takes at most 65536 fields (`rust/tests/ros_cdr.rs`, `.mjs`).

### ROS 2 IMU messages

```js
const imu = await createRosImu(source, { rate: 100, frameId: "imu" });
const packet = imu.advance(0.01, 0.01, [0, 0, 9.81], [0, 0, 0]);
```

Use `ros::ImuHandler::new(rate, frame_id)` in Rust. Supply simulation
time, elapsed seconds, sensor-frame acceleration in m/s² and angular
velocity in rad/s. The result is an encapsulated little-endian
`sensor_msgs/msg/Imu` CDR packet, or `null` in JS and `Ok(None)` in
Rust between ticks. Rate zero emits every step. The scheduler carries
excess time and emits at most one packet per call. The latest sample’s
deviation from the running mean gives Chrono’s covariance estimate.
Orientation fields stay zero. The caller provides synchronized readings
and handles transport.

### Native language bindings

The native library exports a small C interface for independent NSC
systems, rigid bodies, mesh contact, revolute joints, stepping and motion
queries. Use [World](bindings/chrono_native.py) as a Python context
manager and [ChronoRs.World](bindings/ChronoWorld.cs) in a C# `using`
block. Each owns a handle. Body indices are local to that handle.
Positions are in metres, principal moments in kg·m², rotations in WXYZ
order and velocities in world coordinates. The adapters are independent
of the existing SWIG modules.

Run the comparisons from the repository root on Linux. The last two
commands require Mono.

```sh
cargo build --locked --lib
python3 -B rust/bindings/test_pendulum.py "$PWD/target/debug/libchrono_rs.so" rust/tests/binding-pendulum.csv
mcs rust/bindings/ChronoWorld.cs rust/bindings/TestPendulum.cs -out:target/TestPendulum.exe
LD_LIBRARY_PATH="$PWD/target/debug" mono target/TestPendulum.exe rust/tests/binding-pendulum.csv
```

In JS `world.addBody({ mass: 1, inertia: [0.04, 0.1, 0.1] })` accepts
explicit principal moments for any shape. Omitting them retains the
shape defaults. All three supplied moments must be positive and finite.

Use `attach_mesh(body, vertices, triangles, sweep_radius)` in Python
or `AttachMesh` in C# before stepping. Vertices are in local metres and
triangles use zero-based indices. Each array supports up to 65,536
entries. Give both meshes positive sweep radii. `set_mesh_hertz()` or
`SetHertz()` selects default Hertz material. `set_mesh_nsc(friction,
max_recovery_speed)` or `SetNsc` selects NSC with the BB solver. Use
`contact_load(body)` or `GetContactLoad` for the net force and moment
about the current body center in world axes.

`contact_reports()` or `GetContactReports()` copies the last accepted step’s
contacts in solver order. Normals point from A to B. Signed distances
are negative for penetration. The two world points use the pre-step
geometry. Force and direct couple act on B in world axes. The direct
couple excludes the moment of the contact force. A concurrent step
invalidates a read in progress. Retry the whole read in that case.

Call `rotation(body)` or `GetRotation(id)` to read a WXYZ orientation
and world angular velocity in rad/s. With NSC use
`set_contact_resistance(body, rolling, spinning)` or
`SetContactResistance(id, rolling, spinning)` on **both** bodies.
These lengths in metres bound each direct couple relative to the
normal force. The smaller length on the two bodies applies for each
component. A zero disables that component. The net contact moment
already includes direct couples.

NSC contacts start at the collision envelope of the two bodies, 0.03 m
for each body by default. Call `set_collision_envelope(body, envelope)` or
`SetCollisionEnvelope(id, envelope)` to change it. A zero gives contacts
at overlap only.

```sh
python3 -B rust/bindings/test_mesh.py "$PWD/target/debug/libchrono_rs.so" rust/tests
mcs rust/bindings/ChronoWorld.cs rust/bindings/TestMesh.cs -out:target/TestMesh.exe
LD_LIBRARY_PATH="$PWD/target/debug" mono target/TestMesh.exe rust/tests
```

#### Checkpoint exchange across bindings

Python `world.checkpoint()` returns bytes. Restore an independent world
with `World.from_checkpoint(library, data)`. In C# use `world.Checkpoint()`
and `World.FromCheckpoint(data)`. These methods share the Rust `CHRS/RIGD`
format with `System::from_checkpoint` and JavaScript `world.restore(bytes)`.
Stored state includes pending loads and contact history. The list of contact
reports starts empty after a restore. The native transfer limit is 64 MiB.

Run the following after the Linux builds above to pass the same active
mesh contact from Python through Wasm to Python and C#.

```sh
cargo build --offline --locked --release --lib --target wasm32-unknown-unknown
LD_LIBRARY_PATH="$PWD/target/debug" bash rust/bindings/checkpoint-exchange.sh \
    "$PWD/target/debug/libchrono_rs.so" \
    target/wasm32-unknown-unknown/release/chrono_rs.wasm mono target/TestMesh.exe rust/tests
```

### Model import and geometry

- `opensim::Model::parse(xml)` and `await parseOpenSim(source, xml)` read parent-first OpenSim 30000 rigid trees in metres and newtons. The JS result includes `bodies`, `joints`, `gravity`, `ignoredCoordinateActuators` and a `world`. Pin, ball, universal and weld joints support initial offsets with zero initial speed. Any other joint type becomes a spherical stand-in, as ChParserOpenSim builds it: a CustomJoint with the initial offset of its SpatialTransform (LinearFunction, Constant, SimmSpline and NaturalCubicSpline axes; an axis with another function is skipped), another type with none; each joint carries `type_name` and `standin` (`type` and `standin` in JS) as JointInfo does (`rust/tests/parser_opensim_standin.rs`, `.mjs`). ControllerSet records, such as the PrescribedController of the actuator demo decks, are read into `controllers` and drive nothing, as the C++ parser reads none of them. Moving bodies need positive principal moments; products of inertia (`products`) give the body its principal axes in `system()`. `PointActuator` and `TorqueActuator` records become `actuators`; `Model::apply_actuators(world, excitations)` and `applyActuators(excitations, { compiledQuirks })` load them for the next step, one modulation per actuator. Without `compiledQuirks` a local point is in the body reference frame and a local axis in body A axes, as OpenSim documents. The records that the C++ parser does not read stay out of the model and are listed in `skipped` (type and name): constraints, contact geometry and forces other than the point and torque actuators (muscles, coordinate limit forces, a CoordinateActuator whose coordinate is not unique); every unread model set (MarkerSet, ComponentSet, ProbeSet, defaults) is ignored; a coordinate gives its default value only (its clamp, lock, prescription, range and default speed are skipped); a repeated joint name keeps every joint. The four decks of `data/opensim` that use these records (Rajagopal2015, ScapulothorachicJoint_Shoulder, dancing_dude, newton_cradle) load with the bodies, masses, inertias and joint frames of the compiled parser. OpenSim normalizes the axis of a CustomJoint TransformAxis and the port does too; `Model::parse_with(xml, true)` and `parseOpenSim(source, xml, { compiledQuirks: true })` keep the non-unit quaternions that QuatFromAngleAxis gives the C++ (ChParserOpenSim.cpp:555). The model acts only on the world that its import installed (or a checkpoint of that world restored into it): after `reset`, another import or the restore of a checkpoint of another world (other body masses, inertias or fixed flags), `applyActuators` throws. In Wasm a document has at most 8 MiB, and the largest that the XML reader takes (about 3,100 bodies) needs 27 MiB ([wasm_import_limits.mjs](tests/wasm_import_limits.mjs)).
- `step::parse(text)` and `await parseStep(source, text)` read bounded ASCII STEP files with rigid mapped occurrences. Each record gives the product path, parent index, world placement, volume in m³ and world center in metres. Assembly volumes sum the descendants, including repeated instances. Faces with planar line or circular edges, cylindrical sectors and full conical or toroidal bands are integrated in closed form. Every other face is integrated by Green's theorem in its parameter plane with Gauss rules (exact in V on polynomial patches); forced through this path in a one-off check (not a test), the analytic faces of the robot reproduced the closed forms within 1e-13 relative: rational and polynomial B-spline curves and surfaces, ellipses, spheres, tori, linear extrusions and surfaces of revolution, with seams, poles and collapsed spline sides. A BREP_WITH_VOIDS removes its cavities. Files up to 16 MiB, 200,000 entities and one million values are accepted, with 40 million weighted surface evaluations and vertices at most 3e-5 m off their curves; one call stays below 96 MiB of Wasm memory. The robot of demo_CAS_robot (7.8 MB, 2,310 faces) takes about 5 s natively and 8 s in Wasm. Unsupported geometry fails the import. On that robot OCCT's own BRepGProp rules disagree with each other by up to 3.5e-4 in volume and 8e-5 in inertia, so [cascade_mass.rs](tests/cascade_mass.rs) bounds each value by that spread.
- `step::find_named(shapes, pattern, to_root, compiled_quirks)` and `await findStepShapes(source, text, pattern, options)` follow ChCascadeDoc::GetNamedShape on the `parseStep` list: `/` separates assembly levels, `*` and `?` are wildcards and `#n` selects the n-th match of a level, counted over the whole scan as in the C++. All matches return in scan order with their index and world frame, or the frame relative to the parent assembly when `to_root` (`locationToRoot`) is false. The compiled C++ ignores that flag and always returns the world frame; `compiled_quirks` reproduces it. Patterns are limited to the 199 bytes of the C++ buffer. Lookups read only the product tree, as `step::parse_tree` and `parseStep(source, text, { tree: true })` do, so they work on files whose solids are not measured yet, such as the robot of demo_CAS_robot. `step::dump` and `dumpStep` give the ChCascadeDoc::Dump text, and `step::root(shapes, n)` the n-th free shape counted from 1.
- `line.segmentDistance(other, samples)` returns `mean` and `maximum` for points sampled on the argument and projected onto the receiver. Rust calls this `segment_distance`. As in Chrono, the step is 1/N over the unit parameter interval. Repeated floating-point addition may produce an extra sample while the denominator remains N.

- `mbs_yaml::Model::parse(wrapper, &catalog)` or `await parseMbsYaml(source, wrapper, catalog)` reads a Chrono 11 MBS wrapper with its model and solver files into an `MbsDescription` and builds the world as `ChParserMbsYAML::CreateSystem` and `Populate` do; `Model::build(description, model_frame, prefix)` builds a description in a model frame with a name prefix. Bodies keep their REF pose, COM frame, inertia and initial velocities; joints become the `ChLinkLock` family (point-line along the model X axis and point-plane with normal Z, as the joint frame of the C++ parser has no rotation for them), `ChLinkUniversal` or a generic bushing; distance constraints, TSDA laws, linear RSDA laws, body loads, load controllers and rotation-speed and linear motors (position, speed, force, with a free, prismatic or spherical guide) are built from the existing elements; a rotation-speed motor is one `ChLinkMotorRotationSpeed` (`Joint::rotation_speed_spindle`) with the REVOLUTE, CYLINDRICAL or FREE spindle of the file. A part that the port cannot build fails with a `BuildError` that names the part kind, its name and the reason (other solvers than Barzilai-Borwein, other integrators than linearized implicit Euler, a frame acceleration, rotation angle and torque motors, nonlinear RSDA laws, collision shapes other than one centred sphere or box, and a bushing with the Barzilai-Borwein solver, which `ChSolverBB` refuses as well). `step()` advances one configured step; `set_load` and `set_actuation` (JS `setLoad`, `setActuation`) take the place of attached controllers, and `command`, `motor_speed` and `motor_reaction` report the motors. Initial velocities, body loads and load controllers in global axes stay as written when a model frame is given, as in the C++. By default the build follows the schema: the initial linear velocity is that of the reference frame and the angular velocity is in reference axes, a controller load acts in the step that it is set for, and an unknown joint type, a repeated name and universal axes without a plane are refused. `Model::parse_with` and `build_with` with `compiled_quirks` (JS option `compiledQuirks`) reproduce the compiled C++ instead: velocities of the COM frame, the silent fallbacks, and a controller load that acts one step late after the first step. The [replay](tests/mbs_yaml_build.rs) steps five models of `data/yaml/mbs`, a synthetic model, a point-line and point-plane model (largest error 3.5e-12), a model with a speed motor on each of the three spindles (6.7e-12) and a framed model 400 times against the real parser: positions and rotations match within 1.5e-11, velocities within 2e-11 except a 4.4e-11 spike of the cylindrical joint, whose 100 solver iterations stop short of convergence.
- `mbs_yaml::description::MbsDescription::load(wrapper, &read, reference, &exists)` or `await describeMbsYaml(source, "wrapper", label, text, catalog, reference)` reads a whole Chrono 11 multibody specification into typed values in SI units: bodies with contact and visual geometry, every joint kind with bushings, constraints, TSDA and RSDA force laws, body loads, load controllers, motors with their functions, solver and integrator settings, output and visualization settings, and FEA beams, sections and constraints. `read_model` and `read_solver` (JS kinds `"model"` and `"solver"`) read one file. The caller reads files: `read` answers each name that a file mentions and `exists` answers for each mesh. The description builds no world. A list in it keeps file order, and a repeated name keeps its first entry as the C++ map does. The result reports `notes` for the fallbacks that the C++ applies without a message (an unknown joint, visualization, colormap, glyph, output or motor-actuation name, a contact shape of unknown type, an unsupported spring law) and `ignored` for keys that the C++ never reads. Types and ranges that yaml-cpp rejects are errors, as are the entries that the C++ throws on (beam types Euler, Cosserat and Timoshenko, shells, node-to-face constraints). A body that is not fixed and has no `mass` key, a duplicate curve point and an unknown contact method fail. The [replay](tests/parser_mbs_yaml.rs) compares 9,811 values from the real parsers on 62 files. `data/yaml/fea/model_beams.yaml` uses an older schema (`FEA_beams`, `TYMOSHENKO`): the C++ never reads those keys, so the description lists them in `ignored`.
- `mbs_yaml::vehicle::VehicleDescription::load(wrapper, &read, reference, &exists)` and `WheelRigDescription::load` (JS kinds `"vehicle"` and `"wheelrig"` of `describeMbsYaml`) read the Chrono::Vehicle files: the vehicle wrapper with its model file (the JSON files of the vehicle, engine, transmission, tire and terrain, the vehicle type from the `Template` of the vehicle JSON, the initial pose and the chase camera) and the wheel rig wrapper with its rig, terrain and solver files (a JSON-based or custom wheel assembly with its parameters, the tire collision type, normal load and camber, rigid, SCM and granular terrain with the patch size, the test mode, speed, slip-angle and steering functions, constant slip, the active domain and the plot figures). The caller supplies the files, and `exists` answers for each JSON file by its resolved name. The vehicle JSON may carry comments, as the C++ reader allows. A terrain of type SPH, which the rig uses for CRM, is refused with a named error: reading it needs the SPH description, and the reference build has no CRM support, so no C++ value exists for it.
- `mbs_yaml::fsi::FsiDescription::load(wrapper, &read, reference, &exists)` (JS kind `"fsi"` of `describeMbsYaml`) reads a Chrono::FSI wrapper as `ChParserFsiYAML` does: the multibody wrapper into an `MbsDescription`, the fluid type (SPH or TDPF) from the `type` of the fluid file as `ChParserCfdYAML::ReadFluidSystemType` does, the `fsi` block (name, angle unit, data path, FSI bodies with their collision shapes, node directions, FSI meshes with their BCE patterns) and the co-simulation settings (step, end time, gravity, frame acceleration, output, visualization). Unknown node-direction modes and BCE patterns, a wrapper not of type FSI and a fluid file of another type are refused as in the C++. The fluid file is read by the SPH or TDPF reader below into `fluid_model`; `FsiDescription::load_with` passes their `ReadOptions` (JS `compiledQuirks`), so the shipped `wave_tank` wrapper loads only with `compiled_quirks`. The [replay](tests/parser_mbs_yaml.rs) compares the ten wrappers of `data/yaml/fsi` with the C++ reader bodies compiled against stand-ins of the Chrono::FSI types.
- `mbs_yaml::sph::SphDescription::load(label, text, &read, options)` and `mbs_yaml::tdpf::TdpfDescription::load(...)` (JS kinds `"sph"` and `"tdpf"` of `describeMbsYaml`) read a Chrono::FSI fluid file with its model and solver files as `ChParserSphYAML` and `ChParserTdpfYAML` do: for SPH the physics problem, geometry type, fluid and soil properties, initial states, wave tank (with its bottom profile, at most 10,000 points, and delayed actuation), fluid domain, container, computational domain and every `SPHParameters` value with the defaults of its constructor; for TDPF the HDF5 file and reference points, the none, regular and irregular sea states (at most 2^20 frequency and direction bins, and at most 10,000 reference points, which bound the memory of one read), radiation kernel processing, state-space options, excitation and diagnostics. Keys that neither the schema nor the C++ reads, enumeration names outside the schema and values outside its ranges are errors; keys that the schema allows where the C++ does not read them (the height, period, phase and stretching of a wave type that does not use them, the domains beside a wave tank) are accepted with a note; with `ReadOptions { compiled_quirks: true }` (JS option `compiledQuirks`) the readers keep what the compiled C++ keeps: unknown keys ignored, unknown names replaced by the reader defaults, numbers outside the schema ranges kept (the shipped `wave_tank/sph_solver.yaml` misspells `DIFUSSION`, which becomes XSPH), a zero wave period giving an infinite frequency, a smoothing window below 3 widened, and the `BoxSide` bits that `ReadWallFlagsCylindrical` sets for the bottom and top walls of a cylindrical domain (by default the `CylSide` bits that the schema means). The [replay](tests/parser_fluid_yaml.rs) compares 2086 values of the 10 fluid files of `data/yaml/fsi` and 24 synthetic files with the real readers (largest relative error 1.1e-16), and checks that the 10 files that they reject are rejected.
- `FsiDescription::heave()` (JS `createHeaveFromYaml(source, wrapper, catalog, reference)`) builds the one-axis heave model of `tdpf` from a TDPF wrapper: the mass, center height and vertical velocity of the single FSI body, the FSI gravity (on the body weight and, through `FsiDescription::heave_model`, on the buoyancy and the hydrostatic stiffness, which scale by g/9.81 from the gravity of the hydrodynamic file, as `ChFsiFluidSystemTDPF` passes the FSI gravity to the SEA-Stack `HydrostaticsComponent`; the excitation keeps the `rho g` of the file, as the SEA-Stack HDF5 reader applies it), the damping of a vertical linear TSDA damper to a fixed body, and the regular wave or still water of the fluid file with its ramp; the co-simulation step is `FsiDescription::step`, with which `ChFsiSystem::DoStepDynamics` advances the multibody system in one step (the step and the integrator of the multibody solver file are not used; the heave model steps semi-implicitly). It refuses what the heave model does not represent: a hydrodynamic file other than the embedded `fsi-tdpf/sphere_5.0/sphere.h5` (so `data/yaml/fsi/sphere_decay`, which names the 0.12 m sphere, is refused), reference points, a water depth, a heading other than 0, irregular waves, radiation truncation, smoothing or taper, state-space radiation, IRF or polar excitation, FSI meshes, a frame acceleration, a co-simulation step that is not positive, a rotated FSI body, an initial velocity across Z or an initial angular velocity, a joint other than one prismatic guide along Z, a TSDA spring, and every other multibody part. The [test](tests/parser_fluid_yaml.rs) builds `data/yaml/fsi/sphere_regular_waves` checks 300 steps bit-equal to a `Heave` built by hand with the same settings and the scaled hydrostatics, and checks that a sphere of the displaced mass stays at its reference height at 4.905 m/s² (no C++ run: Chrono::FSI-TDPF needs SEA-Stack and HDF5), and the refusals of a TSDA spring, a horizontal guide, a heading of 30°, the 0.12 m sphere file, a radiation truncation, polar excitation, a horizontal or upward gravity, the decay wrapper and an SPH wrapper.
- [audits/yaml-schema-keys.md](audits/yaml-schema-keys.md), from `audits/yaml_schema_keys.py`, lists the differences between the YAML schemas of `data/yaml/schema` and the keys that the C++ YAML parsers read.

### Structural and mechanical models

- `beam::solve_sections` and `solveFrameSections(source, nodes, beams)` return static displacements and support reactions. Supply local YZ `centroid` and `shearCenter` pairs and a `rotation` in radians under each JS beam’s `section`. For linear dynamics use `beam::assemble_lumped` and `beam::lumped_reactions` or set `beamMass: "lumped"` in `createDynamics`. Supply each beam’s section, `massPerLength`, `polarInertiaPerLength` and optional `massCenter: [My, Mz]` in the reference YZ plane. Inertias refer to the mass center. Set `transverseInertiaPerLength: [Jyy, Jzz, Jyz]` for Rayleigh sections with Jxx = Jyy + Jzz. Omit it for the Euler approximation. `reactions()` returns forces and torques at stationary supports after initialization.
- `ffrf::Model::evaluate` and `createFfrf(source, model)` evaluate reduced floating-frame mass, forces and mean-axis constraints for a supplied state. Provide the boundary configuration and reduced matrices from a consistent offline reduction. See [the model layout](tests/modal_ffrf.mjs) for the flat row-major format.
- `ffrf::skew`, `ffrf::left_coefficients`, `ffrf::inverse_left` and `ffrfRotationMaps(source, theta)` port `ffrf_rotation` of ChFfrfRotation.h, the inverse SO(3) left Jacobian `I - [theta]/2 + a [theta]^2` with a series below 0.1 rad; `ffrf::measured_limit` gives the text of `ffrf_tolerances::MeasuredLimit`. [fea_ffrf_rotation.rs](tests/fea_ffrf_rotation.rs) and [fea_ffrf_rotation.mjs](tests/fea_ffrf_rotation.mjs) replay 42 compiled rotation vectors to 3.5e-16 relative and eight texts exactly. The functions accept any finite vector as C++ does; `Model::evaluate` keeps the rejection of a nodal rotation of pi or more that ChFfrfBody applies first.
- `driveline::differential_power` and `train.differentialPower(differential, clutch)` report `input`, `outputs` and `lockLoss` in watts for a symmetric planetary link and its locking clutch. Read the powers immediately after stepping. Positive loss means dissipation.
- `thermal::ThermalMesh` and `createThermalMesh` support changing temperature constraints. Mark a node with `set_fixed` or `setFixed`. Prescribe endpoint values with `step_prescribed`, `step_direct_prescribed` or `stepPrescribed(dt, new Map([[id, temperature]]), {direct: true})`. Omitted fixed nodes hold their temperatures. Released nodes retain their temperatures and applied power. The report includes rates, reservoir reactions in watts and thermal energy in joules.
- `System::fiala_kinematics(id)` and `world.fialaKinematics(id)` report the mounted Fiala tire’s contact flag, nominal longitudinal slip, slip angle, camber and the internal slip and angle used by its force law. Read the values before stepping to compare with the loads for that step. Clear wheels report zeros. Angles use radians.
- `diffusion::volume_sources` and `mesh.volumeSources(density)` integrate nodal W/m³ values into nodal loads in watts, including on curved ten-node tetrahedra. `diffusion::boundary_heat_flow` and `mesh.boundaryHeatFlow(temperature, conductivity)` integrate outward power in boundary face order from the adjacent temperature gradient. Use prescribed-node reactions for the discrete heat balance.
- `shaft::GearNetwork` and `createShaftGearNetwork(source, { shafts, gears, clutch, alpha: -0.2 })` allow branching. Each gear uses `{ a, b, ratio, stiffness, damping }` with shaft indices a and b. One clutch uses `{ a, b, capacity }`. Call `step(dt, torques, modulation)` with modulation from 0 to 1. This fixed-step HHT model follows Chrono’s direct solver. It can exceed the limit before two consecutive overloads trigger slip. Use the physical tooth torque for power calculations. The reported multiplier measures the HHT correction.
- `shaft::GearChain` and `createShaftGearChain(source, { shafts, gears, alpha: -0.2 })` solve serial compliant gears with fixed-step HHT. Supply one signed ratio, stiffness and damping per adjacent pair, measured at shaft B. Call `step(dt, torques)` for the shaft and gear states.
- `System::universal_reactions` and `world.universalReactions(id)` return both loads in A, B order. Each entry gives the world anchor, force, torque about that anchor, mass center and moment about the mass center. Reports are empty after restore until the next successful step.

### Co-simulation and waves

- `fmi2::VehicleDrive::instantiate()` and `await createFmiDrive(source)` provide a fixed-housing driveline. Call `setupExperiment(0, stop)`, `enterInitializationMode()`, `setReal("step_size", 0.001)` and `exitInitializationMode()`. At each communication point set `driveshaft_torque`, call `doStep(t, 0.001)` and read `getReal("driveshaft_speed")`. The [optional Linux FMU](fmi2/README.md) documents all axial wheel signals and lifecycle calls.
- `fmi3::Exporter` builds FMI 2.0 and FMI 3.0 model descriptions with fmu-forge's attribute rules, value references and vector, quaternion, coordinate-system and moving-frame families; `Description::parse` and `await readModelDescription(source, xml)` read a `modelDescription.xml` back into rows. `fmi2::driver::PathFollowerCosim` and `PathFollowerModex` run the two path-follower units through `fmi2::units::Component`; in JavaScript `await createFmiPathFollower(source, pathText, { modelExchange })` returns the same lifecycle with `setReal`, `getReal`, `doStep` and `derivatives`. Set `compiledQuirks` to reproduce the compiled model-exchange unit, whose derivatives equal its states.
- `fmi_output::write_members` is ChOutputFMU of FMI 2: each archived member (`Member` of bool, int, char, unsigned, real, float, string, enum, array or object, with the causality and variability of its `Entry`) becomes one variable of an `fmi3::Exporter`, named by its path as the C++ names it (`outer.nested[0].list[1]`, a root member with a leading dot), with unsigned values cast to 32 bits. `fmi_output::VisualShapes::add` is AddFmuVisualShapes: for each shape instance `VISUALIZER[i].frame.pos.x|y|z` and `frame.rot.e0..e3` hold the global shape frame, `shape.type`, `shape.owner_id` and `shape.owner` the class and the owner; Before these, a shape with a `ShapeArchive` (box, sphere, ellipsoid, cylinder, capsule, barrel) writes the members of its `ArchiveOut` under `VISUALIZER[i].shape` (`is_visible`, `gbox.lengths.x`, ...); the flags are discrete Booleans, since FMI 2 allows only a Real to be continuous, and the second write of the shape under the same name is left out. `update` moves the frames of an item, as the comment of the C++ class documents (its compiled getters keep the frame of registration). Every call is all or nothing. With `compiled_quirks` the function refuses every shape with archived members, as the compiled class throws on the class version it archives and, without versions, on the continuous `is_visible`. In JavaScript `await fmi2ArchiveVariables(source, entries)` and `await fmi2VisualShapes(source, items, { moves, compiledQuirks })` return `{ rows, values }` (`rust/tests/fmi2_visual_shapes.rs`, `.mjs`).
- `tdpf::Heave::new(HeaveModel::sphere_5m(), HeaveConfig::default())` and `await createHeave(source)` simulate a guided sphere in regular waves. `step(dt)` uses incoming hydrostatic, excitation, radiation and damper forces. JS defaults to 0.015 s. Use zero amplitude and damping for free decay. `regularResponse(dt)` estimates the periodic mean, amplitude and phase lag after transients decay. It assumes more than two samples per cycle and supports up to 100,000 retained velocity samples including the current one. It does not guarantee stability.
- `tdpf::bemio::BemioData::read(bytes, bodies)` reads a BEMIO hydrodynamic file as SEA-Stack's `H5FileInfo::ReadH5Data` does for `ChFsiFluidSystemTDPF`, with the same `rho` and `rho g` scaling, through the library-free HDF5 reader. `HeaveModel::from_bemio(&data, body)` builds the heave model of one body; for the 5 m sphere it equals `HeaveModel::sphere_5m()` exactly. A scalar stored as a string is parsed with the rules of `std::stod`, as the C++ parses it: `0x10` is 16, a number followed by other text leaves 0. The compiled C++ reads a variable-length string as the bytes of a `char` pointer and leaves 0; Rust parses the text, and `BemioData::read_with(bytes, bodies, true)` keeps the compiled 0. In JavaScript use `readBemio(source, bytes, { bodies, compiledQuirks })` and pass `readBemioHeaveModel(source, bytes)` as the `model` option of `createHeave`.
- `tdpf::hydro::HydroModel::new(&bemio, bodies, &HydroOptions)` and `await createTdpfHydro(source, bytes, bodies, options)` are the six-axis hydrodynamic loads of `ChFsiFluidSystemTDPF` on several bodies (SEA-Stack's `HydroModel` as `HydroModelBuilder::Build` assembles it): linear hydrostatics about the centers of gravity of the file with the gravity of the fluid system, radiation by convolution of the impulse response functions with truncation, Savitzky-Golay or moving-average smoothing and a half-cosine taper, and wave excitation in the frequency domain (Cartesian or polar interpolation over frequencies and headings, wrapping past the last heading) or by convolution of the excitation impulse response, which `AUTO` selects for irregular seas of one heading. The sea state is a `ChTdpfSeaState` (`mbs_yaml::tdpf::SeaState`, so `HydroOptions::from_description` takes a parsed `ChParserTdpfYAML` file): regular waves, JONSWAP and Pierson-Moskowitz partitions with cos-2s spreading and MT19937 phases drawn as libstdc++ draws them, or the DFT of an elevation record (`tdpf::waves::parse_eta`). Wave numbers solve the finite-depth dispersion relation with a nonzero `SeaState::g`, as `ChTdpfSeaState` documents, or else with the gravity of the file; `HydroOptions::compiled_quirks` (JS `compiledQuirks`) gives the compiled C++, which replaces a gravity of 9.81 m/s² too and recomputes the wave numbers with the gravity of the file whenever that differs from 9.81 m/s² (`LinearDirectionalWaveField::ApplySimulationEnvironment`). `evaluate(states, time)` refuses a repeated time with the model unchanged (the C++ throws). The [replay](tests/tdpf_hydro.rs) compares 535 load samples and 445 wave samples of seven scenes on the 5 m sphere and the two-body OSWEC with the real `Chrono_fsitdpf` (largest relative load error 5.5e-16, largest wave error 1.0e-15 m). State-space radiation and nonlinear hydrostatics are not ported and are refused.
- `tdpf::floating::FloatingSystem::new(model, bodies, gravity, reference_points)` and `createTdpfHydro(...).float(bodies, gravity, referencePoints)` step free bodies as `ChFsiSystemTDPF` does: the fluid loads at the start of the step, then one Euler implicit linearized step of a `ChSystemNSC` whose mass matrix carries the coupled 6N × 6N infinite-frequency added mass of `ChLoadHydrodynamics` in the inertial frame (`diag(m I, J) + T^T A T` with `T = diag(I, R)`, shifted to the hydrodynamic reference points at initialization) and which the Barzilai-Borwein solver inverts. The [replay](tests/tdpf_floating.rs) compares a tilted spinning sphere in free decay (1200 steps), the sphere in regular waves at 25° with an offset reference point (800 steps) and the free OSWEC flap and base (300 steps) with the real `ChFsiSystemTDPF` (180 samples, largest state error 1.6e-12, largest relative load error 2.3e-12).
- The built-in coefficients cover one heading. For a custom JS `model` pass `referenceZ`, `buoyancy`, `stiffness`, `addedMass`, `excitation` rows of angular frequency, magnitude and phase, and `radiation` rows of lag and kernel value. Use SI units and uniformly spaced frequencies. No HDF5 reader is required at runtime.

For time-resolved LiDAR, call `const scan = world.beginScan(options)`,
advance the simulation and read `scan.finish()`. The result includes
`columnTimes` in seconds. The corresponding Rust entry points are
`LidarWindow::capture` and `Lidar::scan_window`. The last beam fires
before the end of the window. A reset or restore invalidates open scans.
One lidar or radar call through Wasm returns at most 2^19 returns of six numbers each (`world.scan`, `scanHost`, `beginScan`,
`radar` and the ray exports), so that the returns and their rows stay below 96 MiB; `lidar_occlusion.mjs`
measures the largest scans. Natively a grid holds up to 2^21 rays.

### Playback and mutable meshes

- `path_view::PathView` and `await createPathView(source, { frames, dt })` replay absolute poses in time-major order. Each frame contains bodies with `position` and `orientation`. Use `play()`, `tick()`, `pause()`, `singleStep()`, `reset()` and `track(body, localPoint)` for camera tracking. Projection uses top-left pixel coordinates. `dispose()` releases the JS instance.
- On a visual model, `updateMesh(mesh, { heights, colors })` changes local Z and flat RGB for shared mesh vertices. `modulateHeights(mesh, factor)` scales the original heights and updates the color ramp. `meshBuffers(mesh)` returns triangle positions, normals and RGBA. `resetMesh(mesh)` restores the original data. These are CPU operations without a rendering backend.

### Portable library comparisons

- `solver::Bb::solve_chrono_contacts` and `solveBbContacts` solve sliding contact triples in six-coordinate body order. Inspect `iterations`, `residual` and `converged` when comparing solver limits. See the [stack comparison](PARITY.md#contact-stack-and-front-suspension).
- `controller::PathSteering` and `await createPathSteering(source, pathText, { lookahead: 5, gains: [0.5, 0, 0] })` follow a Bézier path. Reset with the initial frame, then call `advance(frame, dt)` to read the sentinel, projected target, signed error, raw output and clipped steering. Call `trackedSegment()` or `PathSteering::tracked_segment()` for the zero-based interval after reset or advance. Set `rear: true` for rear steering. `Pid::update_limited` and JS `updateLimited(error, time, lower, upper)` preserve the integral and raw `output()`.
- `shaft::GearPair` and `createShaftGear` integrate an isolated compliant gear pair with HHT. Supply both torques on each step. Use `Link::compliant_gear_state` or `train.compliantGearState(id)` for slip, rate, tooth torque, stored energy and power loss in an existing train. The physical tooth torque can differ from the HHT correction multiplier.
- `assets::VisualModel` and `await createVisualModel(source)` share mesh and material IDs across local instances. Add a material, assign it with `addMesh({ positions, indices }, material)`, then call `addInstance(mesh, { position, rotation })` for each pose. `snapshot(parent)` supplies world transforms and conservative bounds. `bounds` includes hidden shapes and `visibleBounds` excludes them.
- `coupling::SphereDrop` and `await createSphereDrop(source)` run the sphere and buoyancy participants in one process. `step()` advances one window. Use `trial()`, then `accept()` or `reject()` to control whether the state advances. The fluid supplies a constant force over the solid substeps. Network transport and implicit iteration remain open.
- `precice::Adapter` is ChPreciceAdapter over a `precice::Participant` the caller supplies (the trait mirrors the calls the adapter makes on `precice::Participant`) and a `precice::Solver` that holds the virtual functions. Pass the preCICE XML text to `Adapter::new`, declare interfaces with `add_interface` or `read_configuration_yaml`, then `initialize`, `run` and `finalize`. `precice::partner::ScriptedPartner` is the in-memory participant of the C++ generator. A rejected call leaves the adapter unchanged. After a rollback with several solver steps per window, the C++ hands OnReadCheckpoint the start of the last step and keeps the loop time there; the default returns to the checkpoint time, `set_compiled_quirks(true)` keeps the C++ times. `await tracePreciceAdapter(source, { xml, yaml, participant, window, end, iterations, step, bodies, readTime, frame })` replays the generator runs in the browser and returns the event rows and the error code of a rejected run. The [test](tests/precice_adapter.rs) replays 236 rows of the compiled adapter.
- `precice::Mbs` is ChPreciceAdapterMbs over a rigid `physics::System`: `Mbs::new(system, time_step)`, then `add_coupling_body(body, points)` for each `ChBodyAuxRef`, and use it as the `Solver` of an `Adapter` configured by YAML (the C++ leaves the data types of `AddCouplingMeshInterface` uninitialized). `RIGID_BODY_REFS` meshes read forces at the reference origins and torques, and write positions, rotation vectors, displacements, velocities and accelerations of the reference frames; `RIGID_BODY_POINTS` meshes do the same at points fixed in the reference frames. Checkpoints gather and scatter the system state. `set_before_step` and `set_after_step` are the step callbacks. FEA meshes and hydrodynamic added mass are rejected at initialization, as are data types the C++ only rejects at the first exchange. The C++ caches the weight of a body at `ChSystem::Update`, so a gravity set by a frame acceleration acts one step late, and its OnReadCheckpoint assertion throws when an implicit window takes more than one step; by default the port applies the gravity in its step and restores the checkpoint, and `set_compiled_quirks(true)` on the `Mbs` and the `Adapter` gives the compiled results. `await tracePreciceMbs(source, { xml, yaml, bodies, window, end, iterations, step, gravity, frame })` runs it in the browser. The [test](tests/precice_mbs.rs) replays 456 rows of the compiled adapter.
- `precice::Tdpf` is ChPreciceAdapterTdpf on a `tdpf::HydroModel`: `Tdpf::new(model)`, then `add_coupling_body(frame)` for each hydrodynamic body in the order of the model, and use it as the `Solver` of an `Adapter` configured by YAML. `RIGID_BODY_REFS` meshes of dimension 3 read positions, rotation vectors and linear and angular velocities, which update the body states before each step, and write the hydrodynamic forces and torques in N and N·m at the step end; `GENERIC` data is accepted on a `GENERIC` mesh only. A step requires refreshed states and the current time, and checkpoints are rejected (the solver keeps no state of its own to restore), as in the C++. Dynamic added mass sends zero increments: the receiver holds the infinite-frequency added mass of `HydroModel::added_mass` as its baseline. The C++ constructor from a TDPF fluid leaves the FSI system null, so its `AddCouplingBody` dereferences a null pointer; the port takes the model directly. `await tracePreciceTdpf(source, bytes, options, { xml, yaml, frames, window, end, iterations, initialData })` runs it in the browser on the model of `createTdpfHydro`. The [test](tests/precice_tdpf.rs) replays 80 rows of the compiled adapter.

### Batched 3×3 matrices

Use `multicore_math::Operation::Multiply.apply(&a, &b)` or
`const matrices = await createMatrixBatch(source)` and
`matrices.multiply(a, b)`. Each matrix occupies nine consecutive doubles
in column order, with no padding. Vectors occupy three in XYZ order.
For example, `matrices.multiplyVector([1,2,4,5,6,7,8,9,10], [1,2,3])`
returns a `Float64Array` containing 35, 41 and 48. Binary inputs need
equal record counts. Rust unary operations take `&[]` on the right.
Use `Operation::ALL` and `widths()` to inspect record sizes.

`svd(a)` returns U (9), σ (3) and V (9) per matrix, with A = U diag(σ) Vᵀ.
`polar(a)` returns R (9) and S (9), with A = RS. U, V and R are proper
rotations. Singular values descend by magnitude. A reflection gives a
negative last singular value and signed stretch. Rust exposes
`Operation::Svd` and `Operation::Polar`.

Native batches of at least 2,048 records may use up to eight threads.
`apply_serial` and Wasm use the caller thread. Wasm accepts at most
65,536 records per input. Empty batches are valid. Chrono’s `inverse`
and `inverseTranspose` return zero for nonpositive determinants, even
for reflections. `normalEquations` packs AᵀA as 11, 21, 31, 22, 32, 33.
Invalid lengths, nonfinite results and undefined normalizations fail
the whole batch.

### Core numerics

`triangleQuery(module, [a,b,c], point)` returns area, bounds, plane
projection and the closest triangle point with barycentric weights.
Use `createSurfaceIndex(module, mesh)` to build a reusable tree.
Call `closest(point)` in model coordinates and `refit(positions)`
after changing vertex positions. Changing the topology requires a
new index. Distance is unsigned. Ties prefer the lower face ID.


`bowyerWatson(module, positions)` triangulates at most 4,096 finite
XYZ points in the Z = 0 plane. `delaunay2D(module, positions)` builds
a connected mesh. The default follows Chrono insertion order and
tolerance. Very thin or small input can leave holes or no faces.
Option `{completeHull: true}` checks coverage and retries with normalized
coordinates and wider enclosing triangles. This option uses numerical
checks and can change the triangulation. Contour constraints and holes
are unsupported.


`matrix::Mat6f` holds 36 single-precision values in row-major order.
With `createSingleMath` use `transpose6(a)`, `multiply6(a,b)` and
`transform6(a,x)` on flat arrays. `readBlock6(data,rows,cols,r,c)`
reads six rows and columns from zero-based position `(r,c)`.
`writeBlock6(data,rows,cols,r,c,block)` returns a new Float32Array.
Both block operations accept a final `true` for column-major outer
storage. The block itself always uses row-major order.


`Vec2::map`, `Vec3::map` and `Quat::map` take a mutable slice and a
scalar offset. `data_mut()` updates that slice directly. `get()` reads
a value and `set(value)` writes one. Quaternions use WXYZ order.

`createMappedMath(module, values)` copies up to 1,048,576 doubles into
an isolated Wasm instance. Its `planar(i)`, `vector(i)` and `quaternion(i)`
views share the instance's `data` array. Offsets count scalars. Methods
evaluate both inputs before writing, so windows may overlap.

```js
const m = await createMappedMath(module, [1, 0, 0, 0, 1, 0])
const a = m.vector(0)
a.cross(a, m.vector(3))
console.log(a.get()) // [0, 0, 1]
```


`createQuadrature` instances expose `printTables(first = 1, last = 10)`.
This returns the Gauss–Legendre nodes and weights in Chrono's default
six-significant-digit format. Indices restart at zero for each range.
The numeric implementation uses the stable recurrence for orders
through 64. C++ text was compared through order 16.


`createSingleMath(module)` uses f32 arithmetic through `Vec3f`, `Quatf`
and `Mat3f`. Quaternions are scalar first and matrices are row major.
`normalizeVector` and `normalizeQuaternion` return `{ok, value}`.
If the length underflows, the result is the unit X axis or the identity
rotation with `ok` false. Use unit quaternions for `rotate` and `rotateBack`.

For frame methods supply seven values in XYZ, WXYZ order.
`compose(parent, local)` and `relative(parent, world)` transform a frame.
Use `transformPoint`, `transformDirection` or `transformWrench` for
the corresponding values. Pack a wrench as force XYZ followed by
torque XYZ. The moment includes the arm about the new origin.
`integerMask` converts two or three signed 32-bit components to booleans.
`scaleInteger` preserves the full double multiplier and all integer bits.
`planar`, `planarDot` and `normalizePlanar` use two f32 components.


Use `math::Vec2` or `const plane = await createPlanarMath(source)` for
planar vectors. For example, `plane.rotate([1, 0], Math.PI / 2)` turns
positive X toward Y. `plane.normalize([0, 0])` returns
`{valid: false, direction: [1, 0]}`. The norm uses a direct sum of
squares as in ChVector2d. Extreme magnitudes can underflow or overflow.
Comparisons use both coordinates and a strict tolerance.

`math::PlanarHull::jarvis` and `plane.jarvis(points)` return
`{points, perimeter, area}`. Supply one or more XY pairs. Up to three
inputs keep their order. Larger traversals repeat the starting point
and retain collinear points in input order. On a straight line, Chrono
can close the traversal before reaching the farthest point. Use this
routine to reproduce its ordering. JS accepts up to 65,536 points.
The search budget is 2²⁴ visits.

For XYZ inputs use `math::Vec3` or `await createVector3Math(source)`.
The JS methods include `min`, `max`, `cross`, `fromPolar`, `unitAngles`
and the common planar arithmetic. Polar angles are measured from +X.
The RX angle is unsigned. `lengths(v).chronoMaxComponent` preserves the
C++ signed Y comparison. For `[1,-5,2]` the index is 2 and the infinity
norm is 5. `chronoOrthogonal(v)` uses that same index and falls back to
positive X if its auxiliary direction is parallel to the input.

`mbd_matrix::Matrix33` and `createMbdMatrices` construct diagonal,
symmetric, tensor and rotation matrices. The three off-diagonal entries
use XY, XZ, YZ order with their actual signs. Inverse rotation
conversions require a proper rotation. Exact half turns have no finite
Rodrigues representation.


Use the same compiled module with each of these constructors. For example,
the rational quadratic below traces the first quadrant of a unit circle.

```js
import { createNurbs, createQuadrature } from "./chrono.mjs";
const source = await WebAssembly.compileStreaming(fetch("./chrono_rs.wasm"));
const arc = await createNurbs(source, {
    degree: 2,
    points: [[1, 0, 0], [1, 1, 0], [0, 1, 0]],
    weights: [1, Math.SQRT1_2, 1]
});
const rule = await createQuadrature(source);
const length = rule.integrate1D(16, 0, 1, t => Math.hypot(...arc.tangent(t)));
console.log(arc.evaluate(0.5), arc.arcLength(), length);
```

- Call `Nurbs::split(t)` or `await arc.split(t)` for two independent
  curves. `Nurbs::trim(a, b)` and `await arc.trim(a, b)` keep a subinterval.
  Use normalized parameters. Each piece retains the original knot
  coordinates, with one-sided tangents at the cut. `arc.definition()`
  returns a detached copy of the controls, weights and knots.
- `nurbs::Nurbs` and `createNurbs` take degree 1 to 128, finite 3D
  controls and positive weights. Default weights are one. The public
  parameter runs from 0 to 1. As in Chrono, the tangent differentiates
  with respect to the original knot coordinate. Multiply by the knot
  domain width when integrating over normalized coordinates. Arc length
  excludes jumps and can fail if adaptive quadrature exhausts its budget.
- `second_derivative(t)` in Rust and `secondDerivative(t)` in JS use the same knot units. `curvature(t)` is unsigned and uses inverse model length. The right span applies at a join and the left span at the last endpoint. Zero speed gives `None` or `null`. `project(point, tolerance)` returns the nearest parameter estimate, convergence flag, point, distance and optional curvature. JS defaults to 1e−4. Chrono’s local refinement can miss the global minimum. Check `converged` before relying on the estimate.
- `Line::curve_distance(&other, samples)` and JS `curveDistance(other, samples = 32)` return `mean` and `maximum` over both directions between paths, B-splines and NURBS. Chrono samples the unit interval even for nonunit path duration, projects with tolerance 2e−5 and divides the sum by twice the requested count. Floating-point increments can add a sample, so the reported mean can exceed the maximum. Each direction allows up to a million projection evaluations.
- `bspline::Basis` and `createBSplineBasis(source, { degree, count, knots })`
  also support degree zero. `evaluate(u, order)` returns the first active
  control index and local weight rows from order zero through the requested
  derivative. Orders above the degree give zero up to the limit of 1024.
  The basis, scalar functions and curves allow a million controls. Omit
  knots to use clamped uniform spacing on [0, 1].
- `spline_function::BSpline` and `createBSplineFunction(source, { degree, controlPoints })`
  evaluate scalar values and derivatives with `evaluate(x, order)`.
  Outside the domain the nearest polynomial continues. Supply `constraints`
  in place of control points to interpolate up to 4096 independent
  `[x, order, value]` rows in the domain. Both forms accept `knots`.
- `cubic_spline::CubicSpline` and `createCubicSpline(source, knots, values, options)`
  evaluate value, slope and second derivative in the knot interval.
  WebAssembly accepts 2 to 100,000 strictly increasing knots. Set either
  `left` or `right` to an object such as `{ type: "first", value: 2 }`.
  For a right `"second"` condition, Chrono uses the **left** parameter
  (zero by default). Use `independent: true` or Rust's
  `with_independent_boundaries` to honor each parameter separately.
- `quadrature::GaussLegendre` and `createQuadrature` support orders 1 to 64
  for intervals and Cartesian products in two or three dimensions.
  `triangle` and `tetrahedron` integrate over the unit simplex at orders
  1 to 5. For JavaScript callbacks, Wasm supplies points and weights
  and JavaScript evaluates and sums the integrand.
- `rotation::AngleSequence` and `createRotation(source)` support `ZXZ`,
  `ZXY`, `ZYX` and `XYZ` radians, scalar-first unit quaternions and
  Rodrigues parameters. For example, `quatFromAngles("ZYX", [0.1, 0, 0])`
  returns a quaternion. Chrono's principal angles can lose quadrant
  information on conversion back to angles.

### Frames, tensors and random samples

A basis stores its axes as three column vectors. Transpose that list
for the row-major rotation used by matrix and tensor operations.

```js
import { createBasis, createMbdMatrices, createQuaternionRates, createTensorTools } from "./chrono.mjs";

const basis = await createBasis(source, { axis: "x", direction: [1, -2, 3] });
const matrix = await createMbdMatrices(source);
const rates = await createQuaternionRates(source);
const tensor = await createTensorTools(source);
const q = basis.quaternion;
const motion = rates.fromLocal(q, [2, -0.5, 1], [-1, 0.25, 2]);
const omega = matrix.multiply(matrix.gw(q), motion.dt);
const rotation = matrix.transpose(basis.axes);
const stress = tensor.rotate([1, 2, 4, 0.5, 0.75, -0.125], rotation);
const { principal, directions, vonMises } = tensor.analyze(stress);
```

- `basis::Basis3` constructs a frame along X, Y or Z. A `suggestion`
  chooses the next cyclic axis. Chrono's fallback handles parallel inputs.
  The port rejects axes with squared length error or pairwise dot product
  magnitude above 1e-12. Use `transform(v)` and `inverseTransform(v)` to
  change coordinates.
- `quaternion_rate::QuaternionRate` relates angular velocity and
  acceleration to first and second derivatives of a signed unit WXYZ
  quaternion. Use `fromLocal`, `fromParent` or `fromDerivatives`.
  `fromImaginary` recovers derivative scalar components from their
  vector parts when the quaternion's scalar component is nonzero.
- `mbd_matrix` supports fixed-size double precision matrices. The
  JavaScript interface accepts 3 or 4 rows and columns. `gl` and `gw`
  map quaternion derivatives to local and parent angular rates.
  `fp`, `fm`, `star33`, `star44`, `semiTranspose` and `semiNegate`
  preserve raw quaternion components, including non-unit inputs.
- `tensor::Tensor` uses the order **xx, yy, zz, yz, xz, xy**. The last
  three entries are doubled in engineering strain. Pass `true` after
  the regular arguments of `analyze`, `rotate` or `fromMatrix` to use
  engineering strain. `work(stress, engineeringStrain)` contracts all
  components. Matrix input to `fromMatrix` must be symmetric.
- `eigen3::symmetric_eigen` and `await symmetricEigen(source, matrix)`
  decompose a symmetric 3×3 matrix. `values` ascend and `vectors` stores
  a right-handed basis in its columns. Signs and bases for repeated
  eigenvalues can vary. The solver checks symmetry within 1e-12 of
  the largest absolute entry and uses the lower triangle.
- `distribution::Random` and `await createRandom(source, seed)` use an
  unsigned 32-bit seed. `get()` draws on `[0, 1)`. Use `constant(value)`,
  `uniform(min, max)`, `normal(mean, stdDev)`, `weibull(shape, scale)`
  or `zhang(average, minimum)` to sample directly. `continuum(points)`
  and `discrete(points)` take pairs of coordinates and weights and
  expose `x`, `cdf`, `sample()` and `quantile(p)`. Calls share an MT19937
  stream and a cached standard normal until `reseed(seed)`. Use separate
  instances to reproduce separate C++ streams. Reference draws use
  Linux libstdc++ conventions. Particle and sensor generators are unchanged.

### Inspecting a thermal tetrahedron

Rust `ThermalMesh::element` and JavaScript `mesh.element(id)` expose four
temperature degrees of freedom, rates, offsets, gradients and stiffness.
Use `elementKrm` for the stiffness and capacity combination, `elementLoad`
for scalar shape weights and projected powers and `elementRotation` for
polar rotation columns. Singular deformations are rejected; a mirrored
cell gets the negated reflection, as `ChElementTetraCorot_4_P::UpdateRotation`.

### Thermal conductivity curves

`createThermalMesh` supports `setConductivityCurve(id, [[0, 0.16], [250, 0.17], [300, 0.11]])`.
The positive conductivity varies linearly between samples and stays constant
outside the table. Use `stepImplicit(dt, {maxIterations: 40, tolerance: 1e-8})`
for a consistent capacity matrix and `heatFluxSamples(id)` for the four
quadrature points. The convergence test uses the largest absolute residual
of a free node in joules. Failure rolls back the step. Clear each curve with
`null` before using the lumped or steady solver again.

### Curves, elements and component state

Use `createLineBSpline(source, { degree, points, knots, closed })` or
Rust's `line_spline::LineBSpline` for a 3D polynomial spline. The optional
`closed` flag replaces knot spacing and wraps the first controls. Negative
parameters keep the signed remainder of division by one, as in Chrono.
Both this curve and `createNurbs` expose `sampledLength(sampling)` for
Chrono's chord sum and `nearest(point, tolerance)` for projection. In Rust,
import `line_spline::Line` for these methods. Check `converged` before
using the approximate `parameter`. The search makes up to twelve refinements.
The sampling and search limits are one million intervals each.

For rotations use `createRotationSpline(source, { degree, rotations, knots, closed })`
or `rotation_spline::RotationSpline` with unit quaternions in WXYZ order.
`orientation(s)` samples a path. `evaluate(t)` also returns local angular
velocity and acceleration. An optional second argument to the JavaScript
method maps time to path parameter. These rates use Chrono's finite
differences with a time increment of 0.0001.

`createNurbsSurface(source, { degreeU, degreeV, points, weights, knotsU, knotsV })`
takes a rectangular grid of 3D controls indexed by U then V. Weights
and both knot vectors are optional. `nurbs_surface::NurbsSurface` takes
flat arrays with V varying fastest. Positions, partial derivatives through
second order and unit normals use normalized coordinates in [0, 1].
The normal is undefined for degenerate patches.

- `composite::from_components` and `compositeInertia(source, components)`
  combine full local inertia tensors. Supply `mass`, `inertia: [xx, yy, zz]`
  and optional `inertiaXY: [xy, xz, yz]` as signed matrix entries.
  `position` and `rotation` locate each centroid. Set `isVoid: true` to
  subtract a component with positive mass. The caller checks containment.
  Unlike the incremental C++ class, whose COM stays NaN once a void
  cancels the mass, the batch combines all components at once.
- `composite::rotate_inertia`, `translate_inertia`, `inertia_from_cluster`
  and `inertia_shift_matrix`, with `rotateInertia(source, J, R)`,
  `translateInertia(source, J, offset, mass)`, `inertiaFromCluster(source,
  bodies)` and `inertiaShiftMatrix(source, v)`, are the ChInertiaUtils and
  CompositeInertia helpers. Tensors are 3×3 arrays of rows. A cluster takes
  1 to 100000 bodies with positive masses and accumulates the barycenter
  one body at a time; [core_mass_properties.rs](tests/core_mass_properties.rs)
  compares 79 rows within 1e-12 of the row scale.
- `sparsity::SparsityPattern::learn` and `createSparsity(source, rows, columns, entries)`
  learn a fixed pattern from zero-based index pairs. `assemble(values)`
  clears prior values and adds duplicate writes in the original order.
  With the overwrite flag, the last write wins. Explicit zeros stay
  in the compressed structure.
- `gauss_rule::points` and `gaussPoints(source, domain, count)` reproduce
  the FEA point order on `"square"` (1, 4, 9, 16) and `"cube"` (1, 8, 27, 64).
  The legacy `"triangle"` rule places one point at the origin with
  weight 4. Use `quadrature::triangle` to integrate over a unit triangle.
- `chrono_checkpoint::ComponentCheckpoint`, `readChronoCheckpoint(source, text)`
  and `writeChronoCheckpoint(source, state)` exchange unversioned ASCII
  `COMPONENT` records with an empty joint block. Records carry time, body
  pose, linear velocity, quaternion rate and shaft position and speed.
  Keep body order and the original model. Rust's `apply_bodies` updates
  the body array atomically. Apply time and shaft data separately.
  Files are limited to 64 MiB and 100,000 bodies and shafts combined.
  System archives, contacts and solver history are outside this format.

### Motion profiles and paths

Compose a constant-jerk profile with a fixed-axis rotation using the same
compiled module. Angles are in radians. The returned angular velocity
and acceleration are in the moving frame.

```js
import { createConstantJerk, createRotationAxis } from "./chrono.mjs";
const source = await WebAssembly.compileStreaming(fetch("./chrono_rs.wasm"));
const turn = await createConstantJerk(source, {
    q0: 0, q1: Math.PI / 2, limits: [2, 4, 16]
});
const drive = await createRotationAxis(source, {
    axis: [0, 0, 1], angle: t => turn.sample(t)
});
console.log(drive.evaluate(turn.duration / 2));
```

- `constant_jerk::ConstantJerk` accepts prescribed times or speed,
  acceleration and jerk limits. In JavaScript use `times: [T, Ta, Tj]`
  or `limits: [vmax, amax, jmax]`. Optional endpoint speeds `v0` and
  `v1` default to zero. Infeasible and overlapping phases are rejected.
  Chrono returns the **end** state at negative times. Prescribed times
  with nonzero endpoint speeds can produce discontinuities.
- `motion_profile` and `createMotionProfiles(source)` expose
  `constAcc(t, displacement, accelEnd, decelStart, duration)` with
  fractional ramp boundaries, and `fillet3(t, width, start, end, startDer, endDer)`
  for cubic Hermite interpolation. Both return the value and first three
  derivatives. At the fillet endpoints the derivatives are zero.
- `integral::Integral` and `createIntegral(source, integrand, options)`
  build a cumulative trapezoidal table with linear interpolation.
  Defaults are `{ start: 0, end: 1, samples: 2000, offset: 0 }`.
  Use 2 to 1,000,000 samples. The callback runs twice per interval
  during setup. `value(x)` returns zero outside the interval. `sample(x)`
  includes the first three forward differences, which can amplify
  roundoff and jumps at the boundaries.
- `rotation_law` supports the fixed-axis example and
  `createRotationAngles(source, { sequence, a, b, c })` for three scalar
  angle functions. `squad::Squad` and
  `createSquad(source, { rotations, knots, closed })` interpolate signed
  unit quaternion controls with spherical quadrangles. Optional knots
  must increase strictly. Both support `orientation(t)` and `evaluate(t)`.
- `line_path::LinePath` and `createLinePath(source, { pieces, closed, compiledQuirks })`
  chain up to 100,000 segments, arcs and B-splines. A segment has
  `type: "segment"`, `start` and `end`. An arc has `type: "arc"`, `center`,
  `rotation`, `radius`, `angle1`, `angle2` and `counterclockwise`.
  A spline uses `type: "bspline"`, `degree`, `points`, optional `knots` and
  optional `closed`. The Rust constructor for mixed paths is
  `LinePath::from_elements`. Each duration defaults to one in JavaScript.
  `evaluate(t)` uses path time and the
  earlier piece at a join. `setDuration(total)` scales all durations together.
  `insert(index, piece)`, `erase(index)` and `setPieceDuration(index, dt)`
  update a zero-based interval. Failed edits preserve the original path.
  Read the schedule with `durations()`. The [C++ comparison](PARITY.md#core-math-and-sampling)
  explains why Rust rebuilds cumulative times after edits.
  `length(sampling = 1)` uses chords for splines.
  `nearest(point, tolerance = 1e-4)` returns a parameter and convergence
  flag. Chrono searches path times from zero to one. Set the total
  duration to one to search the whole path.
- `solidProperties(source, { type, lengths | radius, height, uvw, compiledQuirks })`
  returns the volume, gyration, bounds and bounding radius of ChBox,
  ChSphere, ChCylinder and ChCapsule (`Cuboid`, `Sphere`, `Cylinder` and
  `Capsule` in Rust). `Cuboid::evaluate` maps `uvw` from corner to corner;
  the compiled ChBox::Evaluate covers only the central half of each side.
  `createAabbTools(source)` gives ChAABB union, include, inflate, transform,
  ChOverlapTestAABB contains and overlaps, ChIntAABB (`IntAabb`) and
  InflateBoundingBox (`Aabb::inflate_by`), whose compiled form keeps the
  C++ minimum on the maximum corner. ChAABB::IsInverted requires all three
  axes inverted (`Aabb::is_inverted_all_axes`). `overlaps(a, b)` reports no
  overlap for an empty box; with `{ compiledQuirks: true }` it makes only the
  six C++ comparisons, which an inverted box can pass
  (`Aabb::overlaps_as_compiled`). `transform` follows ChAABB::Transform
  (`Aabb::transform_as_compiled`); the native `Aabb::transform` and
  `Aabb::overlaps` treat a box inverted on any axis as empty.
- `bspline::uniform_knots(count, degree, clamped, [start, end])` and
  `uniformKnots(source, { count, degree, clamped, start, end })` port
  ComputeKnotUniformMultipleEnds and ComputeKnotUniform. `Basis::rational`
  and `createBSplineBasis(...).rational(u, weights, derivatives)` give the
  ChBasisToolsNurbs bases R, dR/du and d2R/du2 in the knot coordinate.
- `LineBSpline::default()` and `Nurbs::default()`, or `createLineBSpline(source)`
  and `createNurbs(source)` without options, give the C++ default linear
  segment from (-1,0,0) to (1,0,0). `set_closed` and `setClosed(flag)`
  follow ChLineBSpline::SetClosed: closing appends the first degree
  controls with uniform knots, and reopening drops them with clamped
  knots. A closed NURBS keeps its controls; the flag affects projection and
  sampled length only. `Basis::knot_from_u` and `u_from_knot`, or
  `knotFromU(t)` and `uFromKnot(u)`, are ComputeKnotUfromU and
  ComputeUfromKnotU. `layout()` returns the degree, control count, closed
  flag, complexity and knots.
- A single segment or arc of duration one is a standalone ChLineSegment
  or ChLineArc; `Piece` also implements `Line` directly. An arc length
  follows the swept angle after the direction wrap, and a closed path
  measures its closing gap from the last end to the first start.
  `LinePath::set_compiled_quirks(true)` and `compiledQuirks: true` select
  the compiled C++ results instead: ChLineArc::Length drops the wrap, the
  closing gap compares the first end with the last start, and
  SetSubLineDurationN, InsertSubLine and EraseSubLine write the shifted
  schedule of the C++ loops. Switching the quirks off rebuilds the end
  times from the durations; it fails, with the path unchanged, while a
  compiled edit has left a zero duration. `endPoints()` gives GetEndA and
  GetEndB.
  `Piece::arc_degrees` and `degrees: true` take degrees as SetAngle1deg.
  `Piece::segment_frame` and `lineSegmentFrame(source, start, end)` give
  ChLineSegment::GetFrame: the midpoint with the direction as Z.
- `setpoint` and `createSetpoint(source, kind)` support `"scalar"`,
  `"position"` and `"rotation"`. Use `set(value, time)` to update history,
  `setWithDerivatives(value, velocity, acceleration)` to supply rates and
  `sample(time)` to read the resulting state. The rotation mode does
  not support second-order hold.

### Composing motion functions

The following example joins two ramps, drives a position along the X
axis and samples the speed. The second segment uses its own local time.
The continuity flag `c0` shifts its initial value to match the first
segment's final value.

```js
import { createScalarFunctions, createSequence, createPositionXYZ } from "./chrono.mjs";
const source = await WebAssembly.compileStreaming(fetch("./chrono_rs.wasm"));
const f = await createScalarFunctions(source);
const travel = await createSequence(source, [
    { duration: 2, sample: t => f.ramp(t, 0, 3) },
    { duration: 1, sample: t => f.ramp(t, 0, -1), c0: true }
]);
const move = await createPositionXYZ(source, { x: t => travel.sample(t) });
console.log(move.evaluate(2.5)); // X position 5.5 and X velocity -1
```

- `functions` and `createScalarFunctions` return four entries per sample
  for the value, velocity, acceleration and jerk. JavaScript exposes
  `constant`, `ramp`, `sine`, `polynomial`, `poly23`, `poly345`,
  `cycloidal`, `sineStep` and `interpolate`. For repeated queries,
  `interpolator(points, extrapolate)` snapshots the input table and
  returns a function. Up to one million points or polynomial coefficients
  are accepted in JavaScript. Coefficients start with the constant term.
  Use `chronoPolynomial` or Rust's `chrono_polynomial` to reproduce
  Chrono's sums of powers and numerical third derivative.
- `functions::sample` and `createFunctionLambda(source, f)` compute
  forward differences for a scalar callback. Use a pure function as it
  can be evaluated several times per sample. `function_operator::Operator`
  and `createFunctionOperator(source, kind, first, second, options)`
  combine scalar callbacks. Supported kinds are `add`, `sub`, `mul`, `div`,
  `pow`, `max`, `min`, `modulo`, `abs`, `compose`, `mirror`, `repeat` and
  `derivative`. Both JavaScript wrappers return a callable function with
  a `sample(x)` method. Pass the reflection `axis`, the repetition
  `start`, `width` and `shift`, or an analytic `derivative` in options.
- `sequence::Sequence` and `createSequence` join positive-duration
  segments, each with a four-entry local sample callback or `fillet: true`.
  The optional `c0`, `c1`, `c2` flags correct value, slope and second
  derivative at joins. A join belongs to the new segment. Use `weight(t)`
  to read the segment weight and `{ start, clamped }` to set the start
  and final value behavior. Rebuild the sequence after editing a segment.
- `function_analysis` and `createFunctionAnalysis(source)` offer
  `analyze(f, xmin, xmax, step, derivative)` and
  `sampleUpTo(f, xmin, xmax, step, order)`. Callbacks supply all four
  entries. Analysis reports minimum, maximum, mean, root mean square and
  integral over complete steps. Chrono's maximum for an all-negative
  signal is the smallest positive normal double. Sampling is limited to
  one million points.
- `position_law` and `createPositionFunction(source, callback)` support
  a callback returning XYZ. `createPositionXYZ` takes separate scalar
  samples. `createPositionLine(source, { line, space })` accepts a spline
  or timed path. The space law `[u, u', u'']` maps time to the line
  parameter; the acceleration is `p''(u) u'² + p'(u) u''`, with `p''` the
  second difference of the line at u ± 0.0001, the derivative of the motion
  as the class documents it. ChFunctionPositionLine.cpp:62-73 differences
  the line at t ± 0.0001 and ignores the space law; `compiledQuirks: true`
  (`PositionLine::with_compiled_quirks`) gives that value, which the
  core-position table holds. For a bounded curve these arguments must stay
  inside its domain.
- `cam::Cam` and `createCam(source, options)` support `translatingInline`,
  `translatingOffset`, `translatingFlat`, `oscillatingRoller` and
  `oscillatingFlat` follower types. The `motion` callback receives radians.
  `evaluate(u)` takes a normalized revolution and returns the point,
  pressure angle and signed radius of curvature. See the
  [cam tests](tests/core_cam.mjs) for the five parameter sets.

### Geometry, colors and rotating shafts

- `await parseCollada(source, asset)` accepts static indexed triangle scenes as text or bytes and returns the same fields as `parseObj` in Z-up metres.
- `await parseStl(source, asset)` reads ASCII or binary STL up to 8 MiB. It returns the same fields as `parseObj`, welding exact position matches and deriving normals from face winding.
- `await parseObj(source, text)` returns flat positions, vertex normals, zero-based triangle indices, area, signedVolume and closed. Use consistently oriented closed surfaces for volume. This geometry reader supports triangles and convex polygons without materials or textures.
- `await parsePath(source, text, closed)` reads Chrono path text with a count and column count in the header, then rows of 3 or 9 numbers. Use `sample(t)` with a global fraction or `closestPoint([x,y,z])` for approximate projection. Returned derivatives and t are local to the returned segment.
- `await createColormap(source)` returns a function taking a name from `palettes` and a fraction in [0, 1]. It returns packed RGB. All twelve Chrono tables are embedded at compile time, including first samples in headerless CSVs.
- `const power = await createPowertrain(source, engineJSON, transmissionJSON)` accepts two Chrono configuration strings. Pair `EngineSimple` or `EngineSimpleMap` with `AutomaticTransmissionSimpleMap` or `AutomaticTransmissionSimpleCVT`. The powertrain reader supports numeric lists and two-column tables. As with ReadFileJSON, every vehicle part reader skips `//` line comments (ended by a line feed) and `/* */` block comments wherever whitespace may stand. Serialization archives keep the strict grammar. Native Rust provides `powertrain::ConfiguredPowertrain::from_json`.
  - `power.synchronize(shaftSpeed, throttle, mode)` takes driveshaft speed in rad/s, throttle from zero to one and `"forward"` (default), `"neutral"` or `"reverse"`. It returns `{ gear, ratio, motorSpeed, motorTorque, shaftTorque }` in rad/s and N·m. For a shaft driveline, read `train.state(line.drive).speed`, synchronize once per step, then call `train.setTorque(line.drive, output.shaftTorque)` before advancing the system.
  - Each component reads the other’s previous output, following ChPowertrainAssembly. The first shaft torque is zero. Automatic shifts use the previous motor speed and move at most one gear per call. Map engines clamp speed to their operating range. Map transmissions use a negative reverse ratio and Chrono’s neutral ratio of 10²⁰. CVT ratios stay positive and the drive mode sets torque direction. `power.reset()` restores first gear and clears both cached outputs.
- Run `node powertrain.mjs > powertrain.csv` for a prescribed speed sweep through all six HMMWV gears and back down under engine braking. Compare the 641 samples with native Rust using `cargo run --locked --example powertrain -- path/to/powertrain.csv` from the repository root.
- `await createShaftCoupledSystem(source, gravity = [0, 0, 0])` exposes a rigid `world` and a shaft `train`. Use the parent system for `step(dt)`, `checkpoint()` and `restore(bytes)`. Each step solves the shaft links, body joints, couplings and any NSC contacts together. Native Rust provides `coupled::Couplings` with `add` and `step` taking the two models.
- If projected iteration stalls on a rigid or shaft-coupled system with up to 512 scalar constraints and no non-smooth contacts, the solver tries an active-set correction. It initially holds impulses at their current bounds and solves for the others using a scaled Cholesky factorization. As brakes or clutches transition between sticking and sliding it can add or release bounds, with up to 32 iterations. If constraints are redundant, as with locked hubs and differentials, it tries MINRES. Individual reactions may be nonunique in that case. A correction must satisfy the original impulse bounds and residual tolerance. Failure leaves both models unchanged.
- Use `const power = system.addShaftPowertrain(chassis, drive, engineJSON, transmissionJSON)` on a coupled system. Supply an existing shaft such as `line.drive` and the text of an `EngineShafts` file paired with `AutomaticTransmissionShafts` or `ManualTransmissionShafts`. In Rust use `powertrain::ShaftPowertrainSpec::from_json` and `install`.
  - The engine and transmission share a motor shaft and a housing aligned with chassis-local X. The solver adds the two motor inertias, the two housing inertias and the transmission’s driveshaft inertia to their respective shafts. It initializes the motor and input in first gear at the current drive speed, with zero throttle. Any external drive torque persists, so clear a previously prescribed engine torque before stepping.
  - Call `system.controlShaftPowertrain(power, throttle, gear, clutchPedal = 0)` with fractions from zero to one. Use `"auto"` to engage forward automatic shifting or specify a gear number for either transmission. Reverse is −1, neutral is 0 and first is 1. The manual clutch opens in neutral or with the pedal fully depressed. Leave the pedal at zero for an automatic. Rust’s `power.set_controls(&mut train, throttle, gear, clutch_pedal)` takes `None` for automatic shifting or `Some(number)` for a selected gear.
  - Use `train.engineState(power.engine)`, `train.transmissionState(power.transmission)` and `system.reaction(power.coupling)` to inspect engine torque, gearbox output and mounting torque. The handle also includes `motor`, `input`, `block` and either `converter` or `clutch`, with the unused ID set to `null`. Retain these IDs alongside a checkpoint.
  - This model solves the engine, transmission and driveline together. C++ exchanges speeds and torques between separate shafts at synchronization, so transients can differ. Neutral disconnects the gearbox. A gear change enforces the new ratio immediately. The resulting one-step torque spike is a constraint impulse divided by the time step. It cannot predict the peak load during a real shift. Converter torque uses speeds from the beginning of each step. Use small steps during high slip.
- Run `node shaft-powertrain.mjs chrono_rs.wasm launch.bin > launch.csv` in the standalone package with a fresh checkpoint filename. The HMMWV engine drives an inertial load through two automatic upshifts. From the repository root, run `cargo run --locked --example shaft_powertrain -- path/to/launch.bin path/to/launch.csv` to compare the launch and replay the checkpoint saved at one second.
- `coupleRotation(shaft, body, axis)` matches spin around a body-local axis. `coupleTranslation(shaft, body, axis, point)` matches the component of the point velocity along the axis. Both vectors are body-local and the point is measured from the center of mass. For translation, interpret shaft inertia, angle, speed and torque as mass, displacement, speed and force in SI units. These constraints match velocities only. Supply a bearing or guide separately when needed. Pass the returned ID to the parent `reaction(id)` for signed torque or force on the shaft. The opposite load acts on the body.
- On the coupled system, `addGearbox(a, b, body, ratio, axis, outputAxis)` connects two shafts to a rigid housing. Use a finite nonzero signed ratio and body-local axes, which are normalized internally. For a fixed housing the output speed is the ratio times the input speed. For a moving housing, let `u` and `v` be the shaft speeds and `p` and `q` the housing angular velocity projected onto the input and output axes.
  - Omit `outputAxis` for Chrono’s straight gearbox, with `v - p = ratio * (u - p)`.
  - Supply both axes for Chrono’s angled gearbox, with `v + q = ratio * (u + p)`. This follows the sign convention in `ChShaftsGearboxAngled.cpp` even when both axes coincide.
  - Read `gearboxReactions(id)` for `{ input, output, housing }` in N·m. The housing torque is a body-local vector. For either gearbox, `reaction(id)` returns the negative of the output torque.
- For brake differential steering, use `const line = system.addTrackDriveline(chassis, [left, right], json)` with two existing sprocket shaft IDs and the text of a Chrono `TrackDrivelineBDS` file. Omit the text for M113 defaults. Apply drive torque to `line.drive`. The differential starts open. Use `line.locks[0]` for its clutch. After stepping, `system.sprocketTorques(line)` returns the differential contributions in N·m, while `system.spindleTorques(line)` includes the lock. Negate each shaft speed to obtain forward sprocket speed.
  - Install one track brake on each shaft. `system.trackBraking(steering, braking)` returns the two brake modulations for `train.setModulation`. Positive steering increases left braking and negative steering increases right braking. Each side saturates at one.
  - For the simpler torque split model, read `const bias = system.simpleTrackBias(json)` from a `SimpleTrackDriveline` file. `system.simpleTrack([left, right], torque, steering, bias, gyration)` returns the mean raw shaft speed and left and right sprocket torques without applying loads. Apply their negatives to the axle shafts. Enabling gyration lets the inner sprocket reverse at large steering inputs.
- Run `node track.mjs chrono_rs.wasm track.bin > track.csv` with a new checkpoint filename to accelerate the two sprockets, then brake the left one using the packaged M113 definitions. The chassis is fixed and this example models shaft motion only. Replay with `cargo run --locked --example track -- path/to/track.bin path/to/track.csv` from the repository root. The Rust API lives in `driveline::track`.
- On a shaft-coupled system, `const brake = system.addBrake(body, axle, { inertia: 0.4, maxTorque: 4000 })` installs a released clutch between the axle shaft and a new brake shaft. Supply the suspension brake body or chassis for a wheel. Set `tracked: true` and supply the chassis for a track sprocket. The brake shaft follows the mount’s local −Y axis for wheels and +Y for tracks. It starts at the projected mount speed and adds rotational inertia even when released.
  - The third argument also accepts the text of a Chrono `BrakeShafts` or `TrackBrakeShafts` JSON file. The reader accepts flat objects with unique keys and string or numeric values. Use positive shaft inertia in kg·m² and maximum torque in N·m. In Rust, use `brake::BrakeSpec::from_json` and `install`.
  - Call `system.train.setModulation(brake.clutch, 0.2)` for 20% braking. `system.brakeLimit(brake)` gives the current commanded capacity. After a successful step, `system.brakeTorque(brake)` gives the signed torque applied to the axle. Save the returned shaft, clutch and coupling IDs with the scene checkpoint.
- Run `node braking.mjs chrono_rs.wasm braking.bin > braking.csv` with a fresh checkpoint filename. Four brakes using the bundled `BrakeShafts.json` stop a driven 4WD assembly and then hold it stationary. Run `cargo run --locked --example braking -- path/to/braking.bin path/to/braking.csv` from the repository root to replay it.
- `system.addDrivelineJSON(chassis, axles, json)` installs a `ShaftsDriveline2WD` or `ShaftsDriveline4WD` description from JSON text. Supply two or four axle shaft IDs, left then right on each axle, front first. The returned IDs work with the same controls as `addDriveline`. In Rust, parse with `driveline::ShaftSpec::from_json` and call `install`.
- Every shaft driveline starts on its gear rows: each input shaft turns at its box speed over the signed bevel ratio, including the chassis rotation. The compiled `ChShaftsDriveline*WD::Initialize` gives the gearbox the ratio -R but starts the input shaft at box / R, and the 2WD class sets no speed at all, so on spinning wheels the first step reverses some of them. `{ compiledQuirks: true }` as the last argument of `addDriveline` or `addDrivelineJSON` (Rust: `ShaftDriveline::compiled_quirks(&mut train, &couplings)` right after the install) reproduces the compiled start. `tests/driveline_initial.rs` and `.mjs` replay `driveline-initial.csv` from `src/tests/rust/driveline-initial.sh`: four drivelines on generic rigid axles, initial speeds exact and the first step within 1e-9 of the largest speed.
  - Motor and axle directions are normalized in the chassis frame. The loader uses each axle’s gear ratio and differential box inertia independently. Chrono’s C++ 4WD assembly uses the rear box inertia for both. As in C++, the drive shaft carries the center differential directly, so the required center box parameter adds no extra inertia. Omitted lock limits default to 100 N·m.
  - The shaft configuration reader accepts strings, finite numbers, numeric triples and nested objects up to 16 levels. Keys must be unique. Supply positive inertias and conical gear ratios.
- `system.simpleDriveline(axles, torque, json)` evaluates a torque split without modifying the shafts. It returns `{ speed, torques }` from the raw shaft speeds. Apply the negative spindle torques to the corresponding axles. `SimpleDriveline` requires four shafts and returns current speed with `torques: null` below 20 N·m in magnitude, indicating that loads should stay unchanged. `SimpleDrivelineXWD` splits torque equally among any positive number of driven axle pairs before applying differential bias. In Rust, use `driveline::SimpleDriveline::from_json` and `evaluate`.
- Run `node configured.mjs chrono_rs.wasm configured.bin > configured.csv` with a new checkpoint filename to load the packaged FMTV driveline and apply a front brake pulse. Replay it with `cargo run --locked --example configured -- path/to/configured.bin path/to/configured.csv` from the repository root.
- `system.addDriveline(model, chassis, axles)` builds a shaft driveline for `"hmmwv"` (2 or 4 wheels) or `"mrole"` (2, 4, 6 or 8 wheels). Supply a chassis body ID and one existing shaft ID per driven wheel, in left/right pairs from front to back. Read `system.spindleTorques(line)` after each step in the same order. Rust exposes `driveline::ShaftDriveline::hmmwv` and `driveline::ShaftDriveline::mrole`.
  - Apply torque to `line.drive`. Each axle has a longitudinal shaft in `branches`, a differential box in `carriers` and a bevel gearbox in `gears`. The 2WD branch is the drive itself. The signed gearbox ratio is −0.2 except on the 8WD model, which uses −0.1.
  - `differentials` and `locks` start with the center differential for multi-axle models, followed by two group differentials for 8WD, then one differential for each axle. All locks start open. The torque limit is 100 N·m except on MROLE 2WD (1,000 N·m) and MROLE 8WD (5,000 N·m for center and group locks, 3,000 N·m per axle).
  - The 6WD center differential drives the middle and rear axles. Use `system.train.setModulation(line.hangOn, 1)` to engage the separate 100 N·m front clutch. On 8WD, `line.groups` contains the two input shafts for the front and rear pairs of axles.
- Run `node mrole.mjs chrono_rs.wasm mrole.bin > mrole.csv` with a fresh checkpoint filename. The six-wheel example engages the front clutch at one second and checks the torque during slip and after synchronization. Replay it from the repository root with `cargo run --locked --example mrole -- path/to/mrole.bin path/to/mrole.csv`.
- Use `const line = system.addHmmwv4WD(chassis, axles)` on a shaft-coupled system to attach Chrono’s HMMWV shaft driveline to a rigid chassis. Supply four existing shaft IDs in front-left, front-right, rear-left, rear-right order. The double-wishbone model uses 0.4 kg·m² per axle shaft and negative shaft speed for forward motion. To include the inertia of separate wheel bodies, connect each shaft to the corresponding spindle with `coupleRotation(shaft, spindle, [0, -1, 0])`. Use the shafts from two rigid axle assemblies or supply your own spindles and suspension bodies. This assembly is independent of the simple vehicle model.
  - Set input torque with `system.train.setTorque(line.drive, 120)`. The `branches`, `carriers` and `gears` arrays hold front and rear IDs. Each bevel gear acts on chassis-local X and Y with a signed ratio of −0.2. Initialization solves these signed equations with the current chassis angular velocity, correcting the unsigned initial speed calculation in `ChShaftsDriveline4WD.cpp`.
  - The `differentials` and `locks` arrays use center, front, rear order. Each lock starts open. Use `system.train.setModulation(line.locks[1], 1)` for full front lock engagement, limited to 100 N·m. After `system.step(dt)`, read `system.spindleTorques(line)` in axle order. Positive spindle torque drives the wheel forward. Save the IDs alongside the system checkpoint. Native Rust provides `driveline::Driveline4WD::hmmwv` and `spindle_torques`.
- Run `node driveline.mjs chrono_rs.wasm driveline.bin > driveline.csv` with a fresh checkpoint filename. The demo applies unequal loads to four shafts with effective inertias of 2 kg·m², then engages all three clutches after one second. From the repository root run `cargo run --locked --example driveline -- path/to/driveline.bin path/to/driveline.csv` to replay it.
- Run `node gearbox.mjs chrono_rs.wasm gearbox.bin > gearbox.csv` with a new checkpoint filename to simulate a right-angle drive in a freely rotating housing. The example checks that the reactions on both shafts and the housing together do zero net work. Run `cargo run --locked --example gearbox -- path/to/gearbox.bin path/to/gearbox.csv` from the repository root to compare native results with the WebAssembly output.
- Run `node flywheel.mjs chrono_rs.wasm flywheel.bin > flywheel.csv` with a new checkpoint filename. A reversing gear drives a tilted flywheel for one second and brakes it for another. The wheel reaches 8 rad/s in magnitude and stores 48 J. From the repository root run `cargo run --locked --example flywheel -- path/to/flywheel.bin path/to/flywheel.csv` to replay the same scene in Rust.
- `await createShaftSystem(source)` creates a one-dimensional rotational system. Use `addShaft({ inertia, angle, speed, torque, fixed })`, `addGear(a, b, ratio)` and `addClutch(a, b, capacity, modulation)`. The signed ratio is speed B divided by speed A. Applied torque persists until changed with `setTorque`. Set engagement from zero to one with `setModulation`. After `step(dt)`, read `state(shaftId)` and `reaction(linkId)` in radians, rad/s and N·m. For two-shaft links, the reaction on shaft B is the negative multiplier.

- On a shaft system, `gearLoad(radiusA, radiusB, torqueB, pressure, helix, stiffness)` calculates external gear loads with A held fixed. Supply metres, N·m, angles in radians and normal tooth stiffness in N/m. The last three values default to zero. Zero stiffness selects the rigid calculation. Results include signed ratio, force components in newtons, tangential and torsional stiffness, deformation in metres and slip in radians.
- Use `addCompliantGear(a, b, ratio, stiffness, damping = 0)` for an implicit torsional spring and damper. Supply positive stiffness in N·m/rad, such as the `torsionalStiffness` from the load calculation, and damping in N·m·s/rad. The initial shaft angles define the unloaded position. As with the ideal shaft gear, negate `reaction(linkId)` for the torque applied to B.
- `addElasticGear(a, b, stiffness, damping, radiusA, ratio = -1, rest = 0)` is ChShaftsElasticGear: tooth stiffness in N/m and damping in N·s/m along the primitive tangent, the radius of gear A in m, the signed ratio and a rest phase on A. It installs the compliant gear with `k (Ra / ratio)²` and `d (Ra / ratio)²`; `elasticGearState(id, radiusA)` adds `contactForce` in N. In Rust use `Link::elastic_gear` with `shaft::ElasticGear`, whose `ratio_from_radii` mirrors SetTransmissionRatioFromRadii. A zero ratio or radius is rejected (C++ returns NaN loads), and so are zero stiffness and damping together; zero stiffness alone is a pure damper. The ComputeQ loads match C++ to 6e-16.

  By default a step is one Newton iteration of implicit Euler on the gear row. `ElasticGear::compiled_quirks` (JavaScript: `addElasticGear(..., rest, { compiledQuirks: true })`) instead steps the gear as a compiled ChSystem with ChTimestepperEulerImplicitLinearized does, in three ways:
  - That timestepper solves `(M + dt R + dt² K) v = M v0 + dt Q` without the `-dt R v0` term (ChTimestepperImplicit.cpp:565-576), so the damper acts at the start speeds and again at the end speeds.
  - `ChLoadBase::Update` leaves `Q` and `GetContactForce` at the speed of B plus 1e-8 rad/s, the last evaluation of the numerical Jacobian (ChLoad.cpp:45-51, :449-457).
  - `ComputeQ` reads the stored speed of a fixed shaft.

  A fixed shaft keeps its stored speed after a step, as a fixed ChShaft does. The compiled elastic gear and the torsion load read it, as ChShaftsTorsionSpring does through `ChShaftsCouple::GetRelativePosDt`; the other links treat a fixed shaft as at rest. [shafts-elastic-gear-step](tests/shafts-elastic-gear-step.csv) has 800 compiled steps: an outer gear, a pure damper, a fixed B at 2 rad/s and an inner gear. From each compiled state, the next speeds agree to within 5.1e-8 rad/s natively and in Wasm. The declared bound is the rounding of the C++ forward-difference K and R, which reaches 4.3e-5 rad/s; the closest sample comes within 0.055 of it. 200 free-running steps agree to 6.1e-8 relative. A bit-exact replay of the C++ differences was not attempted. GetContactForce agrees to 64 eps of its terms, which only the evaluation at B plus 1e-8 achieves: at the state it is off by 3e-8 to 5e-7 N. The 1e-8 changes the speeds by about 1.5e-10 a step, below that rounding, so only the force observes it.

### Shaft springs and dampers

On a shaft system, `addTorsion(a, b, stiffness, damping = 0, rest = 0)` joins two shafts with a torsion spring and viscous damper. Supply nonnegative stiffness in N·m/rad, nonnegative damping in N·m·s/rad and the unloaded angle of A relative to B in radians. Zero stiffness gives a pure damper. Setting both coefficients to zero disables the coupling.

Call `torsionState(id)` for the current unwrapped `twist` (angle A − angle B − rest), relative angular speed `rate`, torque on A in N·m, stored spring `energy` in joules and damping `lossPower` in watts. Shaft B receives the opposite torque. In Rust use `shaft::Link::torsion` and `torsion_state`. The solver evaluates spring and damper torque implicitly at the end of the step.

Run `node shaft-torsion.mjs chrono_rs.wasm shaft-torsion.bin > shaft-torsion.csv` for two freely rotating shafts with an initial half-radian twist. Choose a new checkpoint filename or omit it. From the repository root, run `cargo run --locked --example shaft_torsion -- path/to/shaft-torsion.bin path/to/shaft-torsion.csv` to replay the checkpoint and check the energy balance. Over three seconds the damper dissipates 14.26 J. Backward Euler removes another 0.71 J at the 1 ms step size. Reduce the step to limit this numerical damping.

### Shaft motors

On a shaft system, `addMotor(a, b, mode, target, maxTorque = Infinity)` returns a link ID. Use two distinct shafts. Positive commands act on A relative to B. Ground B for a motor with a fixed housing.

| Mode | Target | Behavior |
| --- | --- | --- |
| `"speed"` | rad/s | Set the angular velocity difference A − B for the step. |
| `"position"` | rad | Set the unwrapped angle difference A − B at the end of the step. |
| `"torque"` | N·m | Apply the requested torque to A and its opposite to B. |

Call `setMotorTarget(id, value)` before a step to change the command. For time-dependent motion, sample a position law at the next step boundary. The solver uses the angle increment divided by the step duration. A discontinuity can require a large impulse. Speed commands control velocity only. The optional nonnegative torque limit clamps the applied effort in every mode, so position or speed can fall short.

Use `motorState(id)` to read the mode, target and limit. After stepping, `reaction(id)` reports the signed torque delivered to A. Checkpoints retain commands, limits and previous reactions. In native Rust use `shaft::Link::motor`, `shaft::MotorMode` and `set_motor_target`.

Run `node shaft-motor.mjs chrono_rs.wasm shaft-motor.bin > shaft-motor.csv` in the package for three turns in two seconds through a reversing gear under a 20 N·m load. Omit the checkpoint filename or supply a new one. From the repository root, run `cargo run --locked --example shaft_motor -- path/to/shaft-motor.bin path/to/shaft-motor.csv` to replay the initial checkpoint with Rust’s `poly345` motion law.

### Automatic transmissions

Use `addAutomatic(input, output, block, { forward, reverse, downshift, upshift, latency })` on a shaft system. Connect the converter turbine to the input. The third shaft represents the gearbox housing and can be fixed or free to rotate. Each gear constrains output speed relative to the housing to equal the ratio times input speed relative to the housing.

- Supply positive forward ratios in gear order, a negative reverse ratio and shift thresholds in rad/s. The default latency is 0.5 s. Beginning in first gear, the controller waits at least this long before the first automatic shift and between gear changes. It checks the signed input shaft speed before stepping and shifts by one gear when strictly above or below the corresponding threshold.
- `selectGear(id, gear, automatic = false)` selects reverse (−1), neutral (0) or a numbered forward gear starting at 1. Pass true to resume automatic shifting in a forward gear. Neutral disconnects the shafts.
- `transmissionState(id)` returns `gear`, `ratio`, `automatic`, `elapsed` seconds since the last gear change and `outputTorque` in N·m. Gear changes synchronize the shafts in one solver step. The reported torque includes this impulse divided by the step duration. Latency controls shift frequency only.
- Rust callers add `shaft::automatic::Automatic` entries to `shaft::checkpoint::Train::transmissions` and call `Train::step`. Train checkpoints preserve the gear, shift clock, operating mode and last output torque.

Run `node automatic.mjs chrono_rs.wasm automatic.bin > automatic.csv` for a five-second full-throttle launch using the HMMWV engine and converter maps, three forward gears, a fixed housing and a lumped driveshaft load. The controller uses 1,200 and 2,500 rpm thresholds and a one-second latency. The optional checkpoint filename must be new. From the repository root, compare the CSV with native Rust using `cargo run --locked --example converter -- path/to/automatic.bin path/to/automatic.csv`.

### Shaft engines

Use `addEngine(crank, block, torque, losses = [], throttle = 1)` on a shaft system. Supply a full-throttle curve and optional loss curve as arrays of signed `[speed, torque]` pairs in rad/s and N·m. Speeds must increase strictly. The model interpolates linearly between points and holds the endpoint values outside the table. To model engine braking, use negative loss torque at positive speeds.

- `setThrottle(engineId, value)` changes the drive fraction from 0 to 1. The net torque on the crank is the drive curve multiplied by throttle plus the signed loss curve. The block receives the opposite torque. Losses remain active at zero throttle.
- `engineState(engineId)` returns the crank speed relative to the block (`speed`), scaled `drive`, signed `loss`, net `torque`, `throttle` and a `backward` flag. Negative speeds still sample the curves. Engine IDs are independent of link and converter IDs.
- In Rust, add `shaft::engine::Engine` entries to `shaft::checkpoint::Train::engines` and call `Train::step`. All engine and converter loads use the speeds at the start of the step. Use small steps for a steep torque curve or low inertia.

Run `node engine.mjs chrono_rs.wasm engine.bin > engine.csv` in the package to launch in first gear using the HMMWV engine, loss and converter curves. Throttle drops from 40% to 25% at 1.5 s. The engine block is fixed and a lumped driveshaft inertia represents the vehicle load. The optional initial checkpoint needs a new filename. From the repository root, replay it with `cargo run --locked --example converter -- path/to/engine.bin path/to/engine.csv`.

### Torque converters

On a shaft system, `addTorqueConverter(pump, turbine, stator, capacity, torqueRatio)` couples three distinct shafts. Use a fixed stator for a stationary housing. Each map contains one or more `[speedRatio, value]` pairs in strictly increasing order of speed ratio from 0 to 1. Capacity K must be positive in (rad/s)/√(N·m). Torque ratio T must be nonnegative. The model interpolates linearly and holds endpoint values outside the sampled range.

Call `converterState(id)` with the converter ID, which is separate from gear and clutch IDs. The result includes the current `speedRatio`, instantaneous `torques` in N·m ordered by pump, turbine and stator, and two warning flags.

- Speeds for the ratio are relative to the stator. Following `ChShaftsTorqueConverter`, the pump torque uses the absolute shaft speed in −(ω/K)². The turbine receives T times the opposite torque and the stator balances the total.
- A negative ratio uses stall values. Above 1, `reverseFlow` is true, the map argument becomes max(0, 2 − ratio), the pump torque reverses and T becomes 1. If the pump runs backward relative to the stator, `wrongDirection` is true and all three torques are zero.
- Rust callers add `shaft::converter::Converter` values to `shaft::checkpoint::Train::converters` and use `Train::step`. Converter loads are evaluated at the start of each step before solving gear and clutch constraints. Use small steps for low inertias or large loads.

Run `node converter.mjs chrono_rs.wasm converter.bin > converter.csv` in the package. The five-second launch uses the HMMWV first gear, shaft inertias and converter maps with 80 N·m of engine torque and a lumped 30 kg·m² load. Omit the checkpoint filename or choose a new one each time. From the repository root, run `cargo run --locked --example converter -- path/to/converter.bin path/to/converter.csv` to replay the initial checkpoint and compare all recorded samples.

### Explicit torsion loads

`train.addTorsionLoad(a, b, stiffness, damping)` evaluates angle and speed
differences on entry to the step with a zero rest angle. Use
`setTorsionCoefficients` to change either coefficient and `torqueState`
to inspect reactions. Rust provides `Link::torsion_load` and
`Train::torque_state`. Existing `addTorsion` keeps its implicit update
and configurable rest angle.

### Gear phase and compliance

`train.addPhasedGear` and `train.addPhasedPlanetary` retain the initial
angles and accumulated phase. Adjust `setPhaseCorrection` when changing
ratios. Use `Train::step` or Rust `shaft::advance` to retain state.
Check the getter and transmitted torques separately when a planetary
link is disabled. Stored reactions can persist during disengagement.
Ordinary velocity-only gears keep their previous behavior.

### Tracking shaft motion

Enable motion tracking on an individual shaft with `train.setShaftMotion(id, options)`
or Rust `Train::track_shaft`. Check `shaftMotion(id)` for stored velocity,
acceleration and active status. The angle and acceleration use the solved
velocity before speed limiting. Inactive shafts retain stored motion.
`trySleeping(id, time)` uses explicit simulation time in seconds. Use
`forceToRest(id)` to clear motion. Rust struct literals for `Train`
now need the `motion` field or `..Train::default()`.

### Editing a gearbox

On `createShaftCoupledSystem`, `setGearboxRatio` accepts a signed nonzero
ratio. Use `setGearboxAxis(id, axis, output)` to change a shaft direction
in the housing axes. Read `gearboxState(id)` immediately after stepping
to compare input, output and housing power. Instantaneous changes of ratio
are excluded from that balance. Rust provides the same operations on
`Couplings`.

### Asymmetric and disabled clutches

`train.addControlledClutch(a, b)` starts with torque limits of ±1 N·m.
Use `setClutchTorqueLimit(id, low, high)` with `low <= 0 <= high` for signed
limits, `setClutchModulation` for a clamped pedal and `setClutchDisabled`
to disengage. The C++ getter can retain its last reaction while disabled.
Use `reaction(id)` for the transmitted torque and `clutchState(id)` to
inspect the getter values.

### Modulating a linear clutch

Enable `train.setLinearClutch(id, true)` before calling `setModulation(id, pedal)`.
Inspect `linearClutchState(id)` after stepping. Angle and speed are A minus B,
and reaction is the signed torque on A. In Rust, use `Train::step` or
`shaft::advance` to retain the captured lock angle and slip history.
Changing modes clears this history.

### One-way clutches and ratchets

On a shaft system, `addFreewheel(a, b)` allows positive rotation of A relative to B. As in the ChShaftsFreewheel constructor, it is a ratchet of 24 teeth by default: reverse motion is free back to the last tooth passed. Pass `{ pitch: 0 }` to lock immediately against reverse motion, or `{ teeth }` or `{ pitch }` for another ratchet. Use `{ forward: false }` as the third argument to reverse the allowed direction. A fixed B turns the coupling into a backstop.

For a toothed ratchet, pass `{ teeth: 24 }` or supply an angular `pitch` in radians. Zero pitch selects immediate locking. An optional `phase` in radians places a tooth at that relative angle. The ratchet permits reverse travel up to the last tooth passed. The solver applies an ideal one-sided torque with no compliance, friction or bounce.

- `freewheelState(link)` returns the furthest relative angle reached in the free direction (`record`) and the current angle A − B minus the last tooth angle (`gap`). Both values use radians. An immediate lock has zero gap.
- `reaction(link)` gives the signed torque on A after a step. Shaft B receives the opposite torque. Checkpoints preserve the record through reversal.
- Native Rust callers use `Link::freewheel`, `Link::freewheel_state` and `shaft::advance(&mut shafts, &mut links, dt)`. The original `shaft::step` accepts immutable links and cannot retain a new record. The WebAssembly wrapper updates the record automatically on each successful step.

Run `node freewheel.mjs > freewheel.csv` to compare two rotors under the same reversing torque. The immediate lock stops at 0.695 rad. The 24-tooth ratchet returns to the second tooth at π/6 rad.

### Planetary gears and differentials

On a shaft system, `addPlanetary(a, b, c, [r1, r2, r3])` enforces r₁ ωA + r₂ ωB + r₃ ωC = 0. Choose three distinct shafts and finite coefficients with at least two nonzero values. Initial angles are preserved without phase correction. Pass a single number t in place of the array to specify the speed ratio of C to B with carrier A held fixed. Chrono’s ordinary ratio convention gives coefficients [1 − t, t, −1].

After stepping, `planetaryTorques(link)` returns the three torques in shaft order in N·m. Each equals its coefficient times `reaction(link)`. Scaling all coefficients changes the multiplier while preserving shaft torques. Native Rust provides `shaft::Link::Planetary`, `Link::planetary_ordinary` and `Link::planetary_torques`.

Run `node differential.mjs > differential.csv` in the package to drive two unequally loaded wheels through an open differential. The carrier follows the mean wheel speed. A 6 N·m clutch engages at 1 s, locks the wheels together at 1.5 s and releases at 2 s. From the repository root, run `cargo run --locked --example differential -- path/to/differential.csv` to compare all 500 steps with the native model using t = −1.

### Driving a vehicle

`world.addWheelObstacle(origin, approachDegrees, length, relief, friction)`
adds a road mound or trench. Check the returned effective dimensions
because short mounds expand to accommodate a crest. Use
`world.tmeasyReportedSlip(wheel)` to read nominal slip including the
retained contact direction in flight. WH01 flag `0x40` saves that
direction when it differs from the default world X axis. This flag and
obstacle terrain records require an updated reader.


`world.tmeasyKinematics(wheel).longitudinalSlip` uses the previous
effective radius and vanishes below the forward speed threshold or
in flight. The tire force law uses the current radius and its own
slip convention. Compressed tires persist their radius using flag
`0x10` in WH01. Older records load with the unloaded radius. Older
readers cannot load new compressed records.


For a reduced double wishbone use `addReducedAxle` with the final
`lockHubs` option set to `true` to create lock-capable hubs. The default
leaves the original hub model unchanged. The [split-grip stop](tests/vehicle_lane.mjs)
runs the four brakes, steering, rear differential, mapped engine and
TMeasy tires for 1,400 steps. Steering uses feedback while the test
overrides the pedals for the emergency stop.


`world.brakeSpeed(id)` reports relative angular speed in rad/s.
For a unique matching lock-revolute hub, `world.setBraking` resets
the mating marker to the current pose on engagement and release.
Brakes without these markers retain the velocity constraint only.
The [locking replay](tests/tire_locking.rs) changes road friction
and restarts at all four lock transitions.


Call `world.tmeasyKinematics(wheel)` for the current overlap, loaded
radius, wheel speed, slips and camber. Reading these values leaves the
tire state unchanged. The reported longitudinal slip is the internal
value used by the force law. Chrono also computes a nominal slip using
the previous radius, which this API omits.


The [lane change](tests/vehicle_lane.mjs) uses the reduced HMMWV
two-axle model with a closed-loop driver, automatic transmission,
mapped engine and four hub brakes. It traverses all six gears and
follows a 3.5 m lateral shift over 3,200 steps of 2 ms. Recreate the
C++ trace with `vehicle-steering.sh BUILD OUT --lane`. It omits wheel
locking, differential clutch dynamics and shift transients.


The planar HMMWV model combines four independently spinning wheels, a simple engine and CVT, torque distribution, Ackermann steering, Fiala tires and brakes. Use `node lane-change.mjs > trajectory.csv` in the standalone package for a complete 18-second example with Chrono’s ISO double-lane-change path. This exercises the controller and is not a certification test.

```js
import { createVehicle } from "./chrono.mjs";
const source = await (await fetch("./chrono_rs.wasm")).arrayBuffer();
const car = await createVehicle(source, { position: [-50, -125, 0.1], speed: 6 });
const path = await (await fetch("./ISO_double_lane_change.txt")).text();
car.follow(path, { targetSpeed: 6, lookahead: 5 });
for (let i = 0; i < 1800; i++) car.step(0.01);
console.log(car.state());
```

- World axes are Z up. Yaw is counterclockwise from +X in radians. Velocity and acceleration use vehicle axes X forward, Y left. Wheel speeds in rad/s and friction samples follow front left, front right, rear left, rear right order.
- Supply `step(dt, { steering, throttle, brake })` for manual driving. Steering ranges from −1 to 1, positive left. Throttle and brake range from 0 to 1. Passing an empty object coasts. Omitting the object uses the active driver. A manual override pauses the path controller while recorded playback uses simulation time.
- `follow` accepts optional `steeringGains` and `speedGains` triples in proportional, integral, derivative order. The follower is ChPathFollowerDriver: ChPathSteeringControllerPID with the tracker seeded from the first pose, and ChSpeedControllerPID. As in Chrono, once the lookahead point passes the end of an open path the steering error includes the along-track distance to the end knot, so stop or extend the path before then. Use `setTargetSpeed(metresPerSecond)` to change the goal. `playback(text)` reads a ChDataDriver file for an automatic transmission: whitespace-separated rows of time, steering, throttle and brake, with any further column ignored. As in ChDataDriver, the first line without these numbers ends the read, and rows with a repeated time form a step: at that time the earlier row applies. The CVT ignores clutch input.
- `addPatch(center, length, width, friction, heading)` places a horizontal rectangle. `addHeightfield(center, length, width, friction, columns, heights)` adds vertex offsets in bottom-up rows with X varying fastest. `road(x,y)` samples the highest patch or the fallback road. By default only friction affects driving.
- The model holds controls and friction over each requested step. Use small steps around turns and patch boundaries. The solver substeps wheel dynamics at up to 0.25 ms. The default model assumes static axle loads. Both modes omit grade forces and drag. Low-speed tire slip is regularized. The shaft speed uses wheel speed divided by the final ratio to match the torque reduction convention.
- Call `car.enableSuspension()` to sample road heights under four wheels and use dynamic normal loads. The seven extra degrees of freedom cover heave, pitch, roll and wheel heights with linearized suspension rates. `car.suspension()` returns these coordinates, their rates and normal loads in newtons. Mounted scans follow chassis motion. Call `car.enableSuspension(false)` to restore planar operation.

### Ride measurements

Run `node ride.mjs > ride.csv` from the package for a three-second traversal of a 30 mm bump under the left wheels. The example logs suspension motion and weighted acceleration at 1 kHz and prints summary metrics to stderr.

Use `const logger = await createSeatLogger(source, 0.001)` and call `logger.add(speed, acceleration)` at the chosen fixed interval with speed in m/s and XYZ seat acceleration in m/s². This returns the frequency-weighted sample. The example uses vehicle center acceleration as a seat approximation. The filter suppresses startup through 0.2 s and ramps to full input by 0.5 s. `logger.metrics()` includes per-axis RMS, combined weighted RMS, crest factor and Chrono’s time-normalized VDV. `logger.reset()` starts a fresh measurement.

### Range and motion sensors

- `system.scan({ width, height, fov, minElevation, maxElevation, near, far, position, rotation, mount })` casts instantaneous CPU LiDAR rays against spheres, boxes, capsules, cylinders and triangle meshes. Position and scalar-first quaternion are world coordinates unless a mounting body ID is supplied. A mounted scan skips its own body. The default is a single forward ray. Angles use radians and distances use metres.
- `car.addObstacle({ position, radius })` or `car.addObstacle({ position, box })` adds a fixed LiDAR or camera target. These objects are sensor geometry only. Use `car.scan(options)` with a car-local offset and rotation, and `car.gps(reference)` for the vehicle center.
- Use `scan.hit(column, row)` for a return or null. The flat `scan.data` array contains range, intensity, body ID (−1 for misses or mixed-body means) and three local coordinates per pixel. Rows start at minimum elevation and columns at minimum azimuth. Intensity is the absolute incidence cosine with unit reflectivity.
- `system.rpm(id)` reports local rotation in rpm about each axis. For timed readings with Chrono's launch schedule, noise models and lag, see [Dynamic sensors](#dynamic-sensors).

#### Dynamic sensors

`sensor::DynamicsManager` follows ChDynamicsManager. Build each sensor with `DynamicSensor::new(kind, parent, rate, offset, noise, time)` and add it. After every simulation step call `update(time, gravity, &bodies)`. Then read `most_recent_buffer(index, time)`. In JavaScript, `await createDynamicsManager(source)` returns `addSensor(options)`, `update(time, gravity, bodies)` and `buffer(id, time)`.

- Kinds: GPS (longitude and latitude in degrees, altitude in metres, keyframe time), accelerometer (m/s²), gyroscope (rad/s), magnetometer (gauss) and tachometer (rpm about X, Y or Z).
- Launch `n` starts at `n / rate` with a slack of 1e-7 s. The collection window keeps keyframes until `n / rate + window`. The update filter then averages them, except the GPS, which uses the last keyframe, and the tachometer, which uses the current body speed. A reading becomes visible once its stamp plus the lag has passed. The queue keeps `1 + ceil((lag + window) rate)` readings. Times and rates are single precision, as in Chrono.
- `manager.addNoiseModel(noise)` makes a ChNoiseModel on its own, with the `noise` options of `addSensor`; its `add(data, lastTime, time)` returns the vector with noise. A manager holds at most 1,024 such models.
- `NoiseModel::normal`, `normal_drift`, `random_walks` and `none` follow ChNoiseModel. They reproduce the GCC `std::minstd_rand` and `std::normal_distribution` sequence for an explicit seed, including the cached second variate of the drift and the discarded sign draw of the walk. Chrono seeds from the clock instead. The walk ignores its mean, as in Chrono.
- The default stamps follow the buffer documentation. `set_compiled_quirks(true)` (`compiledQuirks`) gives the compiled values. The GPS is then stamped with the previous keyframe time, which is zero without a window. The tachometer keeps a zero stamp and launch count. The magnetometer returns NaN at the magnetic pole. A random walk with an update rate of zero takes one step per call, as Chrono does after its division by zero (`NoiseModel::random_walks_compiled`); without the option that rate is rejected. An infinite or negative rate is always rejected: the C++ loop never ends.
- The accelerometer reports the point acceleration in world axes plus the body-rotated opposite of gravity, as Chrono does. The gyroscope and tachometer use body axes and ignore the offset rotation.
- `sensor::json::read_sensor_json(text, template, parent, offset, seed, time)` and `manager.addSensorJson(text, { parent, time, offset, seed, template })` read the GPS, accelerometer, gyroscope and magnetometer files of ChSensorUtilsJSON, such as `data/sensor/json/generic/GPS.json`. Noise means and deviations are rounded to single precision, as in Chrono. Chrono reads `Collection Window`; the shipped files say `Collection Time`, which neither code reads. The random walk has no JSON form. A `Filters` list of a dynamic sensor may hold only its access filter. `describe(id)` returns the stored settings.
- `sensor::json::read_optical_sensor_json(text, template, compiled_quirks)` and `readSensorJson(source, text, { template, compiledQuirks })` read the camera, lidar and radar files of ChSensorUtilsJSON, such as `data/sensor/json/Velodyne/VLP-16.json`, into the `Lidar`, `Beam` and `Radar` of the ray sensors or the camera settings; `read_filter_list_json` reads all 25 filters of CreateFilterJSON with their constructor arguments. `rust/tests/sensor_json.rs` compares every value with the reader bodies of the C++ compiled against recording classes. Two C++ branches contradict the documented keys and are kept only with `compiledQuirks`: the camera reader tests `Lens Type` but reads `Lens Model`, and the lidar reader maps `DUAL_RETURN` to the strongest return. The field of view is kept in single precision as the C++ stores it, so the one turn 6.28318530718 of the shipped lidar files is 6.2831854820251465 (`lidar::MAX_H_FOV`, 1.75e-7 rad above 2π), the largest field that `Lidar::new` and `Radar::new` accept. An unknown filter refuses the whole list, where C++ throws after pushing the filters before it. Text is at most 1 MiB, a list at most 256 filters, a camera at most 2^24 rays and a lidar at most 2^21.

#### Saved sensor data

`sensor::save` returns the files that ChFilterSave, ChFilterSavePtCloud and ChFilterRadarSavePC write, as bytes. In JavaScript, use `await encodeSensorFile(source, kind, data, { width, height, channels, flip })`.

- `png(pixels, width, height, channels, flip)` writes 1 to 4 channel images exactly as stb_image_write does, including its row filter choice and deflate stream. Both back-ends of Chrono write the last row first (`flip: true`); `flip: false` keeps the rows in memory order.
- `rgba16_binary` and `float_binary` write the `.bin` dumps: width, height, channel count and bit depth as little-endian `u16`, then the data.
- `csv_rows` writes point clouds (x, y, z, intensity) and radar returns (position, velocity, amplitude, object id) in single precision with six significant digits and a comma after each value, as ChWriterCSV does.
- `frame_name(path, n, extension)` gives `frame_<n>.<extension>` after the path.
- One call of `encodeSensorFile` takes at most 4 MiB of image (1024 × 1024 RGBA8) in at most 2²⁰ rows for a PNG file, or 2²⁰ CSV values, which keeps the Wasm memory below 96 MiB over repeated calls.

#### Finite LiDAR beams

Run `node lidar-beam.mjs > lidar-beam.csv` to move a narrow panel at 5 m across a beam aimed at a wall 15 m away. The example compares all five return modes with direct ray intersections for rectangular and elliptical beams.

```js
const scan = system.scan({
    width: 101, fov: Math.PI / 3,
    beam: { sampleRadius: 2, horizontal: 0.03, vertical: 0.03, shape: "elliptical", mode: "dual" }
});
const strongest = scan.hit(50, 0, 0);
const first = scan.hit(50, 0, 1);
```

- Omit `beam` for a single ray per pixel. Each beam uses `(2 * sampleRadius - 1)²` rays, so a radius of two gives nine samples. Defaults are radius one, 0.003 radians full divergence on each axis, `"rectangular"` and `"mean"`. Both divergences must be between zero and π inclusive. Each scan may trace at most 2,097,152 rays and emit at most that many echoes.
- The rectangular grid samples cell centres. The elliptical pattern maps successive grid rings to ellipses. Rust assigns the options to their named footprints and uses the horizontal grid index for azimuth. Chrono's OptiX shader reverses the shape branches and transposes indices in its ring mapping. A zero divergence collapses either pattern along that axis. `beam: { compiledQuirks: true }` (`Beam::compiled_quirks`) gives the footprints of the shader: rings for `"rectangular"`, the grid for `"elliptical"`, and rings of radius zero when one divergence is zero.
- `"first"` selects the nearest positive return and `"strongest"` selects the largest weighted intensity. Both sum sample intensities with a triangular weight that falls linearly to zero at a 5 cm range difference, then divide by the total sample count. A sample without intensity of its own can still win `"strongest"` when it ties the largest weighted intensity and comes first, as in ChFilterLidarReduce; an unlit beam stays empty. `"last"` keeps the farthest positive return and its original intensity.
- `"mean"` averages ranges whose intensities exceed 10⁻⁶ and averages intensity over all samples, including misses. If no sample qualifies, the hit is null. A mean spanning multiple bodies has a null body ID. Every output point lies on the nominal beam axis at the reported range.
- `"dual"` interleaves strongest and first, even when they coincide. `scan.returnsPerBeam` is two in this mode and one otherwise. The third argument of `hit(column, row, echo)` defaults to zero. The vehicle API accepts the same beam settings.
- Native Rust exposes `lidar::Lidar::scan_beam(&system, pose, ignore, beam)` with `Beam`, `BeamShape` and `ReturnMode`. Test `range == 0.0` for a miss. Mixed-body means have a positive range and `body: None`.

#### Ray-traced sensors on the CPU or a GPU

`system.raySensors()` takes a snapshot of the shapes of a world and traces rays through two levels of bounding boxes: the objects of the scene, and the faces of each mesh. It replaces the OptiX path of Chrono. The backend `"webgpu"` runs one WGSL shader on a GPU. The backend `"wasm"` runs the same traversal in f64.

```js
const sensors = await system.raySensors({
    backend: "webgpu",
    materials: [{ lidarIntensity: 0.8 }], // one for all bodies, or one for each body
});
const scan = await sensors.lidar({ width: 1024, height: 64, fov: 2 * Math.PI,
    minElevation: -0.4, maxElevation: 0.2, mount: car });
console.log(scan.hit(512, 32));

sensors.advance();                   // the exposure starts at the present poses
system.step(0.1);
sensors.advance({ exposure: true }); // and ends at these poses
const moving = await sensors.lidar({ width: 1024, mount: car });
sensors.dispose();
```

- `lidar(options)` accepts the options of `system.scan` and returns the same frame, except for surfaces between `far` and 1.5 times `far`, which only the ray-traced sensors see. The reduction of a beam runs in f64 on both backends.
- `lidar` and `radar` trace to 1.5 times `far` (`rays::TRACE_FACTOR`), as `lidar_raygen.cu` and `radar_raygen.cu` do, and clip nothing between `far` and that end. Their `near` defaults to 1e-3 m in single precision, the `clip_near` of ChLidarSensor and ChRadarSensor; `system.scan` and `system.radar` use the same default.
- `radar(options)` accepts the options of `system.radar`, and `surfaceCamera(options)` the ones of `system.surfaceCamera`. Both return the same frames; the radar also sees surfaces up to 1.5 times `far`. The materials hold the backscatter coefficient `radarBackscatter` and the `label` of the class and the instance. During an exposure, each column of the radar fires at its own time, and each pixel of the camera at a random time from `seed`.
- `colorCamera(options)` renders the scene like the OptiX color camera. `factor` squared samples make a pixel, and the last one goes through its center. `gamma` encodes the color. `integrator: "legacy"` adds direct light, transparency and mirror images, and `indirect: true` adds one bounce in a random direction. `integrator: "path"` follows one path for each sample. `"volumetric"`, `"transient"`, `"timegated"` and `"mitransient"` run on the CPU only; the compiled `CameraShader` dispatches none of them (camera_shader.cuh:90-109), so with `compiledQuirks: true` every surface that is not Hapke is black while misses see the background, as `optix-integrators.csv` shows for the compiled shaders. Without it they are this port's own estimators, not ports: the C++ tree has none. `"volumetric"` with `fog: true` replaces the constant fog color by the single scattering of point and directional lights in a homogeneous medium of extinction `fogScattering` and albedo `fogColor`, isotropic and without absorption, at 16 points of equal transmittance along a camera ray; a directional light arrives from outside the medium and the others lose `exp(-fogScattering r)` on their way. `camera_integrators.rs` checks `fogColor ⊙ color / 4π · (1 − e^(−σd))` for a directional light to 1e-12, shadows, and the 16-point rule against the integral for a point light to 0.2 %. `"transient"` and `"mitransient"` give the steady image of `"path"`, and `"timegated"` keeps the light of the paths whose length lies on `bins: { start, width, count }` (seconds; 100 bins of 1 ns by default, at most 4096). `compiledQuirks` applies the scene fog to a camera with `physical: true` whatever `fog` says, as `phys_cam_raygen.cu` does. `frame.color(column, row)`, `distance`, `albedo` and `normal` read one pixel, and `frame.rgba()` returns bytes. Rows start at the bottom.
- `transientCamera(options)` takes the options of `colorCamera` with `integrator: "transient"` (seconds, the default) or `"mitransient"` (metres of optical path) and returns `{ width, height, count, data, light }`: `light(column, row)` gives `count + 1` linear colors, the light of each bin of `bins` and last the light outside the axis together with the light without a length (background, ambient, fog and directional lights). A path files its light under its length from the camera to the light source. The sum over the bins is the color of the path integrator to 1e-12, and a single bounce on a wall falls in the bin of `(|camera − P| + |P − light|) / c`, as `camera_integrators.rs` and `camera_integrators.mjs` check. It runs on the CPU, at most 2^20 colors (24 MiB), and refuses `compiledQuirks: true`.
- `fog: true` applies the fog of the scene. A ChPhysCameraSensor ignores its `use_fog` and always applies it (`phys_cam_raygen.cu:32`); `compiledQuirks: true` (`ColorCamera::compiled_quirks`) gives that result.
- The lighting of `colorCamera` consists of `lights`, `ambient`, `background` (a color, `{ zenith, horizon }` or `{ map }`), `fogColor`, `fogScattering` in 1/m and `fog: true`. The `type` of a light is `point`, `spot`, `directional`, `rectangle`, `disk` or `environment`. With a positive `range`, a light has 1 % of its color at this distance.
- A material of the color camera has `color`, `specular`, `emissive`, `emissivePower`, `opacity`, `roughness`, `metallic`, `specularWorkflow`, `reflectance` (`principled`, `diffuse`, `specular` or `hapke`), `textureScale` and `textures`. A texture is an index of `images`, and an image is `{ width, height, data }` in RGBA8 with the bottom row first.
- After the bodies move, call `advance()`. It updates the boxes of the objects and keeps the meshes. A new body, shape or material needs a new `raySensors()`. A world has one set of ray sensors at a time.
- With `advance({ exposure: true })` the next images start at the last poses and end at the present ones. The bodies and the sensor move during the exposure, and column `i` of a lidar fires at the fraction `i / width`. A pose is a linear blend of the two transforms, as in OptiX. For a free sensor, `from: { position, rotation }` is the pose at the start.
- An intensity is the material coefficient `lidarIntensity` times the absolute incidence cosine.
- The GPU uses f32, with positions relative to the sensor. A hit point moves by less than 2·10⁻⁶ of the largest distance. A ray that passes this close to an edge can hit the surface on the other side of the edge.
- Native programs use `chrono_rs::rays::{Scene, Object, Material, Shot}` with `Lidar::scan_scene`, `Radar::scan_scene`, `DepthCamera::surfaces_scene` and `ColorCamera::render` for the CPU, and `chrono_gpu::rays::Tracer` for a GPU. `Scene::from_system` copies the collision shapes of a `System`.

#### LiDAR intensity clipping and point clouds

Run `node lidar-cloud.mjs > lidar-cloud.csv` to scan a wall, box and sphere. The example checks the measured spread of range, angle and intensity errors and exports headerless X, Y, Z and intensity columns in the format used by `ChFilterSavePtCloud`. From the repository root, run `cargo run --example lidar_cloud -- path/to/lidar-cloud.csv` to compare a native capture with the exported frame. Omit the path to write the native CSV to standard output.

```js
const scan = system.scan({ width: 101, height: 49, fov: 1.3,
    minElevation: -0.32, maxElevation: 0.32 });
const options = { threshold: 0.45, seed: 12345,
    noise: { range: 0.02, horizontal: 0.001, vertical: 0.0005, intensity: 0.01 } };
const cloud = scan.pointCloud(options);
const csv = cloud.toCsv();
options.seed = cloud.nextSeed; // continue the noise sequence on the next frame
```

- `scan.clip({ threshold, defaultRange })` returns a new scan with the same dimensions and echo ordering. Intensities strictly below the threshold become zero. Replaced samples have no body and use the specified range in metres on the beam axis. Both options default to zero. With a positive threshold, a positive fallback range also fills missed beams.
- `scan.pointCloud(options)` keeps only positive returns meeting the threshold, then adds independent Gaussian noise. Neither operation changes the stored scan. You can call either method after the scene advances. A fallback with zero intensity never enters the cloud.
- `cloud.count` is the number of retained points. `cloud.point(i)` returns the sensor-local `position` in metres, `intensity`, original `column`, `row`, `echo` and flat `source` index. `cloud.data` stores five values per point in source, X, Y, Z and intensity order. The CSV omits the source index.
- All noise parameters are nonnegative standard deviations, defaulting to zero. Angular noise uses radians and range noise uses metres. Negative measured ranges and intensities are clamped to zero without removing the point. With noise enabled, each retained range above 10⁻⁷ m consumes four Gaussian draws. The unsigned 32-bit seed defaults to one. The shared minstd generator maps seeds modulo 2,147,483,647 and treats zero as one. Reusing a seed reproduces a frame's noise within the same build. The Box–Muller sequence differs from the original C++ and CUDA generators.
- Rust provides `Lidar::clip(&scan, threshold, default_range)`, `lidar::point_cloud(&scan, threshold, noise, seed)` and `Cloud::write_csv(writer)`. Use `lidar::Noise::default()` for ideal measurements and `cloud.next_seed` for the next frame.

#### Radar

Run `node radar.mjs > radar.csv` to track an approaching box, a receding sphere and a stationary wall from a moving platform. The example checks range, occlusion, relative speed and return strength at 21 instants.

```js
const scene = await createSystem(source, [0, 0, 0]);
scene.addBody({ fixed: true, position: [10, 0, 0], radius: 1 });
const scan = scene.radar({ velocity: [3, 0, 0], backscatter: [0.8] });
const echo = scan.hit(0);
console.log(echo.range, echo.radialSpeed, echo.rcs); // 9, -3, 0.8
```

- `radar({ width, height, fov, verticalFov, near, far, position, rotation, mount, velocity, backscatter })` uses the same poses as LiDAR. An unmounted sensor accepts a world velocity in m/s, defaulting to zero. Body and vehicle mounts compute the velocity of the sensor origin, including the effect of rotation at an offset. Omit `velocity` on mounted sensors. The mounting body is excluded.
- The default is a single forward ray between 1e-3 and 100 m. Both clip limits are exclusive. Pixel centres span azimuth and elevation in increasing order starting at the lower right, with +X forward, +Y left and +Z up. The full horizontal and vertical angles default to zero and may reach 2π and π radians respectively. The limit is 2,097,152 rays.
- `scan.hit(column, row)` returns null on misses. The row-major `scan.data` array stores nine values per ray, starting with range, azimuth, elevation, three relative velocity components in the sensor frame, `rcs`, body ID and radial speed. Misses retain their angles and use body ID −1. Positive radial speed means recession. It measures the surface velocity projected along the beam, which can differ from the change in distance to the beam's intersection with a sloping wall.
- `rcs` uses Chrono's incidence model. The absolute incidence cosine multiplies a nonnegative backscatter coefficient per body, defaulting to one. This instantaneous approximation omits multipath, signal processing and scan motion. Three choices differ from the OptiX radar shader. Reported angles match the traced pixel centres, clipping stops at `far`, and stationary targets include motion of the sensor. `compiledQuirks: "optix"` or `"vulkan"` (`Radar::compiled_quirks`) gives a target at rest the velocity zero, as both back-ends do: OptiX when the single precision velocity of the hit point is zero, Vulkan when the speed and the spin of the body are at most 1e-6. It also gives the velocity of a radar on a body of that back-end: OptiX turns the world spin times the offset by the offset rotation, Vulkan takes the velocity of the body only (`radar::mount_velocity`).
- In Rust construct `radar::Radar::new(width, height, fov, vertical_fov, near, far)` and call `scan(&system, pose, velocity, ignore, backscatter)` with a world pose, world velocity, optional body to skip, and a slice of coefficients. An empty slice selects unit backscatter.

#### Radar point clouds and clustering

Run `node radar-clusters.mjs > radar-clusters.csv` to track two groups of moving reflectors over 21 scans. The example checks cluster membership, centroid, mean relative velocity and summed amplitude against the known reflector trajectories.

```js
const scan = scene.radar({ width: 181, height: 9, fov: Math.PI / 2, verticalFov: 0.1 });
const { points, clusters, invalid } = scan.process({ epsilon: 1, minNeighbors: 1 });
for (const point of points) {
    const echo = scan.hit(point.ray % scan.width, Math.floor(point.ray / scan.width));
    console.log(echo.body, point.position, clusters[point.cluster - 1].velocity);
}
```

- Processing reads the saved scan, so the scene may advance between capture and analysis. Each positive-amplitude hit becomes a Cartesian point in sensor coordinates before clustering. The original ray index identifies its source, which C++ does not keep. Zero backscatter and misses are omitted.
- Processing follows `ChFilterRadarProcess::Apply` in single precision. The positive-amplitude returns are binned by body in increasing order. A bin of more than 10,000 returns is shuffled by libstdc++'s `std::shuffle` with a fresh `std::default_random_engine` and cut to a tenth, as in C++. The DBSCAN of `Dbscan.cpp` then groups the binned points: a point needs at least `minNeighbors` **other** returns within `epsilon` metres, including the exact boundary on both sides of a splitting plane of the kd-tree. The C++ tree skips a return at exactly `epsilon` behind one of its planes (`Kdtree.cpp:146` against `:156`), so four returns 0.5 m apart on a line split into two clusters at `epsilon` 0.5; `compiledQuirks: true` (Rust `process_with`, `dbscan_with`) repeats that result. Past 2^28 tree visits both modes use the inclusive grid. The defaults are the 1 m and one neighbor that C++ fixes.
- Only these core points are kept, cluster by cluster, in the member order of the C++ kd-tree (`Kdtree.cpp`): the seed, then a breadth-first search over neighbors listed in reverse visit order. `invalid` counts the other sampled returns. Cluster numbers start at one with the cluster whose seed comes first among the binned points; they do not encode body identity, and several bodies may form one cluster.
- Each cluster contains `count`, `centroid` (mean position in metres), `velocity` (mean Doppler velocity in m/s) and `amplitude` (sum of member amplitudes), summed in f32 in member order. Neither mean is amplitude weighted.
- `processRadarReturns(source, returns, options)` processes saved returns, at most 2^18, and `radarDbscan(source, points, { epsilon, minimum })` runs the DBSCAN alone. `rust/tests/radar_process.rs` and `radar_process.mjs` replay 18,851 rows of the compiled filter with exact orders, velocities and amplitudes; positions differ by at most 2 f32 steps and centroids by 2 f32 steps of the mean absolute member coordinate, because glibc's `cosf` and `sinf` are not always correctly rounded. The `process()` of a radar frame also takes at most 2^18 rays.
- Native callers can convert a single hit with `radar::Return::position()` or call `radar::process(&returns, epsilon, min_neighbors)` and `radar::dbscan(&points, epsilon, minimum)`. The C++ tree is unbalanced and its search follows that tree, so an input in scan order can cost a quadratic time: a sorted chain of 16,400 points or a wall of 2^17 returns over 16 bodies passes 2^28 node visits. After `radar::VISIT_LIMIT` visits a grid of cubes with half the epsilon gives the same core points, clusters and cluster numbers, with the members of a cluster in input order, so the f32 sums can differ in the last bits; `None` comes only past `radar::CHECK_LIMIT` distance tests of that grid.

#### Color cameras and portable image filters

Run `node color-camera.mjs > camera.ppm` in the package to render a 2×2 comparison. The top row shows diffuse color and depth, the bottom row world normals and noisy grayscale. Run `cargo run --locked --example color_camera -- path/to/camera.ppm` in the source tree to check each channel against native Rust.

```js
const scene = await createSystem(source);
scene.addBody({ fixed: true, position: [4, 0, 0], radius: 1 });
const options = { width: 321, height: 241, fov: Math.PI / 3, maxDepth: 20 };
const rgba = scene.colorCamera({ ...options, colors: [[240, 120, 30]],
    direction: [-1, 0, 0], ambient: 0.2, background: [14, 23, 32] });
const filters = await createImageFilters(source);
const gray = filters.grayscale(rgba);
const tensor = filters.rgbaTensor(rgba, "chw");
const restored = filters.tensorRgba(tensor, "chw");
console.log(gray[120 * options.width + 160]); // 130
```

Import `createImageFilters` and `createSystem` from `chrono.mjs`. Pass a compiled Wasm module or its bytes as `source`. Rigid and coupled worlds and vehicle scenes use the same rays, clipping, lens, mounting options and lower-left origin as the depth camera. `colorCamera` returns a new interleaved RGBA8 `Uint8Array` with alpha 255. Supply one RGB byte triple per body, including the hidden mount. The world vector `direction` points towards a distant light and defaults to +Z. The ambient fraction ranges from 0 to 1 and defaults to 0.2. The background defaults to black.

In Rust, `camera::DepthCamera::rgba` takes a palette and `camera::Lighting`. It traces the nearest collision surface and shades the supplied color with ambient and Lambertian diffuse lighting. This portable renderer omits textures, cast shadows, reflections, motion blur and the physical lens pipeline.

The `image` module implements the following operations in Rust on both targets. The JavaScript methods below accept packed `Uint8Array` or `Uint8ClampedArray` byte images and `Float32Array` or `Float64Array` float images. Float inputs convert to single precision. Outputs are independent copies. Frames must be nonempty with at most 2,097,152 pixels.

| JavaScript method | Result |
| --- | --- |
| `grayscale(rgba)`, `rgbFloat(rgba)` | Integer RGB mean as bytes, or RGB floats from 0 to 255. Both omit alpha. |
| `rgbaTensor(rgba, layout)`, `tensorRgba(values, layout)` | Map RGBA bytes to floats from −1 to 1 and back. Default `"hwc"` interleaves channels. `"chw"` stores four planes. |
| `normalize(values, add, mult)` | Return `(value + add) * mult` for each float. The Rust function works in place. |
| `rgba8(values)`, `normalRgba(xyz)`, `depthRgba(depth, range)` | Display RGBA floats in [0, 1], XYZ normals in [−1, 1] or scalar depths as RGBA bytes. Use `[min, max]` for a fixed depth scale. Automatic scaling maps constant fields to black. |
| `downsampleRgba(rgba, w, h, factor)`, `downsampleFloat(values, w, h, channels, factor)` | Divide both dimensions by a positive integer factor exactly. Byte RGB averages include a reflected one-pixel border and set alpha to 255. Float averages use disjoint blocks and one to four channels. |
| `gaussianRgba(rgba, w, h, factor)` | Separable blur with standard deviation `factor / 4` pixels, integer factor 1 to 16. Uses independent passes and normalized weights to avoid in-place races and preserve constant colors. |
| `gaussianNoise(rgba, mean, stdev, seed)`, `pixelNoise(rgba, slope, intercept, seed)` | Perturb RGB on [0, 1] with fixed Gaussian parameters or variance `slope * channel + intercept`. Preserve alpha. Use a new unsigned 32-bit seed per frame. The portable Box–Muller stream differs from cuRAND. |

#### Optics and electronics of a real camera

These methods of `createImageFilters` follow the filters of `ChPhysCameraSensor`. They take RGBA floats with the distance in the fourth channel. Apply them in this order to the linear colors of `raySensors().colorCamera`. In Rust, use `image::physical`.

| JavaScript method | Result |
| --- | --- |
| `defocus(rgbd, w, h, { focalLength, focusDistance, fNumber, pixelSize, gain, bias })` | Gaussian blur with the diameter of the circle of confusion of each pixel. Distances of zero stay sharp. Sets the fourth channel to 1. |
| `vignette(rgbd, w, h, { focalLength, sensorWidth, gain })` | Loss of light with the fourth power of the cosine of the field angle. |
| `expose(rgbd, w, h, { fNumber, time, pixelSize, light, efficiencies, gain })` | Electrons of each pixel after the exposure. |
| `electronNoise(rgbd, w, h, { time, darkCurrents, gains, readNoise, seed })` | Dark current, shot noise and read noise from normal distributions. |
| `response(rgbd, w, h, { curve, iso, gains, biases, gamma })` | Digital values from the curve `"gamma"`, `"sigmoid"` or `"linear"`. |
| `exposureCorrect(rgba, { a0, a1, a2, b0, b1, b2, time })` | ChFilterCameraExposureCorrect on RGBA8 bytes: the exposure `ln(p / (1 - p))` of a channel becomes `(a + a1 m) e + (b + b1 m)` with the mean `m` of the channel, `a = a0 log2(1000 time) + a2` and `b = b0 log2(1000 time) + b2`. A channel without values between 0.001 and 0.999 stays, and a gain `a + a1 m` of zero gives each byte the sigmoid of the offset; `compiledQuirks: true` makes such a channel 255 and, with the gain zero, the bytes 0 and 255 also 255, as the CUDA kernel does. `gray: true` corrects an R8 image, one byte per pixel, with the rule of one channel; C++ hands the R8 buffer to the RGBA kernels, which index past its end. `rust/tests/sensor_formulas.rs` checks the R8 path against the red channel of the kernel output. In Rust, `image::ExposureCorrect::apply` and `apply_gray`. |
| `compare(candidate, reference, width, height, { threshold = 2, label })` and `absDiff(candidate, reference, width, height, { gain = 1 })` | ChSensorImageCompare.h: per-channel and pooled RGB RMSE, mean absolute error, largest error, bias (candidate minus reference), PSNR in dB (infinite for equal images), the fraction of pixels whose largest RGB difference passes the threshold, and the text of PrintImageCompareResult as `report`; `absDiff` gives `gain` times the RGB differences, clamped and rounded half up, with alpha 255. Both images hold at most 2^20 pixels together. `rust/tests/sensor_image_compare.rs` and `.mjs` match the header to the last bit and the report text exactly. In Rust, `image::compare_rgba8` and `image::abs_diff_rgba8`. |

The C++ blur reads one column and one row after the image. The Rust blur ends at the border. When `gain` and `bias` shrink a blurred pixel to a size of one, the pixel stays as it is; `compiledQuirks: true` applies the one unnormalized tap of the CUDA kernel, which multiplies the color by about 5.73. The sigmoid response sets the fourth channel to 1, as its kernel does. A negative electron count gets no shot noise; `cuda_phys_cam_noise_kernel` takes its square root and gives NaN. Omitted parameters take the values of the ChPhysCameraSensor constructor: focal length 0.012 m, focus distance 3 m, f-number 1.6, pixel size 5.86 µm, sensor width 0.013 m, exposure time 0.512 s, light 250 W, ISO 100, defocus gain 4, vignetting gain 2, aggregator gain 10⁷, dark current 1 e/s, noise gains 0.1, read noise 0, linear response with gain 1, and the seed 1234.

#### The physics-based camera sensor

`createPhysCamera(source, { width, height, lens, radial, filters, motionBlur, updateRate, compiledQuirks })` is `ChPhysCameraSensor` without its rays: it holds the control and model parameters, derives the parameters of each filter as the sensor does, and applies the filters of the table above in the order of the sensor. `filters` switches `defocus`, `vignetting`, `aggregator`, `noise` and `response` on. `setControl({ fNumber, exposureTime, iso, focalLength, focusDistance })` and `setModel({ sensorWidth, pixelSize, maxSceneLight, efficiencies, defocusGain, defocusBias, vignettingGain, aggregatorGain, curve, gamma, responseGains, responseBiases, darkCurrents, noiseGains, readNoise, fpnSeed })` are `SetCtrlParameters` and `SetModelParameters`, with the defaults of the constructor; they refuse invalid values and keep the sensor as it was. `state()` gives the field of view, the collection window (the exposure time with motion blur), the lag, the filter count, the seed of the noise filter, both intrinsic matrices and the 36 parameters that the filters hold. `develop(rgbd, seed)` gives the RGBA floats before the last filter of an RGBD render (`raySensors().colorCamera` with `gamma: 1`), and `capture(rgbd, seed)` the RGBA16 image, with `clamp(v, 0, 1) * 65534.999` truncated as `cuda_image_half4_to_uint16_t4` does (65534.999 is 65535 in f32). In Rust, `camera::PhysCamera`.

`rust/tests/phys_camera.rs` and `.mjs` compile `ChPhysCameraSensor.cpp` against filters that record what the sensor hands them and run the kernels of `phys_cam_ops.cu` on the host (`src/tests/rust/phys-camera.sh`): 12 chains with the defaults, every curve and the setters in both orders give the same filter parameters, field of view, window and lag, the image before the conversion and the RGBA16 values bit for bit, natively and through Wasm. The port evaluates each kernel in the f32 order of the C++ code, rounds each normal draw to f32 as `curand_normal` does, and evaluates `pow(cosf(atanf(r / f)), 4)` of the vignetting in f64 as the host compiler does. The GPU keeps half floats between the filters; the reference and the port keep f32. The C++ blur uses `min(img_w, …)` and `min(img_h, …)` as inclusive bounds (phys_cam_ops.cu:82-87): at the right border it also reads the first pixel of the next row, and at the top border it reads past the buffer. The port stops at the border; with `compiledQuirks: true` it reads the next row as the kernel does and reads zeros past the buffer, where the GPU value is undefined. The table compares 36 pixels that read the next row. The C++ noise takes the square root of a negative count of electrons and gives NaN; the port leaves out the shot noise of a negative count, and `compiledQuirks: true` gives NaN. `SetModelParameters` stores a new FPN seed but does not hand it to the noise filter, which keeps 1234; `compiledQuirks: true` keeps 1234 too. The C++ accepts a response curve above 2 and throws when it renders; `setModel` refuses it. Noise draws from the portable generator; pass a new seed per frame. A frame of 2^21 pixels through every filter keeps the Wasm memory below 96 MiB.

#### Intrinsic matrix of a camera

`cameraIntrinsicMatrix(source, { width, height, fov, lens, radial, compiledQuirks })` gives `GetCameraIntrinsicMatrix` of `ChCameraSensor`: `{ matrix, fov }`, with the rows of K for x right and y down from the top left corner and the principal point at the image centre. With `sensorWidth` and `focalLength` in metres instead of `fov`, it is the matrix of `ChPhysCameraSensor`, whose field of view is `2 atan(sensorWidth / (2 focalLength))`. The focal length in pixels is the slope of the lens at the centre: `(width / 2) / tan(fov / 2)` for the pinhole and the radial lens, `width / fov` for the FOV lens, and so `focalLength * width / sensorWidth` for the physical pinhole camera. The compiled C++ multiplies by the tangent instead, for every lens, which agrees only at 90 degrees; `compiledQuirks: true` gives it. In Rust, `camera::Lens::intrinsic_matrix`, `camera::sensor_fov` and `rays::ColorCamera::intrinsic_matrix`; `ColorCamera::size` and `ColorCamera::optics` give the width, height, field of view and lens. `rust/tests/camera_intrinsics.rs` and `.mjs` match 115 compiled matrices for the three lenses within twice the f32 epsilon (glibc `tanf` is not always the nearest float) and project the rays of the camera back to their pixels.

#### Denoiser of the color cameras

`ChCameraSensor` and `ChPhysCameraSensor` take `use_denoiser` to run the OptiX AI denoiser, a trained network that ships with the OptiX driver. The port does not have that network. `camera::Denoiser` is instead the edge-avoiding à-trous wavelet filter of Dammertz et al. with the albedo and normal buffers of the color camera as guides: five passes of a 5 × 5 B3 spline 1, 2, 4, 8 and 16 pixels apart, with weights `exp(-|Δcolor|²/σc² − |Δalbedo|²/σa² − |Δnormal|²/σn²)`. In Rust set `ColorCamera::denoiser`; in JavaScript pass `denoise: true` or `{ passes, sigmaColor, sigmaAlbedo, sigmaNormal }` to `colorCamera`. It filters linear light before `gamma`, on the CPU for both back-ends; `chrono_gpu::denoise::denoise` runs the same passes in `denoise.wgsl` and agrees with the f64 filter to 1.7e-7 of the larger of 1 and the color on Mesa lavapipe (`rust/gpu/tests/denoise.rs`, bound 1e-6). Both forms refuse the same images: a value that is not finite in f32 is refused. An infinite sigma turns its term off, also for differences that overflow f32. There is no browser WebGPU form. The default leaves the color term out (`sigmaColor: Infinity`), because at one sample per pixel the outliers of the path tracer make it useless. In the room of `rust/tests/camera_denoise.rs` (an area light and diffuse bounces, mean color 0.741), the RMSE against 1024 samples per pixel is 7.40 at one sample, ten times the mean. The default filter lowers it to 0.430. With `sigmaColor: 2` it stays 7.40, because each outlier is far from its neighbours in color and keeps its own value. Without the albedo and normal guides it is 0.943. The reference itself holds noise of about 0.141. The Metal back-end of the tree has its own despeckle pass, `denoiseMain` (ChMetalRTShaderMSL.h:698): each color moves toward the mean of its 3 × 3 neighbourhood by `clamp((r − 0.05) 3.5, 0, 0.9)`, with `r` the largest channel range of the neighbourhood, without albedo or normal. `camera::despeckle` in Rust and `despeckleImage` in JavaScript port it; `rust/tests/metal_despeckle.rs` and `.mjs` compare six images with the MSL source compiled for the host (`src/tests/rust/metal-despeckle.sh`) bit for bit. The kernel comment says that it clamps each pixel to the range of its neighbours to remove isolated speckles, but the code does not: a speckle in a flat region has no range around it and stays. The documented clamp is the default; `compiledQuirks: true` gives the compiled kernel. Metal compiles with fast math, so a GPU can differ from the host reference in the last bits.

`rust/tests/camera_denoise.rs` renders a room lit by an area light with diffuse bounces (mean linear color 0.74) at one sample per pixel and at 1024. The RMSE against the 1024-sample image is 7.40 before and 0.430 after the default filter, and 0.943 for the same filter without the albedo and normal guides; the 1024-sample image itself still holds noise of about 0.141. With a color sigma of 2 the error stays at 7.40. `rust/tests/camera_denoise.mjs` checks the option in Wasm: tiny sigmas keep every pixel, the default halves the spread of a lit wall at least, and the color camera at its limit of 2^19 pixels with the denoiser stays below 96 MiB.

#### Formulas of the two C++ back-ends

Some filters of `chrono_sensor` have one formula in the CUDA kernel and another formula in the code for Vulkan, Metal and the CPU. The option `formulas` selects `"cuda"` or `"cpu"`. In Rust, use the methods of `sensor::Formulas`. The random numbers come from the same portable generator on both sides.

| Filter | Default | The other back-end |
| --- | --- | --- |
| `grayscale(rgba, { formulas })` | `cuda`: mean of the three channels, truncated. | `cpu`: weights 0.299, 0.587 and 0.114, rounded. |
| `gaussianNoise(rgba, mean, stdev, seed, { formulas })` | `cuda`: `mean` and `stdev` are fractions of the full scale. | `cpu`: `mean` and `stdev` are in units of one byte step. |
| `pixelNoise(rgba, slope, intercept, seed, { formulas })` | `cuda`: the variance of a channel is `slope * channel + intercept`. | `cpu`: `slope` is the standard deviation in byte steps of a white pixel and falls with the mean of its channels. `intercept` is the mean of the noise. |
| `scan.pointCloud({ noise, formulas })` | `cpu`: skips intensities of zero and ranges up to 10⁻⁷ m. A negative range becomes zero. | `cuda`: skips intensities and ranges up to 10⁻⁶, adds 10⁻⁶ m to the range in the angles, and mirrors a point with a negative range. |
| `beam: { mode: "last", formulas }` | `cpu`: the last return. | `cuda`: the mean return, because no kernel exists for the last one. |
| `beam: { mode: "first", formulas }`, second echo of `"dual"` | `cpu`: a beam without a return has the range 0. | `cuda`: a beam without a return has the range 10¹⁰ m. |

#### Depth, normal and segmentation cameras

Run `node depth-camera.mjs chrono_rs.wasm labels.ppm normals.ppm > depth.pgm` to capture a sphere, rotated box and capsule above a floor. The example checks distances, visibility and normal directions. It writes all three images with the top row first. The normal image maps world X, Y and Z from −1 through +1 to red, green and blue from 0 through 255. Misses are black.

```js
const scene = await createSystem(source, [0, 0, 0]);
scene.addBody({ fixed: true, position: [4, 0, 0], radius: 1 });
const camera = { width: 321, height: 241, fov: Math.PI / 3, maxDepth: 20 };
const frame = scene.surfaceCamera({ ...camera, labels: [[5, 42]] });
console.log(frame.depth(160, 120));  // 3 metres
console.log(frame.normal(160, 120)); // [-1, 0, 0]
console.log(frame.label(160, 120));  // [5, 42]
```

- `surfaceCamera` traces one ray per pixel and returns a row-major `Float64Array` in `frame.data` with six values per pixel in the order `[depth, nx, ny, nz, classId, instanceId]`. Normals are outward unit vectors in world coordinates, including on exit surfaces. A miss has a zero normal.
- For individual outputs, use `depthCamera(camera)`, `normalCamera(camera)` or `segmentationCamera({ ...camera, labels })`. They expose the matching pixel accessor and store only the requested channels. The vehicle API supports all four methods.
- These calls take a snapshot of spheres, boxes, capsules, cylinders and triangle meshes at the current time. Use the same `position`, scalar-first `rotation` and optional `mount` as LiDAR. The mounting body is hidden. Vehicle methods use offsets in the car frame. The camera faces +X with +Y to its left and +Z above it.
- Pixels sample their centres. Row zero is the bottom row, and column zero is on the left. Each image supports up to 2,097,152 pixels natively. In Wasm one call stays below 96 MiB: `depthCamera`, `segmentationCamera` and the RGBA `colorCamera` accept 2^21 pixels, `normalCamera` and `surfaceCamera` 2^20, and `raySensors().surfaceCamera` and `colorCamera` 2^19; `rust/tests/camera_limits.mjs` measures 82.1 MiB or less at each limit and refuses one row more. A color image traces at most 2^21 rays, `factor` squared for each pixel. The horizontal field of view `fov` is in radians between zero and π, excluding the endpoints. The default is π/2.
- Depth is distance along a unit ray in metres. The nearest surface strictly between `near` (default 0) and `maxDepth` (default 100) wins. Misses return `maxDepth`. Segmentation uses the same clipping distances. Pass one unsigned 16-bit `[classId, instanceId]` pair per body in insertion order, including hidden bodies. Background pixels read `[0, 0]`. Each image's `data` contains row-major values, with label pairs interleaved.
- The default `lens` is `"pinhole"`. Select `"radial"` and pass `radial: [k1, k2, k3]` for Chrono's nine-term inverse radial series. Use mild distortion and check calibration at the image edges. Nonpositive scale factors fail the capture. The `"fov"` lens applies the same distortion on both sides of the optical axis, correcting the asymmetric centre-row condition in Chrono's OptiX shader. If the tangent argument reaches π/2, reduce the field of view.
- In Rust use `camera::DepthCamera::new(width, height, fov, near, max_depth, lens)` with `Lens::Pinhole`, `Lens::Fov` or `Lens::Radial([k1, k2, k3])`. Call `capture`, `normals`, `segment` or `surfaces` with the system, world pose and optional body to skip. The last two also take a slice of `camera::Label`. Use `for_each_surface` to process each `SurfacePixel` without allocating the full frame. Discard partial results if it returns `None`. Work per frame scales with pixel count times visible shape count. These CPU snapshots use collision geometry and body labels. Material textures, exposure timing and camera lag are outside this model.

### Soil contact

`await createSoilNode(source)` creates one stateful SCM node. Call `step(dt, { sinkage, normalSpeed, slipSpeed, patchArea, patchPerimeter })` to compute pressure, shear, elastic and plastic sinkage, plastic flow, yield pressure and shear displacement. Normal speed is positive outward. Use SI units and supply the entire patch convex hull area and perimeter. For the same law with automatic contact detection and force application, install a grid on the rigid system.

### Deformable soil under rigid bodies

Install one grid per rigid system. By default it is horizontal with Z up. A sliding skid leaves a permanent rut as the soil slows it down. The force includes normal stress and tangential traction. This example starts 10 mm below the original surface.

```js
const world = await createSystem(source, [0, 0, -9.81]);
const skid = world.addBody({ mass: 200, box: [0.4, 0.4, 0.1], position: [0, 0, 0.04] });
world.setInertia(skid, [300, 300, 300]);
world.setVelocity(skid, [2, 0, 0]);
world.setScm({
    origin: [-0.3, -0.3, 0], columns: 31, rows: 16, spacing: 0.04,
    soil: { cohesion: 0, frictionDegrees: 30, elastic: 8e6, damping: 3e4 },
    bodies: [skid],
});
for (let i = 0; i < 400; ++i) world.step(0.0005);
const { force, torque } = world.scmLoad(skid);
const probe = world.scmNode(8, 7);
const { hits, patches, active } = world.scmStats();
```

After 0.2 s the skid has moved about 0.295 m. The probe at (0.02, −0.02) m has unloaded. Its pressure is zero and its plastic sinkage is about 8.42 mm.

- `origin` defaults to zero and gives the XY position of node (0, 0) and the reference elevation for the grid. Columns increase along +X and rows along +Y. Both counts must be positive. Use metres and seconds.
- Soil defaults are `{ kPhi: 2e6, kC: 0, n: 1.1, cohesion: 50, frictionDegrees: 20, janosi: 0.01, elastic: 5e7, damping: 0 }`. These are the Bekker moduli and exponent, cohesion in Pa, friction angle, Janosi length in m, elastic stiffness in Pa/m and damping in Pa·s/m. Damping can give signed pressure during unloading.
- Supply unique body IDs or `{ body, mesh, material }` entries. By default SCM uses the current sphere, box, capsule, flat-ended cylinder or rigid triangle mesh. An optional `mesh` replaces it for soil contact only. Give local `vertices` as XYZ triples, zero-based `triangles` as index triples and an optional nonnegative `margin` in metres. An optional `material` requires all four fields `{ cohesion, frictionDegrees, janosi, areaRatio }`. The area fraction from 0 to 1 blends soil shear with contactable shear.
- Each node searches from 0.4 m below its previous level to 0.1 m above it. The lowest raw hit wins, with ties going to the lowest body ID. Mesh margins shift this hit down by the absolute vertical component of the normal times the margin. Primitive tests use the lower surface and may omit tangencies. All ray hits contribute to four-connected patches, including hits above the soil. The convex hull of each patch supplies the area and perimeter for the pressure calculation.
- `scmStats()` counts hit nodes, patches and nodes passing the unilateral contact test. `scmNode(column, row)` returns `level`, `plasticSinkage`, `yieldPressure`, `shearDisplacement`, `pressure`, blended `shear`, `elasticSinkage`, `plasticFlow` and the active `body` or `null`. The solver uses the previous surface height for contact speed and torque. Zero tangential speed gives zero tangential force even with accumulated shear.
- `scmLoad(id)` returns force in N and torque about the body centre in N·m, both in world axes. Fixed supports report loads too. These loads are separate from `contactLoad`. Rigid collision masks do not change SCM participation. Other loads, including Fiala tire forces, still apply independently. Avoid supporting a wheel twice.
- A failed step preserves the previous state and loads. Checkpoints include geometry and node history. The next successful step recomputes stresses, contact IDs, loads and counts. `setScm(null)` removes the grid. Installing a new grid starts with fresh history.
- Limits per grid are 262,144 nodes, 262,144 bodies, 262,144 mesh vertices, 262,144 triangles and 16,777,216 projected node tests per step. Exceeding the work limit rejects the step. The stationary grid uses a uniform soil by default. Moving domains and deformable contacting bodies remain outside its scope.

In Rust, construct `scm::Grid::new(origin, columns, rows, spacing, soil)`, call `add_body(id, mesh, material)` with optional `scm::Mesh` and `scm::Material`, then `world.set_scm(Some(grid))`. Use `world.scm()` and `world.scm_load(id)` to read committed results. Run the skid example and continue its midpoint checkpoint in native Rust from the repository root with a release Wasm build and unused output filenames.

```sh
node rust/web/scm.mjs target/wasm32-unknown-unknown/release/chrono_rs.wasm scm.bin > scm.csv
cargo run --locked --example scm -- scm.bin scm.csv
```

#### Soil bulldozing

Enable `bulldozing` to build ridges beside loaded ground. In this example an 8 N load produces 3/32 m of plastic sinkage at the center node. A flow factor of two doubles the displaced volume. Each of four neighbors rises by 3/64 m.

```js
const rutWorld = await createSystem(source);
const tool = rutWorld.addBody({ fixed: true, position: [0, 0, 0.125], box: [0.125, 0.125, 0.5] });
rutWorld.setScm({
    origin: [-0.25, -0.25, 0], columns: 3, rows: 3, spacing: 0.25,
    soil: { kPhi: 1024, n: 1, elastic: 4096 }, bodies: [tool],
    bulldozing: { flowFactor: 2, iterations: 0, propagations: 0 },
});
rutWorld.step(1 / 64);
const berm = rutWorld.scmSoilMovement(2, 1);
const erosion = rutWorld.scmBulldozing();
```

- Omit `bulldozing` to disable redistribution. Pass `{}` for Chrono's defaults of `erosionAngleDegrees: 40`, `flowFactor: 1.2`, `iterations: 3` and `propagations: 10`. Use an angle from 0 up to but excluding 90 degrees, a finite nonnegative factor, 0–16 smoothing passes and 0–262,144 extra rings of neighbors.
- Each patch distributes positive plastic flow from nodes under positive pressure evenly among its distinct unloaded four-neighbors. With zero iterations, the soil stays there. Smoothing moves one eighth of the height difference above the angle-of-repose limit per neighboring pair visit. A zero flow factor still permits smoothing.
- `scmBulldozing()` returns the settings and `erosionNodes` (boundary and propagated nodes in the last step), or `null` when disabled. On enabled grids, `scmSoilMovement(column, row)` returns the stress-free `referenceLevel` and any blocked `remainder` in metres. Sum `referenceLevel - initialLevel + remainder` over all nodes and multiply by spacing squared for the net volume added. New contacts use the adjusted reference. The original heights and normals stay fixed.
- Rust uses a finite grid and row-major sweeps for reproducible results. Heights can differ from C++ unordered sweeps. A fully loaded grid retains displaced material until space opens. Transfers consume blocked soil first and clearance releases the balance. Checkpoints retain both heights and settings. The erosion count resets on restore. Disabled grids keep their previous checkpoint layout.
- In Rust, call `grid.with_bulldozing(scm::Bulldozing::default())` before installation and check the returned `Option<Grid>`. Read `grid.bulldozing()`, `grid.soil_movement(column, row)` and `grid.erosion_node_count()`.

Compare the 40° and 3° ridges under an 18 kg stamp. Use fresh output filenames. Native Rust checks 41 Wasm samples and replays the last 200 steps from the checkpoint.

```sh
node rust/web/side-ruts.mjs target/wasm32-unknown-unknown/release/chrono_rs.wasm side-ruts.bin > side-ruts.csv
cargo run --locked --example side_ruts -- side-ruts.bin side-ruts.csv
```

#### Replay of the compiled SCMTerrain

`rust/tests/terrain_scm.{rs,mjs}` replay `src/tests/rust/terrain-scm.sh`, which steps the real `SCMTerrain` with triangle-mesh bodies whose poses and velocities are imposed before every step. The table holds 10986 rows: the force and torque on each body, the ray hit, patch and loaded node counts, every loaded node (level, total, plastic and elastic sinkage, pressure, yield pressure, shear displacement and shear stress), the level of every node that bulldozing raised, the erosion node count and, after the last step, the history of every recorded node; every other node must be untouched. The scenes press, unload, lift clear and press again a 20-sided wheel that rolls with slip; load a box with contactable data next to the wheel on a soil with Kc, n < 1 and damping, which gives two patches and elastic unloading; run the first scene on a tilted, shifted patch; and cast only below active domains: two that spin with the wheel, a narrow one on a yawed box whose slab test rejects the corners of its projected range, and one below the ray origins that rejects every node; and bulldoze without erosion iterations under a yawing box that sinks while it slides, so that raised patch boundaries are pressed later from their raised reference; slide a box, then press it straight down; and repeat the bulldozing scene with three erosion iterations. Native and Wasm agree with the C++ to 7.6 × 10⁻¹², scaled by the larger of 1 and the reference value (pressures and shears by the elastic term K·s, whose difference they are).

- The C++ hits come from the double-precision reference ray cast of the active domains (`EnableRaycastGpuReference`), the formulation that `scm::Mesh` ports: the lowest triangle crossing in the 0.5 m window, moved by the collision margin along the triangle normal. The default path through Bullet is not part of this table. Through Bullet a vertical ray meets a mesh face (e+r)/|n_z| − e·|n_z| below it (envelope e, swept-sphere radius r, unit face normal n); the reference cast puts the hit (e+r)·|n_z| below it, so the two agree only for e = 0 on a horizontal face. In the wheel scene Bullet's loaded levels lie 1.8 to 7.8 mm above those of the reference cast, which contradicts the comment in `ComputeRayCastGpuReference` that its margin correction matches Bullet. The reference cast also hits only bodies whose bounding box overlaps a box around the domains (`DiscoverRaycastCandidates`): a domain 1.5 m above the wheel gives no hit there, 20 to 40 hits per step through Bullet and in Rust. For primitives: for a sphere of radius 0.3 m with a 7.8 mm envelope pressed 2 cm deep, Bullet's hits lie 1.4 to 3.2 mm below the exact sphere that `scm::Grid` uses for primitives, growing away from the lowest point.
- The generator compiles the node records in double precision (`CH_USE_SCM_DOUBLE=ON`). The default float storage rounds every stored level, sinkage and stress to single precision; the Rust grid stores doubles.
- The C++ node keeps the soil-only shear stress; for a body with contactable data the replay checks the blended stress through the body load.
- `SCMLoader` smooths the erosion domain in place while it iterates an `unordered_set`, so with erosion iterations its result depends on the bucket order of the standard library. In the box scene with three iterations (the default) a raised node at step 25 is 0.041414 m as compiled and 0.041158 m after one `rehash(1031)` of that set, which changes only the order. Rust sweeps by row, then column. The generator compiles a copy of SCMTerrain.cpp whose sweep visits the same nodes in that order in scene 6 (it stops if the loop changes) and leaves every other scene byte for byte as compiled; scene 6 then agrees to 3 × 10⁻¹⁴, and the as-compiled order gives 0.041414 m where Rust gives 0.040822 m. Three other differences are not exercised by any scene, because no raise is clamped by a ray hit there: Rust spends the remainder first where `RemoveMaterialFromNode` also lowers the node, releases held material of unloaded nodes before raising, and smooths only into selected or hit neighbours where the C++ uses any recorded node.
- With no tangential speed the C++ normalizes a zero tangent, which `ChVector3::Normalize` sets to world +X (SCMTerrain.cpp, `T.Normalize()` in `SCMLoader::ComputeInternalForces`), so a node with shear history keeps pushing along +X: the box pressed straight down carries 220 N along +X under a 404 N normal load. Rust gives no tangential force there. `grid.set_compiled_quirks(true)` or `setScm({ compiledQuirks: true })` reproduces the compiled class; scene 5 replays it.
- Active domains (`SCMTerrain::AddActiveDomain`) limit the ray casts to the nodes below oriented boxes carried by bodies. In Rust call `grid.add_active_domain(scm::ActiveDomain { body, center, dimensions })` (center in the body reference frame, full dimensions, at most 1024 boxes) and `grid.remove_active_domains(body)`; in JavaScript pass `activeDomains: [{ body, center, dimensions }]` to `setScm`. A node is cast when it lies in the index range of the projected box and its ray, from 0.4 m below the surface along the grid normal, meets the box. Rays at cast nodes hit every selected body. Domains are saved in checkpoints. Without domains, every node below a selected body is cast; the C++ then casts below the bounding box of all collision shapes through Bullet.

#### Terrain reference frames

To work in a Y-up scene, turn the terrain −90° about X and choose gravity along −Y. Here one node supplies 8 N along +Y. Its lever arm gives −0.5 N·m about Z. The contact moves the surface from world Y = 0.2 m to 0.075 m.

```js
const bed = await createSystem(source, [0, -9.81, 0]);
const stamp = bed.addBody({ mass: 1, position: [0.0625, 0.325, 0.3], box: [0.2, 0.5, 0.2] });
const q = Math.SQRT1_2;
bed.setScm({
    referenceFrame: { position: [0, 0.2, 0.3], rotation: [q, -q, 0, 0] },
    origin: [-0.25, -0.25, 0], columns: 3, rows: 3, spacing: 0.25,
    soil: { kPhi: 1024, n: 1, elastic: 4096 }, bodies: [stamp],
});
bed.step(0.001);
const soilPoint = bed.scmWorldSurface(1, 1);
const soilWrench = bed.scmLoad(stamp);
```

- `referenceFrame` maps the grid into the world. Position defaults to [0, 0, 0] m. Rotation defaults to [1, 0, 0, 0] in WXYZ order. Use a finite position and a unit quaternion within 10⁻¹⁰. `scmReferenceFrame()` returns both fields. Gravity and body states stay in world coordinates.
- Each ray runs along local +Z. Grid origin, mesh center, sampled heights, levels, column and row directions, `scmSample(x, y)` and `scmSurface(column, row)` all use terrain coordinates. `scmWorldSurface(column, row)` returns world vectors `position`, `normal`, `initialPosition` and `initialNormal`. Terrain placement is independent of a body's own mesh pose.
- In Rust, call `grid.with_reference_frame(frame)` before installing the grid. This consumes the grid and returns `Option<Grid>`. Changing the placement of a cloned grid retains deformation and clears its previous load diagnostics. Read `grid.reference_frame()` and `grid.world_surface(column, row)` to inspect the placement.
- The grid stays fixed during a step. An identity frame keeps the original checkpoint bytes. A nonidentity frame adds 68 bytes and requires a reader with frame support.

Run the Y-up example with unused filenames. A square 18 kg stamp compresses nine nodes. The native example checks the midpoint restart and all 41 samples of the Wasm trace.

```sh
node rust/web/y-up.mjs target/wasm32-unknown-unknown/release/chrono_rs.wasm y-up.bin > y-up.csv
cargo run --locked --example y_up -- y-up.bin y-up.csv
```

#### Soil properties by location

A single patch can span several soil types. In this example the lower two rows each support 12 N and the upper row supports 3 N. All nine nodes belong to one patch. The unequal pressures produce a total force of [0, 0, 27] N and a torque of [−1.125, 0, 0] N·m about the plate center.

```js
const dirt = await createSystem(source);
const soilPlate = dirt.addBody({ fixed: true, box: [0.375, 0.375, 0.125] });
dirt.setScm({
    origin: [-0.125, -0.125, 0], columns: 3, rows: 3, spacing: 0.125,
    bodies: [soilPlate],
    soilMap: {
        soils: [{ kPhi: 4096, n: 1 }, { kPhi: 1024, n: 1 }],
        indices: [0, 0, 0, 0, 0, 0, 1, 1, 1],
    },
});
dirt.step(0.001);
const soilLoad = dirt.scmLoad(soilPlate);
const softSoil = dirt.scmSoil(1, 2);
const soilPatches = dirt.scmStats().patches;
```

Use `soilMap` on a flat, height-array, image or triangle-mesh grid. Supply a table of 1 to 262,144 `soils` and one zero-based index per node. The first row is at the lowest Y, and X increases fastest. Each record uses the same fields and defaults as `soil`. Omitted fields use the library defaults independently of the grid's base soil. The solver uses the entire connected patch to compute its width, then applies each node's soil law and any body material blend. As on a uniform grid, the elastic stiffness used by the solver is at least `kPhi`.

- Read the configured coefficients with `scmSoil(column, row)`. For a grid derived from a mesh, use `scmGrid()` to get the actual dimensions before assigning a map.
- Call `setScmSoilMap({ soils, indices })` between steps to change the map. Pass `null` to restore the base `soil`. These calls retain deformation, yield pressure, shear history and the last step's loads. Invalid maps leave the grid untouched. Installing a new grid with `setScm` resets the history.
- Maps sample the terrain nodes. Chrono's general callback can also depend on the exact contact point and simulation state. Update the table between steps for changing conditions. The Rust and Wasm solvers make no host callback during a step.
- In Rust, pass the result of `scm::SoilMap::new(soils, indices)` after checking for invalid input. Use `grid.set_soil_map(Some(map))` before installation or `world.set_scm_soil_map(Some(map))` afterward. Read `grid.soil_at(column, row)`. Pass `None` to clear the map.
- Checkpoints include the table, indices and base soil. Older binaries reject checkpoints that contain a soil map. Uniform grids retain their existing format.

The split-soil example uses both parameter sets from Chrono's rigid-tire demo. A prismatic guide holds a 500 kg skid at 2 mm penetration as it moves toward negative Y. Halfway through the run, the contact patch straddles the boundary. The vertical reaction is about 2,246 N and the moment about X is −122.63 N·m. Use fresh output names to compare the Wasm run and its midpoint checkpoint against native Rust.

```sh
node rust/web/split-soil.mjs target/wasm32-unknown-unknown/release/chrono_rs.wasm split-soil.bin > split-soil.csv
cargo run --locked --example split_soil -- split-soil.bin split-soil.csv
```

#### Triangle meshes as terrain

Use `terrainMesh` to initialize the soil from a Z-up triangle surface. A body's `mesh` describes its moving contact geometry. Both can be used in the same system. Here a fixed shoe presses into a ramp defined by an OBJ quad. Import `parseObj` and `createSystem` from `chrono.mjs`.

```js
const track = await parseObj(source, `
v 0 0 0
v 1 0 0.25
v 1 1 0.25
v 0 1 0
f 1 2 3 4`);
const field = await createSystem(source);
const shoe = field.addBody({ fixed: true, position: [0, 0, 0.125], box: [0.125, 0.125, 0.125] });
field.setScm({
    spacing: 0.25, terrainMesh: track,
    soil: { kPhi: 1088, n: 1 }, bodies: [shoe],
});
const layout = field.scmGrid();
field.step(0.001);
const footprint = field.scmSample(0, 0);
const shoeForce = field.scmLoad(shoe).force;
```

The 3 × 3 grid starts at [−0.25, −0.25, 0]. Its center starts at Z = 0.125 m and sinks to 0.0625 m. The force on the shoe is [−1, 0, 4] N. Use `scmGrid()` on any installed grid for its `origin`, `columns`, `rows` and actual `spacing`.

- Supply flat XYZ `positions` and zero-based triangle `indices` as returned by `parseObj`, or use arrays of triples named `vertices` and `triangles`. Set `terrainMesh.center` to the terrain-local midpoint and reference Z (default [0, 0, 0]). Omit `origin`, `columns`, `rows`, `heights` and `heightMap`.
- Chrono insets each edge of the XY vertex bounds by one requested spacing. Both remaining extents must be positive. Divide each half extent by the requested spacing and round up to get the number of intervals on either side of the center. Square cells fit the remaining X extent exactly, so the Y extent can change.
- The initial terrain-local height follows Chrono's mesh convention, `center.z + minZ + interpolatedZ`, where `minZ` includes all vertices. Set `center[2] = -minZ` to keep the original vertex heights. Gaps use `terrainMesh.baseHeight` (default −1000 m) in place of `interpolatedZ`. This sets a soil level even in holes. Vertical faces are skipped and the last covering triangle wins. A tolerance of eight times machine epsilon on barycentric weights reduces cracks along shared edges. An edge node can therefore fall on a later face or fill a gap that the strict C++ test leaves open.
- Initialization rejects an empty projection, more than 262,144 vertices, triangles or nodes, or over 16,777,216 node visits across projected triangle bounds. Checkpoints store the sampled grid and soil history. The source mesh is unnecessary for restart.

In Rust, parse the OBJ with `surface::TriangleMesh::from_obj(text)` and call `scm::Grid::from_mesh(center, spacing, soil, &mesh, base_height)`. Use `origin()`, `dimensions()` and `spacing()` to inspect the result.

The paired example drives a 150 kg skid up a 1-in-16 ramp onto a plateau. Resume the Wasm checkpoint in Rust and compare all 41 samples. The unloaded ramp probe retains about 14.49 mm of plastic sinkage.

```sh
node rust/web/terrain-mesh.mjs target/wasm32-unknown-unknown/release/chrono_rs.wasm terrain-mesh.bin > terrain-mesh.csv
cargo run --locked --example terrain_mesh -- terrain-mesh.bin terrain-mesh.csv
```

#### Height maps and inclined soil contact

A height map sets the initial surface above or below the grid's reference plane. In this example a fixed pad presses into a hillside that rises 0.25 m per metre along Y. The center node supports the entire load.

```js
const slope = await createSystem(source);
const pad = slope.addBody({ fixed: true, position: [0, 0, 0.5], box: [0.125, 0.125, 0.125] });
slope.setScm({
    origin: [-0.25, -0.25, 0.5], columns: 3, rows: 3, spacing: 0.25,
    heightMap: { width: 2, height: 2, pixels: [255, 255, 0, 0], min: -0.0625, max: 0.0625 },
    soil: { kPhi: 1088, n: 1 }, bodies: [pad],
});
slope.step(0.001);
const ground = slope.scmSample(0, 0);
const padForce = slope.scmLoad(pad).force;
```

The height at the center drops from 0.5 m to 0.4375 m. The surface pushes the pad downhill and upward with `padForce` equal to `[0, -1, 4]` N. The vertical penetration is 0.0625 m. Its projection onto the initial normal determines sinkage for the soil law.

Choose one of these inputs to `setScm`. Omit both to start flat.

- `heights` supplies one finite offset in metres per node, relative to `origin[2]`. Use an array or a numeric typed array of length `columns * rows`. Start at the lowest Y row and advance X first, so node (column, row) uses index `row * columns + column`.
- `heightMap` accepts a single-channel grayscale image in `pixels` as an array of integers from 0 to 255, a `Uint8Array` or a `Uint8ClampedArray`. Start at the **top left**. Zero maps to `min` and 255 maps to `max`, both offsets in metres. Rust flips the Y direction and resamples the whole image by bilinear interpolation. Each axis of both the image and grid needs at least two samples. The image limit is 16,777,216 pixels.

Use `scmSurface(column, row)` for an exact node or `scmSample(x, y)` for the nearest node inside the rectangle spanned by the grid. Halfway points select the higher index. Both return `column`, `row`, `initialLevel`, `level`, `initialNormal` and `normal`. Levels are terrain-local Z coordinates. Invalid indices or points outside the grid raise `RangeError`.

`scmTerrainQuery(location)` answers the SCMTerrain queries `GetHeight`, `GetNormal`, `GetInitHeight`, `GetInitNormal` and `GetPoint` below a world location, as `{ height, normal, initialHeight, initialNormal, point }` in world coordinates (native `Grid::terrain_query`). Like SCMLoader it uses the nearest node (halfway points round away from the frame origin) and, beyond the grid, the undeformed level of the nearest edge node, also for each neighbour of a normal. The compiled `GetPoint` takes the world height as the terrain-frame Z and leaves the surface of a raised or tilted grid; the `compiledQuirks` option of `setScm` (native `Grid::set_compiled_quirks`) reproduces it for every query of the grid. Native `Grid::centered` and `Grid::centered_height_map` build the lattice of `SCMLoader::Initialize`: 2 nx + 1 by 2 ny + 1 nodes centred on the reference frame, with nx = ceil(sizeX / 2 / delta) and spacing sizeX / (2 nx) along both axes. `terrain_scm_geometry.rs` and `.mjs` replay 340 queries of the compiled class within 1.8e-15 of its double node storage: a bump64.bmp height map and a flat patch in a raised, yawed and rolled frame, 47 queries beyond the edge, and 40 queries exactly halfway between nodes, which round away from the frame origin as `std::round` does. The `.mjs` also presses a plate into a sloped grid and compares the current and initial fields with `scmWorldSurface`.

Mapped grids estimate normals from east, west, north and south levels. A missing neighbor uses the initial height of the closest boundary node. The current normal follows ruts. The contact law uses the original normal for sinkage, normal velocity and the slip plane, and the previous surface level for velocity and torque. The force uses the projected cell area. With zero tangential speed the soil retains shear history and applies no tangential force. Grids created without elevation data always report a vertical normal.

In Rust use `Grid::from_heights` with a slice of offsets or `Grid::from_height_map` with `scm::HeightMap`. The methods `Grid::surface` and `Grid::sample` return `Option<scm::Surface>`. Checkpoints preserve the resampled initial heights and deformation history. Flat checkpoints retain their existing format. Wasm modules from before height map support cannot read mapped checkpoints.

Run the hillside example from the source root. It follows a 200 kg skid on a slope that rises 5 m over a horizontal run of 12 m. Native Rust also resumes the Wasm checkpoint at 0.2 s. By 0.4 s the skid has traveled about 0.198 m along −Y. At the unloaded probe, the soil retains about 8.42 mm of plastic sinkage.

```sh
node rust/web/hillside.mjs target/wasm32-unknown-unknown/release/chrono_rs.wasm hillside.bin > hillside.csv
cargo run --locked --example hillside -- hillside.bin hillside.csv
```

### Vehicle and sensor calculations

The following methods on a system return measurements or force estimates. They do not automatically apply loads.

- `toGps(position, reference)` and `fromGps(gps, reference)` convert between local metres and longitude, latitude in degrees and altitude in metres. Use a nearby reference away from the poles. `await gpsUtils(source)` gives all six ChGPSUtils conversions (`cartesianToGps`, `gpsToCartesian`, `cartesianToEnu`, `enuToCartesian`, `enuToGps`, `gpsToEnu`), compared with the compiled functions in `rust/tests/gps_utils.rs` and `.mjs`; `gpsToCartesian` takes the short longitude difference across the antimeridian, where the C++ subtracts the raw longitudes.
- `imu(id, acceleration, angularAcceleration, offset)` takes world accelerations and an optional body-local offset. Omit either acceleration to use its stored body value. For example, `imu(id)` samples the center after stepping. The gyroscope reads local rad/s. The accelerometer follows Chrono's convention of subtracting body-rotated gravity from world point acceleration.
- `tireContact(depth, velocity, omega, mu)` returns HMMWV Fiala tire force and moment in contact coordinates. Supply penetration in metres, contact-frame velocity in m/s, angular speed in rad/s and road friction.
- `drive(engine, cvt, shaftSpeed, throttle, mode)` computes instantaneous motor speed, motor torque, shaft torque and ratio. Supply engine limits `maxTorque`, `maxPower`, `maxSpeed` in N·m, W and rad/s. Supply CVT fields `speedStart`, `ratioStart`, `speedEnd`, `ratioEnd` and `efficiency`. Speeds are in rad/s. Modes are "forward", "neutral" and "reverse".

Run `node test.mjs chrono_rs.wasm` from the unpacked binary distribution to verify the module.

## Rust users

In a separate Cargo project next to a checkout named `chrono_rs`, add the following dependency to `Cargo.toml`. Adjust the path for the directory where you unpacked the source. Keep the adjacent `data` directory in place for the files embedded at compile time.

```toml
[dependencies]
chrono_rs = { path = "../chrono_rs/rust" }
```

For a first simulation, put this in `src/main.rs` and run `cargo run`.

```rust
use chrono_rs::{math::Vec3, physics::{Body, System}};
fn main() -> Result<(), chrono_rs::physics::Error> {
    let mut system = System::new(-Vec3::Y * 9.81);
    let id = system.add_body(Body::new(2.0, Vec3::ZERO)?);
    system.step(0.001)?;
    println!("{:?}", system.body(id).unwrap().position);
    Ok(())
}
```

## Coverage

| C++ area | Rust implementation | Current limits |
| --- | --- | --- |
| core, functions | Vectors, quaternions, [frames, tensors and sampling](#frames-tensors-and-random-samples), [function composition](#composing-motion-functions), [motion profiles and paths](#motion-profiles-and-paths), [splines, rotations and quadrature](#core-numerics) | Double precision. Polynomial jerk defaults to the analytic formula. Compatibility mode uses forward differences. |
| chrono_models/robot | [Industrial robots](#industrial-robots), joint and tool trajectories, kinematics, gravity loads | Prescribed configurations. Transient motor loads, CAD models and controllers remain open. |
| input_output, serialization | [ASCII component checkpoints](#curves-elements-and-component-state) and [JSON motor archives](#json-motor-archives) | ASCII covers ordered bodies and shafts without joints. JSON supports centered flywheels with shared angle and speed commands. Live checkpoints preserve shared commands and accumulated turns. |
| geometry, collision | Primitive properties and queries, planar cams, spline curves and rational surface patches, two-sided triangle surfaces against all four primitives | Linear penalty, smooth Hooke, Hertz, Plain Coulomb or non-smooth impulses with Coulomb friction. Mesh pairs use swept, oriented triangles and discrete contact tests. Dense overlaps may require quadratic storage. |
| particlefactory | Seeded emission, count and mass reservoirs, box and plane detectors, removal | Spheres, boxes, capsules and cylinders from fixed or moving sources. Up to 2,048 active particles. |
| physics | Persistent loads, compliant bushings, rigid bodies, composite inertia, spring dampers, guides, distances, spherical joints, hinges, welds, sliding and compound joints, speed motors, gears and rack-and-pinion drives | Standalone rigid bodies use diagonal local inertia. Coupled mesh bodies support full tensors. Guides leave rotation free. Constraints use a linearized velocity solve, so large steps can cause drift. |
| hydraulics | Two- and three-volume actuators, directional valve, throttle and cylinder end stops | Prescribed motion, one translating load or two rigid-body anchors. Explicit coupling requires small steps. |
| gpu, multicore_math | [Double-precision Mat33 batches](#batched-33-matrices), serial and threaded CPU execution, [rectangular products on native and browser GPUs](gpu/README.md) | No multicore dynamics solver. Its GPU operations are limited to the rectangular products. |
| solver | Projected SOR, projected Jacobi, APGD, Coulomb contact, projected Barzilai–Borwein, MINRES, restarted GMRES, BiCGSTAB, real and complex sparse LU, sparse QR, reusable sparsity patterns | Rigid solvers use diagonal inverse mass. MINRES requires a symmetric matrix. |
| timestepper | Explicit integrators and implicit Newmark and HHT for linear structures, cubic spring networks, 3D trusses and corotational solids | Standalone rigid bodies use semi-implicit Euler. XYZ meshes can use linearized implicit Euler with node, face or rigid-body links. |
| fea, XYZ contact | [Smooth contact](#smooth-contact-between-deforming-triangles) and projected contact on swept triangles | The smooth solver accepts one material pair per step. No multi-step slip history. |
| fea, linear | Bars, four- and ten-node solids, static and dynamic beams, layered triangular shells, thermal conduction and sparse assembly | New diagonal-preconditioned conjugate gradient solver for positive definite systems. Shell dynamics are explicit. |
| modal | Natural frequencies, mode shapes, harmonic response, modal superposition and Craig–Bampton assemblies | Dense models allow 256 coordinates per component and assembly. Sparse harmonic analysis accepts up to 50,000 in Wasm subject to fill-in. No floating reference frames or nonlinear static correction. |
| chrono_fsi | Weakly compressible SPH, periodic and open axes, four kernels, two pressure laws, laminar and unilateral artificial viscosity, adaptive explicit steps, Euler, midpoint RK2 and symplectic integration, consistent gradients and Laplacians, δ-SPH density diffusion, Shepard filtering, density summation, particle diagnostics and box queries, XSPH, PPST and diffusion shifting | CPU fluid solver with Adami boundaries and separate rigid-body or shell coupling. No implicit SPH or granular continuum solver. |
| chrono_peridynamics | Bond-based brittle fracture, axial springs, state-based linear elasticity, experimental liquid, particle clouds and contact | One homogeneous material and horizon. Implicit steps require the micro-brittle material. |
| chrono_dem | Equal spheres with material or coefficient contacts, friction history, Schwartz rolling resistance, cohesion and wall adhesion in Rust, Wasm, browser WebGPU and [native GPUs](gpu/README.md) | Four integration methods, fixed grains, six box walls and up to 64 planes, Z cylinders, Z cones, fixed or dynamic boundary spheres and prescribed meshes in total. Meshes share a 4,096-triangle limit. Twisting resistance remains unsupported. |
| chrono_vehicle | Two to four axles on a rigid chassis, shared or independent steering, articulated two-axle vehicles from manifests, shaft, simple and XWD drivelines, solid three-link truck axles, MTV walking beams with a torsion-connected rear chassis, SAE leaf springs, generic suspension assemblies, the partial PRIMAXX model, full and reduced 3D HMMWV, rigid chassis and connectors, four-wheel planar dynamics, drivers, road queries, SCM soil nodes, bulldozing, spatial soil maps, terrain meshes, height maps and oriented deformable grids with rigid body coupling, engine and transmission models, wheeled and tracked shaft drivelines, brakes, rigid suspensions, pinned axles, leaf springs, push pipes, Panhard rods and Watt linkages, dual wheels, single wishbones, rigid-arm and reduced double wishbones, MacPherson struts, multi-link, three-link and semi-trailing arms, anti-roll bars, rack, rotary and Pitman steering, spindle-mounted wheels and Fiala tires | The planar model uses a forward CVT and optional linearized suspension. Shaft assemblies run in the separate coupled solver. Tie rod bushings and Fiala tire coupling to deformable soil remain external. |
| chrono_parsers | Adams and OpenSim rigid mechanisms with the limits described above. URDF link trees, forward kinematics, geometric Jacobians, composite inertia, fixed and floating-base dynamics | URDF uses a single rooted tree, fixed and single-axis joints. Primitive and mesh vertex contact with a horizontal plane. Self-collision supports primitive pairs and attached meshes against primitives. |
| chrono_sensor | GPS, IMU, magnetometer, tachometer, Multi-return CPU LiDAR with noisy XYZI export, radar with point clustering, diffuse color, depth, normal and segmentation cameras, portable image filters, noise and sampling delay | Collision geometry only. No scan motion distortion or full OptiX renderer. |

JavaScript exposes the simulation operations listed above. Rust callers can also use the individual numerical modules. The inclined slider test adapts the setup in `src/tests/unit_tests/physics/utest_CH_prismatic_spring.cpp` and checks an independent scalar equation. The test suite does not establish full numerical equivalence with C++.

Other core APIs and finite elements, full vehicle and sensor systems, the original visualization backends, CUDA backends and existing language bindings still use C++. Keep using the original build for those features.

## Additional rigid and sparse operations

`world.stateSolveA`, `world.stateSolve` and `world.stateSolveCorrection`
apply the unconstrained principal-axis mass equations. See the
[solve replay](tests/system_solve.mjs) for scatter controls.
`world.stepExplicit(dt, type, options)` uses the same six methods as
the [explicit replay](tests/system_explicit.mjs) for free rigid bodies.

For linearized hydraulic steps the optional second argument
`"sparse-qr"` to `world.stepLinearizedHydraulics` selects full ordered
sparse QR. Up to 128 rows are supported. Use
`await solveOrderedQr(module, {entries, rhs})` to solve a supplied real
system. See the [matrix replay](tests/hydraulic_qr.mjs) and
[crane comparison](tests/hydraulic_crane.mjs) for the distinction
between a single solve and accumulated pressure differences.

### Capturing hydraulic joint frames

Call `world.hydraulicMarkers(frames)` at the initial pose, in joint
insertion order. Retain the result beside any checkpoint and pass it
to `world.stepMarkerHydraulics(dt, markers)` on each step.
`world.accumulateFrameForce(body, slot, localForce, localPoint)`
uses the matching local-frame rotation convention. The marker solver
supports spherical and direct revolute joints, mounted actuators and
body loads with up to 128 unknowns and 48 independent constraint rows.
See [hydraulic_crane.mjs](tests/hydraulic_crane.mjs) for setup and
the 45-degree axis recovery case.

### Coupled hydraulic inputs and driven tracks

`world.stepCommandedHydraulics(dt, markers, inputs)` accepts numbers
or functions of time in actuator order. Use `world.hydraulicWrench(id)`
to sample endpoints, force and moment arms. See the
[two-cylinder replay](tests/hydraulic_arm.mjs) and the
[projected rigid-body example](tests/distance_projected.mjs).

For the planar tracked rig, create an M113 pair with
`{suspension:true}` and call `pair.stepDriven(dt, controls, gravity, loads)`.
The [track replay](tests/track_pair.mjs) demonstrates per-shoe forces,
steering, brake torque and chassis feedback.

For engine and shift control, create the pair with `{powertrain:true}`.
Call `pair.stepPowered(dt, {throttle, steering, braking, lock, mode}, gravity, loads)`.
The mode is `"forward"`, `"neutral"` or `"reverse"`. The first two steps
apply zero drive torque. After `pair.disconnectBds()`, read
`pair.state().bds.transmittedTorques` for current transmission output.
The reported `sprocketTorques` holds the last reading.

### Slider stops, distance links and moving archives

Use `world.setPrismaticLimits(id, {min, max})` to set stops in metres
from the initial slide pose. Either bound can be omitted. Pass `null`
to remove both. Query `prismaticTravel(id)` for signed travel and
`prismaticViolation(id)` for signed excess. The rigid solver supports
shaft coupling. The [guide example](tests/joint_prismatic_limits.mjs)
also covers checkpoints. Limited sliders need a reader supporting tag 10.

Use `world.descriptor()` to transfer active degrees of freedom and
distance rows, as in the [descriptor replay](tests/distance_descriptor.mjs).
[Standalone distance links](tests/distance_archive.mjs) use external body
IDs. Keep the ID map alongside the link JSON. For imported systems with
no constraint links or only spherical constraints, PSOR accepts initial
linear velocity and quaternion rates tangent to the stored rotation.
See [floating assemblies](tests/archive_free.mjs).

### Link forces, linear motors and mesh loads

`createLinkForce` follows `ChLinkForce`. A term returns
`F * Fmod(t) - K * Kmod(x) * x - R * Rmod(x) * x_dt` for a coordinate `x`.
An inactive term returns zero. `createLinkLimit` follows `ChLinkLimit`.
It holds the bounds, the cushions and the penalty law. The setters keep
the C++ order rules: `set("max", v)` can move the minimum and the cushions.
`evaluate(x, xDt, polar)` returns the violation, the cushion force and
the conical limit terms. Like C++, the cushion force ignores the active flag.
A modulation is `{kind: "constant" | "ramp" | "sine" | "sineStep", ...}`.
The [sampled replay](tests/link_force.mjs) covers 180 force samples and 1,656 limit samples.

Add the terms to a prismatic joint with `world.addSlideLoad(joint)` and the
`setSlideForce`, `setSlideLimit` and modulation setters. In Rust, use
`System::add_slide_load(joint, LinkForce, LinkLimit)`. The load acts at the
slider marker with equal and opposite forces, as `ChLinkLockPrismatic`
does with `ForceZ` and `LimitZ`. Hard stops stay with
`setPrismaticLimits`. The [Rust transient replay](tests/link_force_prismatic.rs)
covers four scenes with a fixed and a moving guide.

`world.addLinearMotorForce(guide, slider, point, axis, law)` follows
`ChLinkMotorLinearForce`. `world.addLinearPositionMotor(a, b, point, axis, law)`
follows `ChLinkMotorLinearPosition` with a free guide. Both need a separate
prismatic joint for the guide, as the speed-motor fixtures do. The
position motor tracks `law(t)` metres and fixes the offset into the law.
The [motor replay](tests/motor_linear.rs) covers four scenes.
Speed, torque and angle motors already exist as `Drive::rotation`,
`Drive::linear_tracked` and the archive motors; see the audits.

`world.addBodyMesh(body, vertices, triangles)` follows `ChLoadBodyMesh`.
`bodyMeshState(id)` returns vertex positions and velocities in world axes.
`setBodyMeshForces(id, forces, indices)` replaces the force set. The
[mesh replay](tests/body_mesh_load.rs) covers 24 steps with a changing set.
These loads use checkpoint section `LL01`.

### Linear actuator

`world.addLinActuator(a, b, pointA, pointB, law, offset)` follows `ChLinkLockLinActuator`. Marker 1 is
a point of body A and marker 2 a point of body B. The distance between the markers follows
`law(t) + offset` metres, where the law is `{kind: "constant" | "ramp" | "sine", ...}` and `t`
is the time at the start of the step. The default C++ offset is 0.1 m. The row is a rod
whose end speed is `law'(t)`. Only C/dt is clamped at the recovery speed. In Rust, use
`Joint::lin_actuator`. `world.linkMultipliers` and `world.linkReactions` return the multiplier
and the world loads, as for the revolute-translational joint. The [replay](tests/joint_lin_actuator.rs)
covers three scenes. C++ refuses a checkpoint of this link; Rust restarts exactly because
the marker orientation does not enter the row.

### Trajectory and point-on-spline links

`world.addTrajectory(a, b, localA, line, law, modulo)` follows `ChLinkLockTrajectory`. Marker 1 is a point of
body A in A's axes. Marker 2 is body B's frame. `line` is two points in B's axes (`ChLineSegment`), and `law`
gives the parameter `s(t)`. C++ does not clamp `s`. With `modulo` it reduces `s` by one with `fmod`
first. The rate of the line point is the central difference of C++ over 2e-4 s. In Rust, use `Joint::trajectory`.
`world.addPointSpline(a, b, point, line, tolerance)` follows `ChLinkLockPointSpline`. Marker 1 is a world
point on A. Marker 2 sits on the nearest point of the line, with X along the finite-difference tangent,
and two rows hold marker 1 on the line (`Joint::point_spline`). The nearest-point search, the tangent
and the axis choice copy `ChLine` and `ChVector3::GetDirectionAxesAsX`. Only a segment line is stored:
`Joint` is `Copy`, so Bezier and path lines need a separate table (open). The
[replay](tests/joint_marker_lines.rs) covers six scenes and the multipliers and loads of both links.

### Imposed motion link

`world.addMotionImposed(a, b, frameA, frameB, position, angles, sequence)` follows `ChLinkMotionImposed`. Each frame
is a world pose `{position, rotation}` on its body. A moving frame M rides on frame B with the position laws
`position` (three of constant, ramp or sine, metres in frame B axes) and the angle laws `angles` (radians, in the
sequence `"cardan-xyz"` (the C++ default), `"cardan-zxy"`, `"cardan-zyx"` or `"euler-zxz"`). Six rows hold frame A on
M: three position rows and three rows on the vector part of the relative quaternion, with the C++ Jacobians. The
laws and their rates are taken at the start time of the step, as C++ does (`Joint::motion_imposed`). The position
and rotation functions of the C++ link are open types, so only the scalar-law forms are exposed. The
[replay](tests/joint_motion_imposed.rs) uses the shared helper `tests/common/link_replay.rs`.

### Clearance link

`world.addClearance(a, b, pin, hole, clearance)` follows `ChLinkLockClearance`: a pin of body A in a hole of body B.
Each frame is a world pose `{position, rotation}` with Z along the axis. `clearance` is the difference of the two radii
in metres. Two rows hold the axes parallel. One limit row keeps the pin center inside the clearance circle, with its
normal from the hole center to the pin center at the start of each step. The pin is free to turn and free along the axis.
`world.linkMultipliers` returns the two axis moments and the normal force of the wall. In Rust, use `Joint::clearance`.

The wall has no friction and no rebound. C++ stores both coefficients, but no code applies them, and the reference
generator measures a change of zero for each. With the pin at the hole center, C++ makes marker 2 from world X. That
marker is not a rotation unless the hole axis is perpendicular to world X, and then the pin leaves the hole: with the
axis along world X, the reference generator measures 0.63 m for a clearance of 0.05 m. Rust uses the part of world X that is
perpendicular to the axis, so a centered start works in every direction. C++ also stores the hole again at every update,
so rounding moves it in body B. Rust stores the hole once. The [replay](tests/joint_clearance.rs) covers three scenes. Its
header gives the tolerance of the three impact rows and the measured reason.

### Driveline motors

`system.addRotationDriveline(a, b, frameA, frameB, {spindle, inertia})` follows `ChLinkMotorRotationDriveline`, and
`system.addLinearDriveline(a, b, frameA, frameB, {guide, direction, inertia})` follows `ChLinkMotorLinearDriveline`. The
motor has no law of its own. Its effort comes from the shafts, gears and loads that you connect to its inner shafts. Each
call returns `{joint, shafts, couplings}` and adds to a system of `createShaftCoupledSystem`:

- The rotation motor turns A about Z of `frameB`. Shaft 1 follows A and shaft 2 follows B.
- The linear motor moves A along Z of `frameB`. Its shafts are the linear shaft 1 on A, the linear shaft 2 on B (masses in
  kg, positions in m), and the rotational shaft 2 on B about `direction` in `frameB`.
- `spindle` is `"revolute"`, `"cylindrical"`, `"oldham"` or `"free"`. `guide` is `"prismatic"`, `"spherical"` or `"free"`.

The axis of every inner shaft follows `frameB` at each step. The motor angle or position follows the inner shafts, and the
recovery speed limits the correction of a start error. `system.reaction(coupling)` is the load on the inner shaft. The C++
getters have the opposite sign. As in C++, the linear motor pulls the position of both shafts on B to zero, so their
positions do not follow a guide that moves. The motor angle takes the turn nearest to the shafts. C++ counts turns, and the
two agree while the error is below half a turn. In Rust, use `Couplings::add_rotation_driveline` and
`Couplings::add_linear_driveline`. The [replay](tests/motor_driveline.rs) covers three scenes per motor.

### Pulley link

`world.addPulley(a, b, {pointA, axisA, pointB, axisB, radiusA, radiusB})` follows `ChLinkLockPulley` for an
open belt. Each shaft is a world point and axis. The row sets the speeds of the two upper belt tangent points
along the belt equal, and it places the tangent points again from the body poses at every step. C++ never
holds the belt length: `ChLinkLockLock::UpdateTime` resets `deltaC.pos` to zero after `ChLinkLockPulley::Update`
sets it, so the compiled link pulls the tangent points together at the recovery speed. The Rust link holds the
length, as documented. The [replay](tests/joint_lock_pulley.rs) compares it with a C++ link that restores
the length in `UpdateTime`. A step fails when the shafts are closer than the radius difference. The enforce-phase
option is not supported (`Joint::pulley`).

### Rotation speed motor

`world.addRotationSpeedMotor(rotor, stator, frame, {speed, offset})` follows `ChLinkMotorRotationSpeed` with its
default angle drift avoidance (`Joint::rotation_speed` in Rust). The frame is a world pose with Z along the axis. The
motor holds the mate rows and three rotation rows on a frame that turns back by the integrated angle plus the offset,
so the rotor is held at the angle that the speed integrates and a drift is removed at the recovery speed (0.6 rad/s by
default). `setRotationSpeed(motor, speed)` changes the speed from the next step and `rotationSpeedRate(motor)` is
`GetMotorAngleDt`. The [replay](tests/motor_rotation_speed.rs) covers a fixed and a free stator, an offset at the clamp
and a speed reversal; the Little_Hexy copter uses the same joint. Drift avoidance off is not ported.

The option `spindle` (`Joint::rotation_speed_spindle` with `coupled::Spindle` in Rust) is the `SetSpindleConstraint`
of the motor: `"revolute"` (default) holds x, y, z, rx and ry, `"cylindrical"` frees the translation along Z,
`"oldham"` keeps only rx and ry, and `"free"` only the motor row. The [replay](tests/motor_rotation_spindle.rs) steps a
rotor with an initial motion in every freedom on each spindle against the compiled motor (largest error 2.7e-13, motor
torque 7e-11 relative). The MBS YAML builder and the centered path of the archive importer build their speed motors
with this joint.

`rotationSpeedTorque(motor)` (`Joint::rotation_speed_torque` and `Joint::rotation_speed_reaction` in Rust) is
`GetMotorTorque`, the torque in N·m on the rotor about the Z axis of frame 2, with `GetReaction2` (force in N and torque
in N·m, in the axes of frame 2). As in the compiled C++, whose timestepper updates the link at the new state before it
stores the reactions, the matrix P of the rotation rows and the lever between the frames are those of the state after
the step. The [replay](tests/motor_rotation_torque.rs) agrees with the C++ table to 7.7e-11 relative.

### Gear link

`world.addLockGear(a, b, {shaftA, shaftB, ratio, pressureAngle, helixAngle, epicyclic, enforcePhase, phase,
automaticPhase})` follows `ChLinkLockGear` (`Joint::lock_gear` in Rust). Each shaft is a world pose
with Z along the shaft. One row holds the tangential speeds of the two pitch circles equal at the contact point, so
`w2 = -ratio w1` (`+ratio w1` with internal teeth); crossed shafts make bevel gears. As in the C++, the markers are
placed again at the end of each step and stay rigid on their bodies in between: the update counts the total rotations,
sets the radii from the shaft distance, turns the marker axes by the helix angle and by the pressure angle on the flank
that the reaction of the step before loaded, rotates marker 1 to restore the phase (by at most 45 degrees per update),
and moves shaft 1 along its axis onto the plane of the contact point. `world.gearReport(gear)` returns the rotations,
radii, markers, marker axis and shaft 1 of the last update. Bevel gears settle after one shift when their shaft axes
point away from the common apex; with both axes toward the apex the radii are negative and shaft 1 moves back and
forth at every step, in the C++ as here. An internal gear of ratio one has no radius and is rejected. The compliant
teeth are not ported. The [replay](tests/joint_lock_gear.rs) covers ten scenes of 80 steps.

### Revolute-translational joint

`world.addRevoluteTranslational(a, b, {pivot, axis, point, directionX, directionY, distance})`
follows `ChLinkRevoluteTranslational`. The pivot and the axis belong to body A. The point and the two
guide directions belong to body B. Four rows keep the guide directions perpendicular to the axis, the
point in the plane of the pivot, and the connector at `distance` metres. Omit `distance` to keep the
initial separation. In Rust, use `Joint::revolute_translational` (one frame) or
`Joint::revolute_translational_at` (world points and directions).
Each row clamps C/dt at the system recovery speed, 0.6 m/s unless set.
C++ returns zero from `GetReaction1` and `GetReaction2`, because the
reaction code is a TODO. `world.linkMultipliers(joint)` returns the four multipliers, divided by the
step, and `world.linkReactions(joint)` returns the real world wrench on each body. The
[replay](tests/joint_revolute_translational.rs) compares the multipliers with C++ in three scenes and checks the
wrench against the momentum change.

### Section loads and display geometry

`createTaperedTimoshenko` accepts a section mass matrix or a mass
reference with moments, offsets and orientation. The [section example](tests/tapered_fpm.mjs)
shows `lumpedMass` and `response` at two moving ends.

For CPU display buffers, see [glyphs](tests/irrlicht_glyphs.mjs) and
[connected meshes](tests/irrlicht_mesh.mjs). Call `view.load(asset, options)`
for the complete mesh. With fixed connectivity, `view.update(asset, modified)`
updates the requested vertices.
