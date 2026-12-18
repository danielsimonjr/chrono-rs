# Chrono in Rust and WebAssembly

This experimental port runs the same Rust simulation on native platforms and in a browser or Node.js. It has no third-party Rust dependencies, C++ runtime, or JavaScript build step. Existing CMake builds and bindings are unchanged.

## Build and verify

From the repository root, with Rust installed through rustup and Node.js 20 or newer available, run

```sh
rustup target add wasm32-unknown-unknown
cargo test --locked
cargo build --locked --release --target wasm32-unknown-unknown
node rust/web/test.mjs
cargo doc --no-deps
```

## JavaScript users

Copy `rust/web/chrono.mjs`, `target/wasm32-unknown-unknown/release/chrono_rs.wasm` and the repository license into your static application. Serve the files over HTTP. In an ES module in the same directory, run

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

- `addBody({ mass, position, fixed, radius })` defaults to a unit mass at the origin with collision disabled. A positive radius enables sphere contacts. Inertia defaults to unit principal moments independently of radius.
- `state(id)` returns position, velocity, orientation in scalar-first quaternion order and angularVelocity. Use `setVelocity`, `setAngularVelocity` and `setInertia` with three-component arrays.
- `applyForce(id, vector)` and `applyTorque(id, vector)` accumulate world-space loads until the next successful step or `clearLoads(id)`.
- `addSpring(a, b, restLength, stiffness, damping)` connects centers. `addDistance(a, b, length, mode)` supports "rod", "min" and "max". `addGuide(id, axis)` constrains translation along a line through the current center.
- `sine(time, amplitude, frequencyHz, phaseRadians, shift)` returns the value and first three time derivatives.
- Use consistent units and a finite positive step small enough to resolve the fastest oscillation. Invalid steps or failed projections throw RangeError and preserve the previous state.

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

Use SI units. Optional bar `damping` is the stiffness-proportional coefficient in seconds. Loads persist until replaced. `bar(i)` reports length, restLength, force, strain, stress and mass. Force includes damping and is positive in tension. Stress is elastic.

`solveStatic()` computes linear displacements from the reference shape and zeros velocities. Restrain all mechanisms before solving. For dynamics, use `step(dt)` for explicit internal forces or `step(dt, "implicit")` for a single linearized implicit Euler step. The sparse solver requires a symmetric positive definite matrix. Buckling or insufficient supports can cause failure. Failed solves preserve the mesh state. Each mesh has its own clock and gravity, with no automatic rigid-body coupling.

### Solids, heat transfer and beams

All factories accept the same Wasm bytes or compiled module as `createSystem`. Node and element IDs start at zero. Use four distinct, noncoplanar nodes per tetrahedron.

- A structural mesh can mix bars and tetrahedra. Call `mesh.addTetra([a,b,c,d], { density, young, poisson })` and read `mesh.stress(id)` in xx, yy, zz, xy, yz, xz order in Pa. Solid IDs are independent of bar IDs. The assembled model assumes small displacements. Rust also provides `Tetra::corotated` for evaluating a single element under large rotations.
- `await createThermalMesh(source)` creates an independent heat model. Use `addNode(position, temperature, fixed)`, `addTetra(ids, { conductivity, density, specificHeat })` and `setPower(node, watts)`. Call `step(seconds)` for backward Euler or `solveSteady()` with at least one fixed temperature per connected component. Read `temperature(node)` and `heatFlux(element)` in W/m². Fixed temperatures are prescribed throughout the solve.
- `await solveFrame(source, nodes, beams)` solves a static 3D Euler–Bernoulli frame. Each node supplies `position` and optional `fixed`, `force`, `torque`. Each beam supplies endpoint IDs `a`, `b`, an `up` vector defining local Y, and axial, torsional and bending rigidities `ea`, `gj`, `eiy`, `eiz`. The result contains translation in metres and small rotation in radians per node. Fully clamp enough nodes to remove rigid modes.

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

Set `kernel` to "cubic" (default), "quadratic", "wendland" or "quintic". The first three have support radius 2h and the last has radius 3h. Set `eos` to "isothermal" (default) or "tait". Only Tait accepts nonzero `basePressure` in Pa. This CPU model simulates equal-mass particles in free space without boundary markers or rigid-body coupling.

### Vehicle and sensor calculations

The following methods on a system return measurements or force estimates. They do not automatically apply loads.

- `toGps(position, reference)` and `fromGps(gps, reference)` convert between local metres and longitude, latitude in degrees and altitude in metres. Use a nearby reference away from the poles.
- `imu(id, acceleration, angularAcceleration, offset)` takes world accelerations and an optional body-local offset. The gyroscope reads local rad/s. The accelerometer follows Chrono's convention of subtracting body-rotated gravity from world point acceleration.
- `tireContact(depth, velocity, omega, mu)` returns HMMWV Fiala tire force and moment in contact coordinates. Supply penetration in metres, contact-frame velocity in m/s, angular speed in rad/s and road friction.
- `drive(engine, cvt, shaftSpeed, throttle, mode)` computes instantaneous motor speed, motor torque, shaft torque and ratio. Supply engine limits `maxTorque`, `maxPower`, `maxSpeed` in N·m, W and rad/s. Supply CVT fields `speedStart`, `ratioStart`, `speedEnd`, `ratioEnd` and `efficiency`. Speeds are in rad/s. Modes are "forward", "neutral" and "reverse".

Run `node test.mjs chrono_rs.wasm` from the unpacked binary distribution to verify the module.

## Rust users

Add a path dependency on the repository's `rust` directory, then use the native API directly.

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
| core, functions | Vectors, quaternions, frames, scalar time laws and interpolation | Double precision. Polynomial third derivatives use the analytic formula. |
| geometry, collision | Sphere and cuboid properties, bounding boxes, sphere and box queries | Sweep-and-prune filters candidates for frictionless sphere contact with a linear penalty law. Dense overlaps may require quadratic storage. |
| physics | Rigid bodies, forces, torques, spring dampers and center constraints | Diagonal local inertia. Guides leave rotation free. Distance constraints use a linearized velocity solve, so large steps can cause drift. |
| solver | Projected SOR with sparse scalar rows | Diagonal inverse mass, no friction cones. |
| timestepper | Explicit first- and second-order integrators | Standalone Euclidean state methods. The rigid-body system uses semi-implicit Euler. |
| fea, linear | Bars, linear solids, static beams, thermal conduction and sparse assembly | New diagonal-preconditioned conjugate gradient solver for positive definite systems. No shells. |
| chrono_fsi | Weakly compressible SPH, spatial grid, four kernels and two pressure laws | CPU only, laminar flow in free space. |
| chrono_vehicle | Simple engine, CVT, torque split, Fiala contact | Individual models. Terrain queries and full vehicle assembly remain external. |
| chrono_sensor | GPS, IMU, magnetometer | Instantaneous ideal measurements without noise, delay or rendering. |

JavaScript exposes the simulation operations listed above. Rust callers can also use the individual numerical modules. The inclined slider test adapts the setup in `src/tests/unit_tests/physics/utest_CH_prismatic_spring.cpp` and checks an independent scalar equation. The test suite does not establish full numerical equivalence with C++.

Other core APIs and finite elements, full vehicle and sensor systems, coupled fluid dynamics, visualization, GPU backends and existing language bindings still use C++. Keep using the original build for those features.
