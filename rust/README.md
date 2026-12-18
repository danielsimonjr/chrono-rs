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
| geometry, collision | Sphere and cuboid properties, bounding boxes, sphere and box queries | Dynamics uses pairwise frictionless sphere contact with a linear penalty law. |
| physics | Rigid bodies, forces, torques, spring dampers and center constraints | Diagonal local inertia. Guides leave rotation free. Distance constraints use a linearized velocity solve, so large steps can cause drift. |
| solver | Projected SOR with sparse scalar rows | Diagonal inverse mass, no friction cones. |
| timestepper | Explicit first- and second-order integrators | Standalone Euclidean state methods. The rigid-body system uses semi-implicit Euler. |

JavaScript exposes the simulation operations listed above. Rust callers can also use the individual numerical modules. The inclined slider test adapts the setup in `src/tests/unit_tests/physics/utest_CH_prismatic_spring.cpp` and checks an independent scalar equation. The test suite does not establish full numerical equivalence with C++.

The remaining core APIs, finite elements, optional modules such as vehicles, fluids, sensors, visualization and GPU backends, and existing language bindings still use C++. Keep using the original build for those features.
