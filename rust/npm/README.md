# @danielsimonjr/chronojs

Multibody dynamics, finite elements, vehicles, granular media and fluids in WebAssembly. The package runs in Node.js, in a browser and in a worker. It needs no Rust toolchain, no native add-on and no install script.

This package is an independent port of [Project Chrono](https://projectchrono.org) to Rust and WebAssembly. It is not a release of Project Chrono, and the Project Chrono team does not maintain it.

## Install

```sh
npm install @danielsimonjr/chronojs
```

Node.js 20 or newer is required. Browsers need WebAssembly and ES modules.

## First simulation in Node.js

The example hangs a 2 kg bob on a spring below a fixed anchor and runs one second of motion.

```js
import { load, createSystem } from "@danielsimonjr/chronojs";

const system = await createSystem(await load(), [0, -9.81, 0]);
const anchor = system.addBody({ fixed: true });
const bob = system.addBody({ mass: 2, position: [0, -1, 0] });
system.addSpring(anchor, bob, 1, 100, 4);
for (let i = 0; i < 1000; i++) system.step(0.001);
console.log(system.time, system.state(bob).position);
```

`load()` compiles `chrono_rs.wasm` from the package folder. It compiles the module once and returns the same `WebAssembly.Module` on each later call. Pass that module as the first argument of every `create…` function. Each `create…` call makes an independent world with its own memory.

## In a browser

Serve the package folder over HTTP. Import the package from a module script. The loader fetches `chrono_rs.wasm` from the same folder as `index.mjs`.

```html
<script type="module">
import { load, createSystem } from "./node_modules/@danielsimonjr/chronojs/index.mjs";

const system = await createSystem(await load(), [0, -9.81, 0]);
const bob = system.addBody({ mass: 2 });
system.step(0.01);
console.log(system.state(bob).position);
</script>
```

Serve `.wasm` files with the type `application/wasm` for streaming compilation. The loader also works without that type. A worker imports the package in the same way. To load the module from another place, such as a CDN, pass its URL: `load("https://example.org/chrono_rs.wasm")`.

## With a bundler

Import the package by name. The loader names the module with `new URL("./chrono_rs.wasm", import.meta.url)`, the form that Vite and webpack 5 document for assets. Builds with these bundlers are not tested yet.

```js
import { load, createSystem } from "@danielsimonjr/chronojs";
const system = await createSystem(await load(), [0, -9.81, 0]);
```

If a bundler does not copy the file, serve it yourself. Copy `chrono_rs.wasm` from the package folder to your public folder. Then pass its URL to `load`.

## Entry points

| Import | Contents |
| --- | --- |
| `@danielsimonjr/chronojs` | `load`, `wasmUrl` and every simulation function (`createSystem`, `createMesh`, `createDem`, `createSph`, …) |
| `@danielsimonjr/chronojs/net` | Links between simulations: message ports, shared memory, WebSocket and WebRTC |
| `@danielsimonjr/chronojs/render` | Display scenes of a simulation |
| `@danielsimonjr/chronojs/render-gpu` | A WebGPU or WebGL 2 renderer for those scenes |
| `@danielsimonjr/chronojs/controls` | Panels, keys and mouse input for a rendered scene |
| `@danielsimonjr/chronojs/ray-tracer` | WebGPU ray tracing for lidar, radar and camera sensors |
| `@danielsimonjr/chronojs/sph-gpu` | WebGPU kernels for SPH fluids |
| `@danielsimonjr/chronojs/scm-gpu` | WebGPU kernels for SCM soil contact |
| `@danielsimonjr/chronojs/chrono_rs.wasm` | The WebAssembly module itself |

The package works without a GPU. The WebGPU modules load only when a function asks for the `webgpu` back-end. Without WebGPU such a call throws an error that names WebGPU; the `wasm` back-end needs no GPU.

### Which exports are public

Every export of the entry points above is public. Each one has a TypeScript declaration in the package. Files that the exports map does not name are internal, and Node.js and bundlers refuse to import them. The exports of the WebAssembly module are internal too: they change without notice. Use them only through the JavaScript functions.

The declarations are generated from the JavaScript source. They give parameter names, optional parameters and option keys. Most values have the type `any`. The documentation comments come from the source.

## Units

Use one consistent system of units in a simulation. The examples and the documentation use SI units: metres, kilograms, seconds, newtons and radians, so angular speeds are in rad/s and gravity is an acceleration such as `[0, -9.81, 0]` m/s². A function that expects a particular unit says so in its documentation. Quaternions are scalar first: `[w, x, y, z]`.

## Limits

- Most arithmetic is in double precision. Some collision paths keep the single precision of the C++ code they follow, as Bullet does, and the WebGPU kernels work in single precision.
- A step runs synchronously on the calling thread. Run long simulations in a worker.
- Invalid input throws an error, mostly a `RangeError`, and leaves the world as it was.
- Each shared input buffer of the module holds at most 64 MiB. A larger input throws a `RangeError`.
- Simulations that read model files take the file contents as text or bytes. The package never reads the file system or the network on its own, except `load()`.

## What is ported

The port follows the C++ classes of Project Chrono. Each ported class is compared with the compiled C++ class on recorded tables. [rust/PARITY.md](https://github.com/danielsimonjr/chrono-rs/blob/main/rust/PARITY.md) lists every reference table and its largest error.

Not everything is ported yet. At the time of this release, the audits of the C++ headers list {{CLOSED}} closed entries and {{OPEN}} open entries; {{NA}} more have no meaning outside C++. The closed entries are {{PERCENT}} of the applicable ones. An open entry is a C++ function, field or option without a Rust port, a JavaScript function or a test. The audits are in [rust/audits](https://github.com/danielsimonjr/chrono-rs/tree/main/rust/audits).

## Versions

The version follows the Rust crate of the repository. Releases stay at `0.x` while the audits list open entries. In `0.x`, a minor version can change the public exports. Version `1.0.0` comes when no audit entry is open. [CHANGELOG.md](CHANGELOG.md) lists the changes.

## License

The package is distributed under `Apache-2.0 AND BSD-3-Clause AND MIT AND MPL-2.0 AND Zlib`. The Project Chrono license (BSD-3-Clause) covers the port. Parts adapt libccd and V-HACD (BSD-3-Clause), SEA-Stack, tinyobjloader, HACDv2, RapidXml and stb (MIT), Bullet, the Stan Melax convex hull, the ODE box-box test and the Newton Game Dynamics mesh code (zlib), FlatBuffers (Apache-2.0), and Eigen sparse QR with COLAMD (MPL-2.0). `LICENSE` holds every notice and the full source of the MPL-2.0 file.
