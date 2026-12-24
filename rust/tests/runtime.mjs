// Run with node rust/tests/runtime.mjs dist-runtime after packaging with --runtime.
import assert from "node:assert/strict";
import { readdir, readFile } from "node:fs/promises";
import { join } from "node:path";
import { pathToFileURL } from "node:url";

const dir = process.argv[2];
assert.deepEqual((await readdir(dir)).sort(), [
    "LICENSE", "chrono-net.mjs", "chrono.mjs", "chrono_rs.wasm", "controls.mjs", "dem-gpu.mjs", "dem-shader.mjs",
    "emitter.mjs", "image.mjs", "loads.mjs", "matrix-gpu.mjs", "matrix-shader.mjs", "ray-tracer.mjs",
    "rays-shader.mjs", "render-glsl.mjs", "render-gpu.mjs", "render-shader.mjs", "render.mjs",
    "scm-gpu.mjs", "scm-shader.mjs", "sph-gpu.mjs", "sph-shader.mjs",
    // The npm package files of rust/npm.
    "index.mjs", "load.mjs", "package.json", "README.md", "CHANGELOG.md", "load.d.ts", "index.d.ts", "chrono-net.d.ts", "render.d.ts",
    "render-gpu.d.ts", "controls.d.ts", "ray-tracer.d.ts", "sph-gpu.d.ts", "scm-gpu.d.ts",
].sort());
const notices = await readFile(join(dir, "LICENSE"), "utf8");
assert.match(notices, /Project Chrono Development Team/);
assert.match(notices, /libccd/);
assert.match(notices, /Copyright \(c\) 2026 Simocean Ltd\. and The National Laboratory of the Rockies \(NLR\)/);
assert.match(notices, /Copyright \(c\) 2012-2018 Syoyo Fujita and many contributors/);
assert.match(notices, /Bullet Continuous Collision Detection and Physics Library/);
assert.match(notices, /Stan Melax Convex Hull Computation/);
assert.match(notices, /Open Dynamics Engine, Copyright \(C\) 2001,2002 Russell L\. Smith/);
assert.match(notices, /from the book Real-Time Collision Detection by\s+Christer Ericson/);
assert.match(notices, /Copyright \(c\) 2011, Khaled Mamou/);
assert.match(notices, /Copyright \(c\) 20011 by John W\. Ratcliff/);
assert.match(notices, /Julio Jerez, Newton Game Dynamics/);
assert.match(notices, /Copyright \(c\) 2006, 2007 Marcin Kalicinski/);
assert.match(notices, /Copyright \(c\) 2017 Sean Barrett/);
assert.match(notices, /Apache License\s+Version 2\.0, January 2004/);
assert.match(notices, /Mozilla Public License Version 2\.0/);
assert.match(notices, /1998-2003 by the University of Florida/);
assert.ok(notices.endsWith(await readFile(new URL("../src/linear/ordered.rs", import.meta.url), "utf8")));
const load = name => import(pathToFileURL(join(dir, name)));
const { createSystem, createImageFilters, createEmitter } = await load("chrono.mjs");
const module = await WebAssembly.compile(await readFile(join(dir, "chrono_rs.wasm")));
assert.deepEqual(WebAssembly.Module.imports(module), []);

const system = await createSystem(module, [0, -10, 0]);
const id = system.addBody({ mass: 2 });
system.step(0.1);
const restarted = await createSystem(module);
restarted.restore(system.checkpoint());
system.step(0.1);
restarted.step(0.1);
assert.ok(Math.abs(system.state(id).position[1] + 0.3) < 1e-12);
assert.deepEqual(restarted.checkpoint(), system.checkpoint());

const image = await createImageFilters(module);
assert.deepEqual(image.rgba8(new Float32Array([-1, 0.5, 2, 0.8])), new Uint8Array([0, 127, 255, 204]));

const emitter = await createEmitter(module, {
    rate: 10, countLimit: 1, families: [{ shape: "box", size: [1, 1, 1], density: 1 }],
});
assert.equal(emitter.step(0.125).particles[0].mass, 1);

// Loading the optional backend also resolves its shader without requiring an adapter.
assert.equal(typeof (await load("dem-gpu.mjs")).gpuSolver, "function");
assert.equal(typeof (await load("sph-gpu.mjs")).gpuSph, "function");
assert.equal(typeof (await load("scm-gpu.mjs")).gpuSoilContact, "function");
assert.equal(typeof (await load("matrix-gpu.mjs")).rectangularGpu, "function");
assert.equal(typeof (await load("ray-tracer.mjs")).rayTracer, "function");
assert.equal(typeof (await load("render.mjs")).createRenderScene, "function");
assert.equal(typeof (await load("render-gpu.mjs")).createRenderer, "function");
assert.equal(typeof (await load("controls.mjs")).createControls, "function");
console.log("Standalone Wasm runtime passed.");
