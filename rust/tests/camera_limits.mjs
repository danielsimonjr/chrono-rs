// The size and sample limits of the cameras in Wasm: the largest accepted image of each camera keeps one call
// below 96 MiB of Wasm memory, one pixel or sample more is refused, and the camera works after a refusal.
// Usage: node rust/tests/camera_limits.mjs [path/to/chrono_rs.wasm]
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const BUDGET = 96 * 2 ** 20;
const refused = call => assert.rejects(async () => call(), RangeError);
// A fresh module for each camera, with a wall in view.
async function world() {
    const w = await createSystem(source);
    w.reset([0, 0, 0]);
    w.setCollisionFilter(w.addBody({ box: [1, 100, 100], position: [5.5, 0, 0] }), 0, 0);
    return [w, await w.raySensors({ materials: [{}] })];
}
const labels = [[1, 2]], colors = [[255, 0, 0]];
// Name, the largest pixel count as width times 1024 rows, and the call.
const cameras = [
    ["depthCamera", 2048, (w, s, o) => w.depthCamera(o)],
    ["segmentationCamera", 2048, (w, s, o) => w.segmentationCamera({ ...o, labels })],
    ["normalCamera", 1024, (w, s, o) => w.normalCamera(o)],
    ["surfaceCamera", 1024, (w, s, o) => w.surfaceCamera({ ...o, labels })],
    ["colorCamera (RGBA)", 2048, (w, s, o) => w.colorCamera({ ...o, colors })],
    ["raySensors().surfaceCamera", 512, (w, s, o) => s.surfaceCamera(o)],
    ["raySensors().colorCamera", 512, (w, s, o) => s.colorCamera({ ...o, integrator: "path" })],
];
const report = [];
for (const [name, width, call] of cameras) {
    const [w, s] = await world();
    await refused(() => call(w, s, { width: width + 1, height: 1024, fov: 1.2 }));
    const frame = await call(w, s, { width, height: 1024, fov: 1.2 });
    assert.equal(frame.width ?? width, width, name);
    const memory = s.memoryBytes();
    assert.ok(memory < BUDGET, `${name}: ${memory}`);
    await refused(() => call(w, s, { width, height: 1025, fov: 1.2 }));
    assert.ok(await call(w, s, { width: 3, height: 2, fov: 1.2 }), name);
    report.push(`${name} ${width * 1024} pixels ${(memory / 2 ** 20).toFixed(1)} MiB`);
}
// Samples: one image traces at most 2^21 rays, factor squared for each pixel.
{
    const [, s] = await world();
    const view = { width: 32, height: 32, fov: 1.2, integrator: "path" };
    await refused(() => s.colorCamera({ ...view, factor: 46 }));
    assert.equal((await s.colorCamera({ ...view, factor: 45 })).data.length, 10 * 1024);
    await refused(() => s.colorCamera({ ...view, factor: 0 }));
    await refused(() => s.colorCamera({ ...view, factor: 1.5 }));
    assert.equal((await s.colorCamera(view)).data.length, 10 * 1024);
}
console.log(`camera_limits.mjs: ${report.join(", ")}`);
