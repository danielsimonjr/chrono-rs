// The denoiser of `raySensors().colorCamera` (camera::Denoiser, not the OptiX AI denoiser), as camera_denoise.rs,
// and the size limit of the color camera in Wasm.
// Usage: node rust/tests/camera_denoise.mjs [path/to/chrono_rs.wasm]
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
// Tiny sigmas keep every pixel to rounding; the default filter at least halves the spread of a lit wall.
const SAME = 1e-12;
const SPREAD = 0.5;
const world = await createSystem(source);
world.reset([0, 0, 0]);
// A wall facing the camera at x = 5 m, a floor below it and an area light above.
for (const [box, position] of [[[1, 100, 100], [5.5, 0, 0]], [[100, 100, 1], [0, 0, -2.5]]]) {
    world.setCollisionFilter(world.addBody({ box, position }), 0, 0);
}
const sensors = await world.raySensors({ materials: [{ specular: [0, 0, 0] }] });
const view = {
    width: 48, height: 32, fov: 1.2, gamma: 1, integrator: "path", indirect: true, seed: 5, ambient: [0, 0, 0],
    lights: [{ type: "rectangle", position: [2, 0, 3], color: [20, 20, 20], range: 0, constant: true,
        edges: [[1, 0, 0], [0, -1, 0]] }],
};
const noisy = await sensors.colorCamera(view);
const sharp = await sensors.colorCamera({ ...view, denoise: { sigmaColor: 1e-9, sigmaAlbedo: 1e-9, sigmaNormal: 1e-9 } });
const smooth = await sensors.colorCamera({ ...view, denoise: true });
for (let i = 0; i < 48 * 32; i++) {
    const at = [i % 48, Math.floor(i / 48)];
    assert.ok(noisy.color(...at).every((x, k) => Math.abs(x - sharp.color(...at)[k]) <= SAME * Math.max(1, Math.abs(x))));
    // The guides and distances stay as they are.
    assert.deepEqual([smooth.distance(...at), ...smooth.albedo(...at), ...smooth.normal(...at)],
        [noisy.distance(...at), ...noisy.albedo(...at), ...noisy.normal(...at)]);
}
// The spread of the red channel over the pixels of the wall, which share albedo and normal.
const spread = frame => {
    const values = [];
    for (let i = 0; i < 48 * 32; i++) {
        const at = [i % 48, Math.floor(i / 48)];
        if (frame.normal(...at)[2] > 0.99 && noisy.distance(...at) > 0) values.push(frame.color(...at)[0]);
    }
    const mean = values.reduce((s, v) => s + v, 0) / values.length;
    return [Math.sqrt(values.reduce((s, v) => s + (v - mean) ** 2, 0) / values.length), values.length];
};
const [before, count] = spread(noisy), [after] = spread(smooth);
assert.ok(count > 500 && after <= SPREAD * before, `${before} ${after} ${count}`);

// Invalid denoisers are refused, at the call or by its promise, and the next call works.
const refused = call => assert.rejects(async () => call(), RangeError);
for (const denoise of [{ passes: 0 }, { passes: 9 }, { passes: 1.5 }, { sigmaColor: NaN }, { sigmaAlbedo: 0 },
    { sigmaNormal: -1 }, { sigmaColor: 1e-200 }, "yes", [5]]) {
    await refused(() => sensors.colorCamera({ ...view, denoise }));
}
assert.deepEqual((await sensors.colorCamera({ ...view, denoise: true })).data, smooth.data);
// At most 2^19 pixels, which keeps the Wasm memory below 96 MiB.
const large = { width: 1024, height: 512, fov: 1.2, integrator: "legacy" };
await refused(() => sensors.colorCamera({ ...large, height: 513 }));
const frame = await sensors.colorCamera({ ...large, denoise: true });
assert.equal(frame.data.length, 10 * 2 ** 19);
const memory = sensors.memoryBytes();
assert.ok(memory < 96 * 2 ** 20, `${memory}`);
// The same largest denoised frame in a world of 200 bodies, as boxes and spheres in front of the wall.
const crowd = await createSystem(source);
crowd.reset([0, 0, 0]);
for (let i = 0; i < 200; i++) {
    const position = [3 + (i % 5) * 0.4, -4 + ((i / 5) % 8) * 1.1, -2 + Math.floor(i / 40) * 0.9];
    const shape = i % 2 ? { box: [0.15, 0.15, 0.15] } : { radius: 0.15 };
    crowd.setCollisionFilter(crowd.addBody({ ...shape, position }), 0, 0);
}
const crowded = await crowd.raySensors({ materials: [{ specular: [0, 0, 0] }] });
const busy = await crowded.colorCamera({ ...large, denoise: true });
assert.equal(busy.data.length, 10 * 2 ** 19);
assert.ok(busy.data.some((v, i) => i % 10 < 3 && v > 0));
const crowdMemory = crowded.memoryBytes();
assert.ok(crowdMemory < 96 * 2 ** 20, `${crowdMemory}`);
console.log(`camera_denoise.mjs: spread of a wall ${before.toFixed(4)} -> ${after.toFixed(4)}, ${(memory / 2 ** 20).toFixed(1)} MiB at 2^19 pixels, ${(crowdMemory / 2 ** 20).toFixed(1)} MiB with 200 bodies`);
