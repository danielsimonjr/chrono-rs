// The thin lens of the color camera through Wasm: metal-lens.csv and the blur of an edge, as rays_lens.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("metal-lens.csv", import.meta.url), "utf8")).trim().split("\n").map(l => l.split(",").map(Number));
assert.equal(rows.length, 48);
const world = await createSystem(wasm);
world.addBody({ box: [0.002, 8, 8], position: [2.001, 4, 0], fixed: true });
const sensors = await world.raySensors({ materials: [{ color: [0, 0, 0], specular: [0, 0, 0] }] });
const dot = (a, b) => a.reduce((sum, x, i) => sum + x * b[i], 0);
let worst = 0;
for (const v of rows) {
    const at = i => v.slice(i, i + 3);
    const [right, up, forward, position, pinhole] = [0, 3, 6, 9, 18].map(at);
    const local = [dot(pinhole, forward), -dot(pinhole, right), dot(pinhole, up)];
    const ray = sensors.lensRay({ radius: v[12], focalDistance: v[13] }, local, [v[16], v[17]]);
    const turned = p => forward.map((f, i) => f * p[0] - right[i] * p[1] + up[i] * p[2]);
    const got = [...turned(ray.offset).map((x, i) => position[i] + x), ...turned(ray.direction)];
    got.forEach((x, i) => { worst = Math.max(worst, Math.abs(x - v[21 + i])); });
}
assert.ok(worst < 1e-6, `${worst}`);

// The mean of the image and the columns that see both sides of the edge of a thin black plate at 2 m before a white sky.
async function edge(aperture) {
    const image = await sensors.colorCamera({ width: 64, height: 1, fov: 2 * Math.atan(0.5), factor: 24, gamma: 1, seed: 7,
        background: [1, 1, 1], ambient: [0, 0, 0], ...aperture && { aperture } });
    const row = Array.from({ length: 64 }, (_, i) => image.color(i, 0)[0]);
    return [row.reduce((a, b) => a + b) / 64, row.filter(c => c > 0.01 && c < 0.99).length];
}
const pinhole = await edge();
assert.deepEqual(await edge({ radius: 0, focalDistance: 4 }), pinhole);
assert.ok(Math.abs(pinhole[0] - 0.5) < 0.01 && pinhole[1] === 0);
const sharp = await edge({ radius: 0.4, focalDistance: 2 });
assert.ok(Math.abs(sharp[0] - 0.5) < 0.01 && sharp[1] <= 2, `${sharp}`);
const blurred = await edge({ radius: 0.4, focalDistance: 4 });
assert.ok(Math.abs(blurred[0] - 0.5) < 0.01 && blurred[1] >= 11 && blurred[1] <= 14, `${blurred}`);
for (const [radius, focalDistance] of [[-0.1, 1], [NaN, 1], [1e300, 1], [0.1, 0], [0.1, -1], [0.1, Infinity]]) {
    await assert.rejects(edge({ radius, focalDistance }), RangeError);
}
assert.deepEqual(await edge(), pinhole);
assert.throws(() => sensors.lensRay({ radius: 0.1, focalDistance: 1 }, [1, 1, 0], [0, 0]), RangeError);
assert.throws(() => sensors.lensRay({ radius: 0.1, focalDistance: 1 }, [1, 0, 0], [0, 2]), RangeError);
console.log(`lens rays: ${rows.length}, ${worst.toExponential(1)}; mixed columns ${pinhole[1]}, ${sharp[1]}, ${blurred[1]}`);
