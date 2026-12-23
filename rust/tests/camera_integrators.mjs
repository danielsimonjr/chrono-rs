// The timed integrators of `raySensors()`: `transientCamera` and `colorCamera` with the integrators
// transient, timegated and mitransient against closed forms, as camera_integrators.rs.
// Usage: node rust/tests/camera_integrators.mjs [path/to/chrono_rs.wasm]
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
// The sum over the bins adds the steady terms in another order: rounding only.
const SUM = 1e-12;
const LIGHT_SPEED = 299792458;
const world = await createSystem(source);
world.reset([0, 0, 0]);
// A wall facing the camera at x = 5 m and a point light at the camera.
const wall = world.addBody({ box: [1, 100, 100], position: [5.5, 0, 0] });
world.setCollisionFilter(wall, 0, 0);
const sensors = await world.raySensors({ materials: [{ specular: [0, 0, 0] }] });
const lamp = [0, 0, 0];
const view = {
    width: 9, height: 7, fov: 1.2, factor: 1, seed: 3, gamma: 1, ambient: [0, 0, 0],
    lights: [{ type: "point", position: lamp, color: [1, 0.8, 0.6], range: 10 }],
};
const norm = v => Math.sqrt(v.reduce((s, x) => s + x * x, 0));
const steady = await sensors.colorCamera({ ...view, integrator: "path" });
// The ray through the centre of a pixel has the last sample, and the light is at the camera:
// the path is twice the distance.
const length = (column, row) => 2 * steady.distance(column, row);

for (const [integrator, bins, scale] of [
    ["transient", { start: 1e-8, width: 1e-10, count: 400 }, 1 / LIGHT_SPEED],
    ["mitransient", { start: 3, width: 0.03, count: 400 }, 1],
]) {
    const film = await sensors.transientCamera({ ...view, integrator, bins });
    assert.equal(film.data.length, 9 * 7 * 401 * 3);
    for (let row = 0; row < 7; row++) {
        for (let column = 0; column < 9; column++) {
            const k = Math.floor((length(column, row) * scale - bins.start) / bins.width);
            const color = steady.color(column, row);
            film.light(column, row).forEach((v, j) => {
                if (j === k) {
                    assert.ok(norm(v.map((x, c) => x - color[c])) <= SUM * norm(color) && norm(v) > 0);
                } else {
                    assert.ok(v.every(x => x === 0), `${integrator} ${column} ${row} bin ${j}, expected ${k}`);
                }
            });
        }
    }
    // The steady image of a timed integrator is the one of the path integrator.
    const again = await sensors.colorCamera({ ...view, integrator, bins });
    assert.deepEqual(again.data, steady.data);
}

// A gate keeps the paths of its window: 33.4 ns to 44 ns through the pixel centres.
const gate = async (start, count) => sensors.colorCamera({ ...view, integrator: "timegated", bins: { start, width: 1e-9, count } });
const open = await gate(30e-9, 18), closed = await gate(0, 30), half = await gate(30e-9, 8);
let kept = 0;
for (let i = 0; i < 63; i++) {
    const [a, b, c] = [open, steady, closed].map(f => f.color(i % 9, Math.floor(i / 9)));
    assert.ok(norm(a.map((x, k) => x - b[k])) <= SUM * norm(b) && norm(b) > 0);
    assert.ok(c.every(x => x === 0));
    kept += norm(half.color(i % 9, Math.floor(i / 9))) > 0;
}
assert.ok(kept > 0 && kept < 63, `${kept}`);

// The volumetric medium lit from above by a directional light: fogColor ⊙ color / 4π · (1 − e^(−σd)).
const fogColor = [0.9, 0.7, 0.5], color = [1, 0.8, 0.6];
const volume = await sensors.colorCamera({ ...view, integrator: "volumetric", fog: true, fogColor, fogScattering: 0.1,
    lights: [{ type: "directional", color, elevation: Math.PI / 2, azimuth: 0 }] });
const lit = fogColor.map((f, k) => f * color[k] / (4 * Math.PI));
for (let i = 0; i < 63; i++) {
    const [column, row] = [i % 9, Math.floor(i / 9)];
    const hidden = 1 - Math.exp(-0.1 * volume.distance(column, row));
    assert.ok(norm(volume.color(column, row).map((x, k) => x - lit[k] * hidden)) <= 1e-12 * norm(lit));
}

// Invalid axes and cameras are refused, at the call or by its promise, and the next valid call works.
const refused = call => assert.rejects(async () => call(), RangeError);
for (const bins of [{ start: NaN }, { width: 0 }, { width: Infinity }, { width: 1e308, count: 2 }, { count: 0 },
    { count: 4097 }, { count: 1.5 }]) {
    await refused(() => sensors.transientCamera({ ...view, bins }));
    await refused(() => sensors.colorCamera({ ...view, integrator: "timegated", bins }));
}
await refused(() => sensors.transientCamera({ ...view, integrator: "path" }));
await refused(() => sensors.transientCamera({ ...view, compiledQuirks: true }));
// At most 2^20 colors: 256 pixels with 4095 bins and the outside bin, not 4096.
const wide = { ...view, width: 256, height: 1, factor: 1 };
await refused(() => sensors.transientCamera({ ...wide, bins: { count: 4096 } }));
const largest = await sensors.transientCamera({ ...wide, bins: { count: 4095 } });
assert.equal(largest.data.length, 3 * 2 ** 20);
const memory = sensors.memoryBytes();
assert.ok(memory < 96 * 2 ** 20, `${memory}`);
const after = await sensors.transientCamera({ ...view, bins: { start: 1e-8, width: 1e-10, count: 400 } });
assert.equal(after.data.length, 9 * 7 * 401 * 3);
console.log("camera_integrators.mjs: transient, mitransient, timegated and volumetric match their closed forms");
