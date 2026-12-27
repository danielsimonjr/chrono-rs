// Texture coordinates and tangents of cylinders through Wasm against ray-cylinder.csv
// (src/tests/rust/ray-cylinder.sh), the replay of ray_cylinder.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, physicalCameraWavelengths } from "../web/chrono.mjs";

const source = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const rows = (await readFile(new URL("ray-cylinder.csv", import.meta.url), "utf8")).trim().split("\n").map(l => l.split(",").map(Number));
assert.deepEqual(rows.pop(), [...physicalCameraWavelengths]);
const bounds = { range: 1e-5, uv: 2e-6, tangent: 1e-5 }; // 1.0e-6, 3.0e-7, 1.1e-6
const errors = { range: 0, uv: 0, tangent: 0 };
function near(kind, a, b) {
    a.forEach((v, i) => {
        errors[kind] = Math.max(errors[kind], Math.abs(v - b[i]));
        assert.ok(Math.abs(v - b[i]) <= bounds[kind], `${kind}: ${a} for ${b}`);
    });
}
let hits = 0, misses = 0, sensors, size = "";
for (const r of rows) {
    if (size !== `${r[0]},${r[1]}`) {
        size = `${r[0]},${r[1]}`;
        const world = await createSystem(source);
        world.addBody({ cylinder: [r[0], 2 * r[1]], position: [0, 0, 0] });
        sensors = await world.raySensors();
    }
    const s = sensors.surface(r.slice(2, 5), r.slice(5, 8));
    if (s === null) {
        assert.equal(r[8], -1);
        misses++;
        continue;
    }
    hits++;
    near("range", [s.range], [r[8]]);
    near("uv", s.uv, r.slice(9, 11));
    // The shader gives the wall a tangent (y, 0, -x) that is not perpendicular to its normal.
    near("tangent", s.tangent, Math.abs(s.normal[2]) > .5 ? r.slice(11, 14) : [-r[15], r[14], 0]);
    assert.equal(s.material, 0);
}
assert.deepEqual([hits, misses], [144, 16]);
for (const [a, b] of [[[NaN, 0, 0], [1, 0, 0]], [[0, 0, 0], [2, 0, 0]], [[0, 0, 0], [0, 0, 0]]]) assert.throws(() => sensors.surface(a, b), RangeError);
console.log(`optix cylinder: ${hits} hits, errors ${JSON.stringify(errors)}`);
