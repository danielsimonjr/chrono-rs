// Replays terrain-fea.csv (FEATerrain.cpp) through Wasm, with the
// rejections and the element limit.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFeaTerrain } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("terrain-fea.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 1380);
// Same declarations and reasons as terrain_fea.rs.
const TOL = 1e-15, STEP_TOL = 1e-11;
const MiB = 1 << 20;
let largest = 0;

for (let s = 0; s < 4; s++) {
    const t = await createFeaTerrain(module);
    let start = [-0.4, -0.2, -0.2], size = [0.8, 0.4, 0.2], divs = [4, 2, 1];
    if (s === 3) {
        // N_x != N_y below the top layer: the compiled y-side indices fix
        // interior node 22 and leave side nodes 20 and 24 free.
        [start, size, divs] = [[-0.4, -0.2, -0.4], [0.8, 0.4, 0.4], [4, 2, 2]];
    } else if (s > 0) {
        t.setSoilParametersFEA({ density: 1800, young: 2e6, poisson: 0.25, yieldStress: 2000, hardeningSlope: 1000, frictionAngle: 20, dilatancyAngle: 5 });
        t.registerFrictionFunctor(p => 0.5 + 0.1 * p[0] - 0.2 * p[1]);
        [start, size, divs] = [[0, 0, 0], [0.4, 0.4, 0.4], [2, 2, 2]];
    }
    t.setOptions({ plasticity: s < 2, compiledQuirks: true });
    t.initialize(start, size, divs);
    const mesh = t.getMesh(), initial = t.state();
    let stepped = 0;
    for (const r of rows.filter(r => r[0] === s)) {
        if (r[1] === 0) {
            assert.deepEqual(Object.values(t.settings().soil), r.slice(2));
        } else if (r[1] === 1) {
            const c = mesh.corners[r[2]];
            c.position.forEach((v, k) => { largest = Math.max(largest, Math.abs(v - r[3 + k])); assert.ok(Math.abs(v - r[3 + k]) <= TOL); });
            assert.equal(c.fixed, r[6] === 1);
        } else if (r[1] === 2) {
            assert.deepEqual(mesh.elements[r[2]], r.slice(3, 12));
        } else if (r[1] === 3) {
            const loc = r.slice(2, 5);
            assert.deepEqual([t.getHeight(loc), ...t.getPoint(loc), ...t.getNormal(loc), t.getCoefficientFriction(loc)], r.slice(5, 13));
        } else {
            const width = r[1] === 4 ? 3 : 9;
            const node = r[3], offset = node < mesh.corners.length ? 3 * node : 3 * mesh.corners.length + 9 * (node - mesh.corners.length);
            if (s < 2) {
                // The compiled plastic solve is NaN: the nodes stay put.
                assert.deepEqual(r.slice(4, 4 + width), Array.from(initial.slice(offset, offset + width)));
                continue;
            }
            while (stepped < r[2]) {
                if (stepped === 0 && s !== 3) t.setForce(22, [0, 0, -3000]);
                t.step(0.002);
                stepped++;
            }
            const x = t.state();
            for (let k = 0; k < width; k++) {
                const e = Math.abs(x[offset + k] - r[4 + k]);
                largest = Math.max(largest, e);
                assert.ok(e <= STEP_TOL, `scene ${s} step ${r[2]} node ${node}`);
            }
        }
    }
}

// Rejections leave the terrain unchanged.
const t = await createFeaTerrain(module);
assert.throws(() => t.getMesh());
assert.throws(() => t.step(0.002));
assert.throws(() => t.setSoilParametersFEA({ poisson: 0.5 }));
assert.throws(() => t.setSoilParametersFEA({ frictionAngle: 90 }));
assert.throws(() => t.setSoilParametersFEA({ bogus: 1 }));
assert.equal(t.settings().soil.poisson, 0.3);
assert.equal(t.initialize([0, 0, 0], [1, 1, 1], [1, 1, 1]), 9);
for (const [size, divs] of [[[0, 1, 1], [1, 1, 1]], [[1, 1, 1], [0, 1, 1]], [[1, 1, 1], [1025, 1, 1]], [[1, 1, 1], [1.5, 1, 1]]])
    assert.throws(() => t.initialize([0, 0, 0], size, divs));
assert.equal(t.getMesh().elements.length, 1);
assert.throws(() => t.setForce(8, [0, 0, 1]));
assert.throws(() => t.setForce(0, [NaN, 0, 0]));
assert.ok(!t.wasm.fea_terrain_initialize(0, 0, 0, 1, 1, 1, 2 ** 31, 2 ** 31, 2, -9.81));
assert.ok(!t.wasm.fea_terrain_set_force(4294967295, 0, 0, 1));
t.setOptions({ compiledQuirks: true });
assert.throws(() => t.initialize([0, 0, 0], [0.4, 0.8, 0.6], [2, 4, 3]));
assert.equal(t.getMesh().elements.length, 1);

// The element limit: 1024 bricks and one step under 96 MiB; 1025 refused.
const big = await createFeaTerrain(module);
assert.equal(big.initialize([0, 0, 0], [3.2, 3.2, 0.4], [16, 16, 4]), 17 * 17 * 5 + 1024);
big.step(0.002);
assert.ok(big.wasm.memory.buffer.byteLength < 96 * MiB, `${big.wasm.memory.buffer.byteLength}`);
assert.throws(() => big.initialize([0, 0, 0], [3.2, 3.2, 0.4], [16, 16, 5]));
console.log(`terrain_fea.mjs: ok, largest error ${largest.toExponential(3)}, memory ${(big.wasm.memory.buffer.byteLength / MiB).toFixed(1)} MiB`);
