import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createDem, createDemUnits } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("dem-units.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(","));
// The port follows the casts and the glibc cube root of the compiled C++, so
// every value must match exactly.

function options(c, compiledQuirks) {
    return {
        radius: c[0], density: c[1], size: c.slice(2, 5), origin: c.slice(5, 8), gravity: c.slice(8, 11),
        step: c[11], psi: c.slice(12, 15), minLength: c[15] === 1, materialLaw: c[16] === 1,
        normalStiffness: c.slice(17, 19), tangentialStiffness: c.slice(19, 21),
        normalDamping: c.slice(21, 23), tangentialDamping: c.slice(23, 25),
        sphere: { young: c[25], poisson: c[27], restitution: c[29] },
        wall: { young: c[26], poisson: c[28], restitution: c[30] },
        cohesion: c[31], adhesion: c[32], rolling: c.slice(33, 35),
        mesh: c[35] ? { normalStiffness: c[36], material: { young: c[37], poisson: c[38] } } : null,
        compiledQuirks,
    };
}

let system, cases = 0, points = 0, queries = 0, grains = [];
for (const [kind, ...rest] of rows) {
    const values = rest.map(Number);
    if (kind === "0") {
        system = await createDemUnits(module, options(values.slice(1, 40), true));
        const actual = Object.values(system.units).flat();
        const expected = values.slice(40);
        assert.equal(actual.length, expected.length);
        actual.forEach((a, k) => assert.equal(a, expected[k], `case ${values[0]}, field ${k}`));
        grains = [];
        cases++;
        continue;
    }
    if (kind === "2") {
        // Counts at or above a threshold, then the largest and smallest Z.
        const [threshold, aboveZ, aboveX, high, low] = values.slice(1);
        const count = axis => grains.filter(q => q[axis] >= threshold).length;
        const zs = grains.map(q => q[2]);
        assert.deepEqual([count(2), count(0), Math.max(...zs), Math.min(...zs)], [aboveZ, aboveX, high, low]);
        queries++;
        continue;
    }
    const { subdomain, offset, position, query } = system.local(values.slice(1, 4));
    assert.deepEqual([subdomain, ...offset, ...position, query[0], query[2]], values.slice(4, 13), `case ${values[0]}`);
    grains.push(query);
    points++;
}
assert.deepEqual([cases, points, queries], [8, 40, 120]);

// The same queries on the f64 positions of the solver.
const sim = await createDem(module, { radius: 0.05, mass: 0.1, stiffness: 1e4, damping: 0, gravity: [0, 0, 0],
    min: [-1, -1, -1], max: [1, 1, 1], particles: [-0.5, 0.25, 0.75].map(z => ({ position: [-z, 0, z] })) });
assert.deepEqual(sim.particleRange(2), [-0.5, 0.75]);
assert.deepEqual(sim.particleRange(0), [-0.75, 0.5]);
assert.equal(sim.countAtOrAbove(2, 0.25), 2);
assert.equal(sim.countAtOrAbove(0, -0.75), 3);
assert.throws(() => sim.countAtOrAbove(3, 0), RangeError);
assert.throws(() => sim.countAtOrAbove(2, NaN), RangeError);
assert.throws(() => sim.particleRange(-1), RangeError);
const pair = await createDem(module, { radius: 0.05, mass: 0.1, stiffness: 1e4, damping: 0, gravity: [0, 0, 0],
    min: [-1, -1, -1], max: [1, 1, 1], particles: [0, 0.09, 0.18, 0.5].map(x => ({ position: [x, 0, 0] })) });
assert.equal(pair.contactCount(), 0);
await pair.step(1e-4);
assert.equal(pair.contactCount(), 2);

// Rejections: zero gravity gives a zero length unit, positions outside the
// big domain have no owner, and malformed options are range errors.
const base = options(rows[0].slice(2, 41).map(Number), false);
await assert.rejects(createDemUnits(module, { ...base, gravity: [0, 0, 0] }), RangeError);
await assert.rejects(createDemUnits(module, { ...base, radius: -1 }), RangeError);
await assert.rejects(createDemUnits(module, { ...base, psi: [0, 16, 1] }), RangeError);
await assert.rejects(createDemUnits(module, { ...base, minLength: 1 }), RangeError);
const box = await createDemUnits(module, base);
assert.equal(box.units.subdomainCount, 1920);
assert.throws(() => box.local([0, 0, 26]), RangeError);
assert.throws(() => box.local([0, NaN, 0]), RangeError);
