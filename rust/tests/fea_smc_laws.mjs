// Compare six ChSystemSMC contact settings on the same pair of moving triangles.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-smc-laws.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const dt = 1 / 128, upper = [0, 1, 2], lower = [3, 4, 5];
const points = [
    [0, 0, 7 / 64], [0.25, 0, 0.25], [0, 0.25, 0.25],
    [-1, -1, 0], [2, -1, 0], [-1, 2, 0],
];
const surfaces = [
    { restitution: 0.5, coefficients: { kn: 4096, kt: 1024, gn: 8, gt: 2, adhesionDmt: 0.25 },
        elasticity: { young: 8192, poisson: 0.25 } },
    { restitution: 0.75, coefficients: { kn: 8192, kt: 2048, gn: 16, gt: 4, adhesionDmt: 0.5 },
        elasticity: { young: 16384, poisson: 0.375 } },
];
const cases = [
    ["hertz", false, 32], ["hertz", true, 19], ["hooke", true, 16],
    ["plainCoulomb", false, 11], ["plainCoulomb", true, 10], ["flores", false, 3],
];
const mesh = await createMesh(module);
function reset() {
    mesh.reset();
    points.forEach(p => mesh.addNode(p, false, 2));
    for (const i of upper) mesh.setVelocity(i, [0.5, 0, -0.125]);
}
const nodes = () => points.map((_, i) => mesh.node(i));
const contacts = () => mesh.bulletSurfaceContacts([upper], [lower], [1 / 16, 1 / 16],
    Math.min(0.625, 0.375));
function compare(actual, expected, tolerance, label) {
    assert.equal(actual.length, expected.length);
    expected.forEach((x, i) => assert.ok(Math.abs(actual[i] - x) < tolerance,
        `${label}, component ${i}: ${actual[i]} vs ${x}`));
}
function reject(...args) {
    const before = [mesh.time, nodes()];
    assert.throws(() => mesh.stepSmcPair(...args), RangeError);
    assert.deepEqual([mesh.time, nodes()], before);
}

reset();
const initial = contacts();
assert.equal(initial.length, 1);
for (const bad of [0, -dt, NaN, Infinity]) reject(bad, initial, {}, surfaces);
for (const bad of [
    null, [], { extra: 1 }, { model: "unknown" }, { oneStep: 1 }, { useMaterialProperties: 0 },
    { adhesion: "unknown" }, { effectiveRadius: 0 }, { impactVelocity: NaN }, { slipThreshold: -1 },
]) reject(dt, initial, bad, surfaces);
for (const bad of [null, [], [{}], [{}, {}, {}], [{}, null]]) reject(dt, initial, {}, bad);
for (const bad of [
    { restitution: -1 }, { restitution: 1.01 }, { restitution: NaN }, { extra: 1 },
    { elasticity: { young: 0, poisson: 0 } }, { elasticity: { young: 1, poisson: 0.5 } },
    { elasticity: { young: 1, poisson: -1 } }, { coefficients: { kn: Number.MAX_VALUE } },
    { coefficients: { gt: NaN } }, { coefficients: { adhesionDmt: -1 } },
]) reject(dt, initial, {}, [surfaces[0], { ...surfaces[1], ...bad }]);
for (const bad of [
    { normal: [0, 0, 2] }, { first: [0, 1, 3] }, { second: [3, 4, 6] },
    { pointB: [0, NaN, 0] }, { distance: Infinity }, { friction: -1 },
]) reject(dt, [...initial, { ...initial[0], ...bad }], {}, surfaces);

assert.equal(rows.length, cases.length * 32);
for (const [id, [model, useMaterialProperties, lastHit]] of cases.entries()) {
    reset();
    const settings = { model, useMaterialProperties, oneStep: true, adhesion: "dmt",
        impactVelocity: 1, slipThreshold: 1e-4 };
    for (let step = 1; step <= 32; step++) {
        const row = rows[32 * id + step - 1];
        const label = `case ${id}, step ${step}`;
        assert.deepEqual([row.length, ...row.slice(0, 3)], [53, id, step, step * dt]);
        const hits = contacts();
        assert.equal(hits.length, row[39], label);
        assert.equal(hits.length, Number(step <= lastHit), label);
        if (hits.length) {
            const [hit] = hits;
            assert.deepEqual(hit.first, upper);
            assert.deepEqual(hit.second, lower);
            // The CSV reports the normal toward the upper triangle and
            // lists the lower witness first, opposite to the query order.
            compare([hit.distance, ...hit.normal.map(x => -x), ...hit.pointB, ...hit.pointA],
                row.slice(43), 1e-11, `geometry ${label}`);
        } else {
            assert.deepEqual(row.slice(40), Array(13).fill(0));
        }
        const before = nodes();
        const forces = mesh.stepSmcPair(dt, hits, settings, surfaces);
        const after = nodes();
        assert.equal(mesh.time, row[2]);
        assert.equal(forces.length, hits.length);
        const force = forces[0]?.map(x => -x) ?? [0, 0, 0];
        compare(force, row.slice(40, 43), 1e-10, `upper force ${label}`);
        compare(after.flatMap(n => [...n.position, ...n.velocity]),
            row.slice(3, 39), 1e-11, `motion ${label}`);
        for (const side of [upper, lower]) {
            const impulse = [0, 1, 2].map(j => side.reduce((sum, i) =>
                sum + 2 * (after[i].velocity[j] - before[i].velocity[j]), 0));
            compare(impulse, force.map(x => dt * (side === upper ? x : -x)), 1e-12, `impulse ${label}`);
        }
    }
}
