// Replay one-step Hooke contact between two free swept XYZ triangles.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-smc.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const dt = 1 / 128, material = { kn: 1024, kt: 512, gn: 0, gt: 0 };
const lower = [3, 4, 5], upper = [0, 1, 2];
const points = [
    [0, 0, 7 / 64], [0.25, 0, 0.25], [0, 0.25, 0.25],
    [-1, -1, 0], [2, -1, 0], [-1, 2, 0],
];
const mesh = await createMesh(module);
function reset() {
    mesh.reset();
    points.forEach(p => mesh.addNode(p, false, 2));
    for (const i of upper) mesh.setVelocity(i, [0.5, 0, -0.125]);
}
const contacts = () => mesh.bulletSurfaceContacts([upper], [lower], [1 / 16, 1 / 16], 0.5);
const nodes = () => points.map((_, i) => mesh.node(i));
function compare(actual, expected, tolerance, label) {
    assert.equal(actual.length, expected.length);
    expected.forEach((x, i) => assert.ok(Math.abs(actual[i] - x) < tolerance,
        `${label}, component ${i}: ${actual[i]} vs ${x}`));
}
function reject(...args) {
    const before = [mesh.time, nodes()];
    assert.throws(() => mesh.stepSmcContacts(...args), RangeError);
    assert.deepEqual([mesh.time, nodes()], before);
}

reset();
const initial = contacts();
assert.equal(initial.length, 1);
for (const bad of [0, -dt, NaN, Infinity]) reject(bad, initial, material);
for (const bad of [null, {}, { ...material, extra: 1 }]) reject(dt, initial, bad);
for (const key of Object.keys(material)) {
    const partial = { ...material };
    delete partial[key];
    reject(dt, initial, partial);
}
for (const key of [...Object.keys(material), "adhesion"]) {
    for (const value of [-1, NaN, Infinity, Number.MAX_VALUE, "0", null]) {
        reject(dt, initial, { ...material, [key]: value });
    }
}
for (const invalid of [
    { first: [3, 3, 5] }, { second: [0, 1, 3] }, { second: [0, 1, 6] },
    { normal: [0, 0, 0] }, { normal: [0, 0, 2] }, { normal: [NaN, 0, 1] },
    { pointA: [0, 1] }, { pointB: [0, 0, Infinity] }, { friction: -1 },
    { friction: Number.MAX_VALUE }, { distance: NaN }, { distance: Infinity },
    { restitution: 0 }, { bounceThreshold: 0.1 }, { extra: 1 },
]) reject(dt, [...initial, { ...initial[0], ...invalid }], material);

assert.equal(rows.length, 64);
for (const [index, row] of rows.entries()) {
    const step = index + 1;
    assert.deepEqual([row[0], row[1], row.length], [step, step * dt, 52]);
    const hits = contacts();
    assert.equal(hits.length, row[38]);
    assert.equal(hits.length, Number(step <= 9));
    if (hits.length) {
        const [hit] = hits;
        assert.deepEqual(hit.first, upper);
        assert.deepEqual(hit.second, lower);
        compare([hit.distance, ...hit.normal.map(x => -x), ...hit.pointB, ...hit.pointA],
            row.slice(42), 1e-11, `witness step ${step}`);
    }
    const before = nodes();
    const forces = mesh.stepSmcContacts(dt, hits, material);
    const after = nodes();
    assert.equal(mesh.time, row[1]);
    assert.equal(forces.length, hits.length);
    const force = forces[0]?.map(x => -x) ?? [0, 0, 0];
    if (step === 1) compare(force, [-2, 0, 16], 1e-12, "initial Hooke load");
    compare(force, row.slice(39, 42), 1e-10, `force step ${step}`);
    compare(after.flatMap(n => [...n.position, ...n.velocity]),
        row.slice(2, 38), 1e-11, `state step ${step}`);
    // The CSV uses the force on the upper triangle. The lower receives
    // its opposite, including the tangential impulse.
    for (const side of [lower, upper]) {
        const net = [0, 1, 2].map(j => side.reduce((sum, i) =>
            sum + 2 * (after[i].velocity[j] - before[i].velocity[j]) / dt, 0));
        compare(net, force.map(x => side === upper ? x : -x), 1e-11, `balance step ${step}`);
    }
}

// A touching or separated record has no adhesive or frictional load.
reset();
const inactive = [0, 1 / 128].map(distance => ({ ...initial[0], distance }));
const free = mesh.stepSmcContacts(dt, inactive, { ...material, adhesion: 1 });
assert.equal(free.length, 2);
for (const f of free) assert.equal(Math.hypot(...f), 0);
for (const i of upper) compare(mesh.node(i).velocity, [0.5, 0, -0.125], 1e-13, "upper");
for (const i of lower) compare(mesh.node(i).velocity, [0, 0, 0], 1e-13, "lower");
