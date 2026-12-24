// Replay of precice-mbs.csv (src/tests/rust/precice-mbs.sh) through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { tracePreciceMbs } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("precice-mbs.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 456);
const file = name => readFile(new URL(`precice/${name}`, import.meta.url), "utf8");
const xml = await file("mbs.xml");
let worst = 0;
const TOLERANCE = 1e-12;  // relative, as in precice_mbs.rs
// The bodies of make_bodies in the generator.
const bodies = (points = true) => [
    { mass: 400, inertia: [200, 250, 300], com: { position: [0.1, -0.2, 0.3], axis: [0, 0, 1], angle: 0.4 },
      reference: { position: [0.5, 1, -0.25], axis: [1, 0, 0], angle: 0.3 }, velocity: [0.2, -0.1, 0.05],
      angularVelocity: [0.1, 0.3, -0.2], points: [[0.5, 0, 0], [0, 0.4, 0.1], [-0.3, -0.2, 0.6]] },
    { mass: 250, inertia: [150, 180, 120], com: { position: [-0.2, 0.1, 0], axis: [0, 0, 1], angle: 0 },
      reference: { position: [1.5, 0.5, -0.3], axis: [1, 1, 0], angle: 0.6 }, velocity: [-0.3, 0, 0.1],
      angularVelocity: [0, -0.2, 0.4], points: points ? [[0.2, 0.2, 0], [0, -0.5, 0.25]] : [] },
];
const ramp = { direction: [1, 0, 1], y0: 0.5, slope: 4 };
const base = { xml, compiledQuirks: true };
const bad = ["mbs-bad-read", "mbs-bad-write", "mbs-fea-torque", "mbs-fea-nodes", "mbs-fea-points",
    "mbs-points-rotation", "mbs-dims"];
const cases = [
    { yaml: "mbs-3d", step: 0.05, end: 0.2, initialData: true },
    { yaml: "mbs-3d", step: 0.05, end: 0.15, iterations: 3 },
    { yaml: "mbs-2d", step: 0.025, end: 0.15, frame: ramp },
    { yaml: "mbs-3d", step: 0.08, end: 0.1 },
    { yaml: "mbs-3d", step: 0.025, end: 0.1, iterations: 2 },
    ...bad.map(yaml => ({ yaml, step: 0.05, end: 0.1 })),
    { yaml: "mbs-3d", step: 0.05, end: 0.1, points: false },
];
// Error codes in the order of precice::Error.
const INTERFACE = 9, SOLVER = 10;
for (const [id, { yaml, points, ...options }] of cases.entries()) {
    const expected = rows.filter(r => r[0] === id).map(r => r.slice(1));
    const run = await tracePreciceMbs(wasm, { ...base, ...options, yaml: await file(`${yaml}.yaml`),
        bodies: bodies(points ?? true) });
    if (expected.at(-1)[0] === 99 && expected.every(r => r[0] === 15 || r[0] === 99)) {
        // The C++ registers the meshes before the bad one; the port registers none.
        assert.deepEqual(run, { rows: [], error: INTERFACE }, `case ${id}`);
        continue;
    }
    if (expected.at(-1)[0] === 99) {
        assert.equal(run.error, SOLVER, `case ${id}`);
        expected.pop();
    } else {
        assert.equal(run.error, null, `case ${id}`);
    }
    assert.equal(run.rows.length, expected.length, `case ${id}`);
    for (const [k, row] of run.rows.entries()) {
        const e = expected[k];
        assert.equal(row.length, e.length, `case ${id}: ${row} vs ${e}`);
        row.forEach((v, j) => assert.ok((worst = Math.max(worst, Math.abs(v - e[j]) / (1 + Math.abs(e[j])))) <= TOLERANCE,
            `case ${id} row ${k}: ${row} vs ${e}`));
    }
}
// Documented timing: the run with two steps per implicit window completes.
const yaml3 = await file("mbs-3d.yaml");
const done = await tracePreciceMbs(wasm, { xml, yaml: yaml3, bodies: bodies(), step: 0.025, end: 0.1, iterations: 2 });
assert.equal(done.error, null);
// Limits: 16 bodies, 4096 points, 2000 passes, and a trace of at most 3e6 values (passes times
// (blocks (4 + 3 vertices) + 16 bodies + 8)): 16 passes of 16 bodies with 4096 points and the 15 data blocks
// of mbs-3d.yaml. The largest run stays below 96 MiB.
// Heavy bodies: the scripted forces grow with the vertex number.
const many = Array.from({ length: 16 }, () => ({ ...bodies()[0], mass: 1e9, inertia: [1e9, 1e9, 1e9],
    points: Array(256).fill([0.1, 0.2, 0.3]) }));
const W = 0.0625;
const big = await tracePreciceMbs(wasm, { xml, yaml: yaml3, bodies: many, window: W, step: W, end: 16 * W });
assert.equal(big.error, null);
await assert.rejects(tracePreciceMbs(wasm, { xml, yaml: yaml3, bodies: many, window: W, step: W, end: 17 * W }));
const one = [{ ...many[0], points: [[0, 0, 0]] }];
const long = await tracePreciceMbs(wasm, { xml, yaml: yaml3, bodies: one, window: W, step: W, end: 2000 * W });
assert.equal(long.error, null);
assert.equal(long.rows.filter(r => r[0] === 5).length, 2000);
await assert.rejects(tracePreciceMbs(wasm, { xml, yaml: yaml3, bodies: one, window: W, step: W, end: 2001 * W }));
await assert.rejects(tracePreciceMbs(wasm, { xml, yaml: yaml3, bodies: [...many, bodies()[1]] }));
await assert.rejects(tracePreciceMbs(wasm, { xml, yaml: yaml3,
    bodies: [{ ...bodies()[0], points: Array(4097).fill([0, 0, 0]) }] }));
await assert.rejects(tracePreciceMbs(wasm, { xml, yaml: yaml3, bodies: bodies(), step: 0 }));
await assert.rejects(tracePreciceMbs(wasm, { xml, yaml: yaml3, bodies: [{ ...bodies()[0], mass: -1 }] }));
await assert.rejects(tracePreciceMbs(wasm, { xml, yaml: yaml3,
    bodies: [{ ...bodies()[0], reference: { position: [0, 0, 0], axis: [0, 0, 0], angle: 1 } }] }));
// One instance through the raw export: the largest run, then the memory size.
const raw = (await WebAssembly.instantiate(wasm, {})).exports;
const words = [16];
for (const b of many) {
    words.push(b.mass, ...b.inertia, ...b.com.position, ...b.com.axis, b.com.angle, ...b.reference.position,
        ...b.reference.axis, b.reference.angle, ...b.velocity, ...b.angularVelocity, b.points.length,
        ...b.points.flat());
}
const text = new TextEncoder().encode([xml, yaml3, words.join(" ")].join("\0"));
const at = raw.input_buffer(text.length) >>> 0;
new Uint8Array(raw.memory.buffer, at, text.length).set(text);
assert.ok(raw.precice_mbs_trace(W, 16 * W, 1, W, 0, -9.81, 0, 0, 0, 0, 0, 0, 0) > 0);
assert.ok(raw.memory.buffer.byteLength < 96 * 2 ** 20, `${raw.memory.buffer.byteLength}`);
assert.equal(raw.precice_mbs_trace(0.05, 0.1, 1, 0.05, 0, -9.81, 0, 8, 0, 0, 0, 0, 0), 0);
console.log(`precice_mbs: ok, largest relative error ${worst.toExponential(2)}`);
