// Replay of precice-beam.csv (src/tests/rust/precice-beam.sh) through Wasm, as precice_beam.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { tracePreciceMbs } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("precice-beam.csv", import.meta.url), "utf8")).trim().split("\n").map(l => l.split(",").map(Number));
assert.equal(rows.length, 303);
const file = name => readFile(new URL(`precice/${name}`, import.meta.url), "utf8");
const [xml, yaml] = [await file("cable.xml"), await file("yaml-cable.yaml")];
const beam = body => ({ type: "beam", elements: 3, from: [0, 0, 1], to: [0.9, 0, 1], up: [0, 1, 0], fixed: [0],
    section: { widths: [0.02, 0.03], density: 1000, young: 1e8, shear: 4e7, alpha: 0.05, beta: 0.002 },
    links: body ? [{ node: 3, body: 0 }] : [] });
const chain = { type: "bar", elements: 2, from: [0, 0.5, 1], to: [0.4, 0.5, 1], fixed: [0],
    section: { area: 1e-4, density: 1000, young: 1e7, damping: 0.001 } };
const none = { position: [0, 0, 0], axis: [0, 0, 1], angle: 0 };
const body = { mass: 0.5, inertia: [0.002, 0.003, 0.004], com: none, reference: { ...none, position: [0.9, 0, 1] },
    velocity: [0, 0.2, 0.1], angularVelocity: [0, 0, 0], points: [] };
const base = { xml, yaml, gravity: [0, 0, -9.81], window: 0.002, end: 0.01, step: 0.001, forceScale: 1e-3 };
const cases = [
    { bodies: [body], meshes: [beam(true), chain], connectivity: true, initialData: true },
    { bodies: [body], meshes: [beam(true), chain], coupledMeshes: [1, 0], connectivity: true, initialData: true, iterations: 2,
        step: 0.002 },
    { bodies: [], meshes: [beam(false), chain], frame: { direction: [1, 0, 1], y0: 0.5, slope: 40 } },
    null,
    { bodies: [body], meshes: [beam(true), chain], frame: { direction: [1, 0, 1], y0: 0.5, slope: 40 }, compiledQuirks: true },
];
const worst = [0, 0, 0];
for (const [id, options] of cases.entries()) {
    if (!options) continue;  // case 3 throws, see below
    const expected = rows.filter(r => r[0] === id).map(r => r.slice(1));
    const run = await tracePreciceMbs(wasm, { ...base, ...options });
    assert.equal(run.error, null);
    // The rows 2 and 5 of the bodies are not in this table.
    const actual = run.rows.filter(r => r[0] !== 2 && r[0] !== 5);
    assert.equal(actual.length, expected.length);
    actual.forEach((a, k) => {
        const b = expected[k];
        assert.ok(a.length === b.length && a[0] === b[0], `case ${id} row ${k}`);
        a.forEach((x, j) => {
            const level = a[0] === 14 && a[2] === 10 || a[0] === 18 && j >= 2 && (j - 2) % 7 >= 4 ? 1 : a[0] === 14 && a[2] === 12 ? 2 : 0;
            worst[level] = Math.max(worst[level], Math.abs(x - b[j]) / (1 + Math.abs(b[j])));
        });
    });
}
// The tolerances of precice_beam.rs.
assert.ok(worst[0] <= 1e-15 && worst[1] <= 1e-12 && worst[2] <= 4e-10, `${worst}`);
const INTERFACE = 9;
assert.deepEqual(rows.filter(r => r[0] === 3), [[3, 99]]);
assert.deepEqual(await tracePreciceMbs(wasm, { ...base, bodies: [], meshes: [chain], coupledMeshes: [] }), { rows: [], error: INTERFACE });

// Limits: 4 meshes of 256 elements, a node or body that exists, and a budget of 3e6 values for the trace.
const refused = options => assert.rejects(tracePreciceMbs(wasm, { ...base, bodies: [body], meshes: [beam(true)], ...options }), RangeError);
const long = { ...chain, elements: 256, to: [256, 0.5, 1] };
const full = await tracePreciceMbs(wasm, { ...base, bodies: [], meshes: Array(4).fill(long), end: 0.002 });
assert.equal(full.rows.find(r => r[0] === 15)[2], 4 * 257);
await refused({ meshes: Array(5).fill(chain) });
await refused({ meshes: [{ ...long, elements: 257 }] });
await refused({ meshes: [{ ...chain, elements: 0 }] });
await refused({ meshes: [{ ...chain, fixed: [3] }] });
await refused({ meshes: [{ ...beam(false), links: [{ node: 4, body: 0 }] }] });
await refused({ meshes: [{ ...beam(false), links: [{ node: 3, body: 1 }] }] });
await refused({ meshes: [{ ...beam(false), to: [0, 0, 1] }] });
await refused({ meshes: [chain], coupledMeshes: [1] });
await refused({ meshes: [{ ...chain, section: { ...chain.section, young: NaN } }] });
await refused({ meshes: Array(4).fill(long), end: 0.4 });
await refused({ forceScale: Infinity });
console.log(`precice beam: position ${worst[0].toExponential(1)}, velocity ${worst[1].toExponential(1)}, acceleration ${worst[2].toExponential(1)}`);
