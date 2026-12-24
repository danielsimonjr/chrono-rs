// Replay of precice-mbs-am.csv (src/tests/rust/precice-mbs-am.sh) through Wasm: SetAddedMassBlocks,
// SetAddedMassFrame, SetAddedMassReferencePoints and OnReadDataAM of ChPreciceAdapterMbs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { tracePreciceMbs } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("precice-mbs-am.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 356);
const file = name => readFile(new URL(`precice/${name}`, import.meta.url), "utf8");
const yaml = await file("mbs-am.yaml");
const sphere = new Uint8Array(await readFile(new URL("../../data/fsi-tdpf/sphere_5.0/sphere.h5", import.meta.url)));
const TOLERANCE = 1e-12, JOINT_TOLERANCE = 1e-9;  // as in precice_mbs_am.rs
const ADDED_MASS = 4;  // precice::Error::AddedMass
const bodies = [
    { mass: 400, inertia: [200, 250, 300], com: { position: [0.1, -0.2, 0.3], axis: [0, 0, 1], angle: 0.4 },
      reference: { position: [0.5, 1, -0.25], axis: [1, 0, 0], angle: 0.3 }, velocity: [0.2, -0.1, 0.05],
      angularVelocity: [0.1, 0.3, -0.2], points: [] },
    { mass: 250, inertia: [150, 180, 120], com: { position: [-0.2, 0.1, 0], axis: [0, 0, 1], angle: 0 },
      reference: { position: [1.5, 0.5, -0.3], axis: [1, 1, 0], angle: 0.6 }, velocity: [-0.3, 0, 0.1],
      angularVelocity: [0, -0.2, 0.4], points: [] },
];
// `block` of the generator.
const value = (r, c) => r === c ? 300 + 25 * r : 8 * ((3 * r + 5 * c) % 7) - 20;
const blocks = [0, 1].map(b => Array.from({ length: 72 }, (_, k) => value(6 * b + Math.floor(k / 12), k % 12)));
const points = [[0.3, -0.1, 0.2], [-0.15, 0.25, 0.4]];
const revolutes = [{ bodies: [0, 1], position: [1, 0.75, -0.25], axis: [1, 0, 0], angle: 0.5 }];
const cases = [
    { addedMass: { blocks } },
    { addedMass: { blocks, frame: "BODY", referencePoints: points } },
    { xml: "mbs-am.xml", addedMass: {} },
    { xml: "mbs-am.xml", addedMass: { blocks, referencePoints: points }, iterations: 3, end: 0.15 },
    { addedMass: { blocks } },
    { addedMass: { blocks }, revolutes },
    { addedMass: { file: sphere, referencePoints: [points[0]] }, one: true },
    { addedMass: { file: sphere, frame: "BODY" }, one: true },
    { addedMass: { blocks, referencePoints: [points[0]] } },
    { addedMass: { blocks: [blocks[0]] } },
    { xml: "mbs-am-none.xml", addedMass: { blocks } },
];
let worst = 0, worstJoint = 0;
for (const [id, { xml = "mbs-am-static.xml", one = false, ...options }] of cases.entries()) {
    const expected = rows.filter(r => r[0] === id).map(r => r.slice(1));
    const run = await tracePreciceMbs(wasm, { xml: await file(xml), yaml, bodies: one ? [bodies[0]] : bodies,
        ...options });
    if (expected.at(-1)[0] === 99) {
        // The C++ throws after it registered the meshes; the port registers none.
        assert.deepEqual(run, { rows: [], error: ADDED_MASS }, `case ${id}`);
        continue;
    }
    assert.equal(run.error, null, `case ${id}`);
    assert.equal(run.rows.length, expected.length, `case ${id}`);
    for (const [k, row] of run.rows.entries()) {
        // The participant of the one-body case holds no second, uncoupled body: its after-step rows end earlier.
        const e = one && row[0] === 5 ? expected[k].slice(0, row.length) : expected[k];
        assert.equal(row.length, e.length, `case ${id}: ${row} vs ${e}`);
        const error = Math.max(...row.map((v, j) => Math.abs(v - e[j]) / (1 + Math.abs(e[j]))));
        if (options.revolutes) worstJoint = Math.max(worstJoint, error);
        else worst = Math.max(worst, error);
        assert.ok(error <= (options.revolutes ? JOINT_TOLERANCE : TOLERANCE), `case ${id} row ${k}: ${row} vs ${e}`);
    }
}
const xml = await file("mbs-am-static.xml");
await assert.rejects(tracePreciceMbs(wasm, { xml, yaml, bodies, addedMass: { blocks: [[1, 2]] } }));
await assert.rejects(tracePreciceMbs(wasm, { xml, yaml, bodies, addedMass: { blocks, frame: "WORLD" } }));
await assert.rejects(tracePreciceMbs(wasm, { xml, yaml, bodies, addedMass: { blocks, file: sphere } }));
await assert.rejects(tracePreciceMbs(wasm, { xml, yaml, bodies, addedMass: { blocks },
    revolutes: [{ ...revolutes[0], bodies: [0, 2] }] }));
console.log(`precice_mbs_am: ok, largest relative error ${worst.toExponential(2)}, joint ${worstJoint.toExponential(2)}`);
