// Replay of precice-tdpf.csv (src/tests/rust/precice-tdpf.sh) through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createTdpfHydro, tracePreciceTdpf } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("precice-tdpf.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 80);
const file = name => readFile(new URL(`precice/${name}`, import.meta.url), "utf8");
const xml = await file("tdpf.xml");
const bytes = new Uint8Array(await readFile(new URL("../../data/fsi-tdpf/oswec/oswec.h5", import.meta.url)));
let worst = 0;
const TOLERANCE = 1e-11;  // relative, as in precice_tdpf.rs
// The OSWEC in the regular wave of the generator.
const options = { seaState: { type: "regular", amplitude: 0.8, omega: 0.9, directionDeg: 30, phaseRad: -0.4 } };
const frames = [{ position: [0, 0, -3.9], axis: [0, 1, 0], angle: 0.2 },
    { position: [0, 0, -10.9], axis: [0, 0, 1], angle: 0 }];
const cases = [
    { yaml: "tdpf", end: 0.5, initialData: true },
    { yaml: "tdpf-vel", end: 0.3 },
    { yaml: "tdpf", end: 0.3, iterations: 2 },
    { yaml: "tdpf-generic", end: 0.3 },
    { yaml: "tdpf-am", end: 0.2 },
    ...["tdpf-bad-read", "tdpf-bad-write", "tdpf-points", "tdpf-plane"].map(yaml => ({ yaml, end: 0.2 })),
];
// Error codes in the order of precice::Error.
const INTERFACE = 9, SOLVER = 10;
for (const [id, { yaml, ...o }] of cases.entries()) {
    const expected = rows.filter(r => r[0] === id).map(r => r.slice(1));
    const run = await tracePreciceTdpf(wasm, bytes, options,
        { xml, yaml: await file(`${yaml}.yaml`), frames, ...o });
    if (expected.at(-1)[0] === 99 && expected.every(r => r[0] === 15 || r[0] === 99)) {
        assert.deepEqual([run.rows, run.error], [[], INTERFACE], `case ${id}`);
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
// The added-mass blocks are zero increments (the receiver holds the baseline).
const am = await tracePreciceTdpf(wasm, bytes, options, { xml, yaml: await file("tdpf-am.yaml"), frames, end: 0.2 });
const sent = am.rows.filter(r => r[0] === 14 && r[1] === 5 && r[2] === 5);
assert.equal(sent.length, 2);
assert.ok(sent.every(r => r[3] === 72 && r.slice(4).every(v => v === 0)));
// Limits: 2000 passes; the largest run stays below 96 MiB. A wrong frame count is rejected.
const yaml = await file("tdpf.yaml");
const long = await tracePreciceTdpf(wasm, bytes, options, { xml, yaml, frames, window: 0.0625, end: 2000 * 0.0625 });
assert.equal(long.error, null);
assert.ok(long.memoryBytes < 96 * 2 ** 20, `${long.memoryBytes}`);
await assert.rejects(tracePreciceTdpf(wasm, bytes, options, { xml, yaml, frames, window: 0.0625, end: 2001 * 0.0625 }));
await assert.rejects(tracePreciceTdpf(wasm, bytes, options, { xml, yaml, frames: frames.slice(0, 1) }));
await assert.rejects(tracePreciceTdpf(wasm, bytes, options, { xml, yaml,
    frames: [frames[0], { ...frames[1], axis: [0, 0, 0] }] }));
// The raw export takes exactly seven numbers per body: one more is rejected.
const raw = (await WebAssembly.instantiate(wasm, {})).exports;
const put = data => {
    const at = raw.input_buffer(data.length) >>> 0;  // may grow the memory, so read the buffer after it
    new Uint8Array(raw.memory.buffer, at, data.length).set(data);
};
put(bytes);
// The regular wave of `options` in the layout of tdpfHydroInit (34 numbers, the last five the radiation
// method and the state-space fit options).
const head = [1, 0, 0, 0.8, 0.9, 30, -0.4, 512, 1, 0, 0, 42, 0, 0, 0, 0, 5, 0, 0.8, 1, 0, 0, 0, 0, 0, 0, 0, -9.8, 0,
    0, 10, 0.95, 200, 50];
const at = raw.mesh_values(head.length) >>> 0;
new Float64Array(raw.memory.buffer, at, head.length).set(head);
assert.ok(raw.tdpf_hydro_init(2) >= 0);
const numbers = frames.flatMap(f => [...f.position, ...f.axis, f.angle]);
for (const [extra, accepted] of [[[], true], [[0], false]]) {
    put(new TextEncoder().encode([xml, yaml, [...numbers, ...extra].join(" ")].join("\0")));
    assert.equal(raw.precice_tdpf_trace(0.1, 0.3, 1, 0) > 0, accepted);
}
// State-space radiation: the first window integrates over the coupling step (0.05 s), as
// HydroModel::set_step with that step, not over the 1 ms of a model without a step.
{
    const ss = { ...options, radiation: { method: "state_space" } };
    const run = await tracePreciceTdpf(wasm, bytes, ss, { xml, yaml: await file("tdpf-vel.yaml"), frames, window: 0.05, end: 0.05 });
    assert.equal(run.error, null);
    const read = d => run.rows.find(r => r[0] === 13 && r[2] === d).slice(4);
    const [v, w] = [read(10), read(11)];
    const states = [0, 1].map(b => ({ position: [0, 0, 0], rotation: [1, 0, 0, 0],
        velocity: v.slice(3 * b, 3 * b + 3), angularVelocity: w.slice(3 * b, 3 * b + 3) }));
    const written = run.rows.find(r => r[0] === 14 && r[2] === 1).slice(4);
    const stepped = await createTdpfHydro(wasm, bytes, 2, ss);
    stepped.setStep(0.05);
    const expected = stepped.evaluate(states, 0).flatMap(f => f.force);
    const fallback = (await createTdpfHydro(wasm, bytes, 2, ss)).evaluate(states, 0).flatMap(f => f.force);
    assert.deepEqual(written, expected);
    assert.ok(written.some((f, k) => Math.abs(f - fallback[k]) > 1), "the 1 ms interval gives other loads");
}

console.log(`precice_tdpf: ok, largest relative error ${worst.toExponential(2)}`);
