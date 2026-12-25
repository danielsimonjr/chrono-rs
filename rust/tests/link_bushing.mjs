// ChLinkBushing through Wasm: the replay of link_bushing.rs on the same compiled rows (link-bushing.csv), rejection
// of bad input with the state unchanged, and the archive round trip. Tolerance 1e-11 absolute.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createLinkBushing } from "../web/chrono.mjs";

const source = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const rows = (await readFile(new URL("link-bushing.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(l => l.split(",").map(Number));
assert.equal(rows.length, 5);
const TOL = 1e-11;
const quat = (angle, axis) => {
    const n = Math.hypot(...axis), s = Math.sin(angle / 2) / n;
    return [Math.cos(angle / 2), axis[0] * s, axis[1] * s, axis[2] * s];
};
const moving = (position, rotation) => ({ position, rotation, velocity: [0.4, -0.1, 0.25],
    angularVelocity: [0.3, -0.5, 0.8], acceleration: [0.2, 0.1, -0.3], angularAcceleration: [-0.4, 0.6, 0.2] });
const matrices = coupled => {
    const k = [100, 200, 300, 10, 20, 30], r = [3, 4, 5, 0.3, 0.4, 0.5];
    const K = k.map((v, i) => k.map((_, j) => (i === j ? v : 0)));
    const R = r.map((v, i) => r.map((_, j) => (i === j ? v : 0)));
    if (coupled) { K[0][1] = 50; K[4][2] = -7; R[5][3] = 0.9; }
    return [K, R];
};
async function make(c) {
    const rest = c >= 3;
    const bushing = await createLinkBushing(source, { type: c === 1 || c === 4 ? "spherical" : "mount" });
    const [K, R] = matrices(c === 2);
    const atRest = { position: [0.5, 0, 0], rotation: [1, 0, 0, 0] };
    const b2 = rest ? atRest : { position: [1.1, 0.4, -0.3], rotation: quat(1.1, [-2, 1, 0.5]), velocity: [-0.2, 0.3, 0.1],
        angularVelocity: [-0.6, 0.2, 0.4], acceleration: [0.05, -0.2, 0.15], angularAcceleration: [0.3, -0.1, 0.5] };
    bushing.setBodies(rest ? atRest : moving([0.3, -0.2, 0.5], quat(0.7, [1, 2, 3])), b2);
    bushing.initialize(rest ? atRest : { position: [0.7, 0.1, 0.2], rotation: quat(0.4, [0, 0.6, 0.8]) }, K, R);
    if (!rest) bushing.setBodies(moving([0.35, -0.15, 0.42], quat(0.75, [1, 2.2, 3])), b2);
    bushing.update(0.37);
    return bushing;
}
const values = s => [...s.force, ...s.torque, ...s.accumulatedForce, ...s.accumulatedTorque, s.constraints,
    ...s.residual.flat()];
let worst = 0;
for (const row of rows) {
    const c = row[0];
    const got = values((await make(c)).state(1.5));
    assert.equal(got.length, row.length - 2);
    got.forEach((g, i) => {
        const e = Math.abs(g - row[i + 2]);
        assert.ok(e <= TOL, `case ${c} column ${i + 2}: ${g} against ${row[i + 2]}`);
        worst = Math.max(worst, e);
    });
}

// Rejected input leaves the bushing unchanged.
const bushing = await make(0);
const before = values(bushing.state(1.5));
const [K, R] = matrices(false);
const bad = K.map(r => r.slice());
bad[2][2] = NaN;
assert.throws(() => bushing.initialize({ position: [0, 0, 0], rotation: [1, 0, 0, 0] }, bad, R));
assert.throws(() => bushing.initialize({ position: [0, 0, 0], rotation: [2, 0, 0, 0] }, K, R));
assert.throws(() => bushing.initialize({ position: [0, 0, 0], rotation: [1, 0, 0, 0] }, K.slice(0, 5), R));
assert.throws(() => bushing.update(NaN));
assert.deepEqual(values(bushing.state(1.5)), before);
assert.deepEqual(bushing.force(), before.slice(0, 3));
assert.deepEqual(bushing.torque(), before.slice(3, 6));
await assert.rejects(createLinkBushing(source, { type: "revolute" }));

// ArchiveOut and ArchiveIn: the restored bushing evaluates alike; a damaged archive is refused unchanged.
const bytes = bushing.checkpoint();
const other = await make(1);
other.restore(bytes);
other.update(0.37);
assert.deepEqual(values(other.state(1.5)), before);
const damaged = bytes.slice();
damaged[0] = 9;
assert.throws(() => other.restore(damaged));
assert.throws(() => other.restore(new Uint8Array(4097)));
assert.deepEqual(values(other.state(1.5)), before);
console.log(`link bushing: ${rows.length} rows, worst ${worst.toExponential(2)}`);
