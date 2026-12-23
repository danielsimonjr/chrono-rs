// The rotational torque functors of ChForceFunctors through Wasm, against
// src/tests/rust/utils-torque-functors.sh: torques to the bit, exportJSON
// byte for byte.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createTorqueFunctors } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"
));
const rows = (await readFile(new URL("utils-torque-functors.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const t = await createTorqueFunctors(module);
const K = [[-0.5, -40], [0, 0], [0.2, 10], [0.6, 50]];
const C = [[-2, -30], [-0.5, -5], [0.5, 4], [3, 20]];
const nk = t.nonlinearSpringTorque(1.5);
K.forEach(([x, y]) => nk.addPointK(x, y));
const nc = t.nonlinearDamperTorque();
C.forEach(([x, y]) => nc.addPointC(x, y));
const nsd = t.nonlinearSpringDamperTorque(-0.75);
K.forEach(([x, y]) => nsd.addPointK(x, y));
C.forEach(([x, y]) => nsd.addPointC(x, y));
const f = [t.linearSpringTorque(120, 2.5), nk, t.linearDamperTorque(8.5), nc, t.linearSpringDamperTorque(90, 4, -1), nsd,
    t.linearSpringDamperTorque(1e17, 2e-6, -1.5e-7), t.linearSpringDamperTorque(1.25e22, 123456789012345680000.0, 3.0000000000000004e-5)];
let compared = 0;
for (const step of [0, 1]) {
    if (step === 1) {
        f[0].setSpringCoefficient(75);
        f[0].setPreload(-3);
        f[1].setPreload(0.5);
        f[1].addPointK(1.0, 90);
        f[2].setDampingCoefficient(2);
        f[3].addPointC(5, 26);
        f[4].setSpringCoefficient(60);
        f[4].setDampingCoefficient(6);
        f[4].setPreload(2);
        f[5].setPreload(1.25);
        f[5].addPointK(-1, -100);
        f[5].addPointC(0, 0);
    }
    for (const r of rows.filter(r => r[0] === step)) {
        assert(Object.is(f[r[1]].evaluate(0.25, r[2], r[3], r[4]), r[5]), `${r}`);
        compared++;
    }
}
assert.equal(compared, 160);
for (const r of rows.filter(r => r[0] === 2)) {
    const text = String.fromCharCode(...r.slice(2));
    // Functor 7: rapidjson's Grisu2 digits are not the shortest; compare values.
    if (r[1] === 7) assert.deepEqual(JSON.parse(f[7].exportJSON()), JSON.parse(text));
    else assert.equal(f[r[1]].exportJSON(), text);
}
// Refused calls leave the functor unchanged.
const before = f.map(x => x.exportJSON());
assert.throws(() => f[0].setDampingCoefficient(1), RangeError);
assert.throws(() => f[0].addPointK(1, 1), RangeError);
assert.throws(() => f[1].addPointK(0.2, 99), RangeError);
assert.throws(() => f[2].setPreload(NaN), RangeError);
assert.throws(() => f[4].setSpringCoefficient(Infinity), RangeError);
assert.deepEqual(f.map(x => x.exportJSON()), before);
// All tables of the registry share 100,000 points, so one call stays far
// below 96 MiB, the JSON text of the largest table included.
t.clear();
const big = t.nonlinearSpringDamperTorque();
for (let i = 0; i < 60_000; i++) big.addPointK(i, i);
for (let i = 0; i < 40_000; i++) big.addPointC(i, -i);
assert.throws(() => big.addPointC(1e6, 0), RangeError);
const other = t.nonlinearDamperTorque();
assert.throws(() => other.addPointC(0, 0), RangeError);
assert.equal(big.evaluate(0, 0, 70_000, 50_000), -59_999 + 39_999);
assert.ok(big.exportJSON().length > 1_000_000);
assert.ok(t.memoryBytes() < 96 * 1024 * 1024);
// The registry holds 256 functors.
t.clear();
for (let i = 0; i < 256; i++) t.linearDamperTorque(i);
assert.throws(() => t.linearDamperTorque(1), RangeError);
assert.ok(t.memoryBytes() < 96 * 1024 * 1024);
console.log(`utils_torque_functors: ${compared} torques and ${f.length} JSON texts, largest error 0`);
