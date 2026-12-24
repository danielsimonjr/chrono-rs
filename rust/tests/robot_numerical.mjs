import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createNumericalArm } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("robot-numerical.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 46);
const frame = row => ({ position: row.slice(3, 6), rotation: row.slice(6, 10) });
function close(actual, expected, tol) {
    assert.equal(actual.length, expected.length);
    actual.forEach((v, i) => assert.ok(Math.abs(v - expected[i]) < tol, v + " vs " + expected[i]));
}
function checkFrame(actual, row, tol) {
    close([...actual.position, ...actual.rotation], row.slice(3, 10), tol);
}
for (const n of [1, 3, 6, 7]) {
    const select = kind => rows.filter(row => row[0] === n && row[1] === kind);
    const arm = await createNumericalArm(module, select(0).map(frame));
    assert.equal(arm.dof, n);
    for (const row of select(1)) checkFrame(arm.forward(row.slice(10), row[2]), row, 2e-12);
    const [ik] = select(2);
    const seed = new Float64Array(n);
    if (n === 3) seed[1] = -0.25;
    if (n === 7) seed[6] = 0.195;
    const options = { tolerance: 1e-8, maxIterations: n === 1 ? 3 : 20 };
    if (n === 1) {
        assert.throws(() => arm.inverse(frame(ik), seed, options), /converge/);
        options.substeps = 24;
    }
    const q = arm.inverse(frame(ik), seed, options);
    close(q, ik.slice(10), 1e-6);
    checkFrame(arm.forward(q), ik, 3e-8);
}
const home = { position: [0, 0, 0], rotation: [1, 0, 0, 0] };
await assert.rejects(createNumericalArm(module, [home]));
await assert.rejects(createNumericalArm(module, [home, { ...home, rotation: [0, 0, 0, 0] }]));
const arm = await createNumericalArm(module, [home, home]);
assert.throws(() => arm.forward([]));
assert.throws(() => arm.forward([0], 2));
assert.throws(() => arm.forward([NaN]));
assert.throws(() => arm.inverse({ ...home, position: [1, 0, 0] }, [0]), /converge/);
assert.throws(() => arm.inverse(home, [0], { maxIterations: 10001 }));
assert.deepEqual(arm.inverse(home, [0]), [0]);
