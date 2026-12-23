// Replay VehicleObjTag and the ChPart inertia composition through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createVehicleCore } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("vehicle-part.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const core = await createVehicleCore(module);

// Tags are integers: exact. Tensors: 1e-14 of the largest entry of the matrix (at least 1).
const RELATIVE = 1e-14; // largest measured error 3.6e-16 (see vehicle_part.rs)
let worst = 0;
function closeAll(actual, expected, what) {
    assert.equal(actual.length, expected.length);
    const scale = Math.max(1, ...expected.map(Math.abs));
    actual.forEach((a, i) => (worst = Math.max(worst, Math.abs(a - expected[i]) / scale)));
    actual.forEach((a, i) => assert.ok(Math.abs(a - expected[i]) <= RELATIVE * scale,
        `${what} ${i}: ${a} vs ${expected[i]}`));
}

let counts = [0, 0, 0, 0];
const frame = r => ({ position: r.slice(0, 3), rotation: r.slice(3, 7) });
let parts = [];
for (const r of rows) {
    if (r[0] === 0) {
        assert.deepEqual(core.generateTag(r[1], r[2]), { tag: r[3], vehicle: r[4], part: r[5] });
    } else if (r[0] === 1) {
        assert.deepEqual(core.extractTag(r[1]), { vehicle: r[2], part: r[3] });
    } else if (r[0] === 2) {
        closeAll(core.transformInertia(r.slice(1, 4), r.slice(4, 7), r.slice(7, 11), r.slice(11, 15)),
            r.slice(15, 24), "transform");
    } else if (r[0] === 3) {
        if (r[2] === 0) parts = [];
        parts.push({ mass: r[3], com: frame(r.slice(4, 11)), inertia: r.slice(11, 20), transform: frame(r.slice(20, 27)) });
        const last = core.composeInertia(parts).at(-1);
        assert.equal(last.mass, r[27]);
        closeAll(last.weightedCom, r.slice(28, 31), "com");
        closeAll(last.inertia, r.slice(31, 40), "inertia");
    } else {
        continue;
    }
    counts[r[0]]++;
}
assert.deepEqual(counts, [7 * 18, 11, 108, 6]);

// Rejections: out-of-range tags, non-finite values, too many parts, invalid parts.
for (const [v, p] of [[-1, 0], [0x10000, 0], [0.5, 0], [0, NaN]]) assert.throws(() => core.generateTag(v, p), RangeError);
for (const t of [2 ** 31, -(2 ** 31) - 1, 0.5]) assert.throws(() => core.extractTag(t), RangeError);
assert.throws(() => core.transformInertia([NaN, 0, 0], [0, 0, 0], [1, 0, 0, 0], [1, 0, 0, 0]), RangeError);
const part = { mass: 1, com: frame([0, 0, 0, 1, 0, 0, 0]), inertia: [1, 0, 0, 0, 1, 0, 0, 0, 1],
    transform: frame([1, 0, 0, 1, 0, 0, 0]) };
const many = core.composeInertia(Array(1024).fill(part));
assert.equal(many.length, 1024);
assert.equal(many.at(-1).mass, 1024);
assert.throws(() => core.composeInertia(Array(1025).fill(part)), RangeError);
assert.throws(() => core.composeInertia([{ ...part, mass: -1 }]), RangeError);
assert.throws(() => core.composeInertia([{ ...part, com: frame([0, 0, 0, 0, 0, 0, 0]) }]), RangeError);
assert.throws(() => core.composeInertia([]), RangeError);
// The memory stays bounded after the largest accepted composition.
assert.ok(core.composeInertia([part]).length === 1);
console.log(`vehicle-part: largest relative error ${worst}`);
