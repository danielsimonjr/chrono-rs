// The suspension test rig drivers replayed through Wasm from the real Chrono classes. The CSV is the file that
// the native test reads (suspension_rig_drivers.rs). Tolerance: 1e-13 relative to max(1, |value|).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

// Keep the instance of createSystem, to read the size of its memory.
const instances = [];
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    instances.push(result.exports ?? result.instance.exports);
    return result;
};
const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
WebAssembly.instantiate = instantiate;
const memoryBytes = () => instances[0].memory.buffer.byteLength;
const TABLES = ["../../data/vehicle/generic/suspensionTest/ST_inputs.dat",
    "../../data/vehicle/hmmwv/suspensionTest/ST_inputs.dat", "../../data/vehicle/mtv/suspensionTest/ST_inputs.dat",
    "../../data/vehicle/uaz/suspensionTest/ST_inputs.dat", "suspension_rig_steering.dat"];
const table = i => readFile(new URL(TABLES[i], import.meta.url), "utf8");
const rows = (await readFile(new URL("suspension-rig-drivers.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const TOLERANCE = 1e-13;

// One call to Wasm runs a whole driver: group the rows of each driver, which are consecutive.
const groups = new Map();
for (const r of rows) {
    const key = r.slice(0, 4).join(" ");
    if (!groups.has(key)) groups.set(key, []);
    groups.get(key).push(r);
}
let worst = 0;
const counts = [0, 0];
for (const [key, list] of groups) {
    const [kind, index, axles, delay] = list[0];
    const head = kind === 0 ? 4 : 7;
    const result = kind === 0
        ? world.suspensionRigData(await table(index), axles, delay, list.map(r => r[4]))
        : world.suspensionRigInteractive(axles, delay, list.map(r => ({ action: r[4], count: r[5], arg: r[6] })));
    assert.equal(result.length, list.length, key);
    list.forEach((r, i) => {
        counts[kind]++;
        const expected = r.slice(head);
        assert.equal(result[i].numbers.length, expected.length, key);
        result[i].numbers.forEach((a, k) => {
            const error = Math.abs(a - expected[k]) / Math.max(1, Math.abs(expected[k]));
            worst = Math.max(worst, error);
            assert.ok(error <= TOLERANCE, `${key} row ${i} number ${k}: ${a} vs ${expected[k]}`);
        });
    });
}
assert.deepEqual(counts, [540, 112]);

// Rejections: no axles, too many axles, a bad action, too many repeats, a table above 1 MiB, and an output above
// 2^22 numbers. The largest accepted call, a table of 64 axles just below 1 MiB and 16131 times, stays below
// 96 MiB of Wasm memory.
const hmmwv = await table(1);
assert.throws(() => world.suspensionRigData(hmmwv, 0, 0, [0]));
assert.throws(() => world.suspensionRigData(hmmwv, 65, 0, [0]));
assert.throws(() => world.suspensionRigInteractive(2, 0, [{ action: 14 }]));
assert.throws(() => world.suspensionRigInteractive(2, 0, [{ action: 0, count: 2 ** 24 + 1 }]));
assert.equal(world.suspensionRigInteractive(2, 0, [{ action: 2, count: 2 ** 24 }])[0].left[0], 1);
const wide = Array.from({ length: 1500 }, (_, i) => [i, ...new Array(129).fill(0.25)].join(" ")).join("\n");
assert.ok(wide.length <= 2 ** 20 && wide.length > 2 ** 20 - 2 ** 17, `${wide.length}`);
const over = wide + "\n" + "9".repeat(2 ** 20 - wide.length);
assert.equal(over.length, 2 ** 20 + 1);
assert.throws(() => world.suspensionRigData(over, 64, 0, [0]));
const times = Array.from({ length: 16131 }, (_, i) => i / 10);
assert.throws(() => world.suspensionRigData(wide, 64, 0, [...times, 0]));
const largest = world.suspensionRigData(wide, 64, 0, times);
assert.equal(largest.length, 16131);
assert.ok(largest.at(-1).ended && largest.at(-1).left[63] === 0.25);
assert.ok(memoryBytes() < 96 * 2 ** 20, `${memoryBytes()} bytes`);
// A rejected call leaves the shared value buffer as it was, so the next call with a valid table reads the same values.
{
    const ex = instances[0];
    const text = s => {
        const bytes = new TextEncoder().encode(s);
        new Uint8Array(ex.memory.buffer, ex.input_buffer(bytes.length) >>> 0, bytes.length).set(bytes);
    };
    const values = v => new Float64Array(ex.memory.buffer, ex.mesh_values(v.length) >>> 0, v.length).set(v);
    const kept = n => Array.from(new Float64Array(ex.memory.buffer, ex.output_buffer() >>> 0, n));
    const rig = "0 0 0 0\n1 0.1 0.2 0.3\n2 0 0 0\n";
    const numbers = [1, 0, 0.5, 1.5];
    text(rig);
    values(numbers);
    assert.equal(ex.suspension_rig_data(), 16);
    values(numbers);
    text("\xff");
    assert.equal(ex.suspension_rig_data(), 0);
    assert.deepEqual(kept(4), numbers);
    text(rig);
    assert.equal(ex.suspension_rig_data(), 16);
    const script = [2, 1, 0, 0, 1, 0, 14, 1, 0];
    values(script);
    assert.equal(ex.suspension_rig_interactive(), 0);
    assert.deepEqual(kept(script.length), script);
    assert.equal(ex.suspension_rig_interactive(), 0);
}
console.log(`suspension rig drivers through Wasm: ${counts} rows, largest relative error ${worst.toExponential(3)}`);
