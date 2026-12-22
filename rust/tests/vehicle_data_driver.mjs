// Replay vehicle-data-driver.csv (ChDataDriver) through the Wasm exports.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createDataDriver } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("vehicle-data-driver.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
// Same bound as the native replay: interpolation of values below 10.
const TOL = 1e-14;

// Identical to TEXTS in the generator and in vehicle_data_driver.rs.
const TEXTS = [
    "0 0 0 0 0\n\n1 0.5 0.25 0 0.5x\n2.5 -0.5 1 0 1\n3 0 0\n4 1 1 1 1\n",
    "0 0.1 0 1\n1 0.2 0.5 0 7 8\n2 -0.3 1 0\n3 abc 0 0\n4 1 1 1\n",
    "+0 1.5 -0.25 2 -1\n.5 -2 1e-1 5. 0.75\n1.25E+0 0 0.5 0.5 0.5\n",
    "0 0 0 0\n1 1 1 1\n   \n2 0 0 0\n",
    "0 0 0 0\n1 1 1 1\n",
    "0 0 0.5 0\r\n1 0.5 1 0\r\n\r\n2 1 1 1\r\n",
    "0 0 0 0 0\n1 0 1 0 1\n2 0 1e999 0 0\n3 0 0 0 0\n",
    "0 0 0 0\n1 0.2 0.4 0\n1 0.6 0.8 0.2\n2 1 1 1\n",
    "0 0 0 0 0\n1 0 1 0 1\n2 0 1e 0 0\n3 0 0 0 0\n",
    "0 0 0 0\n1 inf 0 0\n2 0 0 0\n",
    "0 0 0 0 0\n1 0x1 0 0 0\n",
    "+.5 -.5e1 1.e-1 1e-400\n\v1\f 2 3 4\n",
    "0 0 0 0 0\n2 1 1 1 1\n1 0.5 0.5 0.5 0.5\n3 1 0 0 0\n",
];
const ENTRIES = [[2, 0.5, 0.5, 0, 0], [0, 0, 0, 1, 1], [1, -0.5, 1, 0, 0], [1, 0.25, 0.75, 0.25, 0.5], [3, 1, 0, 0, 0.25]];

const drivers = [];
for (let c = 0; c < TEXTS.length; ++c) {
    // The table is the result of Chrono on Linux, where the empty CRLF line
    // of case 5 ends the read: compiledQuirks.
    drivers.push(await createDataDriver(module, TEXTS[c], { automatic: c % 2 === 1, compiledQuirks: true }).catch(e => {
        assert.ok(e instanceof RangeError);
        return null;
    }));
}
drivers.push(await createDataDriver(module, ENTRIES, { sorted: false }));
const entries = drivers.map(d => d?.entries() ?? []);

let worst = 0;
for (const [c, kind, i, ...values] of rows) {
    if (kind === 2) {
        assert.equal(entries[c].length, i, `case ${c}`);
        continue;
    }
    let actual;
    if (kind === 0) {
        actual = entries[c][i];
    } else {
        const u = drivers[c].synchronize(values[0]);
        actual = [values[0], u.steering, u.throttle, u.braking, u.clutch];
    }
    actual.forEach((a, j) => {
        const err = Math.abs(a - values[j]);
        assert.ok(err <= TOL, `case ${c}, kind ${kind}, index ${i}, field ${j}: ${a} vs ${values[j]}`);
        worst = Math.max(worst, err);
    });
}
assert.equal(rows.length, 230);

// The default skips the empty CRLF line of case 5, as the C++ comment
// states and as Chrono reads the file on Windows; other cases read the same.
for (let c = 0; c < TEXTS.length; ++c) {
    const automatic = c % 2 === 1;
    const read = await createDataDriver(module, TEXTS[c], { automatic }).then(d => d.entries(), () => []);
    assert.deepEqual(read, c === 5 ? [[0, 0, 0.5, 0, 0], [1, 0.5, 1, 0, 0], [2, 1, 1, 1, 0]] : entries[c], `case ${c}`);
}
await assert.rejects(createDataDriver(module, TEXTS[5], { compiledQuirks: 1 }), RangeError);
await assert.rejects(createDataDriver(module, "x 0 0 0\n1 0 0 0", { automatic: true }), RangeError);
await assert.rejects(createDataDriver(module, [[0, 0, NaN, 0, 0]]), RangeError);
await assert.rejects(createDataDriver(module, [[0, 0, 0, 0]]), RangeError);
await assert.rejects(createDataDriver(module, []), RangeError);
assert.throws(() => drivers[13].synchronize(NaN), RangeError);
// A file of short lines past 2^18 entries is rejected, and two drivers at
// the limit stay under the 96 MiB budget of one call.
{
    const raw = (await WebAssembly.instantiate(module, {})).exports;
    const fill = text => {
        const b = Buffer.from(text);
        const p = raw.input_buffer(b.length);
        new Uint8Array(raw.memory.buffer, p, b.length).set(b);
    };
    fill("0 0 0 0\n".repeat(2 ** 18 + 1));
    assert.equal(raw.data_driver_init(false, true, true, false), 0);
    fill("0 0 0 0\n".repeat(2 ** 18));
    for (let i = 0; i < 2; ++i) assert.equal(raw.data_driver_init(false, true, true, false), 2 ** 18);
    assert.equal(raw.data_driver_entries(), 5 * 2 ** 18);
    assert.ok(raw.memory.buffer.byteLength <= 96 * 2 ** 20, `${raw.memory.buffer.byteLength} bytes`);
}
await assert.rejects(createDataDriver(module, Array(2 ** 18 + 1).fill([0, 0, 0, 0, 0])), RangeError);
// The simple car accepts steering in [-1, 1] and pedals in [0, 1]: its
// playback rejects other values when it reads the file, as before the
// ChDataDriver port, instead of failing at every later step.
{
    const raw = (await WebAssembly.instantiate(module, {})).exports;
    const fill = text => {
        const b = Buffer.from(text);
        const p = raw.input_buffer(b.length);
        new Uint8Array(raw.memory.buffer, p, b.length).set(b);
    };
    assert.ok(raw.car_init(0, 0, 0, 0, 0, 1));
    const load = text => (fill(text), raw.car_driver(true, false, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0));
    assert.ok(load("0 0 0.1 0\n1 0 0.2 0"));
    assert.ok(!load("0 0 50 0\n1 0 0.2 0"));
    assert.ok(!load("0 0 0.1 -3\n1 0 0.2 0"));
    assert.ok(!load("0 1.5 0.1 0\n1 0 0.2 0"));
}
console.log(`vehicle-data-driver: ${rows.length} rows, largest error ${worst}`);
