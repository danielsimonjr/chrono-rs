// ChInteractiveDriver replayed through Wasm from the real class. The CSV is the file that the native test reads
// (interactive_driver.rs). Tolerance: 1e-15 relative to max(1, |value|).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { runInteractiveDriver } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const instances = [];
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    instances.push(result.exports ?? result.instance.exports);
    return result;
};
const rows = (await readFile(new URL("interactive-driver.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const TOLERANCE = 1e-15;
let worst = 0;
for (const c of [0, 1]) {
    const list = rows.filter(r => r[0] === c);
    const result = await runInteractiveDriver(module, list.map(r => ({ action: r[1], count: r[2], arg: r[3] })));
    assert.equal(result.length, list.length);
    list.forEach((r, i) => {
        result[i].numbers.forEach((a, k) => {
            const e = r[4 + k];
            const error = Math.abs(a - e) / Math.max(1, Math.abs(e));
            worst = Math.max(worst, error);
            assert.ok(error <= TOLERANCE, `case ${c} row ${i} number ${k}: ${a} vs ${e}`);
        });
    });
}
// Rejections: an internal step of zero, an unknown action or mode, a NaN advance, too much work.
await assert.rejects(runInteractiveDriver(module, [{ action: 14, arg: 0 }]));
await assert.rejects(runInteractiveDriver(module, [{ action: 17 }]));
await assert.rejects(runInteractiveDriver(module, [{ action: 9, arg: 3 }]));
await assert.rejects(runInteractiveDriver(module, [{ action: 8, arg: NaN }]));
await assert.rejects(runInteractiveDriver(module, [{ action: 8, arg: 2 ** 24 * 1e-3 }]));
await assert.rejects(runInteractiveDriver(module, [{ action: 2, count: 2 ** 24 + 1 }]));
// A rejected script leaves the shared buffer as it was: it still holds the script.
{
    const { exports: raw } = await WebAssembly.instantiate(module, {});
    const script = [0, 2, 0, 17, 1, 0];
    const at = raw.mesh_values(script.length) >>> 0;
    new Float64Array(raw.memory.buffer, at, script.length).set(script);
    assert.equal(raw.interactive_driver_script(), 0);
    assert.deepEqual(Array.from(new Float64Array(raw.memory.buffer, raw.output_buffer() >>> 0, script.length)), script);
    assert.equal(raw.interactive_driver_script(), 0);
}
// The largest accepted work: 1.6e7 sub-steps in one advance (below 2^24 with its run), then 2^24 key presses.
const [long] = await runInteractiveDriver(module, [{ action: 8, arg: 16000 }]);
assert.equal(long.inputs.steering, 0);
const [presses] = await runInteractiveDriver(module, [{ action: 0, count: 2 ** 24 }]);
assert.equal(presses.targets.throttle, 1);
WebAssembly.instantiate = instantiate;
for (const wasm of instances) assert.ok(wasm.memory.buffer.byteLength < 96 * 2 ** 20);
console.log(`interactive driver through Wasm: ${rows.length} rows, largest relative error ${worst.toExponential(3)}`);
