// Replay core-update-flags.csv through Wasm: integer results, exact.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { UPDATE_FLAGS, updateFlags } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-update-flags.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const named = [UPDATE_FLAGS.NONE, UPDATE_FLAGS.DYNAMICS, UPDATE_FLAGS.JACOBIANS, UPDATE_FLAGS.VISUAL_ASSETS,
    UPDATE_FLAGS.UPDATE_ALL, UPDATE_FLAGS.UPDATE_ALL_NO_VISUAL, 8, 255];
assert.equal(rows.length, 64);
for (const [i, row] of rows.entries()) {
    const [a, b] = [named[Math.floor(i / 8)], named[i % 8]];
    assert.deepEqual(row.slice(0, 2), [a, b]);
    const actual = [await updateFlags(module, "or", a, b), await updateFlags(module, "and", a, b),
        await updateFlags(module, "xor", a, b), await updateFlags(module, "not", a),
        Number(await updateFlags(module, "has", a, b))];
    assert.deepEqual(actual, row.slice(2, 7), `row ${i}`);
}
for (const args of [["or", 256, 0], ["and", 0, -1], ["xor", 1.5, 0], ["nand", 1, 1], ["has", 1, NaN]]) {
    await assert.rejects(updateFlags(module, ...args), RangeError);
}
const { exports: wasm } = await WebAssembly.instantiate(module);
assert.equal(wasm.update_flags(5, 1, 1), -1);
assert.equal(wasm.update_flags(0, 256, 1), -1);
console.log(`core-update-flags: ${rows.length} rows, Wasm matches`);
