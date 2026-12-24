// UpdateFlags of ChUpdateFlags.h through Wasm: the same table as core_update_flags.rs (core-update-flags.csv); the
// 8-bit values match exactly.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { updateFlags } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-update-flags.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 864);
const flags = await updateFlags(module);
const constants = [flags.NONE, flags.DYNAMICS, flags.JACOBIANS, flags.VISUAL_ASSETS, flags.UPDATE_ALL,
    flags.UPDATE_ALL_NO_VISUAL];
const ops = [flags.or, flags.and, flags.xor, a => flags.not(a), (a, b) => Number(flags.hasFlag(a, b)), flags.assignOr,
    flags.assignAnd, flags.assignXor];
for (const [op, a, b, want] of rows) {
    const got = op === -1 ? constants[a] : ops[op](a, b);
    assert.equal(got, want, `${op},${a},${b}`);
}
// Values outside 8 bits are refused.
for (const bad of [256, -1, 1.5, NaN]) assert.throws(() => flags.or(bad, 1));
assert.throws(() => flags.hasFlag(1, 300));
console.log(`update flags: ${rows.length} rows, Wasm matches`);
