// GetMotorNumTurns and GetMotorAngleWrapped through WebAssembly: the table and comparisons of motor_angle_parts.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { motorAngleParts } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("motor-angle-parts.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 121);
for (const [, angle, turns, compiled] of rows) {
    const quirk = await motorAngleParts(module, angle, { compiledQuirks: true });
    assert.deepEqual([quirk.turns, quirk.wrapped], [turns, compiled]);
    const { wrapped } = await motorAngleParts(module, angle);
    assert.ok(wrapped >= -Math.PI && wrapped <= Math.PI);
    const whole = (compiled - wrapped) / (2 * Math.PI);
    assert.ok(Math.abs(whole - Math.round(whole)) < 1e-12);
}
for (const bad of [NaN, Infinity]) await assert.rejects(motorAngleParts(module, bad), RangeError);
await assert.rejects(motorAngleParts(module, 2 * Math.PI * 3e9), RangeError);
await assert.rejects(motorAngleParts(module, 1, { compiledQuirks: 1 }), RangeError);
console.log(`motor angle parts: ${rows.length} rows exact`);
