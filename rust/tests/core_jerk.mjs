import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createConstantJerk } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-jerk.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n");
assert.equal(rows.length, 173);
const profiles = new Map();
for (const line of rows) {
    const r = line.split(",").map(Number);
    const [mode, q0, q1, v0, v1, a, b, c, feasible] = r;
    const params = { q0, q1, v0, v1, [mode ? "limits" : "times"]: [a, b, c] };
    if (!feasible) {
        await assert.rejects(createConstantJerk(module, params));
        continue;
    }
    const key = JSON.stringify(params);
    if (!profiles.has(key)) profiles.set(key, await createConstantJerk(module, params));
    const motion = profiles.get(key);
    const time = r[21] === r[9] ? motion.duration : r[21];
    const actual = [...motion.times, ...motion.limits, ...motion.reached, ...motion.sample(time)];
    const expected = [...r.slice(9, 21), ...r.slice(22)];
    assert.equal(actual.length, 16);
    actual.forEach((v, i) => assert.ok(Math.abs(v - expected[i]) < 2e-12, line));
}
assert.equal(profiles.size, 8);
const first = profiles.values().next().value;
assert.equal(first.sample(0)[0], 1);
assert.throws(() => first.sample(Infinity));
for (const params of [{}, { times: [2, 1, 0] }, { times: [2, 1, 0.5], limits: [2, 3, 4] },
    { limits: [1, -2, 4] }, { limits: [1, 2, NaN] }, { limits: [1, 2, 4], v0: 2 }]) {
    await assert.rejects(createConstantJerk(module, { q0: 0, q1: 1, ...params }));
}
