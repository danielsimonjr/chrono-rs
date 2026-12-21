import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createPid, createPathSteering } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("controller-steering.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const path = "6 9\n" + [
    [-30, 0, 0], [15, 0, 0.1], [45, 4.825, 0.1], [70, 4.825, 0.1], [95, 0.2, 0.1], [210, 0.2, 0.1],
].map(([x, y, z]) => [x, y, z, x - 25/3, y, z, x + 25/3, y, z].join(" ")).join("\n");

assert.equal(rows.length, 122);
for (const rear of [false, true]) {
    const steer = await createPathSteering(module, path, {
        lookahead: rear ? -5 : 5, rear, gains: [0.5, 0.025, 0.0625],
    });
    const speed = await createPid(module, 0.4, 0.125, 0.03125);
    for (let i = 0; i <= 60; ++i) {
        const row = rows[i + (rear ? 61 : 0)];
        assert.deepEqual(row.slice(0, 3), [Number(rear), i, Number(i === 0 || i === 30)]);
        const pose = { position: row.slice(5, 8), rotation: row.slice(8, 12) };
        if (row[2]) {
            steer.reset(pose);
            speed.reset();
        }
        const { sentinel, target, error, raw, steering } = steer.advance(pose, row[4]);
        const clipped = speed.updateLimited(row[12], row[3]);
        const actual = [...sentinel, ...target, error, raw, steering, speed.output(), clipped];
        assert.equal(actual.length, 11);
        actual.forEach((value, j) => assert.ok(Math.abs(value - row[13 + j]) < 1e-11,
            `rear=${rear}, step ${i}, field ${j}: ${value} vs ${row[13+j]}`));
    }
}

const speed = await createPid(module, 0, 1, 0);
assert.equal(speed.updateLimited(4, 1), 1);
assert.equal(speed.output(), 2);
assert.throws(() => speed.updateLimited(8, 2, 1, -1), RangeError);
assert.throws(() => speed.updateLimited(8, 2, 0, Infinity), RangeError);
assert.equal(speed.updateLimited(8, 1, 0, 1.5), 1.5);
assert.equal(speed.updateLimited(-6, 2), 1);

for (const options of [{ gains: [1, 0] }, { lookahead: Infinity }, { rear: 1 }, { closed: null }]) {
    await assert.rejects(createPathSteering(module, path, options), RangeError);
}
await assert.rejects(createPathSteering(module, "1 3\n0 0 0"), RangeError);
const line = "2 3\n-10 0 0\n10 0 0";
const a = await createPathSteering(module, line, { gains: [1, 1, 1] });
const b = await createPathSteering(module, line, { gains: [1, 1, 1] });
const pose = { position: [0, 1, 0], rotation: [1, 0, 0, 0] };
assert.deepEqual(a.advance(pose, 0.5), b.advance(pose, 0.5));
assert.throws(() => a.advance(pose, 0), RangeError);
assert.throws(() => a.reset({ ...pose, rotation: [0, 0, 0, 0] }), RangeError);
assert.throws(() => a.advance({ ...pose, position: [0, 0, 0] }, Number.MIN_VALUE), RangeError);
assert.deepEqual(a.advance(pose, 0.5), b.advance(pose, 0.5));
