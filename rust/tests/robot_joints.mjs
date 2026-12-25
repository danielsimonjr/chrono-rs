import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createJointTrajectory } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("robot-joints.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 152);
const waypoints = [[1, -2, 0.5], [4, 2, 0.5], [4, 2, -1.5], [2, 4, -0.5]];
for (const [id, law] of ["linear", "poly345", "constAcc", "cycloidal"].entries()) {
    for (const manual of [0, 1]) {
        const trajectory = await createJointTrajectory(source, {
            duration: 10, waypoints, law, durations: manual ? new Float64Array([2, 3, 5]) : undefined,
        });
        const cases = rows.filter(row => row[0] === id && row[1] === manual);
        assert.equal(cases.length, 19);
        for (const row of cases) {
            assert.deepEqual(trajectory.durations, row.slice(3, 6));
            assert.deepEqual(trajectory.cumulative, row.slice(7, 7 + row[6]));
            const expected = row.slice(7 + row[6]);
            const sample = trajectory.sample(row[2]);
            assert.deepEqual(trajectory.evaluate(row[2]), sample.map(s => s[0]));
            assert.equal(sample.flat().length, 12);
            sample.flat().forEach((v, i) => {
                const tol = i % 4 === 3 ? 1e-8 : 1e-12;
                assert.ok(Math.abs(v - expected[i]) < tol, [law, manual, row[2], i, v, expected[i]].join(","));
            });
        }
        assert.throws(() => trajectory.evaluate(NaN), RangeError);
    }
}

const options = { duration: 1, waypoints: [[3], [3], [4]] };
const hold = await createJointTrajectory(source, { ...options, durations: [0.5, 0.5] });
assert.deepEqual(hold.evaluate(0.25), [0]);
assert.deepEqual(hold.evaluate(0.75), [0.5]);
assert.deepEqual(hold.evaluate(1), [0]);
for (const invalid of [{}, { durations: [1] }, { durations: [0, 1] }, { durations: [0.5, 1] },
    { waypoints: [[0], [1, 2]] }, { waypoints: [[1], [Infinity]] }, { waypoints, law: "unknown" }]) {
    await assert.rejects(createJointTrajectory(source, { ...options, ...invalid }), RangeError);
}

// The largest motion takes less than 96 MiB over two calls and a sample; one more waypoint fails.
{
    const instance = await WebAssembly.instantiate(source, {}), wasm = instance.exports ?? instance;
    const create = (count, width) => {
        const at = wasm.mesh_values(count * width) >>> 0;
        new Float64Array(wasm.memory.buffer, at, count * width).forEach((_, i, a) => { a[i] = i % 11; });
        return wasm.joint_trajectory_create(1, count, width, 0);
    };
    for (const [count, width] of [[26666, 15], [400, 1000]]) {
        assert.ok(create(count, width) > 0 && create(count, width) > 0 && wasm.joint_trajectory_sample(0.5) > 0);
        assert.equal(create(count + 1, width), 0);
    }
    const size = wasm.memory.buffer.byteLength;
    assert.ok(size < 96 * 2 ** 20, `${size} bytes`);
    console.log(`robot-joints memory: ${(size / 2 ** 20).toFixed(1)} MiB`);
}
