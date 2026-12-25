// Compare positions and signed WXYZ rotations from TrajectoryInterpolatorOperationSpace.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createPoseTrajectory } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("robot-pose.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const waypoints = [
    { position: [0, 0, 0], rotation: [1, 0, 0, 0] },
    { position: [1, 0, 0], rotation: [0.8, 0.6, 0, 0] },
    { position: [1, 2, 0], rotation: [0.5, 0.5, 0.5, -0.5] },
    { position: [1, 2, -2], rotation: [-0.6, 0, 0.8, 0] },
    { position: [-2, 2, -2], rotation: [0.8, 0, 0, -0.6] },
];
const laws = ["linear", "poly345", "constAcc", "cycloidal"];
assert.equal(rows.length, 117);
for (let i = 0; i < 9; i++) {
    const path = await createPoseTrajectory(module, {
        waypoints, duration: 4, durations: i % 2 ? new Float64Array([1, 0.5, 1.5, 1]) : undefined,
        position: ["line", "bspline2", "bezier"][i % 3],
        rotation: ["bspline1", "bspline2", "squad"][Math.floor(i / 3)],
        law: laws[i % 4], piecewise: i % 8 >= 4,
        // As compiled the law of the position has no effect.
        positionLaw: laws[(i + 1) % 4], positionPiecewise: (i + 1) % 8 >= 4, compiledQuirks: true,
    });
    assert.equal(path.duration, 4);
    assert.deepEqual(path.cumulative, i % 2 ? [] : [0, 0.5, 1.5, 2.5, 4]);
    for (const row of rows.slice(13 * i, 13 * (i + 1))) {
        assert.equal(row.length, 18);
        assert.deepEqual(path.durations, row.slice(5, 9));
        const time = row[4], u = path.parameter(time), v = path.rotationParameter(time);
        const { position, rotation } = path.evaluate(time);
        [u, v, ...position, ...rotation].forEach((value, j) => assert.ok(
            Math.abs(value - row[9 + j]) < 1e-12, `case ${i} time ${time}: ${value} vs ${row[9 + j]}`));
    }
    assert.throws(() => path.evaluate(NaN), RangeError);
    assert.throws(() => path.parameter("1"), RangeError);
}
// The position follows its own law; as compiled it follows that of the rotation.
for (const compiledQuirks of [false, true]) {
    const path = await createPoseTrajectory(module, {
        waypoints: waypoints.slice(0, 2), duration: 4, positionLaw: "poly345", compiledQuirks });
    const u = compiledQuirks ? 0.25 : 53 / 512; // 10 s^3 - 15 s^4 + 6 s^5 at s = 1/4
    assert.ok(Math.abs(path.parameter(1) - u) < 1e-15);
    assert.ok(Math.abs(path.rotationParameter(1) - 0.25) < 1e-15);
    assert.ok(Math.abs(path.evaluate(1).position[0] - u) < 1e-15);
    assert.throws(() => path.rotationParameter(NaN), RangeError);
}
for (const invalid of [
    { duration: 0 }, { durations: [1, 3] }, { durations: [1, 1, 1, 2] }, { durations: [2, 1, 1, 0] },
    { position: "squad" }, { rotation: "line" }, { piecewise: 1 }, { law: "unknown" }, { positionLaw: "unknown" },
    { positionPiecewise: 1 }, { compiledQuirks: 1 }, { knot: 2 },
    { waypoints: [waypoints[0], waypoints[0]] }, { waypoints: waypoints.slice(0, 2), rotation: "bspline2" },
    { waypoints: [waypoints[0], { ...waypoints[1], rotation: [1, 1, 1, 0] }] },
]) {
    await assert.rejects(createPoseTrajectory(module, { waypoints, duration: 4, ...invalid }), RangeError);
}
console.log("TrajectoryInterpolatorOperationSpace: 117 poses and validation passed");
