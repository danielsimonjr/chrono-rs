import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createScara } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("robot-scara.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const lengths = [0.5, 1, 0.75, 0.25, 0.125];
const points = [[0, 0], [1, 0], [1.75, 0], [1.75, -0.25], [1.875, -0.25]];
function frames(setup) {
    return points.map(([x, z], i) => {
        if (setup === 1) {
            return { position: [x + 0.5, -0.25 + 0.96*z, 0.5 + 0.28*z], rotation: [0.8, -0.6, 0, 0] };
        }
        if (setup === 2) {
            const t = i === 4 ? 0.375/2 : 0;
            const c = Math.cos(t), s = Math.sin(t);
            return { position: [-0.25 + 0.28*x, 0.5 + 0.96*x, 0.5 + z],
                rotation: [0.8*c, 0.8*s, 0.6*s, 0.6*c] };
        }
        return { position: [x, 0, z], rotation: [1, 0, 0, 0] };
    });
}
function near(actual, expected) {
    assert.equal(actual.length, expected.length);
    actual.forEach((v, i) => assert.ok(Math.abs(v - expected[i]) < 1e-12, `${v} vs ${expected[i]}`));
}
assert.equal(rows.length, 18);
for (let setup = 0; setup < 3; setup++) {
    const robot = await createScara(module, { frames: frames(setup), lengths });
    const right = await createScara(module, { frames: frames(setup), lengths });
    robot.setCompiledQuirks(true);
    for (const row of rows.slice(6*setup, 6*setup+6)) {
        assert.equal(row.length, 27);
        assert.equal(row[0], setup);
        const pose = robot.forward(row.slice(1, 5));
        near(pose.position, row.slice(5, 8));
        near(pose.rotation, row.slice(8, 12));
        const target = { position: row.slice(12, 15), rotation: row.slice(15, 19) };
        near(robot.inverse(target), row.slice(19, 23));
        near(robot.inverse(target, false), row.slice(23));
        // The compiled result loses the sign of the tool turn (IndustrialKinematicsSCARA.cpp:81) and the travel of a
        // home tool that is turned about x (:98). The default does not. Row 5 is out of reach.
        if (row !== rows[6*setup + 5]) for (const elbow of [true, false]) {
            const tool = right.forward(right.inverse(target, elbow));
            near(tool.position, target.position);
            const dot = tool.rotation.reduce((sum, v, i) => sum + v * target.rotation[i], 0);
            near(tool.rotation.map(v => v * Math.sign(dot)), target.rotation);
        }
    }
}
const home = frames(0);
const bad = { position: [0, 0, 0], rotation: [0, 0, 0, 0] };
for (const changes of [
    { lengths: [1, 0, 1, 1, 1] }, { lengths: [1, 1, 1, 1, Infinity] },
    { lengths: [] }, { frames: home.slice(1) }, { frames: [bad, ...home.slice(1)] },
]) {
    await assert.rejects(createScara(module, { frames: home, lengths, ...changes }), RangeError);
}
const robot = await createScara(module, { frames: home, lengths });
assert.throws(() => robot.inverse(bad), RangeError);
assert.throws(() => robot.inverse(home[4], 1), RangeError);
assert.throws(() => robot.forward([1, 2, 3]), RangeError);
assert.throws(() => robot.forward([0, 0, NaN, 0]), RangeError);
near(robot.forward([0, 0, 0, 0]).position, home[4].position);
console.log("SCARA tool poses and both elbow branches matched 18 C++ samples");
