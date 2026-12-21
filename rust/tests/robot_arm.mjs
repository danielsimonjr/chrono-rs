import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createIndustrialArm, createJointTrajectory, createSphericalArm } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const lengths = [0.18, 0.25, 0.317, 0.258];
const x = 0.25, y = -0.1875;
const base = {
    position: [0.125, -0.5, 1.25],
    rotation: [Math.cos(x) * Math.cos(y), Math.sin(x) * Math.cos(y),
        Math.cos(x) * Math.sin(y), Math.sin(x) * Math.sin(y)],
};
const arms = [await createIndustrialArm(source, { lengths }), await createIndustrialArm(source, { lengths, base })];
const rows = (await readFile(new URL("robot-arm.csv", import.meta.url), "utf8")).trim().split("\n");
assert.equal(rows.length, 50);
function compare(actual, expected, label) {
    assert.equal(actual.length, expected.length);
    actual.forEach((v, j) => assert.ok(Math.abs(v - expected[j]) < 1e-10,
        label + " field " + j + " got " + v + " expected " + expected[j]));
}
for (const [i, line] of rows.entries()) {
    const r = line.split(",").map(Number);
    assert.equal(r.length, 38);
    assert.equal(r[0], Math.floor(i / 25));
    const s = arms[r[0]].sample(r.slice(1, 7));
    const sign = Math.sign(s.tool.rotation.reduce((sum, v, j) => sum + v * r[16 + j], 0));
    compare([...s.compensation, ...s.tool.position, ...s.tool.rotation.map(v => sign * v),
        ...s.centers.flat()], r.slice(7), "pose " + i);
}

const home = Array(6).fill(0);
const move = await createJointTrajectory(source, {
    duration: 2, waypoints: [home, [0.2, 0.4, -0.6, 0.1, 0.3, -0.2]], law: "poly345",
});
const arm = arms[0];
const geometry = await createSphericalArm(source, { frames: arm.frames, verticalAngles: [0, Math.PI / 2] });
const q = move.evaluate(1);
compare(q, [0.1, 0.2, -0.3, 0.05, 0.15, -0.1], "halfway");
const { tool } = arm.sample(q);
const pose = geometry.forward(q);
compare(pose.position, tool.position, "position");
compare(pose.rotation, tool.rotation, "orientation");
compare(arm.sample(home).compensation, [0, 7.774425, 7.774425, 0, 0, 0], "home");
const doubled = await createIndustrialArm(source, { lengths, masses: Array(6).fill(2) });
compare(doubled.sample(q).compensation, arm.sample(q).compensation.map(t => 2 * t), "mass scaling");
compare(arm.sample(q, [0, 0, 0]).compensation, home, "no gravity");
assert.throws(() => arm.sample([1, 2]), RangeError);
assert.throws(() => arm.sample(home, [NaN, 0, 0]), RangeError);
await assert.rejects(createIndustrialArm(source, { lengths: [-1, 1, 1, 1] }), RangeError);
await assert.rejects(createIndustrialArm(source, { lengths, masses: home }), RangeError);
