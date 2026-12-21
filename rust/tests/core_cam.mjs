import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createCam } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-cam.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const followers = [
    { type: "translatingInline", baseRadius: 2, rollerRadius: 0.25 },
    { type: "translatingOffset", baseRadius: 2, rollerRadius: 0.25, offset: -0.375 },
    { type: "translatingFlat", baseRadius: 2 },
    { type: "oscillatingRoller", rollerRadius: 0.25, armLength: 1.5, distance: 3, angle0: 0.75 },
    { type: "oscillatingFlat", offset: 0.375, distance: 3, angle0: 0.75 },
];
const laws = [
    x => {
        const a = 2*x + 0.375;
        return [Math.sin(a)/8 + 1/16, Math.cos(a)/4, -Math.sin(a)/2, -Math.cos(a)];
    },
    x => {
        const t = (x - Math.PI/2) / Math.PI;
        if (t < 0) return [0, 0, 0];
        if (t > 1) return [0.25, 0, 0];
        return [t*t*(3 - 2*t)/4, 1.5*t*(1 - t)/Math.PI, 1.5*(1 - 2*t)/Math.PI**2];
    },
];
let index = 0;
for (const [type, follower] of followers.entries()) {
    const cases = [2, 4].includes(type) ? 2 : 4;
    for (let flags = 0; flags < cases; flags++) {
        for (const [law, motion] of laws.entries()) {
            const cam = await createCam(module, {
                ...follower, origin: [0.5, -1.25], phase: 0.3125,
                negative: Boolean(flags & 1), internal: Boolean(flags & 2), motion,
            });
            for (let i = 0; i <= 8; i++) {
                const row = rows[index++];
                assert.deepEqual(row.slice(0, 4), [type, flags, law, i/8]);
                const { point, pressureAngle, curvatureRadius } = cam.evaluate(i/8);
                const actual = [cam.baseRadius, ...point, pressureAngle, curvatureRadius];
                assert.equal(actual.length, 6);
                actual.forEach((v, j) => assert.ok(Math.abs(v - row[4+j]) < 1e-12,
                    `sample ${index}, field ${j}: ${v} vs ${row[4+j]}`));
            }
        }
    }
}
assert.equal(index, rows.length);
const circle = await createCam(module, followers[2]);
assert.deepEqual(circle.evaluate(0), { point: [2, 0, 0], pressureAngle: 0, curvatureRadius: 2 });
for (const u of [NaN, -1, 1.01]) assert.throws(() => circle.evaluate(u), RangeError);
for (const override of [
    { type: "unknown" }, { origin: [1] }, { phase: Infinity }, { baseRadius: 0 },
    { rollerRadius: -1 }, { internal: 1 }, { negative: null }, { motion: 1 }, { offset: 0 },
]) {
    await assert.rejects(createCam(module, { ...followers[0], ...override }), RangeError);
}
for (const bad of [[1, 2], [0, 1, 0], [0, NaN, 0]]) {
    const singular = await createCam(module, { ...followers[4], motion: () => bad });
    assert.throws(() => singular.evaluate(0), RangeError);
}
console.log("Five cam profiles matched 288 C++ samples");
