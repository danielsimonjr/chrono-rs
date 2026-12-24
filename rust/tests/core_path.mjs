import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createLinePath } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-path.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const pieces = [
    { type: "segment", start: [0, 0, 0], end: [1, 2.56, 4.92], duration: 0.5 },
    { type: "arc", center: [1, 2, 3], rotation: [0.8, 0.6, 0, 0], radius: 2,
        angle1: Math.PI / 2, angle2: 0, counterclockwise: true, duration: 1.5 },
    { type: "segment", start: [3.25, 2, 3], end: [1, 0, 0] },
    { type: "arc", angle1: 0, angle2: Math.PI / 2 },
];
const near = (a, b, tol = 1e-13) => assert.ok(Math.abs(a - b) < tol, `${a} vs ${b}`);
let index = 0;
for (const closed of [false, true]) {
    // The reference uses the compiled ChLineArc::Length and closing gap.
    const path = await createLinePath(module, { pieces, closed, compiledQuirks: true });
    for (const scaled of [false, true]) {
        if (scaled) path.setDuration(1);
        for (let i = 0; i < 15; i++) {
            const [loop, normalized, t, duration, length, gap, ...ref] = rows[index++];
            assert.equal(loop, Number(closed));
            assert.equal(normalized, Number(scaled));
            assert.equal(path.duration(), duration);
            near(path.length(), length);
            near(path.continuityMaxError(), gap);
            const actual = [...path.evaluate(t), ...path.tangent(t)];
            assert.equal(actual.length, 6);
            actual.forEach((x, j) => near(x, ref[j], j < 3 ? 1e-13 : 1e-6));
        }
    }
    assert.throws(() => path.evaluate(NaN), RangeError);
    assert.throws(() => path.tangent(Infinity), RangeError);
    const before = path.evaluate(0.25);
    for (const bad of [0, NaN, -1, Infinity, Number.MIN_VALUE]) {
        assert.throws(() => path.setDuration(bad), RangeError);
        assert.equal(path.duration(), 1);
        assert.deepEqual(path.evaluate(0.25), before);
    }
}
assert.equal(index, rows.length);
const circle = await createLinePath(module, { pieces: [{ type: "arc" }] });
near(circle.length(), 2 * Math.PI);
near(circle.evaluate(0.25)[1], -1);
for (const bad of [
    [], [{ type: "unknown" }], [{ type: "arc", radius: -1 }],
    [{ type: "arc", rotation: [NaN, 0, 0, 0] }], [{ type: "arc", angle1: NaN }],
    [{ type: "arc", counterclockwise: 1 }], [{ ...pieces[0], duration: 0 }],
    [{ ...pieces[0], start: [1, 2] }], [{ ...pieces[0], duration: Number.MAX_VALUE }, pieces[1]],
]) {
    await assert.rejects(createLinePath(module, { pieces: bad }), RangeError);
}
// CSYSNULL, the origin of the default ChLineArc, is a valid origin.
await createLinePath(module, { pieces: [{ type: "arc", rotation: [0, 0, 0, 0] }] });
console.log("Timed paths matched 60 C++ samples");
