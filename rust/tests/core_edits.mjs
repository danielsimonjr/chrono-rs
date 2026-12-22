import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createLinePath, createLineBSpline } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-edits.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 132);
const start = { type: "segment", start: [-1, 1, 0], end: [0, 0, 0], duration: 0.25 };
const end = { type: "segment", start: [2, 0, 0], end: [4, -1, 0.25], duration: 0.75 };
const curve = { type: "bspline", degree: 2, duration: 0.5,
    points: [[0, 0, 0], [1, 2, 1], [2, -1, 0.5], [2, 0, 0]] };
const schedules = [[0.25, 0.75], [0.25, 0.5, 0.75], [0.25, 0.25, 0.75],
    [0.25, 0.75], [0.25, 0.75, 1], [0.125, 0.375, 0.5]];
const near = (a, b) => assert.ok(Math.abs(a - b) < 1e-12, a + " vs " + b);
let row = 0;
for (const closed of [false, true]) {
    const path = await createLinePath(source, { closed, pieces: [start, end] });
    const edits = [() => {}, () => path.insert(1, curve), () => path.setPieceDuration(1, 0.25),
        () => path.erase(0), () => path.insert(2, { ...start, duration: 1 }), () => path.setDuration(1)];
    for (const [id, edit] of edits.entries()) {
        edit();
        assert.deepEqual(path.durations(), schedules[id]);
        for (let i = -1; i <= 9; ++i) {
            const r = rows[row++], t = i / 8;
            assert.equal(r.length, 16);
            assert.deepEqual([r[0], r[1], r[4]], [Number(closed), id, t]);
            assert.equal(path.duration(), r[5]);
            near(path.length(4), r[6]);
            // The rebuilt C++ path measures its closing gap as compiled.
            path.setCompiledQuirks(true);
            near(path.continuityMaxError(), r[7]);
            path.setCompiledQuirks(false);
            const nearest = path.nearest([3 * t, 0.5, 0.125], i % 2 ? 1e-6 : 0.01);
            assert.deepEqual(nearest, { parameter: r[8], converged: Boolean(r[9]) });
            [...path.evaluate(t), ...path.evaluate(nearest.parameter)].forEach((v, j) => near(v, r[10 + j]));
        }
    }
}

const knots = [-1, -1, -1, 0.25, 1, 1, 1];
const spline = await createLineBSpline(source, { ...curve, knots });
const path = await createLinePath(source, { pieces: [{ ...curve, knots, duration: 1 }] });
for (const bad of [() => path.erase(0), () => path.erase(2 ** 32),
    () => path.insert(0, { ...curve, knots: [0] }), () => path.insert(2, start),
    () => path.setPieceDuration(0, 0), () => path.setPieceDuration(1, 2),
    () => path.nearest([1, 0, 0], -1), () => path.length(0)]) assert.throws(bad, RangeError);
assert.deepEqual(path.durations(), [1]);
assert.deepEqual(path.evaluate(0.25), spline.evaluate(0.25));
