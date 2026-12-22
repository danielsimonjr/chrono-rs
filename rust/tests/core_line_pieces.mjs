import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createLinePath, lineSegmentFrame } from "../web/chrono.mjs";

// Replays core-line-pieces.csv: ChLineArc, ChLineSegment::GetFrame and the compiled
// ChLinePath edits. Positions 1e-12; GetTangent divides by 1e-8, so 1e-6.
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-line-pieces.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const near = (a, b, tol = 1e-12) => assert.ok(Math.abs(a - b) < tol, `${a} vs ${b}`);
const kind = k => rows.filter(r => r[0] === k);

const arcs = [
    { type: "arc" },
    { type: "arc", center: [1, 2, 3], rotation: [0.8, 0.6, 0, 0], radius: 2,
        angle1: Math.PI / 2, angle2: 0, counterclockwise: true },
    { type: "arc", center: [-1, 0.5, 0], rotation: [0.6, 0, 0, 0.8], radius: 1.5,
        angle1: 0, angle2: Math.PI / 2 },
    { type: "arc", radius: 0.75, degrees: true, angle1: 30, angle2: -45, counterclockwise: true },
    { type: "arc", angle1: 1, angle2: 1, counterclockwise: true },
];
const swept = [2 * Math.PI, 3 * Math.PI, 2.25 * Math.PI, 0.75 * 285 * Math.PI / 180, 0];
for (const [c, piece] of arcs.entries()) {
    const raw = await createLinePath(module, { pieces: [piece], compiledQuirks: true });
    const arc = await createLinePath(module, { pieces: [piece] });
    near(arc.length(), swept[c]);
    // ChLineArc() keeps CSYSNULL, whose zero quaternion negates the local point.
    const sign = c === 0 ? -1 : 1;
    for (const r of kind(0).filter(r => r[1] === c)) {
        arc.evaluate(r[2]).forEach((x, j) => near(sign * x, r[3 + j]));
        arc.tangent(r[2]).forEach((x, j) => near(sign * x, r[6 + j], 1e-6));
        near(raw.length(), r[9]);
        if (r[2] === 0 || r[2] === 1) arc.endPoints()[r[2]].forEach((x, j) => near(sign * x, r[3 + j]));
    }
}

const ends = [[[1, 2, 3], [4, -2, 5]], [[0, 0, 0], [0, 3, 0]], [[2, 1, 0], [-1, 1, 0]], [[1, 1, 1], [1, 1, 1]]];
assert.equal(kind(1).length, 20);
for (const r of kind(1)) {
    const [start, end] = ends[r[1]];
    const segment = await createLinePath(module, { pieces: [{ type: "segment", start, end }] });
    segment.evaluate(r[2]).forEach((x, j) => near(x, r[3 + j]));
    near(segment.length(), r[6]);
    near(segment.length(5), r[7]);
    const frame = await lineSegmentFrame(module, start, end);
    frame.position.forEach((x, j) => near(x, r[8 + j]));
    frame.rotation.flat().forEach((x, j) => near(x, r[11 + j]));
}

const seg = (start, end, duration) => ({ type: "segment", start, end, duration });
const path = await createLinePath(module, { compiledQuirks: true, pieces: [
    seg([0, 0, 0], [1, 0, 0], 0.5), seg([1, 0, 0], [1, 2, 0], 1), seg([1, 2, 0], [1, 2, 3], 1.5)] });
const edits = [() => {}, () => path.setPieceDuration(0, 0.25), () => path.insert(1, seg([5, 5, 5], [6, 5, 5], 2)),
    () => path.erase(2), () => path.setDuration(4), () => path.insert(3, seg([1, 2, 3], [0, 0, 0], 0.5))];
let step = -1;
assert.equal(kind(2).length, 54);
for (const r of kind(2)) {
    if (r[1] !== step) edits[step = r[1]]();
    const durations = path.durations();
    assert.equal(durations.length, r[3]);
    assert.equal(path.duration(), r[4]);
    for (let i = 0; i < 4; i++) assert.equal(durations[i] ?? -1, r[5 + i]);
    // C++ divides by a zero duration where the Wasm path rejects the sample.
    if (r[9] === 0) assert.throws(() => path.evaluate(r[2]), RangeError);
    else path.evaluate(r[2]).forEach((x, j) => near(x, r[10 + j]));
}

const h = Math.sqrt(0.5);
for (const r of kind(3)) {
    const closed = r[1] === 1;
    const summary = await createLinePath(module, { closed, pieces: [
        seg([0, 0, 0], [2, 0, 0], 1),
        { type: "arc", center: [2, 1, 0], radius: 1, angle1: -Math.PI / 2, angle2: Math.PI / 4, duration: 2 },
        seg([2 + h, 1 + h, 0], [0, 0.5, 0], 0.5)] });
    near(summary.length(), 2 + 1.25 * Math.PI + Math.hypot(2 + h, 0.5 + h));
    near(summary.continuityMaxError(), closed ? 0.5 : 0);
    summary.setCompiledQuirks(true);
    near(summary.length(), r[2]);
    near(summary.continuityMaxError(), r[3]);
    summary.endPoints().flat().forEach((x, j) => near(x, r[4 + j]));
}

// Rejections leave the path unchanged.
const durations0 = p => p.durations().includes(0);
const before = path.durations();
assert.throws(() => path.setPieceDuration(0, 0), RangeError);
assert.throws(() => path.insert(9, seg([0, 0, 0], [1, 1, 1], 1)), RangeError);
assert.throws(() => path.setCompiledQuirks(1), RangeError);
// A compiled edit left a zero duration: the documented schedule cannot take it.
assert.ok(durations0(path));
assert.throws(() => path.setCompiledQuirks(false), RangeError);
assert.deepEqual(path.durations(), before);
await assert.rejects(createLinePath(module, { pieces: [{ type: "arc", degrees: 1 }] }), RangeError);
await assert.rejects(createLinePath(module, { pieces: [{ type: "arc" }], compiledQuirks: "yes" }), RangeError);
await assert.rejects(lineSegmentFrame(module, [NaN, 0, 0], [1, 0, 0]), RangeError);
await assert.rejects(lineSegmentFrame(module, [1e308, 0, 0], [1e308, 1, 0]), RangeError);
console.log("core-line-pieces Wasm replay passed");
