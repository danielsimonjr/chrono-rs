// Check independent arrays after a value crosses the Wasm boundary.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFrameOps, createMovingFrames, createPlanarMath,
    createQuaternionOps, createVector3Math } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const [frames, moving, planar, quat, spatial] = await Promise.all(
    [createFrameOps, createMovingFrames, createPlanarMath, createQuaternionOps, createVector3Math]
        .map(create => create(source)));
const csv = await readFile(new URL("core-values.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 6);
function values(op, vector, scalar) {
    const zero = Array(vector.length).fill(0);
    const a = op.scale(vector, 1);
    const b = op.scale(a, 1);
    const out = [...zero, ...Array(vector.length).fill(scalar), ...b];
    b.fill(scalar);
    out.push(...a, ...b);
    const assigned = op.scale(b, 1);
    b.fill(0);
    out.push(...assigned, ...b, ...vector);
    return out;
}
for (const row of rows) {
    assert.equal(row.length, 106);
    const s = row[0], v = row.slice(1, 4);
    const base = { position: v, rotation: row.slice(4, 8) };
    const copy = structuredClone(base);
    const assigned = structuredClone(copy);
    copy.position.fill(s);
    copy.rotation = quat.constants.FLIP_AROUND_X;
    const out = [...values(planar, v.slice(0, 2), s), ...values(spatial, v, s)];
    for (const a of [[0,0,0], [1,0,0], [0,1,0], [0,0,1]]) out.push(...spatial.scale(a, 1));
    for (const f of [base, assigned, copy]) out.push(...f.position, ...f.rotation);
    for (const f of [copy, assigned]) out.push(...frames.transformPoint(f, v));
    const motion = { ...base, velocity: v, acceleration: [s,s,s] };
    const temp = moving.toWorld({}, motion);
    const result = moving.toWorld({}, temp);
    temp.velocity.splice(0, 3, 0, 0, 1);
    out.push(...result.position, ...result.orientation, ...result.velocity, ...result.acceleration,
        ...temp.velocity, ...motion.velocity);
    assert.equal(out.length, row.length - 8);
    out.forEach((x, i) => assert.ok(x === row[8+i], "component " + i + " = " + x));
}
