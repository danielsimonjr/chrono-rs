// Standalone ChFrameMoving operations with no body or world object.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMovingFrames, loadMathArchive } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const ops = await createMovingFrames(module);
const text = name => readFile(new URL(name, import.meta.url), "utf8");
const rows = (await text("core-moving.csv")).trim().split("\n").map(line => line.split(",").map(Number));

function motion(row, first) {
    const xyz = i => row.slice(first + i, first + i + 3);
    return {
        position: xyz(0), orientation: row.slice(first + 3, first + 7),
        velocity: xyz(7), angularVelocity: xyz(10), acceleration: xyz(13), angularAcceleration: xyz(16),
    };
}
const point = p => [...p.position, ...p.velocity, ...p.acceleration];
const pose = f => ({ position: f.position, rotation: f.orientation });
const fields = f => [...f.position, ...f.orientation, ...f.velocity, ...f.angularVelocity,
    ...f.acceleration, ...f.angularAcceleration];
function operation(op, a, b) {
    switch (op) {
        case 0: return a;
        case 1: return b;
        case 2: return ops.toWorld(a, b);
        case 3: return ops.toLocal(a, b);
        case 4: return ops.inverse(a);
        case 5: return ops.toWorld(b, a);
        case 6: return ops.assignPose(a, pose(b));
        case 7: return ops.toWorld(pose(b), a);
        case 8: return ops.toWorld({}, ops.toWorldPose(a, pose(b)));
        case 9: return ops.toWorld({ position: b.position }, a);
        case 10: return ops.toWorld({ orientation: b.orientation }, a);
        case 11: return ops.toWorld({}, pose(b));
        default: assert.fail("unknown reference operation");
    }
}

assert.equal(rows.length, 60);
let peak = 0;
for (const [i, row] of rows.entries()) {
    assert.equal(row.length, 115);
    assert.equal(row[0], Math.floor(i / 12));
    assert.equal(row[1], i % 12);
    const a = motion(row, 2), b = motion(row, 21);
    const f = operation(row[1], a, b);
    const { rotationDt, rotationDt2, localAngularVelocity, localAngularAcceleration,
        rotationMatrixDt, rotationMatrixDt2 } = ops.derivatives(f);
    const { position: p, velocity: v, acceleration: acc } = b;
    const fixed = ops.pointToWorld(f, p);
    const world = ops.pointToWorld(f, p, v, acc);
    const local = ops.pointToLocal(f, p, v, acc);
    const actual = [
        ...fields(f), ...rotationDt, ...rotationDt2, ...localAngularVelocity, ...localAngularAcceleration,
        ...rotationMatrixDt.flat(), ...rotationMatrixDt2.flat(),
        ...fixed.velocity, ...fixed.acceleration, ...point(world), ...point(local),
    ];
    assert.equal(actual.length, 75);
    for (const [j, value] of actual.entries()) {
        const error = Math.abs(value - row[j + 40]);
        assert.ok(error < 1e-12, `row ${i} field ${j + 40} error ${error}`);
        peak = Math.max(peak, error);
    }
    const linear = { ...pose(f), velocity: f.velocity, acceleration: f.acceleration };
    const rates = ops.fromDerivatives({ ...linear, rotationDt, rotationDt2 });
    const localRates = ops.fromLocalRates({ ...linear,
        angularVelocity: localAngularVelocity, angularAcceleration: localAngularAcceleration });
    assert.ok(ops.equals(f, rates, 1e-12));
    assert.ok(ops.equals(f, localRates, 1e-12));
    assert.ok(ops.equals(ops.toLocal(a, ops.toWorld(a, b)), b, 1e-12));
    assert.ok(ops.equals(ops.toWorld(f, ops.inverse(f)), {}, 1e-12));
    const back = ops.pointToLocal(f, world.position, world.velocity, world.acceleration);
    point(back).forEach((x, j) => assert.ok(Math.abs(x - point(b)[j]) < 1e-12));
}

// Quaternion derivatives have a different scale from angular velocities.
// At omega = 2 X, q' = (0,1,0,0) and q'' = (-1,0,0,0).
const spin = { angularVelocity: new Float64Array([2, 0, 0]) };
assert.ok(ops.equals({}, {}));
assert.ok(!ops.equals({}, {}, 0));
assert.ok(!ops.equals({}, { orientation: [-1, 0, 0, 0] }));
assert.ok(!ops.equals({}, spin, 1));
assert.ok(ops.equals({}, spin, 1.001));
const archive = await loadMathArchive(module, await text("archive-math-7.json"));
const restored = ops.fromDerivatives(archive.value);
assert.deepEqual(restored.angularVelocity.map(x => x || 0), [0, 0, -12]);
assert.deepEqual(restored.angularAcceleration.map(x => x || 0), [0, 0, 0]);

for (const bad of [null, [], 1, { rotation: [1, 0] }, { position: [0, 1, NaN] },
    { orientation: [1, 0, 0, 0], rotation: [1, 0, 0, 0] }, { rotation: [2, 0, 0, 0] },
    { velocity: [0, Infinity, 0] }, { spin: [0, 0, 1] }]) {
    assert.throws(() => ops.toWorld({}, bad), RangeError);
    assert.throws(() => ops.toLocal(bad, {}), RangeError);
}
for (const bad of [-1, Infinity, "1", NaN]) assert.throws(() => ops.equals({}, {}, bad), RangeError);
assert.throws(() => ops.assignPose({}, spin), RangeError);
assert.throws(() => ops.derivatives({ angularVelocity: [1e300, 0, 0] }), RangeError);
assert.throws(() => ops.fromDerivatives({ ...archive.value, rotationDt2: [0, 0, 0, 0] }), RangeError);
assert.throws(() => ops.pointToWorld({}, [1, 2]), RangeError);
assert.throws(() => ops.pointToLocal({}, [0, 0, 0], [0, 0, 0], [0, 0, NaN]), RangeError);
// Short and trailing raw records must reject without reading past DATA.
const { exports: raw } = await WebAssembly.instantiate(module);
for (const [mode, width] of [38, 38, 19, 26, 26, 19, 21, 19, 28, 28, 38, 39].entries()) {
    for (const length of [width - 1, width + 1]) {
        const buffer = raw.mesh_values(length) >>> 0;
        const data = new Float64Array(raw.memory.buffer, buffer, length);
        data.fill(0);
        data[3] = 1;
        if (length > 22) data[22] = 1;
        assert.equal(raw.moving_frame_op(mode), 0);
    }
}
assert.equal(raw.moving_frame_op(12), 0);
console.log(`Moving frames: 60 C++ cases, maximum absolute error ${peak}`);
