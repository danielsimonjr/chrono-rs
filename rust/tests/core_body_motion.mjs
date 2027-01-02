// Replay core-body-motion.csv through Wasm: the frame setters of ChBodyAuxRef and the ChFrameMoving assignments of
// ChBodyFrame, as core_body_motion.rs does. The start state of each case is the row of operation 9 (the state before
// any setter), the targets are the row of operation 10 (the assigned ChFrameMoving), and the reference offsets are the
// frames of the generator. Tolerance 1e-14 times (1 + |value|), as in core_body_motion.rs; the reference speed of
// the C++ is taken as it is with rotationRateAlong, and by default without the term 2 dot(q, q_dt) R p that
// ChFrameMoving::PointSpeedLocalToParent adds after a rotation that keeps a quaternion derivative.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const RELATIVE = 1e-14;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-body-motion.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 60);

const mul = ([a, b, c, d], [e, f, g, h]) => [a * e - b * f - c * g - d * h, a * f + b * e + c * h - d * g,
    a * g - b * h + c * e + d * f, a * h + b * g - c * f + d * e];
const rotate = (q, v) => mul(mul(q, [0, ...v]), [q[0], -q[1], -q[2], -q[3]]).slice(1);
const axis = (angle, v) => {
    const n = Math.hypot(...v);
    return [Math.cos(angle / 2), ...v.map(x => Math.sin(angle / 2) * x / n)];
};
const matrix = ([w, x, y, z]) => [
    [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
    [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
    [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
];
const offsets = [
    { position: [0.1, -0.2, 0.3], orientation: axis(0.4, [0, 0, 1]) },
    { position: [-0.5, 0.25, 1], orientation: axis(0.7, [1, 2, -2]) },
    { position: [0, 0, 0.5], orientation: [1, 0, 0, 0] },
    { position: [1, 1, 1], orientation: axis(Math.PI, [1, 0, 0]) },
    { position: [3, -2, 1], orientation: axis(0.3, [1, 0, 1]) },
];

const world = await createSystem(module);
const at = (r, i, n = 3) => r.slice(2 + i, 2 + i + n);
const start = new Map(rows.filter(r => r[1] === 9).map(r => [r[0], r]));
const target = new Map(rows.filter(r => r[1] === 10).map(r => [r[0], r]));
let flagged = 0;
for (const r of rows) {
    const [k, op] = r;
    const s = start.get(k), t = target.get(k);
    const body = world.addBody({ mass: 1, position: [0, 0, 0] });
    if (op <= 9) world.setComToReference(body, offsets[k]);
    world.setPosition(body, at(s, 0));
    world.setOrientation(body, at(s, 3, 4));
    world.setVelocity(body, at(s, 7));
    world.setAngularVelocity(body, at(s, 10));
    world.setAcceleration(body, at(s, 13));
    world.setAngularAcceleration(body, at(s, 16));
    const [p1, q1, v1, w1] = [at(t, 0), at(t, 3, 4), at(t, 7), at(t, 10)];
    const qdt = mul(at(s, 3, 4), [0, ...w1.map(x => x / 2)]);
    switch (op) {
        case 0: world.setRotationMatrix(body, matrix(q1)); break;
        case 1: world.setCoordsys(body, { position: at(s, 0), orientation: q1 }); break;
        case 2: case 3: world.setCoordsys(body, { position: p1, orientation: q1 }); break;
        case 4: world.setRotDt(body, qdt); break;
        case 5: world.setAngularVelocityLocal(body, w1); break;
        case 6: world.setCoordsysDt(body, v1, qdt); break;
        case 7: world.setPosition(body, p1); break;
        case 8: world.setFrameComToAbs(body, { position: p1, orientation: q1 }); break;
        case 9: break;
        case 10: world.setMovingFrame(body, { position: p1, orientation: q1, velocity: v1, angularVelocity: w1,
            acceleration: at(t, 13), angularAcceleration: at(t, 16) }); break;
        default: world.assignFrame(body, { position: p1, orientation: q1 });
    }
    world.setCompiledQuirks({ rotationRateAlong: true });
    world.referenceFrame(body).velocity.forEach((a, j) => assert.ok(
        Math.abs(a - r[28 + j]) <= RELATIVE * (1 + Math.abs(r[28 + j])), `compiled speed of case ${k} op ${op}`));
    world.setCompiledQuirks();
    const com = world.movingFrame(body), ref = world.referenceFrame(body);
    const actual = [com.position, com.orientation, com.velocity, com.angularVelocity, com.acceleration,
        com.angularAcceleration, ref.position, ref.orientation, ref.velocity, ref.angularVelocity].flat();
    const expected = r.slice(2, 34);
    const q = at(r, 3, 4), dq = r.slice(34, 38);
    const dot = q.reduce((n, x, i) => n + x * dq[i], 0);
    const local = world.referenceToCom(body).position;
    rotate(q, local).forEach((x, j) => { expected[26 + j] -= 2 * dot * x; });
    if (Math.abs(dot) > 1e-6) flagged++;
    assert.equal(actual.length, expected.length);
    actual.forEach((a, i) => {
        const e = expected[i];
        assert.ok(Math.abs(a - e) <= RELATIVE * (1 + Math.abs(e)), `case ${k} op ${op} value ${i}: ${a} vs ${e}`);
    });
}
// The rotation setters of the spinning cases 1 to 4 leave a quaternion derivative along the quaternion.
assert.equal(flagged, 4 * 5);

// Rejections leave the body as it was.
const body = world.addBody({ mass: 1, position: [1, 2, 3] });
world.setAngularVelocity(body, [0.1, 0.2, 0.3]);
const before = JSON.stringify([world.movingFrame(body), world.referenceFrame(body)]);
assert.throws(() => world.setCoordsys(body, { position: [0, 0, 0], orientation: [0, 0, 0, 0] }), RangeError);
assert.throws(() => world.setRotationMatrix(body, [[1, 0, 0], [0, 1, 0], [0, 0, -1]]), RangeError);
assert.throws(() => world.setRotDt(body, [NaN, 0, 0, 0]), RangeError);
assert.throws(() => world.setAngularVelocityLocal(body, [0, Infinity, 0]), RangeError);
assert.throws(() => world.setCoordsysDt(body, [0, 0, 0], [1, 2, 3]), RangeError);
assert.throws(() => world.setMovingFrame(body, { position: [0, 0, 0], extra: 1 }), RangeError);
assert.throws(() => world.assignFrame(99, { position: [0, 0, 0] }), RangeError);
assert.equal(JSON.stringify([world.movingFrame(body), world.referenceFrame(body)]), before);
// A count that does not fit the kind is refused by the export itself.
const { exports: wasm } = await WebAssembly.instantiate(module);
assert.equal(wasm.set_body_motion(0, 0), 0);
assert.equal(wasm.set_body_motion(0, 7), 0);
// GetFrameCOMToRef is the inverse of the reference offset.
const aux = world.addBody({ mass: 1, position: [0, 0, 0] });
world.setReferenceToCom(aux, offsets[1]);
const inverse = world.frameComToReference(aux);
const back = rotate(offsets[1].orientation, inverse.position).map((x, i) => x + offsets[1].position[i]);
back.forEach(x => assert.ok(Math.abs(x) < 1e-15));
assert.ok(Math.abs(mul(offsets[1].orientation, inverse.orientation)[0] - 1) < 1e-15);
console.log(`core-body-motion: ${rows.length} rows, Wasm matches`);

// ChBodyAuxRef reads after acceleration scatter and a change of mounting.
{
    const system = await createSystem(module);
    const id = system.addBody({}), plain = system.addBody({});
    system.setReferenceToCom(id, { position: [1, 0, 0] });
    for (const az of [-2, 4, 0]) {
        system.setGravity([0, 0, az]);
        system.step(0.125);
        for (const i of [id, plain]) {
            assert.equal(system.movingFrame(i).acceleration[2], az);
            assert.equal(system.referenceFrame(i).acceleration[2], az);
        }
        system.openOutput({ format: "ascii" });
        assert.ok(system.writeOutput(1));
        const text = system.finishOutput();
        for (const kind of ["COM", "REF"]) {
            const rows = [...text.matchAll(new RegExp(kind + " acc: +([^|]+)\\|", "g"))];
            assert.deepEqual(rows.map(row => Number(row[1].trim().split(/\s+/)[2])), [az, az]);
        }
    }
    system.setAcceleration(id, [1, 2, 3]);
    system.setAngularAcceleration(id, [0, 0, 5]);
    assert.deepEqual(system.referenceFrame(id).acceleration, [1, 7, 3]);

    const spin = system.addBody({ position: [3, 0, 0] });
    system.setAngularVelocity(spin, [0, 0, 2]);
    const h = Math.SQRT1_2, orientation = [h, 0, 0, h];
    const close = (actual, expected) => actual.forEach((x, j) => assert.ok(Math.abs(x - expected[j]) < 1e-10));
    const state = system.movingFrame(spin);
    for (const d of [1, -0.5]) {
        system.setReferenceToCom(spin, { position: [d, 0, 0], orientation });
        const ref = system.referenceFrame(spin);
        assert.deepEqual(system.movingFrame(spin), state);
        close(ref.position, [3 + d, 0, 0]);
        close(ref.orientation, orientation);
        close(ref.velocity, [0, 2 * d, 0]);
        close(ref.acceleration, [-4 * d, 0, 0]);
        system.restore(system.checkpoint());
        assert.deepEqual(system.referenceFrame(spin), ref);
    }

    // The body turns the REF arm onto world Y. Spin adds -4 m/s² along Y.
    system.setReferenceToCom(spin, { position: [1, 0, 0] });
    system.setOrientation(spin, orientation);
    system.setAcceleration(spin, [2, 8, 1]);
    system.setAngularAccelerationLocal(spin, [0, -3, 0]);
    close(system.referenceFrame(spin).angularAcceleration, [3, 0, 0]);
    close(system.referenceFrame(spin).acceleration, [2, 4, 4]);
    system.setRotDt2(spin, [-3 * h, 0, 0, h]);
    close(system.referenceFrame(spin).angularAcceleration, [0, 0, 4]);
    close(system.referenceFrame(spin).acceleration, [-2, 4, 1]);
    system.setCoordsysDt2(spin, [1, 0, 0], [-h, 0, 0, -h]);
    const before = system.referenceFrame(spin);
    close(before.acceleration, [1, -4, 0]);
    close(before.angularAcceleration, [0, 0, 0]);
    assert.throws(() => system.setAngularAccelerationLocal(spin, [Infinity, 0, 0]), RangeError);
    assert.throws(() => system.setRotDt2(spin, [0, NaN, 0, 0]), RangeError);
    assert.throws(() => system.setCoordsysDt2(spin, [0, 0, 0, 0], [1, 2, 3]), RangeError);
    assert.deepEqual(system.referenceFrame(spin), before);
}
