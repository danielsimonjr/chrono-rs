// Replay fea-node-loads.csv (ChLoadsNodeXYZRot.h) through WebAssembly; see fea_node_loads.rs for the cases.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createNodeLoads } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-node-loads.csv", import.meta.url), "utf8");
const lines = csv.trim().split("\n");
assert.equal(lines.length, 265);
assert.equal(lines.at(-1), "-1,11");
const rows = lines.slice(0, -1).map(line => line.split(",").map(Number));
// Closed-form evaluations of one call, as in the native replay.
const TOLERANCE = 1e-11;

const node = v => ({ position: v.slice(0, 3), rotation: v.slice(3, 7), velocity: v.slice(7, 10), spin: v.slice(10, 13) });
const axis = (angle, [x, y, z]) => {
    const n = Math.sqrt(x * x + y * y + z * z), s = Math.sin(angle / 2) / n;
    return [Math.cos(angle / 2), x * s, y * s, z * s];
};
const rotate = ([w, x, y, z], [u, v, t]) => {
    // v + 2 w (q × v) + 2 q × (q × v)
    const c = [y * t - z * v, z * u - x * t, x * v - y * u];
    const d = [y * c[2] - z * c[1], z * c[0] - x * c[2], x * c[1] - y * c[0]];
    return [u + 2 * (w * c[0] + d[0]), v + 2 * (w * c[1] + d[1]), t + 2 * (w * c[2] + d[2])];
};
const still = (position, rotation) => ({ position, rotation });
const application = { position: [0.1, 0.2, -0.3], rotation: axis(0.4, [1, 2, 3]) };
const initialA = still([0.5, 0, 0], axis(0.3, [0, 0, 1]));
const initialB = still([-0.2, 0.1, 0.4], axis(-0.2, [1, 0, 0]));
const K = Array.from({ length: 36 }, (_, n) => {
    const [i, j] = [Math.floor(n / 6), n % 6];
    return i === j ? 100 * (i + 1) : 3 * (i + 1) - 2 * (j + 1);
});
const D = Array.from({ length: 36 }, (_, n) => {
    const [i, j] = [Math.floor(n / 6), n % 6];
    return i === j ? i + 1 : 0.1 * (i - j);
});
const LAWS = [
    ["spherical", { stiffness: [1000, 2000, 3000], damping: [10, 20, 30] }],
    ["plastic", { stiffness: [100, 80, 60], damping: [1, 2, 3], yield: [3, 4, 5] }],
    ["mate", { stiffness: [1000, 2000, 3000], damping: [10, 20, 30], rotationalStiffness: [50, 60, 70],
        rotationalDamping: [1, 2, 3] }],
    ["generic", { stiffness: K, damping: D, neutralForce: [1, -2, 3], neutralTorque: [-0.5, 0.25, 0.75],
        neutralFrame: { position: [0.01, -0.02, 0.03], rotation: axis(0.1, [0, 1, 1]) } }],
];

const loads = await createNodeLoads(module);
const sameSign = (q, r) => q[0] * r[0] + q[1] * r[1] + q[2] * r[2] + q[3] * r[3] < 0 ? q.map(x => -x) : q;
let worst = 0, current = -1, bushing;
for (const row of rows) {
    const [c, step, time] = row;
    const a = node(row.slice(3, 16)), b = node(row.slice(16, 29));
    const expected = row.slice(29);
    const actual = Array(35).fill(0);
    actual[24] = actual[31] = 1;
    if (c === 0 || c === 1) {
        const out = c === 0
            ? loads.forceAbs(a, [1, -2, 0.5], time, { kind: "ramp", values: [0.5, 2] })
            : loads.forceAbs(a, [-3, 0.25, 2], time, { kind: "sine", values: [1.5, 0.8, 0.3, 0.25] });
        actual.splice(0, 6, ...out.q);
        actual.splice(12, 3, ...out.force);
    } else if (c === 2) {
        const w = loads.generalized(a, [0, 0, 0], [0, 0, 0]);
        assert.deepEqual(w, [0, 0, 0, 0, 0, 0]);
        // The force law of the generator: -40 p - 3 v and -2.5 times the world angular velocity R spin.
        const force = a.position.map((p, i) => -40 * p - 3 * a.velocity[i]);
        const torque = rotate(a.rotation, a.spin).map(w => -2.5 * w);
        actual.splice(0, 6, ...loads.generalized(a, force, torque));
        actual.splice(12, 6, ...force, ...torque);
    } else {
        if (c !== current) {
            const [law, options] = LAWS[(c - 3) % 4];
            bushing = loads.bushing(law, application, initialA, initialB, { ...options, body: c >= 7 });
            current = c;
        }
        const e = bushing.evaluate(a, b);
        actual.splice(0, 21, ...e.q, ...e.force, ...e.torque, ...e.plastic);
        actual.splice(21, 7, ...e.frameA.position, ...sameSign(e.frameA.rotation, expected.slice(24, 28)));
        actual.splice(28, 7, ...e.frameB.position, ...sameSign(e.frameB.rotation, expected.slice(31, 35)));
    }
    actual.forEach((x, i) => {
        const error = Math.abs(x - expected[i]);
        worst = Math.max(worst, error);
        assert.ok(error <= TOLERANCE, `case ${c} step ${step} column ${i + 29}: ${x} vs ${expected[i]}`);
    });
}

// Rejections keep the bushing and its plastic history.
const plastic = loads.bushing("plastic", application, initialA, initialB, LAWS[1][1]);
const far = { ...initialA, position: [0.9, 0, 0] };
const first = plastic.evaluate(far, initialB);
assert.ok(first.plastic.some(x => x !== 0));
assert.throws(() => loads.bushing("plastic", application, initialA, initialB, { ...LAWS[1][1], stiffness: [0, 1, 1] }));
assert.throws(() => loads.bushing("spherical", application, initialA, initialB, { ...LAWS[0][1], yield: [1, 1, 1] }));
assert.throws(() => loads.bushing("mate", { position: [0, 0, 0], rotation: [0, 0, 0, 0] }, initialA, initialB,
    LAWS[2][1]));
assert.throws(() => plastic.evaluate({ ...far, rotation: [0, 0, 0, 0] }, initialB));
assert.deepEqual(plastic.response(far, initialB).plastic, first.plastic);
assert.throws(() => loads.forceAbs(initialA, [1, 0, 0], 0, { kind: "cubic" }));
// The exports check their exact input sizes; a refused bushing keeps the previous one.
const raw = (await WebAssembly.instantiate(module)).exports;
assert.equal(raw.node_load_force(), 0);
assert.equal(raw.node_load_generalized(), 0);
assert.equal(raw.node_bushing_init(), 0);
assert.equal(raw.node_bushing_evaluate(1), 0);
assert.equal(raw.node_bushing_evaluate(2), 0);
// The accessors of the bushing classes: the law getters and setters, the application frames, the neutral wrench and
// displacement of the generic law, the plastic deformation and SupportsCheckpoint.
{
    const zero3 = [0, 0, 0];
    const origin = still(zero3, [1, 0, 0, 0]);
    const identity = { position: zero3, rotation: [1, 0, 0, 0] };
    const moved = still([0.5, -0.25, 0.125], [1, 0, 0, 0]);
    assert.equal(loads.supportsCheckpoint(), true);
    const s = loads.bushing("spherical", identity, origin, origin, { stiffness: [1, 2, 3], damping: zero3 });
    assert.equal(s.supportsCheckpoint(), true);
    assert.deepEqual([s.getStiffness(), s.getDamping()], [[1, 2, 3], zero3]);
    const before = s.response(moved, origin).force;
    s.setStiffness([2, 4, 6]);
    assert.deepEqual(s.getStiffness(), [2, 4, 6]);
    assert.deepEqual(s.response(moved, origin).force, before.map(x => 2 * x));
    s.setDamping([0.5, 0.5, 0.5]);
    assert.deepEqual(s.getDamping(), [0.5, 0.5, 0.5]);
    assert.equal(s.getStiffnessMatrix()[7], 4);
    assert.equal(s.getDampingMatrix()[14], 0.5);
    assert.throws(() => s.setStiffnessMatrix(Array.from({ length: 36 }, () => 1)));
    assert.throws(() => s.setDampingMatrix(Array.from({ length: 36 }, () => 1)));
    assert.deepEqual(s.getStiffness(), [2, 4, 6]);
    assert.deepEqual([s.getApplicationFrameA(), s.getApplicationFrameB()], [identity, identity]);
    const shifted = { position: [0, 0.1, 0], rotation: [1, 0, 0, 0] };
    s.setApplicationFrameA(shifted);
    assert.deepEqual(s.getApplicationFrameA(), shifted);
    s.setApplicationFrameB(shifted);
    assert.deepEqual(s.getApplicationFrameB(), shifted);
    assert.throws(() => s.setApplicationFrameA({ position: zero3, rotation: [2, 0, 0, 0] }));
    assert.deepEqual(s.response(moved, origin).frameA.position, [0.5, -0.15, 0.125]);
    assert.throws(() => s.setNeutralForce([1, 0, 0]));

    const p = loads.bushing("plastic", identity, origin, origin, { stiffness: [1, 1, 1], damping: zero3, yield: [1, 1, 1] });
    p.setYield([2, 2, 2]);
    assert.deepEqual(p.getYield(), [2, 2, 2]);
    assert.throws(() => p.setYield([-1, 1, 1]));
    assert.deepEqual(p.getYield(), [2, 2, 2]);
    p.evaluate(still([4, 0, 0], [1, 0, 0, 0]), origin);
    assert.deepEqual(p.getPlasticDeformation(), [2, 0, 0]);

    const m = loads.bushing("mate", identity, origin, origin, { stiffness: [1, 1, 1], damping: zero3,
        rotationalStiffness: [3, 3, 3] });
    m.setRotationalStiffness([4, 5, 6]);
    assert.deepEqual(m.getRotationalStiffness(), [4, 5, 6]);
    m.setRotationalDamping([0.1, 0.2, 0.3]);
    assert.deepEqual(m.getRotationalDamping(), [0.1, 0.2, 0.3]);

    const zero36 = Array(36).fill(0);
    const g = loads.bushing("generic", identity, origin, origin, { stiffness: zero36, damping: zero36 });
    g.setNeutralForce([1, 2, 3]);
    g.setNeutralTorque([-1, 0, 0.5]);
    g.setNeutralDisplacement(shifted);
    assert.deepEqual([g.getNeutralForce(), g.getNeutralTorque(), g.neutralDisplacement()], [[1, 2, 3], [-1, 0, 0.5], shifted]);
    // With zero matrices the wrench is minus the neutral wrench.
    assert.deepEqual(g.response(moved, origin).force, [-1, -2, -3]);
    const k = zero36.slice();
    k[0] = 7;
    g.setStiffnessMatrix(k);
    assert.equal(g.getStiffnessMatrix()[0], 7);
    g.setDampingMatrix(k);
    assert.equal(g.getDampingMatrix()[0], 7);
}

assert.ok(raw.memory.buffer.byteLength < 96 * 2 ** 20);
console.log(`fea_node_loads: ${rows.length} rows, largest error ${worst.toExponential(2)}`);
