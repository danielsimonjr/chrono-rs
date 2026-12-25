// The accessors of the ChLoadsBody classes through Wasm (bodyLoad, setLoadForce, setLoadPoint, setLoadTorque,
// bushingParameters, bushingFrames, setBushingFrames): the table and tolerances of loads_body_access.rs. Each step
// starts from the compiled state of the row before; the setters run after their step, as the compiled step applies
// a setter one step later than the port.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("loads-body-access.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(l => l.split(",").map(Number));
assert.equal(rows.length, 46);
const EXACT = 1e-15;
// The noise of the compiled finite-difference damping of the stiff bushings (see loads_body_access.rs).
const STEPPED = 2.5e-7;
const DT = 0.01;
const parameter = (b, kind) => rows.find(r => r[0] === 0 && r[1] === b && r[2] === kind).slice(3);
const steps = rows.filter(r => r[0] === 1);
let worst = { exact: 0, stepped: 0 };
function close(label, got, want, tolerance, kind) {
    assert.equal(got.length, want.length, label);
    got.forEach((g, i) => {
        const error = Math.abs(g - want[i]) / Math.max(1, Math.abs(want[i]));
        assert.ok(error <= tolerance, `${label}[${i}]: ${g} vs ${want[i]}`);
        worst[kind] = Math.max(worst[kind], error);
    });
}
const diagonal = (t, r) => Array.from({ length: 6 }, (_, i) => Array.from({ length: 6 }, (_, j) =>
    i === j ? (i < 3 ? t[i] : r[i - 3]) : 0));
const rowsOf = m => Array.from({ length: 6 }, (_, i) => m.slice(6 * i, 6 * i + 6));
const half = a => [Math.cos(a / 2), Math.sin(a / 2)];

const world = await createSystem(module, [0, 0, -9.81]);
const memory = world.memory?.buffer?.byteLength;
const start = steps[0];
const bodies = [];
for (const [k, mass, inertia] of [[0, 2, [0.1, 0.2, 0.3]], [1, 1, [1, 1, 1]], [2, 1.5, [0.05, 0.06, 0.07]]]) {
    if (k === 1) {
        bodies.push(world.addBody({ mass, position: [1, 0, 0], fixed: true, inertia }));
        continue;
    }
    const s = start.slice(k === 0 ? 15 : 28);
    bodies.push(world.addBody({ mass, position: s.slice(0, 3), inertia }));
}
function setState(row) {
    for (const [k, id] of [[0, 0], [1, 2]]) {
        const s = row.slice(15 + 13 * k, 28 + 13 * k);
        world.setPosition(bodies[id], s.slice(0, 3));
        world.setOrientation(bodies[id], s.slice(3, 7));
        world.setVelocity(bodies[id], s.slice(7, 10));
        world.setAngularVelocity(bodies[id], s.slice(10, 13));
    }
}
setState(start);
const sine = { type: "sine", amplitude: 1.5, frequencyHz: 5, phase: 0.2 };
const l0 = world.addLoad(bodies[0], { force: [1, -2, 0.5], local: true, point: [0.1, 0.2, -0.3], modulation: sine });
const l1 = world.addLoad(bodies[1], { force: [0, 0, 3], point: [0, 0, 0],
    modulation: { type: "ramp", intercept: 0.5, slope: 2 } });
const l2 = world.addLoad(bodies[2], { torque: [0.3, 0, -0.2], modulation: { type: "ramp", intercept: 1, slope: -20 } });
const mounts = [
    [0, 2, diagonal([100, 200, 300], [0, 0, 0]), diagonal([1, 2, 3], [0, 0, 0])],
    [2, 1, diagonal([150, 150, 150], [10, 20, 30]), diagonal([1, 1, 1], [0.1, 0.1, 0.1])],
    [0, 1, diagonal([500, 400, 300], [0, 0, 0]), diagonal([2, 2, 2], [0, 0, 0])],
    [0, 2, rowsOf(parameter(3, 8)), rowsOf(parameter(3, 9))],
];
const bushings = mounts.map(([a, b, stiffness, damping], k) => {
    const [c, s] = half(0.05);
    const id = world.addBushing(bodies[a], bodies[b], {
        stiffness: stiffness.flat(), damping: damping.flat(), compiledQuirks: true,
        ...(k === 2 ? { yieldForce: [60, 60, 60] } : {}),
        ...(k === 3 ? { preload: [0.2, -0.1, 0.3, 0.01, 0.02, -0.03], neutralPosition: [0.01, -0.02, 0.005],
            neutralRotation: [c, 0, s, 0] } : {}),
    });
    const frame = p => ({ position: p.slice(0, 3), rotation: p.slice(3, 7) });
    world.setBushingFrames(id, { a: frame(parameter(k, 0)), b: frame(parameter(k, 1)) });
    return id;
});

// The parameters against the compiled getters.
for (const [k, id] of bushings.entries()) {
    const p = world.bushingParameters(id);
    close("GetApplicationFrameA", [...p.frameA.position, ...p.frameA.rotation], parameter(k, 0), EXACT, "exact");
    close("GetApplicationFrameB", [...p.frameB.position, ...p.frameB.rotation], parameter(k, 1), EXACT, "exact");
    assert.deepEqual([p.bodyA, p.bodyB], parameter(k, 2), "GetBodyA, GetBodyB");
}
const p = bushings.map(id => world.bushingParameters(id));
const diag = (m, from) => [m[from][from], m[from + 1][from + 1], m[from + 2][from + 2]];
assert.deepEqual(diag(p[0].stiffness, 0), parameter(0, 3), "spherical GetStiffness");
assert.deepEqual(diag(p[0].damping, 0), parameter(0, 4), "spherical GetDamping");
assert.deepEqual(p[2].yieldForce, parameter(2, 5), "GetYield");
assert.deepEqual(diag(p[1].stiffness, 3), parameter(1, 6), "GetRotationalStiffness");
assert.deepEqual(diag(p[1].damping, 3), parameter(1, 7), "GetRotationalDamping");
assert.deepEqual(p[3].stiffness.flat(), parameter(3, 8), "GetStiffnessMatrix");
assert.deepEqual(p[3].damping.flat(), parameter(3, 9), "GetDampingMatrix");
assert.deepEqual(p[3].preload.slice(0, 3), parameter(3, 10), "GetNeutralForce");
assert.deepEqual(p[3].preload.slice(3), parameter(3, 11), "GetNeutralTorque");
assert.equal(p[0].yieldForce, undefined);

let previous;
for (const row of steps) {
    const step = row[1];
    if (step > 0) {
        setState(previous);
        world.step(DT);
        const [c, s] = half(0.1), [c2, s2] = half(-0.1);
        if (step === 5) world.setLoadForce(l0, [-0.5, 1, 2], { local: false });
        if (step === 6) world.setLoadTorque(l2, [0, 0.4, 0.1], { local: true });
        if (step === 8) world.setLoadPoint(l0, [0.05, -0.1, 0.2], { local: false });
        if (step === 9) world.setBushingFrames(bushings[0], {
            a: { position: [0.2, 0.1, 0], rotation: [c, 0, 0, s] },
            b: { position: [-0.3, -0.2, 0.1], rotation: [c2, s2, 0, 0] },
        });
    }
    close("time", [world.time], [row[2]], 1e-15, "stepped");
    const f0 = world.bodyLoad(l0);
    // The compiled scale is 1 before the first update of the system.
    const scale = step === 0 ? 1 / (1.5 * Math.sin(0.2)) : 1;
    close(`L0 GetForce ${step}`, f0.value.map(x => x * scale), row.slice(3, 6), STEPPED, "exact");
    close("L0 GetApplicationPoint", f0.point, row.slice(6, 9), 0, "exact");
    close("L1 GetForce", world.bodyLoad(l1).value, row.slice(9, 12), EXACT, "exact");
    close("L2 GetTorque", world.bodyLoad(l2).value, row.slice(12, 15), 2 * EXACT, "exact");
    for (const [k, id] of [[0, 0], [1, 2]]) {
        const s = world.state(bodies[id]);
        close(`body ${id} step ${step}`, [...s.position, ...s.orientation, ...s.velocity, ...s.angularVelocity],
            row.slice(15 + 13 * k, 28 + 13 * k), STEPPED, "stepped");
    }
    if (step > 0) {
        let at = 41;
        for (const [k, id] of bushings.entries()) {
            const f = world.bushingFrames(id);
            const got = [...f.a.position, ...f.a.rotation, ...f.b.position, ...f.b.rotation,
                ...world.bushingState(id).wrench];
            if (k === 2) got.push(...world.bushingParameters(id).plastic);
            close(`bushing ${k} step ${step}`, got, row.slice(at, at + got.length), STEPPED, "stepped");
            at += got.length;
        }
        assert.equal(at, row.length);
    }
    previous = row;
}

// Rejections leave the loads and the bushings unchanged.
const loadBefore = [world.bodyLoad(l0), world.bodyLoad(l2)];
const framesBefore = world.bushingParameters(bushings[0]);
assert.throws(() => world.setLoadForce(l2, [1, 0, 0]), RangeError, "a torque load has no force");
assert.throws(() => world.setLoadPoint(l2, [1, 0, 0]), RangeError);
assert.throws(() => world.setLoadTorque(l0, [1, 0, 0]), RangeError, "a force load has no torque");
assert.throws(() => world.setLoadForce(l0, [NaN, 0, 0]), RangeError);
assert.throws(() => world.setLoadForce(l0, [1, 0, 0], { local: 1 }), RangeError);
assert.throws(() => world.setLoadForce(99, [1, 0, 0]), RangeError);
assert.throws(() => world.bodyLoad(99), RangeError);
assert.throws(() => world.bodyLoad(-1), RangeError);
assert.throws(() => world.setBushingFrames(bushings[0], { a: { position: [0, 0, 0], rotation: [0, 0, 0, 0] },
    b: { position: [0, 0, 0], rotation: [1, 0, 0, 0] } }), RangeError);
assert.throws(() => world.setBushingFrames(bushings[0], { a: { position: [Infinity, 0, 0], rotation: [1, 0, 0, 0] },
    b: { position: [0, 0, 0], rotation: [1, 0, 0, 0] } }), RangeError);
assert.throws(() => world.setBushingFrames(9, { a: { position: [0, 0, 0], rotation: [1, 0, 0, 0] },
    b: { position: [0, 0, 0], rotation: [1, 0, 0, 0] } }), RangeError);
assert.throws(() => world.bushingParameters(9), RangeError);
assert.throws(() => world.bushingFrames(9), RangeError);
assert.deepEqual([world.bodyLoad(l0), world.bodyLoad(l2)], loadBefore);
assert.deepEqual(world.bushingParameters(bushings[0]), framesBefore);
assert.equal(world.bodyLoad(l2).torque.length, 3);
if (memory !== undefined) assert.equal(world.memory.buffer.byteLength, memory, "fixed buffer, no growth");
console.log(`loads-body-access: ${rows.length} rows, largest error getters ${worst.exact}, stepped ${worst.stepped}`);
