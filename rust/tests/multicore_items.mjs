// 160 compiled steps with the items of AddOtherPhysicsItem that load shafts
// and bodies and with ChShaftBodyTranslation (multicore-items.csv), replayed
// through Wasm from the start state of each row, with a second step where
// the reference goes on without a change; then the limits and refusals.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMulticoreSmcSystem, createMulticoreSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("multicore-items.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const STEPS = 40, SHAFTS = 32, REACTIONS = 56;
assert.equal(rows.length, 8 * STEPS);

// Declared before any comparison: state values and multipliers; an
// acceleration and a reaction are such a value over the step.
const TOL = 1e-11;

const at = (row, i) => {
    const s = row.slice(4 + 14 * i, 18 + 14 * i);
    return { position: s.slice(0, 3), rotation: s.slice(3, 7), rotationDt: s.slice(7, 11), velocity: s.slice(11) };
};
const ramp = (intercept, slope, time) => ({ type: "ramp", intercept: intercept + slope * time, slope });
const inertia = [.5, 1.2, .3, .8, .6, .4, .9, .7];

async function system(scene, row) {
    const options = {
        compiledQuirks: scene % 2 === 0, bilateralIterations: 60,
        bodies: [
            { fixed: true, shapes: [{ type: "box", size: [2, 2, .1], position: [0, 0, -.1] }] },
            { mass: 2, inertia: [.02, .03, .04], ...at(row, 0), shapes: [{ type: "sphere", size: [.1] }] },
            { mass: 1, inertia: [.01, .02, .015], ...at(row, 1), shapes: [{ type: "sphere", size: [.1] }] },
        ],
        shafts: inertia.map((value, i) => ({
            inertia: value, angle: row[SHAFTS + 3 * i], speed: row[SHAFTS + 3 * i + 1], torque: i === 2 ? 1.5 : 0,
        })),
        shaftLinks: [
            { type: "bodyTranslation", shaft: 6, body: 1, direction: [1, 2, -.5], position: [.03, -.02, .05] },
            { type: "gear", shafts: [6, 7], ratio: 1.5 },
        ],
    };
    const sys = await (scene < 2 ? createMulticoreSystem : createMulticoreSmcSystem)(module, options);
    const time = row[3];
    [
        { type: "torque", shafts: [0, 1], torque: ramp(.5, 30, time) },
        { type: "torque", shafts: [4, 0], torque: .75 },
        { type: "torsionSpring", shafts: [1, 2], stiffness: 40, damping: .7 },
        { type: "thermalEngine", shafts: [2, 3], curve: [[-5, 2], [0, 8], [10, 20]], throttle: .6 },
        { type: "torqueConverter", shafts: [3, 4, 5], capacity: [[0, 12], [.5, 14], [1, 30]], torqueRatio: [[0, 2], [.8, 1.1], [1, 1]] },
    ].forEach((load, i) => assert.equal(sys.addShaftLoad(load), i));
    assert.equal(sys.addBodyLoad(1, { force: [3, -2, 5], local: true, point: [.1, .05, -.02], modulation: ramp(1, 20, time) }), 0);
    assert.equal(sys.addBodyLoad(2, { force: [1, 2, 3], point: [.1, 1.05, .52], pointLocal: false }), 1);
    assert.equal(sys.addBodyLoad(2, { torque: [.2, -.1, .3] }), 2);
    return sys;
}

let worst = 0;
const compare = (got, want, bound, what) => {
    assert.equal(got.length, want.length, what);
    got.forEach((a, j) => {
        const e = Math.abs(a - want[j]);
        worst = Math.max(worst, e / bound * TOL);
        assert.ok(e < bound, `${what} value ${j}: ${a} vs ${want[j]}`);
    });
};
for (let scene = 0; scene < 4; ++scene) {
    const dt = scene < 2 ? 2e-3 : 5e-4;
    for (let k = 1; k <= STEPS; ++k) {
        const first = 2 * (STEPS * scene + k - 1);
        const second = k < STEPS && !((k + 1) % 10 === 0 && k + 1 < STEPS);
        const what = `scene ${scene} step ${k}`;
        const sys = await system(scene, rows[first]);
        for (const row of second ? [rows[first + 1], rows[first + 3]] : [rows[first + 1]]) {
            const out = sys.step(dt);
            const state = out.bodies.slice(1).flatMap(b => [...b.position, ...b.rotation, ...b.velocity]);
            const want = [0, 1].flatMap(i => {
                const b = at(row, i);
                return [...b.position, ...b.rotation, ...b.velocity];
            });
            compare(state, want, TOL, `${what} bodies`);
            const s = sys.shafts();
            const shaft = i => row.slice(SHAFTS + 3 * i, SHAFTS + 3 * i + 3);
            compare(s.shafts.flatMap(x => [x.angle, x.speed]), inertia.flatMap((_, i) => shaft(i).slice(0, 2)), TOL, `${what} shafts`);
            compare(s.shafts.map(x => x.acceleration), inertia.map((_, i) => shaft(i)[2]), TOL / dt, `${what} accelerations`);
            compare(s.reactions, row.slice(REACTIONS, REACTIONS + 2), TOL / dt, `${what} reactions`);
            const n = row[REACTIONS + 2];
            compare(sys.bilateralImpulses(), row.slice(REACTIONS + 3, REACTIONS + 3 + n), TOL, `${what} multipliers`);
        }
    }
}

// Refusals leave the system unchanged.
for (const create of [createMulticoreSystem, createMulticoreSmcSystem]) {
    const make = () => create(module, {
        bodies: [{ position: [0, 0, 1], collide: false }, { position: [0, 0, 3], collide: false }], shafts: [{}, {}, {}],
    });
    const sys = await make();
    for (const load of [
        { type: "torque", shafts: [0, 0], torque: 1 }, { type: "torque", shafts: [0, 3], torque: 1 },
        { type: "torque", shafts: [0, 1], torque: NaN }, { type: "torque", shafts: [0, 1], torque: { type: "square" } },
        { type: "torsionSpring", shafts: [0, 1], stiffness: -1 }, { type: "thermalEngine", shafts: [0, 1], throttle: 2 },
        { type: "thermalEngine", shafts: [0, 1], curve: [[1, 1], [0, 1]] }, { type: "torqueConverter", shafts: [0, 1] },
        { type: "torqueConverter", shafts: [0, 1, 1] }, { type: "torqueConverter", shafts: [0, 1, 2], capacity: [[0, 0]] },
        { type: "clutch", shafts: [0, 1] },
    ]) assert.throws(() => sys.addShaftLoad(load), RangeError, JSON.stringify(load));
    for (const [body, load] of [
        [2, { force: [1, 0, 0] }], [0, {}], [0, { force: [1, 0, NaN] }], [0, { torque: [1, 0, 0], reaction: 0 }],
        [0, { torque: [1, 0, 0], reaction: 2 }],
    ]) assert.throws(() => sys.addBodyLoad(body, load), RangeError, JSON.stringify(load));
    assert.throws(() => sys.addShaftLink({ type: "bodyTranslation", shaft: 0, body: 2, direction: [1, 0, 0] }), RangeError);
    assert.throws(() => sys.addShaftLink({ type: "bodyTranslation", shaft: 3, body: 0, direction: [1, 0, 0] }), RangeError);
    const plain = await make();
    assert.deepEqual(sys.step(.01), plain.step(.01));
    assert.deepEqual(sys.shafts(), plain.shafts());
    // A torque pair of ChLoadBodyBodyTorque as compiled is accepted too.
    assert.equal(sys.addBodyLoad(0, { torque: [1, 0, 0], reaction: 1, compiledQuirks: true }), 0);

    // A local torque turns with its body. As compiled, it takes the rotation since the load was added, so that at first it
    // is the same torque in the world.
    const turned = async load => {
        const s = await create(module, { bodies: [
            { position: [0, 0, 1], rotation: [Math.SQRT1_2, 0, 0, Math.SQRT1_2], collide: false }, { position: [0, 0, 3], collide: false }] });
        s.addBodyLoad(0, { reaction: 1, ...load });
        return s.step(.01).bodies.flatMap(b => b.angularVelocity);
    };
    const near = (a, b) => a.every((x, i) => Math.abs(x - b[i]) < 1e-15);
    const [x, y] = [await turned({ torque: [1, 0, 0] }), await turned({ torque: [0, 1, 0] })];
    assert.ok(!near(x, y));
    assert.ok(near(await turned({ torque: [1, 0, 0], local: true }), y));
    assert.ok(near(await turned({ torque: [1, 0, 0], local: true, compiledQuirks: true }), x));
}

// The largest counts, and one more of each is refused.
{
    const big = await createMulticoreSystem(module, {
        bodies: [{ collide: false }], shafts: [{}, {}, {}], bilateralIterations: 2, iterations: { sliding: 0 },
    });
    const curve = Array.from({ length: 65536 }, (_, i) => [i, 1]);
    assert.equal(big.addShaftLoad({ type: "thermalEngine", shafts: [0, 1], curve }), 0);
    assert.throws(() => big.addShaftLoad({ type: "thermalEngine", shafts: [0, 1] }), RangeError);
    for (let i = 1; i < 4096; ++i) big.addShaftLoad({ type: "torque", shafts: [0, 1], torque: 1 });
    assert.throws(() => big.addShaftLoad({ type: "torque", shafts: [0, 1], torque: 1 }), RangeError);
    for (let i = 0; i < 4096; ++i) big.addBodyLoad(0, { force: [1, 0, 0] });
    assert.throws(() => big.addBodyLoad(0, { force: [1, 0, 0] }), RangeError);
    const out = big.step(.01);
    assert.ok(Math.abs(out.bodies[0].velocity[0] - 40.96) < 1e-9);
    const mib = big.memory() / 2 ** 20;
    assert.ok(mib < 96, `${mib} MiB`);
    console.log(`multicore items: 160 steps, largest error ${worst}; 4096 loads of each kind in ${mib} MiB`);
}
