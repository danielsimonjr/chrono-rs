// 200 compiled steps with ChShaft elements (multicore-shafts.csv) replayed
// through Wasm, each from the state before it: ChShaftsGear,
// ChShaftsPlanetary, ChShaftsGearbox, ChShaftsGearboxAngled and
// ChShaftBodyRotation in ChSystemMulticoreNSC with particles and a motor
// variable, and in ChSystemMulticoreSMC with a fixed shaft; then the limits
// and the refusals of the shaft exports.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMulticoreSmcSystem, createMulticoreSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("multicore-shafts.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 202);

// Declared before any comparison: the native replay agrees bit for bit;
// the bound leaves room for the math functions of the Wasm build.
const TOL = 1e-12;
const BODIES = 3, HEAD = 8, RECORD = 24, PARTICLES = 8, STEPS = 100;
const shaftCount = scene => scene === 0 ? 7 : 8;
const layout = scene => {
    const shafts = HEAD + 14 * BODIES;
    const motor = shafts + 3 * shaftCount(scene);
    const particles = motor + (scene === 0 ? 1 : 0);
    const records = particles + (scene === 0 ? 6 * PARTICLES : 0);
    return { shafts, motor, particles, records };
};

const body = (row, i) => {
    const s = row.slice(HEAD + 14 * i, HEAD + 14 * (i + 1));
    return { position: s.slice(0, 3), rotation: s.slice(3, 7), rotationDt: s.slice(7, 11), velocity: s.slice(11, 14) };
};
const records = (scene, row) => Array.from({ length: row[7] }, (_, k) => {
    const first = layout(scene).records + RECORD * k;
    return row.slice(first, first + RECORD);
});
const bilaterals = (scene, row) => records(scene, row).filter(r => r[0] === 0)
    .map(r => ({ bodies: [r[1], r[2]], jacobian: [r.slice(4, 10), r.slice(10, 16)], rhs: r[22] }));
const multipliers = (scene, row) => records(scene, row).map(r => r[23]);

function bodies(row, material) {
    return [
        { fixed: true, ...body(row, 0), shapes: [{ type: "box", size: [2, 2, .1], position: [0, 0, -.1], material }] },
        { mass: 2, inertia: [.02, .03, .04], ...body(row, 1), shapes: [{ type: "box", size: [.2, .15, .1], material }] },
        { mass: 1, inertia: [.004, .004, .004], ...body(row, 2), shapes: [{ type: "sphere", size: [.1], material }] },
    ];
}

function shafts(scene, row) {
    const inertia = [.5, 1.2, .3, .8, .6, .4, .9, .7];
    const first = layout(scene).shafts;
    return Array.from({ length: shaftCount(scene) }, (_, i) => ({
        inertia: inertia[i], angle: row[first + 3 * i], speed: row[first + 3 * i + 1], torque: i === 0 ? 1.5 : 0, fixed: i === 7,
    }));
}

function shaftLinks(scene) {
    const list = [
        { type: "gear", shafts: [0, 1], ratio: -2 },
        { type: "planetary", shafts: [1, 2, 3], ordinary: -.5 },
        { type: "gearbox", shafts: [4, 3], body: 1, direction: [2, 0, 0], ratio: .25 },
        { type: "gearboxAngled", shafts: [5, 4], body: 1, directions: [[1, 0, 0], [0, 1, 0]], ratio: 1.5 },
        { type: "bodyRotation", shaft: 6, body: 2, direction: [0, 0, 2] },
        { type: "gearboxAngled", shafts: [6, 5], body: 2, directions: [[0, 0, 1], [1, 0, 0]], ratio: -.8 },
    ];
    if (scene === 1) list.push({ type: "gear", shafts: [7, 0], ratio: 1 });
    return list;
}

async function system(scene, row, time) {
    if (scene === 1) {
        return createMulticoreSmcSystem(module, {
            compiledQuirks: true, bilateralIterations: 60, bodies: bodies(row, { friction: .4, young: 1e7 }),
            shafts: shafts(1, row), shaftLinks: shaftLinks(1),
        });
    }
    const p = row.slice(layout(0).particles, layout(0).particles + 6 * PARTICLES);
    const particles = {
        positions: Array.from({ length: PARTICLES }, (_, i) => p.slice(6 * i, 6 * i + 3)),
        velocities: Array.from({ length: PARTICLES }, (_, i) => p.slice(6 * i + 3, 6 * i + 6)),
        kernelRadius: .1, collisionEnvelope: .001, mass: .05, contactRecoverySpeed: .5, maxVelocity: 20, mu: .2, contactMu: .3,
    };
    return createMulticoreSystem(module, {
        compiledQuirks: true, envelope: .005, mode: "sliding", iterations: { normal: 0, sliding: 30 }, bilateralIterations: 40,
        bodies: bodies(row, { friction: .4 }), particles, shafts: shafts(0, row), shaftLinks: shaftLinks(0),
        motors: [{ speed: .5 + 3 * time, aux: row[layout(0).motor] }],
    });
}

let worst = 0;
const compare = (got, want, what) => {
    assert.equal(got.length, want.length, what);
    got.forEach((a, j) => {
        const e = Math.abs(a - want[j]);
        worst = Math.max(worst, e);
        assert.ok(e < TOL, `${what} value ${j}: ${a} vs ${want[j]}`);
    });
};
for (let scene = 0; scene < 2; ++scene) {
    const dt = scene === 0 ? .005 : 5e-4;
    let time = 0;
    for (let k = 1; k <= STEPS; ++k) {
        const [before, row] = [rows[(STEPS + 1) * scene + k - 1], rows[(STEPS + 1) * scene + k]];
        const what = `scene ${scene} step ${k}`;
        const sys = await system(scene, before, time);
        time += dt;
        sys.setBilaterals(bilaterals(scene, row));
        const out = sys.step(dt);
        assert.deepEqual([out.contacts, out.iterations], [row[2], row[5]], what);
        assert.ok(Math.abs(out.residual - row[6]) <= TOL * Math.abs(row[6]), `${what}: ${out.residual} vs ${row[6]}`);
        const state = out.bodies.flatMap(b => [...b.position, ...b.rotation, ...b.velocity]);
        const want = Array.from({ length: BODIES }, (_, i) => {
            const s = body(row, i);
            return [...s.position, ...s.rotation, ...s.velocity];
        }).flat();
        compare(state, want, `${what} bodies`);
        const s = sys.shafts();
        const first = layout(scene).shafts;
        compare(s.shafts.flatMap(x => [x.angle, x.speed, x.acceleration]), row.slice(first, first + 3 * shaftCount(scene)), `${what} shafts`);
        const lambda = sys.bilateralImpulses();
        compare(lambda, multipliers(scene, row), `${what} multipliers`);
        // ConstraintsFetch_react(1 / step): the multiplier times the factor
        // (ChSystemMulticore.cpp:121), negated for ChShaftBodyRotation (the
        // fifth item).
        const items = lambda.slice(lambda.length - shaftLinks(scene).length);
        compare(s.reactions, items.map((g, i) => (i === 4 ? -g : g) * (1 / dt)), `${what} reactions`);
        if (scene === 0) {
            compare(s.motors, [row[layout(0).motor]], `${what} motor`);
            const p = sys.particles().flatMap(x => [...x.position, ...x.velocity]);
            compare(p, row.slice(layout(0).particles, layout(0).records), `${what} particles`);
        }
    }
}

// Refusals leave the system unchanged.
{
    const sys = await createMulticoreSystem(module, { bodies: [{ position: [0, 0, 1], collide: false }] });
    assert.equal(sys.addShaft({ inertia: 2 }), 0);
    assert.throws(() => sys.addShaft({ inertia: 0 }), RangeError);
    assert.throws(() => sys.addShaft({ inertia: 1, speed: NaN }), RangeError);
    assert.throws(() => sys.addShaftLink({ type: "gear", shafts: [0, 1], ratio: 2 }), RangeError);
    assert.throws(() => sys.addShaftLink({ type: "gear", shafts: [0, 0], ratio: 2 }), RangeError);
    assert.throws(() => sys.addShaftLink({ type: "bodyRotation", shaft: 0, body: 1, direction: [0, 0, 1] }), RangeError);
    assert.throws(() => sys.addShaftLink({ type: "clutch", shafts: [0, 0] }), RangeError);
    assert.throws(() => sys.setShaft(1, {}), RangeError);
    assert.throws(() => sys.setMotorSpeed(0, 1), RangeError);
    assert.throws(() => sys.addMotor({ speed: Infinity }), RangeError);
    let s = sys.shafts();
    assert.deepEqual([s.shafts.length, s.motors.length, s.reactions.length], [1, 0, 0]);
    assert.equal(sys.addShaftLink({ type: "bodyRotation", shaft: 0, body: 0, direction: [0, 0, 1] }), 0);
    assert.equal(sys.addMotor({ speed: 2 }), 0);
    sys.setMotorSpeed(0, 3);
    sys.step(.01);
    s = sys.shafts();
    assert.deepEqual(s.motors, [.03]);
    assert.equal(s.reactions.length, 1);
}

// The largest counts: 4096 shafts joined by 4096 gears and 4096 motors in
// one step, and one more of each is refused.
{
    const list = Array.from({ length: 4096 }, () => ({ inertia: 1, speed: 1 }));
    const gears = Array.from({ length: 4096 }, (_, i) => ({ type: "gear", shafts: [i, (i + 1) % 4096], ratio: 1 }));
    const motors = Array.from({ length: 4096 }, () => ({ speed: 1 }));
    const big = await createMulticoreSystem(module, { shafts: list, shaftLinks: gears, motors, bilateralIterations: 2, iterations: { sliding: 0 } });
    assert.throws(() => big.addShaft({}), RangeError);
    assert.throws(() => big.addShaftLink({ type: "gear", shafts: [0, 2], ratio: 1 }), RangeError);
    assert.throws(() => big.addMotor({}), RangeError);
    big.step(.01);
    const s = big.shafts();
    assert.equal(s.shafts.length, 4096);
    const mib = big.memory() / 2 ** 20;
    assert.ok(mib < 96, `${mib} MiB`);
    console.log(`multicore shafts: 200 steps, largest error ${worst}; 4096 shafts, gears and motors in ${mib} MiB`);
}
