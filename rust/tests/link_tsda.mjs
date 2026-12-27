// ChLinkTSDA through Wasm: the replay of link_tsda.rs on the same compiled rows (link-tsda.csv) with the functors and
// the ODE in JavaScript, the documented defaults, rejection of bad input with the state unchanged, the archive and the
// memory. Tolerances as link_tsda.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createLinkTSDA } from "../web/chrono.mjs";

const source = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const cases = [];
for (const line of (await readFile(new URL("link-tsda.csv", import.meta.url), "utf8")).trim().split("\n")) {
    const v = line.split(",").map(Number);
    if (v[0] === 0) cases.push([]);
    assert.equal(v[1], cases.length - 1);
    cases.at(-1).push(v.slice(2));
}
assert.equal(cases.length, 11);
const TOL = 4e-13, JACOBIAN_TOL = 4e-5;

const cubic = {
    evaluate(s) {
        const x = s.length - s.restLength;
        return 5 * s.time - 40 * x * x * x - 3 * s.velocity * Math.abs(s.velocity);
    },
    exportJSON: () => "cubic",
};
const ofStates = s => 100 * s.states[0] - 20 * s.velocity;
const coupled = analytic => ({
    initialConditions: link => { assert.equal(typeof link.getLength(), "number"); return [0.3, -0.2]; },
    rhs: ({ states: y, time, length, velocity }) =>
        [-3 * y[0] + y[1] * time + y[0] * y[1], 2 * y[0] * y[0] - y[1] + length * velocity],
    ...(analytic && { jacobian: ({ states: y, time }, f) => [[-3 + y[1], time + y[0]], [4 * y[0] + 1000 * f[0], -1]] }),
});
const body = v => ({ position: v.slice(0, 3), rotation: v.slice(3, 7), velocity: v.slice(7, 10),
    angularVelocity: v.slice(10, 13) });
const bodiesOf = v => [body(v.slice(45, 58)), body(v.slice(58, 71))];

/** The link of the input row before its update. */
async function make(v, compiledQuirks, stiff = v[2] === 1) {
    const link = await createLinkTSDA(source, { ...(v[4] === 1 && { restLength: v[5] }), stiffness: v[6],
        damping: v[7], actuator: v[8], stiff, compiledQuirks });
    if (v[0] > 0) link.registerForceFunctor(v[0] === 1 ? cubic : ofStates);
    if (v[1] > 0) link.registerODE(coupled(v[1] === 2));
    link.setBodies(body(v.slice(19, 32)), body(v.slice(32, 45)));
    link.initialize(v.slice(13, 16), v.slice(16, 19), { local: v[3] === 1 });
    link.setDisabled(v[9] === 1);
    link.setBodies(...bodiesOf(v));
    return link;
}
async function updated(v, compiledQuirks, stiff) {
    const link = await make(v, compiledQuirks, stiff);
    link.update(v[12]);
    if (v[11] === 1) { link.setStiff(false); link.update(v[12]); }
    return link;
}
function state(l, fixed = false) {
    const n = l.getNumStates(), full = s => Array.from({ length: n }, (_, i) => s[i] ?? 0);
    return [l.getRestLength(), l.getLength(), l.getDeformation(), l.getVelocity(), l.getForce(), ...l.getPoint1Rel(),
        ...l.getPoint2Rel(), ...l.getPoint1Abs(), ...l.getPoint2Abs(), ...l.getFrame1Rel().position,
        ...l.getFrame2Rel().position, ...l.reactionForce(), n, Number(l.isActive()), ...l.generalizedForce(),
        ...full(l.stateGather()), ...full(l.stateGatherAcceleration()), ...l.loadResidualF(1.5, [!fixed, true]),
        ...l.loadResidualMv(Array.from({ length: n }, (_, i) => i + 1), 2), ...l.loadLumpedMass(3)];
}
const compare = (got, want, tol, what) => {
    assert.equal(got.length, want.length, what);
    return got.reduce((worst, g, i) => {
        const e = Math.abs(g - want[i]);
        assert.ok(e <= tol, `${what} column ${i}: ${g} against ${want[i]}`);
        return Math.max(worst, e);
    }, 0);
};

let worst = 0, worstJacobian = 0;
for (const [c, rows] of cases.entries()) {
    const v = rows[0], link = await updated(v, true);
    worst = Math.max(worst, compare(state(link, v[10] === 1), rows[1], TOL, `case ${c}`));
    const j = link.jacobians();
    assert.equal(j !== null, rows.length === 5);
    if (j) {
        [j.stiffness, j.damping, link.loadKRM(0.7, 0.3)].forEach((m, i) => {
            worstJacobian = Math.max(worstJacobian, compare(m.flat(), rows[2 + i], JACOBIAN_TOL, `case ${c} matrix ${i}`));
        });
    }
    // By default a stiff link gives the values of the same link that is not stiff, and no Jacobians once not stiff.
    const now = await updated(v, false);
    assert.deepEqual(state(now), state(await updated(v, false, false)));
    if (v[11] === 1) assert.ok(now.jacobians() === null && now.loadKRM(1, 1) === null && j);
    if (v[1] > 0 && v[9] === 0) assert.deepEqual([now.loadLumpedMass(3), link.loadLumpedMass(3)], [[3, 3], [1, 1]]);
}
// CalculateJac gets the current states: y1 - 3 and t + y0.
const analytic = (await updated(cases[6][0], false)).jacobians().damping;
assert.deepEqual([analytic[12][12], analytic[12][13]], [-3.2, cases[6][0][12] + 0.3]);
// An axial spring: the derivative of its force along the axis.
const still = x => ({ position: [x, 0, 0], rotation: [1, 0, 0, 0] });
const axial = await createLinkTSDA(source, { restLength: 1.5, stiffness: 120, damping: 7, stiff: true });
axial.setBodies(still(2), still(0));
axial.initialize([0, 0, 0], [0, 0, 0]);
axial.update(0);
assert.equal(axial.getForce(), -60);
assert.ok(Math.abs(axial.jacobians().stiffness[0][0] + 120) < 2e-5 && Math.abs(axial.jacobians().damping[0][0] + 7) < 2e-5);
assert.deepEqual([axial.isStiff(), axial.getSpringCoefficient(), axial.getDampingCoefficient(), axial.getActuatorForce()],
    [true, 120, 7, 0]);

// Rejected input leaves the link unchanged.
const v = cases[5][0], time = v[12], link = await updated(v, false);
const before = [state(link), link.jacobians()];
const same = () => assert.deepEqual([state(link), link.jacobians()], before);
for (const bad of [NaN, Infinity, "1", undefined]) {
    for (const set of ["setRestLength", "setSpringCoefficient", "setDampingCoefficient", "setActuatorForce", "update"])
        assert.throws(() => link[set](bad), set);
    assert.throws(() => link.setStates([0, bad]));
    assert.throws(() => link.initialize([0, 0, bad], [0, 0, 0]));
    assert.throws(() => link.setBodies(still(0), still(bad)));
    assert.throws(() => link.stateScatter([bad, 0], time));
    assert.throws(() => link.registerODE({ initialConditions: [bad], rhs: () => [0] }));
    same();
}
for (const flag of ["setStiff", "setDisabled", "setBroken", "setCompiledQuirks"]) assert.throws(() => link[flag](1));
assert.throws(() => link.setStates([1]));
assert.throws(() => link.stateScatter([1], time));
assert.throws(() => link.stateScatter([1e200, 1e200], time));
assert.throws(() => link.loadResidualMv([1]));
assert.throws(() => link.registerForceFunctor(3));
assert.throws(() => link.registerODE({ initialConditions: [1] }));
assert.throws(() => link.registerODE({ initialConditions: Array(65).fill(0), rhs: s => s.states }));
same();
for (const functor of [() => NaN, () => "1", () => { throw new Error("functor"); }]) {
    link.registerForceFunctor(functor);
    assert.throws(() => link.update(time));
    link.registerForceFunctor(ofStates);
    same();
}
await assert.rejects(createLinkTSDA(source, { stiffness: NaN }));
await assert.rejects(createLinkTSDA(source, { stiff: 1 }));
assert.equal(link.exportJSON(), null);
link.registerForceFunctor(cubic);
assert.equal(link.getForceFunctor(), cubic);
assert.equal(link.exportJSON(), "cubic");
link.registerForceFunctor(ofStates);

// IntStateScatter: the states, then the update; a broken link keeps its states.
link.stateScatter([0.7, 0.1], time);
assert.deepEqual(link.getStates(), [0.7, 0.1]);
assert.equal(link.getForce(), 100 * 0.7 - 20 * link.getVelocity());
link.setBroken(true);
link.stateScatter([5, 6], time);
assert.deepEqual([link.getStates(), link.stateGather(), link.isActive()], [[0.7, 0.1], [], false]);

// ArchiveOut and ArchiveIn: the restored link evaluates alike; a damaged archive is refused unchanged.
for (const [c, rows] of cases.entries()) {
    const from = await updated(rows[0], false), bytes = from.checkpoint(), to = await make(cases[0][0], false);
    to.restore(bytes);
    assert.deepEqual([to.checkpoint(), to.getForceFunctor(), to.getNumStates()], [bytes, null, 0]);
    if (rows[0][0] > 0) to.registerForceFunctor(rows[0][0] === 1 ? cubic : ofStates);
    if (rows[0][1] > 0) to.registerODE(coupled(rows[0][1] === 2));
    to.setBodies(...bodiesOf(rows[0]));
    to.update(rows[0][12]);
    assert.deepEqual([state(to), to.jacobians()], [state(from), from.jacobians()], `case ${c}`);
    const damaged = bytes.slice();
    damaged[bytes.length >> 1] ^= 1;
    for (const bad of [damaged, bytes.slice(1), new Uint8Array(1025), [1]]) assert.throws(() => to.restore(bad));
    assert.deepEqual(state(to), state(from));
}

// The largest number of states: 64, stiff, in the instance that holds them.
const { instantiate } = WebAssembly;
let raw;
WebAssembly.instantiate = async (...args) => {
    const instance = await instantiate(...args);
    raw = instance.exports;
    return instance;
};
const big = await createLinkTSDA(source, { stiffness: 10, stiff: true });
WebAssembly.instantiate = instantiate;
big.registerODE({ initialConditions: Array(64).fill(0.5), rhs: s => s.states.map(y => -2 * y) });
big.setBodies(still(1), still(0));
big.initialize([0, 0, 0], [0, 0, 0]);
big.update(0);
const damping = big.jacobians().damping;
assert.ok(damping.length === 76 && Math.abs(damping[75][75] + 2) < 1e-6 && damping[75][74] === 0);
// A flag of the raw export is any number that is not 0: with the flag 100, one force is asked and not 100.
let fresh;
WebAssembly.instantiate = async (...args) => {
    const instance = await instantiate(...args);
    fresh = instance.exports;
    return instance;
};
await createLinkTSDA(source, { stiffness: 10 });
WebAssembly.instantiate = instantiate;
fresh.mesh_values(1);
assert.equal(fresh.link_tsda_finish(0, 100, 0), 1);
const memory = raw.memory.buffer.byteLength;
assert.ok(memory < 96 * 2 ** 20, `${memory}`);
console.log(`link tsda: ${cases.length} cases, worst ${worst.toExponential(2)}, Jacobians ${worstJacobian.toExponential(2)}, ` +
    `memory ${(memory / 2 ** 20).toFixed(1)} MiB`);
