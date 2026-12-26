// ChLinkRSDA through Wasm: the replay of link_rsda.rs on the same compiled rows (link-rsda.csv) with the functor in
// JavaScript, the documented defaults, rejection of bad input with the state unchanged, the archive and the memory.
// Tolerances as link_rsda.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createLinkRSDA, createTorqueFunctors } from "../web/chrono.mjs";

const source = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const cases = [], quarter = [];
for (const line of (await readFile(new URL("link-rsda.csv", import.meta.url), "utf8")).trim().split("\n")) {
    const v = line.split(",").map(Number), row = v.slice(2);
    if (v[0] === 0) cases.push({ input: row, updates: [] });
    else if (v[0] === 1) cases.at(-1).updates.push({ v: row, matrices: [] });
    else if (v[0] === 5) quarter.push(row);
    else cases.at(-1).updates.at(-1).matrices.push(row);
}
assert.deepEqual([cases.length, quarter.length], [6, 3]);
const TOL = 5e-13, JACOBIAN_TOL = 2e-4, TAU = 2 * Math.PI;
const cubic = {
    evaluate(time, restAngle, angle, velocity) {
        const x = angle - restAngle;
        return 5 * time - 4 * x * x * x - 3 * velocity * Math.abs(velocity);
    },
};
const frame = v => ({ position: v.slice(0, 3), rotation: v.slice(3, 7) });
const body = v => ({ ...frame(v), velocity: v.slice(7, 10), angularVelocity: v.slice(10, 13) });
const flat = f => [...f.position, ...f.rotation];
async function make(v, compiledQuirks) {
    const link = await createLinkRSDA(source, { ...(v[3] === 1 && { restAngle: v[4] }), stiffness: v[5], damping: v[6],
        actuator: v[7], numInitRevolutions: v[8], stiff: v[1] === 1, compiledQuirks });
    if (v[0] === 1) link.registerTorqueFunctor(cubic);
    link.setBodies(body(v.slice(23, 36)), body(v.slice(36, 49)));
    if (v[2] === 0) link.initialize(frame(v.slice(9, 16)));
    else link.initialize(frame(v.slice(9, 16)), frame(v.slice(16, 23)), { local: v[2] === 1 });
    return link;
}
function step(link, v) {
    link.setDisabled(v[1] === 1);
    link.setStiff(v[3] === 1);
    link.setBodies(body(v.slice(4, 17)), body(v.slice(17, 30)));
    link.update(v[0]);
}
const state = (l, fixed = false) => [l.getRestAngle(), l.getAngle(), l.getDeformation(), l.getVelocity(), l.getTorque(),
    ...flat(l.getVisualModelFrame()), ...flat(l.getFrame1Rel()), ...flat(l.getFrame2Rel()), Number(l.isActive()),
    l.saveInternalState().turns, l.saveInternalState().lastAngle, ...l.loadResidualF(1.5, [!fixed, true]).flat()];
const compare = (got, want, tol, what) => {
    assert.equal(got.length, want.length, what);
    return got.reduce((worst, g, i) => {
        const e = Math.abs(g - want[i]) / Math.max(1, Math.abs(want[i]));
        assert.ok(e <= tol, `${what} column ${i}: ${g} against ${want[i]}`);
        return Math.max(worst, e);
    }, 0);
};

let worst = 0, worstJacobian = 0, turnsDiffer = 0, functorDiffers = 0;
for (const [c, { input, updates }] of cases.entries()) {
    const link = await make(input, true), now = await make(input, false);
    let last = now.getAngle();
    for (const [i, { v, matrices }] of updates.entries()) {
        step(link, v);
        worst = Math.max(worst, compare(state(link, v[2] === 1), v.slice(30), TOL, `case ${c} update ${i}`));
        const j = link.jacobians();
        assert.equal(j !== null, input[1] === 1);
        if (matrices.length === 3) [j.stiffness, j.damping, link.loadKRM(0.7, 0.3)].forEach((m, k) => {
            worstJacobian = Math.max(worstJacobian, compare(m.flat(), matrices[k], JACOBIAN_TOL, `case ${c} matrix ${k}`));
        });
        // By default the angle follows the bodies and the torque sees all of its turns.
        step(now, v);
        assert.ok(Math.abs(now.getAngle() - last) < 3.1);
        last = now.getAngle();
        const x = now.getDeformation(), rate = now.getVelocity();
        const want = input[0] === 1 ? 5 * v[0] - 4 * x * x * x - 3 * rate * Math.abs(rate) : 2.5 - 12 * x - 0.7 * rate;
        assert.ok(Math.abs(now.getTorque() - want) < 1e-12 * Math.max(1, Math.abs(want)));
        turnsDiffer += Math.abs(now.getAngle() - link.getAngle()) > 1;
        functorDiffers += input[0] === 1 && Math.abs(now.getTorque() - link.getTorque()) > 1;
        assert.equal(now.jacobians() !== null, v[3] === 1);
        assert.equal(now.loadKRM(1, 1) !== null, v[3] === 1);
    }
}
assert.ok(turnsDiffer > 0 && functorDiffers > 0);

// Four turns, then back through zero: the compiled link loses two of them (ChLinkRSDA.cpp, AdjustAngle).
const at = angle => ({ position: [0, 0, 0], rotation: [Math.cos(angle / 2), 0, 0, Math.sin(angle / 2)] });
for (const compiledQuirks of [false, true]) {
    const link = await createLinkRSDA(source, { numInitRevolutions: 4, compiledQuirks });
    link.setBodies(at(0), at(0));
    link.initialize(at(0));
    for (const a of [-0.1, -0.2]) { link.setBodies(at(0), at(a)); link.update(0); }
    assert.ok(Math.abs(link.getAngle() - ((compiledQuirks ? 2 : 4) * TAU - 0.2)) < 1e-14);
}
// A quarter turn whose compiled angle is not a number.
for (const v of quarter) {
    const link = await createLinkRSDA(source);
    link.setBodies({ position: [0, 0, 0], rotation: v.slice(0, 4) }, { position: [0, 0, 0], rotation: v.slice(4, 8) });
    link.initialize(at(0), at(0), { local: true });
    assert.ok(Math.abs(link.getAngle() - Math.PI / 2) < 3e-8);
}
// A coaxial link: the derivatives are the coefficients, and the torque functors of ChForceFunctors.h fit.
const coaxial = await createLinkRSDA(source, { restAngle: 0.5, stiffness: 12, damping: 0.7, stiff: true });
coaxial.setBodies(at(0), at(0));
coaxial.initialize(at(0));
coaxial.update(0);
assert.deepEqual([coaxial.getTorque(), coaxial.getAxis(), coaxial.isStiff()], [6, [0, 0, 1], true]);
assert.deepEqual(coaxial.generalizedTorques().map(t => t[2]), [-6, 6]);
assert.deepEqual([coaxial.getSpringCoefficient(), coaxial.getDampingCoefficient(), coaxial.getActuatorTorque()], [12, 0.7, 0]);
const j = coaxial.jacobians();
assert.ok(Math.abs(j.stiffness[11][11] + 12) < 1e-6 && Math.abs(j.damping[5][11] - 0.7) < 1e-6);
assert.equal(coaxial.exportJSON(), null);
const functors = await createTorqueFunctors(source), spring = functors.linearSpringDamperTorque(12, 0.7);
coaxial.registerTorqueFunctor(spring);
coaxial.update(0);
assert.equal(coaxial.getTorque(), 6);
assert.equal(coaxial.getTorqueFunctor(), spring);
assert.equal(JSON.parse(coaxial.exportJSON()).type, "LinearSpringDamperTorque");

// Rejected input leaves the link unchanged.
const { input, updates } = cases[2], { v } = updates[4], link = await make(input, false);
step(link, v);
const read = () => [state(link), link.jacobians(), link.checkpoint()], before = read();
const same = () => assert.deepEqual(read(), before);
for (const bad of [NaN, Infinity, "1", undefined]) {
    for (const set of ["setRestAngle", "setSpringCoefficient", "setDampingCoefficient", "setActuatorTorque",
        "setNumInitRevolutions", "update"]) assert.throws(() => link[set](bad), set);
    assert.throws(() => link.loadInternalState({ turns: 0, lastAngle: bad }));
    assert.throws(() => link.loadInternalState({ turns: bad, lastAngle: 0 }));
    assert.throws(() => link.initialize({ position: [0, bad, 0], rotation: [1, 0, 0, 0] }));
    assert.throws(() => link.setBodies(at(0), { ...at(0), angularVelocity: [bad, 0, 0] }));
    same();
}
for (const flag of ["setStiff", "setDisabled", "setBroken", "setCompiledQuirks"]) assert.throws(() => link[flag](1));
assert.throws(() => link.setNumInitRevolutions(1.5));
assert.throws(() => link.setNumInitRevolutions(2 ** 31));
assert.throws(() => link.initialize({ position: [0, 0, 0], rotation: [2, 0, 0, 0] }));
assert.throws(() => link.initialize(at(0), undefined, { local: 1 }));
assert.throws(() => link.registerTorqueFunctor(3));
same();
link.registerTorqueFunctor(() => NaN);
assert.throws(() => link.update(v[0]));
link.registerTorqueFunctor(cubic);
same();
await assert.rejects(createLinkRSDA(source, { restAngle: NaN }));
await assert.rejects(createLinkRSDA(source, { numInitRevolutions: 0.5 }));
link.setBroken(true);
assert.ok(!link.isActive() && link.loadResidualF().flat().every(t => t === 0));

// ArchiveOut, ArchiveIn and the internal state: a restored link goes on with the same turns.
for (const { input, updates } of cases) {
    const l = await make(input, false), restored = await make(cases[0].input, false), internal = await make(input, false);
    for (const u of updates.slice(0, 12)) step(l, u.v);
    const bytes = l.checkpoint();
    restored.restore(bytes);
    assert.deepEqual([restored.checkpoint(), restored.getTorqueFunctor()], [bytes, null]);
    if (input[0] === 1) restored.registerTorqueFunctor(cubic);
    internal.loadInternalState(l.saveInternalState());
    for (const u of updates.slice(12)) {
        for (const x of [l, restored, internal]) step(x, u.v);
        assert.deepEqual([state(restored), state(internal)], [state(l), state(l)]);
    }
    const damaged = bytes.slice();
    damaged[bytes.length >> 1] ^= 1;
    for (const bad of [damaged, bytes.slice(1), new Uint8Array(1025), [1]]) assert.throws(() => restored.restore(bad));
    assert.deepEqual(state(restored), state(l));
}

// The memory of an instance that evaluated a stiff functor link and read an archive of the largest accepted size.
const { instantiate } = WebAssembly;
let raw;
WebAssembly.instantiate = async (...args) => {
    const instance = await instantiate(...args);
    raw = instance.exports;
    return instance;
};
const measured = await make(cases[2].input, false);
WebAssembly.instantiate = instantiate;
for (const u of cases[2].updates) step(measured, u.v);
assert.throws(() => measured.restore(new Uint8Array(1024)));
const memory = raw.memory.buffer.byteLength;
assert.ok(memory < 96 * 2 ** 20, `${memory}`);
console.log(`link rsda: ${cases.length} cases, worst ${worst.toExponential(2)}, Jacobians ` +
    `${worstJacobian.toExponential(2)}, memory ${(memory / 2 ** 20).toFixed(1)} MiB`);
