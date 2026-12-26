// Shaft couplings outside a step of the system: the replay of shaft_couplings.rs on the same compiled rows
// (shaft-couplings.csv), and rejection of bad input with the state unchanged. No input has a length of its own. Tolerance as
// shaft_couplings.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftsLoad, createSystemFreewheel, shaftCouplingCounts } from "../web/chrono.mjs";

const source = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const TOL = 1e-15;
const rows = (await readFile(new URL("shaft-couplings.csv", import.meta.url), "utf8")).trim().split("\n").map(l => l.split(",").map(Number));
const of = kind => rows.filter(v => v[0] === kind).map(v => v.slice(1));
function compare(got, want, tolerance, what) {
    assert.equal(got.length, want.length, what);
    return Math.max(...got.map((g, i) => {
        const e = Math.abs(g - want[i]) / Math.max(1, Math.abs(want[i]));
        assert.ok(e <= tolerance, `${what} column ${i}: ${g} against ${want[i]}`);
        return e;
    }));
}

const kinds = ["gearbox", "gearbox-angled", "planetary", "motor-position", "motor-speed", "torque-converter"];
for (const [i, row] of of(0).entries()) {
    const { numAffectedCoords, numConstraintsBilateral, numCoordsPosLevel } = await shaftCouplingCounts(source, kinds[i]);
    assert.deepEqual([numAffectedCoords ?? -1, numConstraintsBilateral, numCoordsPosLevel], row.slice(1));
}
await assert.rejects(shaftCouplingCounts(source, "belt"), RangeError);

let wheelError = 0, wheel;
const steps = of(1);
assert.equal(steps.length, 112);
for (const [n, v] of steps.entries()) {
    const dir = v[1] === 1 ? 1 : -1;
    if (n % 14 === 0) {
        wheel = await createSystemFreewheel(source, { forward: v[1] === 1, pitch: v[2], phase: v[3], compiledQuirks: true });
        assert.equal(wheel.getRecord(), null);
    }
    const shafts = [{ inertia: v[5], angle: v[10], speed: v[12] }, { inertia: v[6], angle: v[11], speed: v[13], fixed: v[7] === 1 }];
    const step = { time: v[8], dt: v[9], solver: ["vi", "iterative", "direct"][v[4]], shafts };
    const before = wheel.isFree();
    assert.equal(wheel.setup(step), wheel.isFree() !== before);
    const { jacobian, compliance, bounds } = wheel.loadConstraintJacobians();
    assert.deepEqual(bounds, dir > 0 ? [0, 1e20] : [-1e20, 0]);
    const relative = v[10] - 0.01 * dir - v[11];
    const got = [Number(wheel.isEngaged()), Number(wheel.isFree()), wheel.getRecord(), wheel.getReactions()[0], ...jacobian, compliance,
        wheel.loadConstraintC(relative, 2), wheel.loadConstraintC(relative, 2, 0.05), v[23]];
    wheel.scatterReactions(v[23]);
    got.push(wheel.getReactions()[0]);
    wheelError = Math.max(wheelError, compare(got, v.slice(14), TOL, `step ${n}`));
    const state = [wheel.getRecord(), ...wheel.getReactions(), wheel.isEngaged()];
    for (const bad of [{ dt: -1 }, { time: NaN }, { solver: "none" }, { shafts: [shafts[0]] }, { shafts: [shafts[0], { inertia: 0 }] },
        { shafts: [{ angle: Infinity }, shafts[1]] }]) assert.throws(() => wheel.setup({ ...step, ...bad }), RangeError);
    assert.throws(() => wheel.scatterReactions(NaN), RangeError);
    assert.throws(() => wheel.loadConstraintC(0, 1, -1), RangeError);
    assert.deepEqual([wheel.getRecord(), ...wheel.getReactions(), wheel.isEngaged()], state);
}
// By default a record on a tooth holds that tooth.
for (const compiledQuirks of [false, true]) {
    const w = await createSystemFreewheel(source, { pitch: 0.1, phase: 0.1, compiledQuirks });
    w.setup({ time: 0, dt: 1e-3, solver: "direct", shafts: [{ angle: 0.3, speed: -1 }, {}] });
    assert.equal(w.isEngaged(), !compiledQuirks);
}
await assert.rejects(createSystemFreewheel(source, { pitch: -0.1 }), RangeError);

const law = (rotation, speed) => -5 * rotation + 0.7 * rotation * rotation * rotation - 0.3 * speed * Math.abs(speed);
const compiled = await createShaftsLoad(source, { computeShaftShaftTorque: law, compiledQuirks: true });
const documented = await createShaftsLoad(source, { computeShaftShaftTorque: law });
let loadError = 0, matrixError = 0;
for (const v of of(2)) {
    const state = { angles: v.slice(1, 3), speeds: v.slice(3, 5) };
    const { torque, q, stiffness, damping } = compiled.update(state);
    loadError = Math.max(loadError, compare([torque, ...q], v.slice(5, 8), TOL, "load"));
    matrixError = Math.max(matrixError, compare([...stiffness.flat(), ...damping.flat()], v.slice(8), TOL, "matrices"));
    assert.equal(documented.update(state).torque, law(v[1] - v[2], v[3] - v[4]));
}
assert.throws(() => compiled.update({ angles: [0, NaN], speeds: [0, 0] }), RangeError);
assert.throws(() => compiled.update({ angles: [1e308, -1e308], speeds: [0, 0] }), RangeError);
const broken = await createShaftsLoad(source, { computeShaftShaftTorque: () => NaN });
assert.throws(() => broken.update({ angles: [0, 0], speeds: [0, 0] }), RangeError);
console.log(`shaft couplings: ${steps.length} freewheel steps, largest errors ${[wheelError, loadError, matrixError].map(e => e.toExponential(2)).join(", ")}`);
