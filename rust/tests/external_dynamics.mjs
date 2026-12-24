// Wasm replay of external-dynamics.csv (src/tests/rust/external-dynamics.sh): ExternalOde and ExternalDae in the
// world next to a free body, five steppers, and the hooks of both classes. Tolerances as in external_dynamics.rs:
// 1e-11 relative to max(1, |value|), and the bounds WASM_FD for the models with finite differences (1: Jacobian; 5:
// Jacobian and Ct): the sine of the Wasm libm differs from the one of glibc in the last bit, and the forward
// differences amplify it (twice for model 5 with the explicit steppers, whose bias differences Ct over dt/100). The
// native test measures the spread of one ulp of the time function for each bound.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("external-dynamics.csv", import.meta.url), "utf8");
const lines = csv.trim().split("\n").map(l => l.split(","));
const TOL = 1e-11;
// WASM_FD of external_dynamics.rs: (model, stepper) -> bound, each above the spread of one ulp of the time function.
const WASM_FD = new Map([["1,0", 3e-8], ["5,0", 3e-6], ["5,1", 1e-4], ["5,2", 1e-4], ["5,3", 1e-4], ["5,4", 1e-4]]);
const TYPES = ["EULER_IMPLICIT_LINEARIZED", "EULER_EXPLICIT_II", "RUNGE_KUTTA", "HEUN", "LEAPFROG"];

const vdp = (mu, stiff, analytic) => ({ type: "vanDerPol", mu, forcing: [0.8, 1.3],
    initial: mu > 2 ? [1.5, -0.5] : [2, 0], stiff, analytic });
const MODELS = [
    ["ode", vdp(1.5, false, false)], ["ode", vdp(6, true, false)], ["ode", vdp(6, true, true)],
    ["ode", { type: "linear", a: [[-40, 2, 0], [1, -3, 1.5], [0, 0.5, -1]], b: [1, 0, -0.5], c: [0, 2, 0], omega: 2,
        initial: [1, -1, 0.5], stiff: true, analytic: true }],
    ["dae", { type: "pendulum" }],
    ["dae", { type: "pendulum", explicit: false, stiff: true, rheonomous: true }],
    ["dae", { type: "pendulum", explicit: false, stiff: true, rheonomous: true, analytic: true }],
    ["dae", { type: "rotor", stiffness: 25, damping: 0.8, torque: 0.4, angle: 1.1, speed: -0.7 }],
];

async function world(id, stepper) {
    const w = await createSystem(module, [0, 0, -9.81]);
    w.setTimestepperType(TYPES[stepper]);
    const body = w.addBody({ mass: 2 });
    w.setVelocity(body, [0, 0, 1.5]);
    const [kind, model] = MODELS[id];
    assert.equal(kind === "ode" ? w.addExternalOde(model) : w.addExternalDae(model), 0);
    return w;
}

function sample(w) {
    const s = w.externalState(0);
    const values = s.kind === "ode" ? [...s.states, ...s.rhs]
        : [...s.states, ...s.derivatives, ...s.force, ...s.multipliers];
    const b = w.state(0);
    return [...values, b.position[2], b.velocity[2]];
}

function close(label, got, want, tol) {
    assert.equal(got.length, want.length, label);
    let worst = 0;
    got.forEach((g, i) => {
        const e = Math.abs(g - want[i]) / Math.max(1, Math.abs(want[i]));
        worst = Math.max(worst, e);
        assert.ok(e <= tol, `${label}: field ${i} ${g} vs ${want[i]}`);
    });
    return worst;
}

// Steps.
let w, key, count = 0, worst = 0, worstFd = 0;
for (const f of lines.filter(f => f[0] === "0")) {
    const [id, stepper, k] = f.slice(1, 4).map(Number);
    if (k === 0) {
        w = await world(id, stepper);
        key = `${id},${stepper}`;
    } else {
        w.step(0.0125);
    }
    assert.equal(key, `${id},${stepper}`);
    const want = f.slice(4).map(Number);
    const got = [want[0], ...sample(w)];
    const fd = WASM_FD.has(key);
    const e = close(f.join(","), got, want, fd ? WASM_FD.get(key) : TOL);
    if (fd) worstFd = Math.max(worstFd, e); else worst = Math.max(worst, e);
    count++;
}
assert.equal(count, 8 * 5 * 81);
console.log(`external dynamics (Wasm): ${count} rows, largest relative error ${worst}, models 1 and 5 ${worstFd}`);

// Information rows: counts, flags and initial states through the item state and its terms.
for (const f of lines.filter(f => f[0] === "1")) {
    const id = Number(f[2]);
    const w = await world(id, 0);
    const s = w.externalState(0);
    const nums = f.slice(3).map(Number);
    if (f[1] === "0") {
        assert.equal(s.states.length, nums[0]);
        assert.equal(s.stiff, nums[1] === 1);
        assert.deepEqual(s.states, nums.slice(2));
        assert.ok(s.rhs.every(v => v === 0));
    } else {
        assert.deepEqual([s.states.length, s.derivatives.length, s.multipliers.length], nums.slice(0, 3));
        assert.deepEqual([s.explicit, s.stiff, s.rheonomous], nums.slice(3, 6).map(v => v === 1));
        close(f.join(","), [...s.states, ...s.derivatives], nums.slice(6), 0);
        const x = s.states, n = s.derivatives.length;
        const t = w.externalTerms(0, { w: Array(n).fill(0), l: Array(s.multipliers.length).fill(0), x, dv: Array(n).fill(0) });
        close("initial", [...t.initialStates, ...t.initialDerivatives], nums.slice(6), 0);
    }
}

const hook = name => lines.find(f => f.slice(0, 3).join(",") === `2,${name}`).slice(3).map(Number);

// ODE hooks of model 1 after one update: here the update at the start of a step at t = 0 with an extra step of
// zero length is not available, so the terms are read after a step and compared with closed forms of the state.
{
    const w = await world(1, 0);
    const before = w.externalState(0);
    const t0 = w.externalTerms(0, { c: 3, w: [3, -2], x: [0, 0], dv: [0.5, -0.25] });
    close("X", [0, 0, ...before.states, 2], hook("1,4"), 0);
    close("Md", [...t0.lumpedMass.map(v => v + 0.25), 0], hook("1,2"), 0);
    assert.deepEqual(t0.residualMv, [9, -6]);
    assert.deepEqual(t0.increment, [0.5, -0.25]);
    assert.deepEqual(t0.correction, [1, 0, 0, 1]);
    w.step(0.0125);
    const s = w.externalState(0);
    const t = w.externalTerms(0, { c: 2, factors: [1, -0.01, 0], w: [3, -2], x: [0, 0], dv: [0, 0] });
    close("F", t.residualF, s.rhs.map(v => 2 * v), 1e-15);
    // A finite-difference Jacobian: the diagonal of I - 0.01 J differs from 1.
    assert.ok(Math.abs(t.correction[3] - 1) > 1e-3 && Math.abs(t.correction[0] - 1) < 1e-12);
}

// DAE hooks of model 6 against the C++ values at its initial state, updated at t = 0.25: a step of 0.25 s with the
// state set back is not available, so the native test covers the values; here the terms of the initial update.
{
    const w = await world(6, 0);
    const s0 = w.externalState(0);
    const t = w.externalTerms(0, { c: -1.5, w: [3, -2], l: [1.75], x: s0.states, dv: [0.5, -0.25] });
    close("Mv", t.residualMv.map(v => v + 0.5), hook("6,1"), 1e-15);
    close("Md", [...w.externalTerms(0, { c: 3, w: [0, 0], l: [0], x: s0.states, dv: [0, 0] }).lumpedMass
        .map(v => v + 0.25), 0], hook("6,2"), 0);
    close("increment", t.increment, [s0.states[0] + 0.5, s0.states[1] - 0.25], 0);
    close("getIncrement", t.getIncrement, [0.5, -0.25], 1e-15);
    // C, Ct, Cq w and Cqᵀ l are zero before the first update; after a step they follow the stored Jacobian.
    assert.deepEqual([...t.constraintC, ...t.constraintCt, ...t.constraintCqv], [0, 0, 0]);
    w.step(0.0125);
    const s = w.externalState(0);
    const u = w.externalTerms(0, { c: 2, w: [0.5, -1], l: [1.75], x: s.states, dv: [0, 0] });
    const jc = [2 * s.states[0], 2 * s.states[1]];
    close("Cqv", u.constraintCqv, [2 * (jc[0] * 0.5 - jc[1])], 1e-15);
    close("CqL", u.residualCqL, jc.map(j => j * 3.5), 1e-15);
    close("F", u.residualF, s.force.map(v => 2 * v), 1e-15);
    const c = s.states[0] ** 2 + s.states[1] ** 2 - (1.2 + 0.1 * Math.sin(3 * 0.0125)) ** 2;
    close("C", u.constraintC, [2 * c], 1e-12);
    close("Ct", u.constraintCt, [2 * -2 * (1.2 + 0.1 * Math.sin(0.0375)) * 0.30000000000000004 * Math.cos(0.0375)], 1e-12);
}

// Rotor increments.
{
    const w = await world(7, 0);
    const x = [Math.cos(1.1), Math.sin(1.1)];
    const t = w.externalTerms(0, { w: [0], x, dv: [0.35] });
    close("Inc", [...t.increment, ...t.getIncrement], hook("7,9"), 1e-15);
}

// Rejections leave the world unchanged.
{
    const w = await world(0, 0);
    const before = w.externalState(0);
    for (const bad of [null, {}, { type: "vanDerPol", mu: NaN, initial: [0, 0] },
        { type: "vanDerPol", mu: 1, initial: [0] }, { type: "vanDerPol", mu: 1, initial: [0, 0], stiff: 1 },
        { type: "linear", a: [[1]], b: [1, 2], c: [0], initial: [0] },
        { type: "nothing" }]) {
        assert.throws(() => w.addExternalOde(bad), RangeError);
    }
    for (const bad of [{ type: "pendulum", mass: -1, explicit: false }, { type: "pendulum", extra: 1 },
        { type: "rotor", stiffness: 1 }, { type: "pendulum", stiff: "yes" }]) {
        assert.throws(() => w.addExternalDae(bad), RangeError);
    }
    assert.throws(() => w.externalState(1), RangeError);
    assert.throws(() => w.externalTerms(0, { w: [1], x: [0, 0], dv: [0, 0] }), RangeError);
    assert.deepEqual(w.externalState(0), before);
    // The largest linear model (256 states) is accepted, one more is refused; the system holds at most 1024 state
    // derivatives and 64 items.
    const zero = n => Array(n).fill(0);
    const linear = n => ({ type: "linear", a: Array.from({ length: n }, () => zero(n)), b: zero(n), c: zero(n),
        initial: zero(n), stiff: true });
    for (let i = 1; i <= 3; i++) assert.equal(w.addExternalOde(linear(256)), i);
    assert.throws(() => w.addExternalOde(linear(257)), RangeError);
    assert.throws(() => w.addExternalOde(linear(255)), RangeError);
    assert.equal(w.addExternalOde(linear(254)), 4);
    assert.throws(() => w.addExternalOde(linear(1)), RangeError);
    w.step(0.0125);
}
// The raw exports: four stiff linear items of 256 states keep the memory of one instance below 96 MiB over steps.
{
    const raw = (await WebAssembly.instantiate(module, {})).exports;
    const n = 256;
    const data = [n, 1, 0, 0, ...Array(n * n + 3 * n).fill(0)];
    for (let i = 0; i < n; i++) data[4 + i * n + i] = -1;
    const write = () => {
        const offset = raw.mesh_values(data.length) >>> 0;
        new Float64Array(raw.memory.buffer, offset, data.length).set(data);
    };
    for (let i = 0; i < 4; i++) {
        write();
        assert.equal(raw.external_ode_add(1), i);
    }
    write();
    assert.equal(raw.external_ode_add(1), -1);
    for (let i = 0; i < 3; i++) assert.equal(raw.step(0.01), 1);
    const start = raw.memory.buffer.byteLength;
    for (let i = 0; i < 5; i++) assert.equal(raw.step(0.01), 1);
    assert.equal(raw.memory.buffer.byteLength, start);
    assert.ok(start <= 96 * 2 ** 20, `${start} bytes`);
}
console.log("external dynamics (Wasm): hooks and rejections pass");
