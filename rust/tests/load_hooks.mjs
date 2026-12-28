// Replays rust/tests/load-hooks.csv (src/tests/rust/load-hooks.sh) through Wasm: the hooks of ChLoadCustom,
// ChLoadCustomMultiple, ChLoadBodyInertia and ChLoadContainer on body loadables, then rejections.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("load-hooks.csv", import.meta.url), "utf8");
const table = csv.trim().split("\n").map(line => line.split(",").map(Number));
const row = (load, hook) => table.find(r => r[1] === load && r[2] === hook).slice(3);
const world = await createSystem(module, [0, 0, 0]);

// Every hook to 1e-12 relative; the finite-difference Jacobians of loads 2 and 3 match the C++ bit for bit natively
// and in Wasm.
const TOL = 1e-12;
let worst = 0;
let referenceError = 0;
function close(actual, expected, tol, what) {
    assert.equal(actual.length, expected.length, what);
    actual.forEach((a, i) => {
        const error = Math.abs(a - expected[i]) / Math.max(1, Math.abs(expected[i]));
        assert.ok(error <= tol, `${what}: ${a} against ${expected[i]}`);
        worst = Math.max(worst, error);
    });
}
const body = i => {
    const load = [0, 2, 1][i], info = row(10 + i, 0);
    return { x: row(load, 11).slice(0, 7), w: row(load, 12).slice(0, 6), acceleration: [0.3, 0.1, -0.4].map(v => v * (1 + i)),
        angularAcceleration: [0.2, -0.5, 0.9].map(v => v * (1 - 0.5 * i)), offset: info[4], active: info[6] === 1 };
};
const inertia = b => ({ kind: "inertia", bodies: [body(b)], offset: [0.05, -0.1, 0.2], mass: 0.7, inertiaXX: [0.02, 0.03, 0.04],
    inertiaXY: [0.002, -0.001, 0.003] });
const loads = [inertia(0), inertia(2),
    { kind: "centerSpring", bodies: [body(1)], rest: [0.3, -0.1, 0.05], stiffness: 40, cubic: 900, damping: 3,
        rotationalStiffness: 5, rotationalDamping: 0.2 },
    { kind: "pairSpring", bodies: [body(0), body(1)], rest: [0.2, 0, 0], stiffness: 25, damping: 1.5 }];
const w = Array.from({ length: 12 }, (_, i) => 0.1 * i - 0.4);
loads.forEach((load, id) => {
    const nw = 6 * load.bodies.length;
    const dw = Array.from({ length: nw }, (_, i) => 0.01 * (i + 1) * (i % 2 ? -1 : 1));
    // The table holds the body-axes force rows of the compiled inertia loads (ChLoadsBody.cpp:221-227).
    const h = world.loadCustomHooks(load, { w, dw, factors: [0.7, 0.3, 0.5, 0.9, -0.4, 1.3],
        compiledQuirks: load.kind === "inertia" });
    assert.deepEqual([h.numCoordsPosLevel, h.numCoordsVelLevel, h.numFieldCoords, +h.stiff], row(id, 0));
    close(h.x, row(id, 11), 0, `load ${id} x`);
    close(h.w, row(id, 12), 0, `load ${id} w`);
    close(h.q, row(id, 1), TOL, `load ${id} Q`);
    if (id >= 2) close(h.qAfterJacobian, row(id, 10), TOL, `load ${id} cached Q`);
    close(h.k, row(id, 2), TOL, `load ${id} K`);
    close(h.r, row(id, 3), TOL, `load ${id} R`);
    close(h.m, row(id, 4), TOL, `load ${id} M`);
    close(h.residualF, row(id, 5), TOL, `load ${id} F`);
    close(h.residualMv, row(id, 6), TOL, `load ${id} Mv`);
    referenceError += h.lumpingError;
    close([...h.lumpedMass, h.lumpingError], row(id, 7), TOL, `load ${id} Md`);
    close(h.krm, row(id, 8), TOL, `load ${id} KRM`);
    close(h.increment, row(id, 9), TOL, `load ${id} increment`);
});
const compiled = world.loadContainerHooks(loads, { w, factors: [0.7, 0.3, 0.5], compiledQuirks: true });
close(compiled.residualF, row(9, 5), TOL, "container F");
close(compiled.residualMv, row(9, 6), TOL, "container Mv");
close(compiled.lumpedMass, row(9, 7).slice(0, 12), TOL, "container Md");
assert.equal(compiled.lumpingError, 0); // Historical last-load estimate at 47d2a9b0d1.
// The default inertia load turns its force rows to world axes: the Q of body 0 differs from the compiled one by the
// rotation of the body, and its torque does not.
{
    const options = { w, dw: Array(6).fill(0) };
    const [turned, plain] = [false, true].map(compiledQuirks => world.loadCustomHooks(loads[0], { ...options, compiledQuirks }).q);
    const [q0, ...qv] = body(0).x.slice(3), cross = (a, b) => [0, 1, 2].map(i => {
        const [j, k] = [(i + 1) % 3, (i + 2) % 3];
        return a[j] * b[k] - a[k] * b[j];
    });
    const f = plain.slice(0, 3), t = cross(qv, f).map(v => 2 * v), u = cross(qv, t);
    close(turned, [...f.map((v, i) => v + q0 * t[i] + u[i]), ...plain.slice(3)], 1e-14, "default inertia Q");
    assert.ok(Math.max(...f.map((v, i) => Math.abs(v - turned[i]))) > 1e-3);
}
const c = world.loadContainerHooks(loads, { w, factors: [0.7, 0.3, 0.5] });
// The C++ inertia tensor uses body axes. Check its accumulated estimate using
// the matching individual loads, then check the world-axis container separately.
close([...compiled.lumpedMass, referenceError], row(9, 7), TOL, "accumulated body-axis Md");
close(c.lumpedMass, row(9, 7).slice(0, 12), TOL, "world-axis diagonal");
const single = loads.map(load => world.loadCustomHooks(load, { w, dw: Array(6 * load.bodies.length).fill(0),
    factors: [0.7, 0.3, 0.5, 0.9, -0.4, 1.3] }).lumpingError);
assert.ok(single[0] !== 0 && single[1] !== 0);
assert.ok(Math.abs(c.lumpingError - single.reduce((s, x) => s + x, 0)) < 1e-15);
// Recheck the historical trial force alongside the current C++ cached force.
const oldQ = row(2, 10).slice();
oldQ[5] = -0.83276601310347365;
close(world.loadCustomHooks(loads[2], { w, dw: Array(6).fill(0), compiledQuirks: true }).qAfterJacobian, oldQ, TOL, "quirk Q");
const last = world.loadContainerHooks([...loads].reverse(), { w, factors: [0.7, 0.3, 0.5], compiledQuirks: true });
assert.ok(row(0, 7)[12] !== 0 && Math.abs(last.lumpingError - row(0, 7)[12]) < 1e-15);
console.log(`load hooks: ${worst}`);

// Rejections: bad records, sizes and states.
const ok = { w, dw: [0, 0, 0, 0, 0, 0] };
assert.throws(() => world.loadCustomHooks({ ...loads[0], kind: "spring" }, ok));
assert.throws(() => world.loadCustomHooks({ ...loads[0], mass: NaN }, ok));
assert.throws(() => world.loadCustomHooks({ ...loads[0], bodies: [body(0), body(1)] }, { w, dw: Array(12).fill(0) }));
assert.throws(() => world.loadCustomHooks({ ...loads[3], bodies: [body(0)] }, ok));
assert.throws(() => world.loadCustomHooks({ ...loads[0], bodies: [{ ...body(0), x: [0, 0, 0, 0, 0, 0, 0] }] }, ok));
assert.throws(() => world.loadCustomHooks({ ...loads[0], bodies: [{ ...body(0), offset: 1.5 }] }, ok));
assert.throws(() => world.loadCustomHooks(loads[0], { w, dw: [0, 0, 0] }));
assert.throws(() => world.loadCustomHooks(loads[2], { w: [0, 0, 0], dw: ok.dw }));
assert.throws(() => world.loadContainerHooks(loads, { w: [0, 0, 0] }));
assert.throws(() => world.loadCustomHooks({ ...loads[0], unknown: 1 }, ok));
assert.throws(() => world.loadCustomHooks(loads[0], { ...ok, compiledQuirks: 1 }));
// A container holds at most 2^20 Jacobian entries per matrix: 113 loads of 16 bodies (96² entries each) fit, 114
// are refused, so one call holds at most 24 MiB of Jacobians.
const wide = { ...loads[2], bodies: Array(16).fill(body(1)) };
const fit = world.loadContainerHooks(Array(113).fill(wide), { w, factors: [1, 1, 1] });
assert.equal(fit.residualF.length, 12);
assert.throws(() => world.loadContainerHooks(Array(114).fill(wide), { w, factors: [1, 1, 1] }));
console.log("load_hooks: ok");
