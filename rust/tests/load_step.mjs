// Custom loads in the rigid step through Wasm (addCustomLoad, customLoad): the table and tolerances of load_step.rs,
// each step from the compiled state of the row before, with the accelerations that the compiled inertial stiffness
// reads (those of the step before the last one, through the stored second derivative of the quaternion).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const table = (await readFile(new URL("load-step.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(l => l.split(",").map(Number));
assert.equal(table.length, 123);
const TOLERANCE = [2.5e-7, 2.5e-13, 2.5e-7];
const DT = 0.01;
const mul = ([a0, a1, a2, a3], [b0, b1, b2, b3]) => [
    a0 * b0 - a1 * b1 - a2 * b2 - a3 * b3, a0 * b1 + a1 * b0 + a2 * b3 - a3 * b2,
    a0 * b2 - a1 * b3 + a2 * b0 + a3 * b1, a0 * b3 + a1 * b2 - a2 * b1 + a3 * b0];
const conj = ([w, x, y, z]) => [w, -x, -y, -z];
const rotate = (q, v) => mul(mul(q, [0, ...v]), conj(q)).slice(1);
const add = (a, b) => a.map((x, i) => x + b[i]);
const scale = (a, s) => a.map(x => x * s);

function scene(variant, start) {
    const world = createSystem(module, [0, 0, -9.81]);
    return world.then(w => {
        const b0 = w.addBody({ mass: 2, inertia: [0.1, 0.2, 0.3] });
        const b1 = w.addBody({ mass: 1.5, inertia: [0.05, 0.06, 0.07] });
        const b2 = w.addBody({ mass: 1, position: [1, 0, 0], fixed: true });
        for (const [k, b] of [b0, b1].entries()) setState(w, b, start.slice(3 + 19 * k, 22 + 19 * k));
        if (variant !== 2) {
            assert.equal(w.addCustomLoad({ kind: "inertia", bodies: [b0], offset: [0.05, -0.1, 0.2], mass: 0.7,
                inertiaXX: [0.02, 0.03, 0.04], inertiaXY: [0.002, -0.001, 0.003] }, { compiledQuirks: true }), 0);
        }
        if (variant === 0) w.addCustomLoad({ kind: "inertia", bodies: [b2], offset: [0.1, 0, 0], mass: 3,
            inertiaXX: [1, 1, 1] });
        if (variant !== 1) {
            w.addCustomLoad({ kind: "centerSpring", bodies: [b1], rest: [0.3, -0.1, 0.05], stiffness: 40, cubic: 900,
                damping: 3, rotationalStiffness: 5, rotationalDamping: 0.2 }, { compiledQuirks: true });
            w.addCustomLoad({ kind: "pairSpring", bodies: [b0, b1], rest: [0.2, 0, 0], stiffness: 25, damping: 1.5 },
                { compiledQuirks: true });
        }
        return { w, bodies: [b0, b1] };
    });
}

function setState(w, b, s) {
    w.setPosition(b, s.slice(0, 3));
    w.setOrientation(b, s.slice(3, 7));
    w.setVelocity(b, s.slice(7, 10));
    w.setAngularVelocity(b, s.slice(10, 13));
    w.setAcceleration(b, s.slice(13, 16));
    w.setAngularAcceleration(b, s.slice(16, 19));
}

let worst = [0, 0, 0];
for (let variant = 0; variant < 3; variant++) {
    const rows = table.filter(r => r[0] === variant);
    const { w, bodies } = await scene(variant, rows[0]);
    for (let n = 0; n + 1 < rows.length; n++) {
        const [before, after, lagged] = [rows[n], rows[n + 1], rows[Math.max(n - 1, 0)]];
        for (const [k, b] of bodies.entries()) {
            setState(w, b, before.slice(3 + 19 * k, 22 + 19 * k));
            const at = lagged.slice(3 + 19 * k, 22 + 19 * k);
            w.setAcceleration(b, at.slice(13, 16));
            // q'' = q' q* q' + 1/2 (0, a) q of the lagged row (zero before the first step), read with the new q.
            const [q, om, al] = [at.slice(3, 7), at.slice(10, 13), at.slice(16, 19)];
            const qd = scale(mul([0, ...om], q), 0.5);
            const qdd = n < 2 ? [0, 0, 0, 0] : add(mul(mul(qd, conj(q)), qd), scale(mul([0, ...al], q), 0.5));
            const qn = before.slice(3 + 19 * k + 3, 3 + 19 * k + 7);
            const local = scale(mul(conj(qn), qdd).slice(1), 2);
            w.setAngularAcceleration(b, rotate(qn, local));
        }
        w.step(DT);
        for (const [k, b] of bodies.entries()) {
            const s = w.state(b);
            const got = [...s.position, ...s.orientation, ...s.velocity, ...s.angularVelocity,
                ...w.acceleration(b), ...w.angularAcceleration(b)];
            got.forEach((g, i) => {
                const e = after[3 + 19 * k + i], error = Math.abs(g - e) / Math.max(1, Math.abs(e));
                assert.ok(error <= TOLERANCE[variant], `variant ${variant} step ${after[1]} body ${k} [${i}]: ${g} vs ${e}`);
                worst[variant] = Math.max(worst[variant], error);
            });
        }
    }
    if (variant === 1) {
        const load = w.customLoad(0);
        assert.equal(load.q.length, 6);
        assert.equal(load.m.length, 6);
        assert.equal(load.m[0][0], 0.7, "the added mass");
        // Rejections keep the world: a wrong count of bodies, an unknown or repeated body, an unknown load.
        assert.throws(() => w.addCustomLoad({ kind: "pairSpring", bodies: [0], rest: [0, 0, 0], stiffness: 1,
            damping: 0 }), RangeError);
        assert.throws(() => w.addCustomLoad({ kind: "pairSpring", bodies: [1, 1], rest: [0, 0, 0], stiffness: 1,
            damping: 0 }), RangeError);
        assert.throws(() => w.addCustomLoad({ kind: "inertia", bodies: [9], offset: [0, 0, 0], mass: 1,
            inertiaXX: [0, 0, 0] }), RangeError);
        assert.throws(() => w.addCustomLoad({ kind: "inertia", bodies: [0, 1, 2], offset: [0, 0, 0], mass: 1,
            inertiaXX: [0, 0, 0] }), RangeError);
        assert.throws(() => w.customLoad(1), RangeError);
        assert.deepEqual(w.customLoad(0), load);
    }
}
console.log(`load-step: ${table.length} rows, largest error ${worst.map(x => x.toExponential(2)).join(", ")}`);
