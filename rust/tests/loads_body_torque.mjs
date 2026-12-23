// ChLoadBodyBodyTorque through Wasm (addLoad with a reaction body and compiledQuirks): the table and tolerance of
// loads_body_torque.rs, 1e-11 relative to the larger of one and the expected value; without compiledQuirks the motion
// departs from the compiled one.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("loads-body-torque.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(l => l.split(",").map(Number));
assert.equal(rows.length, 400);
const unit = v => { const n = Math.hypot(...v); return v.map(x => x / n); };
const rotation = (angle, axis) => [Math.cos(angle / 2), ...unit(axis).map(x => Math.sin(angle / 2) * x)];
const multiply = ([a0, a1, a2, a3], [b0, b1, b2, b3]) => [
    a0 * b0 - a1 * b1 - a2 * b2 - a3 * b3, a0 * b1 + a1 * b0 + a2 * b3 - a3 * b2,
    a0 * b2 - a1 * b3 + a2 * b0 + a3 * b1, a0 * b3 + a1 * b2 - a2 * b1 + a3 * b0];
let worst = 0;
for (let scene = 0; scene < 4; scene++) {
    const gaps = [];
    for (const compiledQuirks of [true, false]) {
        const world = await createSystem(module, [0, 0, 0]);
        const a = world.addBody({ mass: 2, inertia: [0.2, 0.3, 0.4] });
        const b = world.addBody({ mass: 3, position: [1, 0, 0], inertia: [0.5, 0.4, 0.3] });
        const qb = rotation(0.6, [1, 1, 1]);
        world.setOrientation(b, qb);
        if (compiledQuirks) {
            assert.throws(() => world.addLoad(b, { torque: [0.3, -0.2, 0.5], compiledQuirks: true }), RangeError);
            assert.throws(() => world.addLoad(b, { force: [1, 0, 0], compiledQuirks: true }), RangeError);
        }
        world.addLoad(b, { torque: [0.3, -0.2, 0.5], local: scene % 2 === 0, reaction: a, compiledQuirks });
        if (scene >= 2) world.setOrientation(b, multiply(rotation(0.4, [0, 1, 0]), qb));
        world.setAngularVelocity(b, [1, -0.5, 2]);
        world.setAngularVelocity(a, [0.2, 0.1, -0.3]);
        let gap = 0;
        for (const v of rows.filter(v => v[0] === scene)) {
            world.step(5e-3);
            const actual = [world.time];
            for (const [k, body] of [a, b].entries()) {
                const s = world.state(body);
                const q = s.orientation[0] * v[3 + 7 * k] < 0 ? s.orientation.map(c => -c) : s.orientation;
                actual.push(...q, ...s.angularVelocity);
            }
            actual.forEach((x, i) => {
                const e = v[2 + i], error = Math.abs(x - e) / Math.max(1, Math.abs(e));
                if (compiledQuirks) {
                    worst = Math.max(worst, error);
                    assert.ok(error < 1e-11, `scene ${scene} step ${v[1]} field ${i}: ${x} vs ${e}`);
                } else {
                    gap = Math.max(gap, Math.abs(x - e));
                }
            });
        }
        gaps.push(gap);
    }
    assert.ok(gaps[1] > 1e-3, `scene ${scene}: ${gaps[1]}`);
}
console.log(`loads-body-torque: ${rows.length} samples, largest error ${worst}`);
