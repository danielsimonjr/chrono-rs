// Replay shafts-torsion-damper-step.csv (ChShaftsTorsionSpringDamper in a compiled ChSystemNSC) through Wasm with
// addTorsion(..., { compiledQuirks: true }); see shafts_torsion_damper_step.rs for the scenes and the bounds. Free
// running from the start, the train also follows the compiled system to 1e-6 relative to max(1, |value|) in scenes 0
// to 2 (not in the stiff scene 3, where the rounding of the compiled K moves a free run by more).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("shafts-torsion-damper-step.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 800);
const DT = 1e-3, DELTA = 1e-8, EPS = Number.EPSILON, FREE_TOLERANCE = 1e-6;
const spring = scene => scene === 1 ? [0, 20, 0] : scene === 3 ? [5e4, 0.5, -0.3] : [400, 3, 0.05];
async function train(scene, angles, speeds, compiledQuirks = true) {
    const t = await createShaftSystem(module);
    const a = t.addShaft({ inertia: 0.5, angle: angles[0], speed: speeds[0], torque: 2 });
    const b = t.addShaft({ inertia: 0.2, angle: angles[1], speed: speeds[1], fixed: scene === 2 });
    const link = t.addTorsion(a, b, ...spring(scene), { compiledQuirks });
    return { t, link };
}
const read = t => [0, 1].flatMap(id => { const s = t.state(id); return [s.angle, s.speed]; });
const worst = [0, 0, 0, 0];
for (let scene = 0; scene < 4; scene++) {
    const [k, c, rest] = spring(scene);
    const start = [3, scene === 2 ? 2 : -1];
    const free = await train(scene, [0, 0], start);
    let angles = [0, 0], speeds = start;
    for (const v of rows.filter(r => r[0] === scene)) {
        const qError = EPS * (k * (Math.abs(angles[0]) + Math.abs(rest) + Math.abs(angles[1]))
            + c * (Math.abs(speeds[0]) + Math.abs(speeds[1])));
        const speedBound = 8 * DT * (qError / DELTA) * (Math.abs(speeds[0]) + Math.abs(speeds[1]) + 1) / 0.2;
        const one = await train(scene, angles, speeds);
        one.t.step(DT);
        read(one.t).forEach((a, i) => {
            const e = v[3 + i];
            const bound = i % 2 === 0 ? DT * speedBound + 4 * EPS * Math.abs(e) : speedBound;
            assert.ok(Math.abs(a - e) < bound, `scene ${scene} step ${v[1]} field ${i}: ${a} vs ${e}`);
            worst[i % 2] = Math.max(worst[i % 2], Math.abs(a - e) / bound);
        });
        free.t.step(DT);
        if (scene < 3) read(free.t).forEach((a, i) => {
            const e = v[3 + i];
            const error = Math.abs(a - e) / Math.max(1, Math.abs(e));
            assert.ok(error < FREE_TOLERANCE, `free scene ${scene} step ${v[1]}: ${a} vs ${e}`);
            worst[3] = Math.max(worst[3], error);
        });
        // GetTorque at the compiled state: the torque on A.
        const state = await train(scene, [v[3], v[5]], [v[4], v[6]]);
        const torque = state.t.elasticGearState(state.link, 1).torques[0];
        const terms = k * (Math.abs(v[3]) + Math.abs(rest) + Math.abs(v[5])) + c * (Math.abs(v[4]) + Math.abs(v[6]));
        assert.ok(Math.abs(torque - v[7]) < 64 * EPS * terms, `scene ${scene} step ${v[1]}: torque ${torque} vs ${v[7]}`);
        worst[2] = Math.max(worst[2], Math.abs(torque - v[7]) / (64 * EPS * terms));
        angles = [v[3], v[5]]; speeds = [v[4], v[6]];
    }
}
// The documented link steps another law; bad coefficients and flags are refused.
const plain = await train(1, [0, 0], [3, -1], false);
plain.t.step(DT);
assert.ok(Math.abs(read(plain.t)[1] - rows[200][4]) > 1e-3);
const t = await createShaftSystem(module);
const a = t.addShaft(), b = t.addShaft();
assert.throws(() => t.addTorsion(a, b, 0, 0, 0, { compiledQuirks: true }));
assert.throws(() => t.addTorsion(a, b, -1, 1, 0, { compiledQuirks: true }));
assert.throws(() => t.addTorsion(a, b, 1, 1, NaN, { compiledQuirks: true }));
assert.throws(() => t.addTorsion(a, b, 1, 1, 0, { compiledQuirks: 1 }));
assert.throws(() => t.addTorsion(a, a, 1, 1, 0, { compiledQuirks: true }));
assert.equal(t.addTorsion(a, b, 0, 20, 0, { compiledQuirks: true }), 0);
console.log(`shafts-torsion-damper-step: 800 steps, angles within ${worst[0].toFixed(3)}, speeds within `
    + `${worst[1].toFixed(3)} and torques within ${worst[2].toFixed(3)} of the bound, free running within `
    + `${worst[3].toExponential(2)}`);
