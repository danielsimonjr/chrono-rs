// Replay shafts-elastic-gear-step.csv (ChShaftsElasticGear in a compiled ChSystemNSC) through Wasm with
// compiledQuirks; see shafts_elastic_gear_step.rs for the scenes and the bounds.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("shafts-elastic-gear-step.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 800);
const DT = 1e-3, DELTA = 1e-8, EPS = Number.EPSILON;
// Free-running tolerance of shafts_elastic_gear_step.rs: 1e-6 relative to max(1, |value|).
const FREE_TOLERANCE = 1e-6;
const gear = scene => {
    const [stiffness, damping] = scene === 1 ? [0, 200] : scene === 3 ? [2e5, 10] : [1e5, 50];
    const rb = scene === 3 ? 0.3 : 0.25;
    return { stiffness, damping, ratio: (scene === 3 ? -1 : 1) * 0.1 / rb, rest: scene === 1 ? 0 : 0.05 };
};
async function train(scene, angles, speeds, compiledQuirks = true) {
    const t = await createShaftSystem(module);
    const a = t.addShaft({ inertia: 0.5, angle: angles[0], speed: speeds[0], torque: 2 });
    const b = t.addShaft({ inertia: 0.2, angle: angles[1], speed: speeds[1], fixed: scene === 2 });
    const g = gear(scene);
    const link = t.addElasticGear(a, b, g.stiffness, g.damping, 0.1, g.ratio, g.rest, { compiledQuirks });
    return { t, link, g };
}
const read = t => [0, 1].flatMap(id => { const s = t.state(id); return [s.angle, s.speed]; });
let worst = [0, 0, 0], largest = 0, widest = 0;
for (let scene = 0; scene < 4; scene++) {
    const start = [3, scene === 2 ? 2 : -1];
    // Free running, as in free_running_compiled_quirks_follow_the_compiled_system.
    const free = await train(scene, [0, 0], start);
    // One step from each compiled state, as in compiled_quirks_step_as_the_compiled_system.
    let angles = [0, 0], speeds = start;
    for (const v of rows.filter(r => r[0] === scene)) {
        const { g } = free;
        const inverse = 1 / g.ratio;
        const qError = EPS * 0.1 * Math.max(1, Math.abs(inverse)) * (
            g.stiffness * 0.1 * (Math.abs(angles[0]) + Math.abs(g.rest) + Math.abs(inverse * angles[1]))
            + g.damping * 0.1 * (Math.abs(speeds[0]) + Math.abs(inverse * speeds[1])));
        const speedBound = 8 * DT * (qError / DELTA) * (Math.abs(speeds[0]) + Math.abs(speeds[1]) + 1) / 0.2;
        const one = await train(scene, angles, speeds);
        one.t.step(DT);
        read(one.t).forEach((a, i) => {
            const e = v[3 + i];
            const bound = i % 2 === 0 ? DT * speedBound + 4 * EPS * Math.abs(e) : speedBound;
            assert.ok(Math.abs(a - e) < bound, `scene ${scene} step ${v[1]} field ${i}: ${a} vs ${e}`);
            worst[i % 2] = Math.max(worst[i % 2], Math.abs(a - e) / bound);
            if (i % 2 === 1) [largest, widest] = [Math.max(largest, Math.abs(a - e)), Math.max(widest, bound)];
        });
        free.t.step(DT);
        read(free.t).forEach((a, i) => {
            const e = v[3 + i];
            const error = Math.abs(a - e) / Math.max(1, Math.abs(e));
            assert.ok(error < FREE_TOLERANCE, `free scene ${scene} step ${v[1]}: ${a} vs ${e}`);
            worst[2] = Math.max(worst[2], error);
        });
        // GetContactForce at the compiled state.
        const state = await train(scene, [v[3], v[5]], [v[4], v[6]]);
        const force = state.t.elasticGearState(state.link, 0.1).contactForce;
        const terms = g.stiffness * 0.1 * (Math.abs(v[3]) + Math.abs(g.rest) + Math.abs(inverse * v[5]))
            + g.damping * 0.1 * (Math.abs(v[4]) + Math.abs(inverse * v[6]));
        assert.ok(Math.abs(force - v[7]) < 64 * EPS * terms, `scene ${scene} step ${v[1]}: force ${force} vs ${v[7]}`);
        angles = [v[3], v[5]]; speeds = [v[4], v[6]];
    }
}
// The documented default differs from the compiled step (the damper acts once), and its force is at the state.
const plain = await train(0, [0, 0], [3, -1], false);
plain.t.step(DT);
assert.ok(Math.abs(read(plain.t)[1] - rows[0][4]) > 1e-3);
const t = await createShaftSystem(module);
const a = t.addShaft(), b = t.addShaft();
assert.throws(() => t.addElasticGear(a, b, 0, 0, 0.1));
assert.throws(() => t.addElasticGear(a, b, 1e5, 1, 0.1, -1, 0, { compiledQuirks: 1 }));
t.addElasticGear(a, b, 0, 200, 0.1, -1, 0, { compiledQuirks: true });
console.log(`shafts-elastic-gear-step: 800 steps, angles within ${worst[0].toFixed(3)} and speeds within `
    + `${worst[1].toFixed(3)} of the bound (largest speed error ${largest.toExponential(2)} rad/s, largest bound `
    + `${widest.toExponential(2)} rad/s), free running within ${worst[2].toExponential(2)}`);
