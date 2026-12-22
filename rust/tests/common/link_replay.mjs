// Shared Wasm replay of a link table: the counterpart of common/link_replay.rs. The table has one
// row per sampled step: scene, step, time, both bodies (position, rotation w x y z, velocity,
// world angular velocity), the multipliers of link 0, then both bodies' constraint force (world
// axes) and torque (body axes at the start of the step). A fixed second body reports zero loads.
// Each scene restarts from a checkpoint and the continuation must match exactly.
// Tolerances: `stateTolerance` for pose and velocity; a multiplier or load is mass * dv / dt, so its
// tolerance is that times `maxMass` / dt plus 1e-11 relative.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../../web/chrono.mjs";

export const dt = 0.0005, g = -9.80665;
export const add = (a, b) => a.map((v, i) => v + b[i]);
export const scale = (a, s) => a.map(v => v * s);
export const qrot = ([w, ...u], v) => {
    const c1 = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
    const c2 = [u[1] * c1[2] - u[2] * c1[1], u[2] * c1[0] - u[0] * c1[2], u[0] * c1[1] - u[1] * c1[0]];
    return v.map((e, i) => e + 2 * (w * c1[i] + c2[i]));
};
export const about = (x, y, z, angle) => {
    const n = Math.hypot(x, y, z), s = Math.sin(angle / 2) / n;
    return [Math.cos(angle / 2), x * s, y * s, z * s];
};

export async function loadTable(url, wasmPath) {
    const module = await WebAssembly.compile(await readFile(wasmPath ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
    const rows = (await readFile(url, "utf8")).trim().split("\n").map(line => line.split(",").map(Number));
    return { module, rows };
}

/**
 * Replay `scenes`. `setup(world, scene)` adds the bodies and link 0, sets the start velocities and
 * returns [first, second]. `multipliers` is a count or a function of the scene index.
 * `impact` is { wall, velocityTolerance }: the column of a one-sided multiplier, and the tolerance that
 * replaces `stateTolerance` for the velocities, multipliers and loads of an impact row (the multiplier is
 * zero in the row before and not zero in this row). Returns the number of impact rows in each scene.
 */
export async function replayLinks({ name, module, rows, scenes, setup, multipliers, maxMass, steps = 300,
    restart = 150, stride = 6, stateTolerance = 1e-11, impact = null }) {
    const isVelocity = i => (i >= 10 && i <= 15) || (i >= 23 && i <= 28);
    const tolerance = (i, expected, velocity) => i < 2 ? 0 : isVelocity(i) ? velocity : i <= 28 ? stateTolerance
        : velocity * maxMass / dt + 1e-11 * Math.abs(expected);
    const impacts = scenes.map(() => 0);
    let row = 0, worst = 0, worstLoad = 0;
    for (const [scene, s] of scenes.entries()) {
        const world = await createSystem(module, [0, 0, g]);
        world.setNsc();
        world.setJointSolver("chrono-psor");
        world.setChronoPsorSettings({ maxIterations: 300, tolerance: dt * 1e-4 });
        const bodies = setup(world, s);
        const count = typeof multipliers === "function" ? multipliers(scene) : multipliers;
        let replay, before;
        for (let step = 1; step <= steps; step++) {
            const incoming = bodies.map(body => world.state(body).orientation);
            world.step(dt);
            const values = world.linkMultipliers(0);
            assert.equal(values.length, count);
            const loads = world.linkReactions(0);
            if (step === restart) {
                replay = await createSystem(module);
                replay.restore(world.checkpoint());
                assert.throws(() => replay.linkMultipliers(0), RangeError);
            } else if (replay) {
                replay.step(dt);
                for (const body of bodies) assert.deepEqual(replay.state(body), world.state(body));
                assert.deepEqual(replay.linkMultipliers(0), values);
                assert.deepEqual(replay.linkReactions(0), loads);
            }
            if (step !== 1 && step % stride !== 0) continue;
            const sample = [scene, step, world.time];
            for (const body of bodies) {
                const { position, orientation, velocity, angularVelocity } = world.state(body);
                sample.push(...position, ...orientation, ...velocity, ...angularVelocity);
            }
            sample.push(...values);
            loads.forEach(({ force, centerTorque }, i) => {
                if ((i === 0 && s.fixedFirst) || (i === 1 && s.fixedSecond)) sample.push(0, 0, 0, 0, 0, 0);
                else sample.push(...force, ...qrot([incoming[i][0], ...incoming[i].slice(1).map(v => -v)], centerTorque));
            });
            const expected = rows[row++];
            assert.equal(sample.length, expected.length);
            let velocity = stateTolerance;
            if (impact) {
                if (before === 0 && expected[impact.wall] !== 0) {
                    velocity = impact.velocityTolerance;
                    impacts[scene]++;
                }
                before = expected[impact.wall];
            }
            const bad = [];
            sample.forEach((v, i) => {
                if (i >= 2 && i <= 28) worst = Math.max(worst, Math.abs(v - expected[i]));
                if (i > 28) worstLoad = Math.max(worstLoad, Math.abs(v - expected[i]));
                if (!(Math.abs(v - expected[i]) <= tolerance(i, expected[i], velocity))) bad.push(`field ${i}: ${v} vs ${expected[i]}`);
            });
            assert.equal(bad.length, 0, `scene ${scene}, step ${step}: ${bad.join("; ")}`);
        }
    }
    assert.equal(row, rows.length);
    if (process.env.REPORT_ERRORS) console.error(`${name} wasm worst error: state ${worst.toExponential()}, loads ${worstLoad.toExponential()}`);
    return impacts;
}
