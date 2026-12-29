// The relocation and steering windows of wheeled-windows.cpp. See wheeled-windows.md.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";

const read = name => readFile(new URL(`../${name}`, import.meta.url), "utf8");
const rows = async name => (await read(`${name}.csv`)).trim().split("\n").map(l => l.split(",").map(Number));
const limits = new Map((await read("support/wheeled-windows.tsv")).trim().split("\n")
    .filter(l => !l.startsWith("#")).map(l => {
        const [name, ...values] = l.split(/\s+/);
        assert.equal(values.length, 22, name);
        return [name, values.map(Number)];
    }));

function local([w, x, y, z], [a, b, c]) {
    return [
        (1 - 2 * (y*y + z*z))*a + 2*(x*y + w*z)*b + 2*(x*z - w*y)*c,
        2*(x*y - w*z)*a + (1 - 2 * (x*x + z*z))*b + 2*(y*z + w*x)*c,
        2*(x*z + w*y)*a + 2*(y*z - w*x)*b + (1 - 2 * (x*x + y*y))*c,
    ];
}
const diff = (a, b) => a.map((v, i) => v - b[i]);

function checkMove(before, after) {
    assert.ok(Math.abs(after[2] - 10) <= 1e-12 && Math.abs(after[3] + 5) <= 1e-12);
    const [w, x, y, z] = after.slice(5, 9);
    assert.ok(Math.abs(Math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z)) - 1) < 1e-12);
    const velocity = v => local(v.slice(5, 9), v.slice(21, 24));
    assert.ok(Math.hypot(...diff(velocity(before), velocity(after))) <= 1e-9);
    for (const i of [4, 9, 10, 11, 12, 13]) assert.ok(Math.abs(before[i] - after[i]) <= 1e-9);
}

// C++ phase 1 still has the contact frame of the step before the move. Phase 2
// is the lagged wrench the wheel actually receives in Synchronize.
function checkLoads(world, car, loads) {
    const { position, rotation } = car.state();
    for (const [i, wheel] of car.wheels.entries()) {
        const { position: p, force: f, moment: m } = world.wheelState(wheel);
        const values = [p, f, m, local(rotation, diff(p, position)), local(rotation, f), local(rotation, m)];
        const expected = loads[8 + i];
        assert.deepEqual(expected.slice(1, 3), [2, i]);
        assert.ok(Math.hypot(...diff(f, loads[4 + i].slice(6, 9))) > 10, "stale force");
        for (const [j, v] of values.entries()) {
            const e = Math.hypot(...diff(v, expected.slice(3 + 3*j, 6 + 3*j)));
            assert.ok(e <= (j % 3 ? 1e-8 : 1e-11), `wheel ${i} vector ${j} error ${e}`);
        }
    }
}

// Component maxima for the compiled steering link and arm, then all shaft speeds.
function steeringError({ world, train }, { bodies, shafts }) {
    const max = a => Math.max(...a.map(Math.abs));
    const errors = bodies.slice(1, 3).flatMap(b => {
        const a = world.state(b.id);
        const q = Math.min(max(diff(a.orientation, b.rotation)), max(diff(a.orientation, b.rotation.map(v => -v))));
        return [max(diff(a.position, b.position)), q, max(diff(a.velocity, b.velocity)), max(diff(a.angularVelocity, b.angularVelocity))];
    });
    errors.push(max(shafts.map(s => train.state(s.id).speed - s.speed)));
    assert.ok(errors.every(Number.isFinite));
    return errors;
}

function maxima(name, expected, label = name) {
    const bounds = limits.get(name);
    const peak = Array(22).fill(0), at = peak.slice();
    assert.ok(bounds, name);
    return {
        sample(r) {
            const c = expected.get(r[0]);
            assert.ok(Math.abs(r[1] - c[1]) <= 1e-13, `${name} time at ${r[0]}`);
            for (const [i, limit] of bounds.entries()) {
                const e = Math.abs(r[i + 2] - c[i + 2]);
                if (e > peak[i]) [peak[i], at[i]] = [e, r[0]];
                assert.ok(e <= limit, `${name} step ${r[0]} column ${i + 2} error ${e} exceeds ${limit}`);
            }
        },
        report: () => console.log(label, peak.map((v, i) => v.toExponential(3) + "@" + at[i]).join(" ")),
    };
}

// Check the common step-1640 restart and command history before comparing
// the ordinary replay to the C++ control with the larger solver budget.
async function steeringControl(saved, trace, converged) {
    const history = await rows("steering-16384-state");
    assert.deepEqual(saved.get(1640).slice(1), history.find(r => r[1] === 1640).slice(1));
    const high = await rows("steering-16384-reactions");
    assert.deepEqual(limits.get("steering-16384-restart").slice(0, 17), converged.slice(2).map(v => v ?? 0));
    assert.equal(trace.length, 5);
    assert.equal(high.length, trace.length);
    for (const [i, control] of high.entries()) {
        const normal = trace[i];
        assert.deepEqual(normal.slice(1, 5), control.slice(1, 5));
        assert.equal(normal[5], 4096);
        assert.equal(control[5], 16384);
        assert.ok(control[6] >= 0 && control[6] < normal[6]);
    }
    return {
        data: new Map((await rows("steering-16384")).map(r => [r[1], r.slice(1)])),
        impulses: high.map(r => -0.5 * r[12]),
    };
}

export async function vehicleWindows({ system, car, vehicleRow, vehicleState, inputs, installed, converged }, scenario, sweeps) {
    const { world } = system;
    const relocate = scenario === "relocate", initial = scenario === "normalized" || scenario === "raw";
    const stem = initial ? "steering-" + scenario : scenario + "-" + sweeps;
    const jump = relocate ? 300 : 1650;
    const data = await rows(stem);
    const history = await rows(stem + "-state");
    const expected = new Map(data.map(r => [r[1], r.slice(1)]));
    const saved = new Map(history.slice(1).map(r => [r[1], r]));
    assert.equal(expected.size, relocate ? 82 : initial ? 2 : 8);
    assert.equal(saved.size, expected.size);
    assert.deepEqual(history[0].slice(0, 5), [sweeps, -1, 19, 15, 4]);
    for (const [i, r] of expected) {
        assert.equal(saved.get(i)[2], r[1]);
        assert.equal(r[24], !relocate && i === 0 ? 4096 : sweeps);
        assert.ok(r[25] <= r[24] && r[26] >= 0);
    }
    const loads = relocate ? await rows(stem + "-forces") : [];
    const trace = initial ? [] : await rows(stem + "-reactions");
    if (relocate) checkMove(expected.get(800), expected.get(-1));
    const control = stem === "steering-4096" ? await steeringControl(saved, trace, converged) : null;
    const prepare = start => {
        system.restore(installed);
        world.setCompiledQuirks({ revoluteSphericalJacobian: true });
        world.setBbContactSettings({ maxIterations: sweeps });
        car.setBrakeLag(true);
        car.setPowertrainLag(true);
        // The initial throttle acts on an installed powertrain with no preceding update.
        if (!(relocate && start === 0)) car.restartFrom(vehicleState(saved.get(start)));
    };
    const commands = t => relocate ? { throttle: 0.5, steering: t >= 0.3 ? 0.3 : 0 } : inputs(t);
    const replay = (kind, windows) => {
        const measure = maxima(stem + "-" + kind, expected);
        for (const [start, end] of windows) {
            prepare(start);
            let t = saved.get(start)[2], shift = expected.get(start)[20], moves = 0;
            const snapshot = step => {
                const r = [...vehicleRow(step, shift), ...world.state(car.chassis).velocity];
                r[1] = t;
                return r;
            };
            for (let i = start; i < end; ++i) {
                if (relocate && i === 800) {
                    const before = snapshot(800);
                    car.relocate([10, -5], 1);
                    const after = snapshot(-1);
                    checkMove(before, after);
                    measure.sample(after);
                    ++moves;
                }
                if (initial || kind === "jump") {
                    assert.ok(steeringError(system, vehicleState(saved.get(start))).every(v => v <= 1e-11));
                }
                car.synchronize(commands(t));
                if (relocate && i === 800 && start === 800) checkLoads(world, car, loads);
                if (kind === "jump" || (control && i >= jump && i < jump + 5)) {
                    assert.equal(trace[i - jump].length, 122);
                    const [variant, step, time, angle, rate] = trace[i - jump];
                    const set = world.setpointState(car.actuator);
                    assert.deepEqual([variant, step, time], [sweeps, i, t]);
                    assert.ok(Math.abs(set.value + angle) <= 2e-15 && Math.abs(set.rate + rate) <= 2e-12);
                }
                const gear = car.state().gear;
                const refresh = relocate && i === 800;
                // ForceUpdate refreshes the engine and converter too.
                if (refresh) car.setPowertrainLag(false);
                car.advance(1e-3);
                if (refresh) car.setPowertrainLag(true);
                t += 1e-3;
                if (car.state().gear !== gear) shift = i;
                if (control && kind === "restart") {
                    if (i >= jump && i < jump + control.impulses.length) {
                        // Include the measured C++ budget spread only in this extra check.
                        const target = control.impulses[i - jump];
                        const spread = Math.abs(-0.5 * trace[i - jump][12] - target);
                        const actual = 1e-3 * world.driveReaction(car.actuator);
                        assert.equal(world.contactSolveStats().iterations, sweeps);
                        assert.ok(Math.abs(actual - target) <= spread + 2e-3 + 1e-3 * Math.abs(target),
                            `input ${i} steering impulse ${actual} vs ${target}, C++ spread ${spread}`);
                    }
                    if (i + 1 === 1650 || i + 1 === 1651) {
                        assert.equal(control.data.get(i + 1)[25], 16384);
                        const before = maxima("steering-16384-restart", control.data, "steering 4096 vs 16384 before command");
                        before.sample(snapshot(i + 1));
                        before.report();
                    }
                }
                if (i + 1 === end || (kind === "free" && expected.has(i + 1)) || (kind === "event" && i === 799))
                    measure.sample(snapshot(i + 1));
                if (initial) console.log(stem, i + 1, "steering", steeringError(system, vehicleState(saved.get(i + 1))).join(" "));
                if (kind === "jump") {
                    const stats = world.contactSolveStats();
                    assert.equal(stats.iterations, sweeps);
                    const e = steeringError(system, vehicleState(saved.get(i + 1)));
                    // Half-angle row, opposite sign. Compare row impulse only.
                    const impulse = 1e-3 * world.driveReaction(car.actuator);
                    const reference = -0.5 * trace[i - jump][12];
                    if (sweeps >= 4096) assert.ok(Math.abs(impulse - reference) <= 2e-3 + 1e-3 * Math.abs(reference));
                    console.log(stem, i + 1, "BB sweeps, relative residual", stats.iterations, stats.relativeResidual,
                        "steering", e.join(" "), "impulse", impulse, "reference", reference);
                }
            }
            assert.equal(moves, +(relocate && start <= 800 && end > 800));
        }
        measure.report();
    };
    if (initial) {
        replay("initial", [[0, 1]]);
        return;
    }
    replay("jump", Array.from({ length: 4 }, (_, i) => [jump + i, jump + i + 1]));
    replay("restart", relocate ? Array.from({ length: 75 }, (_, i) => [20*i, 20*i + 20]) : [[1640, 1660]]);
    if (relocate) {
        replay("event", [[780, 820], [800, 801]]);
        if (sweeps === 4096) {
            // Repeat with stale powertrain torques at the first solve after the move.
            prepare(800);
            car.relocate([10, -5], 1);
            car.synchronize(commands(saved.get(800)[2]));
            car.advance(1e-3);
            const error = Math.abs(car.state().engineSpeed - expected.get(801)[15]);
            assert.ok(error > 2e-4, `stale engine speed error ${error}`);
        }
        if (sweeps === 150) replay("free", [[0, 1500]]);
    }
}
