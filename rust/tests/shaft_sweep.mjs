// ChSystemNSC descriptor and sweep results from shaft-sweep.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("shaft-sweep.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
assert.equal(rows.length, 128);

for (let id = 0; id < 4; ++id) {
    const train = await createShaftSystem(module);
    [2, 1, 0.5, 0.75, 1.5].forEach((inertia, i) => {
        train.addShaft({ inertia, fixed: i === 1 });
        train.setShaftMotion(i, { acceleration: 0 });
    });
    train.addGear(0, 2, -0.75);
    train.addPlanetary(2, 3, 4, [-1, 0.5, 0.5]);
    train.addClutch(3, 4, 2.5);
    train.addClutch(4, 1, 1.5);
    const options = {
        solver: id < 2 ? "psor" : "pjacobi", maxIterations: 8, warmStart: !!(id % 2),
        omega: id < 2 ? 0.75 : 0.25, sharpness: 0.875, tolerance: 0,
    };
    for (let n = 1; n <= 32; ++n) {
        const row = rows[id * 32 + n - 1];
        assert.equal(row.length, 50);
        assert.deepEqual(row.slice(0, 2), [id, n]);
        const dt = row[2];
        train.setModulation(2, row[3]);
        train.setModulation(3, row[4]);
        for (let i = 5; i < 45; i += 10) train.setTorque(row[i], row[i + 3]);
        const step = train.stepSweep(dt, options);
        assert.equal(step.iterations, row[49]);
        assert.ok([step.maxViolation, step.maxDelta].every(Number.isFinite));
        assert.equal(step.variables.length, 4);
        const check = (got, expected) => assert.ok(Math.abs(got - expected) < 1e-12,
            `case ${id}, step ${n}: ${got} vs ${expected}`);
        step.variables.forEach((v, i) => {
            const start = 5 + 10 * i;
            const fields = row.slice(start, start + 10);
            assert.deepEqual([v.shaft, v.offset, v.inertia], fields.slice(0, 3));
            const state = train.shaftMotion(v.shaft);
            [v.angle, v.speed, v.rhs, v.solvedSpeed, v.increment(dt * v.solvedSpeed), state.acceleration]
                .forEach((value, j) => check(value, fields[4 + j]));
            check(state.speed, fields[7]);
            check(state.angle, fields[8]);
        });
        row.slice(45, 49).forEach((v, i) => check(train.reaction(i), v));
        if (n === 16 || n === 24) train.restore(train.checkpoint());
    }
    const before = train.checkpoint();
    for (const bad of [{ solver: "bad" }, { maxIterations: 0 }, { maxIterations: 2 ** 32 + 1 },
        { tolerance: -1 }, { omega: NaN }, { warmStart: 1 }]) {
        assert.throws(() => train.stepSweep(0.01, bad));
    }
    assert.throws(() => train.stepSweep(0));
    assert.deepEqual(train.checkpoint(), before);
}

const train = await createShaftSystem(module);
train.addShaft({ speed: 1 });
train.addShaft({ speed: 2, torque: 4 });
train.setShaftMotion(0, { sleeping: true });
train.setShaftMotion(1, { limitSpeed: true, maxSpeed: 0.5 });
const { variables } = train.stepSweep(0.25);
assert.equal(variables.length, 1);
const [v] = variables;
assert.deepEqual([v.shaft, v.offset, v.speed, v.solvedSpeed], [1, 0, 0.5, 1.5]);
assert.equal(v.increment(0.25 * v.solvedSpeed), 0.375);
assert.throws(() => v.increment(NaN));
const shaft = train.shaftMotion(1);
assert.deepEqual([shaft.angle, shaft.speed, shaft.acceleration], [0.375, 0.5, 4]);
assert.equal(train.shaftMotion(0).speed, 1);
