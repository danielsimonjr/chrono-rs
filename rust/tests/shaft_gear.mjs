// ChShaftsGear with HHT. The tooth load and the correction multiplier differ.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftGear, createShaftSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("shaft-gear.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 162);

const train = await createShaftSystem(module);
const { ratio, torsionalStiffness: stiffness } = train.gearLoad(4, 2, 1000, Math.PI/9, Math.PI/18, 1e6);
const shafts = [{ inertia: 100, fixed: true }, { inertia: 314 }];
const a = train.addShaft(shafts[0]);
const b = train.addShaft({ ...shafts[1], torque: 1000 });
const rigid = train.addGear(a, b, ratio);
for (let i = 0; i < 20; ++i) train.step(0.001);
assert.throws(() => train.compliantGearState(rigid), RangeError);
const multiplier = train.reaction(rigid);
assert.ok(Math.abs(multiplier - 1000) < 1e-10);

for (const free of [false, true]) {
    const pair = await createShaftGear(module, {
        shafts: free ? [{ inertia: 100, angle: 0.25 }, { inertia: 314, angle: -0.125 }] : shafts,
        ratio, stiffness, damping: free ? 1500 : 0, multiplier: free ? 0 : multiplier,
    });
    for (let i = 0; i <= 80; ++i) {
        const row = rows[Number(free) * 81 + i];
        assert.equal(row.length, 15);
        assert.deepEqual(row.slice(0, 2), [Number(free), i]);
        assert.equal(row[4], i <= 40 ? 1000 : -1000);
        const state = i ? pair.step(row[2], row[3], row[4]) : pair.state();
        const actual = [
            ...state.shafts.flatMap(s => [s.angle, s.speed, s.acceleration]),
            -state.slip, state.toothTorque / 2, ...state.reactions,
        ];
        actual.forEach((value, j) => {
            const tolerance = j >= 7 ? 1e-8 : j === 2 || j === 5 ? 1e-10 : 1e-12;
            assert.ok(Math.abs(value - row[5 + j]) < tolerance,
                `free=${free}, step ${i}, field ${j}: ${value} vs ${row[5+j]}`);
        });
        assert.equal(state.torques[0], ratio * state.toothTorque);
        assert.equal(state.reactions[0], ratio * state.multiplier);
        assert.equal(state.reactions[1], -state.multiplier);
        assert.ok(state.energy >= 0 && state.lossPower >= 0);
        if (i === 40) {
            for (const args of [[0, 1, 2], [1, NaN, 2], [Number.MAX_VALUE, 0, 1]]) {
                assert.throws(() => pair.step(...args), RangeError);
                assert.deepEqual(pair.state(), state);
            }
        }
    }
}

for (const bad of [
    { ratio: 0 }, { stiffness: 0 }, { damping: -1 }, { alpha: -0.34 }, { multiplier: Infinity },
    { shafts: [shafts[0]] }, { shafts: [shafts[0], shafts[0]] },
    { shafts: [{ ...shafts[0], acceleration: 1 }, shafts[1]] },
]) {
    await assert.rejects(createShaftGear(module, { shafts, ratio, stiffness, ...bad }), RangeError);
}

// The same physical load query is available in arbitrary existing trains.
const model = await createShaftSystem(module);
model.addShaft({ inertia: 100, angle: 0.25, fixed: true });
model.addShaft({ inertia: 314, angle: -0.125, speed: 0.5 });
const gear = model.addCompliantGear(0, 1, -2, 200, 4);
assert.deepEqual(model.compliantGearState(gear), {
    slip: 0, rate: 0.5, toothTorque: 2, torques: [-4, -2], energy: 0, lossPower: 1,
});
model.step(0.025);
const loaded = model.compliantGearState(gear);
assert.ok(Math.abs(model.reaction(gear) - loaded.toothTorque) < 1e-10);
const copy = await createShaftSystem(module);
copy.restore(model.checkpoint());
assert.deepEqual(copy.compliantGearState(gear), loaded);
