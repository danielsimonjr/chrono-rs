import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftGearNetwork } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("./shaft-branch.csv", import.meta.url), "utf8");
const options = {
    shafts: [2, 1, 1.5, .75].map(inertia => ({ inertia })),
    gears: [
        { a: 0, b: 1, ratio: -2, stiffness: 800, damping: 4 },
        { a: 0, b: 2, ratio: .75, stiffness: 1200, damping: 7 },
    ],
    clutch: { a: 2, b: 3, capacity: 12 },
};
const create = edits => createShaftGearNetwork(module, { ...options, ...edits });
const graph = await create();
const transitions = [];
let maxError = 0, step = 0;
for (const line of csv.trim().split("\n")) {
    const [i, modulation, ...values] = line.split(",").map(Number);
    assert.equal(i, ++step);
    const previous = graph.state();
    if (i === 61) {
        for (const args of [[0, values.slice(0,4)], [1/128, values.slice(0,4), 2],
            [1/128, [1, 2, 3]], [1/128, [1, 2, 3, Number.MAX_VALUE]], [1/128, [1, 2, 3, NaN]]]) {
            assert.throws(() => graph.step(...args), RangeError);
            assert.deepEqual(graph.state(), previous);
        }
    }
    const state = graph.step(1/128, values.slice(0,4), modulation);
    const { clutch, gears, shafts, kinetic, appliedWork, dampingLoss, clutchWork } = state;
    if (previous.clutch.slipping !== clutch.slipping) transitions.push(step);
    const actual = [
        ...shafts.flatMap(s => [s.angle, s.speed, s.acceleration]),
        ...gears.flatMap(g => [g.toothTorque, ...g.reactions, g.energy, g.lossPower]),
        Number(clutch.slipping), clutch.angle, clutch.speed, ...clutch.reactions,
        kinetic, appliedWork, dampingLoss, clutchWork,
    ];
    assert.equal(actual.length, values.length - 4);
    for (const [k, x] of actual.entries()) {
        const e = Math.abs(x - values[k + 4]);
        maxError = Math.max(maxError, e);
        assert.ok(e < 1e-9, `step ${i}, field ${k+6}: ${x} vs ${values[k+4]}`);
    }
}
assert.equal(step, 128);
assert.deepEqual(transitions, [1, 20, 62, 102]);
for (const edits of [
    { gears: [{ ...options.gears[0], a: 0.5 }] },
    { gears: [{ ...options.gears[0], stiffness: -1 }] },
    { shafts: options.shafts.map(s => ({ ...s, fixed: true })) },
    { clutch: { a: 1, b: 1, capacity: 10 } },
    { clutch: { ...options.clutch, capacity: -1 } },
]) await assert.rejects(create(edits), RangeError);
console.log({ step, transitions, maxError });
