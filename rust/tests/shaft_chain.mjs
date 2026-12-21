// C++ ChShaftsGear + fixed-step HHT with two compliant links.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftGearChain } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("shaft-chain.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 162);

const gears = [
    { ratio: -2, stiffness: 800000, damping: 1500 },
    { ratio: .75, stiffness: 1200000, damping: 3100 },
];
const inertia = [100, 314, 85];
const shafts = inertia.map(inertia => ({ inertia }));
for (const free of [false, true]) {
    const chain = await createShaftGearChain(module, {
        shafts: free ? shafts.map((s, i) => ({ ...s, angle: [.25, -.125, .0625][i] }))
            : [{ ...shafts[0], fixed: true }, ...shafts.slice(1)],
        gears: free ? gears : gears.map((g, i) => ({ ...g, multiplier: [525, 800][i] })),
    });
    let energyLost = 0, reference = 0;
    for (let step = 0; step <= 80; step++) {
        const row = rows[81 * Number(free) + step];
        assert.equal(row.length, 29);
        assert.deepEqual(row.slice(0, 2), [Number(free), step]);
        assert.equal(row[5], step <= 40 ? 800 : -800);
        const state = step ? chain.step(row[2], Float64Array.from(row.slice(3, 6))) : chain.state();
        const output = state.shafts.flatMap(s => [s.angle, s.speed, s.acceleration]);
        const tolerance = state.shafts.flatMap(() => [1e-12, 1e-12, 1e-10]);
        state.gears.forEach((g, i) => {
            assert.equal(g.reactions[0], gears[i].ratio * g.multiplier);
            assert.equal(g.reactions[1], -g.multiplier);
            assert.ok(g.lossPower >= 0 && g.energy >= 0);
            output.push(-g.slip, g.rate, g.toothTorque / [2, .5][i], ...g.reactions, g.energy, g.lossPower);
            tolerance.push(1e-12, 1e-12, 1e-8, 1e-8, 1e-8, 1e-11, 1e-9);
            energyLost += row[2] * g.lossPower;
            reference += row[2] * row[21 + i * 7];
        });
        assert.equal(output.length, 23);
        output.forEach((v, j) => assert.ok(Math.abs(v - row[j + 6]) < tolerance[j],
            `free=${free}, step=${step} field=${j}: ${v} vs ${row[j + 6]}`));
        if (step === 40) {
            for (const bad of [[0, [0, 0, 0]], [.01, [1, 2]], [.01, [0, 0, Infinity]],
                [.01, [0, 0, Number.MAX_VALUE]], [Number.MAX_VALUE, [0, 0, 0]]]) {
                assert.throws(() => chain.step(...bad), RangeError);
                assert.deepEqual(chain.state(), state);
            }
        }
    }
    assert.ok(energyLost > 0 && Math.abs(energyLost - reference) < 2e-11);
}

for (const bad of [
    { shafts: [] }, { shafts: Array(4097).fill(shafts[0]) }, { gears: [gears[0]] },
    { alpha: -.34 }, { alpha: NaN }, { shafts: shafts.map(s => ({ ...s, fixed: true })) },
    { shafts: [{ ...shafts[0], fixed: true, acceleration: 1 }, ...shafts.slice(1)] },
    ...[{ ratio: 0 }, { stiffness: 0 }, { damping: -1 }, { multiplier: Infinity }].map(invalid =>
        ({ gears: [gears[0], { ...gears[1], ...invalid }] })),
]) {
    await assert.rejects(createShaftGearChain(module, { shafts, gears, ...bad }), RangeError);
}

// Uniform acceleration at the Wasm size limit leaves every mesh unloaded.
const count = 4096;
const long = await createShaftGearChain(module, {
    shafts: Array(count).fill({ inertia: 1 }),
    gears: Array(count - 1).fill({ ratio: 1, stiffness: 1000 }),
});
const result = long.step(.01, new Float64Array(count).fill(1));
assert.equal(result.shafts.length, count);
assert.equal(result.gears.length, count - 1);
assert.ok(result.shafts.every(s => Math.abs(s.acceleration - 1) < 1e-12));
assert.ok(result.gears.every(g => Math.abs(g.toothTorque) < 1e-12));
