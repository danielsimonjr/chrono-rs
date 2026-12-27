// Replay models-feda-suspension.csv and models-feda-strut.csv through WebAssembly: fedaSuspensionJson installed with
// addSuspension on the chassis of the generator, and its spring and shock under a moving mass. The native replay is models_feda_suspension.rs; the tolerances are the same.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, createVehicleModels } from "../web/chrono.mjs";
import { compare, dump, rowsOf, stand } from "./common/installed.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = name => readFile(new URL(name, import.meta.url), "utf8");
const TOLERANCE = 1e-13;
// From the compiled state of the sample before, and in a free run of 200 steps, which is a smoke test only.
const STRUT_TOLERANCES = [5e-14, 1e-12];
const MODES = [[2, 2], [0, 2], [1, 3], [-3, 3], [7, 2]];
const models = await createVehicleModels(module);
const text = await read("models-feda-suspension.csv");
let count = 0, worst = 0;
for (const [a, axle] of ["front", "rear"].entries()) {
    const standard = models.json(axle === "front" ? "FEDA_DoubleWishboneFront" : "FEDA_DoubleWishboneRear");
    assert.equal(models.fedaSuspensionJson(axle), standard);
    for (const [i, [rideHeight, damperMode]] of MODES.entries()) {
        const expected = rowsOf(text, 5 * a + i);
        assert.equal(expected.filter(r => r.kind === "G").length, 25);
        const s = await stand(module, models.fedaSuspensionJson(axle, { rideHeight, damperMode }));
        worst = Math.max(worst, compare(dump(s, expected), expected, TOLERANCE, `${axle} ${rideHeight} ${damperMode}`));
        count += expected.length;
    }
}
assert.equal(count, text.trim().split("\n").length);

const struts = (await read("models-feda-strut.csv")).trim().split("\n").map(l => l.split(",").map(Number));
const largest = [0, 0];
const UNITS = [1, 1, 1e3, 1e3];
const RUNS = [[0.5, 2500, -1.2], [0.7, 2500, -1.2], [0.66, 300, -8]];
for (let i = 0; i < 60; i++) {
    const free = i >= 30 ? 1 : 0;
    const variant = Math.floor(i % 30 / 3), run = i % 3, [length, kg, speed] = RUNS[run], [rideHeight, damperMode] = MODES[variant % 5];
    const parts = JSON.parse(models.fedaSuspensionJson(variant < 5 ? "front" : "rear", { rideHeight, damperMode }));
    const world = await createSystem(module, [0, 0, -9.81]);
    const ground = world.addBody({ mass: 1, position: [0, 0, 0], fixed: true });
    const mass = world.addBody({ mass: kg, position: [0, 0, length] });
    world.setVelocity(mass, [0, 0, speed]);
    const [spring, shock] = ["Spring", "Shock"].map(p => world.addTsda(ground, mass, [0, 0, 0], [0, 0, 0], JSON.stringify(parts[p])));
    let step = 0;
    for (const [, , end, ...expected] of struts.filter(r => r[0] === variant && r[1] === run)) {
        for (; step < end; step++) world.step(1e-3);
        const { position, velocity } = world.state(mass);
        const ours = [position[2], velocity[2], world.springState(spring).force, world.springState(shock).force];
        for (const [k, v] of ours.entries()) {
            const error = Math.abs(v - expected[k]) / Math.max(UNITS[k], Math.abs(expected[k]));
            assert.ok(error <= STRUT_TOLERANCES[free], `variant ${variant} run ${run} step ${step} column ${k}: ${v} against ${expected[k]}`);
            largest[free] = Math.max(largest[free], error);
        }
        if (free) continue;
        world.setPosition(mass, [0, 0, expected[0]]);
        world.setVelocity(mass, [0, 0, expected[1]]);
    }
    assert.equal(step, 200);
}
for (const [axle, options] of [["middle", {}], ["front", { damperMode: 0 }], ["rear", { damperMode: 4 }],
    ["front", { rideHeight: 0.5 }], ["front", { rideHeight: NaN }], ["rear", { damperMode: 2 ** 32 + 1 }]])
    assert.throws(() => models.fedaSuspensionJson(axle, options));
console.log(`${count} rows, largest relative error ${worst.toExponential(1)}; strut ${largest[0].toExponential(1)}, free run ${largest[1].toExponential(1)}`);

// The same FEDA_ShockODE and FEDA_ShockForce probes as models_feda_suspension.rs.
const probes = (await read("models-feda-shock.csv")).trim().split("\n").map(row => row.split(",").map(Number));
for (const axle of ["front", "rear"]) {
    const json = models.fedaSuspensionJson(axle, { rideHeight: 1, damperMode: 1 });
    const { world: installed } = await stand(module, json);
    for (const id of [0, 2]) assert.deepEqual(installed.springStates(id), [0, 0]);
    installed.setSpringStates(0, [0.5, 123]);
    assert.equal(installed.springState(0).force, -123);
    assert.deepEqual(installed.springStates(2), [0, 0]);
    const world = await createSystem(module, [0, 0, 0]);
    const ground = world.addBody({ mass: 1, fixed: true });
    const mass = world.addBody({ mass: 300, position: [0, 0, 1] });
    const id = world.addTsda(ground, mass, [0, 0, 0], [0, 0, 0], JSON.stringify(JSON.parse(json).Shock));
    for (const [velocity, ...expected] of probes) {
        world.setVelocity(mass, [0, 0, velocity]);
        world.step(0.0005);
        const got = [...world.springStates(id), world.springState(id).force];
        assert.equal(got.length, expected.length);
        got.forEach((v, i) => assert.ok(Math.abs(v - expected[i]) <= 1e-12 * Math.max(1, Math.abs(expected[i])),
            `${axle} ${velocity} ${v} vs ${expected[i]}`));
    }
}
