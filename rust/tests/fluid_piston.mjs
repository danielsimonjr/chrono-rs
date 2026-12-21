import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFluid } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("./fluid-piston.csv", import.meta.url), "utf8"))
    .trim().split(/\r?\n/).map(line => line.split(",").map(Number));
const dt = 1 / 4096;
const wave = { moving: [[0, 0, 0]], fixed: [[0.125, 0, 0]], delay: 0.125, stroke: 0.001, frequency: 2 };
let index = 0;
for (const mode of [0, 1]) {
    const fluid = await createFluid(module, {
        h: 0.025, mass: 0.015625, restDensity: 1000, soundSpeed: 40, viscosity: 1,
        deltaSph: 0.1, eos: "tait", artificialViscosity: mode ? 0.02 : undefined,
    });
    for (let i = 1; i <= 4; i++) fluid.addParticle([i * 0.025, 0, 0]);
    const initial = fluid.particle(0);
    for (const bad of [{ moving: [] }, { fixed: [[0, 1]] }, { stroke: -1 }, { frequency: 0 },
        { delay: -1 }, { moving: [[Infinity, 0, 0]] }]) {
        assert.throws(() => fluid.stepPiston(dt, { ...wave, ...bad }));
    }
    assert.throws(() => fluid.stepPiston(0, wave));
    assert.equal(fluid.time, 0);
    assert.deepEqual(fluid.particle(0), initial);

    let impulse = 0;
    for (let step = 1; step <= 4608; step++) {
        const result = fluid.stepPiston(dt, wave);
        impulse += result.impulse[0];
        if (step % 64 === 0 || step === 513) {
            const row = rows[index++];
            assert.deepEqual(row.slice(0, 2), [mode, step]);
            const { displacement, velocity, acceleration, force } = result;
            const actual = [displacement, velocity, acceleration, force[0], impulse];
            for (let j = 0; j < 4; j++) {
                const p = fluid.particle(j);
                actual.push(p.position[0], p.velocity[0], p.density);
            }
            assert.equal(row.length, actual.length + 2);
            actual.forEach((x, i) => {
                const y = row[2 + i];
                assert.ok(Math.abs(x - y) <= 1e-10 * (1 + Math.abs(y)), `${mode} step ${step} field ${i} ${x} vs ${y}`);
            });
        }
        if (step === 2560) impulse = 0;
    }
    assert.equal(fluid.time, 4608 * dt);
}
assert.equal(index, rows.length);
