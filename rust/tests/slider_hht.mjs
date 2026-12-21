import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSliderPendulum } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("slider-hht.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 1040);
let index = 0;
for (const stiffness of [10, 1000]) {
    let previous;
    for (const hz of [128, 256, 512, 1024]) {
        const dt = 1 / hz;
        const model = await createSliderPendulum(source, { stiffness });
        const samples = [];
        for (let i = 1; i <= 2 * hz; ++i) {
            const step = model.step(dt);
            assert.ok(step.drift < 2e-13);
            if (i === 1 || i % (hz / 32) === 0) samples.push(step);
        }
        const snapshot = model.state();
        assert.throws(() => model.step(0), RangeError);
        assert.throws(() => model.step(Infinity), RangeError);
        assert.deepEqual(model.state(), snapshot);
        let error = 0;
        for (const mate of [0, 1]) {
            for (const [i, state] of samples.entries()) {
                const expected = rows[index++];
                assert.equal(expected.length, 14);
                assert.deepEqual(expected.slice(0, 4), [stiffness, mate, dt, state.time]);
                assert.ok(expected[12] < 2e-13);
                const actual = [...state.position, ...state.velocity, state.drift, state.energy];
                actual[3] = Math.atan2(Math.sin(actual[3]), Math.cos(actual[3]));
                for (const [j, x] of actual.entries()) {
                    const tol = mate ? 2e-9 : (j === 9 ? 10 : 4) * dt * dt;
                    assert.ok(Math.abs(x - expected[j + 4]) < tol,
                        `row ${index} field ${j}: ${x} vs ${expected[j + 4]}`);
                }
                if (!mate && i > 0) error += (actual[1] - expected[5]) ** 2 + (actual[2] - expected[6]) ** 2;
            }
        }
        const rms = Math.sqrt(error / 64);
        assert.ok(rms < 0.45 * dt * dt);
        if (previous !== undefined) assert.ok(previous / rms > 3.8 && previous / rms < 4.2);
        previous = rms;
    }
}
for (const bad of [{ cartMass: 0 }, { inertia: -1 }, { angle: NaN }, { alpha: -0.4 }, { gravity: "10" }]) {
    await assert.rejects(createSliderPendulum(source, bad), RangeError);
}
