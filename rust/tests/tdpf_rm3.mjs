// Chrono HHT with an explicit SEA-Stack force exchange at each step.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createRm3Heave } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("tdpf-rm3.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const near = (x, y, tolerance) => assert.ok(Math.abs(x - y) <= tolerance, `${x} vs ${y}`);
const damped = { amplitude: 0.75, period: 6.25, phase: 0.25, damping: 350000 };
let cursor = 0;
for (const [scene, config, dt, steps] of [[0, {}, 0.01, 2400], [1, damped, 0.025, 1000]]) {
    const pair = await createRm3Heave(source, config);
    const initial = pair.state();
    let state = initial;
    let energy = 0;
    let first;
    for (let i = 1; i <= steps; ++i) {
        const result = pair.step(dt);
        if (i === 1) first = result;
        assert.deepEqual(result.start, state);
        state = result.end;
        const speed = state.velocity[0] - state.velocity[1];
        near(result.ptoForce, -(config.damping ?? 0) * speed, 1e-9);
        energy -= dt * result.ptoForce * speed;
        if (i > 8 && i % 20 !== 0) continue;
        const row = rows[cursor++];
        assert.equal(row.length, 20);
        assert.deepEqual(row.slice(0, 2), [scene, i]);
        near(state.time, row[2], 1e-12);
        for (const j of [0, 1]) {
            const k = 3 + j * 7;
            near(state.position[j], row[k], 1e-10);
            near(state.velocity[j], row[k + 1], 1e-10);
            near(state.acceleration[j], row[k + 2], 1e-10);
            near(result.hydrostatic[j], row[k + 3], 1e-5);
            near(result.excitation[j], row[k + 4], 1e-6);
            near(result.radiation[j], row[k + 5], 1e-5);
            near(result.crossRadiation[j], row[k + 6], 1e-5);
        }
        near(state.stroke, row[17], 1e-10);
        near(result.ptoForce, row[18], 1e-5);
        near(state.bearingForce, row[19], 1e-4);
    }
    assert.equal(energy > 0, scene === 1);
    assert.deepEqual(pair.reset(), initial);
    assert.deepEqual(pair.step(dt), first);
}
assert.equal(cursor, rows.length);
for (const config of [{ amplitude: -1 }, { period: 0 }, { damping: -1 }, { phase: NaN }, { unsupported: true }]) {
    await assert.rejects(createRm3Heave(source, config));
}
const pair = await createRm3Heave(source, damped);
const control = await createRm3Heave(source, damped);
for (const dt of [0, -1, NaN, Number.MAX_VALUE]) {
    assert.deepEqual(pair.step(), control.step());
    assert.throws(() => pair.step(dt));
    assert.deepEqual(pair.state(), control.state());
    assert.deepEqual(pair.step(0.013), control.step(0.013));
}
console.log(`RM3 heave matched ${cursor} reference samples`);
