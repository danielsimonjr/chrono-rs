// Replay the unmodified Chrono_core material via src/tests/rust/field-plasticity.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createVonMises } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(process.argv[3] ?? new URL("field-plasticity.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const near = (actual, expected, tolerance) =>
    assert.ok(Math.abs(actual - expected) <= tolerance, `${actual} vs ${expected}`);

function compare(s, row) {
    for (const [offset, values] of [[8, s.strain], [14, s.elastic], [20, s.plastic], [26, s.stress]]) {
        assert.equal(values.length, 6);
        values.forEach((value, i) => near(value, row[offset + i], offset === 26 ? 3e-8 : 1e-16));
    }
    near(s.equivalentStress, row[32], 3e-8);
    near(s.elasticEnergy, row[33], 1e-9);
    near(s.dissipated, row[34], 1e-9);
}

const config = { young: 2.5e8, poisson: 0.25, elasticYield: 0.015 };
const model = await createVonMises(wasm, config);
const total = await createVonMises(wasm, config);
let index = 0;
for (const [path, length] of [56, 56, 32].entries()) {
    model.reset();
    total.reset();
    let external = 0;
    for (let step = 1; step <= length; ++step) {
        const row = rows[index++];
        assert.equal(row.length, 35);
        assert.deepEqual(row.slice(0, 2), [path, step]);
        const delta = row.slice(2, 8);
        const previous = model.state();
        const preview = model.trialIncrement(delta);
        assert.deepEqual(model.state(), previous);
        const state = model.updateIncrement(delta);
        assert.deepEqual(state, preview);
        assert.deepEqual(model.state(), state);
        compare(state, row);
        compare(total.update(row.slice(8, 14)), row);
        assert.ok(state.dissipated >= previous.dissipated);
        if (path < 2) {
            delta.forEach((de, i) => {
                external += 0.5 * (state.stress[i] + previous.stress[i]) * de;
            });
            near(state.elasticEnergy + state.dissipated, external, 1e-9);
            if (step === 24 || step === 56) near(state.dissipated, step === 24 ? 30000 : 90000, 1e-9);
        }
        if (step === length || (step === 24 && path < 2)) {
            near(state.elasticEnergy, 0, 1e-20);
            assert.ok(state.plastic.some(v => Math.abs(v) > 0.009));
            state.stress.forEach(v => near(v, 0, 3e-8));
            state.strain.forEach((v, i) => near(v, state.plastic[i], 1e-16));
        }
    }
}
assert.equal(index, rows.length);

const tiny = await createVonMises(wasm, { ...config, young: 2500, elasticYield: 1.5e-20 });
const peak = tiny.update([0.02, -0.01, -0.01, 0, 0, 0]);
const half = tiny.updateIncrement(peak.elastic.map(e => -e / 2));
assert.deepEqual(half.strain, peak.strain);
assert.deepEqual(half.plastic, peak.plastic);
near(half.equivalentStress / peak.equivalentStress, 0.5, 1e-14);
assert.equal(half.dissipated, peak.dissipated);
for (const bad of [[], [1, 2, 3], ...[NaN, Infinity, Number.MAX_VALUE].map(v => Array(6).fill(v))]) {
    assert.throws(() => tiny.trialIncrement(bad), RangeError);
    assert.throws(() => tiny.updateIncrement(bad), RangeError);
    assert.deepEqual(tiny.state(), half);
}
