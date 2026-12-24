// The granular specifications of data/vehicle/cosim/terrain through Wasm, as vehicle_cosim_spec_fields.rs does
// natively: every number replaced, one at a time, by extreme values. reopen() either refuses the text, with the bed
// and its summary unchanged, or builds a bed whose summary is finite; the memory stays below 96 MiB.
// Usage: node rust/tests/vehicle_cosim_spec_fields.mjs WASM
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createGranularDemTerrain, createGranularTerrain } from "../web/chrono.mjs";

const wasm = readFileSync(process.argv[2]);
const MIB = 1 << 20;
const EXTREMES = ["1e308", "-1e308", "1.7976931348623157e308", "3.5e38", "-3.5e38", "0", "-0.0", "5e-324", "1e-40"];
const spec = name => readFileSync(new URL(`../../data/vehicle/cosim/terrain/${name}.json`, import.meta.url), "utf8")
    .replace('"Length": 8,', '"Length": 0.4,').replace(/"Width": [23]\b/, '"Width": 0.2');

// The numbers that are values (after ":", "[" or ","), outside comments, as [start, end) ranges.
function numbers(text) {
    const out = [];
    const stripped = text.replace(/\/\/[^\n]*/g, m => " ".repeat(m.length));
    for (const m of stripped.matchAll(/([:\[,]\s*)(-?\d[\d.eE+-]*)/g)) {
        const start = m.index + m[1].length;
        out.push([start, start + m[2].length]);
    }
    return out;
}

let tried = 0, accepted = 0;
for (const [name, create] of [["granular_omp", createGranularTerrain], ["granular_dem", createGranularDemTerrain]]) {
    const text = spec(name);
    const terrain = await create(wasm, text);
    const found = numbers(text);
    assert.ok(found.length >= 15, `${name}: ${found.length} numbers`);
    for (const [a, b] of found) {
        for (const x of EXTREMES) {
            const before = JSON.stringify(terrain.summary());
            const ok = terrain.reopen(text.slice(0, a) + x + text.slice(b));
            tried++;
            const summary = terrain.summary();
            if (ok) {
                accepted++;
                assert.ok(Object.values(summary).flat().every(Number.isFinite), `${name} [${text.slice(a, b)}] = ${x}`);
            } else {
                assert.equal(JSON.stringify(summary), before, `${name} [${text.slice(a, b)}] = ${x}: changed on refusal`);
            }
            assert.ok(terrain.memoryBytes() <= 96 * MIB);
        }
        assert.ok(terrain.reopen(text));
    }
}
// Non-finite options: refused at creation, and by reopen with the bed unchanged.
for (const [name, create] of [["granular_omp", createGranularTerrain], ["granular_dem", createGranularDemTerrain]]) {
    const text = spec(name);
    const terrain = await create(wasm, text);
    for (const x of [NaN, Infinity, -Infinity]) {
        for (const key of ["stepSize", "settlingTime"]) {
            await assert.rejects(create(wasm, text, { [key]: x }), `${name} ${key} = ${x}`);
            const before = JSON.stringify(terrain.summary());
            assert.equal(terrain.reopen(text, { [key]: x }), false, `${name} ${key} = ${x}`);
            assert.equal(JSON.stringify(terrain.summary()), before);
        }
        // A non-number token in the text.
        assert.equal(terrain.reopen(text.replace('"Radius": 0.02', `"Radius": ${x}`)), false);
    }
}
assert.ok(accepted > 0 && accepted < tried);
console.log(`vehicle_cosim_spec_fields.mjs: ${tried} texts, ${accepted} accepted`);
