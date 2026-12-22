// Replay tire-estimate-inertia.csv (ChTire::EstimateInertia) through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { estimateTireInertia } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("tire-estimate-inertia.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(l => l.split(",").map(Number));
assert.equal(rows.length, 48);
// Same bound as the native replay.
const TOL = 1e-11;
let worst = 0;
for (const r of rows) {
    // The 180 kg tire is heavier than its solid section: only the compiled mode returns it.
    const solid = r[3] < 150;
    if (!solid) {
        const [width, aspectRatio, rimDiameter, mass, thicknessFactor] = r;
        await assert.rejects(estimateTireInertia(module, { width, aspectRatio, rimDiameter, mass, thicknessFactor }), RangeError);
    }
    for (const compiledQuirks of solid ? [true, false] : [true]) {
        const [width, aspectRatio, rimDiameter, mass, thicknessFactor] = r;
        const j = await estimateTireInertia(module, { width, aspectRatio, rimDiameter, mass, thicknessFactor, compiledQuirks });
        j.forEach((a, k) => {
            const err = Math.abs(a - r[5 + k]);
            if (compiledQuirks || thicknessFactor === 2 || k !== 1) {
                assert.ok(err <= TOL, `${r} quirks ${compiledQuirks} field ${k}: ${a} vs ${r[5 + k]}`);
                worst = Math.max(worst, err);
            } else {
                assert.ok(err > 1e-6, `${r}: documented spin inertia equals the quirk`);
            }
        });
    }
}
// Largest accepted width, one above it, an unreachable mass and bad numbers.
const MAX_WIDTH = 5000;
const wide = { width: MAX_WIDTH, aspectRatio: 5, rimDiameter: 22.5, mass: 1 };
assert.equal((await estimateTireInertia(module, wide)).length, 3);
await assert.rejects(estimateTireInertia(module, { ...wide, width: 5001 }), RangeError);
await assert.rejects(estimateTireInertia(module, { width: 315, aspectRatio: 80, rimDiameter: 22.5, mass: 1e9, compiledQuirks: true }), RangeError);
await assert.rejects(estimateTireInertia(module, { ...wide, mass: NaN }), RangeError);
await assert.rejects(estimateTireInertia(module, { ...wide, thicknessFactor: 0 }), RangeError);
// The search limits of the native test: the documented stop where the
// sidewalls meet, and the longest accepted compiled search (a 10 m sidewall)
// and one above it. One instance keeps its memory over repeated calls.
const tall = { width: 315, aspectRatio: 400, rimDiameter: 22.5, mass: 2000, thicknessFactor: 1 };
await assert.rejects(estimateTireInertia(module, tall), RangeError);
assert.equal((await estimateTireInertia(module, { ...tall, compiledQuirks: true })).length, 3);
// Without a rim the documented search stops where the sidewall fills the section.
const flat = { width: 1000, aspectRatio: 10, rimDiameter: 0, mass: 22, thicknessFactor: 0.5 };
await assert.rejects(estimateTireInertia(module, flat), RangeError);
assert.equal((await estimateTireInertia(module, { ...flat, compiledQuirks: true })).length, 3);
const truck = { width: 315, aspectRatio: 80, rimDiameter: 22.5, compiledQuirks: true };
assert.equal((await estimateTireInertia(module, { ...truck, mass: 3.04e7 })).length, 3);
await assert.rejects(estimateTireInertia(module, { ...truck, mass: 3.06e7 }), RangeError);
await assert.rejects(estimateTireInertia(module, { ...truck, mass: 70, rimDiameter: 1e200 }), RangeError);
{
    const raw = (await WebAssembly.instantiate(module, {})).exports;
    assert.equal(raw.tire_estimate_inertia(205, 55, 16, 9, 2, false), 3);
    const start = raw.memory.buffer.byteLength;
    for (let i = 0; i < 3; ++i) {
        assert.equal(raw.tire_estimate_inertia(315, 80, 22.5, 3.04e7, 2, true), 3);
        assert.equal(raw.tire_estimate_inertia(315, 80, 22.5, 3.06e7, 2, true), 0);
        assert.equal(raw.tire_estimate_inertia(MAX_WIDTH + 1e-9, 80, 22.5, 70, 2, false), 0);
    }
    assert.equal(raw.memory.buffer.byteLength, start);
    assert.ok(start <= 96 * 2 ** 20, `${start} bytes`);
}
console.log(`tire-estimate-inertia: ${rows.length} tires, largest error ${worst}`);
