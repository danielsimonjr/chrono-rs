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
const wide = { width: 5000, aspectRatio: 5, rimDiameter: 22.5, mass: 1 };
assert.equal((await estimateTireInertia(module, wide)).length, 3);
await assert.rejects(estimateTireInertia(module, { ...wide, width: 5001 }), RangeError);
await assert.rejects(estimateTireInertia(module, { width: 315, aspectRatio: 80, rimDiameter: 22.5, mass: 1e9, compiledQuirks: true }), RangeError);
await assert.rejects(estimateTireInertia(module, { ...wide, mass: NaN }), RangeError);
await assert.rejects(estimateTireInertia(module, { ...wide, thicknessFactor: 0 }), RangeError);
console.log(`tire-estimate-inertia: ${rows.length} tires, largest error ${worst}`);
