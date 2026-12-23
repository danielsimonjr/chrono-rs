// Replays dem-rolling-delay.csv through Wasm: the rolling delay of the
// material-based DEM law (evaluateRollingFriction and
// EvaluateRollingFriction), relative tolerance 1e-13 on the collision time.
// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { demRollingDelay } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const text = await readFile(new URL("dem-rolling-delay.csv", import.meta.url), "utf8");
let rows = 0, largest = 0;
for (const line of text.trim().split("\n")) {
    const [kind, young, radius, beta, mass, duration, acts, time] = line.split(",").map(Number);
    const result = await demRollingDelay(module, { boundary: kind === 1, young, radius, beta, mass, duration });
    assert.equal(result.acts, acts === 1, line);
    if (kind === 0) {
        if (time < 0) assert.equal(result.collisionTime, null, line);
        else {
            const error = Math.abs(result.collisionTime - time) / time;
            largest = Math.max(largest, error);
            assert.ok(error < 1e-13, line);
        }
    }
    rows++;
}
assert.equal(rows, 1512);
await assert.rejects(demRollingDelay(module, { young: NaN, radius: 1, beta: 0, mass: 1, duration: 0 }), RangeError);
console.log(`dem_rolling_delay.mjs: ${rows} rows, largest relative error ${largest}`);
