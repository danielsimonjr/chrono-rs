// Replay the ChTransmission gear state machine through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createGearBox } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("vehicle-transmission.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 85);

// Gears and counts are integers and ratios copies: exact comparison.
const GEARS = {
    "0,0": [[0.2, 0.4, 0.8], 0.1], "0,1": [[0.5], -0.3], "0,2": [[0.3, 0.6], 0],
    "1,0": [[0.3, 0.5, 0.7, 1.0], -0.2], "1,1": [[0.25], 0.15],
};
const DRIVE = ["forward", "neutral", "reverse"];
let box, counts, diverged, rejected = 0;
for (const r of rows) {
    const [type, c, step, op, arg] = r;
    if (op === 0) {
        assert.deepEqual(r.slice(5, 10), [-1, 1e20, -1, 0, 0]);
        diverged = false;
        continue;
    }
    let event;
    if (op === 1) {
        const [forward, reverse] = GEARS[`${type},${c}`];
        box = await createGearBox(module, { manual: type === 1, forward, reverse });
        counts = [0, 0];
        event = "gear";
    } else if (op === 2) {
        const max = box.state().maxGear;
        if (arg < -1 || arg > max) {
            const before = box.state();
            assert.throws(() => box.setGear(arg), RangeError);
            assert.deepEqual(box.state(), before);
            diverged = true;
            rejected++;
            continue;
        }
        event = box.setGear(arg);
    } else if (op === 3) event = box.shiftUp();
    else if (op === 4) event = box.shiftDown();
    else if (op === 5) event = box.setDriveMode(DRIVE[arg]);
    else { box.setShiftMode(arg ? "manual" : "automatic"); event = "unchanged"; }
    if (event === "gear") counts[0]++;
    if (event === "neutral") counts[1]++;
    const s = box.state();
    const where = `type ${type} case ${c} step ${step}`;
    assert.deepEqual([s.gear, s.ratio, s.maxGear], r.slice(5, 8), where);
    if (!diverged) assert.deepEqual(counts, r.slice(8, 10), where);
    assert.equal(s.driveMode, r[10] < 0 ? null : DRIVE[r[10]], where);
    assert.equal(s.shiftMode, r[11] < 0 ? null : ["automatic", "manual"][r[11]], where);
}
assert.equal(rejected, 4);

// Rejections: no gears, too many, non-finite, modes of a manual box.
await assert.rejects(createGearBox(module, { forward: [], reverse: -1 }), RangeError);
await assert.rejects(createGearBox(module, { forward: Array(256).fill(0.1), reverse: -1 }), RangeError);
await assert.rejects(createGearBox(module, { forward: [0.5, NaN], reverse: -1 }), RangeError);
await assert.rejects(createGearBox(module, { forward: [0.5], reverse: Infinity }), RangeError);
const big = await createGearBox(module, { forward: Array(255).fill(0.1), reverse: -1 });
assert.equal(big.state().maxGear, 255);
assert.equal(big.setGear(255), "gear");
assert.throws(() => big.setGear(256), RangeError);
assert.equal(big.state().gear, 255);
const manual = await createGearBox(module, { manual: true, forward: [0.5], reverse: 0.2 });
const before = manual.state();
assert.throws(() => manual.setDriveMode("reverse"), RangeError);
assert.throws(() => manual.setShiftMode("manual"), RangeError);
assert.throws(() => manual.setDriveMode("park"), RangeError);
assert.deepEqual(manual.state(), before);
assert.deepEqual(before, { gear: 1, ratio: 0.5, maxGear: 1, driveMode: null, shiftMode: null });
