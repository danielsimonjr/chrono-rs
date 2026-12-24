// Replay the ChDriver input setters and the ASCII checkpoint through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createDriverCommands } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("vehicle-driver-inputs.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 9);

// Clamped copies and six-digit text: exact, including the sign of zero (Object.is).
const driver = await createDriverCommands(module);
const copy = await createDriverCommands(module);
const list = d => { const i = d.inputs(); return [i.steering, i.throttle, i.braking, i.clutch]; };
for (const r of rows) {
    driver.set({ steering: r[1], throttle: r[2], braking: r[3], clutch: r[4] });
    list(driver).forEach((v, i) => assert.ok(Object.is(v, r[5 + i]), `step ${r[0]} ${i}: ${v} vs ${r[5 + i]}`));
    copy.readCheckpoint(driver.checkpoint());
    list(copy).forEach((v, i) => assert.ok(Object.is(v, r[9 + i]), `checkpoint ${r[0]} ${i}: ${v} vs ${r[9 + i]}`));
}

assert.equal(driver.logHeader(), "Time\tSteering\tThrottle\tBraking\tClutch\n");
driver.set({ steering: 1 / 3, throttle: 0, braking: 0, clutch: 1e-7 });
assert.equal(driver.logLine(12.25), "12.25\t0.333333\t0\t0\t1e-07\n");
assert.equal(driver.checkpoint(), "0 0.333333 0 1e-07\n");
const before = driver.inputs();
assert.throws(() => driver.set({ throttle: NaN }), RangeError);
assert.throws(() => driver.logLine(Infinity), RangeError);
for (const text of ["1 2 3", "1 2 x 4", "1 2 3 nan", "1 ".repeat(3000)]) {
    assert.throws(() => driver.readCheckpoint(text), RangeError);
}
assert.throws(() => driver.readCheckpoint("1".repeat((1 << 20) + 1)), RangeError);
assert.deepEqual(driver.inputs(), before);
driver.readCheckpoint("2 -3 4 5\n");
assert.deepEqual(driver.inputs(), { steering: -3, throttle: 2, braking: 4, clutch: 5 });
