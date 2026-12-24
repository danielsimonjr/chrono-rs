import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createTimer } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("core-timer.csv", import.meta.url), "utf8")).trim().split("\n");
assert.equal(rows.length, 22);
let now = 0n, increment = 0n;
const timer = await createTimer(source, {
    realtime: true,
    now() {
        const instant = now;
        now += increment;
        return instant;
    },
    wait: async () => {},
});
const other = await createTimer(source);
for (const row of rows) {
    const [op, ns, step, after, seconds, milliseconds, microseconds, alias] = row.split(",").map(Number);
    now = BigInt(ns);
    switch (op) {
        case 0: break;
        case 1: timer.start(); break;
        case 2: timer.start(true); break;
        case 3: timer.stop(); break;
        case 4: timer.reset(); break;
        case 5:
            increment = 1000000n;
            await timer.spin(step);
            increment = 0n;
            break;
        default: assert.fail(row);
    }
    assert.equal(now, BigInt(after));
    assert.deepEqual(timer.read(), { seconds, milliseconds, microseconds }, row);
    assert.equal(seconds, alias);
}
await assert.rejects(timer.spin(0));
assert.equal(other.read().seconds, 0);
other.start();
await other.spin(0);
other.stop();
timer.start(true);
now--;
assert.throws(() => timer.stop());
assert.throws(() => timer.read());
now++;
for (const step of [-1, Infinity, NaN]) await assert.rejects(timer.spin(step));
increment = 1000000n;
const pending = timer.spin(0.004);
assert.throws(() => timer.start());
assert.throws(() => timer.reset());
assert.throws(() => timer.stop());
await assert.rejects(timer.spin(0));
await pending;
increment = 0n;
timer.stop();
now = 1n << 64n;
assert.throws(() => timer.start());
console.log("Replayed 22 C++ timer and real-time step readings");
