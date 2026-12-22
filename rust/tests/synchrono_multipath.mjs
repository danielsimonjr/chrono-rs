// ChMultiplePathSteeringController through Wasm against the C++ class
// (synchrono-multipath.csv, src/tests/rust/synchrono-multipath.sh): three
// lanes, one added later, lane changes and a reset along a weaving motion.
// Usage: node rust/tests/synchrono_multipath.mjs path/to/chrono_rs.wasm
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createSynMultiPath } from "../web/chrono.mjs";

const wasm = readFileSync(process.argv[2]);
const rows = readFileSync(new URL("synchrono-multipath.csv", import.meta.url), "utf8").trim().split("\n")
    .map(l => l.split(",").map(Number));
// As in synchrono_multipath.rs: 1e-11 relative to the value.
const TOL = 1e-11;

const lane = offset => Array.from({ length: 13 }, (_, k) => [-10 + 10 * k, offset + 0.8 * Math.sin(0.35 * k), 0.02 * k]);
const c = await createSynMultiPath(wasm, [lane(0), lane(3.5)], { lookahead: 5, gains: [0.5, 0.05, 0.1] });
let worst = 0;
for (const f of rows) {
    const i = f[0];
    if (i === 20) c.changePath(1);
    if (i === 35) assert.equal(c.addPath(lane(-3.5)), 2);
    if (i === 40) c.changePath(2);
    if (i === 55) c.changePath(0);
    assert.equal(c.lane(), f[1]);
    const pose = { position: f.slice(4, 7), rotation: f.slice(7, 11) };
    if (f[2] === 1) c.reset(pose);
    const s = c.advance(pose, f[3]);
    [...s.sentinel, ...s.target, s.raw, s.error, s.integral, s.derivative].forEach((a, k) => {
        const b = f[11 + k];
        const e = Math.abs(a - b) / Math.max(Math.abs(b), 1);
        assert.ok(e <= TOL, `step ${i} column ${11 + k}: ${a} against ${b}`);
        worst = Math.max(worst, e);
    });
    assert.equal(s.steering, Math.min(1, Math.max(-1, s.raw)));
}
assert.equal(rows.length, 64);

// Rejections leave the controller unchanged.
const pose = { position: [0, 0, 0], rotation: [1, 0, 0, 0] };
assert.throws(() => c.changePath(3));
assert.throws(() => c.setGains(NaN, 0, 0));
assert.throws(() => c.setLookAheadDistance(Infinity));
assert.throws(() => c.advance(pose, 0));
assert.throws(() => c.advance({ position: [0, 0, 0], rotation: [0, 0, 0, 0] }, 0.1));
assert.equal(c.lane(), 0);
// Rear steering negates the output.
const [front, back] = await Promise.all([false, true].map(rear =>
    createSynMultiPath(wasm, [lane(0)], { lookahead: 5, gains: [0.5, 0.05, 0.1], rear })));
const off = { position: [0, 1, 0], rotation: [1, 0, 0, 0] };
front.reset(off);
back.reset(off);
const [a, b] = [front.advance(off, 0.1), back.advance(off, 0.1)];
assert.ok(a.raw !== 0);
assert.equal(b.raw, -a.raw);
await assert.rejects(createSynMultiPath(wasm, [lane(0)], { lane: 1 }));
await assert.rejects(createSynMultiPath(wasm, []));
console.log(`synchrono-multipath (Wasm): ${rows.length} rows, largest relative error ${worst.toExponential(2)}`);
