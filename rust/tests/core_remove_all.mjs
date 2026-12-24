// ChSystem::RemoveAllLinks and RemoveAllBodies through Wasm: the same table as core_remove_all.rs
// (core-remove-all.csv), with the same tolerance.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-remove-all.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 30);
// Absolute tolerance, declared before the comparison, as in the native replay; the counts match exactly.
const TOLERANCE = 1e-12, DT = 0.01;
const inertia = [0.02, 0.02, 0.02];

async function scene() {
    const sys = await createSystem(module, [0, 0, -9.81]);
    sys.addBody({ fixed: true, inertia });
    sys.addBody({ mass: 1, inertia, position: [1, 0, 0] });
    sys.addBody({ mass: 1, inertia, position: [0, 1, 0] });
    sys.addDistanceAt(0, 1, [0, 0, 0], [1, 0, 0], 1);
    sys.addSpringAt(0, 2, [0, 1, 1], [0, 0, 0], 0.5, 50, 1);
    return sys;
}
const state = (sys, id) => {
    if (id === null) return [0, 0, 0, 0, 0, 0];
    const s = sys.state(id);
    return [...s.position, ...s.velocity];
};

const sys = await scene();
let first = 1, second = 2, peak = 0;
for (const row of rows) {
    const step = row[0];
    if (step === 11) sys.removeAllLinks();
    if (step === 21) {
        sys.removeAllBodies();
        first = second = null;
    }
    if (step === 22) {
        first = sys.addBody({ mass: 2, inertia, position: [0, 0, 2] });
        sys.setVelocity(first, [1, 0, 0]);
    }
    sys.step(DT);
    const counts = sys.itemCounts();
    assert.deepEqual([counts.bodies, counts.links], row.slice(2, 4), `step ${step}`);
    const got = [sys.time, ...state(sys, first), ...state(sys, second)];
    const expected = [row[1], ...row.slice(4)];
    got.forEach((g, k) => {
        peak = Math.max(peak, Math.abs(g - expected[k]));
        assert.ok(Math.abs(g - expected[k]) <= TOLERANCE, `step ${step}: ${got} vs ${expected}`);
    });
}
assert.equal(first, 3);
// Removed handles are refused afterwards.
assert.throws(() => sys.state(1));

// Refusals change nothing: a link still uses the bodies.
const other = await scene();
const before = JSON.stringify([0, 1, 2].map(i => other.state(i)));
assert.throws(() => other.removeAllBodies());
assert.equal(JSON.stringify([0, 1, 2].map(i => other.state(i))), before);
assert.equal(other.itemCounts().bodies, 3);
other.removeAllLinks();
other.removeAllLinks();
assert.equal(other.itemCounts().links, 0);
other.removeAllBodies();
assert.equal(other.itemCounts().bodies, 0);

// ChSystem::Clear keeps the time and the gravity; handles start again from 0. reset forgets removed handles too.
const cleared = await scene();
cleared.step(DT);
cleared.removeJoint(0);
cleared.removeBody(1);
cleared.clear();
assert.deepEqual(cleared.itemCounts(), { bodies: 0, active: 0, sleeping: 0, fixed: 0, links: 0 });
assert.equal(cleared.time, DT);
assert.equal(cleared.addBody({ mass: 1, inertia }), 0);
assert.equal(cleared.addBody({ mass: 1, inertia }), 1);
cleared.step(DT);
assert.ok(Math.abs(cleared.state(1).velocity[2] + 9.81 * DT) < 1e-15);
cleared.removeBody(1);
cleared.reset([0, 0, -9.81]);
cleared.addBody({ mass: 1, inertia });
assert.equal(cleared.addBody({ mass: 1, inertia }), 1);
assert.deepEqual(cleared.state(1).position, [0, 0, 0]);
console.log(`remove all: ${rows.length} rows, largest error ${peak.toExponential(2)}`);
