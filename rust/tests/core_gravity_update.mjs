// Gravity and mass changed between steps through Wasm: core-gravity-update.csv with the cachedWeight quirk, and the
// documented rule by default. Same scenes as core_gravity_update.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-gravity-update.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 30);
// Absolute tolerance, as in the native replay.
const TOLERANCE = 1e-11;
const sys = await createSystem(module);

function scene(kind, cachedWeight) {
    sys.reset([0, -10, 0]);
    sys.setCompiledQuirks({ cachedWeight });
    if (kind === 1) {
        sys.setNsc(null);
        sys.setSmc();
    } else {
        sys.setNsc(kind === 2 ? { restitution: 0 } : {});
    }
    sys.setJointSolver("chrono-psor");
    if (kind === 2) {
        sys.addBody({ mass: 16000, position: [0, -0.5, 0], fixed: true, box: [4, 1, 4] });
        const first = sys.addBody({ mass: 1000, position: [0, 0.5, 0], radius: 0.5,
            inertia: [100, 100, 100] });
        return { first, second: sys.addBody({ position: [5, 1, 0] }) };
    }
    return { first: sys.addBody({ position: [0, 1, 0] }), second: null };
}

function step(s, kind, n) {
    if (kind === 3 && n === 4) sys.forceUpdate();
    sys.step(0.1);
}

function after(s, kind, n) {
    if (n === 1) sys.setGravity([0, -20, 0]);
    if (n === 3) sys.setGravity([0, -5, 0]);
    if (kind === 4 && n === 3) s.second = sys.addBody({ mass: 3, position: [2, 1, 0] });
    if (kind === 4 && n === 4) sys.setMass(s.first, 2);
}

function values(s) {
    const a = sys.state(s.first);
    const b = s.second === null ? null : sys.state(s.second);
    return [sys.time, b ? 2 : 1, a.position[1], a.velocity[1], b ? b.position[1] : 0, b ? b.velocity[1] : 0];
}

let peak = 0;
for (let kind = 0; kind < 5; kind++) {
    const s = scene(kind, true);
    rows.filter(r => r[0] === kind).forEach((row, index) => {
        const n = index + 1;
        assert.equal(row[1], n);
        step(s, kind, n);
        values(s).forEach((g, column) => {
            const e = row[2 + column];
            peak = Math.max(peak, Math.abs(g - e));
            assert.ok(Math.abs(g - e) <= TOLERANCE, `scene ${kind} step ${n} column ${column}: ${g} vs ${e}`);
        });
        after(s, kind, n);
    });
}

// The default applies the gravity of each step: v = -1, -3, -5, -5.5, -6, -6.5 m/s.
for (const kind of [0, 1, 3, 4]) {
    const s = scene(kind, false);
    let v = 0;
    for (let n = 1; n <= 6; n++) {
        step(s, kind, n);
        v += [-10, -20, -20, -5, -5, -5][n - 1] * 0.1;
        assert.ok(Math.abs(values(s)[3] - v) < 1e-12, `scene ${kind} step ${n}`);
        after(s, kind, n);
    }
}

// Rejections leave the state unchanged.
const s = scene(0, true);
assert.throws(() => sys.setCompiledQuirks({ cachedWeight: 1 }), RangeError);
assert.throws(() => sys.setCompiledQuirks({ other: true }), RangeError);
for (const bad of [0, -1, NaN]) assert.throws(() => sys.setMass(s.first, bad), RangeError);
assert.throws(() => sys.setGravity([0, NaN, 0]), RangeError);
sys.step(0.1);
assert.equal(sys.state(s.first).velocity[1], -1);
console.log(`gravity update: ${rows.length} rows, largest error ${peak.toExponential(2)}`);
