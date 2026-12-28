// Settings of ChSystem that hold a value through Wasm: the same table as core_system_settings.rs
// (core-system-settings.csv), with the same tolerance.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-system-settings.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 16);
// Absolute tolerance, declared before the comparison: the getters copy values; one step multiplies by the step twice.
const TOLERANCE = 1e-15;
const check = (id, got) => {
    assert.equal(rows[id][0], id);
    got.forEach((g, k) => assert.ok(Math.abs(g - rows[id][k + 1]) <= TOLERANCE, `case ${id}: ${got} vs ${rows[id]}`));
};
const threads = sys => { const t = sys.numThreads(); return [t.chrono, t.collision, t.eigen]; };

const sys = await createSystem(module, [0, 0, 0]);
check(0, sys.gravity());
check(1, threads(sys));
sys.setCompiledQuirks({ rawThreadCounts: true });
[[4, 0, 0], [0, 0, 0], [-2, 3, 0], [3, 2, 5], [2, -1, 7]].forEach((counts, k) => {
    sys.setNumThreads(...counts);
    check(2 + k, threads(sys));
});
sys.setGravityX();
check(7, sys.gravity());
sys.setGravityY();
check(8, sys.gravity());
sys.setGravityZ();
check(9, sys.gravity());
sys.setChTime(2.5);
check(10, [sys.time, 0, 0]);
for (const [id, start] of [[11, 2.5], [12, -1.25]]) {
    sys.reset([0, 0, 0]);
    sys.setGravityY();
    sys.addBody({ mass: 1 });
    sys.setChTime(start);
    sys.step(0.01);
    const s = sys.state(0);
    check(id, [sys.time, s.position[1], s.velocity[1]]);
}
sys.reset([0, 0, 0]);
const before = sys.systemName().length;
sys.setSystemName("rig");
check(13, [before, sys.systemName().length, 0]);
sys.setSleepingAllowed(true);
sys.addBody({ fixed: true });
const asleep = sys.addBody({ mass: 1 });
sys.addBody({ mass: 1 });
sys.setAsleep(asleep, true);
const shafts = sys.shaftCounts(), bodies = sys.itemCounts();
check(14, [shafts.shafts, shafts.sleeping, shafts.fixed]);
check(15, [shafts.total, bodies.sleeping, bodies.fixed]);
assert.deepEqual(sys.shaftCounts(), { shafts: 0, sleeping: 0, fixed: 0, total: 0 });
// Legacy C++ at 47d2a9b0d1 counted sleeping bodies in GetNumShaftsSleeping (#469).
sys.setCompiledQuirks({ shaftSleepCountsBodies: true });
assert.equal(sys.shaftCounts().sleeping, 1);
sys.setCompiledQuirks({});

// The default takes the clamped Chrono count; refused values change nothing.
sys.setNumThreads(-2, 3);
assert.deepEqual(threads(sys), [1, 3, 1]);
sys.setNumThreads(5);
assert.deepEqual(threads(sys), [5, 5, 5]);
assert.throws(() => sys.setNumThreads(1.5));
assert.throws(() => sys.setNumThreads(2 ** 31));
assert.deepEqual(threads(sys), [5, 5, 5]);
assert.throws(() => sys.setSystemName("x".repeat(4097)));
assert.throws(() => sys.setSystemName(7));
assert.equal(sys.systemName(), "rig");
sys.setChTime(1.5);
assert.throws(() => sys.setChTime(NaN));
assert.throws(() => sys.setChTime(Infinity));
assert.equal(sys.time, 1.5);
assert.throws(() => sys.setCompiledQuirks({ rawThreadCounts: 1 }));
assert.throws(() => sys.setCompiledQuirks({ shaftSleepCountsBodies: 1 }));
// ChSystem::GetSolver: ChSolverPSOR for a new ChSystemNSC (ChSystemNSC.cpp:34), then each name that setJointSolver takes.
const fresh = await createSystem(module, [0, 0, 0]);
assert.equal(fresh.jointSolver(), "chrono-psor");
for (const name of ["psor", "bb", "bb-contact", "pjacobi", "chrono-psor", "apgd", "chrono-bb", "gmres", "bicgstab", "chrono-minres"]) {
    fresh.setJointSolver(name);
    assert.equal(fresh.jointSolver(), name);
}
fresh.setJointSolver("minres");
assert.equal(fresh.jointSolver(), "bb");
assert.throws(() => fresh.setJointSolver("unknown"));
assert.equal(fresh.jointSolver(), "bb");
console.log(`system settings: ${rows.length} rows, Wasm matches`);
