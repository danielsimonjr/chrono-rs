// Replays fmu-tire.csv through Wasm: the compiled FMU_ForceElementTire (compiledQuirks) on every
// scene and the documented unit on scenes 0 and 4, where both agree; then fmu-tire-plane.csv, the
// documented unit on every scene against the corrected C++ class. Tolerances as in fmu_tire.rs:
// 1e-9 N or N m absolute on the wheel load, 1e-13 m on the points.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFmiForceElementTire } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = async name => (await readFile(new URL(name, import.meta.url), "utf8"))
    .trim().split("\n").map(l => l.split(",").map(Number));
const rows = await csv("fmu-tire.csv");
const plane = await csv("fmu-tire-plane.csv");
const tire = await readFile(new URL("../../data/vehicle/fmi/handling_tire/TMeasyTire.json", import.meta.url), "utf8");
const TOL_LOAD = 1e-9;
const TOL_POINT = 1e-13;
const vec = p => [`${p}.x`, `${p}.y`, `${p}.z`];
const INPUTS = [...vec("wheel_state.pos"), ...[0, 1, 2, 3].map(i => `wheel_state.rot.e${i}`),
    ...vec("wheel_state.lin_vel"), ...vec("wheel_state.ang_vel"), "terrain_height", ...vec("terrain_normal"), "terrain_mu"];
const OUTPUTS = [...vec("wheel_load.point"), ...vec("wheel_load.force"), ...vec("wheel_load.moment"), ...vec("query_point")];

async function unit(compiledQuirks, stepSize) {
    const u = await createFmiForceElementTire(module, tire, { compiledQuirks });
    u.enterInitializationMode();
    u.setReal("step_size", stepSize);
    u.exitInitializationMode();
    return u;
}

let worstLoad = 0, worstPoint = 0, samples = 0;
for (const [quirks, scenes, source] of [[true, [0, 1, 2, 3, 4, 5], rows], [false, [0, 4], rows], [false, [0, 1, 2, 3, 4, 5], plane]]) {
    for (const scene of scenes) {
        const table = source.filter(r => r[0] === scene);
        const u = await unit(quirks, table[0][4]);
        for (const r of table) {
            INPUTS.forEach((n, i) => u.setReal(n, r[5 + i]));
            u.doStep(r[2], r[3]);
            OUTPUTS.forEach((n, i) => {
                const a = u.getReal(n), e = r[23 + i], err = Math.abs(a - e);
                const load = i >= 3 && i < 9;
                assert.ok(err <= (load ? TOL_LOAD : TOL_POINT), `scene ${scene} k ${r[1]} ${n}: ${a} vs ${e} (quirks ${quirks})`);
                if (load) worstLoad = Math.max(worstLoad, err); else worstPoint = Math.max(worstPoint, err);
            });
            samples++;
        }
    }
}
assert.equal(samples, rows.length + rows.filter(r => r[0] === 0 || r[0] === 4).length + plane.length);

// Refusals leave the unit as it was.
const u = await unit(true, 1e-3);
// Every input starts at 0: the zero rotation and normal are refused.
assert.throws(() => u.doStep(0, 0.01));
assert.equal(u.time(), 0);
u.setReal("wheel_state.rot.e0", 1);
u.setReal("terrain_normal.z", 1);
u.setReal("terrain_mu", 0.8);
u.setReal("wheel_state.pos.z", 0.45);
u.setReal("wheel_state.lin_vel.x", 5);
u.setReal("wheel_state.ang_vel.y", 10);
u.doStep(0, 0.01);
const before = OUTPUTS.map(n => u.getReal(n));
const time = u.time();
assert.throws(() => u.setReal("wheel_state.pos.z", NaN));
assert.throws(() => u.setReal("no_such_variable", 1));
assert.throws(() => u.setReal("step_size", 0.002));  // fixed parameter after initialization
u.setReal("terrain_normal.z", -1);
assert.throws(() => u.doStep(time, 0.01));
assert.equal(u.time(), time);
assert.deepEqual(OUTPUTS.slice(0, 9).map(n => u.getReal(n)), before.slice(0, 9));
await assert.rejects(createFmiForceElementTire(module, tire, { compiledQuirks: 1 }));
const empty = await createFmiForceElementTire(module, "not a tire");
empty.enterInitializationMode();
assert.throws(() => empty.exitInitializationMode());
console.log(`fmu-tire: ${samples} steps, largest load error ${worstLoad.toExponential(1)} N, point ${worstPoint.toExponential(1)} m`);
