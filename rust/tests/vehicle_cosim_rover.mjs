// The rover co-simulation nodes in Wasm (cosimRoverExchange): Viper and Curiosity
// with the rigid terrain and bypass tire nodes, all computed, against the traces
// of src/tests/rust/vehicle-cosim-rover.sh, as vehicle_cosim_rover.rs does natively.
// Tolerances as there: poses 1e-14, velocities and step-0 forces exact, values
// from mesh mass properties 1e-11.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { cosimRoverExchange, createCosimRoverNode } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const text = path => readFile(new URL(path, import.meta.url), "utf8");
const terrainSpec = await text("../../data/vehicle/cosim/terrain/rigid.json");
const viper = await Promise.all(["chassis", "wheel", "L_up_sus", "R_up_sus", "L_bt_sus", "R_bt_sus", "L_steer", "R_steer"]
    .map(n => text(`../../data/robot/viper/col/viper_${n}.obj`)));
const curiosity = await Promise.all(["F_L_arm", "F_R_arm", "B_L_arm", "B_R_arm", "balancer", "bar_L", "bar_R"]
    .map(n => text(`../../data/robot/curiosity/col/curiosity_${n}.obj`)));
const runs = [["viper", viper, 108, "vehicle-cosim-viper.csv"], ["curiosity", curiosity, 154, "vehicle-cosim-curiosity.csv"]];
for (const [rover, meshes, messages, table] of runs) {
    const trace = await text(table);
    const r = await cosimRoverExchange(module, { rover, initLoc: [1, 0.5, 0.6], initYaw: 0.3, trace, terrainSpec, meshes });
    assert.equal(r.messages, messages, `${rover}: ${JSON.stringify(r)}`);
    assert.ok(r.pose <= 1e-14 && r.velocity === 0 && r.force === 0 && r.other <= 1e-11, `${rover}: ${JSON.stringify(r)}`);
    assert.ok(r.memoryBytes < 96 * 2 ** 20);
    // A different yaw moves the spindle locations and poses that rank 0 sends.
    const off = await cosimRoverExchange(module, { rover, initLoc: [1, 0.5, 0.6], initYaw: 0.31, trace, terrainSpec, meshes });
    assert.ok(off.other > 1e-3 && off.pose > 1e-3, JSON.stringify(off));
}
// Rejections: wrong mesh count, a bad rover name, input above the limit; the
// largest accepted input (the trace padded with blank lines) still runs.
const trace = await text("vehicle-cosim-viper.csv");
await assert.rejects(cosimRoverExchange(module, { rover: "viper", initLoc: [1, 0.5, 0.6], trace, terrainSpec, meshes: curiosity }), RangeError);
await assert.rejects(cosimRoverExchange(module, { rover: "rover", initLoc: [0, 0, 0], trace, terrainSpec, meshes: viper }));
const used = new TextEncoder().encode([trace, terrainSpec, ...viper].join("\0")).length;
const padded = trace + "\n".repeat(16 * 2 ** 20 - used);
const big = await cosimRoverExchange(module, { rover: "viper", initLoc: [1, 0.5, 0.6], initYaw: 0.3, trace: padded, terrainSpec, meshes: viper });
assert.equal(big.messages, 108);
assert.ok(big.memoryBytes < 96 * 2 ** 20, `memory ${big.memoryBytes}`);
await assert.rejects(cosimRoverExchange(module, { rover: "viper", initLoc: [1, 0.5, 0.6], trace: padded + "\n", terrainSpec, meshes: viper }), RangeError);
// The raw export with the trace, the specification and 16 MiB of NUL bytes:
// millions of empty mesh texts are refused without allocating for each one,
// and so is a nonfinite path length.
{
    const { exports: w } = await WebAssembly.instantiate(module);
    const head = new TextEncoder().encode(`${trace}\0${terrainSpec}\0`);
    const bytes = new Uint8Array(16 * 2 ** 20);
    bytes.set(head);
    const at = w.input_buffer(bytes.length) >>> 0;
    new Uint8Array(w.memory.buffer, at, bytes.length).set(bytes);
    assert.equal(w.cosim_rover_exchange(0, 1, 0.5, 0.6, 0.3, 10, 0.25, 0.2, 6, 2, 4, 1e-3), -3);
    assert.ok(w.memory.buffer.byteLength < 96 * 2 ** 20, `memory ${w.memory.buffer.byteLength}`);
}
await assert.rejects(cosimRoverExchange(module, { rover: "viper", initLoc: [1, 0.5, 0.6], trace, terrainSpec, meshes: viper, pathLength: NaN }), RangeError);

// The nodes with scripted terrain and tire ranks (createCosimRoverNode) against the C++ run of
// src/tests/rust/vehicle-cosim-rig-node.sh, cases 4 to 8, with the bounds of vehicle_cosim_rover.rs.
const scenes = {};
let rows;
for (const line of (await text("vehicle-cosim-rover-node.csv")).trim().split("\n")) {
    const [head, ...fields] = line.split(",");
    if (head === "C") rows = scenes[fields[0]] = { M: [], P: [], Q: [], S: [], R: [], F: [], D: [] };
    else rows[head].push(fields);
}
const VIPER = { pose: 1e-13, velocity: 5e-10 }, CURIOSITY = { pose: 8e-10, velocity: 1e-5 }, RIG_FORCE = 8e-4;
const filters = { dbpWindow: 0.02, slipWindow: 0.05, delay: 0.01, ramp: 0.02, compiledQuirks: true };
const slip = { kind: "slip", actuation: "SET_ANG_VEL", baseVel: 2, slip: 0.25, ...filters };
const angvel = { kind: "angvel", angVel: 3, forceRate: 400, ...filters };
const speedDriver = { mode: "speed", ramp: 0.02, speed: 1.5, steering: [0.1, 0.1, 0.1, 0.1] };
const motors = { mode: "dcMotor", steering: [0.1, 0.1, 0.1, 0.1] };
const place = { location: [1, 0.5, 0.6], yaw: 0.3, stepSize: 0.7e-3, compiledQuirks: true };
const cases = {
    4: { rover: "viper", meshes: viper, driver: { ...speedDriver, lifting: 0.05 } },
    5: { rover: "viper", meshes: viper, driver: { ...speedDriver, lifting: 0.05 }, rig: slip },
    6: { rover: "curiosity", meshes: curiosity, driver: motors },
    7: { rover: "curiosity", meshes: curiosity, driver: speedDriver, rig: angvel },
    8: { rover: "viper", meshes: viper, driver: { ...motors, lifting: 0.05 }, chassisFixed: true },
};
const recorded = k => scenes[k].M.map(r => `M,${r.join(",")}\n`).join("");
const tokens = l => l.trim().split(/\s+/);
const distance = (a, b) => Math.sqrt(a.reduce((sum, x, i) => sum + (x - b[i]) ** 2, 0));
// Each value of a printed line within `tol` plus half a unit of its last digit.
function line(got, want, tol, digit) {
    const values = tokens(got);
    assert.equal(values.length, want.length);
    values.forEach((g, i) => {
        const [x, y] = [Number(g), Number(want[i])];
        assert.ok(Math.abs(x - y) <= tol + digit * Math.max(Math.abs(x), Math.abs(y)), `${g} against ${want[i]}`);
    });
}
let memory = 0;
const largest = { viper: [0, 0], curiosity: [0, 0] };
for (const [k, options] of Object.entries(cases)) {
    const { S, R, F, D, Q: [q] } = scenes[k];
    const node = await createCosimRoverNode(module, recorded(k), { ...place, ...options });
    const bound = options.rover === "viper" ? VIPER : CURIOSITY;
    const bodies = options.rover === "viper" ? 17 : 7;
    const worst = largest[options.rover];
    assert.ok(Math.abs(node.state().spindleLoad - Number(q[1])) < 1e-11);
    let frame = 0, drawbar = 0;
    S.forEach((row, step) => {
        node.advance(1, 1e-3);
        const s = node.state(), want = row.map(Number);
        assert.equal(s.steps, step + 1);
        assert.ok(Math.abs(s.time - want[1]) < 1e-15);
        s.spindles.forEach((b, i) => {
            const w = want.slice(2 + 13 * i, 15 + 13 * i);
            worst[0] = Math.max(worst[0], distance(b.com, w.slice(0, 3)));
            worst[1] = Math.max(worst[1], distance(b.angularVelocity, w.slice(10)));
        });
        worst[0] = Math.max(worst[0], distance(s.chassisCom, want.slice(2 + 13 * s.spindles.length).slice(0, 3)));
        if (step !== 0 && step % 20 !== 19) return;
        line(node.results(R[frame].slice(4).map(Number)), R[frame], bound.pose, 1e-7);
        const lines = node.frame().split("\n").filter(l => l !== "");
        assert.equal(lines.length, bodies + 2);
        lines.forEach((l, i) => line(l, F[(bodies + 2) * frame + i].slice(1), bound.pose, 1e-5));
        frame++;
        const dbp = node.dbp();
        if (dbp !== null) line(dbp, D[drawbar++], RIG_FORCE, 1e-7);
    });
    assert.deepEqual([frame, drawbar], [R.length, D.length]);
    const e = node.errors();
    assert.ok(e.pose <= bound.pose && e.velocity <= bound.velocity && e.other <= bound.pose && e.force === 0, JSON.stringify(e));
    assert.ok(worst[0] <= bound.pose && worst[1] <= bound.velocity, `${k}: ${worst}`);
    // The trace has ended: the call is refused, and refused values keep the node.
    const before = node.frame();
    assert.throws(() => node.advance(1, 1e-3), /-3/);
    assert.throws(() => node.advance(1, NaN));
    assert.throws(() => node.setDriver({ steering: [0, 0, NaN, 0] }));
    assert.throws(() => node.setDriver({ speeds: [1] }));
    assert.throws(() => node.setDriver({ throttle: 1 }));
    assert.throws(() => node.results([0, 0, 0, Infinity]));
    assert.equal(node.frame(), before);
    memory = Math.max(memory, node.memoryBytes());
}
// Another steering angle leaves the recording.
{
    const node = await createCosimRoverNode(module, recorded(4), { ...place, ...cases[4] });
    node.setDriver({ steering: [0.1, 0.1, 0.1, 0.11] });
    node.advance(5, 1e-3);
    assert.ok(node.errors().velocity > 1e-5, JSON.stringify(node.errors()));
}
for (const bad of [{ rover: "rover" }, { meshes: curiosity }, { yaw: NaN }, { location: [0, 0] }, { stepSize: 0 }, { chassisFixed: 1 },
    { rig: { kind: "other" } }, { driver: { mode: "speed", ramp: -1 } }, { driver: { ...motors }, rig: slip }, { driver: { mode: "torque" } }]) {
    await assert.rejects(createCosimRoverNode(module, recorded(5), { ...place, ...cases[5], ...bad }), undefined, JSON.stringify(bad).slice(0, 80));
}
// The largest input, blank lines behind the trace, and one byte above it.
{
    const spare = 16 * 2 ** 20 - new TextEncoder().encode([recorded(5), ...viper].join("\0")).length;
    const node = await createCosimRoverNode(module, recorded(5) + "\n".repeat(spare), { ...place, ...cases[5] });
    node.advance(1, 1e-3);
    memory = Math.max(memory, node.memoryBytes());
    await assert.rejects(createCosimRoverNode(module, recorded(5) + "\n".repeat(spare + 1), { ...place, ...cases[5] }), RangeError);
}
assert.ok(memory < 96 * 2 ** 20, `memory ${memory}`);
const show = v => v.map(x => x.toExponential(1)).join(" m, ");
console.log(`vehicle_cosim_rover.mjs: ok; Viper ${show(largest.viper)} rad/s, Curiosity ${show(largest.curiosity)} rad/s, ${(memory / 2 ** 20).toFixed(1)} MiB`);
