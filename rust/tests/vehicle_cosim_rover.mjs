// The rover co-simulation nodes in Wasm (cosimRoverExchange): Viper and Curiosity
// with the rigid terrain and bypass tire nodes, all computed, against the traces
// of src/tests/rust/vehicle-cosim-rover.sh, as vehicle_cosim_rover.rs does natively.
// Tolerances as there: poses 1e-14, velocities and step-0 forces exact, values
// from mesh mass properties 1e-11.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { cosimRoverExchange } from "../web/chrono.mjs";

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
console.log("vehicle_cosim_rover.mjs: ok");
