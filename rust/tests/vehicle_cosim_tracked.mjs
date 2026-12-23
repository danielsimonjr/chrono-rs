// ChVehicleCosimTrackedVehicleNode through Wasm (replayTrackedVehicle) against the compiled
// run of src/tests/rust/vehicle-cosim-tracked.sh, with the tolerance of
// vehicle_cosim_tracked.rs, then the limits and rejections of the export; then
// both ranks in two Web Workers (createCosimTrackedRank) over MessagePorts.
// Usage: node rust/tests/vehicle_cosim_tracked.mjs WASM
import assert from "node:assert/strict";
import { readFileSync, readdirSync } from "node:fs";
import { MessageChannel, Worker, isMainThread, parentPort, workerData } from "node:worker_threads";
import { createCosimTrackedRank, createNetNode, replayTrackedVehicle } from "../web/chrono.mjs";
import { NetRunner, createPortLink } from "../web/chrono-net.mjs";

// One rank in a Web Worker: initialization and step 0 over the net link; rank 0 then refuses to advance.
if (!isMainThread) {
    const { wasm, rank, trace, vehicle, files, ports } = workerData;
    const net = await createNetNode(wasm, { rank, founders: [0, 1], keepaliveMs: 200, timeoutMs: 20000 });
    const runner = new NetRunner(net, createPortLink(rank, ports));
    const cosim = await createCosimTrackedRank(wasm, trace, rank, vehicle, files, { location: [-5, 0, 0.5] });
    const mailbox = [];
    const take = async want => {
        for (;;) {
            for (const e of runner.events.splice(0)) if (e.kind === "message") mailbox.push({ from: e.from, frame: e.bytes });
            const at = mailbox.findIndex(m => m.from === want.source && new DataView(m.frame.buffer).getInt32(0, true) === want.tag);
            if (at >= 0) return mailbox.splice(at, 1)[0];
            await runner.until(() => runner.events.length > 0, { timeoutMs: 30000 });
        }
    };
    const phase = async () => {
        for (let op = cosim.poll(); op !== null; op = cosim.poll()) {
            if (op.kind === "send") {
                net.send(op.dest, op.frame);
                runner.flush();
            } else if (op.kind === "gather") {
                const round = await runner.allGather(new Uint8Array(new Int32Array([op.value]).buffer));
                cosim.deliverGathered(round.packets.map(p => new DataView(p.bytes.buffer).getInt32(0, true)));
            } else {
                const m = await take(op);
                cosim.deliver(m.from, m.frame);
            }
        }
    };
    cosim.initialize();
    await phase();
    cosim.synchronize(0, 0);
    await phase();
    let refused = null;
    try {
        cosim.advance(1e-3);
    } catch (e) {
        refused = e.code;
    }
    await runner.barrier();
    runner.shutdown();
    net.close();
    parentPort.postMessage({ rank, check: cosim.check(), errors: cosim.errorsSoFar(), refused, memory: cosim.memoryBytes() });
    process.exit(0);
}

const wasm = readFileSync(process.argv[2]);
const trace = readFileSync(new URL("vehicle-cosim-tracked.csv", import.meta.url), "utf8");
// Declared before comparing; see vehicle_cosim_tracked.rs.
const POSE = 1e-12;
const MIB = 1 << 20;
const root = new URL("../../data/vehicle/", import.meta.url);
// Every JSON file of the M113, by its name relative to the vehicle data directory.
const files = {};
for (const name of readdirSync(new URL("M113/", root), { recursive: true })) {
    if (name.endsWith(".json")) files[`M113/${name}`] = readFileSync(new URL(`M113/${name}`, root), "utf8");
}
const vehicle = files["M113/vehicle/M113_Vehicle_SinglePin.json"];
const options = { location: [-5, 0, 0.5], stepSize: 1e-3, steps: 3 };

// Initialization and step 0, then the refused step.
const run = await replayTrackedVehicle(wasm, trace, vehicle, files, options);
assert.deepEqual(run.calls, [18, 18]);
assert.equal(run.stopped, true);
const errors = Object.values(run.error);
assert.ok(errors.every(e => e >= 0 && e <= POSE), JSON.stringify(run.error));
assert.deepEqual(run.shoes, [63, 64]);
assert.equal(run.shoeMass, 18.02);
assert.equal(run.addendumRadius, 0.2605);

// The replay can fail: a vehicle 1 mm off.
const off = await replayTrackedVehicle(wasm, trace, vehicle, files, { ...options, location: [-5.001, 0, 0.5] });
assert.ok(off.error.other > 9e-4);
// A yaw turns the shoes.
const turned = await replayTrackedVehicle(wasm, trace, vehicle, files, { ...options, yaw: 1e-3 });
assert.ok(turned.error.other > 1e-6);
// Initialization alone, without a step to refuse.
const init = await replayTrackedVehicle(wasm, trace, vehicle, files, { ...options, steps: 0 });
assert.equal(init.stopped, false);
assert.ok(init.calls[0] < 18 && Object.values(init.error).every(e => e >= 0 && e <= POSE));

// Rejections.
const refused = async (...args) => assert.rejects(replayTrackedVehicle(wasm, ...args));
await refused(trace, vehicle, {}, options);
await refused("M,0,0", vehicle, files, options);
await refused(trace, files["M113/vehicle/M113_Vehicle_BandBushing.json"], files, options);
await refused(trace, vehicle, files, { ...options, stepSize: 0 });
await refused(trace, vehicle, files, { ...options, location: [NaN, 0, 0] });
await refused(trace, vehicle, { ...files, "a\0b": "x" }, options);
// A NUL inside a text would split it into further names and texts.
await refused(trace, vehicle, { ...files, pad: "x\0y\0z" }, options);

// The largest accepted input (8 MiB, padded with an unused file) within 96 MiB; one byte
// more is refused before parsing.
const size = f => [trace, vehicle, ...Object.entries(f).flat()].join("\0").length;
const base = size({ ...files, pad: "x" });
const padded = { ...files, pad: "x".repeat(8 * MIB - base + 1) };
assert.equal(size(padded), 8 * MIB);
const top = await replayTrackedVehicle(wasm, trace, vehicle, padded, options);
assert.deepEqual(top.calls, [18, 18]);
assert.ok(top.memoryBytes < 96 * MIB, `${top.memoryBytes} bytes`);
await refused(trace, vehicle, { ...padded, pad: padded.pad + "x" }, options);
// The same limits for a Worker rank: 8 MiB accepted within 96 MiB, one byte more refused.
const rank0 = await createCosimTrackedRank(wasm, trace, 0, vehicle, padded, { location: [-5, 0, 0.5] });
assert.ok(rank0.memoryBytes() < 96 * MIB, `${rank0.memoryBytes()} bytes`);
await assert.rejects(createCosimTrackedRank(wasm, trace, 0, vehicle, { ...padded, pad: padded.pad + "x" }));
// Both ranks in Web Workers: each makes 18 calls, within the tolerance of the recorded ones (check() counts the exact
// matches, -(1 + k) at the first value that differs in the last bits or at the end of the shorter run); rank 0
// refuses the step after them (code -3, CosimError::Invalid, as the vehicle cannot step).
const { port1, port2 } = new MessageChannel();
const ranks = await Promise.all([0, 1].map(rank => new Promise((resolve, reject) => {
    const ports = { [1 - rank]: rank === 0 ? port1 : port2 };
    const worker = new Worker(new URL(import.meta.url), { workerData: { wasm, rank, trace, vehicle, files, ports }, transferList: [ports[1 - rank]] });
    worker.once("message", resolve);
    worker.once("error", reject);
})));
for (const r of ranks) {
    assert.ok(r.check < 0 && -1 - r.check <= 18, `rank ${r.rank}: ${r.check}`);
    assert.equal(r.errors.call, undefined, JSON.stringify(r.errors));
    assert.ok(Object.values(r.errors).every(e => e >= 0 && e <= POSE), JSON.stringify(r.errors));
    assert.equal(r.refused, r.rank === 0 ? -3 : null);
    assert.ok(r.memory < 96 * MIB);
}
// A third rank, a malformed trace or a moved vehicle's mismatching calls.
await assert.rejects(createCosimTrackedRank(wasm, trace, 2, vehicle, files));
await assert.rejects(createCosimTrackedRank(wasm, "M,0,0", 0, vehicle, files));
await assert.rejects(createCosimTrackedRank(wasm, trace, 0, vehicle, files, { stepSize: NaN }));
console.log(`vehicle_cosim_tracked.mjs: initialization and step 0 within ${Math.max(...errors).toExponential(2)}; ${(top.memoryBytes / MIB).toFixed(0)} MiB at the largest input`);
