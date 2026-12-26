// The physics behind the co-simulation nodes in Web Workers, one per rank, against
// the C++ run of src/tests/rust/vehicle-cosim.sh (vehicle-cosim-rigid.csv): rank 0
// computes ChVehicleCosimRigNode, rank 1 ChVehicleCosimTerrainNodeRigid from
// rigid.json, rank 2 the rigid tire node. Open loop one rank computes and the others
// replay; closed loop all three compute. Tolerances as in vehicle_cosim_rig.rs.
// Usage: node rust/tests/vehicle_cosim_rig.mjs chrono_rs.wasm
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { MessageChannel, Worker, isMainThread, parentPort, workerData } from "node:worker_threads";
import { createCosimReplay, createNetNode } from "../web/chrono.mjs";
import { NetRunner, createPortLink } from "../web/chrono-net.mjs";

const STEPS = 300, DT = 1e-3;
const here = new URL(".", import.meta.url);
// See vehicle_cosim_rig.rs: the C++ BB solve leaves 3.6e-10 m/s in the recorded speeds.
const RIG = { pose: 1e-12, velocity: 2e-9, force: 0, other: 1e-12 };
const TERRAIN = { pose: 0, velocity: 0, force: 1e-10, other: 0 };
const CLOSED = { pose: 2e-12, velocity: 2e-9, force: 1e-5, other: 2e-12 };
// vehicle_cosim_scm.rs gives the origin: Bullet returns the hit points in single precision.
const SCM = { pose: 1e-6, velocity: 1e-4, force: 0.24, other: 1e-6 };
const MIB = 1 << 20;

async function drive(cosim, runner, net) {
    const mailbox = [];
    const take = async want => {
        for (;;) {
            for (const e of runner.events.splice(0)) {
                if (e.kind === "message") mailbox.push({ from: e.from, frame: e.bytes });
            }
            const at = mailbox.findIndex(m => m.from === want.source && new DataView(m.frame.buffer).getInt32(0, true) === want.tag);
            if (at >= 0) return mailbox.splice(at, 1)[0];
            await runner.until(() => runner.events.length > 0, { timeoutMs: 60000 });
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
    for (let step = 0; step < STEPS; step++) {
        cosim.synchronize(step, step * DT);
        await phase();
        cosim.advance(DT);
    }
    await runner.barrier();
}

// Wait until each other rank has ended its exchanges, or has passed `rounds` of them, instead of for a fixed time: then
// no frame of this rank is still on its way when its ports or rings go away. -1 marks a rank that has ended.
async function settle(progress, index, rounds = Infinity) {
    Atomics.store(progress, index, -1);
    const passed = i => i === index || Atomics.load(progress, i) === -1 || Atomics.load(progress, i) >= rounds;
    // A hang guard, not a time assertion: a rank that never ends fails the run instead of stopping it.
    const guard = Date.now() + 60000;
    while (!progress.every((_, i) => passed(i))) {
        if (Date.now() > guard) throw new Error(`ranks still running: ${Array.from(progress)}`);
        await new Promise(resolve => setTimeout(resolve, 1));
    }
}

if (!isMainThread) {
    const d = workerData;
    const net = await createNetNode(d.wasm, { rank: d.rank, founders: d.ranks, keepaliveMs: 200, timeoutMs: 30000 });
    const runner = new NetRunner(net, createPortLink(d.rank, d.ports));
    const options = { tireJSON: d.tireJSON, tireOBJ: d.tireOBJ };
    if (d.rank === 0 && d.physics.rig) options.rig = { location: [1, 0, 0.425], mass: 100 };
    if (d.rank === 1 && d.physics.terrain) {
        const spec = d.physics.refuse ? d.spec.replace("\"Poisson ratio\": 0.3", "\"Poisson ratio\": 0.5") : d.spec;
        options.rigidTerrain = { spec, length: 6, width: 2, stepSize: 1e-3, compiledQuirks: true };
    }
    if (d.rank === 1 && d.physics.scm) options.scmTerrain = { spec: d.scmSpec, length: 6, width: 2, stepSize: 1e-3 };
    const cosim = await createCosimReplay(d.wasm, d.physics.scm ? d.scmTrace : d.trace, d.rank, options);
    await drive(cosim, runner, net);
    await settle(d.progress, d.ranks.indexOf(d.rank));
    runner.shutdown();
    net.close();
    const lastD = d.trace.trim().split("\n").filter(l => l.startsWith("D,")).pop().split(",").map(Number);
    const dbp = { line: cosim.dbpOutputLine(lastD[2]), early: cosim.dbpOutputLine(0), want: lastD };
    parentPort.postMessage({ rank: d.rank, errors: cosim.errors(), slip: cosim.filteredSlip(), memory: cosim.memoryBytes(), dbp });
} else {
    const wasm = readFileSync(process.argv[2]);
    const trace = readFileSync(new URL("vehicle-cosim-rigid.csv", here), "utf8");
    const tireJSON = readFileSync(new URL("../../data/vehicle/cosim/tire/RigidTire_mesh_coarse.json", here), "utf8");
    const tireOBJ = readFileSync(new URL("../../data/vehicle/cosim/tire/tire_coarse.obj", here), "utf8");
    const spec = readFileSync(new URL("../../data/vehicle/cosim/terrain/rigid.json", here), "utf8");
    const scmTrace = readFileSync(new URL("vehicle-cosim-scm.csv", here), "utf8");
    const scmSpec = readFileSync(new URL("../../data/vehicle/cosim/terrain/scm_soft.json", here), "utf8");
    const ranks = [0, 1, 2];
    const run = physics => {
        const ports = Object.fromEntries(ranks.map(r => [r, {}]));
        const transfer = Object.fromEntries(ranks.map(r => [r, []]));
        for (const a of ranks) {
            for (const b of ranks) {
                if (a < b) {
                    const { port1, port2 } = new MessageChannel();
                    ports[a][b] = port1;
                    ports[b][a] = port2;
                    transfer[a].push(port1);
                    transfer[b].push(port2);
                }
            }
        }
        const progress = new Int32Array(new SharedArrayBuffer(4 * ranks.length));
        const workers = [];
        const ended = [];
        // Set once the run starts to end its workers; each exit records whether it came after.
        let terminating = false;
        const done = Promise.all(ranks.map(rank => new Promise((resolve, reject) => {
            const worker = new Worker(new URL(import.meta.url), {
                workerData: { wasm, rank, ranks, ports: ports[rank], trace, scmTrace, tireJSON, tireOBJ, spec, scmSpec, physics, progress },
                transferList: transfer[rank],
            });
            workers.push(worker);
            ended.push(new Promise(end => worker.once("exit", code => end({ rank, code, terminated: terminating }))));
            worker.once("message", resolve);
            worker.once("error", reject);
            // A worker that ends without its result fails the run.
            worker.once("exit", code => reject(new Error(`rank ${rank} ended with code ${code}`)));
        })));
        // A failed rank ends every worker: the others would wait for its messages.
        return Object.assign(done.catch(async e => {
            terminating = true;
            await Promise.all(workers.map(w => w.terminate()));
            throw e;
        }), { ended: Promise.all(ended) });
    };
    const within = (name, e, tol) => {
        assert.ok(e.call === undefined, `${name}: call ${e.call} differs`);
        for (const k of ["pose", "velocity", "force", "other"]) assert.ok(e[k] <= tol[k], `${name} ${k}: ${e[k]} > ${tol[k]}`);
    };
    // Open loop: the rig against recorded terrain forces.
    let out = await run({ rig: true });
    within("rig", out[0].errors, RIG);
    assert.ok(out[0].errors.pose > 0 && out[0].errors.velocity > 0);
    // DBP.dat after the last step, read back against the recorded D row
    // (time, carrier speed, wheel speed, slip, filtered slip, DBP, filtered DBP).
    const { line, early, want } = out[0].dbp;
    assert.ok(/^(-?\d\.\d{7}e[+-]\d{2,3}  ){7}\n$/.test(line), JSON.stringify(line));
    assert.equal(early, null);
    assert.equal(out[1].dbp.line, null);
    line.trim().split(/\s+/).map(Number).forEach((g, k) => {
        const w = want[k === 0 ? 2 : k + 3];
        const tol = 5e-8 * Math.abs(w) + (k >= 5 ? 1e-4 : RIG.velocity);
        assert.ok(Math.abs(g - w) <= tol, `DBP.dat column ${k}: ${g} vs ${w}`);
    });
    // The replayed ranks receive the computed states and send the recorded forces.
    for (const r of [1, 2]) {
        within(`rank ${r}`, out[r].errors, RIG);
        assert.equal(out[r].errors.force, 0);
    }
    // Open loop: the terrain against recorded spindle states.
    out = await run({ terrain: true });
    within("terrain", out[1].errors, TERRAIN);
    assert.ok(out[1].errors.force > 0);
    // Closed loop.
    out = await run({ rig: true, terrain: true });
    for (const r of ranks) within(`closed rank ${r}`, out[r].errors, CLOSED);
    for (const r of ranks) assert.ok(out[r].memory < 96 * MIB, `rank ${r}: ${out[r].memory} bytes`);
    assert.ok(Math.abs(out[0].slip - 0.25) < 1e-6, `${out[0].slip}`);
    // The same over SCM terrain.
    out = await run({ rig: true, scm: true });
    for (const r of ranks) within(`SCM rank ${r}`, out[r].errors, SCM);
    for (const r of ranks) assert.ok(out[r].memory < 96 * MIB, `rank ${r}: ${out[r].memory} bytes`);

    // A rank that refuses its options fails the run with its own error, and the run ends every
    // other worker: ranks 0 and 2 wait for messages of rank 1 that never come, so they can only
    // end by the termination (not by a timeout of their own), whatever the speed of the machine.
    const refused = run({ terrain: true, refuse: true });
    await assert.rejects(refused, e => !/time/i.test(e.message));
    const exits = await refused.ended;
    for (const x of exits.filter(x => x.rank !== 1)) assert.ok(x.terminated, `rank ${x.rank} ended before the termination (code ${x.code})`);

    // Rejections leave the node as it was.
    const node = (rank, options = {}) => createCosimReplay(wasm, trace, rank, { tireJSON, tireOBJ, ...options });
    await assert.rejects(node(1, { rig: { location: [1, 0, 0.425], mass: 100 } }));
    await assert.rejects(node(0, { rig: { location: [NaN, 0, 0.425], mass: 100 } }));
    await assert.rejects(node(0, { rigidTerrain: { spec, length: 6, width: 2, stepSize: 1e-3 } }));
    await assert.rejects(node(1, { rigidTerrain: { spec: spec + " ".repeat(65536), length: 6, width: 2, stepSize: 1e-3 } }));
    await assert.rejects(node(1, { rigidTerrain: { spec: spec.replace("\"Poisson ratio\": 0.3", "\"Poisson ratio\": 0.5"), length: 6, width: 2, stepSize: 1e-3 } }));
    await assert.rejects(node(1, { rigidTerrain: { spec, length: 6, width: 2, stepSize: 0 } }));
    // The largest accepted specification: padded to 64 KiB.
    const pad = 65536 - new TextEncoder().encode(spec).length;
    const big = await node(1, { rigidTerrain: { spec: spec + " ".repeat(pad), length: 6, width: 2, stepSize: 1e-3 } });
    assert.ok(big.memoryBytes() < 96 * MIB);
    // On one instance: refused calls keep the replayed node, which then still
    // accepts the physics once, and only once.
    const { instance } = await WebAssembly.instantiate(wasm, {});
    const x = instance.exports;
    const put = text => {
        const bytes = new TextEncoder().encode(text);
        const at = x.input_buffer(bytes.length) >>> 0;
        new Uint8Array(x.memory.buffer, at, bytes.length).set(bytes);
    };
    const open = rank => {
        put(`${trace}\0${tireJSON}\0${tireOBJ}`);
        assert.ok(x.cosim_replay_open(rank, 1, 2, 0.25, 0.02, 0.05, 0.05, 0.1, 0, 6, 2, 4, 1e-3));
    };
    open(0);
    assert.ok(!x.cosim_use_rig(NaN, 0, 0.425, 100));
    assert.ok(!x.cosim_use_rig(1, 0, 0.425, Infinity));
    put(spec);
    assert.ok(!x.cosim_use_rigid_terrain(6, 2, 1e-3, false));
    assert.ok(x.cosim_use_rig(1, 0, 0.425, 100));
    assert.ok(!x.cosim_use_rig(1, 0, 0.425, 100));
    open(1);
    put(spec.replace("\"Poisson ratio\": 0.3", "\"Poisson ratio\": 0.5"));
    assert.ok(!x.cosim_use_rigid_terrain(6, 2, 1e-3, false));
    put(spec);
    assert.ok(!x.cosim_use_rigid_terrain(6, 2, -1, false));
    assert.ok(!x.cosim_use_rig(1, 0, 0.425, 100));
    assert.ok(x.cosim_use_rigid_terrain(6, 2, 1e-3, false));
    assert.ok(!x.cosim_use_rigid_terrain(6, 2, 1e-3, false));
    // The largest SCM grid, 511 x 511 nodes, and one above the 2^18 limit.
    const fine = readFileSync(new URL("../../data/vehicle/cosim/terrain/scm_soft.json", here), "utf8").replace('"Grid spacing": 0.1', '"Grid spacing": 0.01');
    open(1);
    put(fine);
    assert.ok(!x.cosim_use_scm_terrain(5.12, 5.12, 1e-3));
    assert.ok(x.cosim_use_scm_terrain(5.1, 5.1, 1e-3));
    assert.ok(x.memory.buffer.byteLength < 96 * MIB, `${x.memory.buffer.byteLength}`);
    assert.ok(!x.cosim_use_scm_terrain(5.1, 5.1, 1e-3));
    assert.equal(x.cosim_initialize(), 0);
    assert.ok(Number.isNaN(x.cosim_traffic_error(4)));
    assert.ok(x.memory.buffer.byteLength < 96 * MIB);
    console.log("vehicle_cosim_rig.mjs: open and closed loop within tolerance on three workers");
}
