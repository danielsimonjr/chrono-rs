// Replays the recorded MPI co-simulation (vehicle-cosim-rigid.csv and
// vehicle-cosim-scm.csv, vehicle-cosim-bypass.csv, src/tests/rust/vehicle-cosim.sh)
// with one Web Worker per rank: rank 0 the rig node, rank 1 the terrain node,
// rank 2 the rigid tire node (the bypass tire node in the bypass run); the other run
// (vehicle-cosim-other.csv) adds ChVehicleCosimOtherNode as rank 3. The mesh run
// (vehicle-cosim-mesh.csv) gives the rigid tire the MESH interface.
// The workers talk over the group transport of chrono-net.mjs (MessagePort and,
// where available, SharedArrayBuffer rings). Every rank's calls must equal the C++
// trace (checked in Wasm), every sent frame must equal the recorded values (checked
// here from the CSV), and the rig's filtered slip and drawbar pull must equal the
// last C++ values. Usage: node rust/tests/vehicle_cosim.mjs chrono_rs.wasm
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { MessageChannel, Worker, isMainThread, parentPort, workerData } from "node:worker_threads";
import { createCosimReplay, createDbpRig, createNetNode } from "../web/chrono.mjs";
import { NetRunner, createPortLink, createSabGroup, createSabLink, sabAvailable } from "../web/chrono-net.mjs";

const STEPS = 300, DT = 1e-3;
const here = new URL(".", import.meta.url);
const TOL = 1e-11; // the filtered drawbar pull and slip are running means of at most 50 terms

// Recorded frames of a rank: [dest, tag, payload bytes].
function recordedSends(text, rank) {
    const out = [];
    for (const line of text.split("\n")) {
        const f = line.split(",");
        if (f[0] !== "M" || Number(f[1]) !== rank || f[3] !== "0") continue;
        const values = f.slice(8).map(s => (s === "-nan" || s === "nan" ? NaN : Number(s)));
        const array = [Int32Array, Float32Array, Float64Array, Uint8Array][Number(f[6])];
        out.push([Number(f[4]), Number(f[5]), new Uint8Array(array.from(values).buffer)]);
    }
    return out;
}

async function drive(cosim, runner, net) {
    const mailbox = [];
    const sent = [];
    const take = async want => {
        for (;;) {
            for (const e of runner.events.splice(0)) {
                if (e.kind === "message") mailbox.push({ from: e.from, frame: e.bytes });
            }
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
                sent.push([op.dest, op.tag, op.frame.slice(5)]);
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
    return sent;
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
    const data = workerData;
    const net = await createNetNode(data.wasm, { rank: data.rank, founders: data.ranks, keepaliveMs: 200, timeoutMs: 20000 });
    const link = data.transport === "sab" ? createSabLink(data.group, data.rank) : createPortLink(data.rank, data.ports);
    const runner = new NetRunner(net, link);
    const cosim = await createCosimReplay(data.wasm, data.trace, data.rank, data.bypass ? { bypassTire: [37.6, 0.4699, 0.254] } : { tireJSON: data.tireJSON, tireOBJ: data.tireOBJ });
    const sent = await drive(cosim, runner, net);
    await settle(data.progress, data.ranks.indexOf(data.rank));
    runner.shutdown();
    net.close();
    parentPort.postMessage({ rank: data.rank, check: cosim.check(), sent, slip: cosim.filteredSlip(), dbp: cosim.filteredDbp(), files: data.rank === 2 && !data.bypass ? cosim.tireOutput() : null });
} else {
    const wasm = readFileSync(process.argv[2]);
    const tireJSON = readFileSync(new URL("../../data/vehicle/cosim/tire/RigidTire_mesh_coarse.json", here), "utf8");
    const tireOBJ = readFileSync(new URL("../../data/vehicle/cosim/tire/tire_coarse.obj", here), "utf8");
    const run = (trace, transport, bypass, ranks) => {
        const group = transport === "sab" ? createSabGroup(ranks) : null;
        const progress = new Int32Array(new SharedArrayBuffer(4 * ranks.length));
        const ports = Object.fromEntries(ranks.map(r => [r, {}]));
        const transfer = Object.fromEntries(ranks.map(r => [r, []]));
        if (transport === "port") {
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
        }
        return Promise.all(ranks.map(rank => new Promise((resolve, reject) => {
            const worker = new Worker(new URL(import.meta.url), {
                workerData: { wasm, rank, ranks, transport, group, ports: ports[rank], trace, tireJSON, tireOBJ, bypass, progress },
                transferList: transfer[rank],
            });
            worker.once("message", resolve);
            worker.once("error", reject);
        })));
    };
    // vehicle-cosim-mesh.csv: the rigid tire with the MESH interface, its terrain and rig ranks, in one loop of 10 steps.
    // Vertices within 2e-16 m or m/s and every other number equal, as in vehicle_cosim.rs.
    {
        const trace = readFileSync(new URL("vehicle-cosim-mesh.csv", here), "utf8");
        const cosim = await Promise.all([0, 1, 2].map(rank =>
            createCosimReplay(wasm, trace, rank, { tireJSON, tireOBJ, meshInterface: rank === 2 })));
        const mail = [[], [], []];
        const waiting = [null, null, null];
        const exchange = () => {
            const gathered = [null, null, null];
            for (let moved = true; moved;) {
                moved = false;
                cosim.forEach((node, rank) => {
                    for (;;) {
                        const op = waiting[rank] ?? node.poll();
                        waiting[rank] = op;
                        if (op === null) return;
                        if (op.kind === "send") mail[op.dest].push([rank, op.frame]);
                        else if (op.kind === "gather") {
                            gathered[rank] = op.value;
                            return;
                        } else {
                            const at = mail[rank].findIndex(([from, f]) => from === op.source && new DataView(f.buffer).getInt32(0, true) === op.tag);
                            if (at < 0) return;
                            node.deliver(...mail[rank].splice(at, 1)[0]);
                        }
                        waiting[rank] = null;
                        moved = true;
                    }
                });
                if (gathered.every(v => v !== null)) {
                    const all = gathered.slice();
                    cosim.forEach((node, rank) => { node.deliverGathered(all); waiting[rank] = gathered[rank] = null; });
                    moved = true;
                }
            }
            assert.ok(waiting.every(w => w === null) && mail.every(m => m.length === 0));
        };
        cosim.forEach(node => node.initialize());
        exchange();
        for (let step = 0; step < 10; step++) {
            cosim.forEach(node => node.synchronize(step, step * DT));
            exchange();
            cosim.forEach(node => node.advance(DT));
        }
        const errors = cosim.map(node => node.errors());
        for (const e of errors) assert.ok(e.pose === 0 && e.velocity === 0 && e.force === 0 && e.other <= 2e-16, JSON.stringify(e));
        await assert.rejects(createCosimReplay(wasm, trace, 1, { tireJSON, tireOBJ, meshInterface: true }));
        await assert.rejects(createCosimReplay(wasm, trace, 2, { bypassTire: [37.6, 0.4699, 0.254], meshInterface: true }));
        console.log(`vehicle cosim mesh interface ok: vertices ${Math.max(...errors.map(e => e.other))}`);
    }
    // Only the older C++ fixture uses the rotated clone and fixed load start.
    for (const [fixture, compiledQuirks, expected] of [
        ["vehicle-cosim-dbp.csv", true, 54],
        ["vehicle-cosim-dbp-corrected.csv", false, 32],
    ]) {
        const dbp = readFileSync(new URL(fixture, here), "utf8").trimEnd().split("\n").map(l => l.split(","));
        const num = s => ({ nan: NaN, "-nan": NaN, inf: Infinity, "-inf": -Infinity })[s] ?? Number(s);
        const same = (a, b) => (Number.isNaN(a) && Number.isNaN(b)) || a === b || Math.abs(a - b) <= TOL;
        const functions = (rig, id) => {
            const rows = dbp.filter(r => r[0] === "F" && r[1] === id);
            for (const r of rows) {
                rig.motor(num(r[2])).forEach((v, i) => assert.ok(same(v, num(r[3 + i])), `function ${id} ${r}`));
            }
            assert.equal(rows.length, 21);
        };
        const actuations = ["SET_LIN_VEL", "SET_ANG_VEL", "UNKNOWN"];
        let rigs = 0;
        for (const r of dbp.filter(r => r[0] === "S")) {
            const [id, act, base, slip, radius] = [r[1], Number(r[2]), num(r[3]), num(r[4]), num(r[5])];
            const odd = Number(id) % 2 === 1;
            const options = { actuation: actuations[act], baseVel: base, slip, ...(odd ? { delay: 0.1, ramp: 0.3 } : {}) };
            const rig = await createDbpRig(wasm, { ...options, compiledQuirks });
            assert.ok(rig.initialize(radius, 1e-3));
            const got = [rig.angVel, rig.carrierSpeed, rig.slip(rig.carrierSpeed), rig.timeDelay];
            got.forEach((v, i) => assert.ok(same(v, num(r[6 + i])), `rig ${id}: ${got} vs ${r.slice(6)}`));
            functions(rig, id);
            rigs++;
        }
        assert.equal(rigs, expected);
        for (const [k, id] of ["100", "101", "102"].slice(0, compiledQuirks ? 2 : 3).entries()) {
            const [delay, ramp] = [[0.2, 0.5], [0.05, 0.1], [0.3, 0.6]][k];
            const rig = await createDbpRig(wasm, { type: "angVel", angVel: 3, forceRate: 40, compiledQuirks, delay, ramp });
            assert.ok(rig.initialize(0.5, 1e-3));
            functions(rig, id);
            const rows = dbp.filter(r => r[0] === "G" && r[1] === id);
            assert.equal(rows.length, 1000);
            for (const r of rows) {
                const [time, lin, , slip, fslip, force, fdbp] = r.slice(3).map(num);
                const raw = rig.rawDbp(0, time);
                assert.ok(same(raw, force) && rig.advance(lin, raw), `${id} ${time}`);
                assert.ok(same(rig.slip(lin), slip) && same(rig.filteredSlip, fslip) && same(rig.filteredDbp, fdbp), `${id} ${time}`);
            }
        }
    }
    // Imposed angular speed and force rate are validated at construction.
    // A rejected command must also preserve an initialized rig in the same instance.
    {
        const raw = (await WebAssembly.instantiate(wasm, {})).instance.exports;
        const create = (angVel, forceRate, quirks) => raw.dbp_rig_new(1, 0, angVel, forceRate, 0.1, 0.1, 0.2, 0.5, quirks);
        assert.equal(create(-3, 40, false), 1);
        assert.equal(raw.dbp_rig_initialize(0.5, 1e-3), 1);
        for (const invalid of [NaN, Infinity, -Infinity]) {
            for (const [angVel, forceRate] of [[invalid, 40], [-3, invalid]]) {
                await assert.rejects(createDbpRig(wasm, { type: "angVel", angVel, forceRate }));
                for (const quirks of [false, true]) {
                    assert.equal(create(angVel, forceRate, quirks), 0);
                    assert.equal(raw.dbp_rig_value(0), -3);
                    assert.equal(raw.dbp_rig_motor(0, 1), -3);
                }
            }
        }
    }
    for (const ramp of [0.5, 2, 0]) {
        const rig = await createDbpRig(wasm, { type: "angVel", angVel: Number.MAX_VALUE, forceRate: 40, delay: 0, ramp });
        const initial = rig.angVel;
        assert.equal(rig.initialize(0.5, 1e-3), ramp === 0);
        assert.equal(rig.angVel, ramp === 0 ? Number.MAX_VALUE : initial);
    }
    for (const actuation of ["SET_ANG_VEL", "SET_LIN_VEL"]) {
        const rig = await createDbpRig(wasm, { actuation, baseVel: -2, slip: -0.2 });
        for (const radius of [-1, 0, NaN, Infinity]) assert.equal(rig.initialize(radius, 1e-3), false);
        assert.ok(rig.initialize(0.5, 1e-3));
        const speed = rig.angVel;
        assert.ok(Number.isFinite(speed));
        assert.equal(rig.initialize(0, 1e-3), false);
        assert.equal(rig.angVel, speed);
        const huge = await createDbpRig(wasm, { actuation, baseVel: Number.MAX_VALUE, slip: 0.25 });
        assert.equal(huge.initialize(0.5, 1e-3), false);
    }
    for (const baseVel of [0, 2]) {
        const linear = await createDbpRig(wasm, { actuation: "SET_LIN_VEL", baseVel, slip: 1 });
        assert.equal(linear.initialize(0.5, 1e-3), false);
        const angular = await createDbpRig(wasm, { actuation: "SET_ANG_VEL", baseVel, slip: 1 });
        assert.ok(angular.initialize(0.5, 1e-3));
        assert.equal(angular.carrierSpeed, 0);
        assert.equal(angular.slip(0), baseVel === 0 ? 0 : 1);
    }
    // A window of 10^9 steps would need 8 GB of samples: refused, not a trap.
    const long = await createDbpRig(wasm, { baseVel: 2, slip: 0.25, dbpWindow: 1e6 });
    assert.equal(long.initialize(0.5, 1e-3), false);
    assert.ok(Number.isNaN(long.angVel) || long.angVel === 0);
    console.log("vehicle cosim dbp rigs ok");
    // The terrain rank refuses the MESH interface and then every later call, instead of trapping.
    const frame = (tag, datatype, values) => {
        const payload = new Uint8Array(values.buffer);
        const f = new Uint8Array(5 + payload.length);
        new DataView(f.buffer).setInt32(0, tag, true);
        f[4] = datatype;
        f.set(payload, 5);
        return f;
    };
    const terrain = await createCosimReplay(wasm, readFileSync(new URL("vehicle-cosim-bypass.csv", here), "utf8"), 1, { bypassTire: [37.6, 0.4699, 0.254] });
    terrain.initialize();
    assert.equal(terrain.poll().kind, "gather");
    terrain.deliverGathered([0, 2, 3]);
    while (terrain.poll()?.kind === "send");
    terrain.deliver(0, frame(0, 0, new Int32Array([1])));
    terrain.poll();
    terrain.deliver(0, frame(0, 2, new Float64Array([0, 0, 0.5])));
    terrain.poll();
    assert.throws(() => terrain.deliver(2, frame(0, 3, new Uint8Array([1]))), e => e.code === -3);
    assert.equal(terrain.poll(), null);
    assert.throws(() => terrain.synchronize(1, 1e-3), e => e.code === -4);
    assert.throws(() => terrain.deliver(2, frame(1, 2, new Float64Array(13))), e => e.code === -4);
    // An MBS node with a 1e-12 s integration step refuses a 1 s advance (10^12 substeps).
    const tiny = await createCosimReplay(wasm, readFileSync(new URL("vehicle-cosim-bypass.csv", here), "utf8"), 0, { bypassTire: [37.6, 0.4699, 0.254], stepSize: 1e-12 });
    assert.throws(() => tiny.advance(1), e => e.code === -3);
    // OutputData belongs to a rigid tire: not to a bypass tire or another rank.
    assert.throws(() => tiny.tireOutput());
    const bypassed = await createCosimReplay(wasm, readFileSync(new URL("vehicle-cosim-bypass.csv", here), "utf8"), 2, { bypassTire: [37.6, 0.4699, 0.254] });
    assert.throws(() => bypassed.tireOutput());
    // A trace naming rank 4e9 is refused before the list of ranks is sized.
    await assert.rejects(createCosimReplay(wasm, "M,4000000000,0,2,-1,-1,0,1,2,2", 0, { bypassTire: [37.6, 0.4699, 0.254] }), RangeError);

    const tireFiles = readFileSync(new URL("vehicle-cosim-tire-output.csv", here), "utf8").trimEnd().split("\n");
    const transports = sabAvailable() ? ["port", "sab"] : ["port"];
    let largest = 0;
    for (const name of ["rigid", "scm", "bypass", "other"]) {
        const trace = readFileSync(new URL(`vehicle-cosim-${name}.csv`, here), "utf8");
        const last = trace.split("\n").filter(l => l.startsWith("D,")).at(-1).split(",").map(Number);
        for (const transport of transports) {
            const results = await run(trace, transport, name === "bypass", name === "other" ? [0, 1, 2, 3] : [0, 1, 2]);
            if (name === "rigid") {
                // The files that the compiled tire node wrote after the last step, character for character.
                const lines = (kind, separator, end) => tireFiles.filter(l => l.startsWith(kind)).map(l => l.slice(2).split(",").join(separator) + end).join("");
                assert.deepEqual(results[2].files, { results: lines("E,", "  ", "\n"), meshInfo: lines("I,", " ", " \n"), meshState: lines("V,", " ", " \n"), terrainForce: lines("L,", " ", " \n") });
            }
            for (const r of results) {
                const calls = trace.split("\n").filter(l => l.startsWith(`M,${r.rank},`)).length;
                assert.equal(r.check, calls, `${name} ${transport} rank ${r.rank}: first differing call ${-r.check - 1}`);
                const want = recordedSends(trace, r.rank);
                assert.equal(r.sent.length, want.length, `${name} rank ${r.rank}`);
                r.sent.forEach(([dest, tag, bytes], k) => {
                    assert.deepEqual([dest, tag, Array.from(bytes)], [want[k][0], want[k][1], Array.from(want[k][2])], `${name} rank ${r.rank} send ${k}`);
                });
            }
            const mbs = results[0];
            largest = Math.max(largest, Math.abs(mbs.slip - last[7]), Math.abs(mbs.dbp - last[9]));
            assert.ok(Math.abs(mbs.slip - last[7]) <= TOL && Math.abs(mbs.dbp - last[9]) <= TOL, `${name}: ${mbs.slip} ${mbs.dbp} vs ${last[7]} ${last[9]}`);
            assert.ok(Number.isNaN(results[1].slip) && Number.isNaN(results[2].dbp));
        }
        const calls = trace.split("\n").filter(l => l.startsWith("M,")).length;
        console.log(`vehicle cosim ${name} ok ${transports.join("+")}: ${calls} MPI calls byte-exact`);
    }
    console.log(`largest filtered slip or DBP error ${largest}`);
}
