// createSynManager over NetRunner against the compiled SynChronoManager of three ranks (synchrono-exchange.csv, see
// rust/tests/synchrono_exchange.rs for the rows): keys, zombies, heartbeats, every message of every agent and the record
// of the MPI calls with the bytes and lengths of each packet, exact.
// Also updateFromVehicle of createSynAgent (1e-12 relative to the largest number of the row), printStepStatistics and
// the SynChrono data path. The nodes run in one process over MessagePorts.
// Usage: node rust/tests/synchrono_exchange.mjs path/to/chrono_rs.wasm
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { MessageChannel } from "node:worker_threads";
import { createDataPaths, createNetNode, createSynAgent, createSynManager, createSynMessages } from "../web/chrono.mjs";
import { NetRunner, createPortLink } from "../web/chrono-net.mjs";

const TOLERANCE = 1e-12;
const wasm = readFileSync(process.argv[2]);
const read = (name) => readFileSync(new URL(name, import.meta.url), "utf8").trimEnd().split("\n");
const rows = read("synchrono-exchange.csv").map(line => line.split(",").map(Number)).map(([rank, kind, ...v]) => [rank, kind, v]);
const text = (kind) => read("synchrono-exchange.txt").map(line => line.split("\t")).filter(v => v[0] === kind).map(v => v.slice(1));

const pose = (s) => ({ pos: [3 * s - 1, 0.5 * s * s, 1.25 + 0.1 * s], rot: [0.5, 0.5, -0.5, 0.5] });
const messages = await createSynMessages(wasm);
const files = {
    wheeled: { json: "", chassis_vis_file: "hmmwv/hmmwv_chassis.obj", wheel_vis_file: "hmmwv/hmmwv_rim.obj", tire_vis_file: "hmmwv/hmmwv_tire_left.obj" },
    tracked: {
        json: "", chassis_vis_file: "M113/meshes/Chassis.obj", track_shoe_vis_file: "M113/meshes/TrackShoeBand.obj",
        left_sprocket_vis_file: "M113/meshes/SprocketBand_L.obj", right_sprocket_vis_file: "M113/meshes/SprocketBand_R.obj",
        left_idler_vis_file: "M113/meshes/Idler_L.obj", right_idler_vis_file: "M113/meshes/Idler_R.obj",
        left_road_wheel_vis_file: "M113/meshes/Roller_L.obj", right_road_wheel_vis_file: "M113/meshes/Roller_R.obj",
    },
    copter: { chassis_vis_file: "robot/copters/hexi_body.obj", propeller_vis_file: "robot/copters/prop.obj" },
};
const description = (kind, source, parts) => [
    { source, type: "wheeled_description", ...files.wheeled, num_wheels: parts },
    { source, type: "tracked_description", ...files.tracked, num_track_shoes: 4, num_sprockets: 2, num_idlers: 2, num_road_wheels: 4 },
    { source, type: "copter_description", ...files.copter, num_props: parts },
][kind];
const zero = { pos_dt: [0, 0, 0], rot_dt: [0, 0, 0, 0], pos_dt2: [0, 0, 0], rot_dt2: [0, 0, 0, 0] };
const full = (s) => ({ ...pose(s), ...zero });
const state = (kind, source, time) => [
    { source, type: "wheeled_state", time, chassis: full(time), wheels: [full(time + 1), full(time + 2)] },
    { source, type: "tracked_state", time, chassis: full(time), track_shoes: [full(time + 1)], sprockets: [full(time + 2)], idlers: [], road_wheels: [full(time + 3)] },
    { source, type: "copter_state", time, chassis: full(time), propellers: [full(time + 1)] },
][kind];

async function group(count) {
    const ports = Array.from({ length: count }, () => ({}));
    for (let a = 0; a < count; a++) for (let b = a + 1; b < count; b++) ({ port1: ports[a][b], port2: ports[b][a] } = new MessageChannel());
    const founders = ports.map((_, rank) => rank);
    return Promise.all(founders.map(async rank => new NetRunner(await createNetNode(wasm, { rank, founders }), createPortLink(rank, ports[rank]))));
}

// The MPI calls that SynMPICommunicator makes for the packets of a runner. The constructor of SynFlatBuffersManager
// finishes an empty buffer (SynFlatBuffersManager.cpp:31), which stays behind the first packet of a node.
const nothing = messages.encode([]);
const recorded = (runner, rank, calls) => ({
    node: runner.node,
    async allGather(bytes, options) {
        const behind = calls.length === 6 ? nothing : [];
        const sent = Uint8Array.from([...bytes, ...behind]);
        new DataView(sent.buffer).setUint32(0, sent.length - 4, true);
        const hash = sent.reduce((h, b) => Math.imul(h ^ b, 16777619) >>> 0, 2166136261);
        const own = sent.length;
        const result = await runner.allGather(bytes, options);
        const lengths = [0, 1, 2].map(r => r === rank ? own : result.packets.find(p => p.rank === r).bytes.length + behind.length);
        calls.push([4, own, 1, 1, 1, 1, 0], [5, hash, own, 2, ...lengths, 0, lengths[0], lengths[0] + lengths[1], 2, 0]);
        return result;
    },
});

let arrivals = 0;
async function node(runner, rank, compiledQuirks) {
    const out = [];
    // SynCommunicator::Barrier: no node passes before the last one arrives.
    await new Promise(resolve => setTimeout(resolve, 20 * rank));
    arrivals++;
    await runner.barrier();
    out.push([rank, 9, [runner.node.rank, runner.node.members().length]], [rank, 10, [arrivals]]);
    await runner.barrier();
    const manager = await createSynManager(wasm, { nodeId: rank, numNodes: 3, compiledQuirks });
    const alone = await manager.initialize();
    assert.equal(await manager.synchronize(0), false);
    out.push([rank, 8, [Number(alone), Number(manager.isOk)]]);
    const kinds = [[0], [1, 2], [2]][rank];
    const logs = [];
    let step = 0;
    for (const kind of kinds) {
        const agent = manager.addAgent(description(kind, [-1, -1], 4));
        out.push([rank, 1, [1, ...agent.key]]);
        const log = { rows: [], processed: 0 };
        agent.setProcessMessageCallback(m => {
            log.processed++;
            const described = m.type.endsWith("description");
            log.rows.push([rank, 5, [step, agent.key[1], ...m.source, described ? -1 : m.time, messages.messageType(m)]]);
        });
        logs.push({ agent, kind, log });
    }
    const count = () => manager.zombies.length;
    if (rank === 2) out.push([rank, 11, [Number(manager.addZombie(description(0, [0, 1], 6)))]]);
    // The constructor of SynMPICommunicator, its barrier, and the two barriers above.
    const calls = [[0, 0], [1, 0], [2, 0], [3, 0], [3, 0], [3, 0]];
    assert.equal(manager.setCommunicator(recorded(runner, rank, calls)), true);
    const before = manager.info.communicatorInitialized;
    const result = await manager.initialize();
    out.push([rank, 12, [Number(before), Number(manager.info.communicatorInitialized)]]);
    out.push([rank, 2, [Number(result), count(), manager.agents.length]]);
    for (const z of manager.zombies) out.push([rank, 3, [...z.key, z.bodies.length]]);
    assert.deepEqual(manager.info.zombies, manager.zombies.map(z => z.key));
    out.push([rank, 7, [0, Number(manager.addAgent(description(0, [-1, -1], 4)) !== null)]]);
    out.push([rank, 7, [1, Number(manager.addZombie(description(0, [8, 8], 4)))]]);
    out.push([rank, 7, [2, Number(manager.setCommunicator(runner))]]);
    let updates = 0;
    const row = (t) => out.push([rank, 4, [t, updates, Number(manager.isOk), manager.info.nextSync, count(), logs[0].log.processed]]);
    const synchronize = async (t) => {
        step++;
        for (const { log } of logs) log.processed = 0;
        const due = t >= manager.info.nextSync;
        if (due) {
            updates++;
            for (const { agent, kind } of logs) {
                const sent = state(kind, [-1, -1], 0.5 * updates);
                // SynTrackedVehicleStateMessage::SetState assigns `time = time`.
                if (compiledQuirks && kind === 1) sent.time = 0;
                agent.setState(sent);
            }
        }
        assert.equal(await manager.synchronize(t), due);
        for (const { log } of logs) out.push(...log.rows.splice(0));
        row(t);
    };
    for (const t of [0, 0.005, 0.01]) await synchronize(t);
    assert.equal(manager.heartbeat, 0.01);
    manager.setHeartbeat(0.02);
    if (rank === 1) manager.addIncomingMessages([state(0, [0, 1], 77), state(2, [9, 9], 78), { type: "simulation", quit: false }]);
    for (const t of [0.05, 0.051, 0.06]) await synchronize(t);
    if (rank === 2) {
        await manager.quitSimulation();
        await manager.quitSimulation();
        logs[0].log.processed = 0;
        row(-1);
    } else {
        await synchronize(0.08);
    }
    const info = manager.info;
    assert.equal(info.skipped, rank === 1 ? 2 : 0);
    assert.ok(info.last[2] > 0 && info.total[2] >= info.last[2] && info.initialized);
    // Without the quirks the tracked state holds its time, which makes the packet of node 1 longer.
    if (compiledQuirks) out.push(...[...calls, [6]].map(c => [rank, 13, c]));
    assert.match(manager.printStepStatistics(), /^ Timers \(ms \[s\]\):\n {3}Agent update: {4}.*\n.*\n.*\n {3}Msg\. processing: .*\]\n$/);
    return out;
}

// The rows of the reference in the form of node(), as `expected` of the Rust test. RegisterZombie (row 6) has no
// callback in JavaScript: the zombies of an SCM agent show it below.
function expected(rank, compiledQuirks) {
    const out = [];
    let removed = 0;
    for (const [r, kind, values] of rows) {
        if (r !== rank || kind >= 20 || kind === 6 || (kind === 13 && !compiledQuirks)) continue;
        const v = kind === 2 ? values.slice(0, 3) : [...values];
        if (!compiledQuirks && kind === 5 && v[5] === 2 && out.some(([, k, w]) => k === 5 && w.join() === v.join())) {
            if (v[1] === 1) removed++;
            continue;
        }
        if (kind === 4 && v[0] === 0) v[5] -= removed;
        out.push([r, kind, v]);
    }
    for (const [, kind, v] of out) {
        if (!compiledQuirks && kind === 5 && v[5] === 1 && v[2] === 1 && v[3] === 1) {
            assert.equal(v[4], 0);
            v[4] = out.find(([, k, w]) => k === 5 && w[0] === v[0] && w[1] === v[1] && w[2] === 1 && w[3] === 2 && w[5] === 1)[2][4];
        }
    }
    return out.sort((a, b) => a[1] - b[1]);
}

for (const compiledQuirks of [true, false]) {
    arrivals = 0;
    const runners = await group(3);
    const got = await Promise.all(runners.map((runner, rank) => node(runner, rank, compiledQuirks)));
    for (const [rank, list] of got.entries()) {
        assert.deepEqual(list.sort((a, b) => a[1] - b[1]), expected(rank, compiledQuirks), `rank ${rank}, quirks ${compiledQuirks}`);
        assert.ok(list.length > 30);
    }
    for (const runner of runners) runner.shutdown();
}

// An SCM agent registers the zombies of the others; a refused call and a failed exchange keep the manager.
{
    const encode = (m) => messages.encode([{ destination: [-1, -1], ...m }]);
    let packets = [];
    let calls = 0;
    const fake = {
        node: { rank: 0 },
        initialize() { calls++; },
        async allGather(bytes) { return { packets: [{ rank: 0, bytes }, ...packets.map((bytes, k) => ({ rank: k + 1, bytes }))] }; },
    };
    const manager = await createSynManager(wasm, { nodeId: 0, numNodes: 2, communicator: fake });
    const scm = manager.addAgent("scm");
    // Its description is an SCM message without nodes.
    const [own, ...more] = scm.gatherDescriptionMessages();
    assert.deepEqual([scm.key, own.type, own.nodes, more, manager.agents.length], [[0, 1], "scm", [], [], 1]);
    // RegisterZombie takes a zombie only with a terrain, so it comes first.
    scm.setTerrain([]);
    packets = [new Uint8Array([1, 2, 3])];
    await assert.rejects(manager.initialize(), RangeError);
    assert.deepEqual([calls, manager.info.initialized, manager.zombies.length], [1, false, 0]);
    packets = [encode(description(2, [1, 1], 4))];
    assert.equal(await manager.initialize(), true);
    assert.deepEqual([manager.zombies.map(z => z.key), scm.zombies], [[[1, 1]], [[1, 1]]]);
    // The terrain of another node reaches the agent, and each change goes once.
    packets = [encode({ source: [1, 1], type: "scm", time: 0, nodes: [[2, -3, 0.5]] })];
    const waiting = manager.synchronize(0);
    const second = manager.synchronize(0);
    assert.throws(() => manager.setHeartbeat(1), /exchange is running/);
    await assert.rejects(second, /exchange is running/);
    assert.equal(await waiting, true);
    assert.deepEqual(scm.terrain, [[2, -3, 0.5]]);
    const kept = manager.info;
    packets = [new Uint8Array(4 * 1024 * 1024)];
    await assert.rejects(manager.synchronize(1), /4 MiB/);
    packets = [encode(description(2, [1, 1], 4)).slice(0, -1)];
    await assert.rejects(manager.synchronize(1), RangeError);
    fake.allGather = async () => { throw new Error("net: timeout"); };
    await assert.rejects(manager.synchronize(1), /timeout/);
    assert.deepEqual([manager.info.nextSync, manager.info.zombies, manager.info.isOk], [kept.nextSync, kept.zombies, true]);
    for (const bad of [() => manager.setHeartbeat(-1), () => manager.setHeartbeat(NaN), () => manager.addIncomingMessages([{ type: "none" }]),
        () => manager.setCommunicator({}), () => scm.setState(state(0, [-1, -1], 0))]) assert.throws(bad, RangeError);
    await assert.rejects(manager.synchronize(NaN), RangeError);
    assert.deepEqual(manager.info, kept);
}
for (const bad of [{}, { nodeId: -1, numNodes: 1 }, { nodeId: 0, numNodes: 0 }, { nodeId: 0, numNodes: 257 }, { nodeId: 0.5, numNodes: 1 }])
    await assert.rejects(createSynManager(wasm, bad), RangeError);

// The largest manager: SCM agents fill the 36 MiB of its agents (an agent counts as full from the start), the zombies
// take their budget and the exchange its 4 MiB. The instance stays below 96 MiB.
{
    const { instance } = await WebAssembly.instantiate(wasm);
    const w = instance.exports;
    const put = b => {
        const at = w.input_buffer(b.length) >>> 0;
        new Uint8Array(w.memory.buffer, at, b.length).set(b);
    };
    const json = v => put(new TextEncoder().encode(JSON.stringify(v)));
    const call = (op, v) => { json(v ?? null); return w.syn_manager_call(op); };
    const last = n => JSON.parse(new TextDecoder().decode(new Uint8Array(w.memory.buffer, w.syn_bytes() >>> 0, n)));
    assert.equal(w.syn_manager_open(0, 3, false), 1);
    assert.equal(last(call(4)), true);
    let count = 0;
    while (call(1, "scm") >= 0) count++;
    assert.equal(count, 12);
    const nodes = Array.from({ length: 32768 }, (_, i) => [i % 181, Math.floor(i / 181), 0.5 + i]);
    const each = (op, v) => { for (let k = 0; k < count; k++) assert.ok(call(8, [k, op, v]) >= 0); };
    each(9, nodes);
    const fill = () => { each(4, nodes); each(2, null); };
    fill();
    assert.equal(call(1, "scm"), -1);
    // A zombie of the C++ factory for a terrain, then copters up to the budget of the set.
    const whole = m => ({ destination: [-1, -1], ...m });
    assert.equal(last(call(2, whole({ source: [1, 1], type: "scm", time: 0, nodes: [] }))), true);
    let zombies = 1;
    while (call(2, whole(description(2, [2, zombies], 1000))) >= 0) zombies++;
    assert.ok(zombies > 10 && zombies < 100);
    const deliver = (kind, packets) => {
        const all = new Uint8Array(packets.reduce((n, p) => n + 4 + p.length, 0));
        let at = 0;
        for (const p of packets) {
            new DataView(all.buffer).setUint32(at, p.length, true);
            all.set(p, at + 4);
            at += 4 + p.length;
        }
        put(all);
        return w.syn_manager_deliver(kind);
    };
    // The messages of 12 full agents pass the 2 MiB of a node. A state packet forgets the changes that it gathered.
    assert.deepEqual([w.syn_manager_packet(0), w.syn_manager_packet(1)], [-1, -1]);
    each(2, null);
    assert.ok(w.syn_manager_packet(0) >= 0);
    assert.equal(deliver(1, []), -1);
    assert.equal(deliver(0, []), zombies);
    assert.equal(deliver(0, []), -1);
    const encoded = n => messages.encode([whole({ source: [1, 1], type: "scm", time: 0, nodes: Array.from({ length: n }, (_, i) => [i % 512, i >> 9, i + 0.25]) })]);
    const packet = encoded(130000);
    assert.ok(packet.length > 1.9 * 2 ** 20);
    for (let round = 0; round < 2; round++) {
        assert.ok(w.syn_manager_packet(1) >= 0);
        fill();
        assert.equal(deliver(1, [packet, packet]), zombies);
        assert.deepEqual([0, 1, 2].map(k => last(call(11, k))?.nodes.length), [130000, 130000, undefined]);
        assert.ok(call(7) > 0 && call(11, -1) === -1);
        assert.equal(w.syn_manager_packet(1), -1);
        each(2, null);
    }
    const size = w.memory.buffer.byteLength / 2 ** 20;
    console.log(`largest manager: ${count} agents, ${zombies} zombies, memory ${size.toFixed(1)} MiB`);
    assert.ok(size < 96, `${size} MiB`);
}

// Repeated Initialize without a Synchronize keeps its messages up to the 4 MiB of an exchange, also with the quirk,
// which hands the earlier ones over again each time.
for (const quirks of [false, true]) {
    const { instance: { exports: w } } = await WebAssembly.instantiate(wasm);
    const put = b => {
        const at = w.input_buffer(b.length) >>> 0;
        new Uint8Array(w.memory.buffer, at, b.length).set(b);
    };
    const call = (op, v) => { put(new TextEncoder().encode(JSON.stringify(v))); return w.syn_manager_call(op); };
    assert.equal(w.syn_manager_open(0, 2, quirks), 1);
    assert.ok(call(1, { destination: [-1, -1], ...description(2, [-1, -1], 4) }) > 0 && w.syn_manager_call(4) > 0);
    const nodes = Array.from({ length: 60000 }, (_, i) => [i % 512, i >> 9, i + 0.25]);
    const packet = messages.encode([{ destination: [-1, -1], source: [1, 1], type: "scm", time: 0, nodes }]);
    const framed = new Uint8Array(4 + packet.length);
    new DataView(framed.buffer).setUint32(0, packet.length, true);
    framed.set(packet, 4);
    const exchange = kind => {
        assert.ok(w.syn_manager_packet(kind) >= 0);
        put(framed);
        return w.syn_manager_deliver(kind);
    };
    let taken = 0;
    while (taken < 100 && exchange(0) >= 0) taken++;
    assert.equal(taken, quirks ? 2 : 4, `${packet.length}`);
    assert.ok(w.memory.buffer.byteLength < 96 * 2 ** 20);
    // The next exchange delivers what waits and makes room.
    assert.equal(exchange(1), 1);
    assert.equal(exchange(0), 1);
}

// SynWheeledVehicleAgent::Update.
let worst = 0;
let poses = 0;
for (const [, , v] of rows.filter(r => r[1] === 20)) {
    const wheels = rows.filter(([, kind, w]) => kind === 21 && w[0] === v[0]).map(r => r[2]);
    const agent = await createSynAgent(wasm, description(0, [-1, -1], wheels.length));
    agent.updateFromVehicle({ time: v[1], chassis: v.slice(3, 22), wheels: wheels.map(w => ({ spindle: w.slice(3, 22), offset: w[2] })) });
    const [got] = agent.gatherMessages();
    assert.deepEqual([got.type, got.time, got.wheels.length], ["wheeled_state", v[1], v[2]]);
    for (const [p, want] of [[got.chassis, v.slice(22)], ...got.wheels.map((p, k) => [p, wheels[k].slice(22)])]) {
        const values = [p.pos, p.rot, p.pos_dt, p.rot_dt, p.pos_dt2, p.rot_dt2].flat();
        assert.equal(values.length, want.length);
        const scale = Math.max(1, ...want.map(Math.abs));
        values.forEach((x, k) => { worst = Math.max(worst, Math.abs(x - want[k]) / scale); });
        poses++;
    }
    const at = [0, 0, 0, 1, ...Array(15).fill(0)];
    const bent = [0, 0, 0, 2, ...Array(15).fill(0)];
    for (const bad of [{ time: NaN, chassis: at, wheels: [] }, { time: 0, chassis: at.slice(1), wheels: [] }, { time: 0, chassis: bent, wheels: [] },
        { time: 0, chassis: at, wheels: [{ spindle: bent, offset: 0 }] }, { time: 0, chassis: at, wheels: [{ spindle: at }] },
        { time: 0, chassis: at, wheels: Array(257).fill({ spindle: at, offset: 0 }) }]) assert.throws(() => agent.updateFromVehicle(bad), RangeError);
    assert.deepEqual(agent.gatherMessages(), [got]);
    agent.setKey([4, 5]);
    assert.deepEqual(agent.gatherDescriptionMessages(), [{ destination: [-1, -1], ...description(0, [4, 5], wheels.length) }]);
    assert.deepEqual([agent.key, agent.gatherMessages()[0].source], [[4, 5], [4, 5]]);
}
assert.equal(poses, 17);
assert.ok(worst < TOLERANCE, `largest error ${worst}`);
const copter = await createSynAgent(wasm, description(2, [-1, -1], 4));
assert.throws(() => copter.updateFromVehicle({ time: 0, chassis: [0, 0, 0, 1, ...Array(15).fill(0)], wheels: [] }), RangeError);

const paths = await createDataPaths(wasm);
for (const [k, [prefix, name, file]] of text("path").entries()) {
    if (k > 0) paths.setSynchronoDataPath(prefix);
    assert.deepEqual([paths.getSynchronoDataPath(), paths.getSynchronoDataFile(name)], [prefix, file]);
}
console.log(`synchrono exchange ok, largest error ${worst}`);
