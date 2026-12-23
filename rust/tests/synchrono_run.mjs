// Runs of two and three SynChrono nodes in Web Workers against the C++ zombies
// (synchrono-run.csv and .hex, src/tests/rust/synchrono-run.sh). Each worker sends
// the C++ packets of its node with an all-gather round per heartbeat over
// SharedArrayBuffer rings or MessagePorts, makes the zombies of the other nodes
// from their description packets (createSynZombies) and gives them the states.
// Usage: node rust/tests/synchrono_run.mjs path/to/chrono_rs.wasm
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { MessageChannel, Worker, isMainThread, parentPort, workerData } from "node:worker_threads";
import { createNetNode, createSynMessages, createSynZombies } from "../web/chrono.mjs";
import { NetRunner, createPortLink, createSabGroup, createSabLink, sabAvailable } from "../web/chrono-net.mjs";

const read = name => readFileSync(new URL(name, import.meta.url), "utf8").trim().split("\n");
const STEPS = 3;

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
    const packets = new Map(read("synchrono-run.hex").map(l => {
        const [run, node, step, hex] = l.split(" ");
        return [`${run} ${node} ${step}`, Uint8Array.from(Buffer.from(hex, "hex"))];
    }));
    const own = step => packets.get(`${data.run} ${data.rank} ${step}`);
    const node = await createNetNode(data.wasm, { rank: data.rank, founders: data.ranks, keepaliveMs: 100, timeoutMs: 600 });
    const link = data.transport === "sab" ? createSabLink(data.group, data.rank) : createPortLink(data.rank, data.ports);
    const runner = new NetRunner(node, link);
    const messages = await createSynMessages(data.wasm);
    const syn = await createSynZombies(data.wasm);
    const others = got => got.packets.filter(p => p.rank !== data.rank).map(p => p.bytes);
    // Initialize: one packet with the descriptions of every other node.
    const descriptions = others(await runner.allGather(own(0), { timeoutMs: 20000 })).flatMap(p => messages.decode(p));
    syn.create(messages.encode(descriptions));
    const result = { rank: data.rank, steps: [] };
    for (let step = 1; step <= STEPS; step++) {
        for (const packet of others(await runner.allGather(own(step), { timeoutMs: 20000 }))) syn.synchronize(packet);
        result.steps.push(syn.zombies());
    }
    await settle(data.progress, data.ranks.indexOf(data.rank));
    runner.shutdown();
    node.close();
    parentPort.postMessage(result);
} else {
    const wasm = readFileSync(process.argv[2]);
    // Rotation matrix (C++) against quaternion products: 1e-13 absolute, as in core-frame.
    const TOL = 1e-13;
    const rows = read("synchrono-run.csv").map(r => r.split(",").map(Number));
    const spawn = (run, ranks, transport) => {
        const group = transport === "sab" ? createSabGroup(ranks) : null;
        const progress = new Int32Array(new SharedArrayBuffer(4 * ranks.length));
        const ports = Object.fromEntries(ranks.map(r => [r, {}]));
        const transfer = Object.fromEntries(ranks.map(r => [r, []]));
        if (transport === "port") {
            for (const a of ranks) for (const b of ranks) if (a < b) {
                const { port1, port2 } = new MessageChannel();
                [ports[a][b], ports[b][a]] = [port1, port2];
                transfer[a].push(port1);
                transfer[b].push(port2);
            }
        }
        return Promise.all(ranks.map(rank => new Promise((resolve, reject) => {
            const worker = new Worker(new URL(import.meta.url), {
                workerData: { wasm, run, rank, ranks, transport, group, ports: ports[rank], progress },
                transferList: transfer[rank],
            });
            worker.once("message", resolve);
            worker.once("error", reject);
        })));
    };
    const transports = sabAvailable() ? ["sab", "port"] : ["port"];
    let worst = 0;
    for (const transport of transports) {
        for (const run of [2, 3]) {
            const results = await spawn(run, [...Array(run).keys()], transport);
            let count = 0, expected = 0;
            for (const r of results) for (const zs of r.steps) for (const z of zs) count += z.bodies.length;
            for (const row of rows.filter(r => r[0] === run)) {
                const [, node, step, zn, za, b] = row;
                const zombie = results[node].steps[step - 1].find(z => z.key[0] === zn && z.key[1] === za);
                const body = zombie.bodies[b];
                [...body.reference, ...body.com].forEach((v, k) => {
                    const e = Math.abs(v - row[6 + k]);
                    assert.ok(e <= TOL, `${transport} ${row.slice(0, 6)}: ${v}`);
                    worst = Math.max(worst, e);
                });
                expected++;
            }
            assert.equal(count, expected, `${transport} run ${run}`);
        }
    }
    console.log(`synchrono run ok ${transports.join("+")}, ${rows.length} bodies, largest error ${worst}`);
}
