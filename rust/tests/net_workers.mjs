// Two-node and three-node tests of chrono_rs::net over Web Worker links:
// SharedArrayBuffer rings with Atomics, and MessagePort (the fallback when a page is
// not cross-origin isolated). Usage: node rust/tests/net_workers.mjs chrono_rs.wasm
// Two workers each own a vehicle and exchange its state every round. The final states
// must be bit-equal to a run in one process with no transport.
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { MessageChannel, Worker, isMainThread, parentPort, workerData } from "node:worker_threads";
import { createNetNode } from "../web/chrono.mjs";
import { NetRunner, createPortLink, createSabGroup, createSabLink, sabAvailable } from "../web/chrono-net.mjs";

const SIM = { dt: 0.01, k: 4, c: 0.1, start: [{ x: 0, v: 0.5 }, { x: 1, v: -0.25 }], rounds: 200 };
const step = (me, other) => {
    const v = me.v + SIM.dt * (SIM.k * (other.x - me.x) - SIM.c * me.v);
    return { x: me.x + SIM.dt * v, v };
};
const pack = state => new Uint8Array(new Float64Array([state.x, state.v]).buffer);
const unpack = bytes => {
    const [x, v] = new Float64Array(bytes.slice().buffer);
    return { x, v };
};
// Payload of the gather test: sizes cross the 16 KiB frame limit.
const filler = (rank, round) => {
    const size = 1 + ((round * 7919 + rank * 104729) % 40000);
    return Uint8Array.from({ length: size }, (_, i) => (i + rank + round) & 255);
};

function makeLink(data) {
    if (data.transport === "sab") return createSabLink(data.group, data.rank);
    return createPortLink(data.rank, data.ports);
}

if (!isMainThread) {
    const data = workerData;
    const node = await createNetNode(data.wasm, { rank: data.rank, founders: data.ranks, keepaliveMs: 100, timeoutMs: 600 });
    const runner = new NetRunner(node, makeLink(data));
    const result = { rank: data.rank, packets: [] };
    if (data.mode === "sim") {
        let state = SIM.start[data.rank];
        for (let round = 0; round < SIM.rounds; round++) {
            const got = await runner.allGather(pack(state));
            assert.deepEqual(got.packets.map(p => p.rank), data.ranks);
            const other = got.packets.find(p => p.rank !== data.rank);
            state = step(state, unpack(other.bytes));
        }
        result.state = state;
    } else {
        const rounds = data.rank === 2 && data.mode === "leave" ? 3 : 8;
        for (let round = 0; round < rounds; round++) {
            const got = await runner.allGather(filler(data.rank, round), { timeoutMs: 20000 });
            result.packets.push(got.packets.map(p => [p.rank, p.bytes.length, p.bytes.reduce((a, b) => (a * 31 + b) >>> 0, 7)]));
        }
    }
    // Let the last frames reach the other workers before the ports or rings go away.
    await new Promise(resolve => setTimeout(resolve, 200));
    runner.shutdown();
    node.close();
    parentPort.postMessage(result);
} else {
    const wasm = readFileSync(process.argv[2]);
    const spawn = (ranks, mode, transport) => {
        const group = transport === "sab" ? createSabGroup(ranks) : null;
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
                workerData: { wasm, rank, ranks, mode, transport, group, ports: ports[rank] },
                transferList: transfer[rank],
            });
            worker.once("message", resolve);
            worker.once("error", reject);
        })));
    };
    // The run in one process with no transport.
    let local = [...SIM.start];
    for (let round = 0; round < SIM.rounds; round++) local = [step(local[0], local[1]), step(local[1], local[0])];

    const transports = sabAvailable() ? ["sab", "port"] : ["port"];
    assert.ok(transports.length === 2 || !sabAvailable());
    for (const transport of transports) {
        const [a, b] = await spawn([0, 1], "sim", transport);
        for (const [got, want] of [[a.state, local[0]], [b.state, local[1]]]) {
            assert.ok(Object.is(got.x, want.x) && Object.is(got.v, want.v), `${transport}: ${JSON.stringify(got)} != ${JSON.stringify(want)}`);
        }
        const results = await spawn([0, 1, 2], "gather", transport);
        assert.deepEqual(results[1].packets, results[0].packets, transport);
        assert.deepEqual(results[2].packets, results[0].packets, transport);
        assert.equal(results[0].packets.length, 8);
        assert.ok(results[0].packets[0].every(([, size]) => size > 0) && results[0].packets.some(r => r.some(([, size]) => size > 16384)));
        // Rank 2 leaves after three rounds. The other two go on with two members.
        const left = await spawn([0, 1, 2], "leave", transport);
        assert.deepEqual(left[0].packets, left[1].packets, transport);
        assert.ok(left[0].packets.slice(0, 3).every(r => r.length === 3) && left[0].packets.slice(3).every(r => r.length === 2), transport);
    }
    console.log(`net workers ok ${transports.join("+")}`);
}
