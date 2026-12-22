// Zombies through Wasm against the C++ SynAgentFactory and agent classes
// (synchrono-zombies.csv and .hex, src/tests/rust/synchrono-zombies.sh).
// Usage: node rust/tests/synchrono_zombies.mjs path/to/chrono_rs.wasm
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createSynMessages, createSynZombies } from "../web/chrono.mjs";

const wasm = readFileSync(process.argv[2]);
const read = name => readFileSync(new URL(name, import.meta.url), "utf8").trim().split("\n");
const csv = read("synchrono-zombies.csv");
const packets = read("synchrono-zombies.hex").map(l => Uint8Array.from(Buffer.from(l.split(" ")[1], "hex")));
// Rotation matrix (C++) against quaternion products (Rust): 1e-13 absolute, as in core-frame.
const TOL = 1e-13;

const syn = await createSynZombies(wasm);
assert.equal(syn.create(packets[0]), 6);
let zombies = syn.zombies();
assert.deepEqual(zombies.map(z => z.kind), ["wheeled", "tracked", "copter", "scm", "environment", "tracked"]);
assert.deepEqual(zombies.map(z => z.key), [[1, 1], [1, 2], [2, 1], [2, 2], [3, 1], [3, 2]]);

const parts = ["trackshoe", "sprocket", "idler", "roadwheel"];
const empty = zombies[5].bodies.filter(b => b.meshes.length === 0).map(b => `null,5,${parts.indexOf(b.part)},${b.index}`);
assert.deepEqual(empty, csv.filter(r => r.startsWith("null,")));

let worst = 0, rows = 0;
function check(step) {
    for (const row of csv.filter(r => r.startsWith(`body,${step},`))) {
        const f = row.split(",");
        const body = zombies[Number(f[2])].bodies[Number(f[3])];
        assert.equal(body.meshes.map(m => m[1]).join(";"), f[4], row);
        [...body.reference, ...body.com].forEach((v, k) => {
            const e = Math.abs(v - Number(f[5 + k]));
            assert.ok(e <= TOL, `${row}: ${v}`);
            worst = Math.max(worst, e);
        });
        rows++;
    }
}
check(0);
for (let step = 1; step < packets.length; step++) {
    assert.equal(syn.synchronize(packets[step]), 4);
    zombies = syn.zombies();
    check(step);
}
assert.equal(rows, 104);
assert.deepEqual(zombies[3].nodes, [[-3, 4, 0.125], [1, 2, -0.75]]);
// Odd wheels carry mirrored meshes; vehicle chassis have the COM 0.2 m below the reference.
assert.deepEqual(zombies[0].bodies.map(b => b.mirrored), [false, false, true, false, true]);
assert.deepEqual(zombies[1].bodies[0].comOffset, [0, 0, -0.2]);
assert.deepEqual(zombies[2].bodies[0].comOffset, [0, 0, 0]);
assert.throws(() => syn.create(Uint8Array.of(1, 2, 3)));
assert.throws(() => syn.synchronize(Uint8Array.of(9)));

// Hostile descriptions: 32-bit counts and long mesh names in a small packet.
// The set keeps to MAX_ZOMBIE_BODIES (16384) bodies and the instance to 96 MiB.
const realInstantiate = WebAssembly.instantiate;
let memory;
WebAssembly.instantiate = async (...args) => {
    const made = await realInstantiate(...args);
    memory = (made.instance ?? made).exports.memory;
    return made;
};
const hostile = await createSynZombies(wasm);
WebAssembly.instantiate = realInstantiate;
const messages = await createSynMessages(wasm);
const name = "x".repeat(200);
const tracked = agent => ({
    source: [1, agent], destination: [0, 0], type: "tracked_description", json: "",
    chassis_vis_file: name, track_shoe_vis_file: name, left_sprocket_vis_file: name, right_sprocket_vis_file: name,
    left_idler_vis_file: name, right_idler_vis_file: name, left_road_wheel_vis_file: name, right_road_wheel_vis_file: name,
    num_track_shoes: 65536, num_sprockets: 65536, num_idlers: 65536, num_road_wheels: 65536,
});
const wheeled = agent => ({
    source: [2, agent], destination: [0, 0], type: "wheeled_description", json: "",
    chassis_vis_file: "", wheel_vis_file: "w.obj", tire_vis_file: "", num_wheels: 4095,
});
const attack = messages.encode([tracked(1), ...Array.from({ length: 8 }, (_, k) => wheeled(k + 1))]);
assert.ok(attack.length < 4000);
assert.equal(hostile.create(attack), 4);
assert.deepEqual(hostile.zombies().map(z => z.bodies.length), [4096, 4096, 4096, 4096]);
assert.ok(memory.buffer.byteLength < 96 * 2 ** 20, `${memory.buffer.byteLength} bytes`);
// SCM levels with fresh nodes in every packet stop at MAX_ZOMBIE_NODES (131072).
assert.equal(hostile.create(messages.encode([{ source: [3, 1], destination: [0, 0], type: "scm", time: 0, nodes: [] }])), 1);
const fresh = k => messages.encode([{ source: [3, 1], destination: [0, 0], type: "scm", time: 0,
    nodes: Array.from({ length: 100000 }, (_, i) => [k * 100000 + i, 0, 0.25]) }]);
assert.deepEqual([0, 1, 2, 3].map(k => hostile.synchronize(fresh(k))), [1, 0, 0, 0]);
assert.equal(hostile.zombies()[0].nodes.length, 100000);
assert.ok(memory.buffer.byteLength < 96 * 2 ** 20, `${memory.buffer.byteLength} bytes`);
console.log(`synchrono zombies ok ${rows} bodies, largest error ${worst}`);
