// Three-rank C++ wire trace from synchrono-mpi.sh. The optional output
// directory lets C++ read and verify the packets produced here.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { join } from "node:path";
import { createWheeledReceiver } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const path = name => process.argv[3] ? join(process.argv[3], name) : new URL(name, import.meta.url);
const hex = await readFile(path("synchrono-packets.hex"), "utf8");
const packets = hex.trim().split("\n").map(s => Buffer.from(s, "hex"));
const csv = await readFile(path("synchrono-mpi.csv"), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(packets.length, 15);
assert.equal(rows.length, 32);
const codec = await createWheeledReceiver(wasm, { rank: 0, ranks: 3 });
const encoded = packets.map(packet => codec.encode(codec.decode(packet)));
if (process.argv[3]) {
    await writeFile(path("wasm.hex"), encoded.map(b => Buffer.from(b).toString("hex") + "\n").join(""));
}
const batch = (source, round) => [0, 1, 2].map(sender => source[5 * sender + round]);

let peak = 0;
for (const source of [packets, encoded]) {
    let row = 0;
    for (let rank = 0; rank < 3; ++rank) {
        const receiver = await createWheeledReceiver(wasm, { rank, ranks: 3 });
        for (let round = 0; round < 5; ++round) {
            const messages = receiver.exchange(batch(source, round));
            assert.equal(receiver.latest([rank, 1]), null);
            if (rank !== 2 && round === 1) assert.equal(receiver.latest([2, 1]).time, 0);
            for (const [index, m] of messages.entries()) {
                const actual = [rank, round, index];
                if (m.quit) {
                    actual.push(-1, -1, 0, 0);
                } else {
                    actual.push(...m.source, m.time, m.wheels.length);
                    assert.deepEqual(receiver.latest(m.source), m);
                    for (const f of [m.chassis, ...m.wheels]) {
                        actual.push(...f.position, ...f.orientation, ...f.velocity, ...f.rotationDt,
                            ...f.acceleration, ...f.rotationDt2);
                    }
                }
                const expected = rows[row++];
                assert.equal(actual.length, expected.length);
                actual.forEach((v, j) => {
                    const diff = Math.abs(v - expected[j]);
                    peak = Math.max(peak, diff);
                    assert.ok(diff < 1e-11, `rank ${rank}, round ${round}, field ${j}: ${v} vs ${expected[j]}`);
                });
            }
            assert.equal(receiver.connected(), round < 4);
        }
        assert.equal(receiver.latest([1 - (rank % 2), 1]), null);
        assert.throws(() => receiver.exchange(batch(source, 0)), RangeError);
        receiver.reset();
        receiver.exchange(batch(source, 0));
        receiver.disconnect();
        assert.equal(receiver.connected(), false);
    }
    assert.equal(row, rows.length);
}

const initial = batch(packets, 0);
const later = batch(packets, 2);
codec.exchange(initial);
const held = codec.latest([1, 1]);
const corrupt = Uint8Array.from(later[2]);
corrupt.fill(255, 4, 8);
for (const invalid of [
    [], initial, [later[0], later[1], initial[2]], [later[0], later[2], later[1]],
    [later[0], later[1], corrupt], [later[0], later[1], later[2].subarray(1)],
]) {
    assert.throws(() => codec.exchange(invalid), RangeError);
    assert.deepEqual(codec.latest([1, 1]), held);
    assert.equal(codec.connected(), true);
}
assert.equal(codec.exchange(later).length, 2);
for (const invalid of [
    null, [null], [{ quit: 1 }], [{ ...held, source: [0xffffffff, 1] }],
    [{ ...held, time: -1 }], [{ ...held, wheels: [] }],
    [{ ...held, chassis: { ...held.chassis, orientation: [0, 0, 0, 0] } }],
    Array(513).fill({ quit: true }),
]) assert.throws(() => codec.encode(invalid), RangeError);
assert.deepEqual(codec.decode(codec.encode([])), []);
assert.deepEqual(codec.decode(codec.encode([{ quit: true }])), [{ quit: true }]);
assert.deepEqual(codec.decode(codec.encode([{ quit: false }, { quit: true }])), [{ quit: false }, { quit: true }]);
await assert.rejects(createWheeledReceiver(wasm, { rank: 3, ranks: 3 }), RangeError);
console.log(`SynChrono MPI replay, ${rows.length} deliveries, maximum absolute error ${peak}`);
