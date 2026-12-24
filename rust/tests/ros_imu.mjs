import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createRosImu } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("ros-imu.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 72);
for (const [id, frameId] of ["imu", "base/link/imu", "left_μ"].entries()) {
    const rate = [100, 0, 125][id];
    const imu = await createRosImu(source, { rate, frameId });
    let first;
    for (let i = 0; i < 24; ++i) {
        const r = rows[24 * id + i];
        assert.deepEqual(r.slice(0, 3), [id, i + 1, rate]);
        const packet = imu.advance(r[3], r[4], r.slice(5, 8), r.slice(8, 11));
        assert.equal(imu.tickCount, r[11]);
        if (r.length === 12) {
            assert.equal(packet, null);
            continue;
        }
        assert.deepEqual(packet, Uint8Array.from(r.slice(12)));
        const view = new DataView(packet.buffer);
        const length = view.getUint32(12, true);
        assert.equal(new TextDecoder().decode(packet.slice(16, 16 + length - 1)), frameId);
        if (id === 1 && i === 0) {
            assert.equal(view.getInt32(4, true), 1);
            assert.equal(view.getUint32(8, true), 0);
        }
        first ??= { packet, saved: packet.slice() };
    }
    assert.deepEqual(first.packet, first.saved);
    const count = imu.tickCount;
    assert.throws(() => imu.advance(-1, 1, [0, 0, 0], [0, 0, 1]), RangeError);
    assert.throws(() => imu.advance(1, 1, [0, 0, 0], [0, NaN, 1]), RangeError);
    assert.equal(imu.tickCount, count);
}
for (const bad of [{ rate: -1 }, { frameId: "" }, { frameId: "a\0b" }, { frameId: "μ".repeat(2049) }]) {
    await assert.rejects(createRosImu(source, bad), RangeError);
}

// Reject ambiguous IDs before UTF-8 encoding, but allow a valid surrogate pair.
for (const frameId of ["imu\ud800", "\udfff"]) {
    await assert.rejects(createRosImu(source, { frameId }), RangeError);
}
const frameId = "imu_\ud83d\ude80";
const named = await createRosImu(source, { frameId, rate: 0 });
const packet = named.advance(0, 0, [0, 0, 0], [0, 0, 0]);
const bytes = new TextEncoder().encode(frameId);
assert.deepEqual(packet.slice(16, 16 + bytes.length), bytes);

// ChROSIMUHandler::SetMagnetometerHandler: without it the tick counts and
// nothing is published; a slower magnetometer is refused with no change.
const bare = await createRosImu(source, { rate: 10, magnetometerRate: null });
assert.equal(bare.advance(0.1, 0.1, [1, 0, 0], [0, 1, 0]), null);
assert.equal(bare.tickCount, 1);
assert.equal(bare.setMagnetometerHandler(9.99), false);
assert.equal(bare.advance(0.2, 0.1, [1, 0, 0], [0, 1, 0]), null);
assert.equal(bare.setMagnetometerHandler(10), true);
assert.ok(bare.advance(0.3, 0.1, [1, 0, 0], [0, 1, 0]) instanceof Uint8Array);
assert.equal(bare.tickCount, 3);
await assert.rejects(createRosImu(source, { rate: 10, magnetometerRate: 5 }), RangeError);
