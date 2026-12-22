// Replay antiroll-inertia.csv (ChAntirollBarRSD placement and composite inertia) through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = name => readFile(new URL(name, import.meta.url), "utf8");
const rows = (await read("antiroll-inertia.csv")).trim().split("\n").map(l => l.split(",").map(Number));
const BAR = await read("../../data/vehicle/generic/antirollbar/AntirollBarRSD.json");
assert.equal(rows.length, 3);
// Same bound as the native replay.
const TOL = 1e-12;
const rotate = (q, v) => {
    const [w, x, y, z] = q, [a, b, c] = v;
    const t = [2 * (y * c - z * b), 2 * (z * a - x * c), 2 * (x * b - y * a)];
    return [a + w * t[0] + y * t[2] - z * t[1], b + w * t[1] + z * t[0] - x * t[2], c + w * t[2] + x * t[1] - y * t[0]];
};
let worst = 0;
for (const row of rows) {
    const world = await createSystem(module);
    const position = row.slice(1, 4), rotation = row.slice(4, 8), location = row.slice(8, 11);
    const chassis = world.addBody({ mass: 1500, position });
    world.setOrientation(chassis, rotation);
    const supports = [0.5, -0.5].map(y => world.addBody({ mass: 10,
        position: rotate(rotation, [location[0] + 0.3, location[1] + y, location[2] - 0.2]).map((p, i) => p + position[i]) }));
    const bar = world.addAntirollBar(chassis, supports, BAR, location);
    const got = world.antirollInertia(bar, chassis, location);
    const actual = [got.mass, ...got.com, ...got.inertia.flat()];
    assert.equal(actual.length, 13);
    actual.forEach((a, k) => {
        const err = Math.abs(a - row[11 + k]);
        assert.ok(err <= TOL, `pose ${row[0]} field ${k}: ${a} vs ${row[11 + k]}`);
        worst = Math.max(worst, err);
    });
    // The arms are mirrored about the bar location, so the table has a zero
    // COM. A frame moved by d in chassis axes sees the COM at -d and the same
    // inertia about the COM.
    const d = [0.1, -0.2, 0.3];
    const moved = world.antirollInertia(bar, chassis, location.map((v, i) => v + d[i]));
    assert.equal(moved.mass, got.mass);
    moved.com.forEach((c, i) => assert.ok(Math.abs(c + d[i]) <= TOL, `moved COM ${i}: ${c}`));
    moved.inertia.flat().forEach((v, i) => assert.ok(Math.abs(v - got.inertia.flat()[i]) <= TOL, `moved inertia ${i}`));
    assert.throws(() => world.antirollInertia(bar, chassis, [NaN, 0, 0]), RangeError);
    assert.throws(() => world.antirollInertia({ ...bar, arms: [bar.arms[0], 999] }, chassis, location), RangeError);
    // A handle past 2^32 wraps in the 32-bit export to another body: rejected.
    for (const wrap of [bar.arms[1] + 2 ** 32, 4294967295, -1]) {
        assert.throws(() => world.antirollInertia({ ...bar, arms: [bar.arms[0], wrap] }, chassis, location), RangeError);
        if (wrap !== 4294967295) {
            assert.throws(() => world.antirollInertia({ ...bar, hinges: [bar.hinges[0], wrap] }, chassis, location), RangeError);
        }
        assert.throws(() => world.antirollInertia(bar, wrap, location), RangeError);
    }
}
// The raw export: the largest handles report nothing, and repeated calls
// keep the memory of one instance bounded.
{
    const raw = (await WebAssembly.instantiate(module, {})).exports;
    const max = 4294967295;
    assert.equal(raw.antiroll_inertia(max, max, max, max, max, max, max, 0, 0, 0), 0);
    const start = raw.memory.buffer.byteLength;
    for (let i = 0; i < 1000; ++i) assert.equal(raw.antiroll_inertia(0, 1, 0, 1, 2, 3, max, 0, 0, 0), 0);
    assert.equal(raw.memory.buffer.byteLength, start);
    assert.ok(start <= 96 * 2 ** 20, `${start} bytes`);
}
console.log(`antiroll-inertia: ${rows.length} poses, largest error ${worst}`);
