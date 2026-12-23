// Replay core-body-frame.csv through Wasm: the frame transforms, the two
// applied-force wrenches and the accumulators of ChBodyFrame. Tolerance
// 1e-14 times (1 + |value|), as in core_body_frame.rs: Chrono rotates with
// the frame matrix and Rust with the quaternion.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const RELATIVE = 1e-14;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-body-frame.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 9);

const world = await createSystem(module);
for (const r of rows) {
    const body = world.addBody({ mass: 1, position: r.slice(1, 4) });
    world.setOrientation(body, r.slice(4, 8));
    const [force, point, torque] = [r.slice(8, 11), r.slice(11, 14), r.slice(14, 17)];
    const f = world.bodyFrame(body, force, point);
    const slot = world.addAccumulator(body);
    world.accumulateForce(body, slot, force, point, true);
    world.accumulateForce(body, slot, force, point, false);
    world.accumulateTorque(body, slot, torque, true);
    world.accumulateTorque(body, slot, torque, false);
    const full = world.accumulator(body, slot);
    world.emptyAccumulator(body, slot);
    const empty = world.accumulator(body, slot);
    const actual = [f.localWrench.force, f.localWrench.torque, f.parentWrench.force, f.parentWrench.torque,
        f.pointToParent, f.pointToLocal, f.directionToParent, f.directionToLocal,
        full.force, full.torque, empty.force, empty.torque].flat();
    assert.equal(r.length, 17 + actual.length);
    actual.forEach((a, k) => {
        const e = r[17 + k];
        assert.ok(Math.abs(a - e) <= RELATIVE * (1 + Math.abs(e)), `case ${r[0]} value ${k}: ${a} vs ${e}`);
    });
}

// Rejections: an unknown body and non-finite input.
const { exports: wasm } = await WebAssembly.instantiate(module);
assert.equal(wasm.body_frame_values(0, 1, 2, 3, 0, 0, 0), 0);
assert.throws(() => world.bodyFrame(99, [1, 2, 3], [0, 0, 0]), RangeError);
assert.throws(() => world.bodyFrame(0, [NaN, 2, 3], [0, 0, 0]), RangeError);
console.log(`core-body-frame: ${rows.length} rows, Wasm matches`);
