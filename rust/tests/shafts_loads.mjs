// Replay ChShaftsTorsionSpringDamper and ChShaftsElasticGear::ComputeQ from shafts-loads.csv through Wasm; see
// shafts_loads.rs for the columns.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const parse = x => x.endsWith("nan") ? NaN : x.endsWith("inf") ? (x[0] === "-" ? -Infinity : Infinity) : Number(x);
const rows = (await readFile(new URL("shafts-loads.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(parse));
// Same tolerance as shafts_loads.rs: 1e-11 relative to max(1, |value|).
const TOLERANCE = 1e-11;
let worst = 0;
const close = (actual, expected) => {
    const error = Math.abs(actual - expected) / Math.max(1, Math.abs(expected));
    assert.ok(error <= TOLERANCE, `${actual} vs ${expected}`);
    worst = Math.max(worst, error);
};
assert.equal(rows.length, 62);
for (const r of rows) {
    if (r[0] > 1 && r[0] !== 3) continue; // ratio-from-radii rows are pure arithmetic, replayed natively.
    const train = await createShaftSystem(module);
    const a = train.addShaft({ angle: r[6], speed: r[8] }), b = train.addShaft({ angle: r[7], speed: r[9] });
    if (r[0] === 0) {
        const torque = train.torsionState(train.addTorsion(a, b, r[1], r[2], r[3])).torque;
        close(torque, r[10]);
        close(torque, r[11]);
        close(-torque, r[12]);
    } else if (r[0] === 1) {
        const id = train.addElasticGear(a, b, r[1], r[2], r[4], r[5], r[3]);
        const state = train.elasticGearState(id, r[4]);
        close(state.contactForce, r[10]);
        close(state.torques[0], r[11]);
        close(state.torques[1], r[12]);
    } else {
        // Ratio zero gives NaN loads in C++; the port rejects it and adds no link.
        assert.ok(Number.isNaN(r[11]));
        assert.throws(() => train.addElasticGear(a, b, r[1], r[2], r[4], r[5], r[3]));
        assert.throws(() => train.elasticGearState(0, r[4]));
    }
}
// Rejections: another link kind, a bad radius at evaluation, bad parameters.
const train = await createShaftSystem(module);
const a = train.addShaft(), b = train.addShaft();
const torsion = train.addTorsion(a, b, 1, 0);
assert.throws(() => train.elasticGearState(torsion, 0.1));
const gear = train.addElasticGear(a, b, 1e5, 1, 0.1);
assert.throws(() => train.elasticGearState(gear, 0));
assert.throws(() => train.addElasticGear(a, b, -1, 1, 0.1));
assert.throws(() => train.addElasticGear(a, b, 1e5, 1, 0.1, 0));
assert.throws(() => train.addElasticGear(a, a, 1e5, 1, 0.1));
assert.ok(train.elasticGearState(gear, 0.1).contactForce === 0);
console.log(`shafts-loads: ${rows.length} rows, largest relative error ${worst}`);
