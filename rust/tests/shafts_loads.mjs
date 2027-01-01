// Replay ChShaftsTorsionSpringDamper and ChShaftsElasticGear::ComputeQ from shafts-loads.csv through Wasm; see
// shafts_loads.rs for the columns.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("shafts-loads.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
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
    if (r[0] === 2) {
        // SetTransmissionRatioFromRadii: Ra, Rb, internal, then GetTransmissionRatio. Rb 0 marks the default ratio -1.
        const train = await createShaftSystem(module);
        if (r[2] === 0) assert.equal(r[4], -1);
        else close(train.elasticGearRatio(r[1], r[2], r[3] === 1), r[4]);
        assert.throws(() => train.elasticGearRatio(r[1], 0, r[3] === 1));
        for (const bad of [true, "1", null, undefined]) {
            assert.throws(() => train.elasticGearRatio(bad, 1), RangeError);
            assert.throws(() => train.elasticGearRatio(1, bad), RangeError);
        }
        continue;
    }
    const train = await createShaftSystem(module);
    const a = train.addShaft({ angle: r[6], speed: r[8] }), b = train.addShaft({ angle: r[7], speed: r[9] });
    if (r[0] === 0) {
        const id = train.addTorsion(a, b, r[1], r[2], r[3]);
        const torque = train.torsionState(id).torque;
        // The C++ getters return the values that were set: exact.
        assert.deepEqual(train.torsionSettings(id), { shafts: [a, b], stiffness: r[1], damping: r[2], rest: r[3] });
        assert.throws(() => train.elasticGearSettings(id, 1));
        if (r[1] > 0) {
            const quirk = train.addTorsion(a, b, r[1], r[2], r[3], { compiledQuirks: true });
            assert.deepEqual(train.torsionSettings(quirk), train.torsionSettings(id));
        }
        close(torque, r[10]);
        close(torque, r[11]);
        close(-torque, r[12]);
    } else if (r[0] === 1) {
        const id = train.addElasticGear(a, b, r[1], r[2], r[4], r[5], r[3]);
        const state = train.elasticGearState(id, r[4]);
        // Read back through the torsional equivalent: the replay tolerance. Column 14 is the compiled GetGearRadius2.
        const g = train.elasticGearSettings(id, r[4]);
        [[g.stiffness, r[1]], [g.damping, r[2]], [g.rest, r[3]], [g.ratio, r[5]], [g.radius1, r[4]], [g.radius2, r[14]]]
            .forEach(([value, expected]) => close(value, expected));
        assert.throws(() => train.elasticGearSettings(id, 0));
        assert.throws(() => train.torsionSettings(id));
        close(state.contactForce, r[10]);
        close(state.torques[0], r[11]);
        close(state.torques[1], r[12]);
    } else {
        // C++ rejected all invalid requests and accepted the next valid pair.
        assert.deepEqual(r.slice(10), [9, 9, 9, 0.25, 0.5]);
        assert.equal(train.elasticGearRatio(r[13], r[14], true), -0.5);
        assert.throws(() => train.addElasticGear(a, b, r[1], r[2], r[4], r[5], r[3]));
        assert.throws(() => train.elasticGearState(0, r[4]));
    }
}
// Rejections: another link kind, a bad radius at evaluation, bad parameters.
const train = await createShaftSystem(module);
const a = train.addShaft(), b = train.addShaft();
const torsion = train.addTorsion(a, b, 1, 0);
assert.throws(() => train.elasticGearState(torsion, 0.1));
for (const [ra, ratio] of [[1e-310, 1e-310], [1e200, 1e-200], [1e-200, 1e200]])
    assert.throws(() => train.addElasticGear(a, b, 1e5, 1, ra, ratio), RangeError);
for (const [ra, rb] of [[1e-310, 1], [1e200, 1e-200], [1e-200, 1e200]])
    for (const internal of [true, false])
        assert.throws(() => train.elasticGearRatio(ra, rb, internal), RangeError);
const gear = train.addElasticGear(a, b, 1e5, 1, 0.1);
assert.equal(gear, torsion + 1);
assert.throws(() => train.elasticGearState(gear, 0));
assert.throws(() => train.addElasticGear(a, b, -1, 1, 0.1));
assert.throws(() => train.addElasticGear(a, b, 1e5, 1, 0.1, 0));
assert.throws(() => train.addElasticGear(a, a, 1e5, 1, 0.1));
assert.ok(train.elasticGearState(gear, 0.1).contactForce === 0);
console.log(`shafts-loads: ${rows.length} rows, largest relative error ${worst}`);
