// Replays src/tests/rust/multicore-smc.sh (function_CalcContactForces of
// Chrono::Multicore SMC) against the packaged Wasm API.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMulticoreSmc } from "../web/chrono.mjs";
const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("multicore-smc.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 508);
// Relative tolerance, declared before any comparison.
const TOL = 1e-11;
const models = ["hooke", "hertz", "plainCoulomb", "flores"];
const adhesions = ["constant", "dmt", "perko"];
const displacements = ["none", "oneStep", "multiStep"];
const rest = () => ({ mass: 1, position: [0, 0, 0] });
const body = r => ({ mass: r[0], position: r.slice(1, 4), rotation: r.slice(4, 8), velocity: r.slice(8, 11), angularVelocity: r.slice(11, 14) });
let series = -1, smc, states, worst = 0, total = 0;
for (const r of rows) {
    assert.equal(r.length, 82);
    if (r[0] !== series) {
        series = r[0];
        smc = await createMulticoreSmc(wasm, { bodies: r[1] });
        states = Array.from({ length: r[1] }, rest);
        total = 0;
    }
    states[r[11]] = body(r.slice(15, 29));
    states[r[12]] = body(r.slice(29, 43));
    const settings = {
        model: models[r[2]], adhesion: adhesions[r[3]], displacement: displacements[r[4]], materialProperties: r[5] === 1, compiledQuirks: true,
        characteristicVelocity: r[6], minSlipVelocity: r[7], minRollVelocity: r[8], minSpinVelocity: r[9], step: r[10],
    };
    const contact = {
        bodies: [r[11], r[12]], shapes: [r[13], r[14]], friction: r.slice(43, 46), young: r[46], shear: r[47],
        adhesion: r.slice(48, 51), restitution: r[51], user: r.slice(52, 56), points: [r.slice(56, 59), r.slice(59, 62)],
        normal: r.slice(62, 65), depth: r[65], radius: r[66],
    };
    const { forces: [f], overflows } = smc.forces(settings, states, [contact]);
    const got = [...f.force, ...f.force.map(x => -x), ...f.torque[0], ...f.torque[1]];
    got.forEach((a, k) => {
        const b = r[69 + k], err = Math.abs(a - b) / Math.max(1, Math.abs(b));
        assert.ok(err <= TOL, `series ${series}: ${a} vs ${b}`);
        worst = Math.max(worst, err);
    });
    total += overflows;
    assert.equal(total, r[81]);
}
console.log(`multicore_smc.mjs: ${rows.length} rows, largest relative difference ${worst}`);

// Rejections and limits.
const smc2 = await createMulticoreSmc(wasm, { bodies: 2 });
const pair = [rest(), { mass: 2, position: [0, 0, 0.199] }];
const touch = {
    bodies: [0, 1], friction: [0.4, 0, 0], young: 1e6, shear: 4e5, restitution: 0.6,
    points: [[0, 0, 0.1], [0, 0, 0.099]], normal: [0, 0, 1], depth: -1e-3, radius: 0.05,
};
const ok = smc2.forces({}, pair, [touch]);
const kn = 2 / 3 * 2 * 1e6 * Math.sqrt(0.05 * 1e-3);
assert.ok(Math.abs(ok.forces[0].force[2] + kn * 1e-3) <= 1e-12 * kn * 1e-3);
for (const bad of [
    () => smc2.forces({ model: "linear" }, pair, [touch]),
    () => smc2.forces({ step: 0 }, pair, [touch]),
    () => smc2.forces({}, pair, [{ ...touch, bodies: [0, 2] }]),
    () => smc2.forces({}, pair, [{ ...touch, bodies: [1, 1] }]),
    () => smc2.forces({}, pair, [{ ...touch, normal: [0, 0, 2] }]),
    () => smc2.forces({}, pair, [{ ...touch, restitution: -1 }]),
    () => smc2.forces({}, [rest()], [touch]),
    () => smc2.forces({}, [rest(), { ...pair[1], rotation: [2, 0, 0, 0] }], [touch]),
    // Inputs for which Chrono gives NaN or infinity.
    () => smc2.forces({ model: "flores", characteristicVelocity: 0 }, pair, [touch]),
    () => smc2.forces({ model: "hooke" }, pair, [{ ...touch, young: 0 }]),
    () => smc2.forces({ displacement: "multiStep", materialProperties: false }, pair, [{ ...touch, user: [2e4, 0, 10, 50] }]),
    () => smc2.step({ displacement: "multiStep", materialProperties: false }, pair, [{ ...touch, user: [2e4, 0, 10, 50] }]),
]) assert.throws(bad);
assert.deepEqual(smc2.forces({}, pair, [touch]), ok);
// Plain Coulomb at zero slip speed with a zero threshold: no friction instead of 0/0.
const still = smc2.forces({ model: "plainCoulomb", minSlipVelocity: 0 }, pair, [touch]).forces[0].force;
assert.ok(still[0] === 0 && still[1] === 0);
assert.ok(Number.isFinite(still[2]));
assert.ok(Number.isFinite(smc2.forces({ model: "hertz", characteristicVelocity: 0 }, pair, [touch]).forces[0].force[2]));
// Largest accepted call and one above it.
const many = Array.from({ length: 65536 }, () => touch);
assert.equal(smc2.forces({}, pair, many).forces.length, 65536);
assert.throws(() => smc2.forces({}, pair, [...many, touch]));
const big = await createMulticoreSmc(wasm, { bodies: 16384 });
assert.equal(big.forces({}, Array.from({ length: 16384 }, rest), []).forces.length, 0);
await assert.rejects(createMulticoreSmc(wasm, { bodies: 16385 }));
console.log("multicore_smc.mjs: ok");
