// Replays src/tests/rust/multicore-smc-history.sh (steps of ProcessContacts of
// Chrono::Multicore SMC with the multistep history) against the packaged Wasm API.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMulticoreSmc } from "../web/chrono.mjs";
const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("multicore-smc-history.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
// Relative tolerance (absolute below 1), declared before any comparison.
const TOL = 1e-11;
const models = ["hooke", "hertz", "plainCoulomb", "flores"];
let worst = 0, steps = 0;
for (let series = 0; series < 3; series++) {
    const rs = rows.filter(r => r[0] === series);
    const h = rs[0];
    assert.equal(h[1], 0);
    const settings = {
        model: models[h[2]], displacement: "multiStep", materialProperties: h[3] === 1, compiledQuirks: true, characteristicVelocity: h[4],
        minSlipVelocity: h[5], minRollVelocity: h[6], minSpinVelocity: h[7], step: h[8],
    };
    const material = {
        friction: h.slice(10, 13), young: h[13], shear: h[14], adhesion: h.slice(15, 18), restitution: h[18], user: h.slice(19, 23),
    };
    const smc = await createMulticoreSmc(wasm, { bodies: h[9] });
    const states = Array.from({ length: h[9] }, () => ({ mass: 1, position: [0, 0, 0] }));
    for (let step = 0; step < 12; step++, steps++) {
        const at = kind => rs.filter(r => r[1] === kind && r[2] === step);
        for (const r of at(1))
            states[r[3]] = { mass: r[4], position: r.slice(5, 8), rotation: r.slice(8, 12), velocity: r.slice(12, 15), angularVelocity: r.slice(15, 18) };
        const contacts = at(2).map(r => ({
            ...material, bodies: [r[3], r[4]], shapes: [r[5], r[6]], points: [r.slice(7, 10), r.slice(10, 13)],
            normal: r.slice(13, 16), depth: r[16], radius: r[17],
        }));
        const got = smc.step(settings, states, contacts);
        const expect = at(3);
        assert.equal(got.bodies.length, expect.length, `series ${series} step ${step}`);
        expect.forEach((r, k) => {
            assert.equal(got.bodies[k].body, r[3]);
            [...got.bodies[k].force, ...got.bodies[k].torque].forEach((a, i) => {
                const b = r[4 + i], err = Math.abs(a - b) / Math.max(1, Math.abs(b));
                assert.ok(err <= TOL, `series ${series} step ${step} body ${r[3]}: ${a} vs ${b}`);
                worst = Math.max(worst, err);
            });
        });
        assert.equal(got.overflows, at(4)[0][3]);
    }
}
assert.equal(steps, 36);
console.log(`multicore_smc_history.mjs: ${steps} steps, largest relative difference ${worst}`);
