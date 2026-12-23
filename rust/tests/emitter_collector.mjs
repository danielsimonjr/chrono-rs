// Compare the moving receiver and per-family creation/removal statistics
// against ChParticleEmitter, ChParticleProcessor and ChSystemNSC.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createEmitter } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("emitter-collector.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 320);

const config = {
    gravity: [0, 0, 0], velocity: [0, 0, -2], seed: 19,
    chronoFlow: true, rate: 4, countLimit: 8,
    // emitter-collector.sh suggests envelope 0 and margin 1/128 m to every new body.
    envelope: 0, margin: 1/128,
    trigger: { shape: "rectangle", position: [0, 0, .25], size: [2, 1], margin: .125 },
    remover: { shape: "outsideBox", size: [4, 2, 1] },
    families: [1/32, 3/64].map(radius => ({ shape: "sphere", radius, density: 2048 })),
    collector: { mass: 64, size: [2, 1, .25], position: [0, 0, -.125], velocity: [0, 0, .125],
        margin: 1/128, envelope: 0, friction: 0, restitution: .5 },
};
const x = [.5, -.5, 1.375, .25, -.25, -1.375, .75, -.75];
for (const [id, familyMode] of ["count", "mass"].entries()) {
    const emitter = await createEmitter(module, { ...config, familyMode });
    let count = 0, impacts = 0;
    for (let step = 1; step <= 160; step++) {
        if (step === 25) assert.throws(() => emitter.step(Number.MAX_VALUE), RangeError);
        const s = emitter.step(1/64, {position: [x[count % 8], 0, .375]});
        const b = s.collector;
        count = s.totalCount;
        if (b.force[2]) impacts++;
        const values = [id, step, count, s.totalMass, s.eventCount, s.eventMass, s.removedCount,
            ...s.families.flatMap(f => [f.totalCount, f.totalMass, f.activeCount, f.activeMass]),
            ...b.position, ...b.velocity, ...b.angularVelocity, ...b.force, ...b.torque];
        const expected = rows[160 * id + step - 1];
        assert.equal(expected.length, values.length);
        values.forEach((v, i) => assert.ok(Math.abs(v - expected[i]) <= 1e-12,
            [familyMode, step, i, v, expected[i]].join(" ")));
        assert.equal(s.time, step/64);
        for (const p of s.particles) assert.equal(p.family, Number(p.mass > .5));
        assert.ok(Math.abs(Math.hypot(...b.orientation) - 1) < 1e-14);
    }
    assert.equal(impacts, 6);
}
// Without a margin, the collector takes the margin of a native Body::cuboid: the suggested 0.01 m, or a
// tenth of the shortest side when that side is not longer than twice the suggested margin.
async function trajectory(collector) {
    const emitter = await createEmitter(module, { ...config, familyMode: "count", collector });
    const out = [];
    for (let step = 1; step <= 60; step++) {
        const b = emitter.step(1/64, {position: [x[step % 8], 0, .375]}).collector;
        out.push(...b.position, ...b.velocity, ...b.angularVelocity, ...b.force, ...b.torque);
    }
    return out;
}
const { margin: _, ...unset } = config.collector;
assert.deepEqual(await trajectory(unset), await trajectory({ ...unset, margin: .01 }));
assert.notDeepEqual(await trajectory(unset), await trajectory({ ...unset, margin: 0 }));
const thin = { ...unset, size: [2, 1, .015] };
assert.deepEqual(await trajectory(thin), await trajectory({ ...thin, margin: .0015 }));
assert.notDeepEqual(await trajectory(thin), await trajectory({ ...thin, margin: .01 * .5 }));
for (const invalid of [{ mass: 0 }, { position: [0, 0, NaN] }, { size: [1, 1] },
    { rotation: [0, 0, 0, 0] }, { friction: -1 }, { restitution: 2 }, { fixed: true }, { margin: -1 },
    { envelope: -1 }, { envelope: NaN }]) {
    await assert.rejects(createEmitter(module, { ...config, collector: { ...config.collector, ...invalid } }), RangeError);
}
for (const invalid of [{ envelope: -1 }, { envelope: NaN }, { margin: -1 }, { margin: Infinity }, { envelope: "0" }]) {
    await assert.rejects(createEmitter(module, { ...config, ...invalid }), RangeError);
}
