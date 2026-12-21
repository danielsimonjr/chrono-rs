// Compare newly emitted bodies with the C++ creation callback and first step.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createEmitter } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("mixed-emitter.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 128);

const config = {
    gravity: [0, 0, 0], source: { shape: "rectangle", size: [16, 8] },
    velocity: { speed: [2, 2] }, angularVelocity: [.25, .375, -.125],
    chronoFlow: true, rate: 32, countLimit: 32, familyMode: "count",
    jitter: true, uniformRotation: true,
    families: [
        { shape: "sphere", radius: 1/64, density: 32768 },
        { shape: "box", size: [1/32, 1/32, 1/32], density: 8192, weight: 2 },
        { shape: "box", size: [1/32, 1/32, 1/32], density: 32768 },
    ],
};

const dt = 1/32;
function owner(t, inheritSpeed = true) {
    return {
        position: [4*t, t*t, .625], rotation: [Math.cos(t/2), 0, 0, Math.sin(t/2)],
        velocity: [4, 2*t, 0], angularVelocity: [0, 0, 1], inheritSpeed,
    };
}

for (let id = 0; id < 4; ++id) {
    const seed = id < 2 ? 19 : 314159;
    const mass = id % 2 === 1;
    const emitter = await createEmitter(module, {
        ...config, seed, ...(mass && { familyMode: "mass", rateMode: "mass", rate: 12 }),
    });
    const counts = [0, 0, 0];
    let first = 0;
    for (let step = 1; step <= 32; ++step) {
        const row = rows[32 * id + step - 1];
        const result = emitter.step(dt, owner((step - 1)*dt, id < 2));
        assert.deepEqual(row.slice(0, 4), [id, seed, step, result.totalCount]);
        assert.equal(result.time, step*dt);
        assert.ok(Math.abs(row[4] - result.totalMass) < 1e-13);
        assert.equal(result.particles.length, result.totalCount);
        assert.equal(row.length, 5 + 17 * (result.totalCount - first));
        for (const [i, b] of result.particles.slice(first).entries()) {
            const offset = 5 + 17*i;
            const birth = b.position.map((p, k) => p - dt*b.velocity[k]);
            const actual = [b.mass, ...birth, ...b.velocity, ...b.angularVelocity, ...b.orientation];
            actual.forEach((value, k) => {
                const expected = row[offset + 3 + k];
                assert.ok(Math.abs(value - expected) < 1e-13,
                    `case ${id} step ${step} birth ${i} field ${k}: ${value} vs ${expected}`);
            });
            const family = b.shape === "sphere" ? 0 : b.mass === .25 ? 1 : 2;
            counts[family]++;
            assert.equal(b.shape, config.families[family].shape);
            if (family === 0) assert.equal(b.radius, 1/64);
            else assert.deepEqual(b.size, config.families[family].size);
        }
        first = result.totalCount;
    }
    assert.deepEqual(counts, mass ? [6, 23, 3] : [8, 16, 8]);
}

for (const bad of [
    { familyMode: "unknown" }, { familyMode: false },
    { families: [...config.families, { ...config.families[0], weight: 0 }] },
]) {
    await assert.rejects(createEmitter(module, { ...config, ...bad }), RangeError);
}

// Check that a rejected birth leaves both generators and their budgets intact.
// Mass targets for the mix also work with ordinary count scheduling.
const settings = { ...config, familyMode: "mass", chronoFlow: false };
const emitter = await createEmitter(module, settings);
const control = await createEmitter(module, settings);
for (let step = 0; step < 8; ++step) {
    const motion = owner(step*dt);
    if (step === 2) {
        assert.throws(() => emitter.step(dt, { ...motion, angularVelocity: [0, 0, Number.MAX_VALUE] }), RangeError);
    }
    assert.deepEqual(emitter.step(dt, motion), control.step(dt, motion));
}

// demo_MBS_emit_processor removes out-of-box particles before checking
// rectangle crossings. Pending births first reach the processors next step.
const detectorCsv = await readFile(new URL("emitter-detector.csv", import.meta.url), "utf8");
const trace = detectorCsv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(trace.length, 128);
const rotation = [Math.SQRT1_2, -Math.SQRT1_2, 0, 0];
const trigger = { shape: "rectangle", rotation, size: [5, 2] };
const remover = { shape: "outsideBox", size: [6, 2, 3] };
const detector = {
    ...config, seed: 19, countLimit: 48,
    gravity: [0, -9.8, 0], position: [0, .75, 0], rotation,
    source: { shape: "rectangle", size: [8, 4] },
    velocity: [.5, 0, -4], angularVelocity: [.25, .125, .375],
    remover, trigger,
};

for (const [id, margin] of [.5, .1].entries()) {
    const model = await createEmitter(module, { ...detector, trigger: { ...trigger, margin } });
    for (let step = 1; step <= 64; ++step) {
        if (step === 9) {
            // Staged removals, crossings and random draws must all roll back.
            assert.throws(() => model.step(dt, { angularVelocity: [0, 0, Number.MAX_VALUE] }), RangeError);
        }
        const row = trace[id*64 + step - 1];
        const r = model.step(dt);
        assert.equal(r.time, step*dt);
        assert.deepEqual([id, step, r.totalCount, r.eventCount, r.removedCount, r.particles.length],
            [row[0], row[1], row[2], row[4], row[6], row[8]]);
        assert.ok(Math.abs(r.totalMass - row[3]) < 1e-13);
        assert.ok(Math.abs(r.eventMass - row[5]) < 1e-13);
        assert.ok(Math.abs(r.removedMass - row[7]) < 1e-13);
        assert.equal(r.totalCount, r.removedCount + r.particles.length);
        assert.equal(row.length, 9 + 4*r.particles.length);
        for (const [i, body] of r.particles.entries()) {
            [body.mass, ...body.position].forEach((value, k) => {
                assert.ok(Math.abs(value - row[9 + 4*i + k]) < 1e-13, `step ${step} particle ${i} field ${k}`);
            });
        }
    }
}

for (const bad of [
    { remover: null }, { remover: trigger }, { remover: { ...remover, size: [1, -1, 1] } },
    { trigger: undefined }, { trigger: remover }, { trigger: { ...trigger, remove: true } },
    ...[0, -1, Infinity, NaN, null].map(margin => ({ trigger: { ...trigger, margin } })),
]) {
    await assert.rejects(createEmitter(module, { ...detector, ...bad }), RangeError);
}

const recycle = await createEmitter(module, {
    ...detector, chronoFlow: false, countLimit: 2050, familyMode: "mass",
    remover: { shape: "insideBox", size: [16, 16, 16] },
});
for (let i = 0; i < 2050; ++i) {
    const r = recycle.step(dt);
    assert.equal(r.particles.length, 1);
    assert.equal(r.removedCount, i);
}
const drained = recycle.step(dt);
assert.equal(drained.removedCount, 2050);
assert.equal(drained.eventCount, 0);
assert.equal(drained.particles.length, 0);
assert.ok(Math.abs(drained.totalMass - drained.removedMass) < 1e-10);

// The two detector observations have z=1/128 and -9/128. The left and
// right edges at x=±1 remain excluded even with asymmetric weights.
for (const x of [-1, .999, 1]) {
    const e = await createEmitter(module, {
        gravity: [0, 0, 0], position: [x, 0, 11/128], velocity: [0, 0, -2.5],
        rate: 32, countLimit: 1,
        trigger: { shape: "rectangle", size: [2, 2], margin: .1 },
        remover: { shape: "outsideBox", size: [4, 4, 4] },
    });
    e.step(dt);
    e.step(dt);
    assert.equal(e.step(dt).eventCount, Math.abs(x) < 1 ? 1 : 0);
}
