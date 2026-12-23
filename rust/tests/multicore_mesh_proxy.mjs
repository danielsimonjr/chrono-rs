// Replays multicore-mesh-proxy.csv (src/tests/rust/multicore-mesh-proxy.sh)
// through createMulticoreSystem and createMulticoreSmcSystem (the native
// replay is multicore_mesh_proxy.rs): one proxy body per triangle of a
// rising mesh, moved with setBody and setTriangles before every step, under
// three falling spheres; free proxies with NSC, fixed ones with SMC.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMulticoreSmcSystem, createMulticoreSystem } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("multicore-mesh-proxy.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 122);
// Largest absolute difference of a state value, declared before the
// comparison, as in the native replay.
const TOL = 1e-12;
const STEP = 1e-3;
const faces = [[0, 1, 4], [0, 4, 3], [1, 2, 5], [1, 5, 4], [3, 4, 7], [3, 7, 6], [4, 5, 8], [4, 8, 7]];
const vertex = (i, t) => [-0.2 + 0.2 * (i % 3), -0.2 + 0.2 * Math.floor(i / 3), (0.1 + 0.05 * i) * t];
const speed = i => [0, 0, 0.1 + 0.05 * i];
const third = 1 / 3;
const mean = (a, b, c) => [0, 1, 2].map(k => (a[k] + b[k] + c[k]) * third);
// SetFamily(1) and DisallowCollisionsWith(1).
const family = [2, 0x7fff & ~2];

function update(sys, t) {
    faces.forEach(([a, b, c], it) => {
        const [pa, pb, pc] = [vertex(a, t), vertex(b, t), vertex(c, t)];
        const pos = mean(pa, pb, pc);
        sys.setBody(it, { position: pos, rotation: [1, 0, 0, 0], velocity: mean(speed(a), speed(b), speed(c)), angularVelocity: [0, 0, 0] });
        sys.setTriangles(it, [[pa, pb, pc].map(p => p.map((x, k) => x - pos[k]))]);
    });
}

// The state the update gives proxy `it` at time t.
function proxyState(it, t) {
    const [a, b, c] = faces[it];
    return {
        position: mean(vertex(a, t), vertex(b, t), vertex(c, t)), rotation: [1, 0, 0, 0],
        velocity: mean(speed(a), speed(b), speed(c)), angularVelocity: [0, 0, 0],
    };
}

function bodies(proxyMaterial, ballMaterial, fixed) {
    const mass = 2 / 8;
    const proxies = faces.map(() => ({
        mass, inertia: [.1, .1, .1].map(x => x * (1e-3 * mass)), fixed, family,
        triangles: [[[.1, 0, 0], [0, .1, 0], [0, 0, .1]]], material: proxyMaterial,
    }));
    const start = [[-0.07, -0.05, 0.051], [0.11, 0.02, 0.056], [0.01, 0.12, 0.062]];
    const balls = start.map((position, k) => ({
        mass: .4, inertia: [4e-4, 4e-4, 4e-4], position, velocity: [.1 * k, -.05, -.3],
        shapes: [{ type: "sphere", size: [.05], material: ballMaterial }],
    }));
    return [...proxies, ...balls];
}

const f32 = Math.fround;
const scenes = [
    await createMulticoreSystem(wasm, {
        envelope: .005, bins: [4, 4, 2], mode: "sliding", iterations: { normal: 0, sliding: 50 }, tolerance: 1e-4,
        bilateralIterations: 0, bodies: bodies({ friction: f32(.6) }, { friction: f32(.3) }, false),
    }),
    await createMulticoreSmcSystem(wasm, {
        bins: [4, 4, 2], model: "hertz", displacement: "onestep", bilateralIterations: 0,
        bodies: bodies({ friction: f32(.6), young: f32(1e7) }, { friction: f32(.3), young: f32(2e7) }, true),
    }),
];
// The C++ default materials: restitution 0.4 and so on, as multicoreSmcMaterial.
let worst = 0;
for (const [scene, sys] of scenes.entries()) {
    update(sys, 0);
    // Row 0 holds the prescribed start; the step reports the state before the
    // mesh update that follows it, the rows the state after: the proxies
    // are compared with their update, the spheres with the step.
    for (let k = 1; k <= 60; ++k) {
        const row = rows[61 * scene + k];
        assert.deepEqual(row.slice(0, 2), [scene, k]);
        const out = sys.step(STEP);
        assert.equal(out.contacts, row[2], `scene ${scene} step ${k}`);
        update(sys, k * STEP);
        const bodies = out.bodies.map((b, i) => i < 8 ? proxyState(i, k * STEP) : b);
        const state = bodies.flatMap(b => [...b.position, ...b.rotation, ...b.velocity, ...b.angularVelocity]);
        assert.equal(state.length, row.length - 3);
        state.forEach((v, j) => {
            const e = Math.abs(v - row[3 + j]);
            worst = Math.max(worst, e);
            assert.ok(e <= TOL, `scene ${scene} step ${k} value ${j}: ${v} vs ${row[3 + j]}`);
        });
    }
}

// Without setTriangles the spheres meet the triangles of CreateMeshProxy and
// the replay parts.
{
    const still = await createMulticoreSystem(wasm, {
        envelope: .005, bins: [4, 4, 2], mode: "sliding", iterations: { normal: 0, sliding: 50 }, tolerance: 1e-4,
        bilateralIterations: 0, bodies: bodies({ friction: f32(.6) }, { friction: f32(.3) }, false),
    });
    still.setTriangles = () => {};
    update(still, 0);
    let parted = false;
    for (let k = 1; k <= 60; ++k) {
        const out = still.step(STEP);
        update(still, k * STEP);
        parted ||= out.bodies.slice(8).flatMap(b => [...b.position, ...b.velocity]).some((v, j) =>
            v !== rows[k][3 + 13 * 8 + 13 * Math.floor(j / 6) + (j % 6 < 3 ? j % 6 : 4 + j % 6)]);
    }
    assert.ok(parted);
}

// Invalid triangles, counts and families are refused with the mesh unchanged.
const sys = scenes[0];
const tri = [[-.1, -.1, 0], [.1, -.1, 0], [0, .1, 0]];
assert.throws(() => sys.setTriangles(0, [[tri[0], tri[0], tri[1]]]), RangeError);
assert.throws(() => sys.setTriangles(0, [tri, tri]), RangeError);
assert.throws(() => sys.setTriangles(8, [tri]), RangeError);
assert.throws(() => sys.setTriangles(99, [tri]), RangeError);
assert.throws(() => sys.setTriangles(0, [[tri[0], tri[1], [NaN, 0, 0]]]), RangeError);
await assert.rejects(createMulticoreSystem(wasm, { bodies: [{ triangles: [] }] }), RangeError);
await assert.rejects(createMulticoreSystem(wasm, { bodies: [{ triangles: [tri], shapes: [{ type: "sphere", size: [1] }] }] }), RangeError);
await assert.rejects(createMulticoreSystem(wasm, { bodies: [{ shapes: [{ type: "sphere", size: [1] }], family: [1 << 15, 0] }] }), RangeError);
await assert.rejects(createMulticoreSystem(wasm, { bodies: [{ family: [1, 1] }] }), RangeError);

// The largest mesh body: 4096 triangles; one more is refused when added.
// The step has the bounds of the broadphase: the strip leans out of its
// plane, since a grid of zero extent on an axis is refused, and 64 bins
// keep the pair tests of a bin below 2^20 (one bin would hold 4096 * 4095 /
// 2 of them).
const strip = n => Array.from({ length: n }, (_, i) => [[i, 0, 0], [i + 1, 0, 0], [i, 1, .5]]);
const big = await createMulticoreSmcSystem(wasm, { bins: [64, 1, 1], bodies: [{ fixed: true, triangles: strip(4096) }] });
big.setTriangles(0, strip(4096).map(t => t.map(([x, y, z]) => [x, y, z + .1])));
big.step(STEP);
await assert.rejects(createMulticoreSmcSystem(wasm, { bodies: [{ triangles: strip(4097) }] }), RangeError);
const mib = big.memory() / 2 ** 20;
assert.ok(mib < 96, `${mib} MiB`);
console.log(`multicore mesh proxy: 122 rows, largest error ${worst}; 4096 triangles in ${mib.toFixed(1)} MiB`);
