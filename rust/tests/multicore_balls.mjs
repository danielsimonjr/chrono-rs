import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMulticoreSpheres } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("multicore-balls.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 768);
const boxes = [
    { center: [0, 0, -.1], half: [2, 2, .1] },
    { center: [-2.1, 0, .5], half: [.1, 2, .5] }, { center: [2.1, 0, .5], half: [.1, 2, .5] },
    { center: [0, -2.1, .5], half: [2, .1, .5] }, { center: [0, 2.1, .5], half: [2, .1, .5] },
];
const ball = position => ({ position, radius: .15, mass: 1 });
const grid = Array.from({ length: 25 }, (_, i) => ball([.4 * (Math.floor(i / 5) - 2), .4 * (i % 5 - 2), 1]));
const stack = grid.slice(0, 8);
stack.push(...stack.map(({ position: [x, y] }) => ({ ...ball([x, y, 1.31]), mass: 2 })));
stack.push({ ...ball([1.5, 0, .5]), velocity: [1, 0, 0] });

for (const [scene, spheres] of [grid, stack].entries()) {
    const a = await createMulticoreSpheres(module, { spheres, boxes });
    const b = await createMulticoreSpheres(module, { spheres, boxes, partitions: 8 });
    for (let step = 1; step <= 384; ++step) {
        const state = a.step(.002);
        assert.deepEqual(state, b.step(.002));
        const row = rows[384 * scene + step - 1];
        assert.equal(row.length, 22);
        assert.deepEqual(row.slice(0, 3), [scene, step, state.contacts.length]);
        const total = state.contacts.reduce((sum, c) => sum + c.impulse, 0);
        assert.ok(Math.abs(total - row[3]) < 1e-10);
        const samples = [0, 8, spheres.length - 1].flatMap(i => {
            const { position, velocity } = state.spheres[i];
            return [...position, ...velocity];
        });
        samples.forEach((v, i) => assert.ok(Math.abs(v - row[i + 4]) < 1e-11));
    }
    for (const [i, s] of a.state().entries()) {
        const z = scene === 1 && i >= 8 && i < 16 ? .45 : .15;
        assert.ok(Math.abs(s.position[2] - z) < 5e-6 && Math.hypot(...s.velocity) < 1e-6);
    }
}

const sim = await createMulticoreSpheres(module, {
    spheres: [ball([0, 0, .14]), ball([0, 0, .43])], boxes, gravity: [0, 0, 0],
});
const hits = sim.step(.01).contacts;
assert.deepEqual(hits.map(h => h.partner), [{ box: 0 }, { sphere: 0 }]);
assert.ok(hits.every(h => h.impulse > 0 && h.normal[2] === 1 && h.gap < 0));
const before = sim.state();
assert.throws(() => sim.step(NaN));
assert.deepEqual(sim.state(), before);
for (const invalid of [{ partitions: 9 }, { iterations: 0 }, { boxes: [{ center: [0, 0, 0], half: [0, 1, 1] }] },
    { spheres: [] }, { spheres: [{ ...grid[0], mass: -1 }] }]) {
    await assert.rejects(createMulticoreSpheres(module, { spheres: grid, ...invalid }));
}
const dense = await createMulticoreSpheres(module, { spheres: Array(800).fill(grid[0]) });
const initial = dense.state();
assert.throws(() => dense.step(.001));
assert.deepEqual(dense.state(), initial);

// 1,513 small spheres on one large sphere on a floor: every contact shares
// the large sphere, so N is dense (about 2.3e6 entries) and the Jacobi
// rows are formed one at a time. Same scene and values as the native test.
const star = [{ position: [0, 0, 0], radius: 10, mass: 1000 }];
for (let a = -22; a <= 22; ++a) {
    for (let b = -22; b <= 22; ++b) {
        const [x, y] = [a * .46, b * .46];
        const rest = 10.1 * 10.1 - x * x - y * y;
        if (rest > 0) star.push({ position: [x, y, Math.sqrt(rest)], radius: .1, mass: .01 });
    }
}
assert.equal(star.length, 1514);
const floor = [{ center: [0, 0, -10.5], half: [20, 20, .5] }];
let memory;
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    memory = (result.exports ?? result.instance.exports).memory;
    return result;
};
for (const [iterations, accepted] of [[16, true], [468, true], [469, false]]) {
    const sim = await createMulticoreSpheres(module, { spheres: star, boxes: floor, iterations });
    const before = sim.state();
    const start = performance.now();
    if (!accepted) {
        assert.throws(() => sim.step(.001));
        assert.deepEqual(sim.state(), before);
        continue;
    }
    const { contacts, spheres } = sim.step(.001);
    const mib = memory.buffer.byteLength / 2 ** 20;
    console.log(`star: ${iterations} iterations in ${(performance.now() - start).toFixed(0)} ms, ${mib} MiB`);
    assert.ok(mib < 96);
    assert.equal(contacts.length, 1514);
    assert.ok(contacts.every(c => c.impulse >= 0 && Number.isFinite(c.impulse)));
    if (iterations === 16) {
        const total = contacts.reduce((sum, c) => sum + c.impulse, 0);
        for (const [value, expected] of [[contacts[0].impulse, 9.58190317723593488],
            [total, 9.66672310513419930], [spheres[700].velocity[2], -4.83600057176913813e-3]]) {
            assert.ok(Math.abs(value - expected) < 1e-12 * Math.abs(expected), `${value}`);
        }
    }
}
WebAssembly.instantiate = instantiate;
