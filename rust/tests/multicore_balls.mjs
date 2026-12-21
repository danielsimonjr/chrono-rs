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
