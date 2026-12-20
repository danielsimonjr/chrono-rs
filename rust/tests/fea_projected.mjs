// ChSolverLumpedPSOR with a point link between two damped ChElementBar elements.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-projected.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const methods = ["explicit", "euler", "heun", "rk4"];
const dt = 1 / 128;
const links = [[1, 2]];
const settings = { stabilization: 0.75, maxRecoverySpeed: 1 / 256, maxIterations: 4 };
assert.equal(rows.length, methods.length * 128);

async function truss() {
    const mesh = await createMesh(module);
    for (const x of [0, 1, 1, 2]) mesh.addNode([x, 0, 0], x === 0);
    const material = { area: 0.25, density: 16, young: 400, damping: 1 / 64 };
    mesh.addBar(0, 1, material);
    mesh.addBar(2, 3, { ...material, density: 32 });
    mesh.setLoad(2, [1, 2, -0.5]);
    return mesh;
}

function snapshot(mesh) {
    return [mesh.time, ...[0, 1, 2, 3].map(i => mesh.node(i)), mesh.bar(0), mesh.bar(1)];
}

for (const [id, method] of methods.entries()) {
    const mesh = await truss();
    const options = { ...settings, method };
    const anchor = mesh.node(0);
    assert.deepEqual([0, 1, 2, 3].map(i => mesh.node(i).mass), [2, 2, 4, 4]);
    for (let step = 1; step <= 128; step++) {
        const [kind, index, time, ...expected] = rows[id * 128 + step - 1];
        assert.deepEqual([kind, index, time, expected.length], [id, step, dt * step, 21]);
        if (step === 65) {
            // A failed projection or integration must leave a retryable mesh.
            const before = snapshot(mesh);
            for (const bad of [null, [1, 2], [[1]], [[1, 2, 3]], [[1, 1]], [[-1, 2]], [[1, 2.5]],
                [[1, 2], [1, 4]], [[1, 2 ** 32]]]) {
                assert.throws(() => mesh.stepProjected(dt, bad, options), RangeError);
                assert.deepEqual(snapshot(mesh), before);
            }
            for (const bad of [0, NaN, Number.MAX_VALUE]) {
                assert.throws(() => mesh.stepProjected(bad, links, options), RangeError);
                assert.deepEqual(snapshot(mesh), before);
            }
        }
        const reactions = mesh.stepProjected(dt, links, options);
        assert.equal(mesh.time, time);
        assert.deepEqual(mesh.node(0), anchor);
        assert.ok(Array.isArray(reactions) && reactions.length === 1);
        assert.ok(Array.isArray(reactions[0]) && reactions[0].length === 3);
        const actual = [1, 2, 3].flatMap(i => {
            const node = mesh.node(i);
            return [...node.position, ...node.velocity];
        });
        actual.push(...reactions[0]);
        actual.forEach((x, i) => assert.ok(Math.abs(x - expected[i]) < 1e-12,
            `${method}, step ${step}, field ${i + 3}: ${x} vs ${expected[i]}`));
    }
}

const mesh = await truss();
const before = snapshot(mesh);
for (const bad of [{ method: "implicit" }, { stabilization: -1 }, { stabilization: 1.1 }, { maxRecoverySpeed: -1 },
    { maxIterations: 0 }, { maxIterations: 1.5 }, { omega: 2 }, { sharpness: 0 }, { tolerance: NaN }, { unknown: 1 }]) {
    assert.throws(() => mesh.stepProjected(dt, links, bad), RangeError);
    assert.deepEqual(snapshot(mesh), before);
}

// Swapping the endpoints reports the opposite reaction without changing the motion.
const reversed = await truss();
const [a] = mesh.stepProjected(dt, links);
const [b] = reversed.stepProjected(dt, [[2, 1]]);
assert.ok(Math.hypot(...a) > 0);
a.forEach((x, i) => assert.ok(Math.abs(x + b[i]) < 1e-12));
assert.deepEqual(snapshot(mesh), snapshot(reversed));

// Without constraints projected stepping reduces to the ordinary mesh integrator.
assert.deepEqual(mesh.stepProjected(dt, []), []);
reversed.step(dt);
assert.deepEqual(snapshot(mesh), snapshot(reversed));

// A fixed endpoint is admissible. Two fixed endpoints have no active Jacobian.
const pinned = await truss();
const extra = pinned.addNode([1, 0, 0], true);
const initial = snapshot(pinned);
assert.throws(() => pinned.stepProjected(dt, [[1, 2], [0, extra]]), RangeError);
assert.deepEqual(snapshot(pinned), initial);
const forces = pinned.stepProjected(dt, [[0, 1], [2, extra]]);
assert.equal(forces.length, 2);
assert.equal(Math.hypot(...forces[0]), 0);
assert.deepEqual(forces[1], [-1, -2, 0.5]);
assert.deepEqual(pinned.node(2).velocity, [0, 0, 0]);
