// Replay src/tests/rust/multicore-inertia.sh using one full-inertia box.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMulticoreSliding } from "../web/chrono.mjs";

const wasm = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("multicore-inertia.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 144);
const dt = 1 / 256;
const cross = ([x, y, z], [a, b, c]) => [y * c - z * b, z * a - x * c, x * b - y * a];
const add = (a, b, k = 1) => a.map((v, i) => v + k * b[i]);
function rotate([w, ...q], v) {
    const u = cross(q, v).map(x => 2 * x);
    return add(add(v, u, w), cross(q, u));
}
function options(scene) {
    const dynamicBox = {
        center: [.125, -.125, .25], half: [1.25, 1, .125],
        orientation: [9, 1, 2, -3].map(x => x / Math.sqrt(95)),
        velocity: [.125, -.125, .25], angularVelocity: [.75, -.375, .625],
        mass: 3, inertia: [1.25, 1.5, 1.875], inertiaXY: [.09375, -.125, .0625],
    };
    const { center, orientation, velocity } = dynamicBox;
    const p = [[-.5, .25, scene ? .625 : 3], [.5, .25, .625], [.25, -.25, -.625]];
    const v = [[.25, .125, -1], [-.25, 0, -.75], [0, .125, 1]];
    const spheres = Array.from({ length: scene === 2 ? 3 : 1 }, (_, i) => ({
        radius: .5, mass: 1 + .5 * i, angularVelocity: [.5, 1, i ? -1 : .75],
        position: add(center, rotate(orientation, p[i])),
        velocity: add(velocity, rotate(orientation, v[i])),
    }));
    const resistance = scene === 2 ? { rolling: 1 / 32, spinning: 1 / 64, iterations: 12 } : undefined;
    return { dynamicBox, spheres, friction: .45, gravity: [0, 0, -10], normalIterations: 4, iterations: 8, resistance };
}

for (let id = 0; id < 3; ++id) {
    const config = options(id);
    const sim = await createMulticoreSliding(wasm, config);
    const split = await createMulticoreSliding(wasm, { ...config, partitions: 8 });
    let count = 0;
    for (let step = 1; step <= 48; ++step) {
        const row = rows[id * 48 + step - 1];
        const before = sim.state();
        const state = sim.step(dt);
        assert.deepEqual(state, split.step(dt));
        const { boxes: [box], spheres, contacts } = state;
        count += contacts.length;
        assert.ok(Number.isFinite(state.residual));
        const first = 22 + 9 * spheres.length;
        assert.equal(row.length, first + 12 * contacts.length);
        assert.deepEqual(row.slice(0, 3), [id, step, contacts.length]);
        const compare = (values, offset, key) => values.forEach((x, i) => {
            const error = Math.abs(x - row[offset + i]);
            const bound = key === "force" || key === "torque" ? 1e-8 : 1e-10;
            assert.ok(error < bound, `scene ${id} step ${step} ${key}[${i}]: ${x} vs ${row[offset + i]}`);
        });
        let force = [0, 0, 0], torque = [0, 0, 0];
        const expected = new Map();
        for (let i = first; i < row.length; i += 12) expected.set(row[i] + "/" + row[i + 1], i + 2);
        for (const { sphere, partner, gap, normal, impulse, angularImpulse } of contacts) {
            const key = sphere + "/" + (partner.sphere ?? -1);
            const k = expected.get(key);
            assert.ok(expected.delete(key));
            compare([gap, ...normal], k, "geometry");
            compare(impulse, k + 4, "impulse");
            compare(angularImpulse, k + 7, "couple");
            if (partner.box === undefined) continue;
            const point = add(before.spheres[sphere].position, normal, -(.5 + gap));
            const arm = add(point, before.boxes[0].center, -1);
            force = add(force, impulse, -1 / dt);
            torque = add(torque, add(cross(arm, impulse), angularImpulse), -1 / dt);
        }
        assert.equal(expected.size, 0);
        compare(force, 3, "force");
        compare(torque, 6, "torque");
        compare(box.center, 9, "position");
        compare(box.orientation, 12, "rotation");
        compare(box.velocity, 16, "velocity");
        compare(box.angularVelocity, 19, "spin");
        for (const [i, b] of spheres.entries()) {
            compare(b.position, 22 + 9 * i, "position");
            compare(b.velocity, 25 + 9 * i, "velocity");
            compare(b.angularVelocity, 28 + 9 * i, "spin");
        }
    }
    assert.equal(count, [0, 48, 186][id]);
}

const config = options(2);
const box = config.dynamicBox;
for (const change of [
    { mass: 0 }, { mass: Infinity }, { inertia: [1, 2] }, { inertia: [1, -1, 2] },
    { inertiaXY: [0, NaN, 0] }, { inertiaXY: [1] }, { orientation: [0, 0, 0, 0] },
]) {
    await assert.rejects(createMulticoreSliding(wasm, {
        ...config, dynamicBox: { ...box, ...change },
    }), RangeError);
}
await assert.rejects(createMulticoreSliding(wasm, { ...config, boxes: [box] }), RangeError);
// The Rust factorization rejects singular or indefinite full tensors during a step.
for (const inertiaXY of [[0, 0, 1], [.75, .75, -.75]]) {
    const bad = await createMulticoreSliding(wasm, {
        ...config, dynamicBox: { ...box, inertia: [1, 1, 1], inertiaXY },
    });
    const before = bad.state();
    assert.throws(() => bad.step(dt), RangeError);
    assert.deepEqual(bad.state(), before);
}
const trial = await createMulticoreSliding(wasm, config);
const before = trial.state();
assert.throws(() => trial.step(Number.MAX_VALUE), RangeError);
assert.deepEqual(trial.state(), before);
assert.equal(trial.step(dt).contacts.length, 4);
