// Compare a body in principal axes to ChBody integrating a full tensor.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { compositeInertia, createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-inertia.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const parts = [
    { mass: 6, position: [0.5, -0.75, 1.25], rotation: [0.8, 0.36, 0.48, 0],
        inertia: [3, 4, 5], inertiaXY: [0.25, -0.5, 0.375] },
    { mass: 2, position: [-0.5, 1, 0.25], rotation: [0.5, 0.5, -0.5, 0.5],
        inertia: [0.75, 0.9375, 1.125], inertiaXY: [-0.0625, 0.125, -0.03125] },
    { mass: 0.25, position: [0.625, -0.5, 1.125], rotation: [0.6, 0, 0, 0.8],
        inertia: [4 / 256, 5 / 256, 6 / 256], inertiaXY: [1 / 1024, -2 / 1024, 3 / 1024], isVoid: true },
];
const force = [4, -3, 2], offset = [0.5, 0.25, -0.75];
function entries(m) {
    assert.deepEqual([m[0][1], m[0][2], m[1][2]], [m[1][0], m[2][0], m[2][1]]);
    return [m[0][0], m[1][1], m[2][2], m[0][1], m[0][2], m[1][2]];
}
function near(actual, expected, label) {
    assert.equal(actual.length, expected.length);
    expected.forEach((x, i) => assert.ok(Math.abs(actual[i] - x) < 1e-11,
        `${label}, component ${i}: ${actual[i]} vs ${x}`));
}
assert.equal(rows.length, 48);
for (const count of [1, 2, 3]) {
    const inputs = parts.slice(0, count), saved = structuredClone(inputs);
    const props = await compositeInertia(module, inputs);
    assert.deepEqual(inputs, saved);
    const world = await createSystem(module);
    const id = world.addBody({ mass: props.mass, position: props.center });
    world.setOrientation(id, props.orientation);
    world.setInertia(id, props.moments);
    near(entries(world.massProperties().inertia), entries(props.inertia), "principal frame");
    for (let step = 1; step <= 16; ++step) {
        const row = rows[(count - 1) * 16 + step - 1];
        assert.deepEqual([row.length, row[0], row[1]], [39, count, step]);
        const point = world.state(id).position.map((x, i) => x + offset[i]);
        world.applyForceAt(id, force, point);
        world.step(1 / 128);
        const state = world.state(id);
        const alpha = world.angularAcceleration(id);
        near([props.mass, ...props.center, ...entries(props.inertia), ...entries(props.referenceInertia),
            ...props.moments, ...state.position, ...state.velocity, ...state.angularVelocity, ...alpha,
            ...entries(world.massProperties().inertia)], row.slice(2), `assembly ${count} step ${step}`);
        if (step === 1) {
            const torque = props.inertia.map(r => r.reduce((sum, x, i) => sum + x * alpha[i], 0));
            near(torque, [-1.75, -4, -2.5], "initial offset torque");
        }
    }
}

const part = { mass: 2, inertia: new Float64Array([3, 1, 2]) };
for (const inputs of [null, [], [null], new Array(100001), [part, { ...part, isVoid: true }],
    [part, { ...part, isVoid: true, mass: 1 }]]) {
    await assert.rejects(compositeInertia(module, inputs), RangeError);
}
for (const bad of [
    { mass: 0 }, { mass: NaN }, { mass: "2" }, { position: [1, 2] }, { rotation: [0, 0, 0, 0] },
    { inertia: [1, 1, -1] }, { inertiaXY: [0, 0, 2] }, { inertiaXY: [0, 0, Infinity] },
    { isVoid: 1 }, { isVoid: true }, { unexpected: 0 },
]) await assert.rejects(compositeInertia(module, [{ ...part, ...bad }]), RangeError);
const diagonal = await compositeInertia(module, [part]);
assert.deepEqual(diagonal.moments, [1, 2, 3]);
near(entries(diagonal.referenceInertia), [3, 1, 2, 0, 0, 0], "default frame");

// Invalid record counts and void flags must leave the scratch input intact.
const { exports: wasm } = await WebAssembly.instantiate(module);
const start = wasm.mesh_values(15);
const data = new Float64Array(wasm.memory.buffer, start, 15);
data.set([2, 0, 0, 0, 1, 0, 0, 0, 3, 1, 2, 0, 0, 0, 2]);
for (const count of [0, 1, 2, 0xffffffff]) assert.equal(wasm.composite_inertia(count), -1);
data[14] = 0;
assert.equal(wasm.composite_inertia(1), 38);
