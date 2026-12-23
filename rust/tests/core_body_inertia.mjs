// Replays rust/tests/core-body-inertia.csv (src/tests/rust/core-body-inertia.sh) through Wasm with the bounds of
// core_body_inertia.rs: ChBody::GetInertia, GetInvInertia, ComputeQInertia and ForceToRest, and five bodies with
// products of inertia that fall on a floor.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-body-inertia.csv", import.meta.url), "utf8");
const table = csv.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(table.length, 404);
const diagonal = [0.05, 0.08, 0.06], products = [0.01, -0.02, 0.005];
const turn = (axis, angle) => {
    const n = Math.hypot(...axis);
    return [Math.cos(angle / 2), ...axis.map(x => x / n * Math.sin(angle / 2))];
};

{
    const world = await createSystem(module, [0, 0, 0]);
    let worst = 0;
    for (const row of table.slice(0, 4)) {
        const inertia = [[1, 2, 3], diagonal, diagonal, [0.07, 0.09, 0.1]][row[1]];
        const body = world.addBody({ inertia, inertiaXY: row[1] === 0 ? [0, 0, 0] : products });
        world.setReferenceToWorld(body, { position: [3, -1, 2], orientation: turn([1, 2, 3], 0.7) });
        const { inertia: t, inverse, quaternion } = world.inertiaTensors(body);
        const values = [t[0][0], t[1][1], t[2][2], t[0][1], t[0][2], t[1][2], ...inverse.flat(), ...quaternion.flat()];
        assert.equal(values.length, 31);
        values.forEach((value, k) => {
            const error = Math.abs(value - row[2 + k]);
            assert.ok(error <= 1e-12, `case ${row[1]}, column ${k}: ${error}`);
            worst = Math.max(worst, error);
        });
    }
    console.log(`tensors: largest error ${worst}`);
}

const world = await createSystem(module, [0, 0, -9.81]);
world.addBody({ fixed: true, box: [8, 4, 0.2], position: [2, 0, -0.1] });
const shapes = [{}, { radius: 0.1 }, { box: [0.2, 0.25, 0.3] }, { capsule: [0.1, 0.2] }, { cylinder: [0.1, 0.2] }];
const bodies = shapes.map((shape, i) => {
    const position = [i, 0, [0.3, 0.12, 0.21, 0.2, 0.14][i]];
    const body = world.addBody({ mass: 1.5, inertia: diagonal, inertiaXY: products, ...shape });
    world.setReferenceToWorld(body, { position, orientation: turn([1, 1, 0], 0.4) });
    world.setAngularVelocity(body, [1, -2, 3]);
    return body;
});
const bounds = [[1e-12, 1e-10, 1e-7], [1e-7, 1e-6, 1e-3]], worst = [[0, 0, 0], [0, 0, 0]];
let next = 4;
for (let step = 1; step <= 80; ++step) {
    if (step === 61) bodies.forEach(body => world.forceToRest(body));
    world.step(2e-3);
    bodies.forEach((body, id) => {
        const row = table[next++], kind = id === 2 ? 1 : 0;
        assert.deepEqual(row.slice(0, 3), [1, step, id]);
        const frame = world.referenceFrame(body), { acceleration, angularAcceleration } = frame;
        let rotation = frame.orientation;
        if (rotation.reduce((sum, q, k) => sum + q * row[6 + k], 0) < 0) rotation = rotation.map(q => -q);
        const groups = [[...frame.position, ...rotation], [...frame.velocity, ...frame.angularVelocity],
            [...acceleration, ...angularAcceleration]];
        [3, 10, 16].forEach((start, g) => groups[g].forEach((value, k) => {
            const error = Math.abs(value - row[start + k]);
            assert.ok(error <= bounds[kind][g], `step ${step}, body ${id}, group ${g}: ${error}`);
            worst[kind][g] = Math.max(worst[kind][g], error);
        }));
    });
}
console.log(`largest pose, velocity and acceleration error: ${worst[0]}, box ${worst[1]}`);

// Rejections leave the state unchanged.
const before = world.checkpoint();
const tensor = { inertia: diagonal, inertiaXY: products };
for (const call of [
    () => world.addBody({ inertiaXY: products }), () => world.addBody({ inertia: diagonal, inertiaXY: [0.07, 0, 0] }),
    () => world.addBody({ ...tensor, inertiaXY: [NaN, 0, 0] }), () => world.addBody({ ...tensor, radius: -1 }),
    () => world.addBody({ ...tensor, radius: 1, box: [1, 1, 1] }), () => world.addBody({ ...tensor, box: [1, 1] }),
    () => world.addBody({ ...tensor, box: [1, 1, 0] }), () => world.addBody({ ...tensor, capsule: [1, 1, 1] }),
    () => world.addBody({ ...tensor, cylinder: [0, 1] }), () => world.addBody({ ...tensor, mass: 0 }),
    () => world.inertiaTensors(6), () => world.forceToRest(6), () => world.forceToRest(-1),
]) assert.throws(call);
assert.deepEqual(world.checkpoint(), before);
console.log("core_body_inertia: ok");
