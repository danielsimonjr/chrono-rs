import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("mesh-slide-release.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
assert.equal(rows.length, 128);
const rest = { force: [0, 0, 0], torque: [0, 0, 0] };
let index = 0;
for (const nsc of [0, 1]) for (const reverse of [0, 1]) {
    for (const sweepRadius of [1 / 64, 1 / 32]) for (const dt of [1 / 512, 1 / 1024]) {
        world.reset([0, 0, 0]);
        world.setMeshContactMode("scalar");
        if (nsc) {
            world.setJointSolver("bb-contact");
            world.setNsc({ friction: 0.25, restitution: 0, recovery: 1, maxRecoverySpeed: 0.2 });
        } else world.setHertz(true);
        const add = fixed => {
            const vertices = fixed ? [[-2, -2, 0], [2, -2, 0], [0, 2, 0]]
                : [[0.0625, 0, 0], [-0.2, 0.2, 0.25], [0.2, 0.2, 0.25]];
            const body = world.addBody({
                fixed, mass: fixed ? 1 : 3, position: [0, 0, fixed ? 0 : 2 * sweepRadius - 1 / 1024],
                mesh: { vertices, triangles: [[0, 1, 2]], sweepRadius },
            });
            world.setCollisionEnvelope(body, 0);
            return body;
        };
        const ids = [add(!reverse), add(!!reverse)];
        const [floor, tip] = reverse ? ids.reverse() : ids;
        assert.deepEqual(world.contactLoadAt(tip, [1, 2, 3]), rest);
        assert.throws(() => world.contactLoadAt(2, [0, 0, 0]), RangeError);
        assert.throws(() => world.contactLoadAt(tip, [NaN, 0, 0]), RangeError);
        assert.throws(() => world.contactLoadAt(tip, [0, 0]), RangeError);
        world.setVelocity(tip, [1.25, -0.25, -0.125]);
        for (let step = 1; step <= 8; ++step) {
            const before = world.state(tip);
            if (step === 5) world.setVelocity(tip, [...before.velocity.slice(0, 2), 1]);
            const count = world.contacts().length;
            world.step(dt);
            const { position, orientation, velocity, angularVelocity } = world.state(tip);
            const actual = [nsc, reverse, sweepRadius, dt, step, world.time, count,
                ...position, ...orientation, ...velocity, ...angularVelocity];
            for (const id of [tip, floor]) {
                const load = world.contactLoadAt(id, world.state(id).position);
                actual.push(...load.force, ...load.torque);
            }
            const row = rows[index++];
            assert.equal(row.length, actual.length);
            assert.deepEqual(actual.slice(0, 7), row.slice(0, 7));
            for (let k = 7; k < actual.length; ++k) {
                const tolerance = k < 20 ? 1e-12 : 1e-10;
                assert.ok(Math.abs(actual[k] - row[k]) < tolerance,
                    `row ${index} field ${k}: ${actual[k]} vs ${row[k]}`);
            }
            velocity.forEach((v, axis) => {
                const old = step === 5 && axis === 2 ? 1 : before.velocity[axis];
                assert.ok(Math.abs(3 * (v - old) - dt * row[20 + axis]) < 1e-12);
            });
            if (step === 1) {
                assert.deepEqual(world.contactLoadAt(tip, before.position), world.contactLoad(tip));
                const load = world.contactLoadAt(tip, [1, 2, 3]);
                assert.throws(() => world.step(-dt), RangeError);
                assert.deepEqual(world.contactLoadAt(tip, [1, 2, 3]), load);
            }
            if (step === 8) assert.deepEqual(world.contactLoadAt(tip, position), rest);
        }
    }
}
