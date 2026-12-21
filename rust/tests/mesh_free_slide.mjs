// Two moving two-face meshes. The C++ generator is src/tests/rust/mesh-free-slide.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const dt = 1 / 1024, sweepRadius = 1 / 32;
for (const seam of [false, true]) {
    const file = seam ? "mesh-free-seam.csv" : "mesh-free-slide.csv";
    const rows = (await readFile(new URL(file, import.meta.url), "utf8"))
        .trim().split("\n").map(row => row.split(",").map(Number));
    const lastSmc = seam ? 29 : 30;
    let index = 0;
    for (const nsc of [0, 1]) for (const reverse of [0, 1]) {
        world.reset([0, 0, 0]);
        world.setMeshContactMode("scalar");
        if (nsc) {
            world.setJointSolver("bb-contact");
            world.setNsc({ friction: 1 / 16, restitution: 0, recovery: 1, maxRecoverySpeed: 0.01 });
        } else world.setHertz(true);

        const add = lower => {
            const vertices = lower ? [[-2,-2,0], [2,-2,0], [-2,2,0], [2,2,0]]
                : [[0.0625,0,0], [-0.2,0.2,0.25], [0.2,0.2,0.25], [0,0.375,0.375]];
            const id = world.addBody({
                mass: lower ? 5 : 3,
                position: lower ? [0, 0, 0] : [0, seam ? -1 / 16 : -17 / 256, 2 * sweepRadius - 1 / 1024],
                mesh: { vertices, triangles: [[0,1,2], [1,3,2]], sweepRadius },
            });
            world.setCollisionEnvelope(id, 0);
            world.setVelocity(id, lower ? [-0.25, 0.125, 0] : [1.25, -0.25, -0.125]);
            return id;
        };
        const ids = [add(!reverse), add(!!reverse)];
        const [plate, tip] = reverse ? ids.reverse() : ids;
        for (let step = 1; step <= 32; ++step) {
            const before = [world.state(0), world.state(1)];
            const push = step <= 12 ? 64 : -128;
            world.applyForce(plate, [0, 0, push]);
            world.applyForce(tip, [0, 0, -push]);
            const hits = world.contacts();
            const duplicate = seam && step === 1;
            assert.equal(hits.length, Number(step <= (nsc ? 10 : lastSmc)) + Number(duplicate));
            if (duplicate) assert.deepEqual(hits[0], hits[1]);
            const geometry = [];
            for (const { a, depth, normal, pointA, pointB } of hits) {
                const p = a === plate ? pointA : pointB;
                const q = a === plate ? pointB : pointA;
                const n = a === plate ? normal : normal.map(x => -x);
                geometry.push(depth, ...n, ...p, ...q);
                const [x, y] = world.pointToLocal(plate, p);
                if (duplicate) assert.equal(x + y, 0);
                else assert.ok(!seam && step <= 4 ? x + y < -0.0004 : x + y > 0.0004);
            }
            world.step(dt);
            const actual = [nsc, reverse, step, world.time, hits.length];
            for (const id of [tip, plate]) {
                const { position, orientation, velocity, angularVelocity } = world.state(id);
                const load = world.contactLoadAt(id, position);
                actual.push(...position, ...orientation, ...velocity, ...angularVelocity, ...load.force, ...load.torque);
                // The inertia is identity. Angular impulse uses the starting COM.
                const { torque } = world.contactLoad(id);
                const mass = id === plate ? 5 : 3;
                const external = id === plate ? push : -push;
                for (let k = 0; k < 3; ++k) {
                    const impulse = dt * (load.force[k] + (k === 2 ? external : 0));
                    assert.ok(Math.abs(mass * (velocity[k] - before[id].velocity[k]) - impulse) < 1e-12);
                    assert.ok(Math.abs(angularVelocity[k] - before[id].angularVelocity[k] - dt * torque[k]) < 1e-12);
                }
            }
            actual.push(...geometry);
            assert.equal(actual[20] > 0, step <= (nsc ? 10 : 22));
            const row = rows[index++];
            assert.equal(actual.length, row.length);
            assert.deepEqual(actual.slice(0, 5), row.slice(0, 5));
            for (let k = 5; k < actual.length; ++k) {
                const load = (k >= 18 && k < 24) || (k >= 37 && k < 43);
                assert.ok(Math.abs(actual[k] - row[k]) < (load ? 1e-10 : 1e-12),
                    `row ${index} field ${k}: ${actual[k]} vs ${row[k]}`);
            }
        }
    }
    assert.equal(index, rows.length);
}
