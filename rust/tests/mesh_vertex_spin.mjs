// Spinning tip and a moving flat or concave three-face fan. The C++ generator is src/tests/rust/mesh-vertex-spin.sh.
import assert from "node:assert/strict";
import { join } from "node:path";
import { readFile, writeFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const world = await createSystem(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const dt = 1 / 1024, sweepRadius = 1 / 32;
for (const [file, flat, resistance] of [
    ["mesh-vertex-spin.csv", false, false],
    ["mesh-vertex-flat.csv", true, false],
    ["mesh-vertex-resistance.csv", false, true],
    ["mesh-vertex-flat-resistance.csv", true, true],
]) {
    const rows = (await readFile(new URL(file, import.meta.url), "utf8"))
        .trim().split("\n").map(row => row.split(",").map(Number));

    let index = 0;
    for (const nsc of resistance ? [1] : [0, 1]) for (const reverse of [0, 1]) {
        let contacts = 0, couples = 0;
        world.reset([0, 0, 0]);
        world.setMeshContactMode("scalar");
        if (nsc) {
            world.setJointSolver("bb-contact");
            world.setNsc({ friction: 1 / 16, restitution: 0, recovery: 1, maxRecoverySpeed: 0.01 });
        } else world.setHertz(true);

        const add = lower => {
            const h = flat ? 0 : 0.5;
            const vertices = lower ? [[0,0,0], [-2,-2,h], [2,-2,h], [0,2,h]]
                : [[0.0625,0,0], [-0.2,0.2,0.25], [0.2,0.2,0.25], [0,0.375,0.375]];
            const id = world.addBody({
                mass: lower ? 5 : 3,
                position: lower ? [0, 0, 0] : [-1 / 16, 0, 2 * sweepRadius - 1 / 1024],
                mesh: { vertices, triangles: lower ? [[0,1,2], [0,2,3], [0,3,1]] : [[0,1,2], [1,3,2]], sweepRadius },
            });
            world.setCollisionEnvelope(id, 0);
            if (resistance) world.setContactResistance(id, { rolling: 1/32, spinning: 1/64 });
            world.setVelocity(id, lower ? [-0.25, 0.125, 0] : [1.25, -0.25, -0.125]);
            world.setAngularVelocity(id, lower ? [-0.125, 0.25, -0.5] : [0.5, 1, 2]);
            return id;
        };
        const ids = [add(!reverse), add(!!reverse)];
        const [plate, tip] = reverse ? ids.reverse() : ids;
        for (let step = 1; step <= 32; ++step) {
            const before = [world.state(0), world.state(1)];
            const push = step <= 12 ? 64 : -512;
            world.applyForce(plate, [0, 0, push]);
            world.applyForce(tip, [0, 0, -push]);
            // Optional Python → Wasm → native handoff, including the pending loads.
            const directory = process.env.CHRONO_RIGID_TRANSFER;
            const name = `${file}-${nsc}-${reverse}`;
            if (step === 2) {
                const data = directory
                    ? new Uint8Array(await readFile(join(directory, name + ".python")))
                    : world.checkpoint();
                world.restore(data);
                assert.deepEqual(world.checkpoint(), data);
                assert.deepEqual(world.contactReports(), []);
            }
            if (directory && step === 4)
                await writeFile(join(directory, name + ".wasm"), world.checkpoint());
            const previous = world.contactReports();
            if (step === 1) assert.deepEqual(previous, []);
            const preview = world.contacts();
            assert.deepEqual(world.contactReports(), previous);
            world.step(dt);
            const hits = world.contactReports();
            const geometry = [];
            for (const [i, { force, torque, ...hit }] of hits.entries()) {
                assert.deepEqual(hit, preview[i]);
                const { a, depth, normal, pointA, pointB, effectiveRadius } = hit;
                ++contacts;
                if (Math.hypot(...torque) > 1e-12) ++couples;
                const onTip = v => a === plate ? v : v.map(x => -x);
                geometry.push(depth, ...onTip(normal), ...(a === plate ? pointA : pointB),
                    ...(a === plate ? pointB : pointA), effectiveRadius, ...onTip(force), ...onTip(torque));
            }
            assert.equal(hits.length, preview.length);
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
            const row = rows[index++];
            assert.equal(actual.length, row.length);
            assert.deepEqual(actual.slice(0, 5), row.slice(0, 5));
            for (let k = 5; k < actual.length; ++k) {
                const load = (k >= 18 && k < 24) || (k >= 37 && k < 43) || (k - 43) % 17 >= 11;
                assert.ok(Math.abs(actual[k] - row[k]) < (load ? 1e-10 : 1e-12),
                    `row ${index} field ${k}: ${actual[k]} vs ${row[k]}`);
            }
        }
        if (resistance) assert.deepEqual([contacts, couples], flat ? [23, 16] : [61, 29]);
    }
    assert.equal(index, rows.length);
}
