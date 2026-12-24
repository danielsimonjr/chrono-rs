// Prescribed Chrono_core motion, with dispatcher state restored after every step.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("./mesh-rounded-repeat.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").slice(1).map(line => line.split(","));
const shapes = {
    m: { mesh: {
        vertices: [[0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0], [0.5, 0.5, 0]],
        triangles: [[0, 1, 4], [1, 3, 4], [3, 2, 4], [2, 0, 4]], sweepRadius: 1 / 32,
    } },
    s: { radius: 0.1875 },
    c: { capsule: [0.125, 0.375] },
};
const zero = [0, 0, 0];
const scenes = new Set();
let at = 0;
while (at < rows.length) {
    const scene = rows[at].slice(0, 4);
    const order = scene[0];
    assert.equal([...order].sort().join(""), "cms");
    assert.ok(!scenes.has(scene.join()));
    scenes.add(scene.join());
    const world = await createSystem(module, zero);
    world.setMeshContactMode("scalar");
    world.setJointSolver("bb-contact");
    world.setNsc({ friction: 0, restitution: 0, recovery: 1, maxRecoverySpeed: 8 });
    for (const key of order) {
        const id = world.addBody({ ...shapes[key], mass: 2 });
        world.setInertia(id, [1, 1, 1]);
        world.setCollisionEnvelope(id, Number(scene[1 + "msc".indexOf(key)]));
        if (key === "m") world.setCollisionFilter(id, 0, 0x7fff);
        else world.setCollisionFilter(id, 1, 0x7ffd);
    }
    for (let pass = 0; pass < 12; pass++) {
        const row = rows[at];
        assert.deepEqual(row.slice(0, 4), scene);
        assert.equal(Number(row[4]), pass);
        for (const key of order) {
            const id = order.indexOf(key);
            const start = 5 + 3 * "msc".indexOf(key);
            const pose = { position: row.slice(start, start + 3).map(Number) };
            if (key === "c") pose.orientation = row.slice(14, 18).map(Number);
            world.setReferenceToWorld(id, pose);
            world.setVelocity(id, zero);
            world.setAngularVelocity(id, zero);
        }
        const hits = world.contacts();
        assert.equal(hits.length, Number(row[18]), row.join());
        for (const [i, hit] of hits.entries()) {
            const ref = rows[at + i];
            assert.equal(i, Number(ref[19]));
            assert.deepEqual([hit.a, hit.b], [order.indexOf("m"), order.indexOf(ref[20][0])], ref.join());
            const actual = [hit.depth, ...hit.pointA, ...hit.pointB, ...hit.normal];
            const expected = ref.slice(22).map(Number);
            actual.forEach((v, j) => assert.ok(Math.abs(v - expected[j]) < 1e-14,
                `row ${at+i}, component ${j}: ${v} vs ${expected[j]}`));
        }
        at += Math.max(1, hits.length);
        world.step(1 / 256);
        const saved = world.checkpoint();
        world.restore(saved);
        assert.deepEqual(world.checkpoint(), saved);
    }
}
assert.equal(scenes.size, 12);
