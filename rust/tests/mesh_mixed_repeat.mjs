// Replay prescribed Chrono_core placements, restoring the dispatcher after each step.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("./mesh-mixed-repeat.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").slice(1).map(line => line.split(","));
const zero = [0, 0, 0];
let at = 0;
const mesh = {
    vertices: [[0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0], [0.5, 0.5, 0]],
    triangles: [[0, 1, 4], [1, 3, 4], [3, 2, 4], [2, 0, 4]], sweepRadius: 1 / 32,
};
const bodies = {
    m: { fixed: true, mesh },
    b: { mass: 2, box: [0.5, 0.25, 0.375] },
    c: { mass: 2, cylinder: [0.1875, 0.5] },
};
const orders = new Set();
while (at < rows.length) {
    const order = rows[at][0];
    assert.equal([...order].sort().join(""), "bcm");
    orders.add(order);
    const world = await createSystem(module, zero);
    world.setMeshContactMode("scalar");
    world.setJointSolver("bb-contact");
    world.setNsc({ friction: 0, restitution: 0, recovery: 1, maxRecoverySpeed: 8 });
    for (const key of order) {
        const id = world.addBody(bodies[key]);
        if (key !== "m") world.setInertia(id, [1, 1, 1]);
        if (key === "m") world.setCollisionFilter(id, 0, 0x7fff);
        else world.setCollisionFilter(id, 1, 0x7ffd);
    }
    function place(kind, x, halfHeight) {
        const id = order.indexOf(kind);
        world.setReferenceToWorld(id, { position: [x, 0.5, halfHeight + 1 / 32 - 1 / 512] });
        world.setVelocity(id, zero);
        world.setAngularVelocity(id, zero);
    }
    for (let pass = 0; pass < 9; pass++) {
        const [call, boxX, cylinderX, count] = rows[at].slice(1, 5).map(Number);
        assert.equal(call, pass);
        place("b", boxX, 0.1875);
        place("c", cylinderX, 0.25);
        const hits = world.contacts();
        assert.equal(hits.length, count);
        for (const hit of hits) {
            const row = rows[at++];
            assert.equal(row[0], order);
            assert.deepEqual([hit.a, hit.b], [order.indexOf("m"), order.indexOf(row[6][0])], row.join(","));
            const expected = row.slice(8).map(Number);
            const actual = [hit.depth, ...hit.pointA, ...hit.pointB, ...hit.normal];
            actual.forEach((v, j) => assert.ok(Math.abs(v - expected[j]) < 1e-14,
                `row ${at}, component ${j}: ${v} vs ${expected[j]}`));
        }
        world.step(1 / 256);
        const saved = world.checkpoint();
        world.restore(saved);
        assert.deepEqual(world.checkpoint(), saved);
    }
}
assert.equal(orders.size, 6);
