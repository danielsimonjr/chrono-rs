// Replay prescribed Chrono_core placements, restoring the dispatcher after each step.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

// The generator of this scene uses no envelope and no margin unless a case sets them.
function addSharp(world, spec = {}) {
    const id = world.addBody(spec);
    world.setCollisionEnvelope(id, 0);
    if (spec.box !== undefined) world.setMeshBoxMargin(id, 0);
    if (spec.cylinder !== undefined) world.setMeshCylinderMargin(id, 0);
    return id;
}

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const zero = [0, 0, 0];
const mesh = {
    vertices: [[0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0], [0.5, 0.5, 0]],
    triangles: [[0, 1, 4], [1, 3, 4], [3, 2, 4], [2, 0, 4]], sweepRadius: 1 / 32,
};
const bodies = {
    m: { fixed: true, mesh },
    b: { mass: 2, box: [0.5, 0.25, 0.375] },
    c: { mass: 2, cylinder: [0.1875, 0.5] },
};
const boxes = { m: bodies.m, a: bodies.b, b: { mass: 2, box: [0.375, 0.375, 0.5] } };
const cylinders = { m: bodies.m, a: { mass: 2, cylinder: [0.25, 0.375] }, b: bodies.c };

async function replay(name, passes, shapes = bodies, anchors = false) {
    const file = `./mesh-mixed-${name}.csv`;
    const direct = name !== "repeat";
    const same = shapes !== bodies;
    const first = same ? "a" : "b";
    const second = same ? "b" : "c";
    const csv = await readFile(new URL(file, import.meta.url), "utf8");
    const rows = csv.trim().split("\n").slice(1).map(line => line.split(","));
    let at = 0;
    const orders = new Set();
    while (at < rows.length) {
        const order = rows[at][0];
        const rotated = same && rows[at][1] === "1";
        assert.equal([...order].sort().join(""), same ? "abm" : "bcm");
        orders.add(order + rotated);
        const world = await createSystem(module, zero);
        world.setMeshContactMode("scalar");
        world.setJointSolver("bb-contact");
        world.setNsc({ friction: 0, restitution: 0, recovery: 1, maxRecoverySpeed: 8 });
        // Match mesh-mixed-direct.sh --anchors. The CSV labels colliders
        // by shape while the API uses IDs for all bodies, including anchors.
        const body = {};
        if (anchors) addSharp(world, { fixed: true });
        for (const key of order) {
            const id = addSharp(world, shapes[key]);
            body[key] = id;
            if (anchors) addSharp(world, { fixed: true });
            if (key !== "m") world.setInertia(id, [1, 1, 1]);
            if (direct && shapes[key].box) world.setMeshBoxMargin(id, 1 / 128);
            if (direct && shapes[key].cylinder) world.setMeshCylinderMargin(id, 1 / 128);
            if (direct || key === "m") world.setCollisionFilter(id, 0, 0x7fff);
            else world.setCollisionFilter(id, 1, 0x7ffd);
        }
        function place(kind, x, y, halfHeight) {
            const id = body[kind];
            const pose = { position: [x, y, halfHeight + 1 / 32 - 1 / 512] };
            if (rotated && kind === second) {
                const c = Math.cos(0.125 / 2), s = Math.sin(0.125 / 2);
                pose.orientation = shapes[second].box ? [c, 0, 0, s] : [c, 0, s, 0];
            }
            world.setReferenceToWorld(id, pose);
            world.setVelocity(id, zero);
            world.setAngularVelocity(id, zero);
        }
        for (let pass = 0; pass < passes; pass++) {
            const start = same ? 2 : 1;
            const [call, firstX, secondX, secondY] = rows[at].slice(start, start + 4).map(Number);
            const countIndex = start + (direct ? 4 : 3);
            const count = Number(rows[at][countIndex]);
            assert.equal(call, pass);
            place(first, firstX, 0.5, 0.1875);
            place(second, secondX, direct ? secondY : 0.5, 0.25);
            const hits = world.contacts();
            assert.equal(hits.length, count, rows[at].join(","));
            for (const hit of hits) {
                const row = rows[at++];
                assert.equal(row[0], order);
                const pair = direct ? row[countIndex + 2] : "m" + row[6][0];
                assert.deepEqual([hit.a, hit.b], [...pair].map(k => body[k]), row.join(","));
                const expected = row.slice(countIndex + 4).map(Number);
                const actual = [hit.depth, ...hit.pointA, ...hit.pointB, ...hit.normal];
                actual.forEach((v, j) => assert.ok(Math.abs(v - expected[j]) < 1e-14,
                    `row ${at}, component ${j}: ${v} vs ${expected[j]}`));
            }
            world.step(1 / 256);
            const saved = world.checkpoint();
            if (anchors) assert.ok(Buffer.from(saved).includes("MT04"));
            if (name === "direct") {
                // The direct proxy survives separation at passes 5 and 9,
                // even though its cached points have all been released.
                const bytes = Buffer.from(saved);
                const pairs = bytes.indexOf("MD01");
                assert.ok(pairs >= 0);
                assert.equal(bytes.readUInt32LE(pairs + 4), pass === 0 ? 2 : 3);
                const points = bytes.indexOf("PD01");
                const expected = [0, 1, 1, 1, 1, 0, 1, 2, 2, 0, 1][pass];
                assert.equal(points < 0 ? 0 : bytes.readUInt32LE(points + 16), expected);
            }
            world.restore(saved);
            assert.deepEqual(world.checkpoint(), saved);
        }
        if (same) {
            // Reinsert the older probe so that its proxy is now last.
            // A pending edit must survive restore without swapping the API IDs.
            const ids = [body[first], body[second]].sort((a, b) => a - b);
            world.setCollisionFilter(ids[0], 0, 1);
            world.restore(world.checkpoint());
            place(first, 0.25, 0.5, 0.1875);
            place(second, 0.68359375, 0.5, 0.25);
            const directHits = world.contacts().filter(h => h.a !== body.m);
            assert.ok(directHits.length > 0);
            for (const hit of directHits) {
                assert.deepEqual([hit.a, hit.b], ids);
                assert.ok(hit.normal[0] * (body[first] === ids[0] ? 1 : -1) > 0.9);
            }
            world.step(1 / 256);
            const rebound = world.checkpoint();
            world.restore(rebound);
            assert.deepEqual(world.checkpoint(), rebound);
        }
    }
    assert.equal(orders.size, same ? 12 : 6);
}

await replay("repeat", 9);
for (const anchors of [false, true]) {
    await replay("direct", 11, bodies, anchors);
    await replay("jump", 5, bodies, anchors);
    await replay("cylinders", 11, cylinders, anchors);
    await replay("boxes", 11, boxes, anchors);
}

// Direct call 6 without the mesh. The side overlaps the face by exactly 1/256 m.
{
    const world = await createSystem(module, zero);
    world.setJointSolver("bb-contact");
    const box = addSharp(world, { ...bodies.b, position: [0.75, 0.5, 0.1875 + 15 / 512] });
    const wheel = addSharp(world, { ...bodies.c, position: [0.31640625, 0.5, 0.25 + 15 / 512] });
    world.setMeshBoxMargin(box, 1 / 128);
    world.setMeshCylinderMargin(wheel, 1 / 128);
    assert.equal(world.boxCylinderFaces(), false);
    assert.throws(() => world.setBoxCylinderFaces(1));
    assert.equal(world.contacts()[0].depth, -0.0038329369854182005);
    const stock = world.checkpoint();
    world.setBoxCylinderFaces(true);
    const saved = world.checkpoint();
    assert.equal(saved.length, stock.length + 4);
    world.restore(stock);
    assert.equal(world.boxCylinderFaces(), false);
    world.restore(saved);
    assert.equal(world.boxCylinderFaces(), true);
    assert.equal(world.contacts()[0].depth, -1 / 256);
    world.setBoxCylinderFaces(false);
    assert.deepEqual(world.checkpoint(), stock);
}
