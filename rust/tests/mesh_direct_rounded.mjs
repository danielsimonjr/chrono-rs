// Replay the Chrono_core rounded primitive pairs with a mesh in the same tree.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("./mesh-direct-rounded.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").slice(1).map(line => line.split(","));
const zero = [0, 0, 0];
const mesh = {
    vertices: [[0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0], [0.5, 0.5, 0]],
    triangles: [[0, 1, 4], [1, 3, 4], [3, 2, 4], [2, 0, 4]], sweepRadius: 1 / 32,
};
const shapes = {
    sphere: { radius: 0.125 },
    capsule: { capsule: [0.125, 0.375] },
    box: { box: [0.5, 0.375, 0.5] },
    cylinder: { cylinder: [0.25, 0.5] },
};

const scenes = new Set();
let at = 0;
while (at < rows.length) {
    const scene = rows[at].slice(0, 4);
    const [pair, reverse, envelopeA, envelopeB] = scene;
    const [rounded, other] = pair.split("-");
    assert.ok(!scenes.has(scene.join()));
    scenes.add(scene.join());
    const main = await createSystem(module, zero);
    main.setMeshContactMode("scalar");
    main.setJointSolver("bb-contact");
    main.setNsc({ friction: 0, restitution: 0, recovery: 1, maxRecoverySpeed: 8 });
    const floor = main.addBody({ fixed: true, position: [0, 0, -4], mesh });
    main.setCollisionFilter(floor, 0, 0x7fff);
    function add(shape, envelope) {
        const id = main.addBody({ ...shapes[shape], mass: 2 });
        main.setInertia(id, [1, 1, 1]);
        main.setCollisionFilter(id, 0, 0x7fff);
        main.setCollisionEnvelope(id, Number(envelope));
        return id;
    }
    const [a, b] = reverse === "1"
        ? [add(other, envelopeB), add(rounded, envelopeA)].reverse()
        : [add(rounded, envelopeA), add(other, envelopeB)];
    if (other === "box") main.setMeshBoxMargin(b, 1 / 128);
    else main.setMeshCylinderMargin(b, 1 / 128);

    const replay = await createSystem(module, zero);
    replay.restore(main.checkpoint());
    for (let pass = 0; pass < 12; pass++) {
        const row = rows[at];
        const where = `${scene.join()} pass ${pass}`;
        assert.deepEqual(row.slice(0, 4), scene, where);
        assert.equal(Number(row[4]), pass, where);
        const count = Number(row[12]);
        for (const world of [main, replay]) {
            world.setReferenceToWorld(a, {
                position: row.slice(5, 8).map(Number),
                orientation: row.slice(8, 12).map(Number),
            });
            world.setReferenceToWorld(b, { position: zero, orientation: [1, 0, 0, 0] });
            for (const id of [a, b]) {
                world.setVelocity(id, zero);
                world.setAngularVelocity(id, zero);
            }
            const hits = world.contacts();
            assert.equal(hits.length, count, where);
            if (!hits.length) assert.equal(Number(row[13]), -1, where);
            for (const [i, hit] of hits.entries()) {
                const ref = rows[at + i];
                assert.deepEqual(ref.slice(0, 13), row.slice(0, 13), where);
                assert.equal(Number(ref[13]), i, where);
                // Chrono's fixture lists the sphere or capsule first.
                assert.deepEqual([hit.a, hit.b], [b, a], where);
                const actual = [hit.depth, ...hit.pointB, ...hit.pointA, ...hit.normal.map(x => -x)];
                const expected = ref.slice(14).map(Number);
                actual.forEach((v, j) => assert.ok(Math.abs(v - expected[j]) < 1e-14,
                    `${where}, hit ${i}, component ${j}: ${v} vs ${expected[j]}`));
            }
            world.step(1 / 256);
        }
        at += Math.max(1, count);
        const saved = main.checkpoint();
        assert.deepEqual(replay.checkpoint(), saved, where);
        replay.restore(saved);
        assert.deepEqual(replay.checkpoint(), saved, where);
    }
}
assert.equal(scenes.size, 12);
