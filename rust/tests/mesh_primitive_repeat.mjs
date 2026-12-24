// Replay prescribed Chrono_core placements, restoring the dispatcher after each step.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("./mesh-primitive-repeat.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").slice(1).map(line => line.split(","));
const zero = [0, 0, 0];
let at = 0;
let contacts = 0;
for (let scene = 0; scene < 16; scene++) {
    const [kind, offset, reverse, margin, floorEnvelope, probeEnvelope] = rows[at];
    const mesh = {
        vertices: [[0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0], [0.5 + Number(offset) / 32, 0.5, 0]],
        triangles: [[0, 1, 4], [1, 3, 4], [3, 2, 4], [2, 0, 4]], sweepRadius: 1 / 32,
    };
    const box = kind === "box";
    const shape = box ? { box: [0.5, 0.25, 0.375] } : { cylinder: [0.1875, 0.5] };
    const bodies = [{ fixed: true, mesh }, { ...shape, mass: 2 }];
    const id = 1 - Number(reverse);
    const world = await createSystem(module, zero);
    world.setMeshContactMode("scalar");
    world.setJointSolver("bb-contact");
    world.setNsc({ friction: 0, restitution: 0, recovery: 1, maxRecoverySpeed: 8 });
    for (const body of id ? bodies : bodies.reverse()) world.addBody(body);
    world.setInertia(id, [1, 1, 1]);
    world.setCollisionEnvelope(1 - id, Number(floorEnvelope));
    world.setCollisionEnvelope(id, Number(probeEnvelope));
    if (box) world.setMeshBoxMargin(id, Number(margin));
    else world.setMeshCylinderMargin(id, Number(margin));
    for (let call = 0; call < 10; call++) {
        const [pass, x, count] = rows[at].slice(6, 9).map(Number);
        assert.equal(pass, call);
        const z = (box ? 0.1875 : 0.25) + 1 / 32 - 1 / 512 + Number(call === 4);
        world.setReferenceToWorld(id, { position: [x, 0.5, z] });
        world.setVelocity(id, zero);
        world.setAngularVelocity(id, zero);
        const hits = world.contacts();
        assert.equal(hits.length, count, rows[at].join(","));
        for (const [i, hit] of hits.entries()) {
            assert.deepEqual([hit.a, hit.b], [1 - id, id]);
            const expected = rows[at + i].slice(11).map(Number);
            const actual = [hit.depth, ...hit.pointA, ...hit.pointB, ...hit.normal];
            actual.forEach((v, j) => assert.ok(Math.abs(v - expected[j]) < 1e-14,
                `row ${at+i}, component ${j}: ${v} vs ${expected[j]}`));
        }
        contacts += count;
        at += Math.max(count, 1);
        world.step(1 / 256);
        const saved = world.checkpoint();
        world.restore(saved);
        assert.deepEqual(world.checkpoint(), saved);
    }
}
assert.equal(at, rows.length);
assert.equal(contacts, 504);
