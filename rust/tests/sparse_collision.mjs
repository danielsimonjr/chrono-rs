// Bodies without collision geometry must not change Bullet proxy or manifold order.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const floor = { fixed: true, mesh: {
    vertices: [[0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0], [0.5, 0.5, 0]],
    triangles: [[0, 1, 4], [1, 3, 4], [3, 2, 4], [2, 0, 4]], sweepRadius: 1 / 32,
} };
const box = { mass: 2, box: [0.5, 0.25, 0.375], position: [0.25, 0.5, 0.1875 + 15 / 512] };
const cylinder = { mass: 2, cylinder: [0.1875, 0.5], position: [0.68359375, 0.5, 0.25 + 15 / 512] };

async function scene(sparse) {
    const world = await createSystem(module, [0, 0, -9.81]);
    world.setMeshContactMode("scalar");
    world.setJointSolver("bb-contact");
    world.setNsc({ friction: 0.5, restitution: 0, recovery: 0, maxRecoverySpeed: 0 });
    const ids = [], empty = [];
    function spacer() {
        if (sparse) empty.push(world.addBody({ fixed: empty.length % 2 === 0, position: box.position }));
    }
    spacer();
    function add(shape) {
        const id = world.addBody(shape);
        ids.push(id);
        if (shape.box) world.setMeshBoxMargin(id, 1 / 128);
        if (shape.cylinder) world.setMeshCylinderMargin(id, 1 / 128);
        spacer();
    }
    function contacts() {
        return world.contacts().map(hit => {
            const a = ids.indexOf(hit.a), b = ids.indexOf(hit.b);
            assert.ok(a >= 0 && b >= 0);
            return { ...hit, a, b };
        });
    }
    return { world, ids, empty, add, contacts };
}

for (const fixedPair of [false, true]) {
    const dense = await scene(false);
    const sparse = await scene(true);
    const both = action => [dense, sparse].forEach(action);
    both(({ add }) => {
        add(fixedPair ? floor : box);
        add(fixedPair ? { ...box, fixed: true } : cylinder);
    });
    function advance(label) {
        const expected = dense.contacts();
        assert.deepEqual(sparse.contacts(), expected, label);
        // Only restore the sparse scene. This also checks uncommitted changes
        // to the filters and the tree prefix before insertion of a new leaf.
        const saved = sparse.world.checkpoint();
        sparse.world.restore(saved);
        assert.deepEqual(sparse.world.checkpoint(), saved, label);
        assert.deepEqual(sparse.contacts(), expected, label);
        both(({ world }) => world.step(1 / 256));
        assert.deepEqual(sparse.world.contactSolveStats(), dense.world.contactSolveStats(), label);
        for (const query of ["state", "contactLoad"]) {
            assert.deepEqual(sparse.ids.map(id => sparse.world[query](id)),
                dense.ids.map(id => dense.world[query](id)), label);
        }
        for (const id of sparse.empty) {
            const { force, torque } = sparse.world.contactLoad(id);
            assert.ok([...force, ...torque].every(v => v === 0), label);
        }
        assert.ok(Buffer.from(sparse.world.checkpoint()).includes("MT04"), label);
        return expected;
    }
    const first = advance("two colliders");
    assert.equal(first.length, fixedPair ? 0 : 1);
    both(({ add }) => add(fixedPair ? cylinder : floor));
    const mixed = advance("appended collider");
    assert.ok(mixed.length > 1);
    if (fixedPair) both(({ world, ids }) => world.setFixed(ids[1], false));
    const released = advance("active colliders");
    const mesh = fixedPair ? 0 : 2;
    assert.ok(released.some(h => h.a === mesh));
    assert.ok(released.some(h => h.a !== mesh && h.b !== mesh));
    both(({ world, ids }) => world.setCollisionFilter(ids[mesh], 0, 0));
    const direct = advance("masked floor");
    assert.ok(direct.length && direct.every(h => h.a !== mesh && h.b !== mesh));
    both(({ world, ids }) => world.setCollisionFilter(ids[mesh], 0, 0xffff));
    assert.ok(advance("rebound floor").some(h => h.a === mesh));
    advance("persistent contacts");
}
