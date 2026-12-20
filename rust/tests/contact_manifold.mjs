// Refresh and replacement in a four-point scalar contact manifold.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, createShaftCoupledSystem } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const world = await createSystem(module);
const entry = (x, y = 0, distance = 0) => ({ localA: [x, y, 0], localB: [x, y, 0], normalOnB: [0, 0, 1], distance });
const update = (points, candidate, t = 0) => world.updateContactManifold(points, {}, {}, candidate, t);

{
    // A depth exactly at the threshold is accepted, but an anchor at
    // exactly that separation occupies a new slot. Ties prefer slot zero.
    const t = 0.125;
    assert.deepEqual(update([], null), []);
    assert.deepEqual(update([], entry(1, 0, t + 2 ** -26), t), []);
    const points = update([entry(0)], entry(t, 0, t), t);
    assert.deepEqual(points, [entry(0), entry(t)]);
    const moved = update(points, entry(t / 2), t);
    assert.deepEqual(moved, [entry(t / 2), entry(t)]);
    moved[1].localA.fill(42);
    assert.deepEqual(points, [entry(0), entry(t)]);
}

{
    // The area heuristic would evict the far corner. Its previous depth
    // protects that slot only if it is deeper than the incoming point.
    const square = [entry(0), entry(1), entry(0, 1), entry(1, 1, -1)];
    const center = entry(0.25, 0.25);
    assert.deepEqual(update(square, { ...center, distance: -0.5 }),
        [center, entry(1), entry(0, 1), entry(1, 1)]);
    assert.deepEqual(update(square, { ...center, distance: -2 }),
        [entry(0), entry(1), entry(0, 1), center]);
    assert.equal(square[3].distance, -1);

    // A failed transverse test removes the second slot by moving the
    // already-refreshed last point into its place.
    const stale = { ...entry(1), localB: [1.5, 0, 0] };
    assert.deepEqual(update([square[0], stale, ...square.slice(2)], null),
        [entry(0), entry(1, 1), entry(0, 1)]);
}

for (const create of [createSystem, createShaftCoupledSystem]) {
    const sim = await create(module);
    const w = sim.world ?? sim;
    const id = w.addBody({ position: [1, 2, 3] });
    w.setOrientation(id, [0.5, 0.5, 0.5, 0.5]);
    const saved = sim.checkpoint();
    const a = w.state(id), b = { position: [4, 3, 5.125] };
    const p = { localA: new Float32Array([1, 2, 3]), localB: [0, 0, 0],
        normalOnB: new Float64Array([0, 0, 1]), distance: -0.25 };
    const result = w.updateContactManifold([], a, b, p, 0);
    assert.deepEqual(result, [{ localA: [1, 2, 3], localB: [0, 0, 0], normalOnB: [0, 0, 1], distance: -0.125 }]);
    assert.equal(w.refreshManifoldPoint(result[0], a, b, 0, 0).distance, -0.125);
    assert.deepEqual(w.updateContactManifold(result, a, { position: [4, 3, 4.5] }, null, 0), []);
    assert.deepEqual(sim.checkpoint(), saved);
    assert.equal(p.distance, -0.25);
}

{
    const p = entry(0), points = [p], saved = world.checkpoint();
    for (const bad of [null, undefined, {}, new Array(1), new Array(5).fill(p)]) {
        assert.throws(() => update(bad, null), RangeError);
    }
    for (const bad of [undefined, false, {}, { ...p, distance: undefined }, { ...p, distance: "0" },
        { ...p, distance: NaN }, { ...p, distance: 1e40 }, { ...p, localA: [1, 2] },
        { ...p, localB: [0, 1e45, 2] }, { ...p, normalOnB: [0, 0, 0] }, { ...p, extra: 0 }]) {
        assert.throws(() => update([bad], null), RangeError);
        assert.throws(() => update(points, bad), RangeError);
    }
    for (const bad of [null, undefined, -1, NaN, Infinity, 1e30, "1"]) {
        assert.throws(() => world.updateContactManifold([], {}, {}, null, bad), RangeError);
    }
    for (const bad of [null, { orientation: [2, 0, 0, 0] }, { position: [NaN, 0, 1] }]) {
        assert.throws(() => world.updateContactManifold([], bad, {}, null, 0), RangeError);
        assert.throws(() => world.updateContactManifold(points, {}, bad, p, 0), RangeError);
    }
    assert.deepEqual(points, [entry(0)]);
    assert.deepEqual(world.checkpoint(), saved);
}

{
    const { exports: wasm } = await WebAssembly.instantiate(module);
    const pose = [0, 0, 0, 1, 0, 0, 0];
    const start = wasm.mesh_values(14) >>> 0;
    new Float64Array(wasm.memory.buffer, start, 14).set([...pose, ...pose]);
    for (const [count, candidate] of [[1, 0], [0, 1], [0, 2], [5, 0], [-1, 0]]) {
        assert.equal(wasm.update_contact_manifold(count, candidate, 0), -1);
    }
    assert.equal(wasm.update_contact_manifold(0, 0, 0), 0);
}
