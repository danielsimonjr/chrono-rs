// Bullet's inclusive manifold breaking threshold and Chrono's strict report margin.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, createShaftCoupledSystem } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const zero = [0, 0, 0], z = [0, 0, 1];
const point = { localA: zero, localB: zero, normalOnB: z };
const world = await createSystem(module);
world.setSpringDamper();

{
    const t = 1 / 8;
    const query = (x, gap, margin) => world.refreshManifoldPoint(point, { position: [x, 0, gap] }, {}, t, margin);
    // Equal normal and transverse thresholds both pass, even when the
    // Euclidean separation is larger. Reporting uses a strict f64 test.
    assert.deepEqual(query(t, t, t), { pointA: [t, 0, t], pointB: zero, distance: t,
        transverseSquared: t * t, retained: true, reported: false });
    assert.equal(query(t, t, t + Number.EPSILON).reported, true);
    assert.equal(query(t, -1, 0).reported, true);
    for (const hit of [query(t + 2 ** -26, -1, 1), query(0, t + 2 ** -26, 1)]) {
        assert.equal(hit.retained, false);
        assert.equal(hit.reported, false);
    }
    assert.equal(query(0, t + 2 ** -30, 1).distance, t);
    const touching = world.refreshManifoldPoint(point, {}, {}, 0, 0);
    assert.equal(touching.retained, true);
    assert.equal(touching.reported, false);
}

{
    // A maps (x,y,z) to (z,x,y). B initially rotates 180 degrees about Y.
    const a = { position: [10, 20, 30], orientation: [0.5, 0.5, 0.5, 0.5] };
    const b = { position: [13, 19, 32], rotation: new Float64Array([0, 0, 1, 0]) };
    const p = world.manifoldPointFromWorld([13, 21, 32], [13, 21, 32.25], new Float32Array(z), a, b);
    assert.deepEqual(p, { localA: [1, 2, 3], localB: [0, 2, -0.25], normalOnB: z });
    const first = world.refreshManifoldPoint(p, a, b, 0, 0);
    assert.deepEqual(first, { pointA: [13, 21, 32], pointB: [13, 21, 32.25], distance: -0.25,
        transverseSquared: 0, retained: true, reported: true });
    // Only the local anchors follow the new poses. The normal stays in world axes.
    const next = world.refreshManifoldPoint(p, a, { position: [13, 19, 31.75] }, 0.5, 0.5);
    assert.deepEqual(next, { pointA: [13, 21, 32], pointB: [13, 21, 31.5], distance: 0.5,
        transverseSquared: 0, retained: true, reported: false });
    next.pointA.fill(0);
    assert.deepEqual(first.pointA, [13, 21, 32]);
    assert.deepEqual(p.localA, [1, 2, 3]);
}

{
    // Measured mesh/box contact from the scalar Bullet refresh trace. A normal
    // one f32 step short of unity leaves a nonzero transverse distance.
    const a = {}, b = { position: [0.5, 0.5, 0.1484375] };
    const normal = [0, 0, -1 + 2 ** -24];
    const p = world.manifoldPointFromWorld(
        [0.59679317474365234, 0.55158287286758423, -(2 ** -28)],
        [0.59679317474365234, 0.55158287286758423, -0.039062425494194031], normal, a, b);
    assert.deepEqual(p.normalOnB, normal);
    const hit = world.refreshManifoldPoint(p, a, b, 0, 0.01);
    assert.equal(hit.distance, -0.039062418043613434);
    assert.equal(hit.transverseSquared, 2 ** -54);
    assert.equal(hit.retained, false);
    assert.equal(hit.reported, false);
    assert.equal(world.refreshManifoldPoint(p, a, b, 2 ** -27, 0.01).reported, true);
}

{
    // SyncPosition narrows the matrix entries without first rescaling a
    // near-unit quaternion. Preserve the small offset at a zero threshold.
    const s = Math.SQRT1_2 * (1 + 2 ** -32);
    const a = { orientation: [s, 0, 0, s] }, b = { position: [0, 1, 0] };
    const hit = world.refreshManifoldPoint({ ...point, localA: [1, 0, 0] }, a, b, 0, 1);
    assert.equal(hit.pointA[0], Math.fround(2 * s * s - 1));
    assert.equal(hit.retained, false);
}

for (const create of [createSystem, createShaftCoupledSystem]) {
    const sim = await create(module);
    const w = sim.world ?? sim;
    w.setSpringDamper();
    const a = w.addBody({ radius: 0.5, fixed: true });
    const b = w.addBody({ radius: 0.5, position: [0, 0, 0.875] });
    const saved = sim.checkpoint();
    const [contact] = w.contacts();
    assert.deepEqual([contact.a, contact.b].sort(), [a, b]);
    // contacts() points from A toward B. Cached normals use the opposite direction.
    const p = w.manifoldPointFromWorld(contact.pointA, contact.pointB, contact.normal.map(x => -x),
        w.state(contact.a), w.state(contact.b));
    const refreshed = w.refreshManifoldPoint(p, w.referenceFrame(contact.a), w.movingFrame(contact.b), 0, 0);
    assert.equal(refreshed.distance, -0.125);
    assert.equal(refreshed.reported, true);
    assert.deepEqual(sim.checkpoint(), saved);
}

{
    for (const value of [undefined, null, -1, NaN, Infinity, false, "0"]) {
        assert.throws(() => world.refreshManifoldPoint(point, {}, {}, value, 0), RangeError);
        assert.throws(() => world.refreshManifoldPoint(point, {}, {}, 0, value), RangeError);
    }
    for (const bad of [undefined, null, [], {}, { ...point, normalOnB: zero }, { ...point, extra: 0 },
        { ...point, normalOnB: [0, 0, 1.001] }, { ...point, localA: [NaN, 2, 3] }, { ...point, localB: [1] }]) {
        assert.throws(() => world.refreshManifoldPoint(bad, {}, {}, 0, 0), RangeError);
    }
    for (const bad of [undefined, null, [], { position: [0, 0] }, { orientation: [1, 0, 0, 1] },
        { rotation: [0, 0, 0, 0] }, { rotation: [0, 1, 0, 0], orientation: [1, 0, 0, 0] }]) {
        assert.throws(() => world.refreshManifoldPoint(point, bad, {}, 0, 0), RangeError);
        assert.throws(() => world.manifoldPointFromWorld(zero, zero, z, {}, bad), RangeError);
    }
    assert.throws(() => world.manifoldPointFromWorld(zero, zero, zero, {}, {}), RangeError);
    assert.throws(() => world.manifoldPointFromWorld([1e50, 0, 0], zero, z, {}, {}), RangeError);
    assert.throws(() => world.refreshManifoldPoint(point, {}, {}, 1e30, 0), RangeError);
}

{
    const { exports: wasm } = await WebAssembly.instantiate(module);
    for (const length of [22, 24]) {
        const start = wasm.mesh_values(length) >>> 0;
        const values = new Float64Array(wasm.memory.buffer, start, length);
        values[8] = values[12] = values[19] = 1;
        assert.equal(wasm.manifold_point_from_world(), 0);
        assert.equal(wasm.refresh_manifold_point(1, 1), 0);
    }
}
