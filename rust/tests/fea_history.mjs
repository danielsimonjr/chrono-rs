// Prescribed heights from src/tests/rust/fea-bullet-history.sh. The same
// four witnesses can return in a different order after the patches separate.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-bullet-history.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const upper = [[0, 1, 2], [1, 7, 2]], lower = [[3, 4, 5], [4, 6, 5]];
const radii = [1 / 32, 3 / 32], friction = 0.5;
const movable = [0, 1, 2, 7];
const xy = [[0, 0], [1 / 4, 0], [0, 1 / 4], [-1, -1], [9 / 8, -1],
    [-1, 9 / 8], [9 / 8, 9 / 8], [1 / 4, 1 / 4]];
const mesh = await createMesh(module);
xy.forEach(([x, y], i) => mesh.addNode([x, y, movable.includes(i) ? 1 / 8 : 0], !movable.includes(i)));
for (const i of movable) {
    const anchor = mesh.addNode([...xy[i], 2 + 1 / 8], true);
    mesh.addBar(i, anchor, { area: 1, density: 1, young: 2 });
}

function moveTo(height) {
    // With dt=1, the new velocity must equal the desired displacement.
    // Cancel the upward bar force and supply the change in momentum.
    movable.forEach((id, bar) => {
        const { position, velocity, mass } = mesh.node(id);
        const dv = height - position[2] - velocity[2];
        mesh.setLoad(id, [0, 0, mass * dv - mesh.bar(bar).force]);
    });
    mesh.step(1);
    xy.forEach(([x, y], i) => {
        const [a, b, z] = mesh.node(i).position;
        assert.deepEqual([a, b], [x, y]);
        assert.ok(Math.abs(z - (movable.includes(i) ? height : 0)) < 1e-14);
    });
}

const args = [upper, lower, radii, friction];
const snapshot = () => [mesh.time, ...xy.map((_, i) => mesh.node(i)), ...movable.map((_, i) => mesh.bar(i))];
assert.deepEqual(rows.map(row => row[0]), [0.1, 1, 1, 0.1, 0.1, 1, 1, 1, 0.1]);
let last;
for (const [step, row] of rows.entries()) {
    const [height, count] = row;
    assert.equal(row.length, 2 + count * 12);
    moveTo(height);
    const before = snapshot();
    const fresh = mesh.bulletSurfaceContacts(...args);
    if (step > 0) {
        // A failed query must not clear or advance the existing tracker.
        for (const invalid of [
            [upper, lower, radii, NaN],
            [upper, lower, radii, friction, [-1, 0]],
            [upper, lower, [0, 0], friction],
            [upper, [[3, 4, 5], [5, 4, 3]], radii, friction],
            [upper, [[0, 4, 5]], radii, friction],
        ]) assert.throws(() => mesh.trackedBulletSurfaceContacts(...invalid), RangeError);
    }
    // Changing friction must not reset the pair order.
    const mu = step % 2 ? 0 : friction;
    const hits = mesh.trackedBulletSurfaceContacts(upper, lower, radii, mu);
    assert.deepEqual(snapshot(), before);
    assert.equal(hits.length, count);
    assert.equal(fresh.length, count);
    for (const [i, hit] of hits.entries()) {
        const offset = 2 + 12 * i;
        assert.deepEqual(hit.first, upper[row[offset]]);
        assert.deepEqual(hit.second, lower[row[offset + 1]]);
        assert.equal(hit.friction, mu);
        const geometry = [hit.distance, ...hit.normal, ...hit.pointA, ...hit.pointB];
        geometry.forEach((x, j) => assert.ok(Math.abs(x - row[offset + 2 + j]) < 1e-13,
            `step ${step}, contact ${i}, field ${j}`));
    }
    last = hits;
}
assert.notDeepEqual(last, mesh.bulletSurfaceContacts(...args));
const before = snapshot();
mesh.clearBulletHistory();
assert.deepEqual(mesh.trackedBulletSurfaceContacts(...args), mesh.bulletSurfaceContacts(...args));
assert.deepEqual(snapshot(), before);

// Each geometric change should discard previous ordering just like an
// explicit clear. First reproduce the reordered contacts on re-entry.
for (const changed of [
    [[upper[1], upper[0]], lower, radii, friction],
    [upper, lower, [1 / 16, 1 / 16], friction],
    [upper, lower, radii, friction, [1 / 128, 0]],
]) {
    mesh.clearBulletHistory();
    for (const [height] of rows.slice(0, 4)) {
        moveTo(height);
        last = mesh.trackedBulletSurfaceContacts(...args);
    }
    assert.notDeepEqual(last, mesh.bulletSurfaceContacts(...args));
    assert.deepEqual(mesh.trackedBulletSurfaceContacts(...changed), mesh.bulletSurfaceContacts(...changed));
}
