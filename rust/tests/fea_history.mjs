// Prescribed heights from src/tests/rust/fea-bullet-history.sh. The same
// four witnesses can return in a different order after the patches separate.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
async function fixture(name) {
    const csv = await readFile(new URL(name, import.meta.url), "utf8");
    return csv.trim().split("\n").map(line => line.split(",").map(Number));
}

const upper = [[0, 1, 2], [1, 7, 2]], lower = [[3, 4, 5], [4, 6, 5]];
const radii = [1 / 32, 3 / 32], friction = 0.5;
const movable = [0, 1, 2, 7];
const xy = [[0, 0], [1 / 4, 0], [0, 1 / 4], [-1, -1], [9 / 8, -1],
    [-1, 9 / 8], [9 / 8, 9 / 8], [1 / 4, 1 / 4]];
async function scene(count) {
    const mesh = await createMesh(module);
    const patches = Array.from({ length: count }, (_, i) => i);
    const shifted = faces => patches.flatMap(k => faces.map(face => face.map(id => id + k * xy.length)));
    const bars = [];
    for (const k of patches) {
        xy.forEach(([x, y], i) => {
            const fixed = !movable.includes(i);
            const id = mesh.addNode([x + 4 * k, y, fixed ? 0 : 0.1], fixed);
            if (!fixed) bars.push({ id, k });
        });
    }
    for (const { id } of bars) {
        const [x, y] = mesh.node(id).position;
        const anchor = mesh.addNode([x, y, 2.1], true);
        mesh.addBar(id, anchor, { area: 1, density: 1, young: 2 });
    }

    function moveTo(...heights) {
        // With dt=1, the new velocity must equal the desired displacement.
        // Cancel the upward bar force and supply the change in momentum.
        bars.forEach(({ id, k }, bar) => {
            const { position, velocity, mass } = mesh.node(id);
            const dv = heights[k] - position[2] - velocity[2];
            mesh.setLoad(id, [0, 0, mass * dv - mesh.bar(bar).force]);
        });
        mesh.step(1);
        for (const k of patches) {
            xy.forEach(([x, y], i) => {
                const [a, b, z] = mesh.node(k * xy.length + i).position;
                assert.deepEqual([a, b], [x + 4 * k, y]);
                assert.ok(Math.abs(z - (movable.includes(i) ? heights[k] : 0)) < 1e-14);
            });
        }
    }
    return { mesh, moveTo, top: shifted(upper), bottom: shifted(lower) };
}

function checkReport(step, row, top, bottom, mu, hits) {
    const countColumn = top.length / 2; // One prescribed height per two-triangle patch.
    assert.equal(hits.length, row[countColumn]);
    assert.equal(row.length, countColumn + 1 + 12 * hits.length);
    for (const [i, hit] of hits.entries()) {
        const offset = countColumn + 1 + 12 * i;
        const label = `step ${step}, contact ${i}`;
        assert.deepEqual(hit.first, top[row[offset]], label);
        assert.deepEqual(hit.second, bottom[row[offset + 1]], label);
        assert.equal(hit.friction, mu);
        const geometry = [hit.distance, ...hit.normal, ...hit.pointA, ...hit.pointB];
        geometry.forEach((x, j) => assert.ok(Math.abs(x - row[offset + 2 + j]) < 1e-13,
            `${label}, field ${j}`));
    }
}

const rows = await fixture("fea-bullet-history.csv");
const { mesh, moveTo } = await scene(1);
const args = [upper, lower, radii, friction];
const snapshot = () => [mesh.time, ...xy.map((_, i) => mesh.node(i)), ...movable.map((_, i) => mesh.bar(i))];
assert.deepEqual(rows.map(row => row[0]), [0.1, 1, 1, 0.1, 0.1, 1, 1, 1, 0.1]);
let last;
for (const [step, row] of rows.entries()) {
    const [height, count] = row;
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
    assert.equal(fresh.length, count);
    checkReport(step, row, upper, lower, mu, hits);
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

// Drive five pairs of patches independently while keeping one tracker.
// Compare the global report order, including gaps between active patches.
const array = await scene(5);
const passes = await fixture("fea-bullet-array.csv");
assert.equal(passes.length, 12);
for (const [step, row] of passes.entries()) {
    const heights = row.slice(0, 5);
    heights.forEach((height, k) => {
        const phase = (step + k) % 5;
        assert.equal(height, step > 0 && (phase === 1 || phase === 2) ? 1 : 0.1);
    });
    if (step > 0) array.moveTo(...heights);
    const hits = array.mesh.trackedBulletSurfaceContacts(array.top, array.bottom, radii, friction);
    checkReport(step, row, array.top, array.bottom, friction, hits);
}
