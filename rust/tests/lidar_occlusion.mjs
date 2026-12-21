// ChVulkanRTScene host BVH and ray traversal, src/tests/rust/lidar-occlusion.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const source = await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const world = await createSystem(source);
const rows = (await readFile(new URL("lidar-occlusion.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
assert.equal(rows.length, 4 * 21 * 3);

function panel(x, y, halfY, halfZ) {
    const vertices = [], triangles = [];
    for (let k = 0; k < 3; ++k) {
        for (let j = 0; j < 5; ++j) {
            vertices.push([0, halfY * (j / 2 - 1), halfZ * (k - 1)]);
            if (j < 4 && k < 2) {
                const i = 5 * k + j;
                triangles.push([i, i + 1, i + 5], [i + 1, i + 6, i + 5]);
            }
        }
    }
    return { mesh: { vertices, triangles }, position: [x, y, 0] };
}
const yaw = angle => [Math.cos(angle / 2), 0, 0, Math.sin(angle / 2)];
const options = { width: 21, height: 3, fov: 1.125, minElevation: -0.140625, maxElevation: 0.140625, far: 7 };
for (const reverse of [false, true]) {
    world.reset([0, 0, 0]);
    world.step(0.25);
    const bodies = [
        panel(9, 0, 3.5, 1.5),
        panel(4.5, 0.875, 1, 0.75),
        { box: [0.25, 0.5, 1], position: [3, 1.25, 0] },
        panel(2, -0.625, 0.25, 0.25),
        { radius: 0.625, position: [5, -2, 0] },
    ];
    const id = i => reverse ? 4 - i : i;
    for (const body of reverse ? bodies.reverse() : bodies)
        world.setCollisionFilter(world.addBody(body), 0, 0);
    world.setVelocity(id(1), [0, -12, 0]);
    world.setVelocity(id(3), [0, 10, 0]);
    const first = world.scanHost(options);
    const window = world.beginScan({ ...options, far: 10.5 });
    world.step(0.125);
    world.setOrientation(id(1), yaw(-0.5));
    world.setOrientation(id(3), yaw(0.375));
    const before = world.checkpoint();
    const moving = window.finish();
    const last = world.scanHost(options);
    const clipped = world.scanHost({ ...options, near: 2.875 });
    assert.deepEqual(world.checkpoint(), before);
    const scans = [first, moving, last, clipped];
    for (const [mode, row, col, t, body, range, intensity, ...point] of rows) {
        const time = mode === 0 ? window.startTime : mode === 1 ? moving.columnTimes[col] : world.time;
        assert.ok(Math.abs(time - t) < 2e-8);
        const hit = scans[mode].hit(col, row);
        const label = `mode ${mode}, column ${col}, row ${row}`;
        assert.equal(hit ? id(hit.body) : -1, body, label);
        if (!hit) continue;
        const expected = [range, intensity, ...point];
        const tol = mode === 1 ? 1e-6 : 1e-12;
        for (const [i, value] of [hit.range, hit.intensity, ...hit.point].entries())
            assert.ok(Math.abs(value - expected[i]) < tol, `${label}: ${value} vs ${expected[i]}`);
    }
    // Closest opaque panel remains an occluder in the host path, even when clipped.
    const ordinary = world.scan({ ...options, near: 2.875 });
    assert.ok(rows.some(([mode, r, c, , body]) => mode === 2 && body === 3 &&
        !clipped.hit(c, r) && ordinary.hit(c, r)?.body === id(2)));
}

world.reset([0, 0, 0]);
world.addBody(panel(2, 0, 1, 1));
world.addBody(panel(5, 0, 1, 1));
assert.equal(world.scanHost({ near: 2, far: 3 }).hit(0).body, 0);
assert.equal(world.scanHost({ near: 2.5, far: 4 }).hit(0), null);
assert.equal(world.scanHost({ near: 2.5, far: 4, mount: 0, position: [-2, 0, 0] }).hit(0).body, 1);
for (const bad of [{ far: Number.MAX_VALUE }, { beam: {} }, { near: 1, far: 1 }, { mount: 2 }])
    assert.throws(() => world.scanHost(bad), RangeError);
