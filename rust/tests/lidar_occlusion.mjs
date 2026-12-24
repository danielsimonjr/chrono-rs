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
// One scan in Wasm returns at most 2^19 returns: the largest scans of each export stay below 96 MiB of memory, and
// one more beam is refused, also by the raw exports (at the native limit of 2^21 rays a scan took 194 MiB).
{
    let memory;
    const instantiate = WebAssembly.instantiate;
    WebAssembly.instantiate = async (...args) => {
        const result = await instantiate(...args);
        memory = (result.exports ?? result.instance.exports).memory;
        return result;
    };
    const big = await createSystem(source);
    WebAssembly.instantiate = instantiate;
    big.addBody({ mass: 1, position: [5, 0, 0], radius: 1 });
    const most = { width: 1024, height: 512, fov: 1, far: 10 };
    assert.equal(big.scan(most).data.length, 6 * 2 ** 19);
    assert.equal(big.scanHost(most).data.length, 6 * 2 ** 19);
    assert.equal(big.scan({ ...most, height: 256, beam: { mode: "dual" } }).data.length, 6 * 2 ** 19);
    // A multi-sample beam traces nine samples per beam: 2^21 samples in all.
    assert.equal(big.scan({ width: 456, height: 511, fov: 1, far: 10, beam: { sampleRadius: 2 } }).data.length,
        6 * 456 * 511);
    // The point cloud and the clip of the largest scan, the most memory of these calls (94 MiB measured).
    const frame = big.scan(most);
    frame.pointCloud();
    frame.clip({});
    assert.ok(memory.buffer.byteLength < 96 * 2 ** 20, `${memory.buffer.byteLength / 2 ** 20} MiB`);
    for (const bad of [{ ...most, height: 513 }, { ...most, beam: { mode: "dual" } }]) {
        assert.throws(() => big.scan(bad), RangeError);
    }
    assert.throws(() => big.scanHost({ ...most, height: 513 }), RangeError);
    assert.throws(() => big.radar({ ...most, height: 513 }), RangeError);
    // The raw export refuses one beam more by itself: scan(width, height, fov, low, high, near, far, x, y, z, w, qx,
    // qy, qz, mount) on an empty world.
    const { exports: raw } = await WebAssembly.instantiate(await WebAssembly.compile(source), {});
    assert.ok(raw.reset(0, 0, 0));
    assert.equal(raw.scan(1024, 512, 1, 0, 0, 0.01, 10, 0, 0, 0, 1, 0, 0, 0, -1), 6 * 2 ** 19);
    assert.equal(raw.scan(1024, 513, 1, 0, 0, 0.01, 10, 0, 0, 0, 1, 0, 0, 0, -1), 0);
    assert.ok(raw.memory.buffer.byteLength < 96 * 2 ** 20);
}
console.log("lidar returns of one Wasm scan: at most 2^19");
