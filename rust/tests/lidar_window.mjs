// LiDAR scan timing in the demo wall scene. See src/tests/rust/lidar-window.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, createShaftCoupledSystem } from "../web/chrono.mjs";

const source = await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const world = await createSystem(source);
const rows = (await readFile(new URL("lidar-window.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const close = (a, b, tolerance) => assert.ok(Math.abs(a - b) < tolerance, `${a} vs ${b}`);
const yaw = angle => [Math.cos(angle / 2), 0, 0, Math.sin(angle / 2)];
for (const mode of [0, 1, 2]) {
    const dt = mode === 2 ? 0.01 : 0.125;
    world.reset([0, 0, 0]);
    world.step(0.25);
    for (const [i, position] of [[0, 0, -1], [0, -10, -3], [0, 10, -3]].entries()) {
        const wall = world.addBody({ box: i ? [100, 1, 100] : [100, 100, 1], position, fixed: i !== 2 });
        world.setCollisionFilter(wall, 0, 0);
    }
    world.setVelocity(2, [0, 4, 0]);
    const mount = world.addBody();
    if (mode === 1) world.setVelocity(mount, [1, -2, 0]);
    const options = { width: 9, height: 2, fov: Math.PI, minElevation: -0.125, maxElevation: 0.125,
        position: [-4, 0, 1], mount };
    const window = world.beginScan(options);
    const dual = world.beginScan({ ...options, beam: { sampleRadius: 2, mode: "dual", horizontal: 0, vertical: 0 } });
    assert.equal(window.startTime, 0.25);
    assert.throws(() => window.finish(), RangeError);
    world.step(dt);
    if (mode === 1) {
        world.setOrientation(mount, yaw(0.375));
        world.setOrientation(2, yaw(-0.25));
    }
    const before = world.checkpoint();
    const scan = window.finish();
    const echoes = dual.finish();
    assert.deepEqual(world.checkpoint(), before);
    assert.deepEqual(echoes.columnTimes, scan.columnTimes);
    assert.deepEqual(scan.clip().columnTimes, scan.columnTimes);
    assert.equal(scan.columnTimes[0], 0.25, "first beam");
    assert.equal(scan.columnTimes[8], 0.25 + dt * 8 / 9, "last beam");
    assert.ok(scan.columnTimes[8] < world.time);
    for (let row = 0; row < 2; ++row) {
        for (let col = 0; col < 9; ++col) {
            const record = rows.shift();
            assert.deepEqual(record.slice(0, 5), [mode, row, col, Number(col === 0), Number(col === 8)]);
            close(scan.columnTimes[col], record[5], 2e-8);
            const hit = scan.hit(col, row);
            assert.equal(hit?.body ?? -1, record[6]);
            close(hit?.range ?? 0, record[7], 2e-5);
            close(hit?.intensity ?? 0, record[8], 5e-7);
            for (let k = 0; k < 3; ++k) close(hit?.point[k] ?? 0, record[9 + k], 2e-5);
            for (let j = 0; j < 2; ++j) close(echoes.hit(col, row, j)?.range ?? 0, hit?.range ?? 0, 1e-12);
        }
    }
    if (mode !== 1) {
        close(scan.hit(0).range, 9.5 / Math.cos(0.125), 1e-12);
        close(scan.hit(8).range, (9.5 + (mode === 2 ? 0.16 : 4) / 9) / Math.cos(0.125), 1e-12);
        close(world.scan(options).hit(8).range, (9.5 + 4 * dt) / Math.cos(0.125), 1e-12);
    }
}
assert.equal(rows.length, 0);
for (const invalid of [{ mount: 99 }, { width: 0 }, { rotation: [0, 0, 0, 0] }, { beam: { mode: "bad" } }]) {
    assert.throws(() => world.beginScan(invalid), RangeError);
}
const stale = world.beginScan();
world.addBody();
world.step(0.125);
assert.throws(() => stale.finish(), RangeError);

// Moving mesh, finite beam and an overlapping single-column acquisition.
// Both apertures use the same opening keys even after other sensor queries.
world.reset([0, 0, 0]);
const target = world.addBody({
    mesh: { vertices: [[0, -2, -2], [0, 2, -2], [0, 0, 2]], triangles: [[0, 1, 2]] },
    position: [3, 0, 0],
});
world.setVelocity(target, [1, 0, 0]);
const single = world.beginScan();
const multi = world.beginScan({ width: 4, beam: { sampleRadius: 2, horizontal: 0.3, vertical: 0, mode: "first" } });
world.step(0.25);
assert.equal(world.scan().hit(0).range, 3.25);
const moving = multi.finish();
for (let k = 0; k < 4; ++k) close(moving.hit(k).range, 3 + k / 16, 1e-12);
assert.equal(single.finish().hit(0).range, 3);

// A new scene with the same number of bodies must not inherit earlier keys.
const old = world.beginScan();
world.reset([0, 0, 0]);
world.addBody({ radius: 1, position: [1e15 + 8, 0, 0] });
const far = world.beginScan({ position: [1e15, 0, 0], width: 3 });
world.step(1);
assert.throws(() => old.finish(), RangeError);
assert.equal(far.finish().hit(1).range, 7);

for (const sim of [world, await createShaftCoupledSystem(source)]) {
    const scene = sim.world ?? sim;
    if (sim.world) {
        sim.train.addShaft({ inertia: 1 });
        scene.addBody({ radius: 1, position: [8, 0, 0] });
    }
    const pending = scene.beginScan();
    sim.step(0.125);
    const bytes = sim.checkpoint();
    assert.throws(() => sim.restore(bytes.slice(0, 8)));
    assert.equal(pending.finish().columnTimes.length, 1);
    sim.restore(bytes);
    assert.throws(() => pending.finish(), RangeError);
}
