// Settings of ChCollisionSystemBullet against compiled C++ (src/tests/rust/bullet-settings.sh) through Wasm: the
// scenes, rows and tolerance of bullet_settings.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("bullet-settings.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(line => line.split(",").map(Number));
const kind = k => rows.filter(r => r[0] === k);
const TOLERANCE = 2.2e-15;
const ball = { mass: 1, position: [0.1, 0.2, 0.5], radius: 0.25 };

async function scene() {
    const world = await createSystem(module, [0, 0, 0]);
    world.setMeshContactMode("scalar");
    world.setJointSolver("chrono-psor");
    world.setNsc({});
    world.addBody({ mass: 1, box: [2, 2, 0.5], fixed: true });
    return { world, id: world.addBody(ball) };
}

{
    const { world } = await scene();
    const lines = kind(0), contacts = kind(1);
    assert.deepEqual([lines.length, contacts.length], [96, 4]);
    assert.equal(world.contactBreakingThreshold(), 0.004);
    contacts.forEach((row, k) => {
        world.setContactBreakingThreshold(row[1]);
        assert.equal(world.contactBreakingThreshold(), row[1]);
        const drawn = world.collisionLines(2).map(l => [0, row[1], ...l.from, ...l.to, ...l.color]);
        assert.deepEqual(drawn, lines.slice(24 * k, 24 * k + 24));
        const hits = world.contacts();
        assert.equal(hits.length, row[2]);
        const points = [hits[0].pointA, hits[0].pointB], expected = [row.slice(3, 6), row.slice(6, 9)];
        const error = p => Math.max(...p.flatMap((v, i) => v.map((x, j) => Math.abs(x - expected[i][j]))));
        assert.ok(Math.min(error(points), error([points[1], points[0]])) <= TOLERANCE);
        assert.ok(Math.abs(hits[0].depth - row[9]) <= TOLERANCE);
    });
    for (const bad of [-1e-9, NaN, Infinity, 1e39, "1"]) {
        assert.throws(() => world.setContactBreakingThreshold(bad), RangeError);
        assert.equal(world.contactBreakingThreshold(), 1);
    }
    world.clear();
    assert.equal(world.contactBreakingThreshold(), 1);
}
{
    const { world } = await scene();
    const plain = world.contacts();
    assert.deepEqual(world.collisionTimers(), { broad: 0, narrow: 0 });
    let n = 0;
    world.setCollisionClock(() => n * n++);
    // Reads 0, 1, 2 (ms): the phases share the middle one.
    assert.deepEqual(world.contacts(), plain);
    assert.deepEqual(world.collisionTimers(), { broad: 0.001, narrow: 0.003 });
    world.contacts();
    assert.ok(Math.abs(world.collisionTimers().broad - 0.008) < 1e-15);
    assert.ok(Math.abs(world.collisionTimers().narrow - 0.012) < 1e-15);
    world.resetCollisionTimers();
    const [, broad, narrow, positive] = kind(2)[0];
    assert.deepEqual({ ...world.collisionTimers(), positive: 1 }, { broad, narrow, positive });
    // A query between the phases makes the staged pairs stale.
    let reads = 0;
    world.setCollisionClock(() => { if (++reads === 2) world.contactManifolds(); return reads; });
    assert.throws(() => world.contacts(), RangeError);
    assert.throws(() => world.setCollisionClock(1), RangeError);
    // A query at the last reading writes over the buffer of the contacts, not over the contacts.
    reads = 0;
    world.setCollisionClock(() => { if (++reads === 3) world.collisionLines(7); return reads; });
    assert.deepEqual(world.contacts(), plain);
    // A clock without a time leaves the times.
    const times = world.collisionTimers();
    for (const n of [1, 2, 3]) {
        reads = 0;
        world.setCollisionClock(() => ++reads === n ? NaN : reads);
        assert.throws(() => world.contacts(), RangeError);
        assert.deepEqual(world.collisionTimers(), times);
    }
    world.setCollisionClock(null);
    assert.deepEqual(world.contacts(), plain);
}
{
    const { world, id } = await scene();
    world.setNumThreads(1, 2, 1);
    assert.equal(world.numThreads().collision, 2);
    assert.equal(world.contacts().length, kind(3)[0][1]);
    const count = kind(4)[0];
    world.removeBody(id);
    assert.equal(world.contacts().length, count[1]);
    world.addBody(ball);
    assert.equal(world.contacts().length, count[2]);
    world.removeAllBodies();
    assert.equal(world.contacts().length, count[3]);
}
console.log(`bullet-settings: ${rows.length} rows match`);
