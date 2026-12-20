// Called by mesh-repeated.sh with the C++ event stream and a Wasm runtime.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { pathToFileURL } from "node:url";

const [csv, js, binary] = process.argv.slice(2);
const { createSystem } = await import(pathToFileURL(js));
const wasm = await WebAssembly.compile(await readFile(binary));
const world = await createSystem(wasm);
const fresh = await createSystem(wasm);
const dt = 1 / 256;
const sweepRadius = 1 / 32;
const mesh = {
    vertices: [[0, 0, 0], [2, 0, 0], [0, 2, 0]],
    triangles: [[0, 1, 2]],
    sweepRadius,
};

function setup(system, shape, reverse, position, envelope) {
    system.reset([0, 0, 0]);
    system.setJointSolver("bb-contact");
    system.setNsc({ friction: 0, restitution: 0, recovery: 1, maxRecoverySpeed: 8 });
    system.setMeshContactMode("scalar");
    const addFloor = () => system.addBody({ fixed: true, mesh });
    const addObject = () => system.addBody({
        mass: 2, position,
        [shape]: shape === "cylinder" ? [0.1875, 0.5] : [0.5, 0.25, 0.375],
    });
    if (!reverse) addFloor();
    const body = addObject();
    if (reverse) addFloor();
    system.setCollisionEnvelope(body, envelope);
    system.setInertia(body, [1, 1, 1]);
    return body;
}

function witness(hit, body) {
    // Always orient the normal from the mesh toward the moving primitive.
    const forward = hit.b === body;
    const [a, b] = forward ? [hit.pointA, hit.pointB] : [hit.pointB, hit.pointA];
    return [hit.depth, ...a, ...b, ...hit.normal.map(v => forward ? v : -v)];
}

const rows = (await readFile(csv, "utf8")).trim().split(/\r?\n/).slice(1);
assert.equal(rows.length, 16 * 80);
const stats = {};
const scenes = new Set();
let body, scene, previous;
for (const [index, row] of rows.entries()) {
    const data = row.split(",").map(Number);
    assert.equal(data.length, 27);
    assert.ok(data.every(Number.isFinite));
    const [cylinder, reverse, envelope, bare, step, speed, x, y, z, threshold,
        started, cleared, dropped, processed, age, count] = data;
    const shape = cylinder ? "cylinder" : "box";
    const position = [x, y, z];
    const id = [shape, reverse, envelope, bare].join("/");
    const label = id + " step " + step;
    assert.equal(step, index % 80, label);
    if (step === 0) {
        assert.ok(!scenes.has(id), label);
        scenes.add(id);
        scene = id;
        previous = 0;
        body = setup(world, shape, reverse, position, envelope);
    }
    assert.equal(id, scene, label);
    assert.equal(threshold, Math.fround(0.3 * Math.min(sweepRadius, envelope)), label);
    assert.equal(started, 1, label);
    assert.equal(cleared, previous, label);
    assert.ok(count === 0 || count === 1, label);
    assert.equal(dropped, 1 - count, label);
    assert.equal(processed, 2 * count, label);
    assert.equal(age, processed, label);
    if (threshold > 0) assert.equal(count, 1, label);
    previous = count;

    // Prescribe motion without discarding the world's contact history.
    world.setReferenceToWorld(body, { position });
    world.setVelocity(body, [speed, 0, 0]);
    world.setAngularVelocity(body, [0, 0, 0]);
    assert.deepEqual(world.state(body).position, position, label);
    const hits = world.contacts();
    setup(fresh, shape, reverse, position, envelope);
    assert.deepEqual(hits, fresh.contacts(), label);
    assert.equal(hits.length, count, label);

    const key = shape + (threshold === 0 ? " T=0" : " T>0");
    const totals = stats[key] ??= {
        starts: 0, clears: 0, drops: 0, hits: 0, maxAge: 0, maxWitness: 0, maxImpulse: 0,
    };
    totals.starts += started;
    totals.clears += cleared;
    totals.drops += dropped;
    totals.hits += count;
    totals.maxAge = Math.max(totals.maxAge, age);
    if (count) {
        const errors = witness(hits[0], body).map((v, i) => Math.abs(v - data[16 + i]));
        const error = Math.max(...errors);
        assert.ok(error <= 1e-12, label + " witness error " + error);
        totals.maxWitness = Math.max(totals.maxWitness, error);
    }
    world.step(dt);
    const impulseError = Math.abs(dt * world.contactLoad(body).force[2] - data[26]);
    assert.ok(impulseError <= 1e-9, label + " normal impulse error " + impulseError);
    totals.maxImpulse = Math.max(totals.maxImpulse, impulseError);
}

console.table(stats);
assert.equal(scenes.size, 16);
for (const shape of ["box", "cylinder"]) {
    for (const band of [" T=0", " T>0"]) {
        const s = stats[shape + band];
        assert.equal(s.starts, 320);
        assert.equal(s.maxAge, 2);
        assert.equal(s.drops + s.hits, s.starts);
        if (band === " T>0") {
            assert.equal(s.clears, 4 * 79);
            assert.equal(s.hits, 320);
        } else {
            // Single-precision reprojection removes some contacts at zero
            // threshold. The per-step comparisons above check exactly which.
            assert.ok(s.drops > 0 && s.hits > 0);
        }
    }
}
