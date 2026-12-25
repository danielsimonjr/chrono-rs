// Replays terrain-granular.csv (GranularTerrain.cpp) through Wasm, with the
// rejections and the particle limit. Same scenes and tolerances as
// terrain_granular.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createGranularPatch } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = name => readFile(new URL(name, import.meta.url), "utf8");
const table = (await read("terrain-granular.csv")).trim().split("\n").map(line => line.split(",").map(Number));
const messages = (await read("terrain-granular.txt")).trimEnd().split("\n");
const rows = (scene, kind) => table.filter(r => r[0] === scene && r[1] === kind).map(r => r.slice(2));
const CENTER = [1, 2, 0.5], RADIUS = 0.03, TOL = 1e-15;
const MiB = 1 << 20;
// Position, velocity, quaternion and angular velocity, as in terrain_granular.rs.
const SMC_TOL = [1e-14, 1e-12, 1e-12, 1e-10], NSC_TOL = [1e-12, 1e-10, 1e-11, 1e-9];
const worst = {};

function close(name, a, b, tol) {
    assert.equal(a.length, b.length);
    a.forEach((v, i) => {
        const e = Math.abs(v - b[i]);
        worst[name] = Math.max(worst[name] ?? 0, e);
        assert.ok(e <= tol, `${name}: ${v} ${b[i]}`);
    });
}

// The [x, y] points of the table, grouped by the height of their layer.
function layers(points) {
    const groups = new Map();
    for (const [x, y, z] of points) groups.set(z, [...groups.get(z) ?? [], [x, y]]);
    return [...groups.values()];
}

async function scene(id, compiledQuirks) {
    const t = await createGranularPatch(module, { method: id === 2 ? "smc" : "nsc" });
    const spec = { center: CENTER, length: 0.4, width: 0.3, layers: 2, radius: RADIUS, density: 2000 };
    t.setOptions({ visualization: id === 0, verbose: id === 2, compiledQuirks });
    if (id === 0) {
        t.setMinNumParticles(90);
    } else if (id === 1) {
        t.enableRoughSurface(4, 3);
        t.setCollisionEnvelope(0.004);
        t.registerFrictionFunctor(p => 0.5 + 0.1 * p[0] - 0.2 * p[1]);
        spec.velocity = [0.1, 0.2, -0.3];
    } else if (id === 2) {
        t.setContactMaterial({ friction: 0.5, restitution: 0.25, young: 1e6 });
        t.setCollisionEnvelope(0.01);
        spec.velocity = [0.4, 0.2, -2];
    } else {
        Object.assign(spec, { length: 0.6, width: 0.5, layers: 1, velocity: [1.5, 1, -1] });
    }
    t.initialize({ ...spec, points: layers(rows(id, 1).map(r => r.slice(2, 5))) });
    if (id === 0) t.addBody({ mass: 1, inertia: 1, tag: 150, position: [0.5, 0.5, 0.52] });
    if (id === 2) {
        const body = t.addBody({ mass: 1, inertia: 1, position: [0.9, 2, 1], velocity: [4, 0, 0] });
        t.enableMovingPatch(body, 0.25, 0.15, [0, 0.2, -3]);
    }
    return t;
}

function queries(t, table) {
    for (const r of table) {
        const loc = r.slice(0, 3);
        assert.deepEqual([...t.getPoint(loc), t.getHeight(loc), ...t.getNormal(loc), t.getCoefficientFriction(loc)], r.slice(3));
    }
}

function contacts(t, table) {
    const hits = t.boundaryContacts();
    assert.equal(hits.length, table.length);
    hits.forEach((h, i) => {
        assert.equal(h.body, table[i][1]);
        close("contact", [...h.normal, ...h.pointGround, ...h.pointBody, h.distance, h.effectiveRadius], table[i].slice(2), TOL);
    });
}

for (let id = 0; id < 4; id++) {
    const t = await scene(id, true);
    assert.deepEqual([t.getPatchFront(), t.getPatchRear(), t.getPatchLeft(), t.getPatchRight(), t.getPatchBottom(),
        t.getNumParticles(), t.getCollisionEnvelope()], rows(id, 0)[0]);
    assert.equal(t.getGroundBody(), 0);
    assert.equal(t.firstParticle(), 1);
    const bodies = t.bodies();
    assert.deepEqual([bodies[0].fixed, bodies[0].position], [true, CENTER]);
    for (const r of rows(id, 1)) {
        const b = bodies[r[0]];
        assert.deepEqual([b.tag, ...b.position, ...b.velocity, b.mass, b.inertia], r.slice(1));
    }
    const shapes = t.visualShapes();
    const list = shapes.spheres.map(p => [0, ...p, shapes.radius]);
    if (shapes.box) list.push([1, ...shapes.box.position, ...shapes.box.lengths]);
    assert.deepEqual(list, rows(id, 2));
    assert.equal(t.isVisualizationEnabled(), id === 0);
    queries(t, rows(id, 3).slice(0, 2));
}

// The sampler of the port draws the layers of the compiled one.
for (const [id, spec, least] of [[0, { length: 0.4, width: 0.3, layers: 2 }, 90], [3, { length: 0.6, width: 0.5, layers: 1 }, 0]]) {
    const t = await createGranularPatch(module, { method: "nsc" });
    t.setMinNumParticles(least);
    t.initialize({ center: CENTER, radius: RADIUS, density: 2000, ...spec });
    assert.equal(t.getNumParticles(), rows(id, 1).length);
    const bodies = t.bodies();
    for (const r of rows(id, 1)) close("own points", bodies[r[0]].position, r.slice(2, 5), 1e-13);
}

const at = z => 0.5 + z;
let t = await scene(0, true);
[[1, 2, at(0.02)], [0.95, 2.125, at(0.2)], [0.95, 1.875, at(0.2)], [1.175, 2, at(0.2)], [0.825, 2, at(0.2)], [1.18, 2.13, at(0.0325)]]
    .forEach((p, i) => t.setBody(i + 1, p));
contacts(t, rows(0, 4));
t.setOptions();
assert.equal(t.boundaryContacts().length + 3, rows(0, 4).length);
const n = t.getNumParticles();
for (let i = 1; i <= n; i++) t.setBody(i, [1, 2, at(-0.1 * i)]);
t.setBody(n + 1, [0, 0, -99]);
assert.deepEqual([...t.getPoint([1.5, 2.5, 1]), t.getHeight([1.5, 2.5, 1])], [1.5, 2.5, 0.5, 0.5]);
t.setOptions({ compiledQuirks: true });
queries(t, rows(0, 3).slice(2));

t = await scene(1, true);
[[0.94, 2.01, at(0.085)], [1, 1.93, at(0.035)], [1.195, 2.145, at(0.08)], [0.805, 1.855, at(0.0899)], [0.81, 1.86, at(0.0901)]]
    .forEach((p, i) => t.setBody(i + 1, p));
const probe = p => rows(1, 4).filter(r => r[0] === p);
contacts(t, probe(0));
[[0.7, 2, at(0.05)], [1.31, 2, at(0.05)], [1, 2.31, at(0.05)]].forEach((p, i) => t.setBody(i + 1, p));
contacts(t, probe(1));
t.setOptions();
assert.equal(t.boundaryContacts().length + 2, probe(1).length);

for (const [id, name, steps, dt, tol] of [[2, "SMC", 300, 2e-4, SMC_TOL], [3, "NSC", 100, 2e-3, NSC_TOL]]) {
    const t = await scene(id, true);
    const [moves, places, states] = [5, 6, 7].map(k => rows(id, k));
    for (let step = 1; step <= steps; step++) {
        const placed = places.filter(r => r[0] === step);
        const moved = t.synchronize(layers(placed.map(r => r.slice(2, 5))));
        assert.equal(moved, t.patchMoved());
        assert.equal(moved, placed.length > 0);
        const row = moves.find(r => r[0] === step);
        if (row) assert.deepEqual([Number(moved), t.getPatchFront(), t.getPatchRear()], row.slice(1));
        if (moved) {
            const bodies = t.bodies();
            for (const r of placed) assert.deepEqual([...bodies[r[1]].position, ...bodies[r[1]].velocity], r.slice(2));
        }
        t.step(dt);
        const after = states.filter(r => r[0] === step);
        const bodies = after.length ? t.bodies() : [];
        for (const r of after) {
            const b = bodies[r[1]];
            [b.position, b.velocity, b.rotation, b.angularVelocity].forEach((v, k) => {
                const start = [2, 5, 8, 12][k];
                close(`${name} ${["position", "velocity", "rotation", "spin"][k]}`, v, r.slice(start, start + v.length), tol[k]);
            });
        }
    }
    if (id === 2) {
        assert.deepEqual(t.takeMessages(), messages);
        assert.deepEqual(t.takeMessages(), []);
    }
}

// The sampler of the port, and rejections that leave the terrain unchanged.
const spec = { center: CENTER, length: 0.4, width: 0.3, layers: 1, radius: RADIUS, density: 2000 };
t = await createGranularPatch(module);
assert.throws(() => t.synchronize());
const material = t.getContactMaterial();
assert.deepEqual([material.friction, material.restitution, material.young], [Math.fround(0.9), 0, 2e5]);
for (const bad of [{ friction: -1 }, { restitution: 2 }, { young: 0 }, { bogus: 1 }, { friction: NaN }])
    assert.throws(() => t.setContactMaterial(bad));
assert.deepEqual(t.getContactMaterial(), material);
assert.throws(() => t.setCollisionEnvelope(NaN));
assert.throws(() => t.setMinNumParticles(4097));
assert.throws(() => t.enableRoughSurface(1, 3));
assert.throws(() => t.enableRoughSurface(2 ** 31, 2 ** 31));
assert.throws(() => t.enableMovingPatch(1, 0.1, 0.1));
for (const bad of [{ length: 0 }, { width: NaN }, { radius: -1 }, { density: 0 }, { length: 0.06 }, { length: 1e300 },
    { layers: 0xffffffff }, { layers: 1.5 }, { points: [] }, { points: [[]] }, { points: [[[9, 9]]] }])
    assert.throws(() => t.initialize({ ...spec, ...bad }), JSON.stringify(bad));
assert.equal(t.bodies().length, 1);
assert.ok(!t.wasm.granular_terrain_set_body(4294967295, 0, 0, 0, 0, 0, 0));
assert.ok(!t.wasm.granular_terrain_set_body(0, 0, 0, 0, 0, 0, 0));
const particles = t.initialize(spec);
assert.ok(particles > 15 && t.bodies().length === particles + 1);
assert.throws(() => t.initialize(spec));
assert.throws(() => t.setContactMaterial({}));
assert.throws(() => t.step(0));
assert.throws(() => t.addBody({ mass: 0, inertia: 1, position: [0, 0, 0] }));
for (let i = 0; i < 256; i++) t.addBody({ mass: 1, inertia: 1, position: [0, 0, 9] });
assert.throws(() => t.addBody({ mass: 1, inertia: 1, position: [0, 0, 9] }));

// The particle limit: 4096 spheres settle for a few steps under 96 MiB.
const big = await createGranularPatch(module, { method: "smc" });
big.setMinNumParticles(4000);
assert.ok(big.initialize({ ...spec, length: 1.1, width: 1.1, velocity: [0, 0, -2] }) >= 4000);
for (let i = 0; i < 40; i++) { big.synchronize(); big.step(1e-3); }
assert.ok(big.boundaryContacts().length > 100);
const memory = big.wasm.memory.buffer.byteLength;
assert.ok(memory < 96 * MiB, `${memory}`);
big.wasm.granular_terrain_new(true, 0, 0, -9.81);
big.setMinNumParticles(4096);
assert.throws(() => big.initialize({ ...spec, length: 1.2, width: 1.2 }));
assert.equal(big.bodies().length, 1);
console.log(`terrain_granular.mjs: ok, largest errors ${Object.entries(worst).map(([k, v]) => `${k} ${v.toExponential(2)}`).join(", ")}, memory ${(memory / MiB).toFixed(1)} MiB`);
