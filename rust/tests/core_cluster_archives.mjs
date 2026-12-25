// Replays the sphere clouds and conveyors of rust/tests/core-cluster-archives.txt
// (src/tests/rust/core-cluster-archives.sh, which documents its rows) through the archive and copy methods of a world.
// Clouds of the Wasm module have spheres, so the box and shapeless rows are texts that a sphere cloud refuses.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const archives = new Map((await readFile(new URL("core-cluster-archives.txt", import.meta.url), "utf8")).trim()
    .split("\n").map(line => line.split("\t")));
assert.equal(archives.size, 15);
const archive = name => archives.get(name);
const edit = (name, from, to) => {
    assert.ok(archive(name).includes(from), `${name} ${from}`);
    return archive(name).replace(from, to);
};
// Largest accepted difference of a number, relative to numbers above one. Measured: 2.3e-16.
const TOLERANCE = 2e-15;
let worst = 0;
// The same fields in the same order with numbers within the tolerance.
function compare(path, a, b) {
    if (typeof b === "number" && typeof a === "number") {
        const error = Math.abs(a - b) / Math.max(1, Math.abs(b));
        worst = Math.max(worst, error);
        assert.ok(error <= TOLERANCE, `${path}: ${a} ${b}`);
    } else if (b !== null && typeof b === "object") {
        assert.deepEqual(Object.keys(a), Object.keys(b), path);
        for (const key of Object.keys(b)) compare(`${path}.${key}`, a[key], b[key]);
    } else assert.equal(a, b, path);
}
const fields = text => {
    const values = Object.values(JSON.parse(text));
    assert.equal(values.length, 1);
    return values[0];
};
const same = (name, text, reference) => compare(name, fields(text), fields(reference));
const near = (a, b, tolerance = TOLERANCE) => {
    assert.equal(a.length, b.length);
    a.forEach((x, i) => assert.ok(Math.abs(x - b[i]) <= tolerance, `${a} ${b}`));
};

const world = await createSystem(module, [0, 0, -9.81]);
world.setSmc();
world.addBody({ mass: 1, position: [9, 0, 0], radius: 0.5 });
const settings = { radius: 0.25, envelope: 0.03, mass: 3, inertiaXX: [1, 2, 3], inertiaXY: [0.1, 0.2, 0.3] };

// The cloud.
const cloud = world.addParticleCloud(settings);
for (let i = 0; i < 3; i++) world.addParticle(cloud);
const record = world.particleCloudFromArchive(cloud, archive("cloud-sphere"));
assert.deepEqual(record.item, { name: "gravel", tag: 5, time: 0.0078125 });
assert.equal(record.surface.method, "nsc");
assert.equal(record.surface.material.slidingFriction, 0.75);
const state = world.particleCloudState(cloud);
assert.equal(state.numParticles, 2);
assert.equal(state.collide, true);
assert.deepEqual(state.particles[1].userForce, [1, 2, 3]);
assert.deepEqual(state.particles[1].userTorque, [-0.5, 0.25, 0.125]);
same("cloud", world.particleCloudArchive(cloud, { ...record, compiledQuirks: true }), archive("cloud-sphere-reread"));
// The default text has the mass, inertia and fixed flag too.
world.configureParticleCloud(cloud, { mass: 7, fixed: true });
const full = world.particleCloudArchive(cloud, record);
const other = world.addParticleCloud({ radius: 0.25, envelope: 0.03, mass: 1, inertiaXX: [1, 1, 1], inertiaXY: [0, 0, 0] });
assert.deepEqual(world.particleCloudFromArchive(other, full), record);
const { mass, active, inertiaXY } = world.particleCloudState(other);
assert.deepEqual([mass, active, inertiaXY], [7, false, [0.1, 0.2, 0.3]]);
same("full", world.particleCloudArchive(other, record), full);
// Refused texts and arguments change nothing.
const cloudState = JSON.stringify(world.particleCloudState(cloud));
for (const text of [archive("cloud-box"), archive("cloud-plain"), archive("cloud-empty"), archive("conveyor"),
    edit("cloud-sphere", "\"rad\": 0.25", "\"rad\": 0.5"), edit("cloud-sphere", "\"collide\": true", "\"collide\": 1"),
    edit("cloud-sphere", "\"max_speed\": 0.5", "\"max_speed\": 1e39"), full.replace("\"particle_mass\":7", "\"particle_mass\":-7"),
    full.slice(0, 900), full + " ".repeat(2 << 20)]) {
    assert.throws(() => world.particleCloudFromArchive(cloud, text));
    assert.equal(JSON.stringify(world.particleCloudState(cloud)), cloudState);
    assert.equal(world.particleCloudArchive(cloud, record), full);
}
for (const bad of [{ glow: 1 }, { item: { name: "a\nb" } }, { item: { name: "a\"b" } }, { item: { tag: 0.5 } }, { item: { tag: 2 ** 31 } },
    { item: { time: NaN } }, { compiledQuirks: 1 }, { surface: { method: "nsc", material: {} } },
    { surface: { method: "nsc", material: { ...record.surface.material, cohesion: -1 } } }])
    assert.throws(() => world.particleCloudArchive(cloud, bad), undefined, JSON.stringify(bad));
assert.throws(() => world.particleCloudArchive(63));
assert.throws(() => world.particleCloudFromArchive(63, full));
// The copy.
world.configureParticleCloud(cloud, { mass: 3, fixed: false });
const copy = world.copyParticleCloud(cloud);
const copied = { ...record, item: { ...record.item, tag: -1 }, compiledQuirks: true };
// The C++ copy is in no system, so Bullet did not set the margin of its spheres.
same("copy", world.particleCloudArchive(copy, copied),
    archive("cloud-sphere-copy").replace("\"model_safe_margin\": 0.01", "\"model_safe_margin\": 0.25")
        .replace("\"model_safe_margin\": 0.01", "\"model_safe_margin\": 0.25"));
const twin = world.particleCloudState(copy);
assert.equal(twin.mass, 3);
assert.ok(twin.particles.every(p => !world.particleCloudState(cloud).particles.some(q => q.body === p.body)));
assert.throws(() => world.copyParticleCloud(63));

// The conveyor.
const belts = await createSystem(module, [0, 0, -10]);
belts.setNsc();
const belt = belts.addConveyor({ length: 2, thickness: 0.0625, width: 1 });
belts.configureConveyor(belt, { compiledQuirks: true });
const first = belts.conveyorFromArchive(belt, archive("conveyor"));
assert.deepEqual(first.item, { name: "belt", tag: 3, time: 0.25 });
assert.deepEqual(Object.keys(first.parts), ["truss", "trussMarker", "plate", "plateMarker", "lock"]);
assert.ok(Object.values(first.parts).every(p => p.name.startsWith("_obj_") && p.time === 0.25));
assert.equal(new Set(Object.values(first.parts).map(p => p.name)).size, 5);
same("conveyor", belts.conveyorArchive(belt, { ...first, compiledQuirks: true }), archive("conveyor-reread"));
const second = belts.conveyorFromArchive(belt, archive("conveyor-stepped"));
same("stepped", belts.conveyorArchive(belt, { ...second, parts: first.parts, compiledQuirks: true }), archive("conveyor-reread"));
const beltState = belts.conveyorState(belt);
near([beltState.speed, ...beltState.position, ...beltState.rotation], archive("conveyor-copy").split(",").map(Number).slice(0, 8));
near(beltState.beltVelocity, [1, 2.5, 3]);
for (const bad of [archive("conveyor").replace("\"fixed\": true", "\"fixed\": false"),
    archive("conveyor").replace("\"conveyor_speed\": 0.5", "\"conveyor_speed\": 0.25"),
    archive("conveyor").replace("\"lengths\": {\"x\": 2", "\"lengths\": {\"x\": 3"), archive("cloud-sphere"),
    archive("conveyor").slice(0, 2000), archive("conveyor") + " ".repeat(2 << 20)]) {
    assert.notEqual(bad, archive("conveyor"));
    assert.throws(() => belts.conveyorFromArchive(belt, bad));
    assert.deepEqual(belts.conveyorState(belt), beltState);
}
assert.throws(() => belts.conveyorArchive(belt, { parts: { motor: {} } }));
assert.throws(() => belts.conveyorArchive(belt, { parts: { lock: { tag: 1.5 } } }));
assert.throws(() => belts.conveyorArchive(63));
const pair = belts.copyConveyor(belt);
const { truss, plate, ...rest } = belts.conveyorState(pair);
assert.deepEqual([beltState.truss, beltState.plate, truss, plate], [0, 1, 2, 3]);
assert.deepEqual({ ...rest, truss: 0, plate: 1 }, { ...beltState });
same("belt copy", belts.conveyorArchive(pair, second), belts.conveyorArchive(belt, second));
assert.throws(() => belts.copyConveyor(63));

// The number of clouds is limited, and a refused copy adds no body.
while (world.addParticleCloud(settings) < 63);
// The memory of an instance that wrote and read a cloud near the largest text, and refused one above.
{
    const { exports: wasm } = await WebAssembly.instantiate(module, {});
    const values = list => {
        const at = wasm.mesh_values(list.length) >>> 0;
        new Float64Array(wasm.memory.buffer, at, list.length).set(list);
    };
    assert.ok(wasm.reset(0, 0, 0));
    values([0.25, 0.03, 2e5, 2e5, 40, 20, 0.6, 0, 0xffff, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0.5, Math.fround(2 * Math.PI)]);
    assert.equal(wasm.particle_cloud_new(), 0);
    const write = n => {
        assert.equal(wasm.particle_cloud_resize(0, n), 0);
        wasm.input_buffer(0);
        values([0, -1, 0]);
        return wasm.cluster_archive(0, 0);
    };
    let n = 2000, size = 0;
    for (let next; (next = write(n)) > 0; n += 100) size = next;
    assert.ok(size > 1.8 * 2 ** 20 && size <= 2 ** 21, `${size}`);
    size = write(n - 100);
    const bytes = new Uint8Array(wasm.memory.buffer, wasm.surface_bytes() >>> 0, size).slice();
    const at = wasm.input_buffer(size) >>> 0;
    new Uint8Array(wasm.memory.buffer, at, size).set(bytes);
    assert.equal(wasm.cluster_from_archive(0, 0), 1);
    const memory = wasm.memory.buffer.byteLength;
    assert.ok(memory < 96 << 20, `${memory}`);
    console.log(`cloud of ${n - 100} particles: ${size} bytes, Wasm memory ${memory} bytes`);
}
const count = world.particleCloudState(cloud).particles.length;
assert.throws(() => world.copyParticleCloud(cloud));
assert.equal(world.particleCloudState(cloud).particles.length, count);
console.log(`core cluster archives: ok, largest difference ${worst}`);
