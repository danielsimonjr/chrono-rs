// node mesh-flight-wasm.mjs /path/to/wasm-runtime [flight.csv]
// Emit the same columns as mesh-flight.sh for the free trajectory and for
// independent single steps initialized from each recorded C++ state.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { resolve } from "node:path";
import { pathToFileURL } from "node:url";

const runtime = pathToFileURL(resolve(process.argv[2]) + "/");
const { createSystem } = await import(new URL("chrono.mjs", runtime));
const module = await WebAssembly.compile(await readFile(new URL("chrono_rs.wasm", runtime)));
const free = await createSystem(module);
const single = await createSystem(module);
const dt = 1 / 256;
const mesh = {
    vertices: [[0, 0, 0], [2, 0, 0], [0, 2, 0]],
    triangles: [[0, 1, 2]],
    sweepRadius: 1 / 32,
};

function setup(world, row) {
    const [cylinder, reverse, envelope] = row;
    world.reset([0, 0, -9.81]);
    world.setJointSolver("bb-contact");
    world.setNsc({ friction: 0, restitution: 0, recovery: 1, maxRecoverySpeed: 8 });
    world.setMeshContactMode("scalar");
    const floor = { fixed: true, mesh };
    const shape = cylinder ? { cylinder: [0.1875, 0.5] } : { box: [0.5, 0.25, 0.375] };
    if (!reverse) world.addBody(floor);
    const id = world.addBody({ ...shape, mass: 2, position: row.slice(4, 7) });
    if (reverse) world.addBody(floor);
    world.setCollisionEnvelope(id, envelope);
    world.setInertia(id, [1, 1, 1]);
    const rotation = row.slice(7, 11);
    assert.ok(Math.abs(Math.hypot(...rotation) - 1) < 1e-9);
    world.setOrientation(id, rotation);
    world.setVelocity(id, row.slice(11, 14));
    world.setAngularVelocity(id, row.slice(14, 17));
    return id;
}

function state(world, id) {
    const s = world.state(id);
    return [...s.position, ...s.orientation, ...s.velocity, ...s.angularVelocity];
}

function prediction(world, id, key) {
    const before = state(world, id);
    const hits = world.contacts();
    assert.ok(hits.length <= 1, key.join("/"));
    try {
        world.step(dt);
    } catch (cause) {
        const mode = world === free ? "free" : "step";
        throw new Error(`Wasm ${mode} integration failed at ${key.join("/")}`, { cause });
    }
    const result = [...key, ...before, ...state(world, id), hits.length];
    const impulse = world.contactLoad(id).force.map(f => dt * f);
    if (hits.length) {
        // Output mesh first regardless of the order in which bodies were added.
        const hit = hits[0];
        const forward = hit.b === id;
        const [a, b] = forward ? [hit.pointA, hit.pointB] : [hit.pointB, hit.pointA];
        const normal = hit.normal.map(x => forward ? x : -x);
        const normalImpulse = normal.reduce((sum, n, i) => sum + n * impulse[i], 0);
        result.push(hit.depth, ...a, ...b, ...normal, normalImpulse, impulse[2]);
    } else {
        assert.ok(impulse.every(x => x === 0), key.join("/"));
        result.push(...Array(12).fill(0));
    }
    assert.equal(result.length, 43);
    assert.ok(result.every(Number.isFinite), key.join("/"));
    return result.join(",");
}

const input = await readFile(process.argv[3] ?? "flight.csv", "utf8");
const [header, ...rows] = input.trim().split(/\r?\n/);
assert.equal(header.split(",").length, 43);
assert.equal(rows.length, 8 * 256);
const trajectory = [header], steps = [header];
let moving;
for (const [i, line] of rows.entries()) {
    const row = line.split(",").map(x => x.trim() ? Number(x) : NaN);
    assert.equal(row.length, 43);
    assert.ok(row.every(Number.isFinite), `nonfinite row ${i + 1}`);
    const key = row.slice(0, 4);
    const scene = Math.floor(i / 256);
    assert.deepEqual(key, [Math.floor(scene / 4), Math.floor(scene / 2) % 2, scene % 2 / 64, i % 256]);
    if (key[3] === 0) moving = setup(free, row);
    trajectory.push(prediction(free, moving, key));
    steps.push(prediction(single, setup(single, row), key));
}
await writeFile("wasm-free.csv", trajectory.join("\n") + "\n");
await writeFile("wasm-step.csv", steps.join("\n") + "\n");
