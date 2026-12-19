// node mesh-flight-wasm.mjs /path/to/wasm-runtime [flight.csv] [mode]
// Choose --friction, --slide, --seam, --seam-friction or --seam-slide.
// Emit the same columns as mesh-flight.sh for the free trajectory and for
// independent single steps initialized from each recorded C++ state.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { resolve } from "node:path";
import { pathToFileURL } from "node:url";

const args = process.argv.slice(2);
const modes = ["--friction", "--slide", "--seam", "--seam-friction", "--seam-slide"];
const option = modes.includes(args.at(-1)) ? args.pop() : "";
const friction = option.endsWith("-slide") ? 1 / 32 : option.endsWith("-friction") ? 0.5 : 0;
const seam = option.startsWith("--seam");
assert.ok(args.length >= 1 && args.length <= 2 && !args.some(s => s.startsWith("--")));
const runtime = pathToFileURL(resolve(args[0]) + "/");
const { createSystem } = await import(new URL("chrono.mjs", runtime));
const module = await WebAssembly.compile(await readFile(new URL("chrono_rs.wasm", runtime)));
const free = await createSystem(module);
const single = await createSystem(module);
const dt = 1 / 256;
const mass = 2;
const gravity = [0, 0, -9.81];
const mesh = {
    vertices: [[0, 0, 0], [2, 0, 0], [0, 2, 0]],
    triangles: [[0, 1, 2]],
    sweepRadius: 1 / 32,
};
if (seam) {
    mesh.vertices.push([2, 2, 0]);
    mesh.triangles.push([1, 3, 2]);
}
const slots = mesh.triangles.length;
const columns = 31 + 10 * slots + 2;

function setup(world, row) {
    const [cylinder, reverse, envelope] = row;
    world.reset(gravity);
    world.setJointSolver("bb-contact");
    world.setNsc({ friction, restitution: 0, recovery: 1, maxRecoverySpeed: 8 });
    world.setMeshContactMode("scalar");
    const floor = { fixed: true, mesh };
    const shape = cylinder ? { cylinder: [0.1875, 0.5] } : { box: [0.5, 0.25, 0.375] };
    if (!reverse) world.addBody(floor);
    const id = world.addBody({ ...shape, mass, position: row.slice(4, 7) });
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
    assert.ok(hits.length <= slots, key.join("/"));
    try {
        world.step(dt);
    } catch (cause) {
        const mode = world === free ? "free" : "step";
        throw new Error(`Wasm ${mode} integration failed at ${key.join("/")}`, { cause });
    }
    const after = state(world, id);
    const result = [...key, ...before, ...after, hits.length];
    const { force, torque } = world.contactLoad(id);
    const reaction = world.contactLoad(1 - id).force;
    const impulse = force.map(f => dt * f);
    // Check all components independently of the two projected CSV values.
    // The unit inertia tensor is unchanged by rotation into world axes.
    for (let i = 0; i < 3; i++) {
        const linear = mass * (after[7 + i] - before[7 + i] - dt * gravity[i]);
        const angular = after[10 + i] - before[10 + i];
        const label = key.join("/") + " axis " + i;
        assert.ok(Math.abs(linear - impulse[i]) < 1e-11, "linear impulse " + label);
        assert.ok(Math.abs(angular - dt * torque[i]) < 1e-11, "angular impulse " + label);
        assert.ok(Math.abs(impulse[i] + dt * reaction[i]) < 1e-11, "floor reaction " + label);
    }
    if (!hits.length) assert.ok(impulse.every(x => x === 0), key.join("/"));
    // At the seam preserve Wasm contact order and report the magnitude
    // of the combined impulse, since the two normals need not coincide.
    let j = seam ? Math.hypot(...impulse) : 0;
    for (const hit of hits) {
        // Output mesh first regardless of the order in which bodies were added.
        const forward = hit.b === id;
        const [a, b] = forward ? [hit.pointA, hit.pointB] : [hit.pointB, hit.pointA];
        const normal = hit.normal.map(x => forward ? x : -x);
        if (!seam) j = normal.reduce((sum, n, i) => sum + n * impulse[i], 0);
        result.push(hit.depth, ...a, ...b, ...normal);
    }
    result.push(...Array(10 * (slots - hits.length)).fill(0), j, impulse[2]);
    assert.equal(result.length, columns);
    assert.ok(result.every(Number.isFinite), key.join("/"));
    return result;
}

const input = await readFile(args[1] ?? "flight.csv", "utf8");
const [header, ...rows] = input.trim().split(/\r?\n/);
assert.equal(header.split(",").length, columns);
assert.equal(rows.length, 8 * 256);
const trajectory = [header], steps = [header];
const iterations = ["scene,step,count,iterations,continuous_iterations"];
let moving;
let freeLimit = 0, stepLimit = 0;
for (const [i, line] of rows.entries()) {
    const row = line.split(",").map(x => x.trim() ? Number(x) : NaN);
    assert.equal(row.length, columns);
    assert.ok(row.every(Number.isFinite), `nonfinite row ${i + 1}`);
    const key = row.slice(0, 4);
    const scene = Math.floor(i / 256);
    assert.deepEqual(key, [Math.floor(scene / 4), Math.floor(scene / 2) % 2, scene % 2 / 64, i % 256]);
    if (key[3] === 0) moving = setup(free, row);
    trajectory.push(prediction(free, moving, key).join(","));
    const step = prediction(single, setup(single, row), key);
    steps.push(step.join(","));
    if (seam && friction) {
        const continuous = free.contactSolveStats()?.iterations ?? 0;
        if (continuous === 300) freeLimit++;
        const n = single.contactSolveStats()?.iterations ?? 0;
        iterations.push([scene, key[3], step[30], n, continuous].join(","));
        if (n === 300) stepLimit++;
        if (key[3] === 255) {
            console.error(`Wasm scene ${scene} steps at iteration limit: free=${freeLimit} restarted=${stepLimit}`);
            freeLimit = stepLimit = 0;
        }
    }
}
await writeFile("wasm-free.csv", trajectory.join("\n") + "\n");
await writeFile("wasm-step.csv", steps.join("\n") + "\n");
if (seam && friction) await writeFile("wasm-iterations.csv", iterations.join("\n") + "\n");
