// Replays rust/tests/core-body-mesh.csv (src/tests/rust/core-body-mesh.sh) through Wasm: ChLoadBodyMesh as an object
// (world.bodyMeshLoad and world.setBodyMesh of createSystem) and ChLoadBodyForce (the load kind "bodyForce"), then the
// rejections and the memory. The bounds are those of core_body_mesh.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-body-mesh.csv", import.meta.url), "utf8");
const scenes = new Map();
for (const line of csv.trim().split("\n")) {
    const [scene, hook, ...values] = line.split(",").map(Number);
    if (!scenes.has(scene)) scenes.set(scene, []);
    scenes.get(scene)[hook] = values;
}
const EXACT = 1e-14, DIFFERENCES = 1e-6, worst = { closed: 0, difference: 0 };
function close(actual, expected, what, bound = EXACT) {
    assert.equal(actual.length, expected.length, what);
    actual.forEach((a, i) => {
        const error = Math.abs(a - expected[i]) / Math.max(1, Math.abs(expected[i]));
        assert.ok(error <= bound, `${what} [${i}]: ${a} against ${expected[i]}`);
        const kind = bound === EXACT ? "closed" : "difference";
        worst[kind] = Math.max(worst[kind], error);
    });
}
const mul = ([a0, a1, a2, a3], [b0, b1, b2, b3]) => [
    a0 * b0 - a1 * b1 - a2 * b2 - a3 * b3, a0 * b1 + a1 * b0 + a2 * b3 - a3 * b2,
    a0 * b2 - a1 * b3 + a2 * b0 + a3 * b1, a0 * b3 + a1 * b2 - a2 * b1 + a3 * b0];
const conj = ([w, x, y, z]) => [w, -x, -y, -z];
const rotate = (q, v) => mul(mul(q, [0, ...v]), conj(q)).slice(1);
const ramp = (n, f) => Array.from({ length: n }, (_, i) => f(i));

async function scene(d) {
    const world = await createSystem(module, [0, 0, 0]);
    for (let i = 0; i < 2; i++) {
        const b = d.slice(14 * i, 14 * (i + 1)), q = b.slice(3, 7);
        world.addBody({ mass: 2, inertia: [0.3, 0.4, 0.5], position: b.slice(0, 3), fixed: b[13] === 1 });
        world.setOrientation(i, q);
        world.setVelocity(i, b.slice(7, 10));
        world.setAngularVelocity(i, rotate(q, b.slice(10, 13)));
    }
    const vertices = d.slice(28, 40), triangles = d.slice(40, 52);
    return { world, vertices, triangles, at: d.slice(52, 55), forces: d.slice(55, 64),
        mesh: world.addBodyMesh(1, vertices, triangles) };
}

for (const id of [0, 1]) {
    const s = scenes.get(id), name = hook => `scene ${id} hook ${hook}`;
    const { world, vertices, triangles, at, forces, mesh } = await scene(s[0]);
    const load = world.bodyMeshLoad(mesh, { compiledQuirks: true });
    assert.deepEqual([load.getForces(), load.stateBlockX(), load.loadKRM(1, 1, 1)], [[], [], []]);
    world.setBodyMeshForces(mesh, forces, at);
    assert.deepEqual(load.getContactMesh(), { vertices, triangles });
    const { forces: count, position, velocity, field } = load.numCoords();
    assert.deepEqual([count, position, velocity, field, +load.isStiff(), +load.supportsCheckpoint()], s[1]);
    const applied = load.getForces();
    assert.deepEqual(applied.map(f => f.vertex), at);
    assert.deepEqual(applied.flatMap(f => f.force), forces);
    close(applied.flatMap(f => f.q), s[5], name(5));
    const x = load.stateBlockX(), w = load.stateBlockW();
    close(x, s[2], name(2));
    close(w, s[3], name(3));
    const moved = load.stateIncrement(x, ramp(w.length, i => 0.01 * (i + 1)));
    close(moved, s[4], name(4));
    close(load.computeQ(moved, ramp(w.length, i => 0.1 * i)).flat(), s[6], name(6));
    // A fixed second body leaves six coordinates in the world, those of the first.
    const start = ramp(12, i => 0.05 * i);
    const r = load.loadResidualF(start, 0.7);
    close(r, s[8], name(8));
    const { diagonal, error } = load.loadLumpedMass(start, 3);
    assert.deepEqual([...load.loadResidualMv(start, r, 3), ...diagonal, error], s[9]);
    if (id === 0) {
        const jacobians = load.computeJacobian(x, w);
        close(jacobians.flatMap(j => [j.k, j.r, j.m].flat(2)), s[7], name(7), DIFFERENCES);
        close(load.loadKRM(1.3, 0.4, 0.2).flat(2), s[10], name(10), DIFFERENCES);
        // The compiled class leaves Q at the last perturbed state, whose rate does not matter here.
        const exact = world.bodyMeshLoad(mesh).computeJacobian(x, w);
        close(exact.flatMap(j => j.q), s[5], "Q after the Jacobians");
    }
    const first = [0, 2, 1].flatMap(i => vertices.slice(3 * i, 3 * i + 3));
    world.setBodyMesh(mesh, first, [0, 1, 2]);
    const now = load.getContactMesh();
    assert.deepEqual([load.getForces().length, now.vertices.length / 3, now.triangles.length / 3, ...now.vertices], s[11]);
    world.setBodyMeshForces(mesh, [1, 2, 3], [2]);
    world.step(0.01);
    const b = world.state(1);
    close([...b.position, ...b.orientation, ...b.velocity, ...rotate(conj(b.orientation), b.angularVelocity)],
        s[12].slice(0, 13), name(12));
}
// ChLoadBodyForce with the four kinds of axes, with and without a modulation.
const hooks = await createSystem(module, [0, 0, 0]);
for (let id = 10; id < 18; id++) {
    const s = scenes.get(id), d = s[0], name = hook => `scene ${id} hook ${hook}`;
    const load = (x = d.slice(0, 7)) => ({ kind: "bodyForce", bodies: [{ x, w: d.slice(7, 13), offset: 0 }],
        force: d.slice(14, 17), localForce: Boolean((id - 10) & 1), point: d.slice(17, 20),
        localPoint: Boolean((id - 10) & 2), scale: d[20] });
    const options = { w: Array(6).fill(0), dw: ramp(6, i => 0.1 * (i + 1)) };
    const run = hooks.loadCustomHooks(load(), { ...options, compiledQuirks: true });
    close(run.q, s[1].slice(3), name(1));
    close(run.increment, s[2].slice(0, 7), name(2));
    close([...run.k, ...run.r], s[3], name(3), DIFFERENCES);
    assert.equal(run.stiff, false);
    // By default the local force and point follow the state: K is the derivative of Q along the motion of the body.
    const { k } = hooks.loadCustomHooks(load(), options);
    const delta = 1e-6, turn = [1, 0, 0, 0].map((x, i) => (i === 3 ? delta / 2 : x));
    const there = [...d.slice(0, 3), ...mul(d.slice(3, 7), turn)];
    const moved = hooks.loadCustomHooks(load(there), options).q, still = hooks.loadCustomHooks(load(), options).q;
    ramp(6, i => i).forEach(i => assert.ok(Math.abs(k[6 * i + 5] + (moved[i] - still[i]) / delta) < 1e-5, name(3)));
    // The rows of the force differ from the compiled ones only for a local force.
    const force = ramp(3, i => Math.abs(k[6 * i + 5] - run.k[6 * i + 5]));
    assert.equal(Math.max(...force) > 1e-2, Boolean((id - 10) & 1));
}
{
    const s = scenes.get(0), { world, vertices, triangles, at, forces, mesh } = await scene(s[0]);
    world.setBodyMeshForces(mesh, forces, at);
    const load = world.bodyMeshLoad(mesh), x = load.stateBlockX(), w = load.stateBlockW();
    const all = () => [load.getContactMesh(), load.getForces(), load.numCoords()], before = all();
    const bodyForce = { kind: "bodyForce", bodies: [0], force: [1, 0, 0], point: [0, 0, 0] };
    for (const refused of [
        () => world.bodyMeshLoad(mesh + 1), () => world.bodyMeshLoad(-1),
        () => world.bodyMeshLoad(mesh, { compiledQuirks: 1 }), () => world.setBodyMesh(mesh + 1, vertices, triangles),
        () => world.setBodyMesh(mesh, vertices, [0, 1, 4]), () => world.setBodyMesh(mesh, [0, NaN, 0], []),
        () => world.setBodyMesh(mesh, [], []), () => load.computeQ(x.slice(1), w), () => load.computeQ(x, w.slice(1)),
        () => load.computeQ(x.map(() => NaN), w), () => load.computeJacobian(x, []), () => load.stateIncrement(x, x),
        () => load.loadResidualF(Array(11).fill(0), 1), () => load.loadResidualMv([0], [0, 0], 1),
        () => load.loadKRM(NaN, 0, 0), () => world.addCustomLoad({ ...bodyForce, bodies: [0, 1] }),
        () => world.addCustomLoad({ ...bodyForce, force: [NaN, 0, 0] }),
        () => world.addCustomLoad({ ...bodyForce, localForce: 1 }), () => world.addCustomLoad({ ...bodyForce, unknown: 1 }),
    ]) assert.throws(refused, undefined, String(refused));
    assert.deepEqual(all(), before);
    // A body force also acts in the step.
    const v = world.state(0).velocity[0];
    world.addCustomLoad(bodyForce);
    world.step(0.01);
    assert.ok(Math.abs(world.state(0).velocity[0] - v - 0.01 / 2) < 1e-15);
}
// Memory: the largest mesh with the most forces, and one vertex or one force above.
{
    const { exports } = await WebAssembly.instantiate(module, {});
    const write = values => {
        const at = exports.mesh_values(values.length) >>> 0;
        new Float64Array(exports.memory.buffer, at, values.length).set(values);
    };
    const size = 2 ** 18, forces = 4096;
    exports.reset(0, 0, 0);
    exports.add_body(1, 0, 0, 0, 0, 0);
    const mesh = n => { const d = new Float64Array(2 + 6 * n); d[0] = d[1] = n; return d; };
    write(mesh(1));
    const id = exports.body_mesh_add(0);
    assert.equal(id, 0);
    write(mesh(size + 1));
    assert.equal(exports.body_mesh_set(id), 0);
    write(mesh(size));
    assert.equal(exports.body_mesh_set(id), 1);
    write([]);
    assert.equal(exports.body_mesh_query(id, 8, 0), 2 + 6 * size);
    write(new Float64Array(4 * (forces + 1)));
    assert.equal(exports.body_mesh_forces(id, forces + 1), 1);
    write([]);
    assert.equal(exports.body_mesh_query(id, 0, 0), 0);
    write(new Float64Array(4 * forces));
    assert.equal(exports.body_mesh_forces(id, forces), 1);
    write([]);
    assert.equal(exports.body_mesh_query(id, 0, 0), 1 + 6 + (13 + 4 + 6) * forces);
    const states = new Float64Array(13 * forces);
    for (let i = 0; i < forces; i++) states[7 * i + 3] = 1;
    write(states);
    assert.equal(exports.body_mesh_query(id, 2, 0), 1 + 114 * forces);
    exports.mesh_values(1);
    assert.ok(exports.memory.buffer.byteLength < 96 * 2 ** 20, `${exports.memory.buffer.byteLength}`);
    console.log(`memory ${exports.memory.buffer.byteLength}`);
}
console.log(`core body mesh ok: closed form ${worst.closed.toExponential(1)}, differences ${worst.difference.toExponential(1)}`);
