// Replays rust/tests/core-hydrodynamics.csv (src/tests/rust/core-hydrodynamics.sh) through Wasm: ChLoadHydrodynamics as
// world.addHydrodynamicLoad and world.hydrodynamicLoad of createSystem, then the setters, the checkpoint, the rejections
// and the memory. The bounds are those of core_hydrodynamics.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
async function readScenes(filename) {
    const csv = await readFile(new URL(filename, import.meta.url), "utf8");
    const table = new Map();
    for (const line of csv.trim().split("\n")) {
        const [scene, hook, ...values] = line.split(",").map(Number);
        if (!table.has(scene)) table.set(scene, []);
        table.get(scene)[hook] = values;
    }
    return table;
}
const scenes = await readScenes("core-hydrodynamics.csv");
const historical = await readScenes("core-hydrodynamics-legacy.csv");
const DT = 5e-3, worst = {};
function close(actual, expected, bound, what, group) {
    assert.equal(actual.length, expected.length, what);
    actual.forEach((a, i) => {
        const error = Math.abs(a - expected[i]) / Math.max(1, Math.abs(expected[i]));
        assert.ok(error <= bound, `${what} [${i}]: ${a} against ${expected[i]}`);
        worst[group] = Math.max(worst[group] ?? 0, error);
    });
}
const mul = ([a0, a1, a2, a3], [b0, b1, b2, b3]) => [
    a0 * b0 - a1 * b1 - a2 * b2 - a3 * b3, a0 * b1 + a1 * b0 + a2 * b3 - a3 * b2,
    a0 * b2 - a1 * b3 + a2 * b0 + a3 * b1, a0 * b3 + a1 * b2 - a2 * b1 + a3 * b0];
const conj = ([w, x, y, z]) => [w, -x, -y, -z];
const rotate = (q, v) => mul(mul(q, [0, ...v]), conj(q)).slice(1);
const FRAMES = ["inertial", "body"];
const split = (d, n) => Array.from({ length: n }, (_, i) => d.slice(36 * n * i, 36 * n * (i + 1)));

// The world of a setup row and its load.
async function scene(d, compiledQuirks) {
    const world = await createSystem(module, [0.3, -0.2, -9.81]);
    const n = d[0], at = 1 + 25 * n, m = d[at];
    for (let i = 0; i < n; i++) {
        const b = d.slice(1 + 25 * i, 26 + 25 * i), q = b.slice(7, 11);
        world.addBody({ mass: b[0], inertia: b.slice(1, 4), position: b.slice(4, 7), fixed: b[24] === 1 });
        world.setOrientation(i, q);
        world.setVelocity(i, b.slice(11, 14));
        world.setAngularVelocity(i, rotate(q, b.slice(14, 17)));
        world.setReferenceToCom(i, { position: b.slice(17, 20), orientation: b.slice(20, 24) });
    }
    const bodies = d.slice(at + 1, at + 1 + m), blocks = split(d.slice(at + 2 + m), m), frame = FRAMES[d[at + 1 + m]];
    const handle = world.addHydrodynamicLoad({ bodies, blocks, frame, compiledQuirks });
    const load = world.hydrodynamicLoad(handle);
    assert.deepEqual([load.bodies, load.getAddedMassFrame(), load.compiledQuirks, load.supportsCheckpoint()],
        [bodies, frame, compiledQuirks, true]);
    assert.deepEqual(load.getBodyAddedMassBlocks().map(rows => rows.flat()), blocks);
    return { world, load, handle, count: n };
}
const state = (world, count) => Array.from({ length: count }, (_, i) => {
    const s = world.state(i);
    return [...s.position, ...s.orientation, ...s.velocity, ...rotate(conj(s.orientation), s.angularVelocity)];
}).flat();

for (const [id, legacy] of [[0, false], [1, false], [2, false], [3, false], [2, true], [3, true]]) {
    const s = (legacy ? historical : scenes).get(id);
    const { load } = await scene(s[0], legacy), n = s[1].length;
    close(load.loadResidualF(Array.from({ length: n }, (_, i) => 0.05 * i), 0.7), s[1], 4e-14, `scene ${id} F`, "hooks");
    const w = Array.from({ length: n }, (_, i) => 0.1 * i - 0.4);
    close(load.loadResidualMv(Array(n).fill(0), w, 0.3), s[2], 4e-14, `scene ${id} Mv`, "hooks");
    close(load.loadKRM(1.3).flat(), s[3], 4e-14, `scene ${id} KRM`, "hooks");
}
for (const [id, solver, last = 60, every = 5, bound = 4e-13, legacy = false] of [[10, "psor"], [11, "psor"], [12, "bb"], [13, "bb"],
    [14, "apgd"], [15, "apgd"], [22, "psor"],
    [20, "psor", 4, 1, 1e-12], [21, "psor", 4, 1, 1e-12],
    [20, "psor", 4, 1, 1e-12, true], [21, "psor", 4, 1, 1e-12, true]]) {
    const s = (legacy ? historical : scenes).get(id);
    const { world, load, count } = await scene(s[0], legacy);
    world.setJointSolver(solver);
    if (id === 22) {
        const { position: p, orientation: q } = world.state(0);
        world.addLockRevolute(0, 1, rotate(q, [0.4, 0, 0]).map((x, i) => x + p[i]), q);
    }
    for (let step = 1; step <= last; step++) {
        if (step === 31) {
            const bytes = world.checkpoint();
            world.restore(bytes);
            assert.deepEqual(world.checkpoint(), bytes);
            load.setBodyAddedMassBlocks(split(s[4].slice(1), 3));
            load.setAddedMassFrame(FRAMES[s[4][0]]);
        }
        world.step(DT);
        if (step % every === 0) close(state(world, count), s[9 + step / every], bound, `scene ${id} step ${step}`, "steps");
    }
}
for (const [id, solver] of [[30, "bb-contact"], [31, "apgd"]]) {
    const s = scenes.get(id);
    const { world, load, count } = await scene(s[0], false);
    world.setNsc();
    world.setJointSolver(solver);
    // Scene 31 was generated with the original C++ APGD line search.
    if (solver === "apgd") world.setCompiledQuirks({ apgdSearch: true });
    world.setBbContactSettings({ maxIterations: 200 });
    world.setApgdSettings({ maxIterations: 200 });
    for (let step = 1; step <= 40; step++) {
        if (step === 31) load.setAddedMassFrame(FRAMES[s[4][0]]);
        const [x, y, z] = world.state(1).position, depth = z - 0.25;
        if (depth <= 0.01) {
            world.addContact({ a: 0, b: 1, pointA: [x, y, 0], pointB: [x, y, depth], normal: [0, 0, 1], depth,
                effectiveRadius: 0.25 }, { materials: [{ staticFriction: 0.3, slidingFriction: 0.3 },
                { staticFriction: 0.3, slidingFriction: 0.3 }] });
        }
        world.step(DT);
        if (step % 5 === 0) close(state(world, count), s[9 + step / 5], 1e-11, `scene ${id} step ${step}`, "contact");
    }
}
// By default a fixed body loads no other body: the first one, out of the fluid, falls freely.
{
    const { world } = await scene(scenes.get(20)[0], false), start = world.state(0).velocity;
    for (let i = 0; i < 4; i++) world.step(DT);
    world.state(0).velocity.forEach((v, i) =>
        assert.ok(Math.abs(v - start[i] - [0.3, -0.2, -9.81][i] * 4 * DT) < 1e-14));
}
// Closed form with new blocks of a body with itself, and the rejections.
{
    const diagonal = value => Array.from({ length: 6 }, (_, r) => Array.from({ length: 6 }, (_, c) => (r === c ? value : 0)));
    const world = await createSystem(module, [0, 0, -10]);
    world.addBody({ mass: 2 });
    world.addBody({ mass: 1, position: [5, 0, 0] });
    const handle = world.addHydrodynamicLoad({ bodies: [0], blocks: [diagonal(3)] }), load = world.hydrodynamicLoad(handle);
    world.step(0.1);
    assert.ok(Math.abs(world.state(0).velocity[2] + 0.1 * 20 / 5) < 1e-15);
    load.updateBodyAddedMassBlocks([diagonal(8)]);
    world.step(0.1);
    assert.ok(Math.abs(world.state(0).velocity[2] + 0.1 * 20 / 5 + 0.1 * 20 / 10) < 1e-15);
    const spring = world.addCustomLoad({ kind: "centerSpring", bodies: [1], rest: [0, 0, 0], stiffness: 1, cubic: 0,
        damping: 0, rotationalStiffness: 0, rotationalDamping: 0 });
    const before = [load.getBodyAddedMassBlocks(), load.getAddedMassFrame()], one = [diagonal(1)];
    for (const refused of [
        () => world.addHydrodynamicLoad({ bodies: [0, 1], blocks: one }),
        () => world.addHydrodynamicLoad({ bodies: [2], blocks: one }),
        () => world.addHydrodynamicLoad({ bodies: [], blocks: [] }),
        () => world.addHydrodynamicLoad({ bodies: [0, 0], blocks: [Array(72).fill(0), Array(72).fill(0)] }),
        () => world.addHydrodynamicLoad({ bodies: [0], blocks: [diagonal(NaN)] }),
        () => world.addHydrodynamicLoad({ bodies: [0], blocks: one, frame: "world" }),
        () => world.addHydrodynamicLoad({ bodies: [0], blocks: one, compiledQuirks: 1 }),
        () => load.setBodyAddedMassBlocks([Array(35).fill(0)]), () => load.setBodyAddedMassBlocks([...one, ...one]),
        () => load.updateBodyAddedMassBlocks([]), () => load.setAddedMassFrame("local"),
        () => load.loadResidualF(Array(11).fill(0), 1), () => load.loadResidualF(Array(12).fill(0), NaN),
        () => load.loadResidualMv(Array(12).fill(0), Array(6).fill(0), 1), () => load.loadKRM(Infinity),
        () => world.hydrodynamicLoad(spring), () => world.hydrodynamicLoad(spring + 1), () => world.hydrodynamicLoad(-1),
        () => world.customLoad(handle),
    ]) assert.throws(refused, undefined, String(refused));
    assert.deepEqual([load.getBodyAddedMassBlocks(), load.getAddedMassFrame()], before);
}
// Memory: the largest load (64 bodies), a second one that fills the limit of coefficients, a step with both, and one body
// above each limit.
{
    const { exports } = await WebAssembly.instantiate(module, {});
    const add = n => {
        const all = new Float64Array(n + 36 * n * n + 2);
        for (let i = 0; i < n; i++) all[i] = i;
        for (let i = 0; i < 6 * n; i++) all[n + i * 6 * n + i] = 1;
        const at = exports.mesh_values(all.length) >>> 0;
        new Float64Array(exports.memory.buffer, at, all.length).set(all);
        return exports.hydrodynamic_load_add(n);
    };
    const count = 64, rest = Math.floor(Math.sqrt(2 ** 18 / 36 - count * count));
    exports.reset(0, 0, -10);
    for (let i = 0; i <= count; i++) exports.add_body(1, i, 0, 0, 0, 0);
    assert.equal(exports.body_count(), count + 1);
    assert.equal(add(count + 1), -1);
    assert.equal(add(count), 0);
    assert.equal(add(rest + 1), -1);
    assert.equal(add(rest), 1);
    assert.equal(add(1), 2);
    assert.ok(exports.step(0.01));
    exports.mesh_values(1);
    new Float64Array(exports.memory.buffer, exports.mesh_values(1) >>> 0, 1)[0] = 1;
    assert.equal(exports.hydrodynamic_load_query(0, 3), 36 * count * count);
    exports.mesh_values(1);
    assert.ok(exports.memory.buffer.byteLength < 96 * 2 ** 20, `${exports.memory.buffer.byteLength}`);
    console.log(`memory ${exports.memory.buffer.byteLength}`);
}
console.log(`core hydrodynamics ok: ${Object.entries(worst).map(([k, v]) => `${k} ${v.toExponential(1)}`).join(", ")}`);
