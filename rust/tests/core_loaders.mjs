// Replays rust/tests/core-loaders.csv (src/tests/rust/core-loaders.sh) through Wasm: ChLoad and the loaders of
// ChLoaderU.h, ChLoaderUV.h and ChLoaderUVW.h (createSystem's world.createLoad), then the defaults, the setters, the
// rejections and the memory.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-loaders.csv", import.meta.url), "utf8");
const scenes = new Map();
for (const line of csv.trim().split("\n")) {
    const [scene, hook, ...values] = line.split(",").map(Number);
    if (!scenes.has(scene)) scenes.set(scene, []);
    scenes.get(scene)[hook] = values;
}
const world = await createSystem(module, [0, 0, 0]);

// Bounds relative to max(1, |value|): 1e-12 for the closed form; a difference of 1e-8 carries the rounding of the largest
// load over 1e-8, so 1e-6 of it. Measured: closed form 4.8e-15, differences 2.8e-8.
const TOL = 1e-12, FD = 1e-6;
const worst = { closed: 0, difference: 0 };
function close(actual, expected, what, scale = 0) {
    assert.equal(actual.length, expected.length, what);
    actual.forEach((a, i) => {
        const error = Math.abs(a - expected[i]) / Math.max(scale || 1, Math.abs(expected[i]));
        assert.ok(error <= (scale ? FD : TOL), `${what} [${i}]: ${a} against ${expected[i]}`);
        const kind = scale ? "difference" : "closed";
        worst[kind] = Math.max(worst[kind], error);
    });
}

// The options of createLoad from the record of a scene.
function options(record) {
    let at = 0;
    const take = n => record.slice(at, (at += n));
    const [kind, density, size, mask] = take(4);
    const kinds = ["body", "cable", "hexahedron", "hexahedronFace", "tetrahedron", "tetrahedronFace", "shell", "node", "node"];
    const nodes = (count, slope) => Array.from({ length: count }, () => {
        const node = { position: take(3) };
        if (slope) node.slope = take(3);
        node.velocity = take(3);
        if (slope) node.slopeVelocity = take(3);
        node.reference = take(3);
        const [offset, active] = take(2);
        return { ...node, offset, fixed: active === 0 };
    });
    const loadable = { kind: kinds[kind] };
    if (kind === 0) {
        [loadable.x, loadable.w] = [take(7), take(6)];
        take(6);
        const [offset, active] = take(2);
        Object.assign(loadable, { offset, active: active === 1 });
    } else {
        loadable.density = density;
        if (kind === 1) loadable.area = size;
        if (kind === 6) Object.assign(loadable, { thickness: size, neighbours: [0, 1, 2].map(i => (mask >> i & 1) === 1) });
        loadable.nodes = nodes([0, 2, 8, 4, 4, 3, 5, 1, 1][kind], kind === 1 || kind === 8);
    }
    const [rule, a, b, c, law] = take(5);
    const loader = { rule: ["U", "atomicU", "UV", "atomicUV", "UVW", "atomicUVW"][rule], at: [a, b, c].slice(0, 1 + (rule >> 1)) };
    if (law === 0) {
        const [constant, u, v, w, ww] = [take(6), take(6), take(6), take(6), take(6)];
        const [stiffness, damping, stiff] = take(3);
        loader.force = { kind: "field", coefficients: { constant, u, v, w, ww }, stiffness, damping, stiff: stiff === 1 };
    } else if (law === 1) loader.force = { kind: "force", force: take(3) };
    else loader.force = { kind: "gravity", acceleration: take(3), density: take(1)[0] };
    const [compiled] = take(1);
    assert.equal(at, record.length);
    return { loadable, loader, compiledQuirks: compiled === 1 };
}

const zeros = Array(80).fill(0), ramp = zeros.map((_, i) => 0.1 * i - 0.4);
let count = 0;
for (const [scene, s] of scenes) {
    if (scene >= 100) continue;
    count++;
    const setup = options(s[0]), quirks = setup.compiledQuirks;
    const load = world.createLoad(setup);
    const name = hook => `scene ${scene} hook ${hook}`;
    close(load.computeQ(), s[1], name(1));
    const nx = load.numCoordsPosLevel(), nw = load.numCoordsVelLevel();
    close(load.computeQ(s[2].slice(0, nx), s[2].slice(nx)), s[3], name(3));
    close([nx, nw, load.numFieldCoords(), load.subBlocks().length, +load.isStiff(), +load.supportsCheckpoint(),
        // The generator prints the density of the volumes alone.
        s[4][6] === 0 ? 0 : load.density(), ...load.subBlocks().flatMap(b => [b.offset, b.size, +b.active])], s[4], name(4));
    close([...load.stateBlockX(), ...load.stateBlockW()], s[13], name(13));
    const largest = Math.max(1, ...s[1].map(Math.abs));
    const j = load.computeJacobian();
    close(j.k.flat(), s[5], name(5), largest);
    close(j.r.flat(), s[6], name(6), largest);
    // The documented load ends at Q(x, w), the C++ loader at its last difference.
    close(j.q, s[quirks ? 7 : 1], name(7));
    close(load.loadResidualF(zeros, 0.7), s[8], name(8));
    load.createJacobianMatrices();
    if (s[9]) close(load.loadResidualMv(zeros, ramp, 0.3), s[9], name(9));
    const md = load.loadLumpedMass(zeros, 0.5);
    close([...md.diagonal, md.error], s[10], name(10));
    close(load.loadKRM(0.9, -0.4, 1.3).flat(), s[11], name(11), 2 * largest);
    const dw = Array.from({ length: nw }, (_, i) => 0.01 * (i + 1) * (i % 2 ? -1 : 1));
    close(load.stateIncrement(load.stateBlockX(), dw), s[12], name(12));
    const update = load.update();
    close(update.q, s[quirks ? 14 : 1], name(14));
    assert.equal(update.k !== undefined, load.isStiff());
}
assert.equal(count, 47);

// The documented defaults: each block takes its own rows behind a fixed node, and a residual adds to what it is given.
{
    const load = world.createLoad({ ...options(scenes.get(40)[0]), compiledQuirks: false });
    const q = load.computeQ(), blocks = load.subBlocks();
    assert.deepEqual(blocks.map(b => b.active), [false, true]);
    const r = load.loadResidualF(Array(40).fill(1), 2);
    r.forEach((v, i) => {
        const row = i - blocks[1].offset;
        assert.ok(Math.abs(v - (row >= 0 && row < 6 ? 1 + 2 * q[6 + row] : 1)) < 1e-13);
    });
    // The pair spring on a fixed and a free body: B takes the opposite of the force on A.
    const body = (x, offset, active) => ({ x: [x, 0, 0, 1, 0, 0, 0], w: [0, 0, 0, 0, 0, 0], offset, active });
    const spring = { kind: "pairSpring", bodies: [body(0, 0, false), body(1, 6, true)], rest: [0, 0, 0], stiffness: 10, damping: 0 };
    const hooks = world.loadCustomHooks(spring, { w: Array(12).fill(0), dw: Array(12).fill(0) });
    assert.deepEqual(hooks.residualF, [0, 0, 0, 0, 0, 0, -10, 0, 0, 0, 0, 0]);
}
// The thickness of a triangle prism: an odd load vanishes, where the compiled points do not cancel.
const triangle = [[0, 0, 0], [1, 0, 0], [0, 1, 0]].map((position, i) => ({ position, offset: 3 * i }));
const shell = { kind: "shell", density: 1, thickness: 0.5, nodes: triangle };
const odd = { rule: "UVW", at: [3, 1, 2], force: { kind: "field", coefficients: { w: [0, 0, 1, 0, 0, 0] } } };
const sum = a => a.reduce((s, x) => s + x, 0);
{
    const documented = world.createLoad({ loadable: shell, loader: odd });
    assert.deepEqual(documented.integration(), { triangle: true, tetrahedron: false, trianglePrism: true });
    assert.ok(Math.abs(sum(documented.computeQ())) < 1e-15);
    const compiled = world.createLoad({ loadable: shell, loader: odd, compiledQuirks: true });
    assert.ok(Math.abs(sum(compiled.computeQ()) - 0.25 * (0.33333333333333 + 0.2) / 2) < 1e-13);
    // The compiled loop reads past the one triangle point of order 1.
    assert.throws(() => compiled.setLoader({ ...odd, at: [1, 1, 2] }));
    assert.deepEqual(compiled.getLoader(), odd);
}
// computeNF of the three interfaces.
{
    const load = world.createLoad({ loadable: shell, loader: odd });
    const surface = load.computeNF([0.2, 0.3], [0, 0, 2]), volume = load.computeNF([0.2, 0.3, 0.5], [0, 0, 2]);
    assert.ok(Math.abs(sum(surface.q) - 2) < 1e-15 && surface.detJ === 1);
    assert.deepEqual([volume.q, volume.detJ], [surface.q, 0.25]);
    assert.throws(() => load.computeNF([0.2], [0, 0, 2]));
    const cable = world.createLoad(options(scenes.get(0)[0])).computeNF([-1], [1, 2, 3, 0, 0, 0]);
    assert.deepEqual(cable.q, [1, 2, 3, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
}
// The setters, and refused calls that leave the load as it was.
{
    const force = { rule: "atomicUV", force: { kind: "force", force: [1, 2, 3] } };
    const load = world.createLoad({ loadable: shell, loader: force });
    assert.deepEqual(load.getForce(), [1, 2, 3]);
    load.setForce([4, 5, 6]);
    load.setApplication(0.5, 0.25);
    assert.deepEqual(load.getLoader(), { rule: "atomicUV", at: [0.5, 0.25], force: { kind: "force", force: [4, 5, 6] } });
    assert.ok(Math.abs(sum(load.computeQ()) - 15) < 1e-14);
    assert.equal(load.isStiff(), false);
    const before = [load.getLoader(), load.getLoadable(), load.computeQ()];
    for (const refused of [
        () => load.setForce([1, 2]), () => load.setForce([1, NaN, 2]), () => load.setApplication(0.5),
        () => load.setApplication(Infinity, 0), () => load.setLoader({ rule: "U", at: [1], force: force.force }),
        () => load.setLoader({ rule: "UV", at: [6, 1], force: force.force }),
        () => load.setLoader({ rule: "UV", at: [0, 1], force: force.force }),
        () => load.setLoader({ rule: "UV", at: [1.5, 1], force: force.force }),
        () => load.setLoader({ ...force, force: { kind: "unknown" } }),
        () => load.setLoadable({ ...shell, nodes: triangle.slice(1) }),
        () => load.setLoadable({ ...shell, thickness: 0 }),
        () => load.setLoadable({ ...shell, nodes: triangle.map(n => ({ ...n, offset: 1e9 })) }),
        () => load.setLoadable({ kind: "tetrahedron", density: 1, nodes: [...triangle, triangle[0]] }),
        () => load.computeQ([0], [0]), () => load.stateIncrement(Array(9).fill(0), Array(8).fill(0)),
        () => load.loadResidualF(Array(5).fill(0), 1), () => load.loadResidualF(Array(24577).fill(0), 1),
        () => load.loadLumpedMass([], 1), () => load.loadResidualMv(Array(9).fill(0), Array(8).fill(0), 1),
    ]) assert.throws(refused, undefined, String(refused));
    assert.deepEqual([load.getLoader(), load.getLoadable(), load.computeQ()], before);
    load.setLoadable({ ...shell, thickness: 0.25 });
    assert.equal(load.getLoadable().thickness, 0.25);
    assert.throws(() => world.createLoad({ loadable: shell, loader: force, unknown: 1 }));
}
// Memory: the raw export with its largest vectors, and one entry above, which it refuses.
{
    const { exports } = await WebAssembly.instantiate(module, {});
    const record = [7, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 5, 0, 0, 0, 1, 1, 2, 3];
    const call = (op, args) => {
        const all = [...record, ...args];
        const at = exports.mesh_values(all.length) >>> 0;
        new Float64Array(exports.memory.buffer, at, all.length).set(all);
        return exports.load_object(op, 0);
    };
    const size = 6 * 4096;
    assert.equal(call(7, [1, ...Array(size).fill(0)]), size);
    assert.equal(call(8, [1, 1, ...Array(size).fill(0)]), size / 2);
    assert.equal(call(7, [1, ...Array(size + 1).fill(0)]), -1);
    assert.equal(call(8, [1, 1, ...Array(size + 2).fill(0)]), -1);
    assert.equal(call(13, []), -1);
    exports.mesh_values(1);
    assert.ok(exports.memory.buffer.byteLength < 96 * 2 ** 20, `${exports.memory.buffer.byteLength}`);
}
console.log(`core loaders ok: ${count} scenes, closed form ${worst.closed.toExponential(1)}, differences ${worst.difference.toExponential(1)}`);
