// The translational functors of ChForceFunctors through Wasm, against src/tests/rust/utils-force-functors.sh: forces, stops,
// exportJSON byte for byte and the text of print_data.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createForceFunctors, createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("utils-force-functors.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
// Largest error relative to max(1, |C++|): 1.37e-15.
const TOLERANCE = 5e-15;
const t = await createForceFunctors(module);
const K = [[-0.5, -4000], [0, 0], [0.2, 1000], [0.6, 5000.5]];
const C = [[-2, -300], [-0.5, -50], [0.5, 40], [3, 200]];
const nk = t.nonlinearSpringForce([], 150);
K.forEach(([x, y]) => nk.addPointK(x, y));
const map = t.mapSpringDamperForce([-0.2, 0, 0.1, 0.3], [-1, 0.25, 2],
    [[-120.5, -40, 3.25, 60], [-100, 0, 20, 1234567], [1e-7, 15, 90, 200]], 12.5);
const byRow = t.mapSpringDamperForce([], [], [], -3);
byRow.addPointC(-1, [5, 6]);
byRow.addPointC(1.5, [-2, 7.125]);
assert.throws(() => byRow.evaluate(0, 0, 1, 0), RangeError);
byRow.setDeformations([0, 0.5]);
const own = t.linearSpringForce(200);
own.setStops([[0.005, 100], [0.055, 900]], [[0.015, 300], [0.001, 30]]);
const f = [t.linearSpringForce(1200, 25), nk, t.linearDamperForce(85.5), t.nonlinearDamperForce(C),
    t.degressiveDamperForce({ compression: 70 }), t.degressiveDamperForce({ compression: 70, expansion: 90 }),
    t.degressiveDamperForce({ compression: 70, degressivityCompression: 0.5, degressivityExpansion: 1.5 }),
    t.degressiveDamperForce({ compression: 70, degressivityCompression: 0.5, expansion: 90, degressivityExpansion: 1.5 }),
    t.linearSpringDamperForce(900, 40, -10), t.nonlinearSpringDamperForce(K, C, -7.5), map, byRow,
    t.nonlinearSpringForce([], 3), t.nonlinearDamperForce(), t.nonlinearSpringDamperForce([], [], 4), own,
    t.mapSpringDamperForce()];
let forces = 0, texts = 0, largest = 0;
function close(a, e) {
    const error = Math.abs(a - e) / Math.max(1, Math.abs(e));
    largest = Math.max(largest, error);
    forces++;
}
const text = codes => String.fromCharCode(...codes);
for (const step of [0, 1]) {
    if (step === 1) {
        f[0].enableStops(0.4, 0.6);
        f[0].setSpringCoefficient(750);
        f[0].setPreload(-30);
        f[1].enableStops(0.4, 0.6);
        f[1].setStops(2000, 3000.5);
        f[1].addPointK(1, 9000);
        f[2].setDampingCoefficient(20);
        f[3].addPointC(5, 260);
        f[8].enableStops(0.4, 0.6);
        f[8].setStops([[0, 0], [0.1, 1000]], [[0, 10], [0.2, 50], [0.05, 20]]);
        f[8].setSpringCoefficient(600);
        f[8].setDampingCoefficient(60);
        f[9].enableStops(0.6, 0.4);
        f[9].setPreload(12.5);
        f[9].addPointK(-1, -10000);
        f[9].addPointC(0, 0);
        f[10].enableStops(0.4, 0.6);
        f[11].addPointC(3, [8, 9]);
        f[12].enableStops(0.4, 0.6);
        f[12].setStops([], []);
        f[15].enableStops(0.4, 0.6);
    }
    for (const r of rows.filter(r => r[0] === 0 && r[2] === step)) close(f[r[1]].evaluate(0.25, r[3], r[4], r[5]), r[6]);
    for (const r of rows.filter(r => r[0] === 2 && r[2] === step)) {
        const json = f[r[1]].exportJSON();
        assert.equal(json, text(r.slice(3)));
        assert.equal(JSON.parse(json).type, f[r[1]].typeName());
        texts++;
    }
}
for (const r of rows.filter(r => r[0] === 1)) close(f[r[1]].evaluateStops(r[2]), r[3]);
const before = f.map(x => x.exportJSON());
for (const r of rows.filter(r => r[0] === 4)) assert.throws(() => f[r[1]].enableStops(0.1, 0.9), RangeError);
for (const r of rows.filter(r => r[0] === 3)) {
    assert.equal(f[r[1]].printData(), text(r.slice(2)));
    texts++;
}
assert.ok(largest <= TOLERANCE, `${largest}`);
assert.deepEqual([forces, texts], [392, 35]);
// Refused calls leave the functors unchanged.
for (const refused of [() => f[2].setPreload(1), () => f[3].enableStops(0.1, 0.2), () => f[4].setStops(1, 1),
    () => f[0].setDampingCoefficient(1), () => f[0].setSpringCoefficient(NaN), () => f[1].addPointK(0.2, 1),
    () => f[1].addPointC(0.2, 1), () => f[10].addPointC(2, [1, 1, 1, 1]), () => f[10].addPointC(3, [1]),
    () => f[10].setDeformations([1, 2]), () => f[0].setStops([[0, 0], [0, 1]], []), () => f[0].printData(),
    () => t.degressiveDamperForce({ compression: 1, degressivityExpansion: -1 }), () => t.linearDamperForce(Infinity),
    () => t.mapSpringDamperForce([0, 1], [1], [[1]]), () => t.nonlinearSpringForce([[1]])]) {
    assert.throws(refused, RangeError);
}
assert.deepEqual(f.map(x => x.exportJSON()), before);
// The tables of all functors hold 200,000 numbers, and the registry 256 functors.
t.clear();
const line = Array.from({ length: 49_999 }, (_, i) => [i, 1 / (i + 3)]);
const big = t.nonlinearSpringDamperForce(line, line);
big.addPointK(1e6, 1);
assert.throws(() => big.addPointK(2e6, 1), RangeError);
assert.ok(big.exportJSON().length > 2_000_000);
// Values that take no place in a table pass at the limit, and equal curves replace the earlier ones without end.
big.setPreload(3);
assert.throws(() => big.enableStops(0.1, 0.9), RangeError);
const memory = t.memoryBytes();
assert.ok(memory < 96 * 2 ** 20, `${memory}`);
t.clear();
const curve = Array.from({ length: 30_000 }, (_, i) => [i, i]);
const table = t.mapSpringDamperForce(), stopped = t.linearSpringForce(1);
for (let i = 0; i < 20; i++) {
    table.setDeformations(line.map(p => p[0] + i));
    stopped.setStops(curve, curve);
}
assert.throws(() => stopped.setStops([...curve, ...line.slice(30_000)], [...curve, ...line.slice(30_000)]), RangeError);
assert.equal(stopped.evaluateStops(1), 0);
t.clear();
for (let i = 0; i < 256; i++) t.linearDamperForce(i);
assert.throws(() => t.linearDamperForce(1), RangeError);
console.log(`utils_force_functors: ${forces} forces, ${texts} texts, largest error ${largest.toExponential(3)}, `
    + `largest memory ${(memory / 2 ** 20).toFixed(1)} MiB`);

// The map uses deformation. The custom travel limits use absolute length.
t.clear();
const combined = t.mapSpringDamperForce([-0.125, 0.125], [-1, 1], [[-3, -1], [1, 3]], 7);
combined.enableStops(0.375, 0.625);
combined.setStops([[0, 0], [0.25, 60]], [[0, 0], [0.25, 100]]);
for (const [length, stop] of [[0.25, 30], [0.375, 0], [0.5, 0], [0.625, 0], [0.75, -50]]) {
    for (const speed of [-2, -0.5, 0, 0.5, 2]) {
        const expected = 7 - 8 * (length - 0.5) - 2 * speed + stop;
        assert.equal(combined.evaluate(0, 0.5, length, speed), expected);
    }
}

const spec = JSON.stringify({ Preload: 7, Deformation: [0, 1], "Map Data": [[-1, 0, 0], [1, 0, 0]],
    "Minimum Length": 0.4, "Maximum Length": 0.6 });
const near = (value, expected) => assert.ok(Math.abs(value - expected) < 1e-8, `${value} vs ${expected}`);
for (const [length, force] of [[0.39, 1007], [0.4, 7], [0.5, 7], [0.6, 7], [0.61, -993]]) {
    const world = await createSystem(module, [0, 0, 0]);
    world.addBody({ mass: 4 });
    world.addBody({ mass: 2, position: [length, 0, 0] });
    const id = world.addTsda(0, 1, [0, 1, 0], [0, 1, 0], spec);
    near(world.springState(id).force, force);
    world.restore(world.checkpoint());
    near(world.springState(id).force, force);
    const dt = 0.001;
    world.step(dt);
    near(world.state(0).velocity[0], -force * dt / 4);
    near(world.state(1).velocity[0], force * dt / 2);
    near(world.state(0).angularVelocity[2], force * dt);
    near(world.state(1).angularVelocity[2], -force * dt);
}
