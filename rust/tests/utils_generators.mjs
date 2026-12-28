// Replay utils-generators.csv (ChGenerator and ChMixtureIngredient) through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createGenerator, createRandomEngine, createSampler, createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const lines = (await readFile(new URL("utils-generators.csv", import.meta.url), "utf8")).trimEnd().split("\n");
const rows = lines.map(l => l.split(",").map(Number));
const TYPES = ["sphere", "ellipsoid", "box", "cylinder", "cone", "capsule"];
const METHODS = ["nsc", "smc"], SAMPLERS = ["grid", "hcp", "poisson"];
const SHAPES = { sphere: 0, ellipsoid: 1, box: 2, cylinder: 4, cone: 14, capsule: 6 };
// Relative to max(1, |C++|), double and float: the coefficients of a material come from distributions of float. The logarithm
// of Wasm can differ from that of the C library in the last digit.
const TOLERANCE = [1e-14, 5e-7];
const largest = [0, 0];

function compare(actual, expected, what, single = 0) {
    assert.equal(actual.length, expected.length, what);
    actual.forEach((a, i) => {
        const error = Math.abs(a - expected[i]) / Math.max(1, Math.abs(expected[i]));
        largest[single] = Math.max(largest[single], error);
        assert.ok(error <= TOLERANCE[single], `${what} column ${i}: ${a} ${expected[i]}`);
    });
}

const range = v => ({ mean: v[0], stddev: v[1], min: v[2], max: v[3] });
function apply(m, method, item, v) {
    switch (item) {
    case 1: {
        const [staticFriction, slidingFriction, restitution] = v;
        const rest = method === "nsc" ? { cohesion: v[3] } : { youngModulus: v[3], poissonRatio: v[4], adhesion: v[5] };
        return m.setDefaultMaterial({ staticFriction, slidingFriction, restitution, ...rest });
    }
    case 2: return m.setDefaultDensity(v[0]);
    case 3: return m.setDefaultSize(v);
    case 4: return m.setDistributionFriction(range(v));
    case 5: return m.setDistributionCohesion(range(v));
    case 6: return m.setDistributionYoung(range(v));
    case 7: return m.setDistributionPoisson(range(v));
    case 8: return m.setDistributionRestitution(range(v));
    case 9: return m.setDistributionDensity(range(v));
    default: return m.setDistributionSize({ mean: v[0], stddev: v[1], min: v.slice(2, 5), max: v.slice(5) });
    }
}

function create(g, r) {
    const [, , , domain, sampler] = r, [radius, halfHeight] = r.slice(12);
    const center = r.slice(9, 12), size = r.slice(12, 15), velocity = r.slice(15, 18);
    if (sampler === 3) return g.createObjectsBoxGrid({ distances: r.slice(5, 8), center, halfDimensions: size, velocity });
    if (domain === 0) return g.createObjectsBox({ center, halfDimensions: size, velocity });
    if (domain === 1) return g.createObjectsSphere({ center, radius, velocity });
    const name = `createObjectsCylinder${"XYZ"[domain - 2]}`;
    const f = { createObjectsCylinderX: g.createObjectsCylinderX, createObjectsCylinderY: g.createObjectsCylinderY,
        createObjectsCylinderZ: g.createObjectsCylinderZ }[name];
    return f({ center, radius, halfHeight, velocity });
}

function record(b, method) {
    const m = b.material;
    assert.deepEqual([b.collisionShapes.length, b.visualShapes.length], [1, 1]);
    assert.equal(b.collisionShapes[0].type, b.type);
    if (b.type === "cone") {
        for (const shape of [b.collisionShapes[0], b.visualShapes[0]]) {
            assert.equal(Math.abs(shape.frame.position[0]), 0);
            assert.equal(Math.abs(shape.frame.position[1]), 0);
            assert.equal(shape.frame.position[2], b.size[2] / 4);
        }
    }
    return [b.tag, TYPES.indexOf(b.type), b.density, ...b.size, b.mass, b.inertia[0], b.inertia[4], b.inertia[8],
        ...b.frame.position, ...b.velocity, m.staticFriction, m.slidingFriction, m.restitution,
        ...method === "nsc" ? [m.cohesion, 0, 0] : [m.adhesion, m.youngModulus, m.poissonRatio], SHAPES[b.type]];
}

let calls = 0, count = 0, memory = 0;
for (const [, id, code, compiled, startTag] of rows.filter(r => r[0] === 0)) {
    const own = rows.map((r, i) => [r, lines[i]]).filter(([r]) => r[1] === id && r[0] > 0);
    const kind = k => own.filter(([r]) => r[0] === k).map(([r]) => r);
    const method = METHODS[code], g = await createGenerator(module, { contactMethod: method, startTag, compiledQuirks: true });
    const plain = compiled ? await createGenerator(module, { contactMethod: method }) : null;
    const seen = [], ingredients = [];
    for (const r of kind(1)) {
        const m = g.addMixtureIngredient(TYPES[r[3]], r[4]);
        m.registerAddBodyCallback(b => seen.push(b));
        ingredients.push([m, plain?.addMixtureIngredient(TYPES[r[3]], r[4])]);
    }
    for (const r of kind(2)) for (const m of ingredients[r[2]]) if (m) apply(m, method, r[3], r.slice(4));
    const bodies = [], results = kind(4);
    kind(3).forEach((r, i) => {
        for (const [target, compiledQuirks] of [[g, true], ...plain ? [[plain, false]] : []]) {
            target.registerCreateObjectsCallback(r[8] ? (points, flags) => {
                points.forEach((p, k) => { if (p[0] > r[9]) flags[k] = false; });
            } : null);
            let sampler;
            if (r[4] < 3) {
                const separation = r[4] === 0 ? r.slice(5, 8) : r[5];
                sampler = target.setSampler({ sampler: SAMPLERS[r[4]], separation, compiledQuirks });
            }
            target.engine.seed(r[2]);
            const made = create(target, r), after = results[i];
            calls++;
            if (target === plain) {
                // The spacing of each axis, and a count of bodies without the refused points.
                assert.equal(plain.numBodies(), id === 8 ? 160 : after[4]);
                assert.equal(plain.getTotalNumBodies(), plain.numBodies());
                continue;
            }
            bodies.push(...made);
            assert.equal(g.engine.state(), after[2]);
            compare([sampler?.getSeparation() ?? 0], [after[3]], "separation");
            assert.deepEqual([g.numBodies(), g.getTotalNumBodies()], after.slice(4, 6));
            compare([g.getTotalMass(), g.getTotalVolume()], after.slice(6), "totals");
        }
    });
    const expected = kind(5);
    assert.equal(bodies.length, expected.length);
    assert.deepEqual(g.body(bodies.length - 1), bodies.at(-1));
    assert.deepEqual(new Set(seen.map(b => b.tag)), new Set(ingredients.length ? bodies.map(b => b.tag) : []));
    bodies.forEach((b, i) => {
        const a = record(b, method), e = expected[i].slice(3, -1);
        compare(a.slice(0, 16), e.slice(0, 16), `case ${id} body ${i}`);
        compare(a.slice(16), e.slice(16), `material, case ${id} body ${i}`, 1);
    });
    count += bodies.length;
    // C++ wrote the first line after it moved the body.
    const text = g.writeObjectInfo().trimEnd().split("\n");
    const file = own.filter(([r]) => r[0] === 6).map(([, l]) => `${l.split(",").slice(2).join(",")},`);
    assert.deepEqual(text.slice(1), file.slice(1));
    memory = Math.max(memory, g.memoryBytes());
}
assert.equal(calls, 16);
assert.equal(count, 1781);

// Bodies in a rigid system: the ids, the positions of the file, and a step.
{
    const system = await createSystem(module, [0, 0, -9.81]);
    system.setNsc();
    system.addBody({ position: [5, 5, 5], radius: 1, mass: 1 });
    const g = system.createGenerator({ startTag: 10, sampler: { sampler: "grid", separation: 0.5 } });
    const m = g.addMixtureIngredient("sphere", 1);
    m.setDefaultSize([0.1, 0, 0]);
    m.setDefaultMaterial({ cohesion: 2 });
    const box = { halfDimensions: [0.5, 0.5, 0], velocity: [0, 0, 1] };
    assert.throws(() => g.createObjectsBox(box), RangeError);
    assert.equal(g.numBodies(), 0);
    m.setDefaultMaterial();
    const made = g.createObjectsBox(box);
    assert.deepEqual(made.map(b => b.id), [1, 2, 3, 4, 5, 6, 7, 8, 9]);
    assert.equal(made[8].tag, 18);
    assert.deepEqual(system.state(1).position, [-0.5, -0.5, 0]);
    system.step(0.01);
    const z = Number(g.writeObjectInfo().split("\n")[0].split(",")[3]);
    assert.ok(z > 0.008 && z < 0.01, `${z}`);
    // A system holds no cones; the refused call leaves the sampler, the engine and the bodies.
    g.addMixtureIngredient("cone", 1e9);
    const state = g.engine.state();
    assert.throws(() => g.createObjectsBox(box), RangeError);
    assert.deepEqual([g.numBodies(), g.engine.state()], [9, state]);
    // An NSC cohesion needs the step of the system.
    const sticky = system.createGenerator({ sampler: { sampler: "grid", separation: 0.5 }, cohesionStep: 0.01 });
    const glue = sticky.addMixtureIngredient("sphere", 1);
    glue.setDefaultSize([0.1, 0, 0]);
    glue.setDefaultMaterial({ cohesion: 2 });
    assert.equal(sticky.createObjectsBox({ ...box, center: [0, 0, 9] }).length, 9);
    // An SMC generator does not fit this system.
    assert.throws(() => system.createGenerator({ contactMethod: "smc" })
        .createObjectsBoxGrid({ distances: [1, 1, 1], halfDimensions: [1, 1, 1] }), RangeError);
}

// The example of rust/README.md.
{
    const system = await createSystem(module, [0, 0, -9.81]);
    system.setNsc();
    const generator = system.createGenerator({ sampler: { sampler: "poisson", separation: 0.25, seed: 7 } });
    const ball = generator.addMixtureIngredient("sphere", 0.7);
    ball.setDistributionSize({ mean: 0.1, stddev: 0.02, min: [0.05, 0.05, 0.05], max: [0.12, 0.12, 0.12] });
    ball.setDefaultDensity(2500);
    generator.addMixtureIngredient("box", 0.3).setDefaultSize([0.08, 0.06, 0.05]);
    const bodies = generator.createObjectsBox({ center: [0, 0, 1], halfDimensions: [1, 1, 0.5] });
    assert.ok(bodies.length > 100 && new Set(bodies.map(b => b.type)).size === 2);
    assert.deepEqual(system.state(bodies.length - 1).position, bodies.at(-1).frame.position);
}

// Refused input.
{
    const g = await createGenerator(module, { contactMethod: "smc" });
    const m = g.addMixtureIngredient("box", 1);
    assert.throws(() => g.addMixtureIngredient("torus", 1), RangeError);
    assert.throws(() => g.addMixtureIngredient("box", 0), RangeError);
    assert.throws(() => m.setDefaultSize([1, 0, 1]), RangeError);
    assert.throws(() => m.setDefaultDensity(-1), RangeError);
    assert.throws(() => m.setDefaultMaterial({ cohesion: 1 }), RangeError);
    assert.throws(() => m.setDistributionPoisson({ mean: 0.3, stddev: 0.1, min: 0.2, max: 0.6 }), RangeError);
    assert.throws(() => m.setDistributionSize({ mean: 1, stddev: 1, min: [1, 1, 1], max: [2, 2, 0.5] }), RangeError);
    assert.throws(() => m.registerAddBodyCallback(1), RangeError);
    assert.throws(() => g.setStartTag(0.5), RangeError);
    // No sampler yet.
    assert.throws(() => g.createObjectsBox({ halfDimensions: [1, 1, 1] }), RangeError);
    g.registerCreateObjectsCallback((points, flags) => { flags.length = 0; });
    assert.throws(() => g.createObjectsBoxGrid({ distances: [3, 3, 3], halfDimensions: [1, 1, 1] }), RangeError);
    assert.equal(g.writeObjectInfo(), "");
}

// The callback that chooses the points draws from the engine after the sampler, as in C++, and a call of the
// generator inside it is refused. A callback that throws leaves the engine.
{
    const make = async f => {
        const g = await createGenerator(module, { sampler: { sampler: "poisson", separation: 0.4, seed: 3 } });
        g.registerCreateObjectsCallback(f && ((points, flags) => f(g, points, flags)));
        return g;
    };
    const box = { halfDimensions: [1, 1, 1] };
    const plain = await make(null);
    plain.createObjectsBox(box);
    const draw = { mean: 0, stddev: 1, min: -9, max: 9, count: 3 };
    const states = [];
    const g = await make(g => { states.push(g.engine.state()); g.engine.sampleTruncated(draw); states.push(g.engine.state()); });
    const bodies = g.createObjectsBox(box).length;
    const points = await createSampler(module, { sampler: "poisson", separation: 0.4, seed: 3 });
    assert.equal(points.sample({ volume: { box: [1, 1, 1] } }).length, bodies);
    assert.equal(states[0], points.engine.state());
    // One canonical number, two engine values, chooses the ingredient of each body.
    const engine = await createRandomEngine(module, states[1]);
    let x = BigInt(states[1]);
    for (let i = 0; i < 2 * bodies; i++) x = x * 16807n % 2147483647n;
    assert.equal(g.engine.state(), Number(x));
    assert.notEqual(engine.state(), g.engine.state());
    const thrower = await make(() => { throw new Error("stop"); });
    const before = thrower.engine.state();
    assert.throws(() => thrower.createObjectsBox(box), /stop/);
    assert.deepEqual([thrower.engine.state(), thrower.numBodies()], [before, 0]);
    const nested = await make(g => { g.createObjectsBoxGrid({ distances: [1, 1, 1], halfDimensions: [1, 1, 1] }); });
    assert.throws(() => nested.createObjectsBox(box), RangeError);
    assert.deepEqual([nested.engine.state(), nested.numBodies()], [before, 0]);
    nested.registerCreateObjectsCallback(null);
    assert.equal(nested.createObjectsBox(box).length, bodies);
}

// The largest accepted number of bodies, 2^14 in a system, and one more.
{
    const system = await createSystem(module);
    system.setNsc();
    const g = system.createGenerator();
    g.addMixtureIngredient("capsule", 1).setDefaultSize([0.1, 0, 0.1]);
    const grid = { distances: [1, 1, 1], halfDimensions: [63.5, 63.5, 0] };
    let start = performance.now();
    assert.equal(g.createObjectsBoxGrid(grid).length, 2 ** 14);
    console.log(`2^14 bodies: ${(performance.now() - start).toFixed(0)} ms, ${(g.memoryBytes() / 2 ** 20).toFixed(1)} MiB`);
    memory = Math.max(memory, g.memoryBytes());
    assert.throws(() => g.createObjectsBoxGrid({ distances: [1, 1, 1], halfDimensions: [0, 0, 0] }), RangeError);
    assert.equal(g.numBodies(), 2 ** 14);
}
// Too many sites, and the 64 generators of an instance.
{
    const system = await createSystem(module);
    system.setNsc();
    const g = system.createGenerator({ sampler: { sampler: "poisson", separation: 0.1 } });
    g.addMixtureIngredient("sphere", 1);
    const state = g.engine.state();
    for (const h of [1e3, 1e300]) {
        const halfDimensions = [h, h, h];
        assert.throws(() => g.createObjectsBox({ halfDimensions }), RangeError);
        assert.throws(() => g.createObjectsBoxGrid({ distances: [1, 1, 1], halfDimensions }), RangeError);
    }
    assert.deepEqual([g.numBodies(), g.engine.state()], [0, state]);
    for (let i = 1; i < 64; i++) system.createGenerator();
    assert.throws(() => system.createGenerator(), RangeError);
}
assert.ok(memory < 96 * 2 ** 20, `${memory}`);
console.log(`utils_generators: ${calls} calls, ${count} bodies, largest error ${largest[0].toExponential(3)} double, ${largest[1].toExponential(3)} float`);
