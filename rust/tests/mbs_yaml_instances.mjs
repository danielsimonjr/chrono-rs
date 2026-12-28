// The same models and ChParserMbsYAML trace as mbs_yaml_instances.rs, through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMbsYamlParser } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = path => readFile(new URL(path, import.meta.url), "utf8");
const MACHINE = await read("mbs-yaml-instances-model.yaml"), CABLES = await read("mbs-yaml-instances-cables.yaml");
const SETTINGS = "simulation:\n  end_time: 1\n  gravity: [0.5, -1, -9.81]\n";
const SOLVER = "chrono-version: 11.0\ncontact_method: SMC\nintegrator:\n  type: EULER_IMPLICIT_LINEARIZED\n" +
    "  time_step: 1e-3\nsolver:\n  type: SPARSE_LU\n";
const BARE = MACHINE.split("# with drives\n")[0];
// Without the bushing, the only load left.
const PLAIN = BARE.replace(/ {4}- name: mount[^]*?(?= {2}constraints:)/, "");
assert.ok(PLAIN.length < BARE.length);
const BODIES = ["ground", "b1", "b2", "b3", "b4", "b5", "b6", "b7"];
const NAMES = [...BODIES, "pin", "mount", "rod", "spring", "twist", "slide", "spin", "cable", "weight"];
const PREFIXES = ["a_", "b_", "c_"];
const MESSAGES = ["No YAML model loaded", "No MBS model loaded", "Incorrect model instance number", "Invalid body name",
    "Invalid motor name", "Invalid controller name", "Invalid motor"];
const turn = (axis, angle) => [Math.cos(angle / 2), ...axis.map(v => v * Math.sin(angle / 2))];
const FRAMES = [{ position: [1, 0, 0.5], rotation: turn([0, 0, 1], 0.4) },
    { position: [-1, 0.5, 0], rotation: turn([1, 0, 0], -0.7) }, { position: [0, 0, 2], rotation: turn([0, 1, 0], 0.2) }];
// The bounds of mbs_yaml_instances.rs, which holds the measured errors and their causes.
const BOUNDS = [6e-11, 1.5e-8], PLAIN_BOUNDS = [3e-13, 1.5e-10];
const OUTPUT_BOUNDS = [1.5e-6, 4e-7, 4e-7, 2e-13, 6e-9, 3e-15, 1.5e-12, 1.5e-6];
const reference = (await read("mbs-yaml-instances.csv")).trim().split("\n").map(line => line.split(",").map(Number));
const rows = (number, kind) => reference.filter(r => r[0] === number && r[1] === kind).map(r => r.slice(2));

async function load(model, instances, compiledQuirks, simulation = SETTINGS) {
    const parser = await createMbsYamlParser(source, { simulation, solver: SOLVER, model }, { compiledQuirks });
    for (let i = 0; i < instances; i++) assert.equal(parser.populate(FRAMES[i], PREFIXES[i]), i);
    return parser;
}
class Push {
    speed = 0;
    x = 0;
    initialize(parser, instance) {
        this.read = () => parser.state().bodies[this.body].velocity[2];
        this.body = parser.findBodyByName("b4", instance);
    }
    synchronize(time) { this.speed = this.read() + time; }
    advance(step) { this.x += step * (1 + this.speed); }
    getLoad() { return [1 + this.x, -2 + this.speed, 3 * this.x]; }
}
class Spin {
    time = 0;
    x = 0;
    initialize(_, instance) { this.gain = 1 + instance; }
    synchronize(time) { this.time = time; }
    advance(step) { this.x += step * Math.cos(5 * this.time); }
    getActuation() { return this.gain * (0.4 + this.x + 2 * this.time); }
}
const values = b => [...b.position, ...b.rotation, ...b.velocity, ...b.angularVelocity];
const largest = {};
function check(name, worst, bounds) {
    largest[name] = worst;
    assert.ok(worst.every((e, i) => e <= bounds[i]), `${name}: ${worst} above ${bounds}`);
}
function compare(parser, list, names, step, worst) {
    const state = parser.state(), now = list.filter(r => r[0] === step);
    assert.ok(now.length > 0);
    assert.equal(now.length, names.slice(1).reduce((n, name) => n + parser.findBodiesByName(name).length, 0));
    for (const r of now) {
        assert.ok(Math.abs(state.time - r[3]) < 1e-14);
        const body = state.bodies[parser.findBodiesByName(names[r[2]])[r[1]]];
        values(body).forEach((v, k) => { worst[+(k > 6)] = Math.max(worst[+(k > 6)], Math.abs(v - r[4 + k])); });
    }
}

// Populate, the controllers and the Apply functions.
for (const number of [0, 1, 2, 4]) {
    const list = rows(number, 0), parser = await load(MACHINE, 2, true), worst = [0, 0];
    if (number < 2) parser.attachLoadController(new Push(), "push", 0);
    if (number === 0) parser.attachMotorController(new Spin(), "spin", 1);
    if (number === 1) parser.attachLoadController(new Push(), "push", 1);
    if (number === 2) parser.attachMotorController(new Spin(), "spin", 0);
    if (number === 0) compare(parser, list, BODIES, 0, worst);
    for (let step = 1; step <= 20; step++) {
        if (number === 4) {
            const { time } = parser.info();
            parser.applyLoadControllerLoads({ push: [1 + time, 2, -3] });
            parser.applyMotorControllerActuations({ spin: 0.3 + 4 * time });
        }
        parser.step();
        compare(parser, list, BODIES, step, worst);
    }
    check(`case ${number}`, worst, BOUNDS);
}

// Depopulate.
for (const [number, gone] of [[3, 0], [5, 1]]) {
    const list = rows(number, 0), parser = await load(PLAIN, 3, true), worst = [0, 0];
    for (let step = 1; step <= 20; step++) {
        if (step === 6) {
            parser.depopulate(gone);
            if (number === 3) assert.deepEqual(rows(number, 4).map(r => r[1]),
                [parser.info().numInstances, parser.findBodiesByName("b1").length]);
        }
        parser.step();
        compare(parser, list, BODIES, step, worst);
    }
    check(`case ${number}`, worst, PLAIN_BOUNDS);
}
{
    const parser = await load(MACHINE, 2, true), worst = [0, 0];
    parser.depopulate(0);
    parser.step();
    compare(parser, rows(13, 0), BODIES, 1, worst);
    check("case 13", worst, [1e-15, 2e-15]);
}

// HasModelData, HasSolverData, GetNumInstances, CreateSystem and the exceptions.
{
    const code = call => {
        try { call(); } catch (error) {
            assert.ok(error instanceof RangeError);
            // The code of the longest message at the end of the text.
            const ends = MESSAGES.map((m, i) => error.message.endsWith(m) ? i + 1 : 0);
            return Math.max(...ends);
        }
        return 0;
    };
    const has = p => { const i = p.info(); return [+i.hasModelData, +i.hasSolverData, i.numInstances]; };
    const push = new Push(), spin = new Spin();
    const empty = await createMbsYamlParser(source, {}, { compiledQuirks: true });
    const got = [has(empty), [code(() => empty.populate())], [empty.info().numInstances],
        [code(() => empty.attachLoadController(push, "push", 0))], [code(() => empty.attachMotorController(spin, "spin", 0))],
        [+(empty.info().contactMethod === "NSC"), ...empty.info().gravity]];
    const p = await load(MACHINE, 0, true);
    got.push(has(p), [code(() => p.attachLoadController(push, "push", 0))]);
    p.populate(FRAMES[0], "a_");
    for (const call of [
        () => p.attachLoadController(push, "none", 0), () => p.attachLoadController(push, "push", 1),
        () => p.attachMotorController(spin, "none", 0), () => p.attachMotorController(spin, "slide", 0),
        () => p.attachMotorController(spin, "spin", 1), () => p.findBodyByName("none"), () => p.findBodyByName("b1", 1),
        () => p.findMotorByName("none"), () => p.findMotorByName("spin", 1), () => p.findMeshByName("none"),
        () => p.findNodeXYZ("none", 0), () => p.findNodeXYZrot("none", 0),
        () => p.applyLoadControllerLoads({ none: [0, 0, 0] }), () => p.applyMotorControllerActuations({ none: 0 }),
        () => p.applyMotorControllerActuations({ slide: 0 })]) got.push([code(call)]);
    got.push([p.findBodiesByName("none").length + p.findMotorsByName("none").length + p.findMeshesByName("none").length]);
    const want = rows(9, 1);
    assert.equal(got.length, want.length);
    got.forEach((g, i) => assert.deepEqual([i, ...g].map(v => v + 0), want[i].slice(0, g.length + 1)));
}

// GetOutputComponents, in the order of the numbers of ChOutputASCII.
function output(parser) {
    const c = parser.outputComponents(), out = [];
    const add = (list, full, v) => out.push([list, 26 * PREFIXES.indexOf(full.slice(0, 2)) + NAMES.indexOf(full.slice(2)), ...v]);
    for (const b of c.bodies) add(0, b.name, [...b.com, ...b.ref]);
    for (const { name, values: v, violations } of c.joints)
        add(1, name, [...v.slice(0, 3), ...v.slice(6, 9), ...v.slice(3, 6), ...v.slice(9), ...violations]);
    [c.bushings, c.tsdas, c.rsdas, c.linMotors, c.rotMotors].forEach((list, i) => {
        for (const item of list) add(2 + i, item.name, item.values);
    });
    for (const m of c.meshNodes) for (const n of m.nodes) add(7, m.mesh, [n.id, ...n.values, ...n.slope]);
    return out;
}
function compareOutput(got, want) {
    assert.equal(got.length, want.length);
    for (const g of got) {
        const w = want.find(w => w[1] === g[0] && w[2] === g[1] && (g[0] < 7 || w[4] === g[2]));
        assert.equal(g.length - 2, w[3]);
        g.slice(2).forEach((v, i) => assert.ok(
            Math.abs(v - w[4 + i]) <= OUTPUT_BOUNDS[g[0]] * Math.max(1, Math.abs(w[4 + i])), [g[0], g[1], i, v, w[4 + i]].join()));
    }
}
{
    const parser = await load(MACHINE, 2, true), want = rows(6, 2);
    parser.attachLoadController(new Push(), "push", 0);
    parser.attachMotorController(new Spin(), "spin", 1);
    for (let frame = 0; frame < 3; frame++) {
        for (let i = 0; frame && i < 10; i++) parser.step();
        compareOutput(output(parser), want.filter(r => r[0] === frame));
    }
}

// The cable meshes.
for (const number of [7, 8]) {
    const parser = await load(CABLES, 0, true), worst = [0, 0], nodes = rows(number, 3), numbers = rows(number, 4);
    parser.populate({}, "a_");
    if (number === 8) parser.populate(FRAMES[1], "b_");
    const meshes = parser.findMeshesByName("cable");
    for (let step = 0; step <= 20; step++) {
        if (step) parser.step();
        compare(parser, rows(number, 0), ["ground", "weight"], step, worst);
        const now = nodes.filter(r => r[0] === step), list = meshes.map(m => parser.meshNodes(m));
        assert.equal(now.length, 5 * meshes.length);
        for (const r of now) {
            const n = list[r[1]][r[2]];
            [...n.position, ...n.slope, ...n.velocity].forEach((v, k) => {
                worst[+(k > 5)] = Math.max(worst[+(k > 5)], Math.abs(v - r[3 + k]));
            });
        }
    }
    check(`case ${number}`, worst, [1e-10, 3e-9]);
    if (number === 7) {
        compareOutput(output(parser), rows(7, 2));
        const shapes = parser.meshShapes("cable");
        assert.equal(shapes.length, numbers[0][1]);
        assert.deepEqual(shapes[0], { data: "speed", glyph: "NONE", colormap: "Blue", range: [0, 1.5], smooth: true,
            wireframe: false, symbolsThickness: numbers[1][4], symbolsColor: shapes[0].symbolsColor });
        assert.deepEqual([shapes[1].data, shapes[1].glyph, shapes[1].symbolsThickness, shapes[1].symbolsColor],
            ["none", "NODE_DOT_POS", numbers[2][4], [1, 0, 0]]);
    } else {
        const { mesh, node } = parser.findNodeXYZ("cable", 7, 0);
        assert.deepEqual([mesh, node], [parser.findMeshByName("cable", 1), 2]);
        assert.deepEqual(parser.meshNodes(mesh)[node].position, numbers[0].slice(1, 4));
        for (const i of [0, 1]) assert.equal(parser.meshShapes("cable", i).length, numbers[1 + i][1]);
    }
}

// By default a removed instance leaves with all its elements and the others move as if it had never been there.
{
    const alone = await load(MACHINE, 0, false), parser = await load(MACHINE, 3, false);
    alone.populate(FRAMES[1], "b_");
    for (let step = 0; step < 20; step++) {
        if (step === 5) {
            parser.depopulate(2);
            parser.depopulate(0);
            assert.deepEqual([parser.info().numInstances, parser.info().firstBodies], [1, [8]]);
        }
        for (const p of [alone, parser]) {
            const { time } = p.info();
            p.applyLoadControllerLoads({ push: [1, time, 2] });
            p.applyMotorControllerActuations({ spin: 1 + time });
            p.step();
        }
    }
    const { bodies } = parser.state();
    assert.deepEqual([bodies[0], bodies[16]], [null, null]);
    assert.deepEqual(bodies.slice(8, 16), alone.state().bodies);
    assert.equal(parser.populate(FRAMES[2], "d_"), 1);
    // The compiled parser leaves the bushing of the removed instance on the bodies that take the places of its own.
    const bare = await load(BARE, 2, false), worst = [0, 0];
    bare.depopulate(0);
    for (let step = 0; step < 20; step++) bare.step();
    compare(bare, rows(14, 0), BODIES, 20, worst);
    assert.ok(worst[1] > 1e-3);
}

// By default each controller drives its own instance, and an applied actuation is the setpoint.
{
    const spins = p => p.outputComponents().rotMotors.map(m => m.values[1]);
    const near = (list, want) => list.forEach((v, i) => assert.ok(Math.abs(v - want[i]) < 1e-10, `${v} ${want[i]}`));
    const parser = await load(MACHINE, 2, false);
    parser.attachMotorController(new Spin(), "spin", 1);
    assert.throws(() => parser.attachMotorController(new Spin(), "spin", 1), /a controller is attached/);
    parser.attachLoadController(new Push(), "push", 0);
    parser.attachLoadController(new Push(), "push", 1);
    parser.step();
    near(spins(parser), [0, 0.802]);
    // The controller follows its instance.
    parser.depopulate(0);
    parser.step();
    near(spins(parser), [2 * (0.4 + 1e-3 + 1e-3 * Math.cos(5e-3) + 2e-3)]);
    const applied = await load(MACHINE, 2, false);
    applied.applyMotorControllerActuations({ spin: 0.3 });
    applied.step();
    near(spins(applied), [0.3, 0.3]);
}

// Unit cable and poses shared with utest_PARSERS_mbs_instances.cpp and the native replay.
{
    const cable = CABLES.replace("end_point: [0.5,", "end_point: [1,").replace("location: [0.6,", "location: [1,");
    const parser = await load(cable, 0, false);
    const a = Math.cos(0.35) * Math.SQRT1_2, b = Math.sin(0.35) * Math.SQRT1_2;
    const poses = [{}, {}, { position: [2, 3, 4] }, { position: [2, 3, 4], rotation: [a, b, b, a] }];
    for (const [i, pose] of poses.entries()) {
        parser.populate(pose, `${i}_`);
        const slope = i === 3 ? [0, 1, 0] : [1, 0, 0];
        for (let n = 0; n <= 4; ++n) {
            const { mesh, node } = parser.findNodeXYZ("cable", n, i);
            assert.equal(mesh, i);
            assert.equal(node, n);
            const x = parser.meshNodes(mesh)[node];
            for (let j = 0; j < 3; ++j) {
                const expected = (pose.position?.[j] ?? 0) + slope[j] * n * 0.25;
                assert.ok(Math.abs(x.position[j] - expected) < 1e-12);
                assert.ok(Math.abs(x.slope[j] - slope[j]) < 1e-12);
            }
        }
        assert.throws(() => parser.findNodeXYZrot("cable", 0, i), RangeError);
    }
    parser.depopulate(0);
    parser.populate({}, "new_");
    assert.equal(parser.findMeshesByName("cable").length, 4);
}

// By default the beams of an instance stand in its model frame. A turn about gravity keeps the problem the same.
{
    const parser = await load(CABLES, 0, false), size = Math.hypot(0.5, 1, 9.81);
    const place = { position: [3, 1, 2], rotation: turn([0.5 / size, -1 / size, -9.81 / size], 0.9) };
    parser.populate({}, "a_");
    parser.populate(place, "b_");
    for (let step = 0; step < 20; step++) parser.step();
    const at = i => { const { mesh, node } = parser.findNodeXYZ("cable", 3, i); return parser.meshNodes(mesh)[node].position; };
    const [w, x, y, z] = place.rotation, [a, b, c] = at(0);
    const moved = [(1 - 2 * (y * y + z * z)) * a + 2 * (x * y - w * z) * b + 2 * (x * z + w * y) * c + 3,
        2 * (x * y + w * z) * a + (1 - 2 * (x * x + z * z)) * b + 2 * (y * z - w * x) * c + 1,
        2 * (x * z - w * y) * a + 2 * (y * z + w * x) * b + (1 - 2 * (x * x + y * y)) * c + 2];
    at(1).forEach((v, i) => assert.ok(Math.abs(v - moved[i]) < 1e-9));
    assert.deepEqual([0, 1].map(i => parser.meshShapes("cable", i).length), [2, 2]);
    assert.throws(() => parser.findNodeXYZ("cable", 5, 0), RangeError);
    parser.depopulate(0);
    assert.equal(parser.findMeshesByName("cable").length, 1);
    parser.step();
}

// WriteOutput and the methods of the base class.
{
    const none = await load(MACHINE, 1, false);
    assert.equal(none.writeOutput(0, 0), false);
    assert.equal(none.outputFile(), null);
    const parser = await load(MACHINE, 1, false, `${SETTINGS}output:\n  format: ASCII\n  mode: FRAMES\n  fps: 100\n`);
    assert.equal(parser.settings().name, "machine");
    assert.equal(parser.writeOutput(0, 0), true);
    parser.step();
    assert.equal(parser.writeOutput(1, 1e-3), true);
    const { name, bytes } = parser.outputFile(), text = new TextDecoder().decode(bytes);
    assert.match(name, /machine/);
    for (const part of ["b1", "pin", "mount", "spring", "twist", "slide", "spin"])
        assert.equal(text.split(`'a_${part}'`).length, 3, part);
    // GetMotorActuationTypeString
    assert.deepEqual([0, 1, 2, 3, 4].map(parser.motorActuationTypeString), ["position", "speed", "force", "none", "unknown"]);
}

// A refused call changes nothing.
{
    const parser = await load(MACHINE, 2, false), before = [parser.state(), parser.info(), parser.outputComponents()];
    for (const call of [
        () => parser.populate({ position: [NaN, 0, 0] }), () => parser.populate({ position: [1e300, 0, 0] }),
        () => parser.populate({ rotation: [2, 0, 0, 0] }), () => parser.populate({}, "x".repeat(257)),
        () => parser.populate({}, "a\n"), () => parser.populate({}, "a\0"), () => parser.populate({ position: [0, 0] }),
        () => parser.depopulate(2), () => parser.depopulate(-1), () => parser.depopulate(1.5), () => parser.depopulate(null),
        () => parser.applyLoadControllerLoads({ push: [0, 0, 1], zzz: [1, 0, 0] }),
        () => parser.applyLoadControllerLoads({ push: [NaN, 0, 0] }), () => parser.applyLoadControllerLoads(null),
        () => parser.applyMotorControllerActuations({ spin: 1, zzz: 1 }),
        () => parser.applyMotorControllerActuations({ spin: Infinity }),
        () => parser.attachLoadController({}, "push", 0), () => parser.attachLoadController(new Push(), "push", null),
        () => parser.attachLoadController({ initialize() { throw new RangeError("no"); }, getLoad() {} }, "push", 0),
        () => parser.findBodyByName("b1", 2), () => parser.findBodyByName("b1", 2 ** 32), () => parser.meshNodes(0)])
        assert.throws(call, RangeError, `${call}`);
    assert.deepEqual([parser.state(), parser.info(), parser.outputComponents()], before);
    // The controller whose initialize failed is not attached.
    parser.attachLoadController({ getLoad: () => [NaN, 0, 0] }, "push", 0);
    assert.throws(() => parser.step(), RangeError);
    assert.deepEqual(parser.state(), before[0]);
    // The compiled class leaves elements behind that write to the bodies of other instances, or outside of the matrix.
    const bare = await load(BARE, 2, true);
    assert.throws(() => bare.depopulate(0), /leaves loads, motors or meshes/);
    const compiled = await load(MACHINE, 2, true);
    assert.throws(() => compiled.depopulate(1), /leaves loads, motors or meshes/);
    compiled.depopulate(0);
    assert.throws(() => compiled.populate(FRAMES[0], "c_"), /reads outside of its lists/);
    assert.throws(() => compiled.findBodyByName("b1"), /Incorrect model instance number/);
    for (const files of [null, { model: 1 }, { model: "a\0" }, { model: " ".repeat(1024 * 1024 + 1) }, { model: "[" }, { solver: "a: 1" }])
        await assert.rejects(createMbsYamlParser(source, files), RangeError);
}

// The largest number of instances and of elements, and one more; the memory stays below 96 MiB.
{
    const memories = [], instantiate = WebAssembly.instantiate;
    WebAssembly.instantiate = async (...args) => {
        const made = await instantiate(...args);
        memories.push((made.instance ?? made).exports.memory);
        return made;
    };
    const small = "chrono-version: 11.0\nmodel:\n  bodies:\n    - name: a\n      mass: 1\n      location: [0, 0, 0]\n" +
        "      inertia:\n        moments: [1, 1, 1]\n";
    const many = await load(small, 0, false);
    for (let i = 0; i < 256; i++) assert.equal(many.populate(FRAMES[0]), i);
    assert.throws(() => many.populate(FRAMES[0]), /too many instances/);
    many.step();
    const parser = await load(MACHINE, 0, false);
    for (let i = 0; i < 254; i++) parser.populate(FRAMES[0]);
    for (let i = 0; i < 481 - 254; i++) {
        parser.depopulate(0);
        parser.populate(FRAMES[0]);
    }
    parser.depopulate(0);
    assert.throws(() => parser.populate(FRAMES[0]), /too many instances/);
    parser.step();
    WebAssembly.instantiate = instantiate;
    assert.equal(memories.length, 2);
    largest.memory = memories.map(m => m.buffer.byteLength);
    assert.ok(largest.memory.every(size => size < 96 * 1024 * 1024), `${largest.memory}`);
}
console.log("mbs_yaml_instances.mjs: ok", JSON.stringify(largest));
