// The same MBS wrapper and original ChParserMbsYAML trace as parser_yaml.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { parseMbsYaml } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = path => readFile(new URL(path, import.meta.url), "utf8");
const yaml = name => read("../../data/yaml/mbs/" + name);
const scene = await yaml("mbs.yaml");
const model = "model_slider_crank.yaml", solver = "solver_nonstiff.yaml";
const parts = { [model]: await yaml(model), [solver]: await yaml(solver) };
const rows = (await read("parser-yaml.csv")).trim().split("\n").map(line => line.split(",").map(Number));
const sim = await parseMbsYaml(source, scene, parts);
const { settings, joints, motors, bodies, tsdas } = sim;
assert.equal(sim.name, "Slider-crank");
assert.deepEqual(bodies.map(b => b.name), ["ground", "crank", "slider", "rod", "ball"]);
assert.deepEqual(bodies[2].contact.dimensions, [.5, .3, .3]);
assert.equal(bodies[2].contact.restitution, Math.fround(.01));
assert.equal(bodies[4].contact.radius, .2);
assert.equal(bodies[4].contact.friction, Math.fround(.6));
assert.equal(bodies[4].contact.restitution, Math.fround(.4));
assert.deepEqual(joints.map(j => j.kind), ["prismatic", "spherical", "universal", "prismatic"]);
assert.deepEqual(joints.map(j => j.name), ["ground_slider", "crank_rod", "rod_slider", "ground_ball"]);
assert.deepEqual(motors.map(m => [m.name, m.linear, m.body1, m.body2]), [["ground_crank", false, 0, 1]]);
assert.deepEqual(tsdas, [{ name: "spring", freeLength: 1 }]);
assert.equal(rows.length, 45);
// Joint frames in the column order of the reference: four joints, then the motor.
const frames = [...joints.map((j, i) => [j.location, i === 2 ? j.xAxis : j.axis]), [[0, 0, 0], [0, 1, 0]]];
let index = 0;
for (let step = 0; step <= 8; step++) {
    const state = step ? sim.step() : sim.state();
    assert.deepEqual(sim.state(), state);
    for (const [i, b] of state.bodies.entries()) {
        const row = rows[index++], body = bodies[i];
        if (!step) assert.deepEqual(b.position, body.position);
        const actual = [step, i, state.time, settings.timeStep, settings.endTime,
            bodies.length, joints.length + 2, settings.maxIterations, 1, 1,
            ...sim.gravity, +body.fixed, body.mass, ...body.inertia, ...b.position, ...b.rotation,
            ...b.velocity, ...b.angularVelocity, ...frames[i][0], ...frames[i][1], row[37],
            sim.command("ground_crank", row[37]), tsdas[0].freeLength, state.tsdaLengths[0],
            state.motors[0].speed, state.motors[0].reaction];
        assert.equal(row.length, 43);
        assert.equal(actual.length, row.length);
        actual.forEach((value, column) => {
            const tolerance = column === 42 ? 1e-7 : column === 41 ? 1e-11 :
                column >= 25 && column <= 30 ? 2e-11 : 1e-12;
            assert.ok(Math.abs(value - row[column]) <= tolerance,
                [step, i, column, value, row[column]].join(","));
        });
    }
}
assert.equal(index, rows.length);
for (const t of [null, NaN, Infinity, "1"]) assert.throws(() => sim.command("ground_crank", t), RangeError);
assert.throws(() => sim.command("missing", 0), RangeError);
assert.throws(() => sim.setActuation("ground_crank", 1), RangeError);
const changed = await parseMbsYaml(source, scene.replace("end_time: 100", "end_time: 0.0004"),
    { [model]: parts[model].replace("[1.0, 3.14]", "[1.0, -1.5]"),
      [solver]: parts[solver].replace("1e-4", "2e-4") });
assert.equal(changed.command("ground_crank", .5), -.75);
changed.step();
const final = changed.step();
assert.ok(Math.abs(final.motors[0].speed + .0003) < 1e-11);
assert.throws(() => changed.step(), RangeError);
assert.deepEqual(changed.state(), final);
assert.equal(sim.command("ground_crank", .5), 1.57);
for (const invalid of [null, [], {}, { [model]: parts[model] }, { ...parts, [solver]: null },
    { ...parts, [model]: parts[model] + "\0" }, { ...parts, [solver]: parts[solver].replace("1e-4", "-1e-4") },
    { ...parts, [model]: parts[model].replace("width: 16", "width: 0") }]) {
    await assert.rejects(parseMbsYaml(source, scene, invalid), RangeError);
}
const nsc = { ...parts, [solver]: parts[solver].replace("SMC", "NSC") };
const slider = await parseMbsYaml(source, scene, nsc);
assert.deepEqual(slider.bodies[2].contact.dimensions, [.5, .3, .3]);
assert.equal(slider.step().time, 1e-4);
// A refused part is named in the message.
const cylinder = parts[model].replace("type: BOX\n            material: slider_material",
    "type: CYLINDER\n            radius: 0.25\n            length: 0.3\n            axis: [0, 0, 1]\n            material: slider_material");
await assert.rejects(parseMbsYaml(source, scene, { ...nsc, [model]: cylinder }),
    { name: "RangeError", message: "contact 'slider': NSC cylinder contact requires at most two bodies per model" });
await assert.rejects(parseMbsYaml(source, scene, { ...parts, [solver]: parts[solver].replace("Barzilai_Borwein", "MUMPS") }),
    { message: "solver 'MUMPS': the sparse direct solvers of external libraries are not supported" });
// ChSolverBB reads neither factor.
for (const key of ["sharpness_factor", "overrelaxation_factor"]) {
    const other = parts[solver].replace(`${key}: 1.0`, `${key}: 0.8`);
    assert.notEqual(other, parts[solver]);
    const a = await parseMbsYaml(source, scene, parts), b = await parseMbsYaml(source, scene, { ...parts, [solver]: other });
    a.step();
    b.step();
    assert.deepEqual(b.state(), a.state());
}
for (const invalid of [null, "", " ".repeat(1024 * 1024 + 1), scene.replace("type: MBS", "type: FEA"),
    scene.replace(model, "../" + model)]) {
    await assert.rejects(parseMbsYaml(source, invalid, parts), RangeError);
}

// A failing raw load must preserve an already running simulation.
const { exports: wasm } = await WebAssembly.instantiate(source);
function load(fields) {
    const bytes = new TextEncoder().encode(fields.join("\0"));
    const offset = wasm.input_buffer(bytes.length);
    new Uint8Array(wasm.memory.buffer, offset, bytes.length).set(bytes);
    return wasm.parse_mbs_yaml();
}
const fields = [scene, model, parts[model], solver, parts[solver]];
assert.ok(load(fields) > 0);
const size = 1 + 3 + 1 + 13 * 5;
assert.equal(wasm.mbs_yaml_step(), size);
const snapshot = () => new Float64Array(wasm.memory.buffer, wasm.output_buffer(), size).slice();
const initial = snapshot();
for (const invalid of [fields.slice(0, 4), [...fields, solver, parts[solver]], [...fields, "extra"],
    [scene, model, "invalid", solver, parts[solver]]]) {
    assert.ok(load(invalid) < 0);
    assert.equal(wasm.mbs_yaml_state(), size);
    assert.deepEqual(snapshot(), initial);
}

// Preserve lexical identifiers and quoted references, including leading zeros.
const named = parts[model].replace("name: slider\n", "name: 01\n")
    .replaceAll("body2: slider\n", "body2: '01'\n")
    .replace("name: rod\n", 'name: "1"\n')
    .replace("body1: rod\n", "body1: 1\n").replace("body2: rod\n", "body2: 1\n")
    .replaceAll("      com:\n        location: [0, 0, 0]\n        orientation: [0, 0, 0]\n", "")
    .replaceAll("        products: [0, 0, 0]\n", "");
const alternative = await parseMbsYaml(source, scene.replace("11.0", "'11.0.2'").replaceAll('"', "'"),
    { [model]: named, [solver]: parts[solver].split("  max_iterations")[0] });
assert.deepEqual(alternative.bodies.map(b => b.name), ["ground", "crank", "01", "1", "ball"]);
assert.deepEqual(alternative.settings, settings);
assert.deepEqual(alternative.step(), (await parseMbsYaml(source, scene, parts)).step());
for (const version of ["11.00", "11", "11e0", "11.1.0"]) {
    await assert.rejects(parseMbsYaml(source, scene.replace("11.0", version), parts), RangeError);
}
for (const invalid of [named.replace('name: "1"', "name: '01'"), named.replace("body2: '01'", "body2: 001")]) {
    assert.notEqual(invalid, named);
    await assert.rejects(parseMbsYaml(source, scene, { ...parts, [model]: invalid }), RangeError);
}
await assert.rejects(parseMbsYaml(source, scene, { ...parts,
    [solver]: parts[solver].replace("max_iterations: 100", "max_iterations: 1.00000000000000001") }), RangeError);
const extreme = await parseMbsYaml(source, scene,
    { ...parts, [model]: parts[model].replace("[1.0, 3.14]", "[1.0, 1e250]") });
const before = extreme.step();
assert.ok(extreme.command("ground_crank", before.time) > 1e240);
for (let i = 0; i < 2; i++) {
    assert.throws(() => extreme.step(), RangeError);
    assert.deepEqual(extreme.state(), before);
}

// The same oriented plane produces the same two universal axes.
for (const y of ["[0, 0, 2]", "[0, 0.6, 0.8]"]) {
    const text = parts[model].replace("axis2: [0, 0, 1]", "axis2: " + y);
    const variant = await parseMbsYaml(source, scene, { ...parts, [model]: text });
    for (const [a, b] of variant.joints.map((j, i) => [j, joints[i]])) {
        for (const key of ["location", "xAxis", "axis"]) {
            a[key].forEach((v, k) => assert.ok(Math.abs(v - b[key][k]) < 1e-15));
        }
    }
    for (let i = 0; i < 8; i++) variant.step();
    variant.state().bodies.forEach((b, i) => b.position.forEach((v, k) =>
        assert.ok(Math.abs(v - sim.state().bodies[i].position[k]) < 1e-12)));
}
console.log("parser_yaml.mjs: ok");
