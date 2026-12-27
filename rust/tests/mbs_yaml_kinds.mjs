// The same models and ChParserMbsYAML trace as mbs_yaml_kinds.rs, through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { describeMbsYaml, parseMbsYaml } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = path => readFile(new URL(path, import.meta.url), "utf8");
const SCENE = `chrono-version: 11.0
type: MBS
model: model
solver: solver
simulation:
  end_time: 1
  gravity: [0.5, -1, -9.81]
`;
const SOLVER = `chrono-version: 11.0
contact_method: NSC
integrator:
  type: EULER_IMPLICIT_LINEARIZED
  time_step: 1e-3
solver:
  type: SPARSE_LU
`;
// The bounds of positions and velocities of mbs_yaml_kinds.rs, which holds the measured errors and their causes.
function bounds(name) {
    if (name.startsWith("bushing_")) return [3e-10, 2e-7];
    const rowless = ["tsda_", "load_", "controller_", "distance", "joint_point_plane"];
    if (name.endsWith("_free") || rowless.some(p => name.startsWith(p))) return [3e-15, 2e-12];
    return [3e-12, 1e-9];
}
const [head, ...parts] = (await read("mbs-yaml-kinds-models.yaml")).split(/^# case /m);
const rows = (await read("mbs-yaml-kinds.csv")).trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(parts.length, 98);
assert.equal(rows.length, parts.length * 21 * 2);
const largest = [0, 0];
for (const [index, part] of parts.entries()) {
    const line = part.indexOf("\n"), name = part.slice(0, line);
    const sim = await parseMbsYaml(source, SCENE, { model: head + part.slice(line + 1), solver: SOLVER },
        { compiledQuirks: true });
    assert.equal(sim.settings.maxIterations, null);
    assert.equal(sim.tsdas.length, +name.startsWith("tsda_"));
    const [position, velocity] = bounds(name);
    let x = 0;
    for (let step = 0; step <= 20; step++) {
        let state = sim.state();
        if (step) {
            const t = state.time;
            x += 1e-3 * Math.cos(5 * t);
            if (sim.controllers.length) sim.setLoad("c", [1 + x, -2 + t, 3 * x]);
            if (name.startsWith("motor_") && name.endsWith("_controller"))
                sim.setActuation("m", (name.includes("position") ? 0.1 : 1) * (0.4 + x + 2 * t));
            state = sim.step();
        }
        for (let body = 0; body < 2; body++) {
            const want = rows[(index * 21 + step) * 2 + body];
            assert.deepEqual(want.slice(0, 3), [index, step, body]);
            const b = state.bodies[body + 1];
            [state.time, ...b.position, ...b.rotation, ...b.velocity, ...b.angularVelocity].forEach((value, k) => {
                const error = Math.abs(value - want[3 + k]);
                largest[+(k > 7)] = Math.max(largest[+(k > 7)], error);
                assert.ok(error <= (k > 7 ? velocity : position), [name, step, body, k, value, want[3 + k]].join(","));
            });
        }
    }
}
const text = name => head + parts.find(p => p.startsWith(`${name}\n`)).slice(name.length + 1);
// A position motor reaches the actuation of the end of its step; the compiled motor follows that of the step before.
for (const [compiledQuirks, end] of [[false, 0.1 * 0.02], [true, 0.1 * 0.019]]) {
    const sim = await parseMbsYaml(source, SCENE, { model: text("motor_linear_position_controller"), solver: SOLVER },
        { compiledQuirks });
    let position = 0, time = 0;
    for (let step = 0; step < 20; step++) {
        sim.setActuation("m", 0.1 * time);
        const state = sim.step();
        time = state.time;
        position += 1e-3 * state.motors[0].speed;
    }
    // The sum of the speeds at the ends of the steps is the position to first order. Measured: 4.0e-7.
    assert.ok(Math.abs(position - end) < 2e-6, `${compiledQuirks}: ${position}`);
}
// No element of the port or of the compiled parser can build shells.
const shells = `${text("load_force_true_true")}  FEA:\n    shells:\n    - name: s\n`;
await assert.rejects(parseMbsYaml(source, SCENE, { model: shells, solver: SOLVER }), /FEA shells is not implemented/);
await assert.rejects(describeMbsYaml(source, "model", "model", shells), /FEA shells is not implemented/);
console.log(`${parts.length} models, largest error of positions ${largest[0]}, of velocities ${largest[1]}`);
