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
const forces = (await read("mbs-yaml-map-forces.csv")).trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(forces.length, 20);
assert.equal(parts.length, 99);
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
            const before = state;
            state = sim.step();
            if (name === "tsda_map_stops") {
                const [n, length, speed, force, stop] = forces[step - 1];
                assert.equal(n, step);
                const tip = before.bodies[2], l = before.tsdaLengths[0];
                const axis = tip.position.map((p, i) => (p - [0.1, 0.15, 0.35][i]) / l);
                const project = v => v.reduce((sum, x, i) => sum + x * axis[i], 0);
                // A center-mounted spring and gravity are the only forces on the 0.5 kg tip.
                const dv = state.bodies[2].velocity.map((v, i) => v - tip.velocity[i] - 1e-3 * sim.gravity[i]);
                assert.ok(Math.abs(l - length) < 3e-15);
                assert.ok(Math.abs(project(tip.velocity) - speed) < 2e-12);
                assert.ok(Math.abs(0.5 * project(dv) / 1e-3 - force) < 1e-9);
                const travel = Math.min(0.5005, Math.max(0.4995, l)) - l;
                assert.ok(Math.abs(100_000 * travel - stop) < 1e-9);
            }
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
