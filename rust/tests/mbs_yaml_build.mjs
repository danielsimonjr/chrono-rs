// The same models and ChParserMbsYAML trace as mbs_yaml_build.rs, through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { parseMbsYaml } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = path => readFile(new URL(path, import.meta.url), "utf8");
// Declared before comparing; see mbs_yaml_build.rs for the two velocity gaps and their causes.
const TOLERANCE = 2e-11;
const VELOCITY_GAPS = { cylindrical_joint: 5e-11, synthetic: 3e-9 };
// The table also holds the framed model (index 6), which the reference places with a
// model frame: parseMbsYaml builds at the identity frame, so only the native test replays it.
const wrappers = ["slider_crank_reduced", "cylindrical_joint", "bushing", "inverted_pendulum_load",
    "inverted_pendulum_motor", "synthetic", null, "point_joints", "spindles"];
const csv = process.argv[3] ? await readFile(process.argv[3], "utf8") : await read("mbs-yaml-build.csv");
const rows = csv.trim().split("\n").map(line => line.split(","));
for (const [index, name] of wrappers.entries()) {
    if (name === null) continue;
    const scene = await read(`mbs-build-${name}.yaml`);
    const catalog = {};
    for (const line of scene.split("\n")) {
        const match = /^(?:model|solver): "(.*)"$/.exec(line);
        if (match) catalog[match[1]] = await read(match[1]);
    }
    const mine = rows.filter(r => r[0] === String(index));
    // A row with step -1 marks a model whose first step the C++ solver refused.
    if (mine.some(r => r[1] === "-1")) {
        await assert.rejects(parseMbsYaml(source, scene, catalog, { compiledQuirks: true }),
            { message: /^joint 'bushing': / });
        continue;
    }
    const sim = await parseMbsYaml(source, scene, catalog, { compiledQuirks: true });
    // ChFunctionSine(0.5, 0.5) at the accumulated ChSystem clock.
    // The first mismatch drove the position constraint one step later.
    const commands = new Map([
        [100, 0.015705379539064136],
        [359, 0.05627211355500586],
        [393, 0.061575579040273005],
    ]);
    let next = 0, worst = 0;
    for (let step = 0; step <= 400; step++) {
        let state;
        if (step) {
            const t = sim.state().time;
            if (sim.controllers.includes("cart_controller")) sim.setLoad("cart_controller", [10 * Math.sin(20 * t), 0, 0]);
            if (sim.motors.some(m => m.name === "cart_controller")) sim.setActuation("cart_controller", 5 * Math.cos(10 * t));
            state = sim.step();
        } else state = sim.state();
        if (name === "cylindrical_joint" && commands.has(step)) {
            assert.equal(state.motors[0].command, commands.get(step), `motor command at step ${step}`);
            assert.equal(sim.command("ground_pendulum_motor", state.time), commands.get(step));
        }
        if (step % 20) continue;
        for (let k = 0; k < sim.bodies.length; k++) {
            const row = mine[next++];
            assert.equal(row[1], String(step));
            const b = state.bodies[Number(row[2])];
            // Independently regenerated with GCC 14.2 and native SIMD (#556).
            // The historical row alone cannot detect one-ulp drift in the motor command.
            if (name === "cylindrical_joint" && step === 340 && row[2] === "1") {
                const regenerated = 1.5618703858284433;
                assert.ok(Math.abs(b.velocity[0] - regenerated) <= VELOCITY_GAPS.cylindrical_joint,
                    `cylindrical_joint step 340 vx ${b.velocity[0]} vs ${regenerated}`);
            }
            const actual = [state.time, ...b.position, ...b.rotation, ...b.velocity, ...b.angularVelocity];
            actual.forEach((value, column) => {
                // See reviews/556.md for the independent 100 vs 3000 iteration measurement.
                const freshDrive = process.argv[3] && name === "cylindrical_joint" && step === 340 &&
                    row[2] === "1" && column === 8;
                const tolerance = freshDrive ? 6.9e-11 :
                    column >= 8 && VELOCITY_GAPS[name] ? VELOCITY_GAPS[name] : TOLERANCE;
                const error = Math.abs(value - Number(row[3 + column]));
                worst = Math.max(worst, error);
                assert.ok(error <= tolerance, [name, step, row[2], column, value, row[3 + column]].join(","));
            });
        }
    }
    assert.equal(next, mine.length);
    console.log(`${name}: ${next} body samples, largest error ${worst}`);
}
// The documented build refuses an unknown joint type, which the C++ reads as LOCK.
{
    const scene = await read("mbs-build-synthetic.yaml");
    const model = (await read("mbs-build-synthetic-model.yaml")).replace("type: LOCK", "type: WELD");
    const catalog = { "mbs-build-synthetic-model.yaml": model,
        "../../data/yaml/mbs/solver_nonstiff.yaml": await read("../../data/yaml/mbs/solver_nonstiff.yaml") };
    await assert.rejects(parseMbsYaml(source, scene, catalog), /unknown joint type/);
    await assert.rejects(parseMbsYaml(source, scene, catalog, { compiledQuirks: 1 }));
    assert.equal((await parseMbsYaml(source, scene, catalog, { compiledQuirks: true })).bodies.length, 5);
}
// The same three contact primitives and material name checks as in Rust.
{
    const scene = "chrono-version: 11.0\ntype: MBS\nmodel: m.yaml\nsolver: s.yaml\nsimulation:\n  end_time: 1\n  gravity: [0, 0, 0]\n";
    const solver = "chrono-version: 11.0\ncontact_method: SMC\nintegrator:\n  type: Euler_implicit_linearized\n  time_step: 1e-3\nsolver:\n  type: Barzilai_Borwein\n";
    const model = await read("mbs-build-compound-model.yaml");
    const catalog = { "m.yaml": model, "s.yaml": solver };
    const sim = await parseMbsYaml(source, scene, catalog);
    assert.deepEqual(sim.step().bodies[0].position, [0, 0, 0]);
    catalog["m.yaml"] = model.replace("material: steel", "material: rubber");
    const mixed = await parseMbsYaml(source, scene, catalog);
    assert.deepEqual(mixed.step().bodies[0].position, [0, 0, 0]);
    catalog["m.yaml"] = model.replace("material: steel", "material: absent");
    await assert.rejects(parseMbsYaml(source, scene, catalog));
}
console.log("mbs_yaml_build.mjs: ok");
