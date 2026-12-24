// Replay suspension-rig-outputs.csv (src/tests/rust/suspension-rig-outputs.sh) through Wasm, as the native test does.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSuspensionRigPlot, createSystem, createVehicleRecord } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const text = (await readFile(new URL("suspension-rig-outputs.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(l => l.split(","));
const rows = (kind, rig) => text.filter(r => r[0] === `${kind}` && r[1] === `${rig}`).map(r => r.map(Number));
const world = await createSystem(module);
const LENGTH = 1e-14;
const distance = (a, b) => Math.hypot(...a.map((x, i) => x - b[i]));
const KINDS = ["platform", "pushrod"];

for (let id = 0; id < 2; id++) {
    const plot = await createSuspensionRigPlot(module, 1, 0.01);
    const steps = new Map(rows(2, id).map(r => [r[2], r]));
    let time = 0, count = 0;
    for (let s = 0; s < 750; s++) {
        const started = time > 0.5;
        time += 1e-3;
        const due = plot.due(time, started);
        count += due;
        const r = steps.get(s);
        if (r) assert.deepEqual([time, Number(started), count], r.slice(3), `step ${s}`);
        else assert.equal(due, false);
    }
    const sample = r => ({ time: r[3], input: r[4], displacement: r[5], actuatorForce: r[6], spindle: r.slice(7, 10),
        velocity: r.slice(10, 13), travel: r[13], camber: r[14], forces: r.slice(17, 17 + r[15]),
        torques: r.slice(17 + r[15]) });
    const samples = rows(3, id);
    for (let i = 0; i < samples.length; i += 2) plot.collect([[sample(samples[i]), sample(samples[i + 1])]]);
    const files = plot.files("plot");
    assert.deepEqual(files.map(f => f.name), ["plot_0_L.txt", "plot_0_R.txt"]);
    files.forEach((file, side) => assert.equal(file.text, text.filter(r => r[0] === "4" && r[1] === `${id}` &&
        r[2] === `${side}`).map(r => `${r.slice(4).join(" ")} \n`).join("")));
    assert.throws(() => plot.collect([]), RangeError);
    assert.throws(() => plot.collect([[{ ...sample(samples[0]), forces: Array(65).fill(0) }, sample(samples[1])]]), RangeError);
    assert.deepEqual(plot.files("plot"), files);

    const start = rows(0, id)[0];
    const axles = [{ spindles: [start.slice(2, 5), start.slice(5, 8)], tireRadius: start[8] }];
    const shapes = world.suspensionRigShapes(KINDS[id], axles);
    // The file lists the bodies of both sides and then the chassis; the port lists each side with its sleeve.
    const wanted = [0, 1].flatMap(side => [0, 1].flatMap(on => rows(1, id).filter(r => r[2] === side && r[3] === on)));
    assert.equal(shapes.length, wanted.length);
    shapes.forEach(({ onChassis, ends: [a, b], radius, color }, i) => {
        const r = wanted[i];
        assert.equal(Number(onChassis), r[3]);
        assert.ok(Math.abs(distance(a, b) - r[4]) < LENGTH && Math.abs(radius - r[5]) < LENGTH);
        assert.ok(distance(a.map((x, k) => (x + b[k]) / 2), r.slice(6, 9)) < LENGTH);
        assert.deepEqual(color, r.slice(12));
    });
    for (const r of rows(5, id)) {
        const at = quirks => world.suspensionRigTerrain(KINDS[id], axles, r.slice(2, 5), [r.slice(5, 7)],
            { compiledQuirks: quirks });
        const s = at(true);
        assert.deepEqual([s.height, ...s.point, ...s.normal, s.friction], r.slice(7));
        assert.deepEqual(at(false).point, [r[2], r[3], r[7]]);
    }
    assert.throws(() => world.suspensionRigTerrain(KINDS[id], axles, [NaN, 0, 0], [[0, 0]]), RangeError);
}
await assert.rejects(createSuspensionRigPlot(module, 1, -1), RangeError);
await assert.rejects(createSuspensionRigPlot(module, 65, 1), RangeError);

const spec = await readFile(new URL("../../data/vehicle/hmmwv/suspensionTest/HMMWV_ST_front.json", import.meta.url), "utf8");
const sphere = radius => ({ kind: "sphere", radius });
const axle = { suspension: { components: { bodies: [{ assets: { primitives: [sphere(1)], mesh: [sphere(2), sphere(3)] } }],
    joints: [{ name: "revolute_L", violations: [1e-6] }, { name: "revolute_R", violations: [2e-6] }] } },
brakes: [{}, {}], wheels: [{ tire: {} }, { tire: {} }], antiroll: {} };
const parts = { axles: [axle, axle], subchassis: [{}],
    steerings: [{ components: { joints: [{ name: "arm", violations: [3e-6] }] } }] };
const car = await createVehicleRecord(module, parts);
car.configureRig(spec, { suspension: "mesh" });
for (const r of [...rows(6, 0), ...rows(6, 1)]) {
    const part = [car.chassis, car.axles[r[3]].suspension, car.steerings[r[3]], car.axles[r[3]].brakes[0]][r[2]];
    assert.equal(Boolean(part.output), r[4] === 1);
}
assert.deepEqual(car.axles.map(a => (a.suspension.components.bodies[0].shown ?? []).length), [2, 0]);
assert.deepEqual(car.constraintViolations(spec).map(g => g.joints[0].name), ["revolute_L", "revolute_R", "arm"]);
assert.equal(car.constraintViolations().length, 5);
const include = JSON.stringify({ ...JSON.parse(spec), "Test Subchassis Indices": [0] });
car.configureRig(include);
assert.equal(car.subchassis[0].output, true);
assert.throws(() => car.configureRig(JSON.stringify({ ...JSON.parse(spec), "Test Steering Indices": [1] })), RangeError);
// LogInit names the columns in another order than Log writes them.
assert.equal(world.suspensionRigLogHeader(), "Time\tDisplLeft\tDisplRight\tSteering\n");
console.log("suspension_rig_outputs.mjs: ok");
