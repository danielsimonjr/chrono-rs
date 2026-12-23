// Replay fea-node-bushing-step.csv (a beam with a stiff node-node bushing of ChLoadsNodeXYZRot.h, 50 implicit steps)
// through WebAssembly; see fea_node_bushing_step.rs for the cases and the limits.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createEulerBeam } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("fea-node-bushing-step.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 204);
// Position, rotation, velocity, angular velocity, bushing force and torque (fea_node_bushing_step.rs).
const limits = [[5e-9, 3e-8, 2e-7, 3e-5, 3e-4, 2e-5], [2e-10, 1e-9, 2e-8, 1e-6, 1e-6, 1e-7]];
const axis = [1, 2, 3].map(x => x / Math.hypot(1, 2, 3));
const frame = { position: [0.4, 0.05, -0.02], rotation: [Math.cos(0.2), ...axis.map(x => x * Math.sin(0.2))] };
const tip = { force: [1, 2, -1], torque: [0.2, -0.05, 0.125] };
const worst = [Array(6).fill(0), Array(6).fill(0)];
for (let c = 0; c < 4; c++) {
    const beam = await createEulerBeam(source, {
        start: [0, 0, 0], end: [0.75, 0, 0], up: [0, 1, 0], elements: 3, fixed: [0],
        diameter: 0.035, young: 2e7, shear: 8e6, density: 1000, alpha: 0, beta: 0,
    });
    const s = c < 2 ? 1 : 0;
    const law = { kind: c % 2 ? "mate" : "spherical", stiffness: [1000, 2000, 3000], damping: [10 * s, 20 * s, 30 * s] };
    if (c % 2) Object.assign(law, { rotationalStiffness: [50, 60, 70], rotationalDamping: [s, 2 * s, 3 * s] });
    assert.equal(beam.addNodeBushing(1, 3, law, frame), 0);
    const damped = c < 2 ? 0 : 1;
    for (let step = 0; step <= 50; step++) {
        const state = step ? beam.step(1 / 512, [0, 0, -9.81], [{}, {}, {}, tip]) : beam.state();
        const row = rows[51 * c + step];
        assert.deepEqual(row.slice(0, 3), [c, step, state.time]);
        const actual = [];
        for (const n of state.nodes) {
            actual.push(...n.position.map(x => [0, x]), ...n.rotation.map(x => [1, x]),
                ...n.velocity.map(x => [2, x]), ...n.spin.map(x => [3, x]));
        }
        const { force, torque } = beam.nodeBushing(0);
        actual.push(...force.map(x => [4, x]), ...torque.map(x => [5, x]));
        assert.equal(actual.length, 58);
        actual.forEach(([field, x], k) => {
            const error = Math.abs(x - row[k + 3]);
            worst[damped][field] = Math.max(worst[damped][field], error);
            assert.ok(error <= limits[damped][field], `case ${c} step ${step} column ${k + 3}: ${x} vs ${row[k + 3]}`);
        });
    }
    // Rejected bushings: equal or unknown nodes, an unknown law, a quaternion that is not unit.
    assert.throws(() => beam.addNodeBushing(2, 2, law, frame), RangeError);
    assert.throws(() => beam.addNodeBushing(1, 4, law, frame), RangeError);
    assert.throws(() => beam.addNodeBushing(1, 2, { ...law, kind: "plastic" }, frame), RangeError);
    assert.throws(() => beam.addNodeBushing(1, 2, law, { position: [0, 0, 0], rotation: [2, 0, 0, 0] }), RangeError);
    assert.throws(() => beam.nodeBushing(1), RangeError);
}
console.log(`fea_node_bushing_step: ${rows.length} rows, largest errors ${JSON.stringify(worst)}`);
