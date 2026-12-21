// Compare both moving-truss gearbox conventions with shaft-gearbox.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("shaft-gearbox.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(row => row.split(",").map(Number));
const dt = 1 / 128;
const inertia = [2, 3, 4], external = [0.5, -0.25, 1];
const ratios = new Map([[9, -0.75], [25, 1], [41, 0.2], [49, 1.25]]);
const directions = new Map([[17, [2, 3, -6]], [33, [-2, 1, 2]], [57, [1, 0, 0]]]);
let index = 0, maxError = 0;
function close(a, b) {
    maxError = Math.max(maxError, Math.abs(a - b));
    assert.ok(Math.abs(a - b) < 1e-10, `row ${index}: ${a} vs ${b}`);
}
for (const angled of [false, true]) {
    const system = await createShaftCoupledSystem(module);
    const { world, train } = system;
    const body = world.addBody({ mass: 3, inertia });
    world.setOrientation(body, [0.8, 0, 0.6, 0]);
    world.setAngularVelocity(body, [0.25, -0.125, 0.5]);
    world.accumulateTorque(body, world.addAccumulator(body), external, true);
    const a = train.addShaft({ inertia: 2, angle: 0.375, speed: 0.25 });
    const b = train.addShaft({ inertia: 0.5, angle: -0.125, speed: -0.125 });
    const id = angled ? system.addGearbox(a, b, body, undefined, [1, 0, 0], [0, 1, 0])
        : system.addGearbox(a, b, body);
    assert.equal(system.gearboxState(id).power, null);
    for (let n = 1; n <= 64; ++n) {
        const row = rows[index++];
        assert.equal(row.length, 34);
        assert.deepEqual(row.slice(0, 2), [+angled, n]);
        if (ratios.has(n)) system.setGearboxRatio(id, ratios.get(n));
        if (directions.has(n)) system.setGearboxAxis(id, directions.get(n), angled && n === 33);
        train.setTorque(a, row[3]);
        train.setTorque(b, row[4]);
        if ([9, 17, 33, 57].includes(n)) {
            const bytes = system.checkpoint();
            system.restore(bytes);
            assert.deepEqual(system.checkpoint(), bytes);
        }
        const before = system.gearboxState(id);
        system.step(dt);
        const s = system.gearboxState(id);
        const truss = world.state(body);
        const torque = system.gearboxReactions(id);
        assert.deepEqual([s.a, s.b, s.body], [a, b, body]);
        assert.equal(s.outputAxis !== null, angled);
        close(s.residual, 0);
        close(s.power.input, s.power.output + s.power.housing);
        const values = [system.time, row[3], row[4], s.ratio, ...s.axis, ...(s.outputAxis ?? [0, 0, 0]),
            train.state(a).angle, s.speeds[0], train.state(b).angle, s.speeds[1],
            ...truss.orientation, ...truss.angularVelocity, ...s.spin, torque.input, torque.output,
            ...torque.housing, s.power.input, s.power.output, s.power.housing];
        values.forEach((v, i) => close(v, row[i + 2]));
        // Body-local Euler equation with inertia about the principal axes.
        inertia.forEach((moment, i) => {
            const j = (i + 1) % 3, k = (i + 2) % 3;
            const gyro = before.spin[j] * before.spin[k] * (inertia[k] - inertia[j]);
            close(moment * (s.spin[i] - before.spin[i]), dt * (external[i] + torque.housing[i] - gyro));
        });
        close(2 * (s.speeds[0] - before.speeds[0]), dt * (row[3] + torque.input));
        close(0.5 * (s.speeds[1] - before.speeds[1]), dt * (row[4] + torque.output));
    }
    const bytes = system.checkpoint();
    for (const ratio of [0, NaN, Infinity, "1"]) assert.throws(() => system.setGearboxRatio(id, ratio));
    assert.throws(() => system.setGearboxAxis(id, [0, 0, 0]));
    assert.throws(() => system.setGearboxAxis(id, [1, 0, 0], 1));
    if (!angled) assert.throws(() => system.setGearboxAxis(id, [1, 0, 0], true));
    assert.throws(() => system.gearboxState(id + 1));
    assert.deepEqual(system.checkpoint(), bytes);
}
assert.equal(index, rows.length);
console.log(`Gearboxes: ${index} Chrono steps, max absolute error ${maxError}`);
