// ChSuspensionTestRigPlatform and ChSuspensionTestRigPushrod on the HMMWV of data/vehicle/hmmwv through Wasm:
// car.suspensionRig against the rows of the compiled rigs that suspension_rig_model.rs replays (suspension-rig-model.csv,
// generator src/tests/rust/suspension-rig-model.sh), with the bounds of that file. Every column is compared but the spring
// and shock forces, which the car does not list by handle.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const EXACT = 1e-13, POSITION = 5e-8, AXIS = 4e-7, VELOCITY = 5e-5, HEIGHT = 1e-10, TRAVEL = 1.2e-8;
const POST = [1e-15, 1.1e-12], TIRE = 0.2, ACTUATOR = [0.4, 1e-7], DT = 1e-3;
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const data = async path => (await readFile(new URL(`../../data/vehicle/${path}`, import.meta.url), "utf8"))
    .split("\n").filter(l => !l.trimStart().startsWith("//")).join("\n");
const text = name => readFile(new URL(name, import.meta.url), "utf8");
const rows = (await text("suspension-rig-model.csv")).trim().split("\n").map(l => l.split(",").map(Number));
const manifest = await data("hmmwv/vehicle/HMMWV_Vehicle.json");
const parts = {};
for (const name of manifest.split('"').filter(n => n.endsWith(".json"))) parts[name] = await data(name);
const tire = await data("hmmwv/tire/HMMWV_TMeasyTire.json");
const table = await text("suspension_rig_dynamics.dat");

const scene = async () => {
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    system.world.setJointSolver("bb");
    const car = system.addSyncedWheeledVehicle(manifest, parts);
    for (const wheel of car.wheels.slice(0, 2)) {
        system.world.fitTMeasy(wheel, tire);
        system.world.setTireForceLag(wheel, true);
    }
    return { system, car };
};
const worst = {};
const close = (what, actual, expected, bound) => {
    const error = Math.abs(actual - expected);
    worst[what] = Math.max(worst[what] ?? 0, error);
    assert.ok(error <= bound, `${what}: ${actual} for ${expected}`);
};
// The Y axis of a rotation (w, x, y, z).
const axis = ([w, x, y, z]) => [2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)];
let samples = 0;
for (let c = 0; c < 4; c++) {
    const [head, ...steps] = rows.filter(r => r[1] === c);
    const { system, car } = await scene();
    const compiledQuirks = c !== 3, sign = compiledQuirks ? 1 : -1;
    const rig = car.suspensionRig({ kind: c === 0 ? "pushrod" : "platform", axles: [0], limit: 0.15,
        rideHeight: c === 2 ? 0.5 : -1, compiledQuirks });
    assert.equal(rig.delay, head[2]);
    close("offset", rig.offsets[0], head[3], EXACT);
    const count = steps.at(-1)[2] + 1;
    const times = [0];
    for (let i = 1; i < count; i++) times.push(times[i - 1] + DT);
    // The inputs of the driver before its synchronization at each step: those of the step before.
    const driver = system.world.suspensionRigData(table, 1, rig.delay, times);
    const zero = { left: [0], right: [0] };
    const wanted = new Map(steps.map(r => [r[2], r]));
    for (let i = 0; i < count; i++) {
        const tires = car.wheels.slice(0, 2).map(w => system.world.wheelState(w).force);
        const done = rig.advance(DT, i ? driver[i - 1] : zero);
        const r = wanted.get(i);
        if (!r) continue;
        samples++;
        close("steering", done.steering, r[4], EXACT);
        const [state] = rig.state();
        close("ride height", state.rideHeight, r[5], HEIGHT);
        ["left", "right"].forEach((side, k) => {
            const v = r.slice(6 + 20 * k, 26 + 20 * k);
            close("setpoint", sign * done.setpoint[0][k], v[0], EXACT);
            close(c === 0 ? "pushrod force" : "platform force", state.force[k], v[1], ACTUATOR[c === 0 ? 0 : 1]);
            if (c > 0) {
                const post = system.world.state(rig.bodies[0][k]);
                close("post height", post.position[2], v[2], POST[0]);
                close("post speed", post.velocity[2], v[3], POST[1]);
            }
            const spindle = car.spindle(0, side);
            spindle.position.forEach((x, j) => close("spindle position", x, v[4 + j], POSITION));
            spindle.velocity.forEach((x, j) => close("spindle velocity", x, v[11 + j], VELOCITY));
            close("wheel travel", state.travel[k], v[14], TRAVEL);
            axis(spindle.rotation).forEach((x, j) => close("spindle axis", x, axis(v.slice(7, 11))[j], AXIS));
            tires[k].forEach((x, j) => close("tire force", x, v[17 + j], TIRE));
        });
    }
    // A second rig on the vehicle is refused.
    assert.throws(() => car.suspensionRig({ axles: [0] }), RangeError);
}
assert.equal(samples, 630);
{
    const { car } = await scene();
    for (const bad of [{ axles: [1] }, { axles: [2] }, { axles: [0, 0] }, { axles: [] }, { axles: [0], limit: NaN },
        { axles: [0], kind: "lift" }, { axles: [0, 1, 2] }]) {
        assert.throws(() => car.suspensionRig(bad), RangeError, JSON.stringify(bad));
    }
    assert.equal(car.isDrivelineDisconnected(), false);
    const rig = car.suspensionRig({ axles: [0], limit: 0.1 });
    assert.equal(car.isDrivelineDisconnected(), true);
    assert.throws(() => rig.advance(DT, { left: [NaN], right: [0] }), RangeError);
    assert.throws(() => rig.advance(0, { left: [0], right: [0] }), RangeError);
    assert.throws(() => rig.advance(DT, { left: [0, 0], right: [0, 0] }), RangeError);
    assert.deepEqual(rig.state(), [{ rideHeight: 0.4959, force: [0, 0], travel: [0, 0] }]);
}
console.log(`Suspension rig: ${samples} steps, ${Object.entries(worst).map(([k, v]) => `${k} ${v.toExponential(1)}`).join(", ")}`);
