// Both reduced HMMWV axles, a freely moving chassis and prescribed loads or Fiala tires.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem, createShaftSystem, createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = file => readFile(new URL("../../data/vehicle/hmmwv/" + file, import.meta.url), "utf8");
const [body, steering, front, rear, rim, fiala] = await Promise.all([
    read("chassis/HMMWV_Chassis.json"),
    read("steering/HMMWV_RackPinion.json"),
    read("suspension/HMMWV_DoubleWishboneReducedFront.json"),
    read("suspension/HMMWV_DoubleWishboneReducedRear.json"),
    read("wheel/HMMWV_Wheel.json"),
    read("tire/HMMWV_FialaTire.json"),
]);
const dt = 0.0005;
for (const [fixture, amplitude, limit, road] of [
    ["vehicle-free.csv", 0.05, null, false],
    ["vehicle-limited.csv", 0.08, 0.6, false],
    ["vehicle-road.csv", 0.05, null, true],
    ["vehicle-powered.csv", 0.05, null, true],
    ["vehicle-locking.csv", 0.05, null, true],
]) {
    const rows = (await readFile(new URL(fixture, import.meta.url), "utf8"))
        .trim().split("\n").map(line => line.split(",").map(Number));
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const { world, train } = system;
    world.setJointSolver("bb");
    const { body: base, reference } = world.addChassis(body, { speed: 3 });
    const mount = (x, z = 0) => reference.position.map((v, i) => v + [x, 0, z][i]);
    const rack = world.addSteering(base, steering, mount(1.688965 - 0.25, 0.054));
    const corners = [];
    const spin = road ? 6.8 : 0;
    if (road) {
        world.resetWheelTerrain(-0.466, 0.5);
        world.addWheelPatch([0, 2, -0.466], 10, 4, 0.75);
    }
    for (const [source, x, link] of [[front, 1.688965, rack.link], [rear, -1.688965, undefined]]) {
        const axle = system.addReducedAxle(base, source, mount(x), [spin, spin], link);
        axle.spindles.forEach((spindle, i) => {
            corners.push({ wheel: world.addWheel(spindle, rim, road ? fiala : undefined), spindle, shock: axle.shocks[i],
                tie: axle.rods[i][4], shaft: axle.shafts[i], coupling: axle.couplings[i] });
        });
    }
    const locking = fixture === "vehicle-locking.csv";
    const line = locking || fixture === "vehicle-powered.csv"
        ? system.addDrivelineJSON(base, corners.slice(2).map(c => c.shaft),
            await read("driveline/HMMWV_Driveline2WD.json"))
        : null;
    if (locking) {
        train.setLinearClutch(line.locks[0], true);
        assert.throws(() => train.linearClutchState(line.locks[0]), RangeError);
    }
    let work = 0;
    const loads = [6200, 5500, 5200, 5900];
    let row = 0;
    const original = system.checkpoint();
    world.setRackSpeedLimit(rack.actuator, 0.6);
    const limited = system.checkpoint();
    assert.equal(limited.length, original.length + 8);
    for (const value of [0, -1, Infinity, NaN, undefined]) {
        assert.throws(() => world.setRackSpeedLimit(rack.actuator, value), RangeError);
    }
    assert.throws(() => world.setRackSpeedLimit(rack.guide, 1), RangeError);
    assert.deepEqual(system.checkpoint(), limited);
    world.setRackSpeedLimit(rack.actuator, null);
    assert.deepEqual(system.checkpoint(), original);
    world.setRackSpeedLimit(rack.actuator, limit);
    for (let step = 1; step <= 160; step++) {
        const u = Math.sin(2 * Math.PI * step / 160);
        const input = amplitude * u * u * u;
        world.setSteering(rack.actuator, input);
        const torques = step <= 80 ? [-30, -50, -40, -45] : [10, 20, 15, 12];
        const incoming = [];
        corners.forEach(({ wheel, spindle, shaft }, i) => {
            if (road) {
                const k = world.fialaKinematics(wheel);
                const s = world.wheelState(wheel);
                assert.ok(k.inContact);
                if (step === 1) assert.ok(k.longitudinalSlip > 0 && k.internalSlip < 0);
                incoming.push(k.longitudinalSlip, k.slipAngle, k.camber, k.internalSlip,
                    k.internalAngle, s.depth, ...s.force, ...s.moment);
            } else {
                world.applyForce(spindle, [0, 0, loads[i]]);
            }
            if (!line) train.setTorque(shaft, torques[i]);
        });
        const command = step <= 80 ? 350 : -250;
        const modulation = step <= 16 ? 0 : step <= 48 ? 0.125 : step <= 128 ? 1 : 0;
        if (locking) train.setModulation(line.locks[0], modulation);
        if (line) train.setTorque(line.drive, command);
        system.step(dt);
        if (!locking && step !== 1 && step % 8 !== 0) continue;
        const motion = world.steeringState(rack.actuator);
        if ([24, 56, 104, 136].includes(step)) {
            assert.equal(Math.abs(motion.target - motion.displacement) > 1e-5, limit !== null);
        }
        const pose = world.state(base);
        const values = [step, world.time, input, motion.displacement,
            ...pose.position, ...pose.orientation, ...pose.velocity, ...pose.angularVelocity];
        for (const { wheel, shock, tie, shaft, coupling } of corners) {
            const state = world.wheelAlignment(wheel, base);
            const spring = world.springState(shock);
            values.push(...state.position, ...state.velocity, state.yaw, state.camber, spring.length, spring.force,
                world.distanceReaction(tie), train.state(shaft).speed, -system.reaction(coupling));
            if (road) values.push(...incoming.splice(0, 12));
        }
        if (line) {
            const bevel = system.gearboxReactions(line.gears[0]);
            const p = train.differentialPower(line.differentials[0], line.locks[0]);
            const torque = system.spindleTorques(line);
            if (!locking) {
                assert.equal(torque[0], torque[1]);
                assert.ok(p.lockLoss === 0);
                if (step === 80) assert.ok(Math.abs(p.outputs[0] - p.outputs[1]) > 20);
            }
            assert.ok(Math.abs(p.input - p.outputs[0] - p.outputs[1] - p.lockLoss) < 1e-7);
            assert.equal(Math.sign(p.input), Math.sign(command));
            values.push(command, train.state(line.drive).speed, bevel.input, bevel.output, ...bevel.housing,
                train.state(line.carriers[0]).speed, ...torque, p.input, ...p.outputs, p.lockLoss);
            if (locking) {
                const state = train.linearClutchState(line.locks[0]);
                assert.equal(state.slipping, ![40, 41, 119, 120].includes(step));
                if (state.slipping) {
                    assert.equal(Math.abs(state.reaction), 100 * modulation);
                } else {
                    assert.ok(Math.abs(state.reaction) > 100 * modulation && Math.abs(state.speed) < 1e-8);
                }
                work -= p.lockLoss * dt;
                values.push(modulation, +state.slipping, state.angle, state.speed, state.reaction, work);
            }
        }
        const expected = rows[row++];
        assert.equal(values.length, expected.length);
        values.forEach((v, i) => {
            const field = (i - 17) % (road ? 25 : 13);
            const tolerance = i >= 117
                ? (i >= 131 && i !== 135 ? 1e-9 : 1e-6)
                : (field === 9 || field >= 19 ? 1e-4 : field === 10 ? 1e-3 : field === 12 ? 1e-7 : 1e-9);
            assert.ok(Math.abs(v - expected[i]) < tolerance,
                `${fixture} step ${step}, field ${i}: ${v} vs ${expected[i]}`);
        });
        if (step === 80 || (locking && [39, 40, 41, 119, 120].includes(step))) {
            system.restore(system.checkpoint());
            assert.throws(() => world.distanceReaction(corners[0].tie), RangeError);
        }
    }
    assert.equal(row, rows.length);
    if (locking) assert.ok(work < -0.27);
    assert.throws(() => world.wheelAlignment(4, base), RangeError);
    assert.throws(() => world.wheelAlignment(0, 999), RangeError);
}

// A partly engaged lock slips, dissipating 0.5 W of the carrier's 8 W.
{
    const train = await createShaftSystem(module);
    train.addShaft({ inertia: 1, torque: 6 });
    train.addShaft({ inertia: 1, speed: 1 });
    train.addShaft({ inertia: 1, speed: -1 });
    const diff = train.addPlanetary(0, 1, 2, [-2, 1, 1]);
    const lock = train.addClutch(1, 2, 4, 0.125);
    assert.throws(() => train.differentialPower(diff, lock), RangeError);
    train.step(1);
    const p = train.differentialPower(diff, lock);
    assert.ok(Math.abs(p.input - 8) < 1e-9 && Math.abs(p.lockLoss - 0.5) < 1e-9);
    assert.ok(Math.abs(p.input - p.outputs[0] - p.outputs[1] - p.lockLoss) < 1e-9);
    assert.throws(() => train.differentialPower(lock, diff), RangeError);
}

// A clutch to ground holds for two overloads, then releases at the limit.
{
    const train = await createShaftSystem(module);
    const a = train.addShaft({ inertia: 1, torque: 3 });
    const b = train.addShaft({ inertia: 1, fixed: true });
    const id = train.addClutch(a, b, 1);
    const initial = train.checkpoint();
    assert.throws(() => train.linearClutchState(id), RangeError);
    assert.throws(() => train.setLinearClutch(id, 1), RangeError);
    assert.throws(() => train.setLinearClutch(3, true), RangeError);
    train.setLinearClutch(id, true);
    train.setLinearClutch(id, false);
    assert.deepEqual(train.checkpoint(), initial);
    train.setLinearClutch(id, true);
    for (let step = 1; step <= 2; step++) {
        train.step(0.01);
        const held = train.linearClutchState(id);
        assert.ok(!held.slipping && held.reaction < -2.99);
    }
    const saved = train.checkpoint();
    train.setLinearClutch(id, true);
    assert.throws(() => train.setModulation(id, -1), RangeError);
    assert.throws(() => train.step(0), RangeError);
    assert.deepEqual(train.checkpoint(), saved);
    train.step(0.01);
    const slip = train.linearClutchState(id);
    assert.ok(slip.slipping && slip.reaction === -1);
    train.restore(saved);
    train.step(0.01);
    assert.deepEqual(train.linearClutchState(id), slip);
    train.setLinearClutch(id, false);
    assert.throws(() => train.linearClutchState(id), RangeError);
}

// A spinning rim with an offset on a rotating mount. The wheel's spin
// does not affect the center velocity or heading.
const scene = await createSystem(module);
const mount = scene.addBody({});
scene.setReferenceToCom(mount, { position: [1, 0, 0], rotation: [Math.SQRT1_2, 0, 0, Math.SQRT1_2] });
scene.setAngularVelocity(mount, [0, 0, 1]);
const hub = scene.addBody({ position: [1, 0, 0] });
scene.setAngularVelocity(hub, [0, 5, 2]);
scene.setVelocity(hub, [0, 1, 0]);
const wheel = scene.addWheel(hub, rim, undefined, 0.25);
const aligned = scene.wheelAlignment(wheel, mount);
const expected = [0.25, 0, 0, 0, 0.25, 0, -Math.PI / 2, 0];
[...aligned.position, ...aligned.velocity, aligned.yaw, aligned.camber].forEach((value, i) =>
    assert.ok(Math.abs(value - expected[i]) < 1e-12));
scene.setOrientation(hub, [Math.SQRT1_2, Math.SQRT1_2, 0, 0]);
assert.throws(() => scene.wheelAlignment(wheel, mount), RangeError);


assert.throws(() => scene.fialaKinematics(wheel), RangeError);
assert.throws(() => scene.fialaKinematics(999), RangeError);
const tire = scene.addWheel(scene.addBody({position: [0, 0, 1]}), rim, fiala);
assert.deepEqual(scene.fialaKinematics(tire), {
    inContact: false, longitudinalSlip: 0, slipAngle: 0, camber: 0, internalSlip: 0, internalAngle: 0,
});
