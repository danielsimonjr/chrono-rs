// Closed-loop HMMWV lane change and a stop/restart on split traction.
// The stop and ramp tests use TMeasy with four ChLinkLockRevolute hub brakes.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createClosedLoopDriver, createPowertrain } from "../web/chrono.mjs";
import { vehicleBench, read } from "./common/vehicle_bench.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));

async function replay(mode, file) {
    const ramp = mode === "ramp";
    const stop = mode === "stop";
    const locking = stop || ramp;
    const rows = (await readFile(new URL(file, import.meta.url), "utf8"))
        .trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(rows.length, ramp ? 47 : stop ? 79 : 87);
    const width = ramp ? 19 : stop ? 9 : 5;
    const dt = .002;
    const { system, world, train, rack, base, corners } = await vehicleBench(module, true, locking);
    if (ramp) world.addWheelHeightfield([2.25, 1, -.466], .75, 2, .375, 3, [0, .09375, .09375, 0, .09375, .09375]);

    const path = "4 9\n" + [[0, 0], [8, 0], [24, 3.5], [60, 3.5]].map(([x, y]) =>
        [x, y, 0, x - 5, y, 0, x + 5, y, 0].join(" ")).join("\n");
    const driver = await createClosedLoopDriver(module, path, {
        targetSpeed: 7.5, lookahead: 5, hold: locking ? 0 : .002, ramp: .03,
        steeringGains: [.5, .025, .001], speedGains: [.4, .125, .00005],
    });
    driver.reset(world.referenceFrame(base));
    const line = system.addDrivelineJSON(base, corners.slice(2).map(c => c.shaft),
        await read("driveline/HMMWV_Driveline2WD.json"));
    const powertrain = await createPowertrain(module, await read("powertrain/HMMWV_EngineSimpleMap.json"),
        await read("powertrain/HMMWV_AutomaticTransmissionSimpleMap.json"));
    const front = await read("brake/HMMWV_BrakeSimple_Front.json");
    const rear = await read("brake/HMMWV_BrakeSimple_Rear.json");
    const brakes = corners.map(({ hub }, i) => world.addSimpleBrake(hub, i < 2 ? front : rear, locking));
    const gears = new Set();
    const peaks = [0, 0, 0, 0, 0];
    const engagement = ramp ? 111 : 251;
    let row = 0, lastTorque = 0, minSteer = 0, maxSteer = 0;
    for (let step = 1; step <= (ramp ? 380 : stop ? 1400 : 3200); step++) {
        if (ramp && [110, 131, 165, 193].includes(step)) {
            const saved = system.checkpoint();
            system.restore(saved);
            assert.deepEqual(system.checkpoint(), saved);
        }
        const hold = locking && step >= engagement && step <= (ramp ? 200 : 900);
        const desired = locking ? (hold ? 0 : 6) : step <= 2000 ? 7.5 : step <= 2400 ? 5.5 : 7;
        driver.setTargetSpeed(desired);
        const { inputs, forwardSpeed, tracking } = driver.advance(world.referenceFrame(base), world.time, dt);
        if (hold) {
            inputs.brake = 1;
            inputs.throttle = 0;
        }
        const drive = powertrain.synchronize(train.state(line.drive).speed, inputs.throttle);
        assert.ok(Math.abs(drive.shaftTorque * drive.ratio - lastTorque) < 1e-10);
        lastTorque = drive.motorTorque;
        gears.add(drive.gear);
        minSteer = Math.min(minSteer, inputs.steering);
        maxSteer = Math.max(maxSteer, inputs.steering);
        world.setSteering(rack.actuator, inputs.steering);
        train.setTorque(line.drive, drive.shaftTorque);
        for (const brake of brakes) world.setBraking(brake, inputs.brake);
        const states = corners.map(c => world.wheelState(c.wheel));
        const incoming = ramp && corners.map(c => world.tmeasyKinematics(c.wheel));
        const moments = ramp && corners.map((c, i) => world.directionToLocal(c.spindle, states[i].moment)[1]);
        system.step(dt);
        if (step === 2001) assert.ok(inputs.brake > .7 && inputs.throttle === 0);
        if (step === 2401) assert.ok(inputs.brake === 0 && inputs.throttle > .6);
        if (stop) {
            if (step === 251) assert.ok(forwardSpeed > 3.8);
            if (step === 252) assert.ok(states[0].force[0] < states[1].force[0] - 1000);
            if (step === 700) assert.ok(forwardSpeed < 0);
            if (step === 900) assert.ok(Math.abs(forwardSpeed) < .03);
            if (step === 901) assert.ok(drive.gear === 1 && inputs.throttle === 1);
            if (step === 902) assert.ok(drive.shaftTorque > 1800);
        }
        if (locking) {
            for (const brake of brakes) {
                assert.equal(world.brakeState(brake).locked, hold);
                if (hold) assert.ok(world.brakeSpeed(brake) < 1e-9);
            }
            if (ramp) {
                incoming.forEach((k, i) => {
                    const airborne = (i === 0 && step >= 156 && step < 193) || (i === 2 && step >= 122 && step < 183);
                    assert.equal(k.inContact, !airborne, `step ${step} wheel ${i}`);
                    if (airborne) assert.deepEqual(world.tmeasyBristles(corners[i].wheel), [0, 0]);
                });
                if (step === 201) {
                    assert.ok(Math.abs(incoming[0].longitudinalSlip + 1) < .01);
                    assert.ok(incoming[0].internalSlip < -80);
                }
                if (step % 10 && ![1, 111, 112, 122, 156, 183, 193, 201, 202].includes(step)) continue;
            } else if (step > 4 && step % 20 && ![250, 251, 252, 901, 902].includes(step)) continue;
        } else if (step > 4 && step % 40 && ![2001, 2002, 2401].includes(step)) continue;
        const chassis = world.state(base);
        const values = [step, world.time, desired, forwardSpeed, inputs.steering, inputs.throttle, inputs.brake,
            ...(tracking?.sentinel ?? [0, 0, 0]), ...(tracking?.target ?? [0, 0, 0]),
            world.steeringState(rack.actuator).displacement,
            ...chassis.position, ...chassis.orientation, ...chassis.velocity, ...chassis.angularVelocity,
            drive.gear, drive.motorSpeed, drive.motorTorque, drive.shaftTorque, train.state(line.drive).speed];
        for (const [i, c] of corners.entries()) {
            const capacity = world.brakeState(brakes[i]).capacity;
            const torque = Math.abs(world.driveReaction(brakes[i]));
            if (!hold) assert.ok(Math.abs(torque - capacity) < 1e-10);
            else if (step === engagement) assert.ok(torque > capacity);
            values.push(train.state(c.shaft).speed, capacity, ...states[i].force);
            if (locking) values.push(+hold, world.brakeSpeed(brakes[i]), ...world.tmeasyBristles(c.wheel));
            if (ramp) {
                const k = incoming[i], shock = world.springState(c.shock);
                const wheel = world.wheelState(c.wheel), shaft = system.reaction(c.coupling);
                // Subtract tire and shaft moments from the axial momentum change.
                const hub = (4 + .6243 + 6.69) * (wheel.omega - states[i].omega) / dt - moments[i] - shaft;
                values.push(+k.inContact, k.depth, k.effectiveRadius, k.longitudinalSlip, k.internalSlip,
                    shock.length, shock.force, wheel.position[2], shaft, hub);
            }
        }
        const expected = rows[row++];
        assert.equal(expected.length, 32 + 4 * width);
        assert.equal(values.length, expected.length);
        values.forEach((value, i) => {
            const field = (i - 32) % width;
            const group = i < 14 ? 0 : i < 28 ? 1 : field === 13 ? 4 : field === 15 ? 3 :
                field >= 17 ? 2 : field >= 5 ? 1 : field >= 2 ? 3 : 2;
            const error = Math.abs(value - expected[i]);
            peaks[group] = Math.max(peaks[group], error);
            assert.ok(error < [1e-9, 1e-9, 1e-6, 1e-4, 1e-9 + 1e-10 * Math.abs(expected[i])][group],
                `step ${step} field ${i} got ${value} expected ${expected[i]}`);
        });
    }
    assert.equal(row, rows.length);
    if (locking) {
        assert.ok(world.state(base).velocity[0] > 2.9);
    } else {
        assert.deepEqual(gears, new Set([1, 2, 3, 4, 5, 6]));
        assert.ok(minSteer < -.15 && maxSteer > .15);
        const [x, y] = world.state(base).position;
        assert.ok(x > 42 && Math.abs(y - 3.5) < .01);
    }
    console.log(mode, "max error in controls, state, torques, forces and internal slip", peaks);
}

await replay("lane", "vehicle-lane.csv");
await replay("stop", "vehicle-stop.csv");
await replay("ramp", "vehicle-ramp.csv");
