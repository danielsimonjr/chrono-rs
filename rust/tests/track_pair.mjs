// Two bearing-coupled sprockets, 127 shoes and a planar M113 chassis.
// See src/tests/rust/track-drive.sh pair.csv, wheels.csv, suspension.csv, brakes.csv, bds.csv and powertrain.csv.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createM113TrackPair } from "../web/chrono.mjs";

const wasm = new WebAssembly.Module(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const dt = .000125, gravity = [0, 0, -9.81];
function momentum(s, i) {
    let p = 7819.24 * s.chassis.velocity[i];
    for (const side of [s.left, s.right]) {
        p += 27.68 * side.gearVelocity[i];
        for (const c of side.carriers ?? []) p += c.mass * c.velocity[i];
        for (const wheel of side.wheels ?? []) p += wheel.mass * wheel.velocity[i];
        for (const shoe of side.shoes) p += 18.02 * shoe.velocity[i];
    }
    return p;
}

async function replay(wheels, suspension = false, driven = false, bds = false, powertrain = false) {
    const supported = suspension || !!wheels, wheelCounts = Array(12).fill(0);
    const carrierMass = suspension ? 10 * 75.26 + 2 * 10 : 0;
    const wheelMass = supported ? 35.56 * 10 + 25.76 * 2 : 0;
    const filename = powertrain ? "track-powertrain.csv" : bds ? "track-bds.csv" : driven ? "track-brakes.csv" : suspension ? "track-suspension.csv" : supported ? "track-wheels.csv" : "track-pair.csv";
    const rows = (await readFile(new URL(filename, import.meta.url), "utf8"))
        .trim().split("\n").map(line => line.split(",").map(Number));
    assert.equal(rows.length, suspension ? 64 : 48);
    const pair = await createM113TrackPair(wasm, {angles: [.055, .055], speeds: powertrain ? [44, 44] : [8, 8], wheels, suspension, bds, powertrain});
    const initial = pair.state();
    const heights = [-.5828, -.6058];
    const peaks = Array(10).fill(0), contacts = [0, 0], supports = [0, 0];
    let state = initial, opposing = 0;
    const slipping = [0, 0, 0], shaftErrors = [0, 0, 0, 0, 0];
    for (let step = 1; step <= rows.length; ++step) {
        const row = rows[step - 1];
        assert.equal(row.length, powertrain ? 392 : bds ? 383 : driven ? 374 : suspension ? 363 : supported ? 219 : 75);
        assert.equal(row[0], step);
        const shafts = bds ? [0, 0] : driven ? [row[9], row[42]] : step <= 24 ? [600, 120] : [-200, 400];
        const v = step <= 32 ? [-1.2, 0, .4] : [.85, 0, -.55];
        const belts = heights.map((height, i) => ({
            span: [-3.055, -.92], height, velocity: v, friction: [.4, .925][i],
        }));
        const loads = pair.beltLoads(dt, belts);
        assert.deepEqual(loads.map(side => side.length), [63, 64]);
        const sums = loads.map(side => side.reduce((f, l) => f.map((x, i) => x + l.force[i]), [0, 0, 0]));
        const old = state;
        if (step === 15) {
            for (const bad of [null, [], [loads[0]], loads.slice().reverse()]) {
                assert.throws(() => pair.stepLoaded(dt, shafts, gravity, bad), RangeError);
            }
            const invalid = structuredClone(loads);
            invalid[1][63].moment[0] = 1;
            assert.throws(() => pair.stepLoaded(dt, shafts, gravity, invalid), RangeError);
            assert.throws(() => pair.step(dt, [1, NaN]), RangeError);
            assert.throws(() => pair.step(dt, shafts, [0, 1, 0]), RangeError);
            assert.throws(() => pair.beltLoads(dt, [belts[0], {...belts[1], height: NaN}]), RangeError);
            for (const bad of [null, {torque: "0"}, {steering: 2}, {braking: -.1},
                {torque: NaN}, {braking: 1.01}, {gyration: 1}, {bias: 2}]) {
                assert.throws(() => pair.stepDriven(dt, bad, gravity, loads), RangeError);
            }
            assert.throws(() => pair.stepDriven(dt, {}, gravity, invalid), RangeError);
            for (const bad of [null, {lock: 1}, {torque: "0"}, {steering: -2}, {braking: 1.2}, {gyration: true}]) {
                assert.throws(() => pair.stepBds(dt, bad, gravity, loads), RangeError);
            }
            assert.throws(() => pair.stepBds(dt, {}, gravity, invalid), RangeError);
            if (bds) {
                assert.throws(() => pair.step(dt), RangeError);
                assert.throws(() => pair.stepDriven(dt), RangeError);
            } else {
                assert.throws(() => pair.stepBds(dt), RangeError);
            }
            if (powertrain) {
                assert.throws(() => pair.stepBds(dt), RangeError);
                for (const bad of [null, {throttle: 2}, {lock: null}, {braking: -1}, {steering: -1.1},
                    {mode: "manual"}, {throttle: NaN}, {torque: 0}]) {
                    assert.throws(() => pair.stepPowered(dt, bad, gravity, loads), RangeError);
                }
                assert.throws(() => pair.stepPowered(dt, {mode:"reverse"}, gravity, invalid), RangeError);
            } else {
                assert.throws(() => pair.stepPowered(dt), RangeError);
            }
            if (!bds) assert.throws(() => pair.disconnectBds(), RangeError);
            assert.deepEqual(pair.state(), old);
        }
        if (bds) {
            const controls = {steering: row[364], braking: row[365], lock: !!row[366]};
            if (powertrain) {
                if (step === 49) pair.disconnectBds({compiledQuirks: true});
                const mode = ["reverse", "neutral", "forward"][row[384] + 1];
                state = pair.stepPowered(dt, {...controls, throttle: row[383], mode}, gravity, loads);
                const p = state.powertrain;
                assert.equal(p.appliedTorque, old.powertrain.shaftTorque);
                assert.equal(p.engineSpeed, old.powertrain.motorSpeed);
                assert.equal(p.gear, step <= 2 ? 1 : step <= 10 ? 2 : step <= 24 ? 1 : step <= 28 ? 0 : step <= 40 ? -1 : 1);
                assert.equal(p.gear, row[385]);
                assert.equal(p.ratio, row[386]);
                assert.equal(p.appliedTorque, row[363]);
                assert.equal(p.engineTorque, row[388]);
                assert.equal(p.shaftTorque, row[390]);
                assert.ok(Math.abs(p.engineSpeed - row[387]) < 1e-9);
                assert.ok(Math.abs(p.motorSpeed - row[389]) < 1e-9);
                assert.equal(Number(state.bds.disconnected), row[391]);
            } else {
                state = pair.stepBds(dt, {...controls, torque: row[363]}, gravity, loads);
            }
            const d = state.bds;
            const verify = (i, x, g) => {
                const delta = Math.abs(x - row[i]);
                assert.ok(delta < [1e-12, 5e-10, 1e-6, 2e-3][g], `step ${step} column ${i}: ${x} vs ${row[i]}`);
                shaftErrors[g] = Math.max(shaftErrors[g], delta);
            };
            verify(367, d.driveAngle, 0);
            verify(368, d.driveSpeed, 1);
            verify(369, d.boxAngle, 0);
            verify(370, d.boxSpeed, 1);
            verify(371, d.gearboxTorque, 2);
            verify(372, d.sprocketTorques[0], 2);
            verify(373, d.sprocketTorques[1], 2);
            // Dependent rows during triple lock amplify individual reaction
            // differences. Retain the strict bound on the net clutch moments.
            const clutches = [d.lock, ...d.brakes], triple = clutches.every(c => !c.slipping);
            for (const [k, c] of clutches.entries()) {
                const j = 374 + 3*k;
                assert.equal(c.modulation, row[j]);
                assert.equal(Number(c.slipping), row[j+1]);
                slipping[k] += Number(c.slipping);
                verify(j+2, c.reaction, triple ? 3 : 2);
            }
            const [lock, l, r] = clutches.map((c,k) => c.reaction - row[376+3*k]);
            for (const delta of [l-lock, r+lock, l+r]) {
                shaftErrors[4] = Math.max(shaftErrors[4], Math.abs(delta));
                assert.ok(Math.abs(delta) < 1e-6);
            }
            assert.ok(Math.abs(.5*d.driveSpeed + d.boxSpeed + state.chassis.speed) < 1e-10);
            const drift = Math.abs(2*d.boxSpeed + state.left.speed + state.right.speed);
            if (d.disconnected) {
                assert.ok(drift > 1e-3);
                assert.deepEqual(d.transmittedTorques, [0, 0]);
                assert.deepEqual(d.sprocketTorques, old.bds.sprocketTorques);
                assert.ok(d.sprocketTorques[0] > 920);
            } else {
                assert.ok(drift < 1e-10);
                assert.deepEqual(d.transmittedTorques, d.sprocketTorques);
            }
            if (!powertrain && (step === 2 || step === 3)) assert.ok(!d.lock.slipping && d.lock.reaction < -2400);
            if (!powertrain && step === 4) assert.ok(d.lock.slipping && d.lock.reaction === -100);
        } else if (driven) {
            const controls = {torque: row[363], steering: row[364], braking: row[365], gyration: !!row[366]};
            const {drive, ...updated} = pair.stepDriven(dt, controls, gravity, loads);
            state = updated;
            assert.ok(Math.abs(drive.speed - row[367]) < 5e-10);
            for (const [k, s] of [old.left, old.right].entries()) {
                const i = 368 + 3*k;
                assert.ok(Math.abs(s.speed - row[i]) < 5e-10);
                assert.ok(drive.sprocketTorques[k] === row[i+1] && drive.sprocketTorques[k] === -shafts[k]);
                assert.ok(Math.abs(drive.brakeTorques[k] - row[i+2]) < 1e-10);
            }
            if (drive.brakeTorques[0] * drive.brakeTorques[1] < 0) ++opposing;
        } else {
            state = pair.stepLoaded(dt, shafts, gravity, loads);
        }
        for (const i of [0, 2]) {
            const force = gravity[i] * (7819.24 + 2 * 27.68 + 127 * 18.02 + wheelMass + carrierMass) + sums[0][i] + sums[1][i];
            assert.ok(Math.abs(momentum(state, i) - momentum(old, i) - dt * force) < 1e-9);
        }
        const {chassis, left, right, time} = state;
        assert.equal(time, left.time);
        assert.equal(time, right.time);
        assert.equal(left.contacts + right.contacts, row[2]);
        const check = (i, value, group) => {
            const error = Math.abs(value - row[i]);
            peaks[group] = Math.max(peaks[group], error);
            assert.ok(error < [1e-12, 5e-10, 1e-6, 1e-4, 1e-7, 1e-5, 1e-6, 1e-5, 1e-6, 4e-5][group],
                `step ${step} column ${i}: ${value} vs ${row[i]}`);
        };
        const xz = (i, value, group) => {
            check(i, value[0], group);
            check(i + 1, value[2], group);
        };
        check(1, time, 0);
        xz(3, chassis.position, 0);
        check(5, chassis.pitch, 0);
        xz(6, chassis.velocity, 1);
        check(8, chassis.speed, 1);
        for (const [k, s] of [left, right].entries()) {
            const j = 9 + k * 33;
            const active = loads[k].filter(l => l.force[2] > 0).length;
            supports[k] += active;
            contacts[k] += s.contacts;
            assert.deepEqual(row.slice(j, j + 6),
                [shafts[k], heights[k], v[0], v[2], Math.fround(belts[k].friction), active]);
            heights[k] += dt * v[2];
            xz(j + 6, sums[k], 4);
            assert.equal(s.contacts, row[j + 8]);
            xz(j + 9, s.gearPosition, 0);
            xz(j + 11, s.gearVelocity, 1);
            check(j + 13, s.angle, 0);
            check(j + 14, s.speed, 1);
            check(j + 15, s.shaftSpeed, 1);
            xz(j + 16, s.gearForce, 2);
            check(j + 18, s.gearTorque, 2);
            xz(j + 19, s.chassisForce, 5);
            for (const [n, index] of [0, 49].entries()) {
                const i = j + 21 + n * 6, shoe = s.shoes[index];
                xz(i, shoe.position, 0);
                xz(i + 2, shoe.velocity, 1);
                check(i + 4, shoe.speed, 1);
                check(i + 5, shoe.tension, 3);
            }
            if (supported) {
                assert.equal(s.wheels.length, 6);
                for (const [index, wheel] of s.wheels.entries()) {
                    const station = k * 6 + index;
                    const i = 75 + station * 12;
                    assert.deepEqual([wheel.mass, wheel.inertia, wheel.radius],
                        index === 5 ? [25.76, 1.12, .255] : [35.56, 2.16, .305]);
                    assert.equal(wheel.contacts, row[i]);
                    wheelCounts[station] += wheel.contacts;
                    xz(i + 1, wheel.position, 0);
                    xz(i + 3, wheel.velocity, 1);
                    check(i + 5, wheel.angle, 0);
                    check(i + 6, wheel.speed, 1);
                    xz(i + 7, wheel.contactForce, 6);
                    check(i + 9, wheel.contactTorque, 6);
                    if (suspension) {
                        assert.deepEqual(wheel.chassisForce, [0, 0, 0]);
                        const c = s.carriers[index];
                        assert.deepEqual([c.mass, c.inertia], index === 5 ? [10, .04] : [75.26, .77]);
                        xz(i + 10, c.wheelForce, 7);
                        const j = 219 + 12 * station;
                        xz(j, c.position, 0);
                        xz(j + 2, c.velocity, 1);
                        check(j + 4, c.angle, 0);
                        check(j + 5, c.speed, 1);
                        check(j + 6, c.springTorque, 8);
                        if (index === 2 || index === 3) {
                            assert.equal(c.axial, null);
                            assert.deepEqual(row.slice(j + 7, j + 10), [0, 0, 0]);
                        } else {
                            check(j + 7, c.axial.length, 0);
                            check(j + 8, c.axial.velocity, 1);
                            check(j + 9, c.axial.force, 8);
                        }
                        xz(j + 10, c.chassisForce, 9);
                    } else {
                        xz(i + 10, wheel.chassisForce, 7);
                    }
                }
            }
        }
    }
    assert.equal(opposing, driven ? 9 : 0);
    if (bds) {
        assert.deepEqual(slipping, powertrain ? [56,62,62] : [50, 37, 35]);
        console.log("BDS peak angle, speed, torque, triple-lock multiplier and clutch moment errors", shaftErrors);
    }
    assert.deepEqual(contacts, powertrain ? [208, 208] : bds ? [238, 252] : driven ? [208, 252] : suspension ? [180, 158] : [166, 152]);
    assert.deepEqual(supports, powertrain ? [874, 284] : suspension ? [868, 284] : supported ? [720, 368] : [720, 285]);
    if (powertrain) {
        assert.deepEqual(wheelCounts, [66, 78, 58, 82, 222, 628, 0, 0, 0, 0, 256, 628]);
    } else if (suspension) {
        assert.deepEqual(wheelCounts, [62, 76, 56, 80, bds ? 216 : 218, 628, 0, 0, 0, 0, 256, 628]);
    } else if (supported) {
        assert.deepEqual(wheelCounts, [128, 96, 96, 124, 96, 288, 96, 96, 192, 96, 96, 288]);
    }
    pair.reset();
    assert.deepEqual(pair.state(), initial);
    if (!supported) {
        const flight = pair.step(dt);
        assert.ok(Math.abs(flight.chassis.velocity[2] + 9.81 * dt) < 1e-14);
        assert.ok(Math.abs(flight.chassis.speed) < 1e-14);
    }
    console.log("Moving track pair peak position, speed, gear loads, tension, external force, bearing, wheel loads, wheel bearings, springs and carrier reaction errors", peaks);
}

await replay();
await replay(undefined, true);
await replay(undefined, true, true);
await replay(undefined, true, false, true);
await replay(undefined, true, false, true, true);
await replay([
    {armAngles: [-.03, -.03, -.03, -.03, .02], idlerPosition: -.004},
    {armAngles: [-.1, -.1, -.1, -.1, .03], idlerPosition: -.004},
]);
for (const wheels of [[], [{}], [{}, {idlerPosition: .5}], [{}, {idlerPosition: -Infinity}],
    [{}, {armAngles: [1]}], [{}, {armAngles: [0, 0, 0, 0, Math.PI]}], [{}, {unknown: 0}]]) {
    await assert.rejects(createM113TrackPair(wasm, {wheels}), RangeError);
}
for (const bad of [{powertrain: 1}, {powertrain: true, bds: false}, {bds: 1}, {suspension: 1}, {suspension: true, wheels: [{}, {}]}, {angles: [1]}, {speeds: [0, Infinity]}, {unknown: 1}]) {
    await assert.rejects(createM113TrackPair(wasm, bad), RangeError);
}
const single = await createM113TrackPair(wasm, {angles: [.055, .055], speeds: [8, 0]});
for (let i = 0; i < 3; ++i) single.step(dt, [0, 0], [0, 0, 0]);
const {left, right, chassis} = single.state();
assert.deepEqual([left.contacts, right.contacts], [2, 0]);
assert.deepEqual(right.gearForce, [0, 0, 0]);
assert.ok(chassis.speed > 0 && right.gearVelocity[0] < -1e-5);
for (const i of [0, 2]) {
    assert.ok(Math.abs(left.gearVelocity[i] - right.gearVelocity[i]) < 1e-13);
    assert.ok(Math.abs(27.68 * right.gearVelocity[i] + dt * right.chassisForce[i]) < 1e-12);
    assert.ok(Math.abs(momentum(single.state(), i)) < 1e-10);
}

const stopped = await createM113TrackPair(wasm, {angles: [.055, .055]});
const braking = stopped.stepDriven(dt, {braking: .5}, [0, 0, 0]);
assert.deepEqual(braking.drive.brakeTorques, [-5000, -5000]);
assert.ok(braking.chassis.speed < 0);
for (const gear of [braking.left, braking.right]) {
    assert.ok(Math.abs(gear.speed * 1.283 - 5000 * dt) < 1e-14);
}

// Chassis speed overtakes both positive gear speeds.
const moving = await createM113TrackPair(wasm, {angles: [.055, .055], speeds: [1e-6, 1e-6]});
const demand = {torque: 20000, braking: 1};
const first = moving.stepDriven(dt, demand, [0, 0, 0]);
assert.deepEqual(first.drive.brakeTorques, [10000, 10000]);
for (const gear of [first.left, first.right]) {
    assert.ok(gear.speed > 0 && gear.speed < first.chassis.speed);
}
assert.deepEqual(moving.stepDriven(dt, demand, [0, 0, 0]).drive.brakeTorques, [-10000, -10000]);

// The same BDS shaft assembly can also drive the two free chains.
const shafts = await createM113TrackPair(wasm, {bds: true});
const start = shafts.state();
assert.equal(start.bds.driveSpeed, 0);
assert.ok(shafts.stepBds(dt, {torque: 10}).bds.driveSpeed > 0);
shafts.reset();
assert.deepEqual(shafts.state(), start);

const assembled = await createM113TrackPair(wasm, {powertrain: true});
assert.equal(assembled.state().powertrain.gear, 1);
assert.equal(assembled.stepPowered(dt, {throttle:1}).powertrain.appliedTorque, 0);
assert.equal(assembled.stepPowered(dt, {throttle:1}).powertrain.appliedTorque, 0);
assert.equal(assembled.stepPowered(dt).powertrain.appliedTorque, 445 / .24);
assembled.disconnectBds();
assembled.disconnectBds();
assert.ok(assembled.state().bds.disconnected);
assembled.reset();
assert.ok(!assembled.state().bds.disconnected);
