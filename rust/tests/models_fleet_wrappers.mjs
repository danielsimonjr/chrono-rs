// The wrapper classes of chrono_models/vehicle but for the HMMWV, the MAN and the FEDA through Wasm (addVehicleModel) against the compiled wrappers: the replay of
// rust/tests/models_fleet_wrappers.rs with the same table (models-fleet-wrappers.csv, whose format stands in
// src/tests/rust/models-fleet-wrappers.sh), the same start rows, 20 steps of 1 ms with 4096 Barzilai-Borwein iterations and
// the same bounds, MARGIN times the errors of models-fleet-wrappers-measured.tsv.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = async file => (await readFile(new URL(file, import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(/[,\t]/).map(Number));
const table = await read("models-fleet-wrappers.csv");
const measured = await read("models-fleet-wrappers-measured.tsv");
// A second argument runs the variants of one wrapper.
const only = process.argv[3];
// The wrappers in the order of the generator with the brake type of their constructor.
const NAMES = [["Sedan", "simple"], ["BMW_E90", "shafts"], ["ARTcar", "shafts"], ["G500", "shafts"], ["Gator", "simple"],
    ["CityBus", "simple"], ["Cherokee", "shafts"], ["U401", "shafts"], ["UAZBUS", "shafts"], ["UAZBUS_SAE", null],
    ["Duro", "shafts"], ["LMTV", "simple"], ["mrole_Reduced", "simple"], ["mrole_Full", "simple"]];
// The variants after those of NAMES: the wrapper, whether it has the options of the odd variants, and its setting.
const SETTINGS = [["mrole_Reduced", true, { drive: "fwd", brake: "shafts" }], ["mrole_Reduced", true, { drive: "rwd" }],
    ["mrole_Reduced", false, { drive: "simple" }], ["mrole_Full", true, { drive: "fwd" }],
    ["mrole_Full", false, { drive: "rwd" }], ["mrole_Full", true, { drive: "awd6" }],
    ["mrole_Full", true, { drive: "awd8" }], ["mrole_Full", true, { drive: "simple" }],
    ["mrole_Full", false, { drive: "simpleXwd" }], ["MTV", false, {}], ["MTV", true, {}],
    ["MTV", false, { walkingBeam: true }], ["MTV", true, { walkingBeam: true }],
    ["ARTcar", true, { voltageRatio: 0.6, stallTorque: 0.8, rollingResistance: 0.02 }],
    ["Kraz", false, {}], ["Kraz", true, {}], ["U401", true, { tire: "fiala" }]];
const VARIANTS = [...NAMES.flatMap(([name, brake]) => [[name, brake, false, {}], [name, brake, true, {}]]),
    ...SETTINGS.map(([name, odd, setting]) => [name, "simple", odd, setting])];
const MARGIN = 4;
const ROUNDING = [1e-14, 1e-14, 1e-11, 1e-10, 1e-11, 1e-13];
const conjugate = q => [q[0], -q[1], -q[2], -q[3]];
const product = (a, b) => [
    a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3], a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1], a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]];
const inputs = t => ({
    throttle: t < 0.05 || t > 0.26 ? 0 : Math.min(1, (t - 0.05) / 0.05),
    steering: t > 0.155 ? 0.6 * Math.sin(2 * Math.PI * 5 * (t - 0.155)) : 0,
    braking: t < 0.275 ? 0 : 1,
});

// The options that the generator sets, at the start height z.
function choices(name, brake, odd, z) {
    const yaw = name === "Sedan" || name === "Gator" ? 0 : 0.3;
    const o = { tire: "tmeasy", position: [1, 2, z], rotation: [Math.cos(yaw / 2), 0, 0, Math.sin(yaw / 2)],
        compiledQuirks: true };
    if (name === "Duro") Object.assign(o, { engine: "shafts", transmission: "automaticShafts" });
    const simple = (brake === "simple") !== (odd && name !== "mrole_Reduced");
    const kraz = name === "Kraz";
    if (simple && brake !== null && name !== "ARTcar" && !kraz) o.brakeLocking = true;
    if (!odd) return { ...o, tireStepSize: 2e-4 };
    Object.assign(o, { contactMethod: "smc", speed: 4, wheelSpeeds: name === "MTV" || kraz ? [6, 6.5, 7, 7.5, 8, 8.5] : [6, 6.5, 7, 7.5] });
    if (!kraz) o.aerodynamicDrag = [0.5, 50, 1.2];
    if (name !== "Sedan") o.tireCollision = "envelope";
    if (!["ARTcar", "UAZBUS_SAE", "mrole_Reduced", "Kraz"].includes(name)) o.brake = simple ? "simple" : "shafts";
    if (name.startsWith("mrole") || name.endsWith("MTV"))
        Object.assign(o, { engine: "simpleMap", transmission: "automaticSimpleMap" });
    return o;
}

// The solver that converges better, as in the Rust test.
function chooseSolver(world, name) {
    world.setBbContactSettings({ maxIterations: 4096 });
    if (["Sedan", "BMW_E90", "Duro"].includes(name) || name.startsWith("mrole")) return;
    world.setJointSolver("chrono-psor");
    world.setChronoPsorSettings({ maxIterations: 10000, omega: 1.95 });
}

// The places of the driveline shafts of the port in the compiled order, by their number: none, 2WD, 4WD, 6WD and 8WD.
const LINES = { 0: [], 2: [0, 1], 5: [0, 1, 2, 4, 3], 7: [0, 1, 2, 3, 4, 6, 5],
    11: [0, 1, 5, 2, 6, 3, 7, 4, 8, 9, 10] };
// The outside wheels of the Kraz come after all inside ones; the compiled order goes from axle to axle.
const wheelOrder = (tires, trailer) => trailer === null ? tires
    : [0, 1, 2, 3, 6, 7, 10, 11, 12, 13, 14, 15, 4, 5, 8, 9].map(i => tires[i]);
const largest = Array(6).fill(0);
let compared = 0;
for (let variant = 0; variant < VARIANTS.length; variant++) {
    const [name, brake, odd, setting] = VARIANTS[variant];
    if (only && only !== name) continue;
    const [head, ...rows] = table.filter(r => r[0] === variant);
    const [, , mass, , z, nb, ns, nt, nl] = head;
    assert.equal(rows.length, 8);
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const { world } = system;
    world.setJointSolver("chrono-bb");
    chooseSolver(world, name);
    world.setMaxPenetrationRecoverySpeed(0.6);
    world.resetWheelTerrain(0, Math.fround(0.9));
    if (odd) world.setSmc();
    const car = system.addVehicleModel(name, { ...choices(name, brake, odd, z), ...setting });
    if (odd) {
        // The Gator and SetDriveType(SIMPLE) have the simple driveline without a clutch, CityBus and Kraz have no
        // LockAxleDifferential, and a 2WD driveline has no central clutch.
        const simple = name === "Gator" || setting.drive === "simple";
        if (simple) assert.throws(() => car.lockAxleDifferential(-1, true), RangeError);
        else if (!["CityBus", "Kraz"].includes(name)) car.lockAxleDifferential(-1, true);
        if (!["Sedan", "BMW_E90", "ARTcar", "Gator", "CityBus", "Cherokee", "Kraz"].includes(name) && !simple &&
            !["fwd", "rwd"].includes(setting.drive))
            car.lockCentralDifferential(true);
        // The two locked axle differentials of these wrappers turn one axle: the projected sweeps enlarge the rounding of
        // their phase recovery, as in the Rust test, which also shows that the recovery is zero in the compiled run.
        if (["G500", "U401", "UAZBUS", "UAZBUS_SAE", "LMTV"].includes(name)) {
            const [front, rear] = [2, 4].map(id => system.train.phasedPlanetaryState(id));
            assert.deepEqual(front.shafts.slice(1), rear.shafts.slice(1));
            for (const id of [2, 4]) system.train.setPhaseCorrection(id, false);
        }
    }
    const states = rows.map(r => {
        const bodiesAt = 15 + 2 * nl, shaftsAt = bodiesAt + 13 * nb, tiresAt = shaftsAt + 2 * ns;
        const group = (at, size, n) => Array.from({ length: n }, (_, i) => r.slice(at + size * i, at + size * (i + 1)));
        return {
            step: r[2], time: r[3], lastX: r[4], throttle: r[5], gear: r[6], shiftElapsed: r[7], outputTorque: r[8],
            power: r.slice(9, 13), driveshaft: r[13], drag: r[14], steering: group(15, 2, nl), bodies: group(bodiesAt, 13, nb),
            shafts: group(shaftsAt, 2, ns), tires: group(tiresAt, 8, nt), brakes: r.slice(tiresAt + 8 * nt),
        };
    });
    // The body of the port at the place of each compiled body, among bodies of one place in the same order, with the turn
    // from the compiled axes to the principal axes of the port.
    const installed = Array.from({ length: nb }, (_, i) => world.state(i));
    assert.throws(() => world.state(nb), RangeError);
    const used = [];
    const bodies = states[0].bodies.map(b => {
        const id = installed.findIndex((s, j) => !used.includes(j) &&
            Math.hypot(...s.position.map((x, k) => x - b[k])) < 1e-9);
        assert.ok(id >= 0, `${name}: no body at ${b.slice(0, 3)}`);
        used.push(id);
        return { id, turn: product(conjugate(b.slice(3, 7)), installed[id].orientation) };
    });
    // The shafts of the port: the axle shafts, the driveline, the shaft brakes and the powertrain. The compiled order has
    // the brake shafts of an axle after its axle shafts and other places of the differential boxes and group shafts.
    // The axles of a trailer come after the driveline, in the port and in the compiled order.
    const trailer = car.trailer(), axles = trailer?.firstAxle ?? car.axles;
    assert.deepEqual([axles, car.axles], name === "Kraz" ? [3, 6] : [axles, axles]);
    const behind = 2 * (car.axles - axles);
    const hub = car.brakes, torques = car.brakeTorques();
    const shaftBrakes = i => hub[i] === null && torques[i] !== null;
    const brakeCount = torques.filter((_, i) => shaftBrakes(i)).length;
    const powerCount = car.powertrain && car.simplePowertrain() === null ? 6 : 0;
    const lineCount = ns - 2 * axles - behind - brakeCount - powerCount;
    const line = LINES[lineCount].map(i => 2 * axles + i);
    let next = 2 * axles + lineCount;
    const shafts = Array.from({ length: axles }, (_, a) => [2 * a, 2 * a + 1,
        ...[2 * a, 2 * a + 1].filter(shaftBrakes).map(() => next++)]).flat();
    shafts.push(...line);
    while (next < ns) shafts.push(next++);
    const start = system.checkpoint();
    const settings = { revoluteSphericalJacobian: true };
    for (let k = 0; k < 4; k++) {
        const s = states.filter((_, i) => rows[i][1] === 1)[k], end = states.filter((_, i) => rows[i][1] === 2)[k];
        assert.equal(s.step + 20, end.step);
        system.restore(start);
        world.setCompiledQuirks(settings);
        chooseSolver(world, name);
        const setpoint = ([value, rate]) => ({ value: -value, rate: -rate, clock: s.time, lastX: s.lastX,
            updated: s.step > 0 ? -value : null });
        const simple = powerCount === 0;
        car.restartFrom({
            bodies: s.bodies.map((b, i) => ({ id: bodies[i].id, position: b.slice(0, 3),
                rotation: product(b.slice(3, 7), bodies[i].turn), velocity: b.slice(7, 10),
                angularVelocity: b.slice(10) })),
            shafts: s.shafts.map(([angle, speed], i) => ({ id: shafts[i], angle, speed })),
            tires: wheelOrder(s.tires, trailer).map(t => ({ bristles: t.slice(0, 2), lagged: { force: t.slice(2, 5), moment: t.slice(5) } })),
            brakes: s.brakes, gear: simple ? 0 : s.gear, shiftElapsed: simple ? 0 : s.shiftElapsed,
            outputTorque: simple ? 0 : s.outputTorque, throttle: simple ? 0 : s.throttle,
            steering: setpoint(s.steering[0]),
        });
        for (let i = 1; i < nl; i++) car.setSteeringSetpoint(i, setpoint(s.steering[i]));
        // The first step takes the drag of its own state.
        if (s.step > 0 && s.drag !== 0) car.setHeldLoad(0, { force: [s.drag, 0, 0] });
        const [motorSpeed, motorTorque, motorshaftSpeed, driveshaftTorque] = s.power;
        if (car.simplePowertrain() !== null)
            car.setSimplePowertrainState({ gear: s.gear, motorSpeed, motorTorque, motorshaftSpeed, driveshaftTorque });
        if (lineCount === 0) car.setDriveshaftSpeed(s.driveshaft);
        let t = s.time;
        for (let i = 0; i < 20; i++) {
            car.synchronize(inputs(t));
            car.advance(1e-3);
            t += 1e-3;
        }
        const errors = Array(6).fill(0);
        const note = (kind, error) => {
            assert.ok(Number.isFinite(error));
            errors[kind] = Math.max(errors[kind], Math.abs(error));
            compared++;
        };
        end.bodies.forEach((c, i) => {
            const b = world.state(bodies[i].id);
            const q = product(b.orientation, conjugate(bodies[i].turn));
            const sign = Math.sign(q.reduce((sum, x, j) => sum + x * c[3 + j], 0));
            b.position.forEach((x, j) => note(0, x - c[j]));
            q.forEach((x, j) => note(1, sign * x - c[3 + j]));
            b.velocity.forEach((x, j) => note(2, x - c[7 + j]));
            b.angularVelocity.forEach((x, j) => note(3, x - c[10 + j]));
        });
        end.shafts.forEach(([, speed], i) => note(4, system.train.state(shafts[i]).speed - speed));
        const state = car.state();
        note(4, state.driveshaftSpeed - end.driveshaft);
        assert.equal(car.simplePowertrain()?.gear ?? state.gear, end.gear, `${name} gear at step ${end.step}`);
        note(5, (state.outputTorque - end.outputTorque) / Math.max(1, Math.abs(end.outputTorque)));
        console.log(`${variant} ${name} window ${k}:`, errors.map(e => e.toExponential(1)).join(", "));
        const bounds = measured.find(r => r[0] === variant && r[1] === k).slice(2);
        errors.forEach((e, i) => {
            largest[i] = Math.max(largest[i], e);
            assert.ok(e <= Math.max(MARGIN * bounds[i], ROUNDING[i]), `${name} window ${k} column ${i}: ${e}`);
        });
    }
}
if (!only || only === "Kraz") {
    // The compiled Kraz starts its trailer and all wheels at rest; as documented the road train moves as one.
    for (const compiledQuirks of [false, true]) {
        const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
        const car = system.addVehicleModel("Kraz", { speed: 4, wheelSpeeds: [6, 6.5, 7, 7.5, 8, 8.5], compiledQuirks });
        const { chassis, firstBody } = car.trailer();
        assert.ok(chassis >= firstBody && car.chassis < firstBody);
        for (const id of [car.chassis, chassis, ...car.wheels]) {
            const speed = !compiledQuirks || id === car.chassis ? 4 : 0;
            assert.ok(Math.hypot(...system.world.state(id).velocity.map((x, i) => x - (i ? 0 : speed))) < 1e-12);
        }
        const speeds = Array.from({ length: 6 }, (_, i) => system.train.state(i).speed);
        assert.ok(speeds.every((v, i) => v === (compiledQuirks ? 0 : -[6, 6.5, 7, 7.5, 8, 8.5][i])));
    }
    for (const options of [{ wheelSpeeds: [6, 6, 6, 6] }, { tire: "rigid" }, { voltageRatio: 0.6 }]) {
        const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
        assert.throws(() => system.addVehicleModel("Kraz", options), RangeError);
    }
}
if (!only || only === "ARTcar")
    for (const [key, values] of [["voltageRatio", [0, -1, NaN]], ["stallTorque", [0, -1, Infinity]],
        ["rollingResistance", [-1, NaN]]])
        for (const value of values) {
            const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
            assert.throws(() => system.addVehicleModel("ARTcar", { tire: "tmeasy", [key]: value }), RangeError);
        }
console.log(`models fleet wrappers: ${compared} values, largest errors`, largest.map(e => e.toExponential(1)).join(" "));
