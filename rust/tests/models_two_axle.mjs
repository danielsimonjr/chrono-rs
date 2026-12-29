// Replay models-two-axle.csv through WebAssembly: twoAxle, genericTire, genericPowertrain and fedaHardpoints of the
// vehicle models and addTwoAxleModel of the coupled system. The native replay is models_two_axle.rs; the tolerances are
// the same.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem, createVehicleModels } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const TOLERANCE = 1e-14, FORCE = 5e-13, SPEED = 3;
const lines = (await readFile(new URL("models-two-axle.csv", import.meta.url), "utf8")).trim().split("\n").map(l => l.split(","));
const rows = (variant, kind) => lines.filter(r => r[0] === String(variant) && r[1] === kind).map(r => r.slice(2));
const mesh = await readFile(new URL("../../data/vehicle/generic/tire/generic_tire_coarse.obj", import.meta.url), "utf8");
const models = await createVehicleModels(module);

const qmul = (a, b) => [
    a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3], a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1], a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]];
const conj = q => [q[0], -q[1], -q[2], -q[3]];
const qaxis = (axis, angle) => [Math.cos(angle / 2), ...axis.map(v => v * Math.sin(angle / 2))];
const turned = (q, v) => qmul(qmul(q, [0, ...v]), conj(q)).slice(1);
const norm = v => Math.hypot(...v);
const position = [1.5, -0.7, 0.9];
const rotation = qmul(qmul(qaxis([0, 0, 1], 0.4), qaxis([0, 1, 0], -0.05)), qaxis([1, 0, 0], 0.03));

const worst = {};
function check(kind, context, ours, expected, unit = 1, tolerance = TOLERANCE) {
    assert.equal(ours.length, expected.length, context);
    ours.forEach((x, i) => {
        const error = Math.abs(x - expected[i]) / Math.max(unit, Math.abs(expected[i]));
        assert.ok(error <= tolerance, `${context} column ${i}: ${x} against ${expected[i]}`);
        worst[kind] = Math.max(worst[kind] ?? 0, error);
    });
}

// The options for the values of SuspensionTypeWV, by the code that the compiled reference wrote.
const SUSPENSIONS = { 1: "doubleWishbone", 2: "doubleWishboneReduced", 3: "hendricksonPrimaxx", 6: "macPhersonStrut",
    7: "multiLink", 8: "rigidPinned", 9: "rigidSuspension", 11: "solidAxle" };
const BRAKES = ["shafts", "simple"];
function choice(variant) {
    const o = rows(variant, "O")[0].map(Number);
    if (o[0] === 0) return ["FEDA_Vehicle", { brake: BRAKES[o[1]], rideHeight: o[2], damperMode: o[3], compiledQuirks: true,
        ...(o[4] === -9 ? {} : { setRideHeight: o[4] }) }];
    return ["Generic_Vehicle", { front: SUSPENSIONS[o[1]], rear: SUSPENSIONS[o[2]], steering: { 0: "pitmanArm", 2: "rackPinion" }[o[3]],
        drive: { 0: "fwd", 1: "rwd", 2: "awd", 5: "simple" }[o[4]], brake: BRAKES[o[5]], tierodBodies: o[6] === 1, antirollBar: o[7] === 1, compiledQuirks: true }];
}
const start = { position, rotation, speed: SPEED };
async function install(variant, more = {}) {
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const [model, options] = choice(variant);
    const spin = variant < 3 ? [5, 6, 7, 8] : [0, 0, 0, 0];
    return { system, world: system.world, car: system.addTwoAxleModel(model, { ...options, ...start, spin, ...more }) };
}

const massOf = (world, id) => {
    const speed = [...world.state(id).velocity];
    world.setVelocity(id, [1, 0, 0]);
    const kg = world.linearMomentum(id)[0];
    world.setVelocity(id, speed);
    return kg;
};
const counts = { B: 0, D: 0, S: 0, F: 0, V: 0 };
for (let variant = 0; variant < 12; variant++) {
    const name = `variant ${variant}`;
    const { manifest, parts } = models.twoAxle(...choice(variant));
    const m = JSON.parse(manifest);
    const classes = [m.Chassis["Input File"], m["Steering Subsystems"][0]["Input File"], m.Driveline["Input File"],
        ...m.Axles.flatMap(a => [...["Suspension", "Left Wheel", "Right Wheel", "Left Brake", "Right Brake"]
            .map(k => a[`${k} Input File`]), a["Antirollbar Input File"] ?? "none"])];
    assert.deepEqual(classes, rows(variant, "K")[0]);
    for (const c of classes.filter(c => c !== "none")) assert.equal(JSON.parse(parts[c]).Name, c);

    const { system, world, car } = await install(variant);
    const count = rows(variant, "B").length;
    assert.throws(() => world.state(count), RangeError);
    const link = turned(conj(rotation), world.state(car.steeringLink).position.map((x, i) => x - position[i]));
    check("limits", name, [car.axleCount, car.wheelbase, car.minTurningRadius, car.maxSteeringAngle,
        ...m["Steering Subsystems"][0].Location, ...link, ...car.driven], rows(variant, "Q")[0].map(Number));
    check("bodies", name, [...world.state(car.chassis).velocity], rows(variant, "C")[0].map(Number));
    // The port installs the parts in another order: each C++ body is the nearest one with its mass that is left.
    const left = Array.from({ length: count }, (_, id) => {
        const s = world.state(id), { inertia: j } = world.inertiaTensors(id);
        const axes = [[1, 0, 0], [0, 1, 0], [0, 0, 1]].map(v => turned(s.orientation, v));
        const at = (r, c) => axes.reduce((sum, u, a) => sum + axes.reduce((t, w, b) => t + u[r] * j[a][b] * w[c], 0), 0);
        return [massOf(world, id), ...s.position, at(0, 0), at(1, 1), at(2, 2), at(0, 1), at(0, 2), at(1, 2), ...s.angularVelocity, ...s.velocity];
    });
    for (const [i, row] of rows(variant, "B").map(r => r.map(Number)).entries()) {
        const distance = b => norm(b.slice(1, 4).map((x, k) => x - row[k + 1])) + Math.abs(b[0] - row[0]);
        const nearest = left.reduce((best, b, k) => (distance(b) < distance(left[best]) ? k : best), 0);
        check("bodies", `${name} body ${i}`, left.splice(nearest, 1)[0], row);
        counts.B++;
    }
    const shafts = Array.from({ length: rows(variant, "D").length }, (_, id) => system.train.shaftMotion(id));
    assert.throws(() => system.train.shaftMotion(shafts.length), RangeError);
    for (const [i, row] of rows(variant, "D").map(r => r.map(Number)).entries()) {
        const distance = d => Math.abs(d.inertia - row[0]) + Math.abs(d.speed - row[1]);
        const nearest = shafts.reduce((best, d, k) => (distance(d) < distance(shafts[best]) ? k : best), 0);
        const [d] = shafts.splice(nearest, 1);
        check("shafts", `${name} shaft ${i}`, [d.inertia, d.speed], row);
        counts.D++;
    }
    for (const [axle, side, x, y, z, omega, torque] of rows(variant, "W").map(r => r.map(Number))) {
        const s = world.state(car.spindles[2 * axle + side]);
        // GetSpindleOmega is the speed of the axle shaft, which turns against the wheel.
        const speed = -turned(conj(s.orientation), s.angularVelocity)[1];
        const brake = JSON.parse(parts[m.Axles[axle][`${["Left", "Right"][side]} Brake Input File`]]);
        check("bodies", `${name} wheel ${axle} ${side}`, [...s.position, speed, brake["Maximum Torque"]], [x, y, z, omega, torque]);
    }

    // The displacement of the generator: the chassis body rolled by 0.02 rad at 0.3 rad/s, the others at rest.
    for (let id = 0; id < count; id++) world.setVelocity(id, [0, 0, 0]);
    world.setOrientation(car.chassis, qmul(qaxis([1, 0, 0], 0.02), world.state(car.chassis).orientation));
    world.setAngularVelocity(car.chassis, [0.3, 0, 0]);
    const log = car.debugLog();
    for (const row of rows(variant, "S").map(r => r.map(Number))) {
        const s = car.suspension(row[0], row[1]);
        check("lengths", name, [s.springLength, s.springDeformation, s.shockLength, s.shockVelocity], [2, 3, 5, 6].map(i => row[i]));
        check("forces", name, [s.springForce, s.shockForce], [row[4], row[7]], 1e3, FORCE);
        counts.S++;
    }
    const printed = rows(variant, "F");
    if (variant >= 3) assert.equal(log.forces.length, printed.length);
    for (const [i, [axle, side, element, length, force]] of printed.entries()) {
        const f = log.forces[i];
        assert.deepEqual([f.axle, f.side, f.name], [Number(axle), Number(side), element]);
        check("lengths", name, [f.length], [Number(length)]);
        check("forces", name, [f.force], [Number(force)], 1e3, FORCE);
        counts.F++;
    }
    for (const [section, joint, ...text] of rows(variant, "V")) {
        const c = text.map(Number), s = Number(section);
        const at = s === 4 ? [null, null] : [Math.floor(s / 2), s % 2];
        const v = log.constraints.find(x => x.name === joint && x.axle === at[0] && x.side === at[1]);
        const context = `${name} section ${section} ${joint}`;
        assert.ok(v, context);
        const kind = joint.split(/[ -]/).at(-1).toLowerCase();
        const e = {
            revolute: () => [norm(c.slice(0, 3)), norm(c.slice(3))],
            spherical: () => (c.length === 2 ? c.map(Math.abs) : [norm(c), 0]),
            universal: () => [norm(c.slice(0, 3)), Math.abs(c[3])],
            distance: () => [Math.abs(c[0]), 0], plane: () => [Math.abs(c[0]), 0], actuator: () => [Math.abs(c[0]), 0],
            cylindrical: () => [norm(c.slice(0, 2)), norm(c.slice(2))], prismatic: () => [norm(c.slice(0, 2)), norm(c.slice(2))],
        }[kind]();
        check("violations", context, [v.position], [e[0]], 1, FORCE);
        check("violations", context, [v.rotation], [e[1]], 1, FORCE);
        counts.V++;
    }
    assert.throws(() => car.suspension(2, 0), RangeError);
}
for (const [kind, count] of Object.entries(counts)) assert.equal(count, lines.filter(r => r[1] === kind).length, kind);

for (let variant = 0; variant < 3; variant++) {
    const points = models.fedaHardpoints().flatMap((axle, i) => axle.map(p => [String(i), p[0], ...p.slice(1)]));
    assert.deepEqual(points, rows(variant, "H").map(([axle, name, ...p]) => [axle, name, ...p.map(Number)]));
}

const TYPES = ["rigid", "rigidMesh", "fiala", "ancf", "ancfLumped", "reissner", "pac02", "pac89", "tmeasy", "pac02", "tmsimple"];
for (const [code, name, ...values] of rows(12, "T")) {
    const type = TYPES[code], tire = models.genericTire(type);
    assert.equal(tire.class, name);
    const { world, car } = await install(3);
    const options = type === "rigidMesh" ? { mesh } : {};
    if (type === "rigidMesh") {
        assert.throws(() => car.fitTires(type), RangeError);
        assert.throws(() => car.fitTires(type, { mesh: "v 0 0 0" }), RangeError);
    } else {
        assert.throws(() => car.fitTires(type, { mesh }), RangeError);
    }
    assert.equal(world.tireTemplate(car.wheels[0]), null);
    car.fitTires(type, options);
    for (const id of car.wheels) assert.equal(world.tireTemplate(id), JSON.parse(tire.json).Template);
    // The contact cylinder of a rigid tire turns the reference frame, whose axes inertiaTensors takes.
    const spindle = car.spindles[0], { inertia: j } = world.inertiaTensors(spindle);
    const toReference = qmul(conj(world.referenceFrame(spindle).orientation), world.state(spindle).orientation);
    const moments = [[1, 0, 0], [0, 1, 0], [0, 0, 1]].map(v => turned(toReference, v))
        .map(u => u.reduce((sum, a, r) => sum + a * u.reduce((t, b, c) => t + j[r][c] * b, 0), 0));
    check("tires", type, [massOf(world, spindle), ...moments], values.map(Number));
    assert.throws(() => car.fitTires(type, options), RangeError);
    check("tires", type, [massOf(world, spindle)], [Number(values[0])]);
}
const ENGINES = ["shafts", "simpleMap", "simple"];
const TRANSMISSIONS = ["automaticShafts", "automaticSimpleMap", "automaticSimpleCvt", "manualShafts"];
let powered = 0;
for (const [e, t, ...classes] of rows(12, "P")) {
    const p = models.genericPowertrain(ENGINES[e], TRANSMISSIONS[t]);
    assert.deepEqual(p.classes, classes.slice(0, 2));
    const { manifest, parts } = models.twoAxle(...choice(3));
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const add = () => system.addSyncedWheeledVehicle(manifest, parts, { engine: p.engine, transmission: p.transmission });
    const car = add();
    assert.ok(car.powertrain);
    const first = rows(3, "D").length;
    const inertia = classes.slice(2).map(Number);
    check("powertrain", p.classes.join("/"), inertia.map((_, i) => system.train.shaftMotion(first + i).inertia), inertia);
    assert.throws(() => system.train.shaftMotion(first + inertia.length), RangeError);
    assert.equal(car.state().gear, 1);
    assert.equal(car.state().outputTorque, 0);
    system.train.setShaftMotion(car.driveshaft, { speed: 12 });
    car.synchronize({ throttle: 0.5 });
    if (ENGINES[e] === "shafts" && p.classes[1].endsWith("SimpleMap")) {
        assert.equal(system.train.shaftMotion(first).speed, 0);
        car.synchronize({ throttle: 0.5 });
        assert.equal(system.train.shaftMotion(first).speed, 12 / 0.1708);
        assert.equal(car.state().outputTorque, 0);
    } else if (ENGINES[e] !== "shafts" && !p.classes[1].endsWith("SimpleMap")) {
        assert.equal(system.train.shaftMotion(first + 1).speed, 12);
        assert.equal(system.train.shaftMotion(first).torque, 0);
        car.synchronize({ throttle: 0.5 });
        check("powertrain", ENGINES[e], [system.train.shaftMotion(first).torque],
            [ENGINES[e] === "simple" ? 165 : 208.41666666666666]);
    }
    if ((ENGINES[e] === "shafts") === p.classes[1].endsWith("SimpleMap")) {
        const bench = await createShaftCoupledSystem(module, [0, 0, 0]);
        const rolling = bench.addSyncedWheeledVehicle(manifest, parts, { engine: p.engine, transmission: p.transmission });
        bench.world.setFixed(rolling.chassis, true);
        rolling.setPowertrainLag(true);
        const samples = rows(12, "L").filter(([engine, transmission]) => engine === e && transmission === t);
        assert.equal(samples.length, 6);
        for (const [i, [, , step, ...expected]] of samples.entries()) {
            assert.equal(Number(step), i + 1);
            bench.train.setShaftMotion(rolling.driveshaft, { speed: 12 });
            rolling.synchronize({ throttle: 0.5 });
            rolling.advance(0.001);
            const motor = bench.train.shaftMotion(first);
            check("rolling", p.classes.join("/"), [motor.torque, motor.speed, rolling.state().outputTorque], expected.map(Number));
        }
    }
    powered++;
}
assert.equal(powered, 12);

// Without the quirks every part starts with the velocity of the chassis.
for (const variant of [0, 3]) {
    const { world, car } = await install(variant, { compiledQuirks: false });
    const velocity = world.state(car.chassis).velocity;
    assert.ok(Math.abs(norm(velocity) - SPEED) < 1e-14);
    for (let id = 0; id < rows(variant, "B").length; id++)
        assert.ok(norm(world.state(id).velocity.map((x, k) => x - velocity[k])) < 1e-14);
}

// The universal joints of the multi-link start closed, and open with the rounded axes of the compiled class.
for (const compiledQuirks of [false, true]) {
    const options = { front: "multiLink", rear: "multiLink", steering: "rackPinion", drive: "awd", brake: "simple", compiledQuirks };
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const open = system.addTwoAxleModel("Generic_Vehicle", options).debugLog().constraints
        .filter(c => c.name.endsWith("-Chassis universal")).map(c => c.rotation);
    assert.equal(open.length, 8);
    assert.ok(compiledQuirks ? Math.max(...open) > 1e-5 : Math.max(...open) < 1e-15, String(open));
}

const generic = choice(3)[1];
const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
for (const [model, options] of [["FEDA", {}], ["FEDA_Vehicle", { damperMode: 0 }], ["FEDA_Vehicle", { damperMode: 2.5 }],
    ["FEDA_Vehicle", { rideHeight: NaN }], ["FEDA_Vehicle", { brake: "none" }], ["FEDA_Vehicle", { fixed: 1 }],
    ["FEDA_Vehicle", { front: "solidAxle" }], ["Generic_Vehicle", {}], ["Generic_Vehicle", { ...generic, front: "rigidPinned" }],
    ["Generic_Vehicle", { ...generic, front: "rigidSuspension" }], ["Generic_Vehicle", { ...generic, steering: "rotaryArm" }],
    ["Generic_Vehicle", { ...generic, drive: "awd8" }], ["Generic_Vehicle", { ...generic, tierodBodies: 1 }]]) {
    assert.throws(() => models.twoAxle(model, options), RangeError, `${model} ${JSON.stringify(options)}`);
    assert.throws(() => system.addTwoAxleModel(model, options), RangeError);
}
for (const bad of [{ speed: NaN }, { speed: 1e300 }, { position: [NaN, 0, 0] }, { spin: [0, 0, 1e300, 0] }, { spin: [0] },
    { fixed: true, speed: 1 }])
    assert.throws(() => system.addTwoAxleModel("Generic_Vehicle", { ...generic, ...bad }), RangeError, JSON.stringify(bad));
assert.throws(() => system.world.state(0), RangeError);
assert.throws(() => models.genericTire("fea"), RangeError);
assert.throws(() => models.genericPowertrain("electric", "manualShafts"), RangeError);
assert.deepEqual(models.fedaHardpoints({ damperMode: 1 }), models.fedaHardpoints());
// Compare both complete spring and damper descriptions to direct construction.
for (const damperMode of [1, 2, 3]) {
    for (const setRideHeight of [-4, 0, 1, 2, 9]) {
        for (const compiledQuirks of [false, true]) {
            const rideHeight = compiledQuirks ? 1 : Math.min(2, Math.max(0, setRideHeight));
            const direct = models.twoAxle("FEDA_Vehicle", { rideHeight, damperMode });
            const configured = models.twoAxle("FEDA_Vehicle", { rideHeight: 1, setRideHeight, damperMode, compiledQuirks });
            for (const axle of ["FEDA_DoubleWishboneFront", "FEDA_DoubleWishboneRear"]) {
                assert.equal(configured.parts[axle], direct.parts[axle]);
            }
        }
    }
}
// The largest number of vehicles in one world.
for (let i = 0; i < 64; i++) system.addTwoAxleModel("Generic_Vehicle", { ...generic, position: [10 * i, 0, 1], fixed: i === 0 });
assert.throws(() => system.addTwoAxleModel("Generic_Vehicle", generic), RangeError);
// Raw exports: a vehicle belongs to its world, and the memory of the largest input.
const raw = (await WebAssembly.instantiate(module, {})).exports;
const pose = [0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0], codes = [1, 2, 3, 2, 2, 1, 1, 0, 0];
raw.reset(0, 0, -9.81);
// Codes outside the lists change nothing: the last code of the FEDA has no meaning and is 0.
for (const bad of [[0, 1, 1, 0, 0, 2, 0, 0, 7], [0, 1, 1, 0, 0, 2, 2, 0, 0], [0, -1, 1, 0, 0, 2, 0, 0, 0], [1, 2, 3, 2, 2, 1, 1, 0, 4],
    [1, 8, 3, 2, 2, 1, 1, 0, 0], [2, ...codes.slice(1)]]) {
    assert.equal(raw.model_car_files(...bad), -1, String(bad));
    assert.equal(raw.model_car_add(...bad, ...pose), 0, String(bad));
    assert.ok(raw.system_counts() > 0);
    assert.equal(new Float64Array(raw.memory.buffer, raw.output_buffer(), 1)[0], 0);
}
assert.ok(raw.model_car_files(0, 1, 1, 0, 0, 2, 0, 0, 0) > 0);
// The mesh text of a rigid tire: the largest one is read, one byte more is refused and changes nothing.
const fill = (text, size) => {
    const pointer = raw.input_buffer(size);
    assert.ok(pointer > 0);
    const view = new Uint8Array(raw.memory.buffer, pointer, size).fill(10);
    view.set(new TextEncoder().encode(text));
};
const obj = await readFile(new URL("../../data/vehicle/generic/tire/generic_tire_coarse.obj", import.meta.url), "utf8");
assert.ok(raw.model_car_add(...codes, ...pose) > 0);
for (const size of [2 ** 20 + 1, 2 ** 26]) {
    fill(obj, size);
    assert.equal(raw.model_car_fit_tires(0, 1), 0, `${size}`);
}
fill(obj, 2 ** 20);
assert.equal(raw.model_car_fit_tires(0, 1), 1);
assert.equal(raw.model_car_fit_tires(0, 1), 0);
raw.reset(0, 0, -9.81);
for (let i = 0; i < 64; i++) assert.ok(raw.model_car_add(...codes, ...pose) > 0);
assert.equal(raw.model_car_add(...codes, ...pose), 0);
assert.equal(raw.model_car_suspension(63, 1, 1), 6);
assert.equal(raw.model_car_suspension(64, 1, 1), 0);
assert.equal(raw.model_car_fit_tires(0, 10), 0);
assert.ok(raw.model_car_log(63) > 0);
const bytes = raw.memory.buffer.byteLength;
assert.ok(bytes < 96 * 2 ** 20, `${bytes} bytes`);
raw.reset(0, 0, -9.81);
assert.equal(raw.model_car_suspension(0, 0, 0), 0);
assert.equal(raw.model_car_log(0), -1);
assert.equal(raw.model_car_fit_tires(0, 3), 0);
console.log(`${JSON.stringify(counts)}, largest errors ${Object.entries(worst).map(([k, v]) => `${k} ${v.toExponential(1)}`).join(", ")}, ${bytes} bytes`);

// FEDA_Vehicle reports each independent FEDA_ShockODE state with either initialization.
for (const compiledQuirks of [false, true]) {
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const car = system.addTwoAxleModel("FEDA_Vehicle", { damperMode: 1, compiledQuirks, speed: 3, spin: [5, 6, 7, 8] });
    for (let i = 0; i < 4; ++i) {
        // Each shock precedes the spring of its corner in DoubleSpec::install.
        assert.deepEqual(system.world.springStates(2 * i), [0, 0]);
        system.world.setSpringStates(2 * i, [0.1, 100 + i]);
    }
    for (let i = 0; i < 4; ++i)
        assert.equal(car.suspension(Math.floor(i / 2), i % 2).shockForce, -100 - i);
}
