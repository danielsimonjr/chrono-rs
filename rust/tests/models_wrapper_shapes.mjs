// The shapes of the wrapper classes of chrono_models/vehicle through Wasm (addVehicleModel(...).visualShapes,
// vehicleModelContact, chassisContact and vehicleModelFiles) against the compiled classes: the files, checks and
// tolerances of rust/tests/models_wrapper_shapes.rs (generator src/tests/rust/models-wrapper-shapes.sh, whose header
// gives the formats). Links are compared by kind, coil and, on a spring-damper, their end points.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem, createVehicleModels } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const lines = async name => (await readFile(new URL(name, import.meta.url), "utf8")).trim().split("\n")
    .map(line => line.split(","));
const table = new Map();
for (const [kind, name, ...row] of await lines("models-wrapper-shapes.csv")) {
    const key = `${kind},${name}`;
    if (!table.has(key)) table.set(key, []);
    table.get(key).push(row);
}
const rows = (kind, name) => table.get(`${kind},${name}`) ?? [];
const models = await createVehicleModels(module);

// Positions, lengths (m) and quaternion components of the visual shapes; the largest measured difference is 5.4e-15.
const TOLERANCE = 2e-14;
// Frames, lengths (m) and, relative above 1, sums over the points of the contact shapes; largest difference 0.
const CONTACT = 0;
// Masses, inertias, frames and sums of the spindles, relative above 1; largest difference 6.4e-16.
const RIGID = 4e-15;
const MODELS = ["HMMWV_Full", "HMMWV_Reduced", "Sedan", "BMW_E90", "ARTcar", "G500", "Gator", "CityBus", "Cherokee",
    "U401", "UAZBUS", "UAZBUS_SAE", "Duro", "LMTV", "MTV", "MTV walking beam", "mrole_Reduced", "mrole_Full", "MAN_5t", "MAN_7t",
    "MAN_10t", "Kraz"];
// The wrapper of a name of MODELS.
const wrapper = name => name.replace(" walking beam", "");
const CLASSES = ["FEDA_Chassis", "Generic_Chassis", "Kraz_tractor_Chassis", "Kraz_trailer_Chassis"];
const PARTS = ["chassis", "suspension", "steering", "wheel", "tire", "chassisRear", "antirollBar", "subchassis",
    "trailerSuspension", "trailerWheel", "trailerTire"];
const TYPES = ["none", "primitives", "mesh", "collision"];
const COLLISION = ["none", "primitives", "hulls", "mesh"];

const base = name => {
    const yaw = name === "Sedan" || name === "Gator" ? 0 : 0.15;
    return { compiledQuirks: true, ...(name.endsWith("walking beam") && { walkingBeam: true }), tire: "tmeasy", position: [1, 2, 0.65], rotation: [Math.cos(yaw), 0, 0, Math.sin(yaw)] };
};
const texts = new Map();
const text = async path => {
    if (!texts.has(path)) texts.set(path, await readFile(new URL(`../../data/vehicle/${path}`, import.meta.url), "utf8"));
    return texts.get(path);
};
// The options with the files that they need.
const withFiles = async (name, options) => {
    const files = {};
    for (const path of models.vehicleModelFiles(wrapper(name), options)) files[path] = await text(path);
    return { ...options, files };
};

const gap = (a, b) => Math.max(...a.map((v, i) => Math.abs(v - b[i])));
const conjugate = ([w, x, y, z]) => [w, -x, -y, -z];
const times = ([w, x, y, z], [a, b, c, d]) => [w * a - x * b - y * c - z * d, w * b + x * a + y * d - z * c,
    w * c - x * d + y * a + z * b, w * d + x * c - y * b + z * a];
const rotate = (q, v) => times(times(q, [0, ...v]), conjugate(q)).slice(1);
const turn = (a, b) => Math.min(gap(a, b), gap(a, b.map(v => -v)));
// The Z axis of a quaternion.
const axis = q => rotate(q, [0, 0, 1]);

// The name that the compiled class gives the mesh of a file.
const meshName = file => {
    const stem = file.split("/").at(-1).replace(/\.[^.]*$/, "");
    return { wheel_L: "wheel_L_POV_geom", wheel_R: "wheel_R_POV_geom" }[stem] ?? stem;
};
const flat = s => {
    const [kind, sizes] = { cylinder: () => [0, [s.radius, s.height, 0]], box: () => [1, s.size],
        mesh: () => [2, [0, 0, 0]], sphere: () => [3, [s.radius, 0, 0]] }[s.type]();
    return { body: s.body, kind, position: s.position, rotation: s.rotation, sizes, mesh: s.file ? meshName(s.file) : "" };
};
// The largest difference of two shapes, as in the Rust test: a cylinder along body Y, or on a body with other axes
// than the compiled one, may turn about its own axis.
const distance = (a, b, aligned) => {
    if (a.body !== b.body || a.kind !== b.kind || a.mesh !== b.mesh) return Infinity;
    const e = Math.max(gap(a.position, b.position), gap(a.sizes, b.sizes));
    const [own, z] = [axis(b.rotation), axis(a.rotation)];
    if (a.kind === 0 && !aligned) return Math.max(e, gap(own, z) * b.sizes[1]);
    if (a.kind === 0 && Math.hypot(own[0], own[2]) < 1e-12) return Math.max(e, gap(own, z));
    return Math.max(e, turn(a.rotation, b.rotation));
};
// Match each row with the nearest entry left; the largest distance. `rest` entries stay without a row.
const pair = (expected, list, measure, label, rest = 0) => {
    let worst = 0;
    const left = [...list];
    for (const [i, row] of expected.entries()) {
        const gaps = left.map(x => measure(row, x)), e = Math.min(...gaps);
        assert.ok(e <= TOLERANCE, `${label} row ${i}: ${e}`);
        worst = Math.max(worst, e);
        left.splice(gaps.indexOf(e), 1);
    }
    assert.equal(left.length, rest, label);
    return worst;
};

const worst = { visual: 0, contact: 0, rigid: 0 };
const count = [0, 0, 0];
for (const name of MODELS) {
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const car = system.addVehicleModel(wrapper(name), base(name));
    const left = rows(0, name).map((_, id) => id);
    // The body at the place and with the mass of the compiled one, and the turn from its axes to the compiled ones.
    const ids = rows(0, name).map(row => {
        const r = row.map(Number);
        const found = left.findIndex(id => gap(system.world.state(id).position, r.slice(1, 4)) < 1e-9
            && Math.abs(system.world.contactable(id).contactableMass() - r[8]) < 1e-9 * r[8]);
        assert.ok(found >= 0, `${name}: no body ${r[0]}`);
        const [id] = left.splice(found, 1);
        return { id, turn: times(conjugate(r.slice(4, 8)), system.world.state(id).orientation) };
    });
    const always = Number(rows(1, name).find(r => r[0] === "6")[2]);
    for (const total of rows(1, name)) {
        const [part, type, bodies, links] = total.map(Number);
        const label = `${name} ${PARTS[part]} ${TYPES[type]}`;
        const shapes = car.visualShapes(part === 6 ? {} : { [PARTS[part]]: TYPES[type] });
        const own = shapes.bodies.filter(s => s.part === PARTS[part]).map(flat);
        assert.equal(shapes.bodies.length, own.length + (part === 6 ? 0 : always), label);
        assert.deepEqual([own.length, shapes.links.length], [bodies, links], label);
        assert.ok(shapes.links.every(s => s.part === PARTS[part]), label);
        const turned = body => ids.find(b => b.id === body).turn;
        if (part !== 0 && part !== 5) for (const s of own) {
            const q = turned(s.body);
            [s.position, s.rotation] = [rotate(q, s.position), times(q, s.rotation)];
        }
        const of = r => r[0] === total[0] && r[1] === total[5];
        const expected = rows(2, name).filter(of).map(r => {
            const v = r.map(Number), mesh = v[3] === 2;
            return { body: ids[v[2]].id, kind: v[3], position: v.slice(4, 7), rotation: v.slice(7, 11),
                sizes: mesh ? [0, 0, 0] : v.slice(11, 14), mesh: mesh ? r[11] : "" };
        });
        const measure = (row, s) => distance(row, s, Math.abs(Math.abs(turned(s.body)[0]) - 1) < 1e-14);
        worst.visual = Math.max(worst.visual, pair(expected, own, measure, label));
        const lengths = (link, r) => {
            const coil = link.coil ? [1, link.coil.radius, link.coil.resolution, link.coil.turns] : [0, 0, 0, 0];
            if (gap(coil, r.slice(2, 6)) !== 0) return Infinity;
            const [a, b] = system.world.springGeometry(link.id).points, [c, d] = [r.slice(6, 9), r.slice(9, 12)];
            return Math.min(Math.max(gap(a, c), gap(b, d)), Math.max(gap(a, d), gap(b, c)));
        };
        const segments = rows(3, name).filter(of).map(r => r.map(Number));
        // A rod has no query of its end points here (the Rust test compares them): its segment has to be there.
        const springs = shapes.links.filter(link => link.type === "tsda");
        worst.visual = Math.max(worst.visual,
            pair(springs, segments, lengths, label, segments.length - springs.length));
        count[0] += expected.length;
        count[1] += segments.length;
        count[2] += 1;
    }
    for (const types of [{ chassis: "box" }, { wheels: "mesh" }, { antirollBar: "mesh" }, { tire: 2 }, null, "mesh"])
        assert.throws(() => car.visualShapes(types), RangeError, JSON.stringify(types));
}
assert.deepEqual(count, [2673, 816, 498]);

// The contact shapes of the chassis (kinds 4 and 5).
const sums = shape => {
    const at = [0, 0, 0];
    shape.points.forEach((p, i) => p.forEach((x, k) => { at[k] += (i + 1) * x; }));
    return at;
};
const MATERIAL = ["friction", "restitution", "youngModulus", "poissonRatio", "kn", "gn", "kt", "gt"];
let whole = 0;
const contact = (model, expected, label) => {
    assert.equal(model.shapes.length, expected.length, label);
    const close = (a, b, what) => {
        const e = Math.max(...a.map((x, i) => Math.abs(x - b[i]) / Math.max(1, Math.abs(b[i]))));
        assert.ok(e <= CONTACT, `${label} ${what}: ${a} against ${b}`);
        worst.contact = Math.max(worst.contact, e);
    };
    for (const [i, s] of model.shapes.entries()) {
        const r = expected[i].map(Number).slice(2);
        assert.equal(["box", "hull", "mesh"].indexOf(s.type), r[0], label);
        close(s.position, r.slice(1, 4), "position");
        close([turn(s.rotation, r.slice(4, 8))], [0], "rotation");
        close(s.size, r.slice(8, 11), "lengths");
        assert.deepEqual(MATERIAL.map(k => s.material[k] ?? -1), r.slice(11, 19), label);
        assert.equal(s.points.length, r[19], label);
        // The compiled meshes keep the triangles without area, which the port drops; the Rust test finds each of them.
        assert.ok(s.triangles.length <= r[20] && s.triangles.length >= 0.97 * r[20], label);
        if (s.type === "mesh" && s.triangles.length === r[20]) {
            assert.equal(s.triangles.flat().reduce((sum, k, j) => sum + (j + 1) * k, 0), r[25], label);
            whole++;
        }
        assert.equal(s.sweepRadius, r[21], label);
        close(sums(s), r.slice(22, 25), "points");
    }
};
let shapes = 0;
for (const name of MODELS) for (const [kind, chassisCollision] of COLLISION.entries()) {
    const contactMethod = kind % 2 ? "smc" : "nsc";
    const options = await withFiles(name, { ...base(name), chassisCollision, contactMethod });
    const own = models.vehicleModelContact(wrapper(name), options);
    assert.equal(own.contactMethod, contactMethod);
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    if (contactMethod === "smc") system.world.setSmc();
    const car = system.addVehicleModel(wrapper(name), options);
    const visual = car.visualShapes({ chassis: "collision", chassisRear: "collision" });
    const totals = rows(4, name).filter(r => r[0] === String(kind)).map(r => r.map(Number));
    assert.equal(own.chassis.length, totals.length, name);
    for (const [i, model] of own.chassis.entries()) {
        const label = `${name} ${chassisCollision} chassis ${i}`;
        assert.deepEqual(model ? [model.shapes.length, 1, model.family, model.familyGroup, model.familyMask] :
            [0, 0, -1, 0, 0], totals[i].slice(2, 7), label);
        const shown = visual.bodies.filter(s => s.part === ["chassis", "chassisRear"][i]);
        assert.equal(shown.length, totals[i][7], label);
        if (!model) continue;
        const list = rows(5, name).filter(r => r[0] === String(kind) && r[1] === String(i));
        contact(model, list, label);
        shapes += list.length;
    }
}
for (const name of CLASSES) for (const [kind, collision] of COLLISION.entries()) {
    const list = rows(5, name).filter(r => r[0] === String(kind));
    const files = {};
    if (collision === "hulls" || collision === "mesh") {
        const path = { FEDA_Chassis: "feda/meshes/feda_chassis_col.obj",
            Kraz_tractor_Chassis: "longhaul/meshes/SemiTractorCab_col.obj",
            MTV_ChassisRear: "mtv/meshes/m1083_rear.obj" }[name];
        if (path) files[path] = await text(path);
    }
    const model = models.chassisContact(name, collision, { contactMethod: "smc", compiledQuirks: true, files });
    assert.equal(model !== null, list.length > 0, `${name} ${collision}`);
    if (model) contact(model, list, `${name} ${collision}`);
    shapes += list.length;
}
assert.equal(shapes, 117);
assert.ok(whole > 0);

// The documented type "none" has no contact shapes; "collision" shows the hulls, or the mesh file without shapes.
for (const name of ["Duro", "mrole_Full", "HMMWV_Full"])
    assert.deepEqual(new Set(models.vehicleModelContact(name).chassis), new Set([null]), name);
assert.equal(models.chassisContact("Kraz_trailer_Chassis", "none"), null);
for (const [chassisCollision, mesh] of [["hulls", "hmmwv_chassis_col"], ["none", "hmmwv_chassis"]]) {
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const car = system.addVehicleModel("HMMWV_Full", await withFiles("HMMWV_Full", { tire: "tmeasy", chassisCollision }));
    assert.deepEqual(car.visualShapes({ chassis: "collision" }).bodies.map(s => meshName(s.file)), [mesh]);
}
// The rims have the wheel family 2 and pass through it; the compiled ones have the family 0.
for (const [compiledQuirks, family, collides] of [[true, 0, true], [false, 2, false]])
    for (const rim of models.vehicleModelContact("HMMWV_Full", { tire: "tmeasy", compiledQuirks }).spindles.flat())
        assert.deepEqual([rim.family, (rim.familyMask & 1 << 2) !== 0], [family, collides]);

// The spindles (models-wrapper-rigid.csv).
const spindles = new Map();
for (const [name, ...row] of await lines("models-wrapper-rigid.csv")) {
    const r = row.map(Number), key = [name, ...r.slice(0, 3)].join();
    if (!spindles.has(key)) spindles.set(key, []);
    spindles.get(key).push(r.slice(3));
}
const close = (a, b, label) => {
    const e = Math.max(...a.map((x, i) => Math.abs(x - b[i]) / Math.max(1, Math.abs(b[i]))));
    assert.ok(e <= RIGID, `${label}: ${a} against ${b}`);
    worst.rigid = Math.max(worst.rigid, e);
};
let wheels = 0;
for (const name of MODELS) for (const [kind, tire] of ["rigid", "rigidMesh", "tmeasy"].entries()) {
    if (name === "BMW_E90" || name === "Sedan" && kind === 1 || name === "Kraz" && kind < 2) continue;
    const options = await withFiles(name, { ...base(name), tire });
    const own = models.vehicleModelContact(wrapper(name), options).spindles;
    const { world, ...system } = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    // Two contact shapes on one body are not in the world of the port.
    const twins = name === "CityBus" && kind < 2;
    if (twins) assert.throws(() => system.addVehicleModel(wrapper(name), options), RangeError);
    const car = twins ? null : system.addVehicleModel(wrapper(name), options);
    for (const [axle, sides] of own.entries()) for (const [side, model] of sides.entries()) {
        const label = `${name} ${tire} axle ${axle} side ${side}`;
        const list = spindles.get([name, kind, axle, side].join());
        assert.equal(model !== null, list !== undefined, label);
        if (!model) continue;
        assert.equal(model.shapes.length, list.length, label);
        for (const [i, s] of model.shapes.entries()) {
            const r = list[i];
            wheels++;
            assert.deepEqual([list.length, ["cylinder", "mesh"].indexOf(s.type)], [r[8], r[9]], label);
            if (s.type === "cylinder") {
                close([...s.size.slice(0, 2), ...s.position, turn(s.rotation, r.slice(15, 19))], [...r.slice(10, 15), 0],
                    label);
            } else {
                assert.deepEqual([s.points.length, s.sweepRadius], [r[10], r[12]], label);
                const points = s.points.map(p => rotate(s.rotation, p).map((x, k) => x + s.position[k]));
                close(sums({ points }), r.slice(13, 16), label);
            }
            assert.deepEqual([s.material.friction, model.family, model.familyMask], r.slice(19, 22), label);
        }
        if (!car) continue;
        const body = world.wheelSpindle(car.wheels[2 * axle + side]);
        const view = world.contactable(body);
        close([view.contactableMass()], [list[0][1]], label);
        if (kind === 2) continue;
        // The world detects the contacts of the tire shape, the last one of the spindle.
        const s = model.shapes.at(-1);
        assert.equal(world.tireTemplate(car.wheels[2 * axle + side]), "RigidTire", label);
        assert.equal(world.material(body).friction, s.material.friction, label);
        const shape = view.collisionModel();
        assert.deepEqual([shape.numShapes, shape.family], [1, model.family], label);
        if (s.type === "cylinder") assert.deepEqual([shape.shape.radius, shape.shape.height], s.size.slice(0, 2), label);
        const frame = world.referenceToCom(body);
        close([...frame.position, turn(frame.orientation, s.rotation)], [...s.position, 0], label);
    }
}
assert.equal(wheels, 224);

// A smoke test without C++ values: the truck settles on a fixed box with its spindles one tire radius above it.
for (const tire of ["rigid", "rigidMesh"]) {
    const { world, ...system } = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const car = system.addVehicleModel("MAN_5t", await withFiles("MAN_5t", { tire, position: [0, 0, 0.65] }));
    world.addBody({ box: [40, 40, 1], position: [0, 0, -0.5], fixed: true });
    for (let i = 0; i < 1500; i++) {
        car.synchronize({});
        car.advance(1e-3);
    }
    for (const axle of [0, 1]) for (const side of ["left", "right"]) {
        const z = car.spindle(axle, side).position[2];
        assert.ok(Math.abs(z - 0.629) < 5e-3, `${tire}: spindle at ${z} m`);
    }
}

// Every coefficient of the body material by name, null without an override.
{
    const { world } = await createShaftCoupledSystem(module, [0, 0, 0]), body = world.addBody({});
    const none = { friction: null, restitution: null, stiffness: null, damping: null };
    assert.deepEqual(world.material(body), none);
    const set = { friction: 0.3, restitution: 0.2, stiffness: 5e4, damping: 7 };
    world.setMaterial(body, set);
    assert.deepEqual(world.material(body), set);
    for (const bad of [body + 1, -1, 0.5, undefined]) assert.throws(() => world.material(bad), RangeError);
}

// Refused: a missing or broken file, a file above 2 MiB, unknown names and types.
{
    assert.deepEqual(models.vehicleModelFiles("Sedan", { tire: "rigidMesh" }), ["sedan/tire.obj"]);
    assert.deepEqual(models.vehicleModelFiles("Gator"), []);
    const choice = { tire: "rigidMesh", chassisCollision: "hulls" };
    const { files } = await withFiles("Gator", choice);
    assert.equal(Object.keys(files).length, 3);
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    for (const path of Object.keys(files)) for (const given of [undefined, "f 1 2 3\n"]) {
        const others = Object.fromEntries(Object.entries(files).filter(([k]) => k !== path));
        const options = { ...choice, files: given ? { ...others, [path]: given } : others };
        assert.throws(() => system.addVehicleModel("Gator", options), RangeError);
        assert.throws(() => models.vehicleModelContact("Gator", options), RangeError);
    }
    for (const bad of [[], "a", 3, { a: 3 }, { "a\u0001": "" }, { a: "\u0001" }])
        assert.throws(() => models.vehicleModelContact("Gator", { files: bad }), Error);
    for (const args of [["Gator"], ["", "none"], ["HMMWV_Chassis", "box"], ["HMMWV_Chassis", "mesh"],
        ["HMMWV_Wheel", "none"], ["HMMWV_Chassis", "none", { contactMethod: "dem" }]])
        assert.throws(() => models.chassisContact(...args), Error, JSON.stringify(args));
}

// The raw exports: a refused call leaves the output of the last accepted one and INPUT, and the largest accepted files
// keep the memory of the instance that holds the data below 96 MiB.
{
    const raw = (await WebAssembly.instantiate(module, {})).exports;
    const write = value => {
        const bytes = new TextEncoder().encode(value), offset = raw.input_buffer(bytes.length) >>> 0;
        new Uint8Array(raw.memory.buffer, offset, bytes.length).set(bytes);
    };
    raw.reset(0, 0, -9.81);
    write("MAN_10t\0drive=4");
    assert.equal(raw.vehicle_model_visuals(1, 1, 1, 1, 1, 1, 1), -1);
    assert.ok(raw.vehicle_model_add() > 0);
    assert.equal(raw.vehicle_model_visuals(1, 1, 1, 1, 4, 0, 0), -1);
    assert.equal(raw.vehicle_model_visuals(1, 1, 1, 1, 1, 4, 0), -1);
    assert.equal(raw.vehicle_model_visuals(1, 1, 1, 1, 1, 1, 4), -1);
    assert.equal(raw.vehicle_model_visuals(0xffffffff, 0, 0, 0, 0, 0, 0), -1);
    assert.ok(raw.vehicle_model_visuals(2, 1, 1, 2, 2, 0, 0) > 0);
    // INPUT now holds the JSON, which is no wrapper.
    assert.equal(raw.vehicle_model_visuals(1, 1, 1, 1, 1, 0, 0), -1);
    const path = "hmmwv/hmmwv_chassis_col.obj", limit = 2 ** 21;
    // The most triangles that fit.
    const face = "f 1 2 3\n", vertices = "v 0 0 0\nv 1 0 0\nv 0 1 0\n";
    const full = vertices + face.repeat(Math.floor((limit - vertices.length) / face.length));
    const largest = full + "#".repeat(limit - full.length);
    const file = value => `\u0001${path}\u0001${value}`;
    write(`HMMWV_Chassis${file(largest)}`);
    const n = raw.vehicle_model_chassis_contact(3, 0, 0);
    assert.ok(n > 3 * 250000);
    const values = () => new Float64Array(raw.memory.buffer, raw.output_buffer() >>> 0, 32).slice();
    const before = values();
    write(`HMMWV_Full\0collision=3${file(largest)}`);
    assert.ok(raw.vehicle_model_contact() > n);
    // The module holds one stepped wrapper.
    assert.equal(raw.vehicle_model_add(), 0);
    raw.reset(0, 0, -9.81);
    write(`HMMWV_Full\0collision=3${file(largest)}`);
    assert.ok(raw.vehicle_model_add() > 0);
    write(`HMMWV_Chassis${file(largest)}`);
    assert.equal(raw.vehicle_model_chassis_contact(3, 0, 0), n);
    assert.deepEqual(values(), before);
    for (const input of [`HMMWV_Chassis${file(`${largest}#`)}`, "HMMWV_Chassis", `HMMWV_Chassis\u0001${path}`,
        `HMMWV_Chassis${file(face)}${file(face)}`]) {
        write(input);
        assert.equal(raw.vehicle_model_chassis_contact(3, 0, 0), 0);
    }
    write(`HMMWV_Chassis${file(largest)}`);
    assert.equal(raw.vehicle_model_chassis_contact(4, 0, 0), 0);
    assert.deepEqual(values(), before);
    const bytes = raw.memory.buffer.byteLength;
    assert.ok(bytes <= 96 * 2 ** 20, `${bytes} bytes`);
    // The largest accepted result: the triangles of a chassis file of 2 MiB and 65536 triangles on each of eight wheels.
    const own = (await WebAssembly.instantiate(module, {})).exports;
    const writeOwn = value => {
        const text = new TextEncoder().encode(value), offset = own.input_buffer(text.length) >>> 0;
        new Uint8Array(own.memory.buffer, offset, text.length).set(text);
    };
    const mesh = count => vertices + face.repeat(count) + "#".repeat(limit - vertices.length - face.length * count);
    const truck = wheel => `MAN_10t\0tire=1\0collision=3\u0001MAN/meshes/MAN_10t_chassis_col.obj\u0001${largest}` +
        `\u0001MAN/meshes/MAN_tire_collision_mesh.obj\u0001${mesh(wheel)}`;
    let eight = 0;
    for (let i = 0; i < 6; i++) {
        writeOwn(truck(65536));
        eight = own.vehicle_model_contact();
        assert.ok(eight > 8 * 3 * 65536 + n - 100, `${eight} numbers`);
        assert.ok(own.memory.buffer.byteLength <= 96 * 2 ** 20, `${own.memory.buffer.byteLength} bytes in call ${i}`);
    }
    const kept = new Float64Array(own.memory.buffer, own.output_buffer() >>> 0, eight).slice();
    writeOwn(truck(65537));
    assert.equal(own.vehicle_model_contact(), 0);
    assert.deepEqual(new Float64Array(own.memory.buffer, own.output_buffer() >>> 0, eight).slice(), kept);
    // Eight files with paths of 1024 bytes, and one file or one byte more.
    const others = (count, length) => Array.from({ length: count }, (_, i) => `\u0001${String(i).padEnd(length, "p")}\u0001`);
    for (const [count, length, accepted] of [[8, 1024, true], [9, 1024, false], [8, 1025, false]]) {
        writeOwn(`Kraz_trailer_Chassis${others(count, length).join("")}`);
        assert.equal(own.vehicle_model_chassis_contact(1, 0, 0) > 0, accepted, `${count} files, paths of ${length} bytes`);
    }
    console.log(`models wrapper shapes: ${count} shapes, links and calls, ${shapes} chassis and ${wheels} spindle shapes, ` +
        `largest differences ${JSON.stringify(worst)}; memory ${bytes} bytes`);
}

// HMMWV::SetChassisCollisionGeometry replaces the stock list and its material table.
{
    const chassisGeometry = { materials: [{ mu: 0.625 }],
        collSpheres: [{ position: [0, 0, 1], radius: 0.4, material: 0 }],
        collCones: [{ radius: 0.2, length: 1, material: 0 }] };
    for (const name of ["HMMWV_Full", "HMMWV_Reduced"]) {
        for (const contactMethod of ["nsc", "smc"]) {
            const options = { chassisCollision: "mesh", chassisGeometry, tire: "tmeasy", contactMethod };
            assert.deepEqual(models.vehicleModelFiles(name, options), []);
            const { chassis, spindles } = models.vehicleModelContact(name, options);
            assert.equal(chassis.length, 1);
            assert.equal(spindles.length, 2);
            const shapes = chassis[0].shapes;
            assert.deepEqual(shapes.map(s => s.type).sort(), ["cone", "sphere"]);
            assert.deepEqual(shapes.find(s => s.type === "sphere").position, [0, 0, 1]);
            assert.deepEqual(shapes.find(s => s.type === "cone").size, [0.2, 1, 0]);
            assert.ok(shapes.every(s => s.material.friction === 0.625));
        }
        assert.throws(() => models.vehicleModelContact(name, { chassisGeometry: {} }), RangeError);
        assert.throws(() => models.vehicleModelContact(name, { chassisGeometry: { ...chassisGeometry, materials: [] } }), RangeError);
    }
    assert.throws(() => models.vehicleModelContact("Sedan", { chassisGeometry }), RangeError);
}

{
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const options = { chassisCollision: "mesh", tire: "tmeasy" };
    const empty = { materials: [{}], collHulls: [{ material: 0, hulls: [] }] };
    const invalid = { ...options, chassisGeometry: empty };
    assert.throws(() => models.vehicleModelContact("HMMWV_Reduced", invalid), RangeError);
    assert.throws(() => system.addVehicleModel("HMMWV_Reduced", invalid), RangeError);
    assert.throws(() => system.addVehicleModel("HMMWV_Reduced", { ...options, chassisGeometry: {} }), RangeError);
    const chassisGeometry = { materials: [{ mu: 0.625 }],
        collSpheres: [{ position: [0, 0, 1], radius: 0.4, material: 0 }] };
    const car = system.addVehicleModel("HMMWV_Reduced", { ...options, chassisGeometry });
    const view = system.world.contactable(car.chassis);
    assert.deepEqual(view.collisionShapeInstance(0).frame.position, [0, 0, 1]);
    assert.equal(view.collisionShapeInstance(1), null);
}

// The ChBodyGeometry/Bullet probe in src/tests/rust/hmmwv-chassis-materials.sh.
for (const name of ["HMMWV_Full", "HMMWV_Reduced"]) {
    for (const method of ["nsc", "smc"]) {
        const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
        const { world } = system;
        if (method === "smc") world.setSmc();
        const chassisGeometry = {
            materials: [{ mu: 0.125, cr: 0.25, kn: 40000 }, { mu: 0.5, cr: 0.125, kn: 80000 }],
            collSpheres: [{ position: [-1, 0, 0], radius: 0.4, material: 1 },
                { position: [1, 0, 0], radius: 0.4, material: 0 }],
        };
        const car = system.addVehicleModel(name, { position: [0, 0, 0], chassisGeometry, tire: "tmeasy" });
        for (const x of [1, -1]) world.addBody({ position: [x, 0, -0.59], fixed: true, radius: 0.2 });
        const hits = world.contactCandidates().sort((a, b) => a.pointA[0] - b.pointA[0]);
        assert.equal(hits.length, 2);
        assert.ok(hits.every(h => h.a === car.chassis || h.b === car.chassis));
        assert.ok(hits[0].pointA[0] < 0 && hits[1].pointA[0] > 0);
        if (method === "smc") {
            assert.deepEqual(hits.map(({ composite: m }) => [m.mu, m.cr, m.kn]),
                [[0.5, 0.125, 140000], [0.125, 0.25, 120000]]);
        } else {
            assert.deepEqual(hits.map(({ composite: m }) => [m.staticFriction, m.restitution]),
                [[0.5, 0.125], [0.125, 0.25]]);
        }
    }
}
