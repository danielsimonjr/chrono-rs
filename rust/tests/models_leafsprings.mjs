// The tube axle classes (CityBus_LeafspringAxle, then the leaf spring, toe-bar leaf spring, De Dion, push
// pipe and solid three-link axles of the Duro, Kraz, MTV and Unimog U401, then UAZBUS_LeafspringAxle, the
// toe-bar axles of the CityBus and UAZBUS and the two SAE axles of the UAZBUS) against the descriptions that
// createVehicleModels returns through Wasm: the same CSVs as models_leafsprings.rs. Generator:
// src/tests/rust/models-leafsprings.sh.
// Geometry: addLeafspringAxle, addGuidedAxle or addTruckAxle on a fixed chassis puts the spindles at their
// COM point, mirrored in Y on the right side, and the axle tube at its COM, and adds the masses of the two
// spindles, the tube, the knuckles, tie rod and drag link of a toe-bar axle and the Panhard rod, Watt links
// or triangle and longitudinal links to the world (a toe-bar axle steers from a body of 1 kg at the chassis
// point of its drag link). The
// spring and shock lengths at installation are the distances between their
// hardpoints. The SAE axle (addSaeAxle) also puts its leaves, clamps and
// shackle at the middles of their points, and its rotational springs give the
// torques of the class at the sampled angles and rates.
// Forces: the Spring and Shock objects of the description are installed by
// addTsda between a fixed body and a free body at the sampled length, moving
// apart at the sampled speed; springState gives the force, which must be that
// of the class (column 5), with the stop curve of CityBus_SpringForceRear in
// the port keys. Column 6, the force of the C++ template, is not compared.
// Tolerance, declared before the comparison: 1e-12 relative to max(1, |value|).
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem, createSystem, createVehicleModels } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const models = await createVehicleModels(module);
const read = name => readFile(new URL(name, import.meta.url), "utf8")
    .then(text => text.trim().split("\n").map(line => line.split(",").map(Number)));
const rows = await read("models-leafsprings.csv"), forces = await read("models-leafsprings-forces.csv");
const steering = await read("models-leafsprings-steering.csv"), guides = await read("models-leafsprings-guides.csv");
const sae = new Map((await read("models-leafsprings-sae.csv")).map(([n, ...t]) => [n, t]));
const torques = await read("models-leafsprings-sae-torques.csv");
// Classes in the order of the generator.
const classes = ["CityBus_LeafspringAxle", "Kraz_tractor_FrontSuspension", "Kraz_tractor_RearSuspension",
    "Kraz_trailer_Suspension", "FMTV_ToebarLeafspringAxle", "LMTV_LeafspringAxle", "MTV_LeafspringAxle1",
    "MTV_LeafspringAxle2", "Duro_DeDionAxle", "Duro_ToeBarDeDionAxle", "U401_PushPipeAxle", "U401_ToeBarPushPipeAxle",
    "MTV_Solid3LinkAxle1", "MTV_Solid3LinkAxle2", "UAZBUS_LeafspringAxle", "CityBus_ToeBarLeafspringAxle",
    "UAZBUS_ToeBarLeafspringAxle", "UAZBUS_SAELeafspringAxle", "UAZBUS_SAEToeBarLeafspringAxle"];
assert.equal(rows.length, classes.length);
assert.deepEqual([...sae.keys()], [17, 18]);
const tolerance = 1e-12;
let worst = 0, count = 0;
const close = (actual, expected, label) => {
    const error = Math.abs(actual - expected) / Math.max(1, Math.abs(expected));
    worst = Math.max(worst, error);
    assert.ok(error < tolerance, `${label}: ${actual} against ${expected}`);
    count++;
};
const distance = (a, b) => Math.hypot(...a.map((x, k) => x - b[k]));

for (const [n, row] of rows.entries()) {
    const name = classes[n], json = models.compiledJson(name, true), d = JSON.parse(json);
    assert.deepEqual([row.length, row[0]], [34, n]);
    const v = row.slice(1);
    const system = await createShaftCoupledSystem(module, [0, 0, 0]);
    const { world } = system;
    const chassis = world.addBody({ fixed: true });
    const bare = world.massProperties().mass;
    const template = d.Template.replace("ToeBar", "");
    const add = { LeafspringAxle: "addLeafspringAxle", PushPipeAxle: "addGuidedAxle", DeDionAxle: "addGuidedAxle",
        SolidThreeLinkAxle: "addTruckAxle", SAELeafspringAxle: "addSaeAxle" }[template];
    // A toe-bar axle needs the steering link of a rotary arm on the chassis side.
    const link = d.Draglink ? world.addBody({ mass: 1, position: d.Draglink["Location Chassis"] }) : undefined;
    const linkMass = link === undefined ? 0 : 1;
    const axle = system[add](chassis, json, [0, 0, 0], [0, 0], link);
    const [left, right] = axle.spindles, spindle = v.slice(1, 4);
    world.state(left).position.forEach((x, k) => close(x, spindle[k], `${name} left spindle ${k}`));
    world.state(right).position.forEach((x, k) => close(x, k === 1 ? -spindle[k] : spindle[k], `${name} right spindle ${k}`));
    world.state(axle.tube).position.forEach((x, k) => close(x, v[10 + k], `${name} tube ${k}`));
    // Masses of the installed bodies: two spindles and the tube, then the steering and guide bodies.
    let mass = 2 * v[0] + v[9];
    const s = steering.find(r => r[0] === n), g = guides.find(r => r[0] === n);
    assert.equal(s !== undefined, d.Knuckle !== undefined, name);
    if (s) {
        mass += 2 * s[1] + s[21] + s[29];
        // Knuckle COM at 2 to 4, mirrored in Y on the right side.
        const [kl, kr] = axle.steering.knuckles, com = s.slice(2, 5);
        world.state(kl).position.forEach((x, k) => close(x, com[k], `${name} left knuckle ${k}`));
        world.state(kr).position.forEach((x, k) => close(x, k === 1 ? -com[k] : com[k], `${name} right knuckle ${k}`));
    }
    const l = sae.get(n);
    assert.equal(l !== undefined, template === "SAELeafspringAxle", name);
    if (l) {
        // Front hanger 0, rear hanger 3, clamps 6 and 9, shackle 12; masses of
        // the front and rear leaves, the half clamp and the shackle at 15, 19, 23, 27.
        mass += 2 * (l[15] + l[19] + 2 * l[23] + l[27]);
        const at = i => l.slice(i, i + 3), mid = (a, b) => a.map((x, k) => (x + b[k]) / 2);
        const side = axle.sides[0], middle = mid(at(6), at(9));
        const places = [[side.leaves[0], mid(at(6), at(0))], [side.leaves[1], mid(at(9), at(12))],
            [side.clamps[0], mid(at(6), middle)], [side.clamps[1], mid(at(9), middle)],
            [side.shackle, mid(at(12), at(3))]];
        for (const [body, point] of places)
            world.state(body).position.forEach((x, k) => close(x, point[k], `${name} body ${body} ${k}`));
        const springs = [[side.lateral[0], axle.tube, [0, 0, 1]], [side.lateral[1], axle.tube, [0, 0, 1]],
            [side.vertical[0], side.leaves[0], [0, -1, 0]], [side.vertical[1], side.leaves[1], [0, -1, 0]]];
        for (const [variant, spring, angle, rate, cls] of torques) {
            if (variant !== n) continue;
            const [id, other, axis] = springs[spring];
            const sin = Math.sin(angle / 2);
            world.setOrientation(other, [Math.cos(angle / 2), ...axis.map(a => a * sin)]);
            world.setAngularVelocity(other, axis.map(a => a * rate));
            const torque = world.torsionState(id).torques[1].reduce((sum, t, k) => sum + t * axis[k], 0);
            close(torque, cls, `${name} spring ${spring} at ${angle} rad, ${rate} rad/s`);
            world.setOrientation(other, [1, 0, 0, 0]);
            world.setAngularVelocity(other, [0, 0, 0]);
        }
        assert.equal(torques.filter(r => r[0] === n).length, 48);
    }
    if (g) mass += [g[6], g[5] + 2 * g[6], g[2] + 2 * g[12]][g[1]];
    close(world.massProperties().mass - bare - linkMass, mass, `${name} mass`);
    // Spring chassis and axle points at 17 and 20, shock at 23 and 26.
    for (const [ids, at] of [[axle.springs, 17], [axle.shocks, 23]]) {
        const length = distance(v.slice(at, at + 3), v.slice(at + 3, at + 6));
        for (const id of ids) close(world.springState(id).length, length, `${name} element ${at}`);
    }
}

let gaps = 0;
for (const [variant, element, length, velocity, cls, template] of forces) {
    const d = JSON.parse(models.json(classes[variant]));
    const laws = [JSON.stringify(d.Spring ?? d["Auxiliary Spring"]), JSON.stringify(d.Shock)];
    const w = await createSystem(module, [0, 0, 0]);
    const a = w.addBody({ fixed: true });
    const b = w.addBody({ mass: 1, position: [0, 0, length] });
    w.setVelocity(b, [0, 0, velocity]);
    const state = w.springState(w.addTsda(a, b, [0, 0, 0], [0, 0, 0], laws[element]));
    close(state.velocity, velocity, "sample velocity");
    close(state.force, cls, `${classes[variant]} element ${element} at ${length} m, ${velocity} m/s`);
    if (Math.abs(cls - template) > tolerance * Math.max(1, Math.abs(cls))) gaps++;
}
assert.equal(forces.length, 65 * classes.length);
console.log(`${count} values, largest relative error ${worst.toExponential(2)}; ${gaps} samples where the C++ template differs`);
