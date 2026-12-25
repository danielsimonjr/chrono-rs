// The five Set...VisualizationType setters of the wrappers man::MAN_5t, MAN_7t and MAN_10t through Wasm
// (addVehicleModel(...).visualShapes) against the compiled classes: the table and the tolerance of
// rust/tests/models_man_visual.rs (models-man-visual.csv, whose format stands in src/tests/rust/models-man-visual.sh).
// Springs and segments are compared by kind, coil and, on a spring-damper, their end points.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const table = (await readFile(new URL("models-man-visual.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const rows = (kind, model) => table.filter(r => r[0] === kind && r[1] === model).map(r => r.slice(2));

// Positions, lengths (m) and quaternion components; the largest measured difference is 2.7e-15.
const TOLERANCE = 2e-14;
const MODELS = ["MAN_5t", "MAN_7t", "MAN_10t"];
const PARTS = ["chassis", "suspension", "steering", "wheel", "tire"];
const TYPES = ["none", "primitives", "mesh", "collision"];
const MESHES = ["MAN_5t_chassis", "MAN_7t_chassis", "MAN_10t_chassis", "MAN_rim", "MAN_tire"];
const options = { position: [1, 2, 0.65], rotation: [Math.cos(0.15), 0, 0, Math.sin(0.15)] };

const gap = (a, b) => Math.max(...a.map((v, i) => Math.abs(v - b[i])));
// The Z axis of a quaternion.
const axis = ([w, x, y, z]) => [2 * (x * z + w * y), 2 * (y * z - w * x), w * w - x * x - y * y + z * z];
const flat = s => {
    const [kind, sizes] = s.type === "cylinder" ? [0, [s.radius, s.height, 0]] : s.type === "box" ? [1, s.size] :
        [2, [MESHES.findIndex(m => s.file === `MAN/meshes/${m}.obj`), 0, 0]];
    return { body: s.body, kind, position: s.position, rotation: s.rotation, sizes };
};
const distance = (a, b) => {
    if (a.body !== b.body || a.kind !== b.kind || (a.kind === 2 && a.sizes[0] !== b.sizes[0])) return Infinity;
    const e = Math.max(gap(a.position, b.position), gap(a.sizes, b.sizes));
    // The turn of a cylinder along body Y about its own axis is rounding noise (see the Rust test).
    const z = axis(b.rotation);
    if (a.kind === 0 && Math.hypot(z[0], z[2]) < 1e-12) return Math.max(e, gap(axis(a.rotation), z));
    return Math.max(e, Math.min(gap(a.rotation, b.rotation), gap(a.rotation, b.rotation.map(v => -v))));
};
// Match each row with the nearest entry left; the largest distance.
const pair = (expected, list, measure, label) => {
    let worst = 0;
    const left = [...list];
    for (const [i, row] of expected.entries()) {
        const gaps = left.map(x => measure(row, x)), e = Math.min(...gaps);
        assert.ok(e <= TOLERANCE, `${label} row ${i}: ${e}`);
        worst = Math.max(worst, e);
        left.splice(gaps.indexOf(e), 1);
    }
    assert.equal(left.length, 0, label);
    return worst;
};

let worst = 0;
const count = [0, 0];
for (const [model, name] of MODELS.entries()) {
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const car = system.addVehicleModel(name, options);
    const all = Array.from({ length: rows(0, model).length }, (_, id) => system.world.state(id).position);
    const ids = rows(0, model).map(([, ...p]) => {
        const found = all.flatMap((q, id) => gap(p, q) < 1e-9 ? [id] : []);
        assert.equal(found.length, 1);
        return found[0];
    });
    for (const [part, type, bodies, links] of rows(1, model)) {
        const label = `${name} ${PARTS[part]} ${TYPES[type]}`;
        const shapes = car.visualShapes({ [PARTS[part]]: TYPES[type] });
        assert.deepEqual([shapes.bodies.length, shapes.links.length], [bodies, links], label);
        assert.ok([...shapes.bodies, ...shapes.links].every(s => s.part === PARTS[part]), label);
        const of = r => r[0] === part && r[1] === type;
        const expected = rows(2, model).filter(of).map(r => ({ body: ids[r[2]], kind: r[3], position: r.slice(4, 7),
            rotation: r.slice(7, 11), sizes: r.slice(11, 14) }));
        worst = Math.max(worst, pair(expected, shapes.bodies.map(flat), distance, label));
        const measure = (r, link) => {
            const coil = link.coil ? [1, link.coil.radius, link.coil.resolution, link.coil.turns] : [0, 0, 0, 0];
            if (gap(coil, r.slice(2, 6)) !== 0) return Infinity;
            // A rod has no query of its end points here (the Rust test compares them): its segment has to be there.
            if (link.type === "distance") return 0;
            const [a, b] = system.world.springGeometry(link.id).points, [c, d] = [r.slice(6, 9), r.slice(9, 12)];
            return Math.min(Math.max(gap(a, c), gap(b, d)), Math.max(gap(a, d), gap(b, c)));
        };
        const lines = rows(3, model).filter(of);
        worst = Math.max(worst, pair(lines, shapes.links, measure, label));
        count[0] += expected.length;
        count[1] += lines.length;
    }
    assert.deepEqual(car.visualShapes(), { bodies: [], links: [] });
    for (const types of [{ chassis: "box" }, { wheels: "mesh" }, { tire: 2 }, null, "mesh"])
        assert.throws(() => car.visualShapes(types), RangeError, JSON.stringify(types));
}
assert.deepEqual(count, [471, 108]);

// Data that the tables do not hold is refused, and the raw export refuses a code above 3 and a missing vehicle.
{
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const car = system.addVehicleModel("HMMWV_Full", { tire: "tmeasy" });
    assert.throws(() => car.visualShapes({ chassis: "mesh" }), RangeError);
    assert.throws(() => car.visualShapes({ wheel: "mesh" }), RangeError);
    assert.ok(car.visualShapes({ suspension: "mesh", wheel: "primitives" }).bodies.length > 4);
    const raw = (await WebAssembly.instantiate(module, {})).exports;
    const write = text => {
        const bytes = new TextEncoder().encode(text), offset = raw.input_buffer(bytes.length);
        new Uint8Array(raw.memory.buffer, offset, bytes.length).set(bytes);
    };
    raw.reset(0, 0, -9.81);
    write("MAN_10t\0drive=4");
    assert.equal(raw.vehicle_model_visuals(1, 1, 1, 1, 1), -1);
    assert.ok(raw.vehicle_model_add() > 0);
    assert.equal(raw.vehicle_model_visuals(1, 1, 1, 1, 4), -1);
    assert.equal(raw.vehicle_model_visuals(0xffffffff, 0, 0, 0, 0), -1);
    assert.ok(raw.vehicle_model_visuals(2, 1, 1, 2, 2) > 0);
    // INPUT now holds the JSON, which is no wrapper.
    assert.equal(raw.vehicle_model_visuals(1, 1, 1, 1, 1), -1);
    const bytes = raw.memory.buffer.byteLength;
    assert.ok(bytes <= 96 * 2 ** 20, `${bytes} bytes`);
    console.log(`models man visual: ${count[0]} shapes and ${count[1]} links, largest difference ` +
        `${worst.toExponential(1)}; memory ${bytes} bytes`);
}
