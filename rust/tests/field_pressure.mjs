// Replay field-pressure.sh using the same units and tolerances as field_pressure.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createElementLoads, createFieldHeat, createFieldStressMaterial } from "../web/chrono.mjs";

const path = process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm";
const module = await WebAssembly.compile(await readFile(path));
const { pressureLoad, model, newton } = await createFieldStressMaterial(module);
const { tetraPressure } = await createElementLoads(module);
const heat = await createFieldHeat(module);
const csv = async name => (await readFile(new URL(name, import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const rows = await csv("field-pressure.csv");
const legacy = await csv("field-pressure-legacy.csv");
assert.equal(rows.length, 34);
assert.equal(legacy.length, 2);
const x = [1, 0, 0], y = [0, 1, 0], z = [0, 0, 1], o = [0, 0, 0];
const tet = [x, y, z, o], hex = [o, x, [1, 1, 0], y, z, [1, 0, 1], [1.2, 1, 1.3], [0, 1, 1]];
const steel = { kind: "stvenant", young: 2e6, poisson: 0.25, density: 1000 };
const near = (got, expected, tolerance = 1e-12) => {
    assert.equal(got.length, expected.length);
    got.forEach((a, i) => assert.ok(Math.abs(a - expected[i]) <= tolerance * Math.max(1, Math.abs(expected[i])),
        `column ${i}: ${a} vs ${expected[i]}`));
};

for (const [data, compiledQuirks] of [[rows, false], [legacy, true]]) {
    for (const r of data.filter(r => r[1] >= 0)) {
        const [n, face, order, pressure] = r;
        const loads = pressureLoad(n === 4 ? tet : hex, face, pressure, order, { compiledQuirks });
        near([...loads.nodes, ...loads.forces.flat()], r.slice(10));
        if (n === 4 && !compiledQuirks) {
            // The ordinary FEA pressure uses a different face order, but agrees on reference coordinates.
            const ordinary = tetraPressure(tet, face, pressure, { points: order });
            near(loads.forces.flat(), loads.nodes.flatMap(i => ordinary[i]));
        }
    }
}
for (const nodes of [tet, hex]) {
    const n = nodes.length, face = n === 4 ? 0 : 5;
    const fixed = n === 4 ? [0, 1, 3] : [0, 1, 2, 3, 4];
    const pressures = [{ element: 0, face, pressure: 1500, order: 3 }];
    const elements = [nodes.map((_, i) => i)];
    const states = model(steel, nodes, elements, { fixed, pressures, steps: 6, dt: 0.002 });
    const reference = rows.filter(r => r[0] === n && r[1] === -1);
    assert.equal(states.length, 7);
    assert.equal(reference.length, 7);
    states.forEach((s, i) => {
        const r = reference[i];
        assert.equal(s.time, r[3]);
        near(s.positions.flat(), r.slice(4, 4 + 3 * n), 1e-11);
        near(s.velocities.flat(), r.slice(4 + 3 * n, 4 + 6 * n), 1e-10);
        near(s.residual.flat(), r.slice(4 + 6 * n, 4 + 9 * n), 1e-7);
        near(pressureLoad(nodes, face, 1500, 3).forces.flat(), r.slice(4 + 9 * n));
    });
    const operations = [{ kind: "linearized", dt: 0.002 }];
    const nonlinear = newton(steel, nodes, elements, { fixed, pressures, operations });
    near(nonlinear[1].positions.flat(), states[1].positions.flat(), 1e-11);
}

const elements = [[0, 1, 2, 3]];
const unit = { element: 0, face: 2, pressure: 2 };
const expected = [0, 0, 1 / 3, 0, 0, 1 / 3, 0, 0, 0, 0, 0, 1 / 3];
const temperatures = [300, 300, 300, 300];
const pressures = [unit, { ...unit, pressure: 0 }];
const [coupled] = heat.thermoModel({}, steel, tet, elements, { temperatures, pressures });
near(coupled.residual.flat(), expected);
near(coupled.heat, [0, 0, 0, 0]);
assert.throws(() => heat.model({}, tet, elements, { temperatures, pressures }));
const rotated = [o, y, z, x];
const [state] = model(steel, rotated, [[1, 2, 3, 0]], { pressures });
near(state.residual.flat(), [1 / 3, 0, 0, 1 / 3, 0, 0, 1 / 3, 0, 0, 0, 0, 0]);
for (const bad of [{ element: 1 }, { face: 4 }, { order: 6 }, { order: 0 }, { pressure: Infinity }])
    assert.throws(() => model(steel, tet, elements, { pressures: [{ ...unit, ...bad }] }));
assert.throws(() => pressureLoad([o, o, o, o], 0, 2));
assert.throws(() => pressureLoad(tet, 0.5, 2));
assert.throws(() => pressureLoad(hex, 1, NaN));
console.log("Field pressure: 20 current and 2 archived face loads, 14 constrained states, coupled model and rejections");
