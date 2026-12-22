import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createDemUnits } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("dem-units.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(","));
// f64 factors may differ by libm rounding; f32 and integer fields must match.
const RELATIVE = 1e-12;

function options(c, compiledQuirks) {
    return {
        radius: c[0], density: c[1], size: c.slice(2, 5), origin: c.slice(5, 8), gravity: c.slice(8, 11),
        step: c[11], psi: c.slice(12, 15), minLength: c[15] === 1, materialLaw: c[16] === 1,
        normalStiffness: c.slice(17, 19), tangentialStiffness: c.slice(19, 21),
        normalDamping: c.slice(21, 23), tangentialDamping: c.slice(23, 25),
        sphere: { young: c[25], poisson: c[27], restitution: c[29] },
        wall: { young: c[26], poisson: c[28], restitution: c[30] },
        cohesion: c[31], adhesion: c[32], rolling: c.slice(33, 35),
        mesh: c[35] ? { normalStiffness: c[36], material: { young: c[37], poisson: c[38] } } : null,
        compiledQuirks,
    };
}

let system, cases = 0, points = 0;
for (const [kind, ...rest] of rows) {
    const values = rest.map(Number);
    if (kind === "0") {
        system = await createDemUnits(module, options(values.slice(1, 40), true));
        const actual = Object.values(system.units).flat();
        const expected = values.slice(40);
        assert.equal(actual.length, expected.length);
        actual.forEach((a, k) => assert.ok(Math.abs(a - expected[k]) <= (k < 6 ? RELATIVE * Math.abs(expected[k]) : 0),
            `case ${values[0]}, field ${k}: ${a} vs ${expected[k]}`));
        cases++;
        continue;
    }
    const { subdomain, offset, position } = system.local(values.slice(1, 4));
    assert.deepEqual([subdomain, ...offset, ...position], values.slice(4, 11), `case ${values[0]}`);
    points++;
}
assert.deepEqual([cases, points], [8, 40]);

// Rejections: zero gravity gives a zero length unit, positions outside the
// big domain have no owner, and malformed options are range errors.
const base = options(rows[0].slice(2, 41).map(Number), false);
await assert.rejects(createDemUnits(module, { ...base, gravity: [0, 0, 0] }), RangeError);
await assert.rejects(createDemUnits(module, { ...base, radius: -1 }), RangeError);
await assert.rejects(createDemUnits(module, { ...base, psi: [0, 16, 1] }), RangeError);
await assert.rejects(createDemUnits(module, { ...base, minLength: 1 }), RangeError);
const box = await createDemUnits(module, base);
assert.equal(box.units.subdomainCount, 1920);
assert.throws(() => box.local([0, 0, 26]), RangeError);
assert.throws(() => box.local([0, NaN, 0]), RangeError);
