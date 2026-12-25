// Replay core-contact-material.csv through Wasm. The values are IEEE 754
// single-precision sums, products, quotients and minima: tolerance zero.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { combineContactMaterials, contactMaterialMethod, createContactMaterial, defaultCompositeMaterial,
    defaultContactMaterial } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-contact-material.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const TOLERANCE = 0;

const NSC = ["staticFriction", "slidingFriction", "rollingFriction", "spinningFriction", "restitution",
    "cohesion", "dampingF", "compliance", "complianceT", "complianceRolling", "complianceSpinning"];
const SMC = ["staticFriction", "slidingFriction", "rollingFriction", "spinningFriction", "restitution",
    "youngModulus", "poissonRatio", "adhesion", "adhesionMultDMT", "adhesionSPerko", "kn", "kt", "gn", "gt"];
const object = (names, values) => Object.fromEntries(names.map((k, i) => [k, values[i]]));
const custom = { friction: "max", cohesion: "sum", restitution: "mean", damping: "max", compliance: "min",
    adhesionMultiplier: "sum", stiffnessCoefficient: "min", dampingCoefficient: "max" };
const close = (label, actual, expected) => {
    assert.equal(actual.length, expected.length, label);
    actual.forEach((v, k) => assert.ok(Math.abs(v - expected[k]) <= TOLERANCE,
        `${label} field ${k}: ${v} vs ${expected[k]}`));
};

assert.equal(rows.length, 102);
for (const [n, row] of rows.entries()) {
    const laws = row[1] === 0 ? {} : custom;
    if (row[0] === 0) {
        const c = await combineContactMaterials(module, "nsc", object(NSC, row.slice(4, 15)),
            object(NSC, row.slice(15, 26)), laws);
        close(`row ${n}`, Object.values(c), row.slice(26));
    } else if (row[0] === 1) {
        const c = await combineContactMaterials(module, "smc", object(SMC, row.slice(4, 18)),
            object(SMC, row.slice(18, 32)), laws);
        close(`row ${n}`, Object.values(c), row.slice(32));
    } else if (row[0] === 2) {
        close("NSC", Object.values(await defaultContactMaterial(module, "nsc")), row.slice(4, 15));
        close("SMC", Object.values(await defaultContactMaterial(module, "smc")), row.slice(15, 29));
        const data = object(["mu", "cr", "Y", "nu", "kn", "gn", "kt", "gt"], row.slice(37, 45));
        for (const [k, d] of [{}, data].entries()) {
            const at = 45 + 25 * k;
            close("created NSC", Object.values(await createContactMaterial(module, "nsc", d)), row.slice(at, at + 11));
            close("created SMC", Object.values(await createContactMaterial(module, "smc", d)),
                row.slice(at + 11, at + 25));
        }
        // GetContactMethod of the default and created materials, as codes 0 and 1.
        const methods = [];
        for (const created of [false, true])
            for (const m of ["nsc", "smc"]) methods.push(await contactMaterialMethod(module, m, { created }));
        const order = methods.map(m => +(m === "smc"));
        assert.deepEqual(order, row.slice(95));
    } else if (row[0] === 3) {
        // ChContactMaterialCompositeNSC() and ChContactMaterialCompositeSMC().
        const zeros = [...Object.values(await defaultCompositeMaterial(module, "nsc")),
            ...Object.values(await defaultCompositeMaterial(module, "smc"))];
        close("composite defaults", zeros, row.slice(4));
    }
}
await assert.rejects(contactMaterialMethod(module, "fea"), RangeError);
await assert.rejects(contactMaterialMethod(module, "nsc", { created: 1 }), RangeError);
await assert.rejects(defaultCompositeMaterial(module, "NSC"), RangeError);

// The default material combined with itself; omitted fields take the defaults.
const both = await combineContactMaterials(module, "smc");
assert.equal(both.kn, 2e5);
assert.equal(both.mu, Math.fround(0.6));

// Rejections.
for (const args of [
    ["nsc", { restitution: 1.5 }], ["nsc", { cohesion: -1 }], ["nsc", { unknown: 1 }],
    ["smc", { poissonRatio: 0.5 }], ["smc", { youngModulus: 0 }], ["smc", { kn: 1e39 }],
    ["smc", { kn: 3e38 }, { kn: 3e38 }], ["nsc", {}, {}, { friction: "median" }], ["nsc", {}, {}, { other: "min" }],
    ["fea", {}], ["nsc", { compliance: NaN }],
]) {
    await assert.rejects(combineContactMaterials(module, ...args), RangeError, JSON.stringify(args));
}
await assert.rejects(createContactMaterial(module, "smc", { nu: -1 }), RangeError);
await assert.rejects(createContactMaterial(module, "nsc", { mu: -0.1 }), RangeError);
await assert.rejects(createContactMaterial(module, "nsc", { E: 1 }), RangeError);
await assert.rejects(defaultContactMaterial(module, "SMC"), RangeError);

// A rejected call keeps the input, and the raw exports reject other sizes and codes.
const { exports: wasm } = await WebAssembly.instantiate(module);
const write = values => {
    const offset = wasm.mesh_values(values.length);
    const view = new Float64Array(wasm.memory.buffer, offset, values.length);
    view.set(values);
};
const nsc = [0, 0, 0, 0, 4, 0, 3, 3, 0.5, 0.5, 0, 0, 0.4, 0, 0, 0, 0, 0, 0];
write([...nsc, 0.6, 0.6, 0, 0, 0.4, 0, 0, 0, 0, 0, 0]);
assert.equal(wasm.contact_material_composite(0), -1);
const kept = new Float64Array(wasm.memory.buffer, wasm.output_buffer(), 30);
assert.equal(kept[4], 4);
assert.equal(wasm.contact_material_composite(2), -1);
write([0, 0, 0, 0, 2, 0, 3, 3, ...new Array(22).fill(0)]);
assert.equal(wasm.contact_material_composite(0), 11);
write(new Array(31).fill(0));
assert.equal(wasm.contact_material_composite(0), -1);
assert.equal(wasm.contact_material_default(2), -1);
write([1, 2, 3]);
assert.equal(wasm.contact_material_create(0), -1);
assert.equal(wasm.contact_material_create(7), -1);
// Unknown methods and kinds of the default objects, over and over, keep the memory.
{
    const memory = wasm.memory.buffer.byteLength;
    for (let i = 0; i < 1000; i++) {
        for (const [kind, code] of [[0, 2], [1, 2], [2, 0], [0xffffffff, 1], [0, 0xffffffff]])
            assert.equal(wasm.contact_material_method(kind, code), -1);
        for (const code of [2, 0xffffffff]) assert.equal(wasm.contact_material_composite_default(code), -1);
        assert.deepEqual([0, 1].map(code => wasm.contact_material_composite_default(code)), [11, 13]);
    }
    assert.equal(wasm.memory.buffer.byteLength, memory);
}
console.log(`core-contact-material: ${rows.length} rows, Wasm matches`);

// ChSystem::GetContactMethod of a system through the same module.
{
    const { createSystem } = await import("../web/chrono.mjs");
    const sys = await createSystem(module, [0, 0, 0]);
    assert.equal(sys.contactMethod(), "nsc");
    sys.setSmc();
    assert.equal(sys.contactMethod(), "smc");
    sys.setSpringDamper();
    assert.equal(sys.contactMethod(), null);
}
