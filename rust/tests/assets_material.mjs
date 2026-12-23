// Defaults, setters and getters of ChVisualMaterial through Wasm, against
// src/tests/rust/assets-material.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { bsdfTypes, createVisualMaterial, textureMaps } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"
));
const expected = (await readFile(new URL("assets-material.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const m = await createVisualMaterial(module);
const rows = [];
const row = step => rows.push([step, ...m.values().row]);
row(0);
m.set("ambient", 0.1, 0.3, 0.7);
m.set("diffuse", 0.9, 0.5, 0.25);
m.set("specular", 0.6, 0.6, 0.4);
m.set("emissive", 0.05, 0.2, 0.8);
m.set("emissivePower", 3.5);
m.set("specularExponent", 250);
m.set("opacity", 0.35);
m.set("illumination", 7);
m.set("fresnelExp", 12.5);
m.set("fresnelMax", 0.8);
m.set("fresnelMin", 0.1);
m.set("roughness", 0.45);
m.set("metallic", 0.3);
m.set("anisotropy", 0.6);
m.set("specularWorkflow", false);
m.set("textureScale", 2.5, 0.75);
m.set("classId", 12);
m.set("instanceId", 345);
row(1);
// Values C++ ignores, and values that are not finite: each call throws and
// leaves the material unchanged.
const before = m.values().row;
for (const [name, ...v] of [["ambient", 1.5, 0, 0], ["diffuse", -0.1, 0, 0], ["specular", 0, 2, 0],
    ["emissive", 0, 0, -1], ["specularExponent", 1001], ["opacity", 1.2], ["illumination", 11],
    ["illumination", -1], ["illumination", 2.5], ["emissivePower", NaN], ["fresnelMax", NaN],
    ["classId", -1], ["classId", 65536], ["textureScale", Infinity, 1]]) {
    assert.throws(() => m.set(name, ...v), RangeError, name);
}
assert.throws(() => m.set("glossiness", 1), RangeError);
assert.deepEqual(m.values().row, before);
row(2);
m.set("fresnelExp", 0.2);
m.set("fresnelMax", 1.7);
m.set("fresnelMin", -0.4);
m.set("roughness", 0);
m.set("metallic", 3);
m.set("anisotropy", -2);
row(3);
m.set("fresnelExp", 5000);
m.set("roughness", 2);
m.set("metallic", -1);
m.set("anisotropy", 1.5);
m.set("specularExponent", 0);
m.set("opacity", 0);
m.set("illumination", 0);
m.set("illumination", 10);
row(4);
m.set("bsdf", "HAPKE");
m.setHapkeParameters(0.3, 0.25, 0.6, 1.1, 0.06, 0.4, 0.35);
row(5);
m.set("bsdf", "VDBVOL");
assert.throws(() => m.setHapkeParameters(NaN, 0, 0, 0, 0, 0, 0), RangeError);
assert.throws(() => m.set("bsdf", "PHONG"), RangeError);
row(6);
m.set("emissivePower", -1.5);
m.set("specularExponent", 1000.00001);
m.set("opacity", 1.00000001);
m.set("ambient", 1.00000001, 0.5, -1e-50);
row(7);
assert.equal(m.values().bsdf, "VDBVOL");
m.set("bsdf", "HAPKE");
assert.equal(m.values().useHapke, false);
m.set("bsdf", "VDBVOL");
assert.deepEqual(bsdfTypes, ["DIFFUSE", "SPECULAR", "DIELECTRIC", "GLOSSY", "SIMPLEPRINCIPLED", "PRINCIPLED", "HAPKE",
    "RETROREFLECTIVE", "VDB", "VDBHAPKE", "VDBVOL"]);
for (const [i, name] of bsdfTypes.entries()) {
    m.set("bsdf", name);
    assert.equal(m.values().row[27], i);
}
m.set("bsdf", "VDBVOL");
assert.equal(m.values().hapke.roughness, Math.fround(0.35));
assert.equal(rows.length, expected.length);
// Single precision values agree to the bit.
rows.forEach((r, i) => assert.deepEqual(r, expected[i], `row ${i}`));
const v = m.values();
assert.equal(v.illumination, 10);
assert.equal(v.specularWorkflow, false);
assert.deepEqual(v.textureScale, [2.5, 0.75]);

// Texture file names.
for (const map of textureMaps) assert.equal(m.texture(map), "");
m.setTexture("kd", "textures/bluewhite.png");
m.setTexture("ambientOcclusion", "ao.png");
assert.equal(m.texture("kd"), "textures/bluewhite.png");
assert.equal(m.texture("ambientOcclusion"), "ao.png");
assert.equal(m.texture("ks"), "");
assert.throws(() => m.setTexture("ks", ""), RangeError);
assert.throws(() => m.setTexture("ks", "x".repeat(4097)), RangeError);
assert.throws(() => m.setTexture("bump", "a.png"), RangeError);
m.setTexture("ks", "x".repeat(4096));
assert.equal(m.texture("ks").length, 4096);
assert.equal(m.texture("kd"), "textures/bluewhite.png");
m.reset();
assert.deepEqual([0, ...m.values().row], expected[0]);
assert.equal(m.texture("kd"), "");
assert.ok(m.memoryBytes() < 96 * 1024 * 1024);
console.log(`assets_material: ${rows.length} rows, largest error 0`);
