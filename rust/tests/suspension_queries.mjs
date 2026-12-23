// Replay suspension-queries.csv through WebAssembly: addSuspension installs every template from its JSON file,
// suspensionQuery and suspensionInertia answer GetTemplateName, IsSteerable, IsIndependent, ReportSuspensionForce, the
// spring and shock getters, GetMass, GetCOMFrame, GetInertia and GetTransform. The native replay is suspension_queries.rs;
// the tolerances are the same.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createShaftCoupledSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const tol = {
    assembly: 1e-9, assemblyForce: 1e-6, position: 1e-6, velocity: 1e-3, force: 0.1, inertia: 1e-3,
};
const DT = 1e-3;
const LOADS = [0, 2000, -1000, 3500];
const LOCATION = [1.3, 0, 0.05];
const FILES = [
    "generic/suspension/RigidSuspension.json", "generic/suspension/RigidPinnedAxle.json",
    "citybus/suspension/CityBus_LeafspringAxle.json", "uaz/suspension/UAZBUS_RearLeafspringAxle.json",
    "citybus/suspension/CityBus_ToeLeafspringAxle.json", "mtv/suspension/FMTV_ToeBarLeafSpringAxle.json",
    "uaz/suspension/UAZBUS_RearSAELeafspringAxle.json", "uaz/suspension/UAZBUS_FrontSAELeafspringAxle.json",
    "generic/suspension/DeDionAxle.json", "generic/suspension/ToeBarDeDionAxle.json",
    "uaz/suspension/UAZBUS_RearPushPipeAxle.json", "uaz/suspension/UAZBUS_FrontPushPipeAxle.json",
    "gclass/suspension/G500_RearAxle.json", "gclass/suspension/G500_FrontAxle.json",
    "MAN/suspension/MAN_5t_RearSolidThreeLinkAxle.json", "MAN/suspension/MAN_5t_FrontSolidThreeLinkAxle.json",
    "generic/suspension/SolidAxle.json", "generic/suspension/HendricksonPRIMAXX.json",
    "generic/suspension/DoubleWishbone.json", "hmmwv/suspension/HMMWV_DoubleWishboneFront.json",
    "hmmwv/suspension/HMMWV_DoubleWishboneReducedFront.json", "generic/suspension/MacPhersonStrut.json",
    "variant:univ-unit", "generic/suspension/ThreeLinkIRS.json", "generic/suspension/SemiTrailingArm.json",
    "variant:arm-level",
];
const variants = {
    "arm-level": ["gator/json/Gator_SingleWishboneFront.json", '"Location Upright": [ 0, 0.48, -0.02 ]', '"Location Upright": [ 0, 0.48, 0 ]'],
    "univ-unit": ["generic/suspension/MultiLink.json", '"Universal Joint Axis Chassis": [-0.272, 0.962, 0.0]', '"Universal Joint Axis Chassis": [-0.28, 0.96, 0.0]'],
};
const qmul = (a, b) => [
    a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3], a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1], a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]];
const qaxis = (axis, angle) => [Math.cos(angle / 2), ...axis.map(v => v * Math.sin(angle / 2))];
const position = [0.7, -0.4, 0.3];
const orientation = qmul(qmul(qaxis([0, 0, 1], 0.4), qaxis([0, 1, 0], -0.05)), qaxis([1, 0, 0], 0.05));
const chassisFrame = { position, rotation: orientation };

const read = name => readFile(new URL("../../data/vehicle/" + name, import.meta.url), "utf8");
async function json(file) {
    if (!file.startsWith("variant:")) return read(file);
    const [source, old, replacement] = variants[file.slice(8)];
    const text = await read(source);
    assert.ok(text.includes(old));
    return text.replace(old, replacement);
}

const worst = {};
let context = "";
function check(name, error, tolerance) {
    assert.ok(error <= tolerance, `${context}: ${name} error ${error} above ${tolerance}`);
    if (!(worst[name] >= error)) worst[name] = error;
}

// Bodies are listed until the handle is out of range.
function count(read) {
    let n = 0;
    for (;;) {
        try { read(n); } catch (error) { assert.ok(error instanceof RangeError); return n; }
        n++;
    }
}

const table = (await readFile(new URL("suspension-queries.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(line => line.split(","));

async function stand(file) {
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const { world } = system;
    world.setJointSolver("bb");
    const chassis = world.addBody({ mass: 2000, position, fixed: true });
    world.setOrientation(chassis, orientation);
    const suspension = system.addSuspension(chassis, await json(file), LOCATION, [4, -6]);
    return { system, world, suspension };
}

function compareStep(rows, s, step) {
    const at = kind => rows.filter(r => r[1] === kind && Number(r[2]) === step);
    const assembly = step === 0;
    const [t, tf, ti, tv] = assembly ? [tol.assembly, tol.assemblyForce, tol.assembly, tol.assembly]
        : [tol.position, tol.force, tol.inertia, tol.velocity];
    const [row] = at("1");
    const p = s.system.suspensionInertia(s.suspension.handle, chassisFrame, LOCATION, { compiledQuirks: true });
    check("GetCOMFrame", Math.sqrt(p.com.reduce((s, v, i) => s + (v - Number(row[3 + i])) ** 2, 0)), t);
    p.inertia.flat().forEach((v, k) => check("GetInertia", Math.abs(v - Number(row[6 + k])), ti));
    p.transform.position.forEach((v, k) => check("GetTransform", Math.abs(v - Number(row[15 + k])), tol.assembly));
    p.transform.rotation.forEach((v, k) => check("GetTransform", Math.abs(v - Number(row[18 + k])), tol.assembly));
    for (const side of [0, 1]) {
        const q = s.system.suspensionQuery(s.suspension.handle, side);
        const expected = at("2").filter(r => Number(r[3]) === side);
        assert.equal(q.tsdas.length, expected.length, `${context}: ReportSuspensionForce`);
        for (const r of expected) {
            const e = q.tsdas.find(x => x.name === r[4]);
            assert.ok(e, `${context}: ${r[4]}`);
            check("force", Math.abs(e.force - Number(r[5])), tf);
            check("length", Math.abs(e.length - Number(r[6])), t);
            check("velocity", Math.abs(e.velocity - Number(r[7])), tv);
        }
        for (const r of at("3").filter(x => Number(x[3]) === side)) {
            const [f, l, third] = r.slice(5, 8).map(Number);
            const e = r[4] === "0" ? q.spring : q.shock;
            assert.ok(e, `${context}: getter`);
            check(r[4] === "0" ? "GetSpringForce" : "GetShockForce", Math.abs(e.force - f), tf);
            check(r[4] === "0" ? "GetSpringLength" : "GetShockLength", Math.abs(e.length - l), t);
            if (r[4] === "0") check("GetSpringDeformation", Math.abs(e.deformation - third), t);
            else check("GetShockVelocity", Math.abs(e.velocity - third), tv);
        }
    }
}

for (const [i, file] of FILES.entries()) {
    context = file;
    const rows = table.filter(r => Number(r[0]) === i);
    const s = await stand(file);
    const [head] = rows.filter(r => r[1] === "0");
    assert.equal(s.suspension.template, head[2], `${file}: GetTemplateName`);
    assert.equal(s.suspension.steerable, head[3] === "1");
    assert.equal(s.suspension.independent, head[4] === "1");
    check("GetTrack", Math.abs(s.suspension.track - Number(head[6])), tol.assembly);
    const compiled = s.system.suspensionInertia(s.suspension.handle, chassisFrame, LOCATION, { compiledQuirks: true });
    check("GetMass", Math.abs(compiled.mass - Number(head[5])), tol.assembly);
    compareStep(rows, s, 0);
    let step = 0;
    for (const load of LOADS) {
        for (let k = 0; k < 40; k++) {
            for (const id of s.suspension.spindles) s.world.applyForce(id, [0, 0, load]);
            s.system.step(DT);
            step++;
        }
        context = `${file} step ${step}`;
        compareStep(rows, s, step);
    }
}

// Rejections leave the world as it was: a bad file, a bad side, an unknown handle and the 65th suspension.
{
    const s = await stand(FILES[18]);
    const bodies = count(i => s.world.state(i));
    assert.throws(() => s.system.addSuspension(0, "{}", LOCATION, [0, 0]));
    const first = await read(FILES[0]);
    assert.throws(() => s.system.addSuspension(0, first, [NaN, 0, 0], [0, 0]));
    assert.throws(() => s.system.suspensionQuery(s.suspension.handle, 2));
    assert.throws(() => s.system.suspensionQuery(7, 0));
    assert.throws(() => s.system.suspensionInertia(s.suspension.handle, { position, rotation: [0, 0, 0, 0] }, LOCATION));
    assert.equal(count(i => s.world.state(i)), bodies);
    const plain = s.system.suspensionInertia(s.suspension.handle, chassisFrame, LOCATION);
    const quirks = s.system.suspensionInertia(s.suspension.handle, chassisFrame, LOCATION, { compiledQuirks: true });
    assert.deepEqual(plain, quirks);
    const text = first;
    for (let n = 1; n < 64; n++) s.system.addSuspension(0, text, [n, 0, 0], [0, 0]);
    const before = s.world.state(0);
    assert.throws(() => s.system.addSuspension(0, text, [99, 0, 0], [0, 0]));
    assert.deepEqual(s.world.state(0), before);
    assert.ok(s.system.suspensionQuery(63, 0));
    assert.throws(() => s.system.suspensionQuery(64, 0));
}
// The raw exports: unknown handles report nothing, a bad file installs nothing, and repeated calls keep the memory of
// one instance bounded.
{
    const raw = (await WebAssembly.instantiate(module, {})).exports;
    const max = 4294967295;
    assert.equal(raw.suspension_info(max), 0);
    assert.equal(raw.suspension_tsdas(0, 0), 0);
    assert.equal(raw.suspension_tsda_names(0, 5), -1);
    assert.equal(raw.suspension_inertia(0, true, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0), 0);
    assert.equal(raw.suspension_add(0, 0, 0, 0, 0, 0, -1), -1);
    const start = raw.memory.buffer.byteLength;
    for (let i = 0; i < 1000; ++i) assert.equal(raw.suspension_add(max, 0, 0, 0, 0, 0, -2), -1);
    assert.equal(raw.memory.buffer.byteLength, start);
    assert.ok(start <= 96 * 2 ** 20, `${start} bytes`);
}
console.log("suspension queries", Object.entries(worst).map(([k, v]) => `${k} ${v.toExponential(2)}`).join(", "));
