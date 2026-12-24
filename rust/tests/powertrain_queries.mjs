// The engine and transmission queries through Wasm against the same compiled table as
// rust/tests/powertrain_queries.rs (powertrain-queries.csv), with the same declared tolerances:
// parameters 1e-12 relative, the simple classes 1e-12 and the shaft classes 5e-11 relative to
// max(1, |value|), gears and template names exact. Rejected calls leave the state unchanged.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createPowertrain, createShaftCoupledSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = file => readFile(new URL(`../../data/vehicle/${file}.json`, import.meta.url), "utf8");
const PAIRS = await Promise.all([
    ["hmmwv/powertrain/HMMWV_EngineShafts", "hmmwv/powertrain/HMMWV_AutomaticTransmissionShafts"],
    ["sedan/powertrain/Sedan_EngineShafts", "sedan/powertrain/Sedan_ManualTransmissionShafts"],
    ["hmmwv/powertrain/HMMWV_EngineSimpleMap", "hmmwv/powertrain/HMMWV_AutomaticTransmissionSimpleMap"],
    ["hmmwv/powertrain/HMMWV_EngineSimple", "hmmwv/powertrain/HMMWV_AutomaticTransmissionSimpleCVT"],
].map(pair => Promise.all(pair.map(read))));
const lines = (await readFile(new URL("powertrain-queries.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(l => l.split(","));
const PARAMETER = 1e-12, SIMPLE = 1e-12, SHAFTS = 5e-11;
const close = (actual, expected, tolerance, what) => {
    const error = Math.abs(actual - expected) / Math.max(1, Math.abs(expected));
    assert.ok(error <= tolerance, `${what}: ${actual} vs ${expected}`);
    return error;
};
const FIELDS = ["gearRatio", "motorSpeed", "motorshaftTorque", "engineReactionTorque", "converterSlippage",
    "converterInputTorque", "converterOutputTorque", "converterOutputSpeed", "driveshaftTorque", "motorshaftSpeed",
    "transmissionReactionTorque"];
const MODES = ["forward", "neutral", "reverse"];
const manualGear = (step, gear) => step === 85 || step === 120 ? gear + 1 : step === 175 || step === 200 ? gear - 1 : gear;

async function install(pair) {
    const [engine, transmission] = PAIRS[pair];
    if (pair >= 2) return createPowertrain(module, engine, transmission);
    const system = await createShaftCoupledSystem(module, [0, 0, 0]);
    // SPARSE_QR in the generator has no Rust counterpart; ChSolverPSOR comes closest.
    system.world.setJointSolver("chrono-psor");
    const chassis = system.world.addBody({ mass: 1, fixed: true });
    return system.addShaftPowertrainAssembly(chassis, engine, transmission, { linearClutch: true });
}

const worst = [];
for (let pair = 0; pair < 4; pair++) {
    const p = await install(pair);
    const record = lines.find(r => r[0] === "0" && Number(r[1]) === pair);
    const t = p.templates();
    assert.equal(t.engine, record[2]);
    assert.equal(t.transmission, record[3]);
    assert.equal(t.hasTorqueConverter === null ? -1 : Number(t.hasTorqueConverter), Number(record[4]));
    assert.equal(t.hasClutch === null ? -1 : Number(t.hasClutch), Number(record[5]));
    const parameters = p.parameters();
    assert.equal(parameters.length, record.length - 6);
    parameters.forEach((v, k) => close(v, Number(record[6 + k]), PARAMETER, `pair ${pair} parameter ${k}`));
    const rows = lines.filter(r => r[0] === "1" && Number(r[1]) === pair).map(r => r.map(Number));
    assert.equal(rows.length, 260);
    const tolerance = pair < 2 ? SHAFTS : SIMPLE;
    const largest = Array(FIELDS.length).fill(0);
    let gear = 1;
    for (const [i, r] of rows.entries()) {
        const [throttle, clutch, speed, code] = r.slice(4, 8);
        if (pair >= 2) {
            p.synchronize(speed, throttle, MODES[code]);
        } else {
            if (code < 0) gear = manualGear(i, gear);
            p.synchronize({ throttle, clutch, driveshaftSpeed: speed, ...(code < 0 ? { gear } : { mode: MODES[code] }) });
            p.advance(0.01);
        }
        const q = p.queries();
        assert.equal(q.gear, r[8], `pair ${pair} gear at step ${i}`);
        FIELDS.forEach((f, k) => {
            largest[k] = Math.max(largest[k], close(q[f], r[9 + k], tolerance, `pair ${pair} ${f} step ${i}`));
        });
    }
    worst.push(largest);
}

// Rejections keep the state: the queries and a further step are those of an untouched assembly.
{
    const p = await install(0);
    p.synchronize({ throttle: 0.5, driveshaftSpeed: 10 });
    p.advance(0.01);
    const before = p.queries();
    for (const bad of [{ throttle: 2 }, { throttle: NaN }, { clutch: -1 }, { driveshaftSpeed: Infinity },
        { mode: "park" }, { gear: -3 }, { gear: 1.5 }]) {
        assert.throws(() => p.synchronize({ throttle: 0.5, driveshaftSpeed: 10, ...bad }), RangeError);
        assert.deepEqual(p.queries(), before);
    }
    for (const dt of [0, -1, NaN, Infinity]) {
        assert.throws(() => p.advance(dt), RangeError);
        assert.deepEqual(p.queries(), before);
    }
    const simple = await install(2);
    simple.synchronize(10, 0.5, "forward");
    const q = simple.queries();
    assert.throws(() => simple.synchronize(NaN, 0.5), RangeError);
    assert.throws(() => simple.synchronize(10, 1.5), RangeError);
    assert.deepEqual(simple.queries(), q);
    // A manual transmission refuses a drive mode and keeps its state.
    const manual = await install(1);
    manual.synchronize({ throttle: 0.2, driveshaftSpeed: 5 });
    manual.advance(0.01);
    const kept = manual.queries();
    assert.throws(() => manual.synchronize({ throttle: 0.2, mode: "reverse" }), RangeError);
    assert.deepEqual(manual.queries(), kept);
    assert.deepEqual(p.queries(), before);
}
// Raw exports without an assembly report nothing and keep the memory.
{
    const raw = (await WebAssembly.instantiate(module, {})).exports;
    const start = raw.memory.buffer.byteLength;
    for (let i = 0; i < 1000; i++) {
        assert.equal(raw.shaft_assembly_sync(0, 0, -2, 0, 2), 0);
        assert.equal(raw.shaft_assembly_advance(0.01), 0);
        assert.ok(Number.isNaN(raw.shaft_assembly_query(0)));
        assert.equal(raw.shaft_assembly_templates(), -1);
        assert.equal(raw.shaft_assembly_parameters(), 0);
        assert.equal(raw.shaft_assembly_install(0, 0), 0);
        assert.ok(Number.isNaN(raw.power_query(0)));
        assert.equal(raw.power_templates(), -1);
        assert.equal(raw.power_parameters(), 0);
    }
    assert.equal(raw.memory.buffer.byteLength, start);
    assert.ok(start <= 96 * 2 ** 20);
}
console.log("powertrain queries largest errors", worst.map(w => Math.max(...w).toPrecision(2)).join(" "));
