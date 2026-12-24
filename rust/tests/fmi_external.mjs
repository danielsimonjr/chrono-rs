// Replay rust/tests/fmi-external.csv through Wasm with the scenes and tolerance of
// fmi_external.rs: the lists and checks of ChExternalFmu on the Van der Pol FMUs (FMI 2.0 and
// 3.0) and the states and variables of 1754 steps to 1e-13 of max(1, |value|). der(v) after
// Initialize is not compared: the C++ unit leaves it uninitialized. Then rejections.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createExternalFmu } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("fmi-external.csv", import.meta.url), "utf8")).trim().split("\n").map(l => l.split(","));
const TOL = 1e-13;
const kinds = { states: "state", inputs: "input", real: "real", int: "int" };

for (const version of ["2", "3"]) {
    const fmu = await createExternalFmu(module, `vdp${version}`, { compiledQuirks: true });
    assert.equal(fmu.numStates, Number(rows.find(r => r[0] === "num" && r[1] === version)[2]));
    for (const [k, check] of Object.entries(kinds)) {
        assert.deepEqual(fmu.list(check), rows.filter(r => r[0] === "list" && r[1] === version && r[2] === k).map(r => r[3]), `FMI ${version} ${k}`);
    }
    for (const r of rows.filter(r => r[0] === "check" && r[1] === version)) {
        assert.equal(fmu.check(r[2], r[3]), r[4] === "1", `FMI ${version} ${r[2]} ${r[3]}`);
    }
    // Documented: FMI 3 string parameters get the FMI 2 checks.
    const documented = await createExternalFmu(module, `vdp${version}`);
    assert.equal(documented.check("string", "mu"), false);
    assert.deepEqual(documented.list("string"), []);
}

const scenes = [
    ["vdp2", 0.01, 1000, f => {
        f.setInitialCondition("x", 2.5);
        f.setRealParameterValue("mu", 1.5);
        f.setRealInputFunction("u", { amplitude: 1, rate: 1 });
    }],
    ["vdp3", 0.02, 400, f => {
        f.setInitialCondition("x", -1);
        f.setInitialCondition("v", 0.5);
        f.setRealParameterValue("mu", 0.3);
        f.setRealInputChFunction("u", { amplitude: 0.8, rate: 2 * Math.PI * 0.25, phase: 0.4 });
    }],
    ["vdp2", 0.005, 300, () => {}],
    ["vdp2", 0.01, 50, f => {
        f.setInitialCondition("x", 1);
        f.setInitialCondition("x", -0.5);
        f.setRealParameterValue("mu", 2);
        f.setRealParameterValue("mu", 0.4);
        f.setRealInputChFunction("u", { amplitude: 0.3, rate: 2 * Math.PI * 0.1 });
        f.setRealInputFunction("u", { amplitude: 1, rate: 1, phase: Math.PI / 2 });
        f.setRealInputFunction("u", { amplitude: 1, rate: 1 });
    }],
];
let worst = 0, count = 0;
for (const [index, [model, dt, steps, setup]] of scenes.entries()) {
    const fmu = await createExternalFmu(module, model, { compiledQuirks: true });
    setup(fmu);
    fmu.initialize();
    const version = model.at(-1);
    const mine = rows.filter(r => r[0] === "step" && r[1] === version && r[2] === String(index)).map(r => r.slice(3).map(Number));
    assert.equal(mine.length, steps + 1);
    for (const [k, r] of mine.entries()) {
        if (index === 2 && k === 101) fmu.setRealVariable("u", 0.7);
        let y;
        if (k === 0) y = fmu.initialStates();
        else { fmu.step(dt); y = fmu.states(); }
        const got = [k, fmu.time(), ...y, ...["x", "v", "der(x)", "der(v)", "u"].map(n => fmu.getRealVariable(n))];
        got.forEach((g, i) => {
            if (k === 0 && i === 7) return assert.equal(g, 0);
            const err = Math.abs(g - r[i]) / Math.max(1, Math.abs(r[i]));
            worst = Math.max(worst, err);
            assert.ok(err <= TOL, `scene ${index} step ${k} column ${i}: ${g} vs ${r[i]}`);
        });
        count++;
    }
    // Setters after Initialize are refused with the state unchanged.
    const before = [fmu.states(), fmu.time()];
    assert.throws(() => fmu.setInitialCondition("x", 1));
    assert.throws(() => fmu.setRealParameterValue("mu", 1));
    assert.throws(() => fmu.setRealInputFunction("u", {}));
    assert.throws(() => fmu.setIntParameterValue("mu", 1));
    assert.throws(() => fmu.setStringParameterValue("mu", "a"));
    assert.throws(() => fmu.initialize());
    assert.deepEqual([fmu.states(), fmu.time()], before);
}

// Rejections before Initialize, with nothing recorded; steps refused with the state unchanged.
const fmu = await createExternalFmu(module, "vdp2");
assert.throws(() => fmu.step(0.01));
assert.throws(() => fmu.setInitialCondition("mu", 1));
assert.throws(() => fmu.setInitialCondition("x", NaN));
assert.throws(() => fmu.setRealInputFunction("x", {}));
assert.throws(() => fmu.setIntParameterValue("mu", 1.5));
assert.throws(() => fmu.setStringParameterValue("nope", "a"));
fmu.initialize();
assert.deepEqual(fmu.states(), [2, 0]);
for (const dt of [0, -1, Infinity]) assert.throws(() => fmu.step(dt));
assert.throws(() => fmu.setRealVariable("mu", 3));
assert.throws(() => fmu.getRealVariable("nope"));
assert.deepEqual([fmu.states(), fmu.time(), fmu.getRealVariable("mu")], [[2, 0], 0, 1]);
await assert.rejects(createExternalFmu(module, "vdp4"));

// Repeated setters keep the first value in both modes.
for (const quirks of [false, true]) {
    const f = await createExternalFmu(module, "vdp2", { compiledQuirks: quirks });
    f.setInitialCondition("x", 1);
    f.setInitialCondition("x", -0.5);
    f.initialize();
    assert.equal(f.states()[0], 1);
}
// The raw export refuses an input law other than 0 (std::function) and 1 (ChFunctionSine), and
// a finite law whose parameters are not finite, before the name is looked up.
{
    const raw = (await WebAssembly.instantiate(module, {})).exports;
    assert.ok(raw.fmi_external_load(0, 0) >= 0);
    const name = text => {
        const bytes = new TextEncoder().encode(text);
        const at = raw.input_buffer(bytes.length) >>> 0;
        new Uint8Array(raw.memory.buffer, at, bytes.length).set(bytes);
    };
    for (const [kind, amplitude] of [[2, 1], [7, 1], [0, NaN]]) {
        name("u");
        assert.equal(raw.fmi_external_input(kind, amplitude, 1, 0, 0), 0, `law ${kind}`);
    }
    name("u");
    assert.equal(raw.fmi_external_input(1, 1, 1, 0, 0), 1);
}
console.log(`fmi-external: ${count} samples, largest relative error ${worst.toExponential(1)}`);
