// The tables of archive_functions.rs through Wasm: every class of chrono/functions is read
// from the archives of the compiled classes, written back byte for byte and sampled.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createArchivedFunction, loadFunctionArchive } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2]));
const TABLES = [
    ["archive-laws.csv", "ChFunction", 30],
    ["archive-graphs.csv", "ChFunction", 21],
    ["archive-position-laws.csv", "ChFunctionPosition", 10],
    ["archive-rotation-laws.csv", "ChFunctionRotation", 19],
];

async function cases(table, count) {
    const all = new Map();
    const text = await readFile(new URL(table, import.meta.url), "utf8");
    for (const line of text.trimEnd().split("\n")) {
        const [kind, name] = line.split(",", 2);
        const rest = line.slice(kind.length + name.length + 2);
        if (!all.has(name)) all.set(name, { name, text: "", stream: null, write: "", samples: [], refused: [] });
        const c = all.get(name);
        if (kind === "json") c.text += rest.slice(rest.indexOf(",") + 1) + "\n";
        else if (kind === "binary") c.stream = Uint8Array.from(rest.match(/../g), h => parseInt(h, 16));
        else if (kind === "write") c.write = rest;
        else if (kind === "sample") c.samples.push(rest.split(",").map(x => (x.endsWith("nan") ? NaN : Number(x))));
        else if (kind === "refused") c.refused.push(rest);
    }
    assert.equal(all.size, count);
    return all;
}

// The bound of a column, as in archive_functions.rs. A rotation curve is differenced twice
// with a step of 1e-4. A function of functions is differenced with the step h = 4e-6 of
// ChFunction::GetDer, whose weights sum to 8 / (2 h) = 1e6: the last bit of a sine or
// power near 10 (2e-15), which depends on the math library, grows by 1e6 per derivative.
// The module holds its own math library, so that these errors are the same on every host:
// the bounds are ten times the largest. The third derivative of such a function is noise in
// the compiled class too.
function bound(c, column) {
    if (/^rotation-(abc|bspline|squad)/.test(c.name) && column >= 4) return column < 7 ? 4e-11 : 2e-7;
    if (/^(repeat|operator|derivative)/.test(c.name) && /ChFunctionSine|"POW"/.test(c.text)) return [1e-12, 4e-10, 7e-5, 30][column];
    return 1e-12;
}

let archives = 0, samples = 0;
const worst = new Map();
const failures = [];
for (const [table, family, count] of TABLES) {
    for (const c of (await cases(table, count)).values()) {
        if (c.write !== "ok") {
            if (c.text) await assert.rejects(loadFunctionArchive(module, c.text, { family }), /'m_operand_fun' is a null pointer/);
            continue;
        }
        const law = await loadFunctionArchive(module, c.stream, { family });
        assert.equal(law.family, family);
        assert.ok(c.text.includes(`"${law.className}"`));
        assert.equal(law.json({ compiledQuirks: true }), c.text);
        assert.deepEqual(law.binary({ compiledQuirks: true }), c.stream);
        const again = await loadFunctionArchive(module, law.json(), { family });
        assert.equal(again.json(), law.json().replaceAll("-0,", "0,"));
        assert.equal((await loadFunctionArchive(module, law.binary({ longBytes: 4 }), { family, longBytes: 4 })).json(), law.json());
        archives++;
        if (/^rotation.*-knots$/.test(c.name)) continue; // the archive has no knots
        for (const [, x, ...values] of c.samples) {
            const [ours] = law.sample([x], { compiledQuirks: true });
            assert.equal(ours.length, values.length);
            ours.forEach((a, k) => {
                const error = Math.abs(a - values[k]) / Math.max(1, Math.abs(values[k]));
                if (!(error <= bound(c, k))) failures.push(`${table} ${c.name} at ${x}, column ${k}: ${a} vs ${values[k]}`);
                worst.set(bound(c, k), Math.max(worst.get(bound(c, k)) ?? 0, error));
            });
            samples++;
        }
    }
}
if (failures.length) console.log(failures.length, failures.slice(0, 40).join("\n"));
assert.equal(failures.length, 0);
assert.equal(archives, 78);

// The members by name, with a shared operand, give the archive of the compiled class.
const graphs = await cases("archive-graphs.csv", 21);
const ramp = { type: "ChFunctionRamp", m_y0: 0.25, m_ang_coeff: 1.5 };
const product = { type: "ChFunctionOperator", m_first_fun: ramp, m_second_fun: ramp, operation_type: "MUL" };
const sum = await createArchivedFunction(module, { type: "ChFunctionOperator", m_first_fun: product, m_second_fun: product, operation_type: "ADD" });
assert.equal(sum.json(), graphs.get("operator-shared").text);

const position = await cases("archive-position-laws.csv", 10);
const line = await loadFunctionArchive(module, position.get("position-line").text, { family: "ChFunctionPosition" });
assert.deepEqual(line.line(), { start: [1, 2, 3], end: [-1, 0.5, 4], closed: false });
assert.equal((await line.spaceFunction()).className, "ChFunctionSine");
const before = line.sample([0.3]);
line.update(0.3); // ChFunctionPosition::Update does nothing
assert.deepEqual(line.sample([0.3]), before);
assert.throws(() => line.update(NaN), RangeError);
const xyz = await loadFunctionArchive(module, position.get("position-xyz").text, { family: "ChFunctionPosition" });
assert.equal(xyz.line(), null);
assert.equal(await xyz.spaceFunction(), null);

const rotation = await cases("archive-rotation-laws.csv", 19);
const turn = name => loadFunctionArchive(module, rotation.get(name).text, { family: "ChFunctionRotation" });
const abc = await turn("rotation-abc-zyx");
assert.deepEqual(
    [await abc.functionAngleA(), await abc.functionAngleB(), await abc.functionAngleC()].map(f => f.className),
    ["ChFunctionSine", "ChFunctionRamp", "ChFunctionPoly"],
);
assert.equal(abc.rotationRepresentation(), "CARDAN_ANGLES_ZYX");
assert.equal(await abc.functionAngle(), null);
const orientation = abc.sample([0.3]);
abc.update(0.3); // ChFunctionRotation::Update does nothing
assert.deepEqual(abc.sample([0.3]), orientation);
const axis = await turn("rotation-axis");
assert.equal((await axis.functionAngle()).className, "ChFunctionSine");
assert.equal(axis.rotationRepresentation(), null);
for (const name of ["rotation-bspline-closed", "rotation-squad-closed"])
    assert.equal((await (await turn(name)).spaceFunction()).sample([0.5])[0][0], 0.3125);
assert.match((await turn("rotation-setpoint-override")).json(), /"OVERRIDE"/);

// Rejections name what is wrong, and an object stays as it was.
const text = graphs.get("repeat").text;
await assert.rejects(loadFunctionArchive(module, text.replace("ChFunctionRepeat", "ChFunctionNone")), /Class ChFunctionNone not registered/);
await assert.rejects(loadFunctionArchive(module, text, { family: "ChFunctionRotation" }), /a ChFunctionRepeat is no ChFunctionRotation/);
await assert.rejects(loadFunctionArchive(module, graphs.get("repeat").stream.slice(0, -1)), RangeError);
await assert.rejects(loadFunctionArchive(module, text, { family: "ChFunctionSine" }), RangeError);
await assert.rejects(createArchivedFunction(module, { type: "ChFunctionRamp", m_y0: 1 }), /Cannot find 'm_ang_coeff'/);
await assert.rejects(createArchivedFunction(module, { type: "ChFunctionFillet3", m_width: 0, m_val_start: 0, m_val_end: 1, m_der_start: 0, m_der_end: 0 }), /cannot have these values/);
const kept = sum.json();
assert.throws(() => sum.sample([NaN]), RangeError);
assert.throws(() => sum.binary({ longBytes: 5 }), RangeError);
assert.equal(sum.json(), kept);

// Limits: the largest accepted input and one above it, below 96 MiB of memory.
const instance = await WebAssembly.instantiate(module, {});
const wasm = (instance.exports ?? instance.instance.exports);
function run(kind, input) {
    const bytes = new TextEncoder().encode(JSON.stringify(input));
    const at = wasm.input_buffer(bytes.length) >>> 0;
    new Uint8Array(wasm.memory.buffer, at, bytes.length).set(bytes);
    const size = wasm.function_archive_run(kind);
    const out = new Uint8Array(wasm.memory.buffer, wasm.diagnostic_buffer() >>> 0, Math.abs(size));
    return size < 0 ? new TextDecoder().decode(out) : size;
}
const ChFunction = { family: "ChFunction" };
const constant = JSON.stringify({ fun: { _type: "ChFunctionConst", _object_ID: 1, m_constant: 2 } });
assert.equal(run(3, { ...ChFunction, members: constant, xs: Array(100000).fill(0.5) }), 3200000);
assert.equal(run(3, { ...ChFunction, members: constant, xs: Array(100001).fill(0.5) }), "more than 100000 samples");
const integral = n => JSON.stringify({ fun: {
    _type: "ChFunctionIntegral", _object_ID: 1, m_integrand_fun: { _type: "ChFunctionConst", _object_ID: 2, m_constant: 2 },
    m_integration_order: 1, m_offset: 0, m_x_start: 0, m_x_end: 1, m_num_samples: n } });
assert.ok(run(0, { ...ChFunction, members: integral(1000000) }) > 0);
assert.equal(run(0, { ...ChFunction, members: integral(1000001) }), "the integrals hold more than 1000000 values");
// Laws of several levels: a mirror of a mirror, and a sum of the level below with itself.
let id = 0;
const law = (type, members) => ({ _type: type, _object_ID: ++id, ...members });
const reference = object => ({ _type: "", _reference_ID: object._object_ID });
const members = fun => ({ ...ChFunction, members: JSON.stringify({ fun }) });
const one = () => law("ChFunctionConst", { m_constant: 1 });
const add = (a, b) => law("ChFunctionOperator", { m_first_fun: a, m_second_fun: b, operation_type: "ADD" });
const mirrors = levels => {
    let f = one();
    for (let k = 1; k < levels; ++k) f = law("ChFunctionMirror", { m_operand_fun: f, m_mirror_axis: 1 });
    return members(f);
};
assert.ok(run(1, mirrors(48)) > 0);
assert.equal(run(1, mirrors(49)), "a graph of functions deeper than 48 levels");
const doubled = levels => {
    let f = one();
    for (let k = 0; k < levels; ++k) f = add(f, reference(f));
    return f;
};
assert.ok(run(1, members(doubled(15))) > 0);
assert.equal(run(1, members(doubled(16))), "a graph of functions with more than 1048576 evaluations in a sample");
// 15 (2^13 - 1) evaluations in a sample: 546 samples are below 2^26 evaluations.
const costly = doubled(12);
assert.equal(run(3, { ...members(costly), xs: Array(546).fill(0.5) }), 546 * 32);
assert.equal(run(3, { ...members(costly), xs: Array(547).fill(0.5) }), "the samples take more than 67108864 evaluations");
// All integrals of an archive share one limit of the work: 2 (2^13 - 1) for each value.
const integrals = n => {
    const table = integrand => law("ChFunctionIntegral", { m_integrand_fun: integrand, m_integration_order: 1, m_offset: 0,
        m_x_start: 0, m_x_end: 1, m_num_samples: n });
    let f = table(costly);
    for (let k = 1; k < 4; ++k) f = add(f, table(reference(costly)));
    return members(f);
};
assert.ok(run(0, integrals(256)) > 0);
assert.equal(run(0, integrals(257)), "the tables of the integrals take more than 16777216 evaluations");
// A polynomial that fills a document of 1 MiB, and one byte more.
const poly = pad => {
    const head = '{"fun":{"_type":"ChFunctionPoly","_object_ID":1,"m_coeffs":[1';
    const n = 100000;
    return head + ",1".repeat(n) + "]" + " ".repeat((1 << 20) - head.length - 2 * n - 3 + pad) + "}}";
};
assert.ok(run(2, { ...ChFunction, members: poly(0) }) > 800000);
assert.match(run(2, { ...ChFunction, members: poly(1) }), /document/);
assert.equal(run(9, { ...ChFunction, members: constant }), "no such request");
const mib = wasm.memory.buffer.byteLength / 2 ** 20;
assert.ok(mib < 96, `${mib} MiB`);

console.log(`archive-functions: ${archives} archives, ${samples} samples, errors ${[...worst].map(([b, e]) => `${e.toExponential(1)} (${b})`).join(", ")}; ${mib} MiB`);
