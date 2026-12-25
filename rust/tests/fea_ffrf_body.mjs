// Replay fea-ffrf-body.{csv,txt} and fea-ffrf-body-history.txt (ChFfrfBody.h, ChFfrfHistoryWriter.h) through
// WebAssembly; see fea_ffrf_body.rs for the tolerances.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFfrfBody } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const EVALUATION_TOLERANCE = 1e-12, STEP_TOLERANCE = 1e-11;
const fixture = name => readFile(new URL(name, import.meta.url), "utf8");
const rows = new Map();
for (const line of (await fixture("fea-ffrf-body.csv")).trim().split("\n")) {
    const [m, code, ...v] = line.split(",").map(Number);
    const key = `${m},${code}`;
    if (!rows.has(key)) rows.set(key, []);
    rows.get(key).push(v);
}
const row = (m, code) => rows.get(`${m},${code}`)[0];
const texts = new Map((await fixture("fea-ffrf-body.txt")).trim().split("\n").map(l => l.split("\t")));
let worst = 0;
function compare(label, actual, expected, tolerance, floor = 0) {
    assert.equal(actual.length, expected.length, label);
    const scale = Math.max(floor, 1e-300, ...expected.map(Math.abs));
    for (let i = 0; i < actual.length; i++) {
        const e = Math.abs(actual[i] - expected[i]) / scale;
        assert.ok(e <= tolerance, `${label}[${i}]: ${e}`);
        worst = Math.max(worst, e);
    }
}
const documents = [await fixture("fea-ffrf-body-xyz.json"), await fixture("fea-ffrf-body-rot.json")];
async function initialized(m) {
    const body = await createFfrfBody(module, { text: documents[m], gravity: [0.3, -9.81, 0.5] });
    const init = row(m, 0), nd = body.numCoordinatesModal;
    body.initialize({ frame: { position: init.slice(0, 3), rotation: init.slice(3, 7) }, linearVelocity: init.slice(7, 10),
        angularVelocity: init.slice(10, 13), elastic: init.slice(13, 13 + nd), elasticVelocity: init.slice(13 + nd, 13 + 2 * nd) });
    return body;
}
// Each step of the states from the compiled state before it.
function steps(body, states, history = null) {
    const np = body.numPositions, nv = body.numVelocities;
    for (let k = 1; k < states.length; k++) {
        const s = states[k - 1];
        body.scatter({ time: s[1], x: s.slice(2, 2 + np), v: s.slice(2 + np, 2 + np + nv), a: new Array(nv).fill(0), reactions: s.slice(2 + np + nv) });
        if (history && (k - 1) % 10 === 0) history.write(s[1]);
        const forces = Math.max(...body.evaluate().force.map(Math.abs));
        body.step(1e-3, { recoverySpeed: 0.6 });
        const after = states[k], state = body.state();
        assert.ok(Math.abs(state.time - after[1]) < 1e-15);
        compare(`step ${k} x`, state.x, after.slice(2, 2 + np), STEP_TOLERANCE);
        compare(`step ${k} v`, state.v, after.slice(2 + np, 2 + np + nv), STEP_TOLERANCE);
        compare(`step ${k} reactions`, state.reactions, after.slice(2 + np + nv), STEP_TOLERANCE, forces);
    }
}
for (const m of [0, 1]) {
    const body = await initialized(m);
    body.resetEvaluationStatistics();
    body.evaluate();
    body.evaluate();
    const e = body.evaluate(true);
    const positions = Math.max(...body.boundaryNodes().map(n => Math.hypot(...n.position)));
    compare("q", e.q, row(m, 2), EVALUATION_TOLERANCE, positions);
    for (const [name, code] of [["qd", 3], ["z", 4], ["conv", 5], ["force", 6], ["R", 9]]) compare(name, e[name], row(m, code), EVALUATION_TOLERANCE);
    for (const [name, code] of [["B", 10], ["Mz", 11], ["mass", 12], ["jac", 13], ["stiffness", 14]]) compare(name, e[name], row(m, code).slice(2), EVALUATION_TOLERANCE);
    const qScale = Math.max(...e.q.map(Math.abs)), qdScale = Math.max(...e.qd.map(Math.abs));
    e.constraint.forEach((c, i) => assert.ok(Math.abs(c - row(m, 7)[i]) <= 1e-12 * qScale, "constraint"));
    e.constraintRate.forEach((c, i) => assert.ok(Math.abs(c - row(m, 8)[i]) <= 1e-12 * qdScale, "constraint_rate"));
    compare("local speed", body.localSpeed(), row(m, 15), EVALUATION_TOLERANCE);
    const statistics = body.evaluationStatistics();
    assert.deepEqual([statistics.requests, statistics.evaluations, statistics.tangents], row(m, 16));
    const f = body.frame();
    compare("frame", [...f.position, ...f.rotation], row(m, 17), EVALUATION_TOLERANCE);
    assert.deepEqual([body.numCoordinatesModal, body.numCoordinates, body.numPositions, body.numVelocities, 6], row(m, 18));
    // Twenty steps, each restarted from the compiled state of the row before.
    const states = rows.get(`${m},1`), np = body.numPositions, nv = body.numVelocities;
    const history = m === 1 ? body.historyWriter() : null;
    steps(body, states, history);
    if (history) {
        const s = states[20];
        body.scatter({ time: s[1], x: s.slice(2, 2 + np), v: s.slice(2 + np, 2 + np + nv), a: new Array(nv).fill(0), reactions: s.slice(2 + np + nv) });
        history.write(s[1]);
        const text = history.close().trim().split("\n"), expected = (await fixture("fea-ffrf-body-history.txt")).trim().split("\n");
        assert.equal(text[0], expected[0]);
        assert.equal(text.length, expected.length);
        for (let i = 1; i < text.length; i++) compare("history", text[i].split(",").map(Number), expected[i].split(",").map(Number), EVALUATION_TOLERANCE);
    }
}

// Loads on every boundary node: the residuals and five steps under them.
for (const m of [0, 1]) {
    const body = await initialized(m);
    const states = rows.get(`${m},22`), np = body.numPositions, nv = body.numVelocities, s = states[0], width = m === 0 ? 3 : 6;
    const loads = row(m, 19);
    for (let i = 0; i < loads.length / width; i++) {
        const load = loads.slice(width * i, width * i + width);
        body.setBoundaryLoad(i, { force: load.slice(0, 3), ...(m === 1 ? { torque: load.slice(3) } : {}) });
    }
    body.scatter({ time: s[1], x: s.slice(2, 2 + np), v: s.slice(2 + np, 2 + np + nv), a: new Array(nv).fill(0), reactions: s.slice(2 + np + nv) });
    assert.throws(() => body.setBoundaryLoad(0, { force: [NaN, 0, 0] }), RangeError);
    assert.throws(() => body.setBoundaryLoad(loads.length / width, {}), /unknown node/);
    if (m === 0) assert.throws(() => body.setBoundaryLoad(0, { torque: [1, 0, 0] }), /node without rotations/);
    assert.throws(() => body.loadResidualF(NaN), RangeError);
    // The compiled call adds to a vector of ones.
    compare("F", body.loadResidualF(0.7).map(x => 1 + x), row(m, 20), EVALUATION_TOLERANCE);
    compare("applied", body.loadResidualFApplied(0.7).map(x => 1 + x), row(m, 21), 1e-15);
    steps(body, states);
}

// Timed evaluations: reading n of the clock is n (n + 1) / 2 seconds, so the interval after it takes n + 1 seconds.
{
    let n = 0, time = 0n, broken = false;
    const now = () => {
        if (broken) throw new Error("clock");
        const t = time;
        time += BigInt(++n) * 1000000000n;
        return t;
    };
    const body = await createFfrfBody(module, { text: documents[1], gravity: [0, 0, -9.81], now });
    const times = () => { const s = body.evaluationStatistics(); return [s.lookup, s.mapping, s.invariants, s.projection, s.tangent]; };
    body.evaluate(true);
    assert.deepEqual([n, ...times()], [0, 0, 0, 0, 0, 0]);
    body.setGravity([0, 0, -1]);
    body.resetEvaluationStatistics({ timeEvaluation: true });
    body.evaluate(true);
    assert.deepEqual(times(), [1, 2, 3, 4, 5]);
    body.evaluate(true);
    assert.deepEqual(times(), [8, 2, 3, 4, 5]);
    // An evaluation that its clock interrupts is dropped, and the next one starts again.
    body.setGravity([0, 0, -2]);
    broken = true;
    assert.throws(() => body.evaluate(), /clock/);
    broken = false;
    body.evaluate();
    assert.deepEqual(times(), [17, 12, 14, 16, 5]);
    body.step(1e-3);
    assert.deepEqual(times(), [17, 12, 14, 16, 5]);
    body.resetEvaluationStatistics();
    body.evaluate();
    assert.deepEqual([n, ...times()], [13, 0, 0, 0, 0, 0]);
}

// Refusals, with the body unchanged after each.
const message = f => { try { f(); return "ok"; } catch (e) { return e.message; } };
const body = await createFfrfBody(module, { text: documents[0] });
const nd = body.numCoordinatesModal, nq = body.numCoordinates;
const before = body.state();
const zeros = n => new Array(n).fill(0);
assert.equal(message(() => body.setState({ rotation: [1, 0.1, 0, 0] }, zeros(nd), zeros(6 + nd), zeros(6 + nd))), texts.get("state_quaternion"));
assert.equal(message(() => body.setState({}, zeros(nd + 1), zeros(6 + nd), zeros(6 + nd))), texts.get("state_eta"));
assert.equal(message(() => body.setState({}, zeros(nd), zeros(5 + nd), zeros(6 + nd))), texts.get("state_velocity"));
assert.equal(message(() => body.initialize({ elastic: zeros(nd + 1) })), texts.get("elastic_size"));
assert.equal(message(() => body.initialize({ elastic: [1e-3, ...zeros(nq - 1)] })), texts.get("mean_axes"));
assert.equal(message(() => body.loadLumpedMass()), texts.get("lumped_mass"));
assert.equal(message(() => body.clone()), texts.get("clone"));
assert.equal(message(() => body.archiveOut()), "FFRF serialization would omit reduced data and boundary references");
assert.equal(message(() => body.archiveIn()), "FFRF deserialization cannot restore reduced data and boundary references");
assert.equal(message(() => body.step(-1)), "FFRF step failed: invalid step, singular system or nonfinite state");
assert.deepEqual(body.state(), before);
// Nonfinite values are refused by the JavaScript wrapper; through the exports they reach the body, which refuses them
// with the C++ messages and stays as it was.
const wasm = (await WebAssembly.instantiate(module, {})).exports;
const put = bytes => { const at = wasm.input_buffer(bytes.length) >>> 0; new Uint8Array(wasm.memory.buffer, at, bytes.length).set(bytes); };
const encoded = new TextEncoder().encode("m" + documents[0]);
put(encoded);
assert.ok(wasm.ffrf_component_read(1, encoded.length - 1) > 0 && wasm.ffrf_body_create() > 0);
const raw = values => { const at = wasm.mesh_values(values.length) >>> 0; new Float64Array(wasm.memory.buffer, at, values.length).set(values); };
const rawError = () => { const n = wasm.ffrf_reduction_error(); return new TextDecoder().decode(new Uint8Array(wasm.memory.buffer, wasm.surface_bytes() >>> 0, n)); };
// Without a tangent the stiffness is empty: 0 with an empty message, and DATA as it was.
raw([7.5]);
const evaluate = () => { let more = 1; for (let start = 1; more === 1; start = 0) more = wasm.ffrf_body_evaluate(0, start, 0n); return more; };
assert.equal(wasm.ffrf_body_get(0), 0);
assert.equal(rawError(), "FFRF evaluation is missing");
assert.equal(evaluate(), 2);
assert.equal(wasm.ffrf_body_get(12), 0);
assert.equal(wasm.ffrf_reduction_error(), 0);
assert.equal(new Float64Array(wasm.memory.buffer, wasm.output_buffer() >>> 0, 1)[0], 7.5);
assert.equal(wasm.ffrf_body_get(99), 0);
assert.ok(wasm.ffrf_reduction_error() > 0);
// A change of the state between the parts of an evaluation is refused.
assert.ok(wasm.ffrf_body_gravity(0, 0, -3));
assert.equal(wasm.ffrf_body_evaluate(0, 1, 0n), 1);
assert.ok(wasm.ffrf_body_gravity(0, 0, -4));
assert.equal(wasm.ffrf_body_evaluate(0, 0, 0n), 0);
assert.equal(rawError(), "FFRF state changed during an evaluation");
assert.equal(evaluate(), 2);
// A NaN recovery speed is refused, not read as "no clamp", and the body keeps its state.
{
    const count = wasm.ffrf_body_state();
    const before = Array.from(new Float64Array(wasm.memory.buffer, wasm.output_buffer() >>> 0, count));
    assert.equal(wasm.ffrf_body_step(1e-3, NaN), 0);
    assert.equal(rawError(), "FFRF step recovery speed is NaN");
    assert.equal(wasm.ffrf_body_state(), count);
    assert.deepEqual(Array.from(new Float64Array(wasm.memory.buffer, wasm.output_buffer() >>> 0, count)), before);
    assert.throws(() => body.step(1e-3, { recoverySpeed: NaN }), RangeError);
}
raw([NaN, 0, 0, 1, 0, 0, 0, ...zeros(nd), ...zeros(12 + 2 * nd)]);
assert.equal(wasm.ffrf_body_set_state(nd, 6 + nd, 6 + nd), 0);
assert.equal(rawError(), texts.get("state_position"));
raw([0, 0, 0, 1, 0, 0, 0, ...zeros(nd), ...zeros(6 + nd), Infinity, ...zeros(5 + nd)]);
assert.equal(wasm.ffrf_body_set_state(nd, 6 + nd, 6 + nd), 0);
assert.equal(rawError(), texts.get("state_acceleration"));
raw([0, 0, 0, 1, 0, 0, 0, ...zeros(6), nd, NaN, ...zeros(nd - 1), 0]);
assert.equal(wasm.ffrf_body_initialize(), 0);
assert.equal(rawError(), texts.get("elastic_nonfinite"));
body.forceToRest();
// IntStateGetIncrement: a frame translation gives that difference in the frame block of dv and zero elsewhere; a
// wrong length or a nonfinite value is refused.
{
    const { x } = body.state();
    const xNew = x.slice();
    const frame = body.numPositions - body.numCoordinatesModal - 7;
    xNew[frame] += 0.5;
    const dv = body.stateGetIncrement(xNew, x);
    const at = body.numVelocities - body.numCoordinatesModal - 6;
    assert.deepEqual(dv, dv.map((_, i) => (i === at ? xNew[frame] - x[frame] : 0)));
    assert.equal(dv.length, body.numVelocities);
    assert.throws(() => body.stateGetIncrement(xNew.slice(1), x), RangeError);
    // A nonfinite value stops in the wrapper; Body::state_get_increment refuses it too (fea_ffrf_body.rs).
    xNew[0] = NaN;
    assert.throws(() => body.stateGetIncrement(xNew, x), RangeError);
}
// The constructor refusals that a component file can carry, each from an edited copy of the compiled model.
const edited = async (label, edit) => {
    const broken = JSON.parse(documents[0]);
    edit(broken.model, broken.model.M0.data.length ** 0.5);
    await assert.rejects(createFfrfBody(module, { text: JSON.stringify(broken) }), { message: texts.get(label) }, label);
};
await edited("mean_axis_row", m => { m.Gamma.data = m.Gamma.data.map((x, i) => (i % 6 === 2 ? 0 : x)); });
await edited("mean_axis_rank", m => { m.Gamma.data = m.Gamma.data.map((x, i, d) => (i % 6 === 5 ? 2 * d[i - 1] : x)); });
await edited("mass", (m, n) => { for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) m.M0.data[i * n + j] *= -1; });
await edited("gyration", (m, n) => { for (let i = 3; i < 6; i++) for (let j = 3; j < 6; j++) m.M0.data[i * n + j] = 0; });
await edited("rbar_symmetry", m => { m.Rbar.data[1] += 1e-3 * Math.hypot(...m.Rbar.data); });
// The history text is bounded at 16 MiB (MAX_HISTORY_BYTES): rows are added until one would pass the limit; that
// row is refused with the text kept, and the instance stays below 96 MiB.
{
    const historyLimit = 16 << 20;
    assert.equal(wasm.ffrf_history(0, 0), 1);
    let rows = 0;
    while (wasm.ffrf_history(1, rows * 1e-3) === 1) rows++;
    assert.equal(rawError(), `FFRF history text would exceed ${historyLimit} bytes, the limit of this port`);
    const size = wasm.ffrf_history(2, 0);
    const text = new TextDecoder().decode(new Uint8Array(wasm.memory.buffer, wasm.surface_bytes() >>> 0, size));
    const lines = text.split("\n");
    assert.equal(lines.length, rows + 2);
    // Rows differ by a few digits, so the refused row is compared with twice the longest row (the exact boundary is
    // tested natively in fea_ffrf_body.rs, bounds_the_history_text).
    const longest = lines.reduce((m, l) => Math.max(m, l.length + 1), 0);
    assert.ok(size <= historyLimit && size + 2 * longest > historyLimit, `${size} bytes, ${rows} rows`);
    assert.ok(wasm.memory.buffer.byteLength < 96 << 20, `memory ${wasm.memory.buffer.byteLength}`);
}
console.log(`fea_ffrf_body: 2 models, 40 steps, largest relative error ${worst.toExponential(2)}`);
