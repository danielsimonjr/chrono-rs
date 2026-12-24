// Exercise mesh_step_rigid_stack directly, bypassing JavaScript validation.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const wasm = (await WebAssembly.instantiate(module, {})).exports;
const dt = 1 / 128;

function body(size, z, extra = []) {
    // Counts, local points, face, mass, inertia, position, quaternion and rates.
    return [3 + extra.length / 3, 1, -size, -size, 0, 2 * size, -size, 0, -size, 2 * size, 0,
        ...extra, 0, 1, 2, 8, 2, 2, 2, 0, 0, z, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0];
}

function invoke(packet, operation, ...args) {
    const ptr = wasm.mesh_values(packet.length);
    new Float64Array(wasm.memory.buffer, ptr, packet.length).set(packet);
    const size = operation(...args);
    if (size === -1) return size;
    return Array.from(new Float64Array(wasm.memory.buffer, wasm.output_buffer(), size));
}

function step(packet, bodies = 2, faces = 2, iterations = 4, delta = dt) {
    return invoke(packet, wasm.mesh_step_rigid_stack, delta, bodies, faces,
        3 / 32, 1 / 32, 1 / 64, 1 / 128, 1 / 256, 0.75, 1 / 256, iterations, 1, 1, 0);
}

function stepMargins(packet, bodies = 2, faces = 2) {
    return invoke(packet, wasm.mesh_step_rigid_stack_with_margins, dt, bodies, faces,
        1 / 256, 0.75, 1 / 256, 4, 1, 1, 0);
}

function stepFiltered(packet, filters, bodies = 2, faces = 2, iterations = 4, omega = 1) {
    return invoke([...packet, ...filters], wasm.mesh_step_rigid_stack_filtered, dt, bodies, faces,
        1 / 256, 0.75, 1 / 256, iterations, omega, 1, 0);
}

function stepFaceFiltered(packet, filters, bodies = 2, faces = 2, iterations = 4, omega = 1) {
    return invoke([...packet, ...filters], wasm.mesh_step_rigid_stack_face_filtered, dt, bodies, faces,
        1 / 256, 0.75, 1 / 256, iterations, omega, 1, 0);
}

function stepFaceMaterials(packet, filters, bodies = 2, faces = 2) {
    return invoke([...packet, ...filters], wasm.mesh_step_rigid_stack_face_materials, dt, bodies, faces,
        1 / 256, 0.75, 1 / 256, 4, 1, 1, 0);
}

function stepFaceMargins(packet, filters, bodies = 2, faces = 2) {
    return invoke([...packet, ...filters], wasm.mesh_step_rigid_stack_face_margins, dt, bodies, faces,
        1 / 256, 0.75, 1 / 256, 4, 1, 1, 0);
}

function stepFixed(packet, filters, fixed, bodies = 2, faces = 2) {
    return invoke([...packet, ...filters, ...fixed], wasm.mesh_step_rigid_stack_fixed, dt, bodies, faces,
        1 / 256, 0.75, 1 / 256, 4, 1, 1, 0);
}

function stepKinematic(packet, filters, prescribed, bodies = 2, faces = 2) {
    return invoke([...packet, ...filters, ...prescribed], wasm.mesh_step_rigid_stack_kinematic, dt, bodies, faces,
        1 / 256, 0.75, 1 / 256, 4, 1, 1, 0);
}

function stepCompliant(packet, filters, prescribed, faces = 2, stabilization = 0.75, iterations = 4) {
    return invoke([...packet, ...filters, ...prescribed], wasm.mesh_step_rigid_stack_compliant, dt, 2, faces,
        1 / 256, stabilization, 1 / 256, iterations, 1, 1, 0);
}

function stepCohesive(packet, filters, prescribed) {
    return invoke([...packet, ...filters, ...prescribed], wasm.mesh_step_rigid_stack_cohesive, dt, 2, 2,
        1 / 256, 0.75, 1 / 256, 4, 1, 1, 0);
}

function stepResistance(packet, filters, prescribed, faces = 2) {
    return invoke([...packet, ...filters, ...prescribed], wasm.mesh_step_rigid_stack_resistance, dt, 2, faces,
        1 / 256, 0.75, 1 / 256, 4, 1, 1, 0);
}

function stepResistanceLinked(packet, links, iterations = 4, tolerance = 0) {
    return invoke(packet, wasm.mesh_step_rigid_stack_resistance_linked, dt, 2, 2, links,
        1 / 256, 0.75, 1 / 256, iterations, 1, 1, tolerance);
}

// An unused vertex makes the two body records different lengths.
const lower = body(2, -3 / 16, [0, 0, 0]), upper = body(1, 0);
// The two deformable faces are followed by material pairs for both bodies and the skin.
const tail = [0, 1, 2, 3, 4, 5, 0.25, 0, 0.5, 0, 0.35, 0];
const input = [...lower, ...upper, ...tail];
const nodes = [
    [0, 0, 1 / 8], [1 / 4, 0, 1 / 8], [0, 1 / 4, 1 / 8],
    [1 / 32, 1 / 32, 3 / 16], [5 / 32, 1 / 32, 3 / 16], [1 / 32, 5 / 32, 3 / 16],
];

function setup(points = nodes) {
    assert.ok(wasm.mesh_reset(0, 0, 0));
    points.forEach((p, i) => assert.equal(wasm.mesh_node(...p, 0), i));
    points.forEach(([x, y, z], i) => {
        const anchor = wasm.mesh_node(x, y, z + 1, 1);
        assert.equal(wasm.mesh_bar(i, anchor, 0.25, 16, 400, 1 / 64), i);
        if (i >= 3) assert.ok(wasm.mesh_load(i, 0, 0, -8));
    });
}

function snapshot() {
    return [wasm.mesh_time(), ...nodes.map((_, i) => [
        ...Array.from({ length: 7 }, (_, j) => wasm.mesh_read_node(i, j)),
        ...Array.from({ length: 6 }, (_, j) => wasm.mesh_read_bar(i, j)),
    ])];
}

// Four horizontal layers touch at the swept surfaces. Only the top three
// nodes are loaded. All three contact arrays must carry nonzero reactions.
setup();
const first = step(input);
const start = lower.length + upper.length;
assert.equal(wasm.mesh_time(), dt);
assert.equal(first.length, start + 3 + 3 * (18 + 20 + 17));
assert.deepEqual(first.slice(start, start + 3), [3, 3, 3]);
assert.ok(first.every(Number.isFinite));
// Geometry, mass and inertia precede each set of 13 updated motion values.
assert.deepEqual(first.slice(0, lower.length - 13), lower.slice(0, -13));
assert.deepEqual(first.slice(lower.length, start - 13), upper.slice(0, -13));

let cursor = start + 3;
function interfaceForce(ids, vertices, height, friction) {
    const sum = [0, 0, 0];
    for (const [x, y] of vertices) {
        const point = [x, y, height];
        const header = [...ids, ...point, ...point, 0, 0, 1, 0];
        if (friction !== undefined) header.push(Math.fround(friction));
        for (const value of header) {
            assert.ok(first[cursor] === value, `field ${cursor}, got ${first[cursor]}, expected ${value}`);
            cursor++;
        }
        assert.ok(first[cursor + 2] > 0);
        for (let axis = 0; axis < 3; axis++) sum[axis] += first[cursor++];
    }
    return sum;
}
const support = interfaceForce([1, 0, 0, 1, 2], nodes.slice(0, 3), 3 / 32);
const internal = interfaceForce([0, 1, 2, 3, 4, 5], nodes.slice(3), 5 / 32, 0.35);
const pair = interfaceForce([0, 1, 0, 0], [[-1, -1], [2, -1], [-1, 2]], -3 / 32);
assert.equal(cursor, first.length);

// Forces act on the second body or triangle. At rest the bars exert no
// initial force, so only the applied and reported forces change momentum.
for (let axis = 0; axis < 3; axis++) {
    const momentum = i => wasm.mesh_read_node(i, 6) * wasm.mesh_read_node(i, 3 + axis);
    const layer = i => momentum(i) + momentum(i + 1) + momentum(i + 2);
    const balanced = (change, force) => assert.ok(Math.abs(change - dt * force) < 1e-13);
    balanced(8 * first[lower.length - 6 + axis], -pair[axis]);
    balanced(8 * first[start - 6 + axis], pair[axis] - support[axis]);
    balanced(layer(0), support[axis] - internal[axis]);
    balanced(layer(3), internal[axis] - (axis === 2 ? 24 : 0));
}

// Reject malformed packets after the first successful step. A failed call
// must leave the trajectory identical to one without the rejected calls.
const next = [...first.slice(0, start), ...tail];
const before = snapshot();
function reject(...args) {
    assert.equal(step(...args), -1);
    assert.deepEqual(snapshot(), before);
}
for (let i = 0; i < next.length; i++) {
    reject(next.slice(0, i));
    reject(next.with(i, NaN));
}
reject([...next, 0]);
// Even complete skin inputs cannot replace the required rigid body.
reject([...tail.slice(0, 6), ...tail.slice(-2)], 0);
reject(tail.slice(-2), 0, 0);
function square(size, z) {
    const record = body(size, z, [2 * size, 2 * size, 0]);
    record[1] = 2;
    record.splice(17, 0, 1, 3, 2);
    return record;
}
const base = square(8, -3 / 16), quad = square(1, 0);
for (const value of [-1, 1.5, 4, NaN]) {
    reject([...base.with(18, value), ...quad, ...tail]);
    reject([...base, ...body(1, 4), ...quad.with(18, value), ...tail, 0, 0], 3);
}
for (const n of [0, 1, 3, 257, 0xffffffff]) reject(next, n);
for (const n of [0, 1, 3, 0xffffffff]) reject(next, 2, n);
for (const i of [0, 1, lower.length, lower.length + 1]) {
    for (const n of [-1, 0, 1.5, 65537, 0xffffffff]) reject(next.with(i, n));
}
for (const [i, value] of [
    [14, 4], [lower.length + 14, -1], [start, 0.5], [start + 5, 12],
    [start + 6, -1], [start + 9, 1.01], [start + 10, Number.MAX_VALUE],
]) reject(next.with(i, value));
reject(next, 2, 2, 4, Number.MAX_VALUE);
const continued = step(next), after = snapshot();
assert.equal(wasm.mesh_time(), 2 * dt);
setup();
assert.deepEqual(step(input), first);
assert.deepEqual(step(next), continued);
assert.deepEqual(snapshot(), after);

// The linked ABI inserts the pair count after the skin face count and
// appends node IDs after the materials. No extra output header is needed.
function stepLinked(packet, links, iterations = 4, tolerance = 0) {
    return invoke(packet, wasm.mesh_step_rigid_stack_linked, dt, 2, 2, links,
        3 / 32, 1 / 32, 1 / 64, 1 / 128, 1 / 256, 0.75, 1 / 256, iterations, 1, 1, tolerance);
}
setup();
assert.deepEqual(stepLinked(input, 0), first);
assert.deepEqual(snapshot(), before);
{
    // Pin two loaded vertices in opposite endpoint orders. Their reactions
    // belong after all rigid, self and rigid-pair witnesses, in input order.
    function withPins() {
        setup();
        assert.equal(wasm.mesh_node(...nodes[3], 1), 12);
        assert.equal(wasm.mesh_node(...nodes[4], 1), 13);
    }
    withPins();
    const saved = snapshot();
    const packet = [...input, 3, 12, 13, 4];
    for (const bad of [packet.slice(0, -1), [...packet, 0], packet.with(-1, 13), packet.with(-1, 12)]) {
        assert.equal(stepLinked(bad, 2), -1);
    }
    for (const id of [-1, 0.5, 14, 2 ** 32, NaN, Infinity]) {
        assert.equal(stepLinked(packet.with(-1, id), 2), -1);
        assert.equal(stepLinked(packet.with(-4, id), 2), -1);
    }
    for (const n of [0, 1, 3, 33334, 0x80000002, 0xffffffff]) assert.equal(stepLinked(packet, n), -1);
    assert.equal(stepLinked([...input, ...Array(33334).fill([3, 12]).flat()], 33334, 1), -1);
    assert.deepEqual(snapshot(), saved);
    const out = stepLinked(packet, 2);
    assert.equal(out.length, first.length + 6);
    assert.deepEqual(out.slice(start, start + 3), [3, 3, 3]);
    assert.ok(out.at(-4) > 0 && out.at(-1) < 0);
    for (let axis = 0; axis < 3; axis++) {
        const velocity = i => wasm.mesh_read_node(i, 3 + axis);
        const momentum = 2 * (velocity(3) + velocity(4) + velocity(5));
        const force = i => out[start + 3 + 3 * 18 + i * 20 + 17 + axis];
        const pins = out[first.length + axis] - out[first.length + 3 + axis];
        const applied = axis === 2 ? -24 : 0;
        assert.ok(Math.abs(momentum - dt * (force(0) + force(1) + force(2) + pins + applied)) < 1e-13);
    }
    const accepted = snapshot();
    withPins();
    const reversed = stepLinked([...input, 12, 3, 4, 13], 2);
    assert.deepEqual(reversed.slice(0, first.length), out.slice(0, first.length));
    assert.deepEqual(snapshot(), accepted);
    reversed.slice(-6).forEach((v, i) => assert.ok(v === -out[first.length + i]));
}

// Each link adds three rows to the active contact rows. A loose
// tolerance stops early, but the full requested budget must fit.
function checkLinkBudget(run, input, contactRows, outputLength) {
    const count = 325;
    const extra = Array.from({ length: count }, (_, i) => [i + 4, 0, 0]);
    setup([...nodes, ...extra]);
    const links = extra.flatMap((p, i) => [6 + i, wasm.mesh_node(...p, 1)]);
    const packet = [...input, ...links], limit = Math.floor(1e8 / (3 * count + contactRows));
    const saved = snapshot();
    assert.equal(run(packet, count, limit + 1, 1e6), -1);
    assert.deepEqual(snapshot(), saved);
    const out = run(packet, count, limit, 1e6);
    assert.equal(out.length, outputLength + 3 * count);
    assert.deepEqual(out.slice(start, start + 3), [3, 3, 3]);
    assert.equal(wasm.mesh_time(), dt);
    // Each isolated pin counters 8 N and recovers at the 1/256 m/s
    // limit, adding 2 kg * (1/256 m/s) / dt = 1 N.
    for (let i = outputLength; i < out.length; i += 3) {
        assert.equal(Math.hypot(out[i], out[i + 1]), 0);
        assert.equal(out[i + 2], 9);
    }
    return out.slice(0, outputLength);
}
checkLinkBudget(stepLinked, input, 9 * 3, first.length);

// Per-surface pairs go between the skin IDs and the material pairs.
// Repeating the shared margins reproduces the original two steps exactly.
const shared = [3 / 32, 1 / 64, 3 / 32, 1 / 64, 1 / 32, 1 / 128];
const withMargins = (packet, margins) => [...packet.slice(0, -6), ...margins, ...packet.slice(-6)];
setup();
assert.deepEqual(stepMargins(withMargins(input, shared)), first);
assert.deepEqual(snapshot(), before);
for (const bad of [[], shared.slice(1), [...shared, 0], shared.with(0, 0).with(4, 0)]) {
    assert.equal(stepMargins(withMargins(next, bad)), -1);
}
for (let i = 0; i < shared.length; i++) {
    for (const value of [-1, NaN, Infinity, Number.MAX_VALUE]) {
        assert.equal(stepMargins(withMargins(next, shared.with(i, value))), -1);
    }
}
assert.deepEqual(snapshot(), before);
assert.deepEqual(stepMargins(withMargins(next, shared)), continued);
assert.deepEqual(snapshot(), after);

// Each family and mask follows the materials as an exact integer double.
const all = 0x7fff, open = [0, all, 1, all, 14, all];
const filtered = withMargins(input, shared), resume = withMargins(next, shared);
setup();
assert.deepEqual(stepFiltered(filtered, open), first);
for (const invalid of [[], open.slice(0, -1), [...open, 0]]) {
    assert.equal(stepFiltered(resume, invalid), -1);
}
for (let i = 0; i < open.length; i++) {
    for (const value of [-1, 0.5, NaN, Infinity, i % 2 ? 0x8000 : 15, 0x10000]) {
        assert.equal(stepFiltered(resume, open.with(i, value)), -1);
    }
}
assert.deepEqual(snapshot(), before);
assert.deepEqual(stepFiltered(resume, open), continued);
assert.deepEqual(snapshot(), after);

// Two independent face filters share the existing skin margin and material.
const faceOpen = [...open, 13, all];
setup();
assert.deepEqual(stepFaceFiltered(filtered, faceOpen), first);
for (const invalid of [
    open, faceOpen.slice(0, -1), [...faceOpen, 0, all],
    faceOpen.with(6, 15), faceOpen.with(6, 0.5), faceOpen.with(7, NaN), faceOpen.with(7, 0x8000),
]) assert.equal(stepFaceFiltered(resume, invalid), -1);
assert.equal(stepFiltered(resume, faceOpen), -1);
assert.deepEqual(snapshot(), before);
assert.deepEqual(stepFaceFiltered(resume, faceOpen), continued);
assert.deepEqual(snapshot(), after);

// Each skin face now has a material followed, after all materials, by
// its filter. Duplicating the shared material preserves both steps.
const faceResume = [...resume, 0.35, 0];
setup();
assert.deepEqual(stepFaceMaterials([...filtered, 0.35, 0], faceOpen), first);
for (const invalid of [
    resume, [...resume, 0.35], [...faceResume, 0, 0],
    faceResume.with(-2, -1), faceResume.with(-2, NaN), faceResume.with(-2, Number.MAX_VALUE),
    faceResume.with(-1, -1), faceResume.with(-1, 1.01), faceResume.with(-1, Infinity),
]) assert.equal(stepFaceMaterials(invalid, faceOpen), -1);
assert.equal(stepFaceMaterials(faceResume, open), -1);
assert.equal(stepFaceMaterials(faceResume, faceOpen.with(-1, 0x8000)), -1);
assert.equal(stepFaceFiltered(faceResume, faceOpen), -1);
assert.deepEqual(snapshot(), before);
assert.deepEqual(stepFaceMaterials(faceResume, faceOpen), continued);
assert.deepEqual(snapshot(), after);

// Self-contact uses the smaller face friction, regardless of which face
// supplies it. The rigid materials have larger coefficients.
for (const [a, b] of [[0.35, 0.15], [0.15, 0.35]]) {
    setup();
    const out = stepFaceMaterials([...filtered.with(-2, a), b, 0], faceOpen);
    assert.deepEqual(out.slice(start, start + 3), [3, 3, 3]);
    const selfStart = start + 3 + 3 * 18;
    for (let i = 0; i < 3; i++) assert.equal(out[selfStart + 20 * i + 16], Math.fround(0.15));
}

// A margin per face precedes the materials and filters. Repeating the old
// margin preserves both steps even after rejected packets.
const repeated = [...shared, ...shared.slice(-2)];
const facePacket = (packet, margins) => [...withMargins(packet, margins), 0.35, 0];

// A single body reserves the third count even though no rigid pairs
// are possible. The surface output can be longer than the input packet.
for (const faces of [0, 2]) {
    const points = faces ? nodes : [];
    const geometry = [...upper, ...tail.slice(0, 3 * faces)];
    const material = tail.slice(-4);
    setup(points);
    const expected = step([...geometry, ...material], 1, faces);
    const offset = upper.length + 3;
    if (faces) {
        assert.equal(expected.length, offset + 3 * (18 + 20));
        assert.deepEqual(expected.slice(upper.length, offset), [3, 3, 0]);
        let support = 0;
        for (let i = 0; i < 3; i++) {
            const j = offset + i * 18, k = offset + 3 * 18 + i * 20;
            assert.deepEqual(expected.slice(j, j + 5), [0, 0, 0, 1, 2]);
            assert.deepEqual(expected.slice(k, k + 6), [0, 1, 2, 3, 4, 5]);
            assert.ok(expected[j + 17] > 0 && expected[k + 19] > 0);
            support += expected[j + 17];
        }
        assert.ok(Math.abs(8 * expected[upper.length - 4] + dt * support) < 1e-13);
    } else {
        assert.deepEqual(expected, [...upper, 0, 0, 0]);
    }
    // Ignore the absent skin in per-face fields, but keep its shared
    // material and margins where the older layouts require them.
    const margins = shared.slice(2), filters = open.slice(2);
    const faceMargins = repeated.slice(2, 4 + 2 * faces);
    const faceFilters = faceOpen.slice(2, 4 + 2 * faces);
    const laws = width => [0.5, 0.35, 0.35].slice(0, 1 + faces)
        .flatMap(mu => [mu, ...Array(width - 1).fill(0)]);
    for (const [api, ...fields] of [
        [wasm.mesh_step_rigid_stack_with_margins, margins, material],
        [wasm.mesh_step_rigid_stack_filtered, margins, material, filters],
        [wasm.mesh_step_rigid_stack_face_filtered, margins, material, faceFilters],
        [wasm.mesh_step_rigid_stack_face_materials, margins, laws(2), faceFilters],
        [wasm.mesh_step_rigid_stack_face_margins, faceMargins, laws(2), faceFilters],
        [wasm.mesh_step_rigid_stack_fixed, faceMargins, laws(2), faceFilters, 0],
        [wasm.mesh_step_rigid_stack_kinematic, faceMargins, laws(2), faceFilters, 0],
        [wasm.mesh_step_rigid_stack_compliant, faceMargins, laws(5), faceFilters, 0],
        [wasm.mesh_step_rigid_stack_cohesive, faceMargins, laws(6), faceFilters, 0],
        [wasm.mesh_step_rigid_stack_resistance, faceMargins, laws(10), faceFilters, 0],
    ]) {
        setup(points);
        const packet = [...geometry, ...fields.flat()];
        const run = data => invoke(data, api, dt, 1, faces, 1 / 256, 0.75, 1 / 256, 4, 1, 1, 0);
        assert.equal(run(packet.slice(0, -1)), -1);
        assert.equal(run([...packet, 0]), -1);
        assert.equal(wasm.mesh_time(), 0);
        assert.deepEqual(run(packet), expected);
        assert.equal(wasm.mesh_time(), dt);
    }
}

setup();
assert.deepEqual(stepFaceMargins(facePacket(input, repeated), faceOpen), first);
for (const bad of [
    shared, repeated.slice(1), [...repeated, 0, 0], repeated.with(-2, -1),
    repeated.with(-1, NaN), repeated.with(-1, Number.MAX_VALUE), repeated.with(0, 0).with(-2, 0),
]) assert.equal(stepFaceMargins(facePacket(next, bad), faceOpen), -1);
assert.equal(stepFaceMaterials(facePacket(next, repeated), faceOpen), -1);
assert.deepEqual(snapshot(), before);
assert.deepEqual(stepFaceMargins(facePacket(next, repeated), faceOpen), continued);
assert.deepEqual(snapshot(), after);

// Fixed flags follow the last face filter. An all-dynamic stack retains
// the original trajectory and contact history after malformed requests.
const stack = facePacket(input, repeated);
const stackNext = facePacket(next, repeated);
setup();
assert.deepEqual(stepFixed(stack, faceOpen, [0, 0]), first);
for (const flags of [[], [1], [0, 1, 0], [-1, 0], [0, 0.5], [2, 0], [1, NaN], [Infinity, 0]]) {
    assert.equal(stepFixed(stack, faceOpen, flags), -1);
    assert.equal(stepKinematic(stack, faceOpen, flags), -1);
}
for (const [end, flags] of [[lower.length, [1, 0]], [start, [0, 1]]]) {
    // A fixed body still needs positive mass and inertia and zero rates.
    for (let field = end - 17; field < end - 13; field++) {
        assert.equal(stepFixed(stack.with(field, 0), faceOpen, flags), -1);
        assert.equal(stepKinematic(stack.with(field, 0), faceOpen, flags), -1);
    }
    for (let field = end - 6; field < end; field++) {
        assert.equal(stepFixed(stack.with(field, 1 / 32), faceOpen, flags), -1);
        assert.equal(stepKinematic(stack.with(field, NaN), faceOpen, flags), -1);
    }
}
assert.equal(stepFaceMargins(stack, [...faceOpen, 0, 0]), -1);
assert.deepEqual(snapshot(), before);
assert.deepEqual(stepFixed(stackNext, faceOpen, [0, 0]), continued);
assert.deepEqual(snapshot(), after);

// A fixed lower support takes a reaction without changing its state.
// The body above it feels both the support and the loaded skin.
setup();
const supported = stepFixed(stack, faceOpen, [1, 0]);
assert.deepEqual(supported.slice(0, lower.length), lower);
assert.deepEqual(supported.slice(start, start + 3), [3, 3, 3]);
const pairStart = start + 3 + 3 * (18 + 20);
let fromBase = 0, toSkin = 0;
for (let i = 0; i < 3; i++) {
    fromBase += supported[pairStart + i * 17 + 16];
    toSkin += supported[start + 3 + i * 18 + 17];
}
assert.ok(fromBase > 0 && toSkin > 0);
assert.ok(Math.abs(8 * supported[start - 4] - dt * (fromBase - toSkin)) < 1e-13);

// The compliant ABI widens every material to five fields, including
// each individual skin face. Zero compliance preserves the rigid solve.
function widened(packet) {
    const records = packet.slice(-8).flatMap((x, i) => i % 2 ? [x, 0, 0, 0] : [x]);
    return [...packet.slice(0, -8), ...records];
}
setup();
assert.deepEqual(stepCompliant(widened(stack), faceOpen, [0, 0]), first);
const resumeSoft = widened(stackNext);
for (const invalid of [stackNext, resumeSoft.slice(0, -1), [...resumeSoft, 0]]) {
    assert.equal(stepCompliant(invalid, faceOpen, [0, 0]), -1);
}
for (let i = resumeSoft.length - 20; i < resumeSoft.length; i += 5) {
    for (const field of [i + 2, i + 3, i + 4]) {
        for (const bad of [-1, NaN, Infinity, Number.MAX_VALUE, Number.MIN_VALUE]) {
            assert.equal(stepCompliant(resumeSoft.with(field, bad), faceOpen, [0, 0]), -1);
        }
    }
}
assert.equal(stepCompliant(resumeSoft, faceOpen, [0.5, 1]), -1);
assert.deepEqual(snapshot(), before);
assert.deepEqual(stepCompliant(resumeSoft, faceOpen, [0, 0]), continued);
assert.deepEqual(snapshot(), after);

// A sixth field per material holds the cohesion impulse. Zero must
// preserve the original trajectory, even across rejected resume packets.
{
    function zeroCohesion(packet) {
        const laws = packet.slice(-20).flatMap((x, i) => i % 5 === 4 ? [x, 0] : [x]);
        return [...packet.slice(0, -20), ...laws];
    }
    setup();
    assert.deepEqual(stepCohesive(zeroCohesion(widened(stack)), faceOpen, [0, 0]), first);
    const resume = zeroCohesion(resumeSoft);
    for (const bad of [resumeSoft, resume.slice(0, -1), [...resume, 0]]) {
        assert.equal(stepCohesive(bad, faceOpen, [0, 0]), -1);
    }
    for (let field = resume.length - 19; field < resume.length; field += 6) {
        for (const bad of [-1, NaN, Infinity, Number.MAX_VALUE, Number.MIN_VALUE]) {
            assert.equal(stepCohesive(resume.with(field, bad), faceOpen, [0, 0]), -1);
        }
    }
    assert.equal(stepCohesive(resume, faceOpen.with(-1, 0x8000), [0, 0]), -1);
    assert.equal(stepCohesive(resume, faceOpen, [0, 0.5]), -1);
    assert.equal(stepCompliant(resume, faceOpen, [0, 0]), -1);
    assert.deepEqual(snapshot(), before);
    assert.deepEqual(stepCohesive(resume, faceOpen, [0, 0]), continued);
    assert.deepEqual(snapshot(), after);
}

// Four angular coefficients follow cohesion for every body and face.
// Even when resistance is absent, rigid pairs append a zero couple.
{
    const records = stack.slice(-8).flatMap((x, i) => i % 2 ? [x, ...Array(8).fill(0)] : [x]);
    const packet = [...stack.slice(0, -8), ...records];
    const run = data => stepResistance(data, faceOpen, [0, 0]);
    setup();
    const saved = snapshot();
    for (const bad of [packet.slice(0, -1), [...packet, 0], packet.slice(0, -16)]) {
        assert.equal(run(bad), -1);
    }
    for (let row = packet.length - 40; row < packet.length; row += 10) {
        for (let field = row + 6; field < row + 10; field++) {
            for (const bad of [-1, NaN, Infinity, Number.MIN_VALUE, Number.MAX_VALUE]) {
                assert.equal(run(packet.with(field, bad)), -1);
            }
        }
    }
    assert.deepEqual(snapshot(), saved);
    const out = run(packet);
    const offset = start + 3 + 3 * (18 + 20);
    assert.deepEqual(out.slice(0, offset), first.slice(0, offset));
    assert.equal(out.length, offset + 3 * 20);
    for (let i = 0; i < 3; i++) {
        const j = offset + 17 * i, k = offset + 20 * i;
        assert.deepEqual(out.slice(k, k + 17), first.slice(j, j + 17));
        assert.ok(out.slice(k + 17, k + 20).every(x => x === 0));
    }
    assert.deepEqual(snapshot(), before);
}

// Links follow the prescribed flags. Their forces follow the last
// 20-value pair record, including its rolling and spinning torque.
{
    const floor = lower.with(-4, 1 / 8).with(-1, 1 / 4);
    const law = [0, 0, 0, 0, 0, 0, 0.25, 0.25, 0, 0];
    const surfaces = [...floor, ...upper, ...tail.slice(0, 6), ...repeated, ...Array(4).fill(law).flat()];
    const flags = [1, 0], packet = [...surfaces, ...faceOpen, ...flags];
    setup();
    const expected = stepResistance(surfaces, faceOpen, flags);
    setup();
    const saved = snapshot();
    const linked = [...packet, 0, 3, 1, 4];
    for (const bad of [linked.slice(0, -1), [...linked, 0], linked.with(-5, 2),
        linked.with(-4, 0.5), linked.with(-2, -1), linked.with(-1, 12), linked.with(-1, 1)]) {
        assert.equal(stepResistanceLinked(bad, 2), -1);
    }
    for (const n of [0, 1, 3, 33334, 0x80000002, 0xffffffff]) {
        assert.equal(stepResistanceLinked(linked, n), -1);
    }
    assert.deepEqual(snapshot(), saved);
    const retried = stepResistanceLinked(linked, 2);
    assert.equal(retried.length, expected.length + 6);
    assert.ok(Math.hypot(...retried.slice(-6)) > 0);
    const accepted = snapshot();
    setup();
    assert.deepEqual(stepResistanceLinked(linked, 2), retried);
    assert.deepEqual(snapshot(), accepted);
    setup();
    assert.deepEqual(stepResistanceLinked(packet, 0), expected);
    // Six skin contacts take three rows each. The three rigid contacts
    // have active resistance and require six rows each.
    const out = checkLinkBudget(stepResistanceLinked, packet, 6 * 3 + 3 * 6, expected.length);
    // The isolated links cannot affect the stack during the single sweep.
    setup();
    assert.deepEqual(out, invoke(packet, wasm.mesh_step_rigid_stack_resistance,
        dt, 2, 2, 1 / 256, 0.75, 1 / 256, 1, 1, 1, 0));
    assert.ok(Math.hypot(...out.slice(-3)) > 0);
}

// A rising, spinning prescribed floor touches a single tip on its axis.
// With no sliding friction the tip's spin comes entirely from the couple.
// Equal angular CFM on all three axes adds 1/2 to inverse inertia 1/2,
// halving the tip's spin. The result is reported on body B in world axes.
const tip = [3, 1, 0, 0, 0, 1, 0, 1, 0, 1, 1, ...body(1, 1 / 8).slice(11)];
for (const reverse of [false, true]) {
    for (const spin of [-0.25, 0.25]) {
        for (const c of [0, dt * dt / 4]) {
            setup();
            const floor = body(1, 0).with(-4, 1).with(-1, spin);
            const law = [0, 0, 0, 0, 0, 0, 0.25, 0.25, c, c];
            const packet = [...(reverse ? tip : floor), ...(reverse ? floor : tip),
                1 / 16, 1 / 128, 1 / 16, 1 / 128, ...law, ...law];
            const out = stepResistance(packet, open.slice(0, 4), reverse ? [0, 1] : [1, 0], 0);
            const end = floor.length + tip.length;
            assert.equal(out.length, end + 3 + 20);
            assert.deepEqual(out.slice(end, end + 7), [0, 0, 1, 0, 1, 0, 0]);
            const sign = reverse ? -1 : 1;
            const omega = c ? spin / 2 : spin;
            assert.equal(out[(reverse ? end : floor.length) - 1], spin);
            assert.equal(out[(reverse ? tip.length : end) - 1], omega);
            // PSOR averages the normal inverse mass and both tangent
            // diagonals. The two 1/16 m arms leave 1/97 of the normal
            // residual after each of the four sweeps.
            const normal = 8 * (1 - (1 / 97) ** 4) / dt;
            const loads = [0, 0, sign * normal, 0, 0, sign * 2 * omega / dt];
            loads.forEach((v, i) => assert.ok(Math.abs(out[end + 17 + i] - v) < 1e-12));
        }
    }
}

// Both tips touch the same prescribed support. Family 1 only sees
// family 0, so the coincident tips cannot contact each other. Repeat
// the input pose to isolate each list's retained compliance.
{
    setup([]);
    const floor = body(1, 0).with(-4, 1).with(-1, 0.25);
    const end = floor.length + 2 * tip.length;
    const law = (resistance, diagonal = 0) => {
        const c = diagonal * dt * dt;
        return [0, 0, c, c, 0, 0, resistance, resistance, 0, 0];
    };
    const filters = [0, 2, 1, 1, 1, 1], prescribed = [1, 0, 0];
    const sliding = law(0), rolling = law(0.5);
    function trial(a, b, expected) {
        const packet = [...floor, ...tip, ...tip, 1 / 16, 1 / 128, 1 / 16, 1 / 128, 1 / 16, 1 / 128,
            ...rolling, ...a, ...b, ...filters, ...prescribed];
        const out = invoke(packet, wasm.mesh_step_rigid_stack_resistance, dt, 3, 0, 0, 1, 0, 50, 1, 1, 0);
        assert.equal(out.length, end + 3 + 2 * 20);
        assert.deepEqual(out.slice(end, end + 3), [0, 0, 2]);
        for (const [i, [id, force]] of expected.entries()) {
            const j = end + 3 + 20 * i;
            assert.deepEqual(out.slice(j, j + 4), [0, id, 0, 0]);
            const torque = (id === 1 ? a : b)[7] ? 2 * 0.25 / dt : 0;
            assert.ok(Math.abs(out[j + 16] - force) < 1e-12);
            assert.deepEqual(out.slice(j + 17, j + 20), [0, 0, torque]);
            const offset = floor.length + id * tip.length;
            assert.ok(Math.abs(8 * out[offset - 4] - force * dt) < 1e-12);
            assert.equal(2 * out[offset - 1], torque * dt);
        }
    }
    // The imposed normal speed is 1 m/s. Adding 1/8 or 3/8 to the
    // inverse mass 1/8 halves or quarters the full force, respectively.
    // Sliding precedes rolling even when the tips exchange laws.
    const full = 8 / dt;
    const seed = () => trial(law(0.5, 1 / 8), law(0, 3 / 8), [[2, full / 4], [1, full / 2]]);
    seed();
    trial(sliding, rolling, [[1, full / 4], [2, full / 2]]);
    trial(rolling, sliding, [[2, full / 4], [1, full / 2]]);
    // An empty list loses its slot. A second contact in the other
    // list starts with no retained term and follows callback order.
    trial(sliding, sliding, [[1, full / 4], [2, full]]);
    trial(sliding, rolling, [[1, full / 4], [2, full]]);
    seed();
    trial(rolling, rolling, [[1, full / 2], [2, full]]);
    trial(sliding, rolling, [[1, full], [2, full / 2]]);
}

// A prescribed support can lift the free body without losing its speed.
// At rest its result matches a fixed body. All false restores dynamic motion.
setup();
assert.deepEqual(stepKinematic(stack, faceOpen, [0, 0]), first);
setup();
assert.deepEqual(stepKinematic(stack, faceOpen, [1, 0]), supported);
setup();
const lift = stack.with(lower.length - 4, 1 / 8);
const lifted = stepKinematic(lift, faceOpen, [1, 0]);
assert.deepEqual(lifted.slice(start, start + 3), [3, 3, 3]);
assert.deepEqual(lifted.slice(0, lower.length), lower.with(-11, -3 / 16 + dt / 8).with(-4, 1 / 8));
assert.ok(lifted[start - 4] > supported[start - 4]);
assert.ok([0, 1, 2].some(i => lifted[pairStart + i * 17 + 16] > 0));

const skin = nodes.slice(0, 3);
function driveSkin(platform, materials) {
    setup(skin);
    for (let i = 0; i < skin.length; i++) assert.ok(wasm.mesh_load(i, 0, 0, -8));
    const packet = [...lower, ...platform, 0, 1, 2, ...shared, ...materials];
    const out = stepKinematic(packet, open, [1, 1], 2, 1);
    assert.deepEqual(out.slice(start, start + 3), [3, 0, 0]);
    return out;
}

// Normal and tangential compliances add across the interface. The
// minimum damping is dt, so both constraint diagonals gain
// dt² / (dt * (dt + dt)) = 1/2, equal to the inverse nodal mass.
// The sticking reaction therefore cancels exactly half the applied load.
{
    setup(skin);
    const c = dt * dt / 4;
    const packet = [...lower, ...upper, 0, 1, 2, ...shared,
        0, 0, 0, 0, 0, 0.5, 0, c, 3 * c, dt, 0.5, 0, 3 * c, c, 2 * dt];
    for (let i = 0; i < skin.length; i++) assert.ok(wasm.mesh_load(i, 2, 0, -8));
    const out = stepCompliant(packet, open, [1, 1], 1, 1);
    assert.deepEqual(out.slice(start, start + 3), [3, 0, 0]);
    for (let i = 0; i < skin.length; i++) {
        const j = start + 3 + 18 * i;
        assert.ok(out[j + 15] === -1 && out[j + 16] === 0 && out[j + 17] === 4);
        assert.equal(wasm.mesh_read_node(i, 3), dt / 2);
        assert.equal(wasm.mesh_read_node(i, 5), -2 * dt);
    }
}

// Align the skin triangles so each self-contact couples two 2 kg nodes.
// The inverse masses add to 1. The normal and tangent compliances sum
// to dt² and 2dt², scaled by 1 / (dt * (dt + min damping)). Only the
// upper node of each pair receives the applied load.
for (const [a, b] of [[dt, 3 * dt], [3 * dt, dt], [5 * dt, 3 * dt]]) {
    const c = dt * dt / 4;
    const faces = [0.5, 0, c, 3 * c, a, 0.75, 0, 3 * c, 5 * c, b];
    const correction = dt / (dt + Math.min(a, b));
    const expected = [-1 / (1 + 2 * correction), 0, 4 / (1 + correction)];
    const load = [2, 0, -8];
    // Mask the rigid meshes and vary both of their material records.
    const filters = faceOpen.with(1, 0).with(3, 0);
    for (const rigid of [Array(10).fill(0), [0.125, 1, 1, 2, dt / 2, 0.25, 1, 3, 4, 7 * dt]]) {
        setup([...skin, ...skin.map(([x, y]) => [x, y, 3 / 16])]);
        for (let i = 3; i < 6; i++) assert.ok(wasm.mesh_load(i, ...load));
        const packet = [...lower, ...upper, ...tail.slice(0, 6), ...repeated, ...rigid, ...faces];
        const out = stepCompliant(packet, filters, [1, 1], 2, 1, 40);
        assert.deepEqual(out.slice(start, start + 3), [0, 3, 0]);
        for (let i = 0; i < 3; i++) {
            const j = start + 3 + 20 * i;
            assert.deepEqual(out.slice(j, j + 6), [0, 1, 2, 3, 4, 5]);
            assert.equal(out[j + 16], 0.5);
            for (const [axis, force] of expected.entries()) {
                assert.ok(Math.abs(out[j + 17 + axis] - force) < 1e-13);
                assert.ok(Math.abs(2 * wasm.mesh_read_node(i, 3 + axis) + dt * force) < 1e-13);
                assert.ok(Math.abs(2 * wasm.mesh_read_node(i + 3, 3 + axis) - dt * (load[axis] + force)) < 1e-13);
            }
        }
    }
}

// Pull the aligned triangles apart. With equal nodal masses a bond
// needs -4 N normal and -1 N shear to share the upper node's load.
// Shifting the cone by 8*dt admits that impulse. Either face limiting
// cohesion to 2*dt puts it in the polar region and breaks the bond.
for (const [a, b] of [[8, 16], [2, 16], [16, 2]]) {
    setup([...skin, ...skin.map(([x, y]) => [x, y, 3 / 16])]);
    const load = [2, 0, 8];
    for (let i = 3; i < 6; i++) assert.ok(wasm.mesh_load(i, ...load));
    const law = strength => [0.5, 0, 0, 0, 0, strength * dt];
    const packet = [...lower, ...upper, ...tail.slice(0, 6), ...repeated,
        ...law(0), ...law(0), ...law(a), ...law(b)];
    const out = stepCohesive(packet, faceOpen.with(1, 0).with(3, 0), [1, 1]);
    assert.deepEqual(out.slice(start, start + 3), [0, 3, 0]);
    const expected = Math.min(a, b) === 8 ? [-1, 0, -4] : [0, 0, 0];
    for (let i = 0; i < 3; i++) {
        const j = start + 3 + 20 * i;
        assert.deepEqual(out.slice(j, j + 6), [0, 1, 2, 3, 4, 5]);
        for (const [axis, force] of expected.entries()) {
            assert.ok(Math.abs(out[j + 17 + axis] - force) < 1e-13);
            assert.ok(Math.abs(2 * wasm.mesh_read_node(i, 3 + axis) + dt * force) < 1e-13);
            assert.ok(Math.abs(2 * wasm.mesh_read_node(i + 3, 3 + axis) - dt * (load[axis] + force)) < 1e-13);
        }
    }
}

// Drive one loaded triangle with a support rotating about Z. The vertex
// on the axis stays at rest. At the two sliding corners the skin force
// follows omega cross r, reversing with spin at unchanged normal load.
for (const spin of [-1, 0, 1]) {
    const out = driveSkin(upper.with(-1, spin), tail.slice(-6));
    assert.equal(out[start - 1], spin);
    for (const [id, [x, y]] of skin.entries()) {
        const j = start + 3 + 18 * id;
        assert.deepEqual(out.slice(j, j + 8), [1, 0, 0, 1, 2, x, y, 3 / 32]);
        // Each node moves independently. Project the trial force
        // (8 N normal, m * speed / dt tangential) onto its friction cone.
        const speed = Math.abs(spin) * Math.hypot(x, y);
        const mass = wasm.mesh_read_node(id, 6);
        const mu = Math.fround(0.35);
        const normal = speed ? (8 + mu * mass * speed / dt) / (1 + mu * mu) : 8;
        const scale = speed ? spin * mu * normal / speed : 0;
        const force = [-y * scale, x * scale, normal];
        for (let axis = 0; axis < 3; axis++) {
            assert.ok(Math.abs(out[j + 15 + axis] - force[axis]) < 1e-13);
            const impulse = dt * (force[axis] - (axis === 2 ? 8 : 0));
            assert.ok(Math.abs(mass * wasm.mesh_read_node(id, 3 + axis) - impulse) < 1e-13);
        }
    }
}

// Translate along X while lifting and spinning about Y. The support
// velocity in the constraint uses the original center. Rebound instead
// measures closing speed at the witness relative to the predicted center.
for (const vx of [-1, 1]) {
    for (const spin of [-1, 1]) {
        const platform = upper.with(-6, vx).with(-4, 0.5).with(-2, spin);
        const out = driveSkin(platform, [0, 0, 0, 0.75, 0, 0.5]);
        assert.deepEqual(out.slice(start - 6, start), platform.slice(-6));
        for (const [id, [x]] of skin.entries()) {
            const j = start + 3 + 18 * id;
            const mass = wasm.mesh_read_node(id, 6);
            const incoming = 0.5 - spin * x;
            const predicted = 0.5 - spin * (x - vx * dt);
            const outgoing = incoming + 0.5 * (predicted + 8 * dt / mass);
            assert.equal(wasm.mesh_read_node(id, 5), outgoing);
            assert.deepEqual(out.slice(j + 15, j + 18), [0, 0, mass * outgoing / dt + 8]);
        }
    }
}

// Reduce the upper face radius. Its envelope admits a 1/64 gap without
// moving the physical witnesses. The lower support remains in contact.
const asymmetric = repeated.with(-2, 1 / 64).with(-1, 1 / 32);
setup();
const gap = stepFaceMargins(facePacket(input, asymmetric), faceOpen);
assert.deepEqual(gap.slice(start, start + 3), [3, 3, 3]);
for (let i = 0; i < 3; i++) {
    const offset = start + 3 + 3 * 18 + 20 * i;
    assert.equal(gap[offset + 8], 5 / 32);
    assert.equal(gap[offset + 11], 11 / 64);
    assert.equal(gap[offset + 15], 1 / 64);
}
setup();
const outside = stepFaceMargins(facePacket(input, asymmetric.with(-1, 0)), faceOpen);
assert.deepEqual(outside.slice(start, start + 3), [3, 0, 3]);

// The first XYZ face owns both vertices along the shared edge 1–2.
// A masked owner never transfers its vertices to the neighboring face.
const patch = [...nodes.slice(0, 3), [1 / 4, 1 / 4, 1 / 8]];
for (const [owner, neighbor, tip] of [
    [[0, 1, 2], [1, 3, 2], 3],
    [[1, 3, 2], [0, 1, 2], 0],
]) {
    const clearance = 1 / 16384;
    function checkPatch(packet, filters, vertices, sliding = false) {
        setup(patch);
        const load = [sliding ? 32 : 0, 0, -8];
        for (let i = 0; i < patch.length; i++) assert.ok(wasm.mesh_load(i, ...load));
        const out = stepFaceMargins(packet, filters);
        assert.deepEqual(out.slice(start, start + 3), [vertices.length, 0, 3]);
        const forces = patch.map(() => [0, 0, 0]);
        for (const [hit, id] of vertices.entries()) {
            const j = start + 3 + 18 * hit;
            const face = id === tip ? neighbor : owner;
            const [x, y] = patch[id];
            const distance = sliding && face[0] === 1 ? clearance : 0;
            assert.deepEqual(out.slice(j, j + 11), [1, 0, ...face, x, y, 3 / 32, x, y, 3 / 32 + distance]);
            assert.equal(out[j + 14], distance);
            forces[id] = out.slice(j + 15, j + 18);
            assert.ok(forces[id][2] > 0);
            if (sliding) {
                const [fx, fy, fz] = forces[id];
                const friction = face[0] === 0 ? Math.fround(0.2) : 0.5;
                assert.ok(fx < 0 && Math.abs(Math.hypot(fx, fy) - friction * fz) < 1e-13);
            }
        }
        // Each corner carries only its own reaction and the applied load.
        for (const [id, force] of forces.entries()) {
            const mass = wasm.mesh_read_node(id, 6);
            for (let axis = 0; axis < 3; axis++) {
                const impulse = dt * (force[axis] + load[axis]);
                assert.ok(Math.abs(mass * wasm.mesh_read_node(id, 3 + axis) - impulse) < 1e-13);
            }
        }
    }
    const geometry = [...lower, ...upper, ...owner, ...neighbor];
    const packet = facePacket([...geometry, ...tail.slice(-6)], repeated);
    for (const [filters, vertices] of [
        [faceOpen, [...owner, tip]],
        [faceOpen.with(5, all ^ 2), [tip]],
        [faceOpen.with(7, all ^ 2), owner],
        [faceOpen.with(3, all ^ (1 << 14)), [tip]],
        [faceOpen.with(3, all ^ (1 << 13)), owner],
        [faceOpen.with(5, 0).with(7, 0), []],
    ]) checkPatch(packet, filters, vertices);

    // Face 012 touches and slides at friction 0.2. Face 132 has a small
    // gap and its friction 0.7 is capped by the support at 0.5. Reverse
    // the parameter records with the geometry so edge vertices switch laws.
    const faces = [owner, neighbor];
    const materials = faces.flatMap(face => [face[0] === 0 ? 0.2 : 0.7, 0]);
    for (const envelope of [2 * clearance, 0]) {
        const margins = faces.flatMap(face => face[0] === 0 ? [1 / 32, 0] : [1 / 32 - clearance, envelope]);
        const sliding = [...geometry, 3 / 32, 1 / 64, 3 / 32, clearance / 4, ...margins,
            ...tail.slice(-6, -2), ...materials];
        if (envelope) {
            checkPatch(sliding, faceOpen, [...owner, tip], true);
            checkPatch(sliding, faceOpen.with(5, all ^ 2), [tip], true);
        } else {
            checkPatch(sliding, faceOpen, owner[0] === 0 ? owner : [tip], true);
        }
    }
}

// A mask on either side can exclude a pair. The skin's own bit gates
// self-contact independently of its contacts with the upper body.
for (const [filters, counts] of [
    [open.with(1, all ^ 2), [3, 3, 0]],
    [open.with(3, all ^ 1), [3, 3, 0]],
    [open.with(3, all ^ (1 << 14)), [0, 3, 3]],
    [open.with(5, all ^ 2), [0, 3, 3]],
    [open.with(5, all ^ (1 << 14)), [3, 0, 3]],
    [[0, 0, 1, 0, 14, 0], [0, 0, 0]],
]) {
    setup();
    const out = stepFiltered(filtered, filters);
    assert.deepEqual(out.slice(start, start + 3), counts);
    assert.equal(out.length, start + 3 + counts[0] * 18 + counts[1] * 20 + counts[2] * 17);
}

// The upper square's first face owns the vertices of the shared diagonal.
function checkSquareContacts(out, offset, upperId) {
    const children = [];
    for (let j = offset; j < out.length; j += 17) {
        assert.deepEqual(out.slice(j, j + 3), [0, upperId, 0]);
        children.push(out[j + 3]);
    }
    assert.deepEqual(children.sort(), [0, 0, 0, 1]);
}

// Feed each new pose back into the next step without clearing contact
// history. Remove and restore individual interfaces, then the whole stack.
const transitions = [
    [open, [3, 3, 4]],
    [open.with(1, all ^ 2), [3, 3, 0]],
    [open.with(5, all ^ (1 << 14)), [3, 0, 4]],
    [open.with(3, all ^ (1 << 14)), [0, 3, 4]],
    [[0, 0, 1, 0, 14, 0], [0, 0, 0]],
    [open, [3, 3, 4]],
    [open, [3, 3, 4]],
];
function replayMasks(advance, sequence, interrupt, prepare = setup, mask = -1) {
    prepare();
    let records = [...base, ...quad];
    const n = records.length;
    return sequence.map(([filters, counts], i) => {
        const packet = withMargins([...records, ...tail], shared);
        if (interrupt && i > 0) {
            const saved = snapshot();
            // First fail at decoding, then pass valid filters and fail
            // projection with an invalid relaxation factor.
            assert.equal(advance(packet, filters.with(mask, 0x8000)), -1);
            assert.deepEqual(snapshot(), saved);
            const [previous] = sequence[i - 1];
            const changed = previous.with(mask, previous.at(mask) ^ 2);
            assert.equal(advance(packet, changed, 2, 2, 4, 0), -1);
            assert.deepEqual(snapshot(), saved);
        }
        const out = advance(packet, filters);
        assert.equal(wasm.mesh_time(), (i + 1) * dt);
        assert.deepEqual(out.slice(n, n + 3), counts);
        const offset = n + 3 + counts[0] * 18 + counts[1] * 20;
        assert.equal(out.length, offset + counts[2] * 17);
        if (counts[2]) checkSquareContacts(out, offset, 1);
        records = out.slice(0, n);
        return [out, snapshot()];
    });
}
// Only the lower deformable face (family 14) touches rigid body 1.
// Both face masks must admit each other for a self-contact to survive.
const faceTransitions = [
    [faceOpen, [3, 3, 4]],
    [faceOpen.with(7, all ^ 2), [3, 3, 4]],
    [faceOpen.with(5, all ^ 2), [0, 3, 4]],
    [faceOpen.with(5, all ^ (1 << 13)), [3, 0, 4]],
    [faceOpen.with(7, all ^ (1 << 14)), [3, 0, 4]],
    [faceOpen.with(5, 0), [0, 0, 4]],
    [faceOpen, [3, 3, 4]],
];
for (const [advance, sequence] of [[stepFiltered, transitions], [stepFaceFiltered, faceTransitions]]) {
    const uninterrupted = replayMasks(advance, sequence, false);
    assert.deepEqual(replayMasks(advance, sequence, true), uninterrupted);
}

// Two disjoint faces press on the same support. Toggle only face 012's
// mask. Its contacts must return after 345's retained contacts. A failed
// toggle must leave that order, the forces and the entire trajectory intact.
function sideBySide() {
    setup([-1 / 2, 1 / 4].flatMap(dx => nodes.slice(0, 3).map(([x, y, z]) => [x + dx, y, z])));
    for (let i = 0; i < 3; i++) assert.ok(wasm.mesh_load(i, 0, 0, -8));
}
const both = [faceOpen, [6, 0, 4]];
const right = [faceOpen.with(5, all ^ 2), [3, 0, 4]];
const toggle = [both, both, right, right, both, both];
const live = replayMasks(stepFaceFiltered, toggle, false, sideBySide);
assert.deepEqual(replayMasks(stepFaceFiltered, toggle, true, sideBySide, 5), live);
for (const [i, [out]] of live.entries()) {
    const order = i < 2 ? [0, 3] : i < 4 ? [3] : [3, 0];
    let offset = base.length + quad.length + 3;
    for (const id of order) {
        for (let hit = 0; hit < 3; hit++, offset += 18) {
            assert.deepEqual(out.slice(offset, offset + 5), [1, 0, id, id + 1, id + 2]);
            assert.ok(out[offset + 17] > 0);
        }
    }
}

// Chrono reuses compliance by callback slot. Unloaded faces 012 and 345
// populate slots 0–2 and 3–5 with diagonal additions 1/2 and 3/2. When
// only 345 remains and the law becomes rigid, it inherits slots 0–2.
function replayCompliance(clear, interrupt) {
    sideBySide();
    const load = (x, z) => {
        for (let i = 0; i < 6; i++) assert.ok(wasm.mesh_load(i, x, 0, z));
    };
    load(0, 0);
    const c = dt * dt / 2;
    const law = value => [0.5, 0, value, value, 0];
    const packet = (a, b) => [...lower, ...upper, ...tail.slice(0, 6), ...repeated,
        ...law(0), ...law(0), ...law(a), ...law(b)];
    const flags = [1, 1], blocked = faceOpen.with(5, 0).with(7, 0);
    const initial = stepCompliant(packet(c, 3 * c), faceOpen, flags, 2, 1);
    assert.deepEqual(initial.slice(start, start + 3), [6, 0, 0]);
    for (let i = 0; i < 6; i++) assert.equal(initial[start + 5 + 18 * i], i < 3 ? 0 : 3);
    const zero = packet(0, 0);
    if (clear) {
        const empty = stepCompliant(zero, blocked, flags, 2, 1);
        assert.deepEqual(empty.slice(start), [0, 0, 0]);
    }
    if (interrupt) {
        const saved = snapshot();
        // A rejected empty step must not truncate slots. A failed solve
        // with different coefficients must not overwrite them either.
        assert.equal(stepCompliant(zero, blocked, [1, 0.5], 2, 1), -1);
        assert.equal(stepCompliant(zero, blocked, flags, 2, NaN), -1);
        const overflow = packet(3 * c, 3 * c).with(start - 4, Number.MAX_VALUE);
        assert.equal(stepCompliant(overflow, faceOpen, flags, 2, 1), -1);
        assert.deepEqual(snapshot(), saved);
    }
    load(2, -8);
    const out = stepCompliant(zero, faceOpen.with(5, 0), flags, 2, 1);
    assert.deepEqual(out.slice(start, start + 3), [3, 0, 0]);
    // The retained addition equals the inverse nodal mass, halving the
    // reaction. A successful contact-free step restores the full reaction.
    for (let i = 0; i < 3; i++) {
        const j = start + 3 + 18 * i;
        assert.deepEqual(out.slice(j, j + 5), [1, 0, 3, 4, 5]);
        assert.deepEqual(out.slice(j + 15, j + 18), clear ? [-2, 0, 8] : [-1, 0, 4]);
    }
    return [out, snapshot()];
}
for (const clear of [true, false]) {
    const uninterrupted = replayCompliance(clear, false);
    assert.deepEqual(replayCompliance(clear, true), uninterrupted);
}

// Pull face 012 away from its support, switch off cohesion, re-enable it
// and switch it off again without clearing history. Face 345 starts at
// rest so its first loaded step isolates the retained compliance slots.
for (const [off, width] of [[stepKinematic, 2], [stepCompliant, 5], [stepCohesive, 6]]) {
    sideBySide();
    const stepLaw = (api, law) => {
        const packet = [...lower, ...upper, ...tail.slice(0, 6), ...repeated, ...Array(4).fill(law).flat()];
        const out = api(packet, faceOpen, [1, 1]);
        assert.deepEqual(out.slice(start, start + 3), [6, 0, 0]);
        return Array.from({ length: 6 }, (_, i) => {
            const j = start + 3 + 18 * i;
            assert.equal(out[j + 2], i < 3 ? 0 : 3);
            return out.slice(j + 15, j + 18);
        });
    };
    const zero = [0.5, 0, 0, 0, 0, 0];
    const c = dt * dt / 2;
    for (let i = 0; i < 6; i++) assert.ok(wasm.mesh_load(i, 0, 0, i < 3 ? 8 : 0));
    const bonded = stepLaw(stepCohesive, [0.5, 0, c, c, 0, 16 * dt]);
    for (let i = 3; i < 6; i++) assert.ok(wasm.mesh_load(i, 2, 0, -8));
    const released = stepLaw(off, zero.slice(0, width));
    const restored = stepLaw(stepCohesive, zero.with(-1, 16 * dt));
    const final = stepLaw(off, zero.slice(0, width));
    // Both diagonals gain 2c * (0.75/dt)^2 = 9/16. The inverse nodal
    // mass is 1/2, so even the zero-compliance law reacts to 8/17 of the load.
    const fraction = 8 / 17;
    for (let i = 0; i < 3; i++) {
        assert.ok(Math.abs(bonded[i][2] + 8 * fraction) < 1e-13);
        assert.deepEqual(released[i], [0, 0, 0]);
        assert.ok(restored[i][2] < 0);
        assert.deepEqual(final[i], [0, 0, 0]);
        assert.ok(Math.abs(released[i + 3][0] + 2 * fraction) < 1e-13);
        assert.ok(Math.abs(released[i + 3][2] - 8 * fraction) < 1e-13);
    }
}

// Shift the touching rigid surfaces to z = -1/16. The upper body's
// physical gap to the skin is 1/32, within the two envelopes combined.
setup();
const distinct = [1 / 8, 1 / 256, 1 / 16, 1 / 64, 1 / 32, 1 / 32];
const shifted = stepMargins(withMargins(input, distinct));
assert.deepEqual(shifted.slice(start, start + 3), [3, 3, 3]);
for (let i = 0; i < 3; i++) {
    const support = start + 3 + 18 * i;
    const pair = start + 3 + 3 * (18 + 20) + 17 * i;
    assert.equal(shifted[support + 7], 1 / 16);
    assert.equal(shifted[support + 10], 3 / 32);
    assert.equal(shifted[support + 14], 1 / 32);
    assert.equal(shifted[pair + 6], -1 / 16);
    assert.equal(shifted[pair + 9], -1 / 16);
    assert.equal(shifted[pair + 13], 0);
}
setup();
const narrow = distinct.with(5, 1 / 128);
assert.deepEqual(stepMargins(withMargins(input, narrow)).slice(start, start + 3), [0, 3, 3]);

// Empty and sparse scenes still enforce the raw count and iteration
// limits, but potential contact pairs incur no solver work.
const max = 256, width = body(1, 0).length;
const bodies = Array.from({ length: max }, (_, i) => body(1, i + 1)).flat();
const packet = [...bodies, ...Array(2 * (max + 1)).fill(0)];
setup([]);
for (const iterations of [0, 100001, 0xffffffff]) {
    assert.equal(step(packet, max, 0, iterations), -1);
}
assert.equal(step([...body(1, -1), ...packet, 0, 0], max + 1, 0), -1);
for (const count of [65537, 0x55555556, 0xaaaaaaab, 0xffffffff]) {
    assert.equal(step(packet, max, count), -1);
}
assert.equal(wasm.mesh_time(), 0);
assert.deepEqual(step(packet, max, 0, 100000), [...bodies, 0, 0, 0]);
assert.equal(wasm.mesh_time(), dt);
setup();
const combined = step([...bodies, ...tail.slice(0, 6), ...Array(2 * (max + 1)).fill(0)], max, 2);
assert.equal(combined.length, bodies.length + 3 + 3 * 20);
assert.deepEqual(combined.slice(bodies.length, bodies.length + 3), [0, 3, 0]);

// Two families of coincident triangles allow only cross-family contacts.
// Every enabled top touches 101 supports at three vertices apiece. Sliding
// witnesses consume 3 rows and spinning witnesses 6. The iteration guard
// must use the requested budget even though the scene settles immediately.
{
    const supports = 101, count = supports + 111;
    const records = [...Array(supports).fill(body(2, -3 / 16)), ...Array(count - supports).fill(upper)].flat();
    const margins = Array(count).fill([3 / 32, 1 / 64]).flat();
    const flags = Array(count).fill(0);
    function dense(sliding, spinning, iterations) {
        const materials = [], filters = [];
        for (let i = 0; i < count; i++) {
            materials.push(0, 0, 0, 0, 0, 0, 0, i < supports + spinning ? 0.25 : 0, 0, 0);
            if (i < supports) filters.push(0, 2);
            else filters.push(1, i < supports + spinning + sliding ? 1 : 0);
        }
        return invoke([...records, ...margins, ...materials, ...filters, ...flags],
            wasm.mesh_step_rigid_stack_resistance, dt, count, 0, 0, 1, 0, iterations, 1, 1, 1e-6);
    }
    setup();
    // 110 sliding or 54 spinning and 2 sliding tops each give 99,990
    // rows, just under 100,000 rows and 100,000,000 row iterations.
    for (const [sliding, spinning] of [[110, 0], [2, 54]]) {
        const saved = snapshot();
        assert.equal(dense(sliding + 1, spinning, 1), -1);
        assert.equal(dense(sliding, spinning, 1001), -1);
        assert.deepEqual(snapshot(), saved);
        const out = dense(sliding, spinning, 1000);
        const hits = 3 * supports * (sliding + spinning);
        assert.equal(out.length, records.length + 3 + 20 * hits);
        assert.deepEqual(out.slice(records.length, records.length + 3), [0, 0, hits]);
        assert.deepEqual(out.slice(0, records.length), records);
        assert.equal(wasm.mesh_time(), saved[0] + dt);
    }
    // The same dense geometry with every interface vetoed costs zero rows.
    assert.deepEqual(dense(0, 0, 100000), [...records, 0, 0, 0]);
}

// Even an empty skin has its own margin. A zero rigid radius is valid
// when the skin radius is positive.
setup([]);
const three = bodies.slice(0, 3 * width);
const margins = [0, 1 / 64, 1 / 16, 0, 1 / 8, 0, 1 / 32, 0];
const empty = [...three, ...margins, ...Array(8).fill(0)];
assert.deepEqual(stepMargins(empty, 3, 0), [...three, 0, 0, 0]);

// With no skin faces, only the rigid filters remain in the packet.
assert.equal(stepFaceFiltered(empty, faceOpen, 3, 0), -1);
assert.deepEqual(stepFaceFiltered(empty, open, 3, 0), [...three, 0, 0, 0]);

// The per-face material layout keeps the skin margin even when neither
// a skin material nor a skin filter is present.
const emptyMaterials = empty.slice(0, -2);
assert.equal(stepFaceMaterials(empty, open, 3, 0), -1);
assert.equal(stepFaceMaterials(emptyMaterials, faceOpen, 3, 0), -1);
assert.deepEqual(stepFaceMaterials(emptyMaterials, open, 3, 0), [...three, 0, 0, 0]);

// With all parameters per face, an empty skin consumes no entries.
const emptyMargins = [...three, ...margins.slice(0, -2), ...Array(6).fill(0)];
assert.equal(stepFaceMargins(emptyMaterials, open, 3, 0), -1);
assert.deepEqual(stepFaceMargins(emptyMargins, open, 3, 0), [...three, 0, 0, 0]);
assert.equal(stepFixed(emptyMargins, open, [1, 0], 3, 0), -1);
assert.deepEqual(stepFixed(emptyMargins, open, [1, 0, 1], 3, 0), [...three, 0, 0, 0]);

// A prescribed mesh translates in world axes and rotates in local axes
// even with anisotropic inertia. Gravity accelerates only its free peer.
assert.ok(wasm.mesh_reset(0, 0, -8));
const rates = [0.5, -0.25, 0.125, 3, 4, 0];
const rotor = [...body(1, 10).slice(0, -16), 1, 2, 3, 0, 0, 10, 0.5, 0.5, 0.5, 0.5, ...rates];
let poses = [...body(1, 0), ...rotor];
for (let frame = 1; frame <= 3; frame++) {
    const out = stepKinematic([...poses, ...repeated.slice(0, 4), ...tail.slice(-6, -2)],
        open.slice(0, 4), [0, 1], 2, 0);
    assert.deepEqual(out.slice(2 * width), [0, 0, 0]);
    poses = out.slice(0, 2 * width);
    const t = frame * dt, c = Math.cos(2.5 * t), s = Math.sin(2.5 * t) / 5;
    assert.equal(poses[width - 4], -8 * t);
    assert.deepEqual(poses.slice(-13, -10), [0.5 * t, -0.25 * t, 10 + 0.125 * t]);
    assert.deepEqual(poses.slice(-6), rates);
    const rotation = [c - 7 * s, c - s, c + 7 * s, c + s];
    rotation.forEach((q, i) => assert.ok(Math.abs(poses.at(i - 10) - q / 2) < 1e-14));
}

// Both triangles of the upper square rest on the first face of the base.
// Inserting a distant body changes the IDs but leaves the geometry intact.
for (const bodies of [[base, quad], [base, body(1, 4), quad]]) {
    setup();
    const records = bodies.flat();
    const out = step([...records, ...tail.slice(0, 6), ...Array(2 * (bodies.length + 1)).fill(0)], bodies.length);
    assert.equal(wasm.mesh_time(), dt);
    assert.ok(out.every(Number.isFinite));
    assert.deepEqual(out.slice(records.length, records.length + 3), [3, 3, 4]);
    const offset = records.length + 3 + 3 * (18 + 20);
    assert.equal(out.length, offset + 4 * 17);
    checkSquareContacts(out, offset, bodies.length - 1);
}

// Build a connected panel with one or two triangular faces per cell.
function panel(n, z = 3) {
    const columns = Math.min(128, Math.ceil(n / 2));
    const rows = Math.ceil(n / (2 * columns));
    const vertices = [], indices = [];
    for (let y = 0; y <= rows; y++) {
        for (let x = 0; x <= columns; x++) vertices.push(x, y, 0);
    }
    for (let i = 0; i < n; i++) {
        const cell = Math.floor(i / 2), a = cell + Math.floor(cell / columns);
        if (i % 2) indices.push(a + 1, a + columns + 2, a + columns + 1);
        else indices.push(a, a + 1, a + columns + 1);
    }
    return [vertices.length / 3, n, ...vertices, ...indices, ...body(1, z).slice(-17)];
}
// Separated panels have no solver rows even when multiplying their
// face counts by four witnesses would overflow a 32-bit register.
setup([]);
for (const sizes of [[18, 463], [32768, 32768], [16384, 16384, 24576]]) {
    const records = sizes.flatMap((n, i) => panel(n, i + 1));
    const input = [...records, ...Array(2 * (sizes.length + 1)).fill(0)];
    const out = step(input, sizes.length, 0, 100000);
    assert.equal(out.length, records.length + 3);
    assert.deepEqual(out, [...records, 0, 0, 0]);
}
// The cumulative geometry cap remains 65,536 faces even without hits.
const time = wasm.mesh_time();
assert.equal(step([...panel(32768), ...panel(32769, 1), ...Array(6).fill(0)], 2, 0), -1);
assert.equal(wasm.mesh_time(), time);
