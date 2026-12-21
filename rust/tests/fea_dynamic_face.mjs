// ChLinkNodeFace with a nonzero offset from a moving tetrahedron face.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-dynamic-face.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const dt = 1 / 128, load = [1, 2, -0.5];
const points = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]];
async function scene() {
    const mesh = await createMesh(module);
    const ids = points.map((p, i) => mesh.addNode(p, i === 0 || i === 2));
    mesh.addTetra(ids, { density: 16, young: 400, poisson: 0.25 });
    mesh.setCorotated(true);
    const node = mesh.addNode([0.25, -0.125, 0.5], false, 2);
    mesh.setLoad(node, load);
    return mesh;
}
const state = mesh => [1, 3, 4].flatMap(i => {
    const { position, velocity } = mesh.node(i);
    return [...position, ...velocity];
});
function compare(actual, expected, tolerance, label) {
    assert.equal(actual.length, expected.length);
    expected.forEach((x, i) => assert.ok(Math.abs(actual[i] - x) < tolerance,
        `${label}, component ${i}: ${actual[i]} vs ${x}`));
}

// Reversing winding, exchanging weights and negating the offset preserves
// the attachment and the physical force on node 4.
const link = { node: 4, face: [0, 1, 3], area: [0.25, 0.5], offset: 0.125 };
const reversed = { node: 4, face: new Uint32Array([0, 3, 1]),
    area: new Float64Array([0.5, 0.25]), offset: -0.125 };
assert.equal(rows.length, 32);
for (const attachment of [link, reversed]) {
    const mesh = await scene();
    const snapshot = () => [mesh.time, ...[0, 1, 2, 3, 4].map(i => mesh.node(i))];
    for (const [i, [step, time, ...expected]] of rows.entries()) {
        assert.deepEqual([step, time, expected.length], [i + 1, dt * step, 24]);
        if (step === 17) {
            const before = snapshot();
            for (const invalid of [0, -dt, NaN, Infinity]) {
                assert.throws(() => mesh.stepChronoFaces(invalid, [attachment]), RangeError);
            }
            for (const bad of [
                { node: 5 }, { node: -1 }, { node: 1.5 }, { node: 1 },
                { face: [0, 1] }, { face: [0, 1, 1] }, { face: [0, 1, 5] },
                { area: undefined }, { area: [1] }, { area: [Infinity, 0] },
                { offset: NaN }, { offset: null }, { extra: 1 },
            ]) {
                assert.throws(() => mesh.stepChronoFaces(dt, [{ ...link, ...bad }]), RangeError);
            }
            assert.deepEqual(snapshot(), before);
        }
        const incoming = mesh.node(4).velocity;
        const forces = mesh.stepChronoFaces(dt, [attachment]);
        assert.equal(mesh.time, time);
        assert.equal(forces.length, 1);
        const label = `offset ${attachment.offset}, step ${step}`;
        compare(state(mesh), expected.slice(0, 18), 1e-11, label);
        // GetReactionOnNode has opposite sign to the applied force. Check
        // both reference columns and the independent point-mass impulse.
        const force = forces[0];
        compare(force.map(x => -x), expected.slice(18, 21), 1e-10, label);
        compare(force, expected.slice(21), 1e-10, label);
        const balance = mesh.node(4).velocity.map((v, j) => 2 * (v - incoming[j]) / dt - load[j]);
        compare(force, balance, 1e-11, label);
    }
}

const linked = await scene(), independent = await scene();
for (let i = 0; i < 4; i++) {
    assert.deepEqual(linked.stepChronoFaces(dt, []), []);
    independent.step(dt, "chronoImplicit");
    assert.equal(linked.time, independent.time);
    compare(state(linked), state(independent), 1e-11, "empty face list");
}
