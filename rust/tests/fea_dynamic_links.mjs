// Replay two corotated solids joined at their free tips by a ChLinkNodeNode.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-dynamic-links.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const dt = 1 / 128;
const points = [
    [0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1],
    [0, 0, 2], [-1, 0, 2], [0, 1, 2], [0, 0, 1],
];
async function scene() {
    const mesh = await createMesh(module);
    points.forEach((p, i) => mesh.addNode(p, i % 4 !== 3));
    const material = { density: 16, young: 400, poisson: 0.25 };
    mesh.addTetra([0, 1, 2, 3], material);
    mesh.addTetra([4, 5, 6, 7], material);
    mesh.setCorotated(true);
    mesh.setLoad(3, [1, 2, -0.5]);
    return mesh;
}
const tip = (mesh, id) => {
    const { position, velocity } = mesh.node(id);
    return [...position, ...velocity];
};
function compare(actual, expected, tolerance, label) {
    assert.equal(actual.length, expected.length);
    expected.forEach((x, i) => assert.ok(Math.abs(actual[i] - x) < tolerance,
        `${label}, component ${i}: ${actual[i]} vs ${x}`));
}

assert.equal(rows.length, 32);
for (const reverse of [false, true]) {
    const mesh = await scene();
    const links = reverse ? [new Uint32Array([7, 3])] : [[3, 7]];
    const snapshot = () => [mesh.time, ...points.map((_, i) => mesh.node(i))];
    for (const [index, [step, time, ...expected]] of rows.entries()) {
        assert.deepEqual([step, time, expected.length], [index + 1, dt * step, 21]);
        if (step === 17) {
            const before = snapshot();
            for (const bad of [0, -dt, NaN, Infinity]) {
                assert.throws(() => mesh.stepChronoLinks(bad, links), RangeError);
            }
            for (const invalid of [null, [[3]], [[3, 7, 1]], [[3, 3]], [[0, 1]],
                [[3, 8]], [[3, -1]], [[0.5, 7]], [[3, 7], [7, 3]]]) {
                assert.throws(() => mesh.stepChronoLinks(dt, invalid), RangeError);
            }
            assert.deepEqual(snapshot(), before);
        }
        // The fixture reports elastic forces before the step and motion after it.
        const elastic = [0, 1].flatMap(i => mesh.tetraCorotated(i).forces[3]);
        const reactions = mesh.stepChronoLinks(dt, links);
        assert.equal(mesh.time, time);
        assert.equal(reactions.length, 1);
        const onFirstTip = reactions[0].map(x => reverse ? -x : x);
        const label = `reverse ${reverse}, step ${step}`;
        compare([...tip(mesh, 3), ...tip(mesh, 7)], expected.slice(0, 12), 1e-11, label);
        compare([...onFirstTip, ...elastic], expected.slice(12), 1e-10, label);
    }
}

// Empty links should integrate the same two independent solids as the
// ordinary Chrono linearized implicit step and return no reaction vectors.
const linked = await scene(), independent = await scene();
for (let i = 0; i < 4; i++) {
    assert.deepEqual(linked.stepChronoLinks(dt, []), []);
    independent.step(dt, "chronoImplicit");
    assert.equal(linked.time, independent.time);
    for (const id of [3, 7]) {
        compare(tip(linked, id), tip(independent, id), 1e-11, `unlinked node ${id}`);
    }
}
