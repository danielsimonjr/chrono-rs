// ChElementTetraCorot_4 before Relax, immediately after it, and under a new displacement.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMesh } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("fea-tetra-relax.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
// The last two cases are inverted: ChElementTetraCorot_4 negates the reflection.
const cases = ["stretch", "rotation", "shear", "translation", "mixed", "mirror", "swap"];
const setup = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]];
assert.equal(rows.length, cases.length * 3);

for (const [kind, name] of cases.entries()) {
    const mesh = await createMesh(module);
    const ids = setup.map(p => mesh.addNode(p));
    mesh.addTetra(ids, { density: 16, young: 400, poisson: 0.25 });
    for (let phase = 0; phase < 3; phase++) {
        const row = rows[3 * kind + phase];
        const label = `${name}, phase ${phase}`;
        assert.deepEqual([row.length, row[0], row[1]], [50, kind, phase], label);
        // Relax changes X0 in place. Leave the current geometry untouched
        // across this transition, including any rigid translation or rotation.
        if (phase === 1) mesh.relax();
        else mesh.setPositions(ids.map(i => [i, row.slice(14 + 3 * i, 17 + 3 * i)]));
        assert.deepEqual(ids.flatMap(i => mesh.referencePosition(i)), row.slice(2, 14), label);
        assert.deepEqual(ids.flatMap(i => mesh.node(i).position), row.slice(14, 26), label);
        for (const i of ids) assert.equal(mesh.node(i).mass, 2 / 3);

        const { strain, stress, forces } = mesh.tetraCorotated(0);
        assert.deepEqual([strain.length, stress.length, ...forces.map(f => f.length)], [6, 6, 3, 3, 3, 3]);
        // Engineering strains and stresses are local, nodal forces are world XYZ.
        // The largest error is 2.3e-13 for values up to 1720; a polar
        // decomposition to 1e-15 instead of Chrono's 1e-6 departs by 1.7e-11.
        [...strain, ...stress, ...forces.flat()].forEach((value, i) => {
            const expected = row[26 + i];
            assert.ok(Math.abs(value - expected) < 1e-11,
                `${label}, column ${26 + i}: ${value} vs ${expected}`);
        });
        assert.equal(mesh.time, 0);
    }
    const state = mesh.tetraCorotated(0);
    for (const id of [-1, 0.5, 1, 2 ** 32, NaN]) {
        assert.throws(() => mesh.tetraCorotated(id), RangeError);
    }
    assert.deepEqual(mesh.tetraCorotated(0), state);
}
