// The records of src/tests/rust/tire-visual.h through Wasm (tireVisualization), as in common/tire_shapes.rs with the
// same declared tolerance: 1e-15 absolute on every number; counts, kinds, parts and file names exact.
import assert from "node:assert/strict";
import { tireVisualization } from "../../web/chrono.mjs";

const TOLERANCE = 1e-15;
// The files hold comments.
const plain = text => JSON.parse(text.replace(/\/\/[^\n]*/g, "").replace(/\/\*[^]*?\*\//g, ""));

// `parts` gives the JSON texts { tire, wheel, tir } of a tire index.
export async function replay(module, table, parts) {
    let largest = 0, count = 0;
    const close = (actual, expected, what) => {
        const error = Math.abs(actual - expected);
        assert.ok(error <= TOLERANCE, `${what}: ${actual} vs ${expected}`);
        largest = Math.max(largest, error);
    };
    for (const row of table.trim().split("\n").map(l => l.split(",").map(Number))) {
        const { tire, wheel, tir } = parts(row[1]);
        const run = options => tireVisualization(module, wheel, tire, { ...(tir ? { tir } : {}), ...options });
        count++;
        if (row[0] === 0) {
            const r = await run({ wheel: "none", tire: "none" });
            close(r.visualizationWidth, row[2], "GetVisualizationWidth");
            close(r.radius, row[3], "GetRadius");
            assert.equal(r.shapes.length, 0);
            continue;
        }
        const side = row[3] === 0 ? "left" : "right";
        const vis = ["none", "primitives", "mesh", "collision"][row[4]];
        const options = { side, offset: row[2], wheel: vis, tire: vis };
        const r = await run(options);
        assert.equal(r.side, side, "ChWheel::GetSide");
        const { Visualization: { "Mesh Filename Left": l, "Mesh Filename Right": m } = {}, "Contact Mesh": contact } = plain(tire);
        const rim = plain(wheel).Visualization["Mesh Filename"] ?? null;
        assert.equal(r.tireMeshFile, row[5] < 0 ? null : [l, m][row[5]], "tire GetMeshFilename");
        assert.equal(r.wheelMeshFile, row[6] === 0 ? rim : null, "wheel GetMeshFilename");
        assert.equal(r.shapes.length, row[7]);
        r.shapes.forEach((s, k) => {
            const c = row.slice(8 + 10 * k, 18 + 10 * k);
            assert.equal(s.part, k === 0 ? "wheel" : "tire");
            assert.equal(s.kind, c[0] === 0 ? "cylinder" : "mesh");
            if (s.kind === "mesh")
                assert.equal(s.file, k === 0 ? rim : vis === "mesh" ? [l, m][row[3]] : contact["Mesh Filename"]);
            [...s.position, ...s.rotation, s.radius, s.height].forEach((x, j) => close(x, c[1 + j], `shape ${k} ${j}`));
        });
        const removed = await run({ ...options, remove: ["wheel", "tire"] });
        assert.equal(removed.shapes.length, row[8 + 10 * row[7]]);
    }
    return { count, largest };
}
