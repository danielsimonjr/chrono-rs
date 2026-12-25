// The mixed mesh of src/tests/rust/fea-mixed-step.sh without its links, from the initial-state records of its table.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createMixedMesh } from "../../web/chrono.mjs";

export const table = async name => (await readFile(new URL(`../${name}`, import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
export const kindNames = ["xyz", "xyzD", "xyzDD", "xyzrot", "xyzrot"];
const sizes = [[3, 3], [6, 6], [9, 9], [7, 6], [7, 6]];

export async function build(module, rows, body) {
    const mesh = await createMixedMesh(module, { gravity: [0, 0, -9.81] });
    mesh.setCompiledQuirks(true);
    const kinds = [];
    // Without `body` the rigid body is a fixed node without mass, as the ChMesh does not hold it.
    for (const r of rows.filter(r => r[0] === 1)) {
        const [np, nv] = sizes[r[2]];
        const id = mesh.addNode(kindNames[r[2]], { x: r.slice(4, 4 + np), v: r.slice(4 + np, 4 + np + nv) }, r[3] === 1 || (r[1] === 0 && !body));
        assert.equal(id, r[1]);
        kinds.push(r[2]);
    }
    if (body) mesh.setMass(0, 1, [[0.02, 0.002, -0.001], [0.002, 0.03, 0.0015], [-0.001, 0.0015, 0.04]]);
    mesh.setLoad(19, [0, 0, -0.5], [0.01, 0, 0]);
    mesh.addTetra([1, 2, 3, 4], { density: 1000, young: 2e6, poisson: 0.3, alpha: 0.1, beta: 0.001 });
    const ancf = { thickness: 0.01, angle: 0, density: 500, young: 1e6, poisson: 0.3 };
    mesh.addShellAncf([5, 6, 7, 8], { lengthX: 0.3, lengthY: 0.3, alpha: 0.01, layers: [ancf] });
    const quad = { thickness: 0.02, angle: 0, density: 500, young: 5e7, poisson: 0.3 };
    mesh.addShell3833([9, 10, 11, 12, 13, 14, 15, 16], { alpha: 0.01, layers: [quad] });
    const reissner = { thickness: 0.01, density: 500, young: 1e6, poisson: 0.3, shearFactor: 1, torqueFactor: 0.1, damping: 0.01 };
    mesh.addReissner([17, 18, 19, 20], { layers: [reissner], compiledQuirks: true });
    return { mesh, kinds };
}
