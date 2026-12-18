// Inspect the stress-free particle clouds and bonds before integration.
// The box uses the FillBox call from demo_PERI_fracture.cpp.
import { readFile } from "node:fs/promises";
import { createPeridynamics, fillPeridynamics } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const source = await WebAssembly.compile(bytes);
const density = 1000;
const box = {
    type: "box", lengths: [3, 1.5, 3], spacing: 3 / 25, position: [0, -3.4, 0],
    horizonFactor: 1.6, collisionFactor: 0.4,
};
const sphere = {
    type: "sphere", radius: 0.5, spacing: 0.125, position: [2, 1, 0],
    rotation: [Math.SQRT1_2, 0, 0, Math.SQRT1_2],
};

// Generate the expected positions in Chrono's X, Y, Z loop order. Checking
// each ID also detects incorrect rotation of a symmetric sphere lattice.
function* sites(shape, [nx, ny, nz]) {
    const h = shape.spacing;
    for (let i = 0; i < nx; i++) {
        for (let j = 0; j < ny; j++) {
            for (let k = 0; k < nz; k++) {
                if (shape.type === "box") {
                    // The half-cell offset starts from each negative face.
                    // Along Y, 12.5 cells truncate to 12 without recentering.
                    yield {
                        position: [(i + 0.5) * h - 1.5, (j + 0.5) * h - 0.75 - 3.4, (k + 0.5) * h - 1.5],
                        boundary: !i || !j || !k || i === nx - 1 || j === ny - 1 || k === nz - 1,
                    };
                } else {
                    const [x, y, z] = [i, j, k].map(v => (v + 0.5) * h - shape.radius);
                    const radial = Math.hypot(x, y, z);
                    if (radial < shape.radius) {
                        yield { position: [2 - y, 1 + x, z], boundary: shape.radius - radial < 0.866025 * h };
                    }
                }
            }
        }
    }
}

console.log("shape,node,x_m,y_m,z_m,mass_kg,boundary,neighbors");
async function inspect(shape, expected) {
    const { type, spacing } = shape;
    const cloud = await fillPeridynamics(source, shape);
    const model = await createPeridynamics(source, {
        ...cloud, density, young: 3e9, damping: 0.00001, maxStretch: 0.005,
    });
    const { nodes, bonds, elasticEnergy } = model.state();
    if (!(nodes.length === expected.count && elasticEnergy === 0
        && Math.abs(cloud.horizon - 1.6 * spacing) < 1e-12
        && Math.abs(cloud.contact.radius - expected.collisionFactor * spacing) < 1e-12)) {
        throw new Error(`Unexpected ${type} lattice or material setup`);
    }

    // At horizon 1.6h, only axis neighbors and face diagonals are present.
    // For a box, count edges along each axis and two diagonals per grid face.
    const degree = new Uint8Array(nodes.length);
    const seen = new Set();
    let axial = 0, diagonal = 0;
    for (const { a, b, rest, broken } of bonds) {
        const key = a * nodes.length + b;
        const delta = nodes[a].position.map((x, j) => x - nodes[b].position[j]);
        if (!(a < b && !broken && !seen.has(key) && Math.abs(Math.hypot(...delta) - rest) < 1e-12)) {
            throw new Error(`Invalid ${type} bond`);
        }
        seen.add(key);
        if (Math.abs(rest - spacing) < 1e-12) axial++;
        else if (Math.abs(rest - Math.SQRT2 * spacing) < 1e-12) diagonal++;
        else throw new Error(`Unexpected ${type} neighbor distance`);
        degree[a]++;
        degree[b]++;
    }

    let boundary = 0, mass = 0;
    const lattice = sites(shape, expected.size);
    for (const [i, node] of nodes.entries()) {
        const site = lattice.next().value;
        if (!site || node.boundary !== site.boundary ||
            !node.position.every((v, axis) => Math.abs(v - site.position[axis]) < 1e-12)) {
            throw new Error(`Unexpected ${type} position or boundary flag at node ${i}`);
        }
        const nodeMass = density * cloud.nodes[i].volume;
        mass += nodeMass;
        boundary += Number(node.boundary);
        console.log([type, i, ...node.position, nodeMass, Number(node.boundary), degree[i]].join(","));
    }
    console.error(JSON.stringify({ type, count: nodes.length, boundary, mass, axial, diagonal }));
    if (!(boundary === expected.boundary && Math.abs(mass - expected.mass) < 1e-8
        && axial === expected.axial && diagonal === expected.diagonal)) {
        throw new Error(`Unexpected ${type} mass, boundary count or topology`);
    }
}

await inspect(box, { size: [25, 12, 25], count: 7500, boundary: 2210, mass: 13500,
    axial: 21275, diagonal: 40224, collisionFactor: 0.4 });
await inspect(sphere, { size: [8, 8, 8], count: 280, boundary: 144, mass: density * Math.PI / 6,
    axial: 684, diagonal: 1248, collisionFactor: 0.3 });
