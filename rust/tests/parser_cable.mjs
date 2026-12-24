// ChParserMbsYAML cable demo, including both NODE_FRAME and NODESLOPE_FRAME.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { parseCableYaml } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const read = path => readFile(new URL(path, import.meta.url), "utf8");
const yaml = name => read("../../data/yaml/fea/" + name);
const scene = await yaml("mbs.yaml");
const model = "model_cables.yaml", solver = "solver.yaml";
const parts = { [model]: await yaml(model), [solver]: await yaml(solver) };
const rows = (await read("parser-cable.csv")).trim().split("\n").map(line => line.split(",").map(Number));
const { name, timeStep, gravityZ, bodies, cables, nodes } = await parseCableYaml(source, scene, parts);
assert.equal(name, "Cables");
assert.equal(timeStep, .001);
assert.deepEqual(bodies.map(b => b.name), ["ground", "mid_body", "end_body"]);
assert.deepEqual(cables.map(c => [c.name, c.firstNode, c.elements]),
    [["beam1", 0, 5], ["beam2", 6, 3]]);
assert.deepEqual(nodes.map(n => n.positionBody), [0, null, null, null, null, 1, 1, null, null, 2]);
assert.deepEqual(nodes.map(n => n.slopeBody), [null, null, null, null, null, 1, 1, null, null, 2]);
assert.equal(rows.length, 2 * nodes.length);
for (const step of [0, 1]) {
    const t = step * timeStep;
    for (const [id, c] of cables.entries()) {
        for (let i = 0; i <= c.elements; ++i) {
            const node = nodes[c.firstNode + i];
            const [x, y, z] = node.position, [a, b, d] = node.slope;
            const state = [step, id, i, t, gravityZ, x, y, z + t * node.velocityZ,
                a, b, d + t * node.slopeRateZ, 0, 0, step * node.velocityZ, 0, 0, step * node.slopeRateZ,
                ...bodies.flatMap(body => [body.position[2] + t * body.velocityZ,
                    step * body.velocityZ, step * body.omegaY])];
            const row = rows[step * nodes.length + c.firstNode + i];
            assert.equal(row.length, state.length);
            state.forEach((v, j) => {
                // Finite-difference axial drift and MINRES roundoff in Chrono.
                const tol = j === 11 ? 1e-9 : j === 14 ? 2e-8 : [8, 16].includes(j) ? 3e-11 : 3e-12;
                assert.ok(Math.abs(v - row[j]) < tol, [step, id, i, j, v, row[j]].join(" "));
            });
        }
    }
}

const noGravity = await parseCableYaml(source,
    scene.replace("end_time: 100", "end_time: 100\n  gravity: [0,0,0]"), parts);
assert.ok(noGravity.nodes.every(n => !n.velocityZ && !n.slopeRateZ));
const free = await parseCableYaml(source, scene, { ...parts,
    [model]: parts[model].replace("body: ground", "body: mid_body") });
assert.ok(free.nodes.every(n => Math.abs(n.velocityZ - timeStep * gravityZ) < 1e-13));
await assert.rejects(parseCableYaml(source, scene, { [model]: parts[model] }));
await assert.rejects(parseCableYaml(source, scene, { ...parts, [solver]: "bad" }));
for (const [old, bad] of [["num_elements: 5", "num_elements: 5.5"], ["index: 6", "index: 0"],
    ["name: beam2", "name: beam1"], ["body: mid_body", "body: missing"],
    ["body_direction: [1, 0, 0]", "body_direction: [0, 1, 0]"], ["diameter: 0.015", "diameter: -1"]]) {
    await assert.rejects(parseCableYaml(source, scene, { ...parts, [model]: parts[model].replace(old, bad) }));
}
