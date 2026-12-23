// ChVehicleCosimTerrainNodeGranularOMP in the single-wheel rig through Wasm: the three
// ranks of vehicle-cosim-granular-rig.csv as three instances (createCosimReplay), driven
// in one thread with one mailbox per rank (the rule of vehicle_cosim::serial). Open loop
// the granular terrain computes against the recorded rig and tire; closed loop the rig
// computes too. Same tolerances as vehicle_cosim_granular_rig.rs.
// Usage: node rust/tests/vehicle_cosim_granular_rig.mjs WASM
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createCosimReplay } from "../web/chrono.mjs";

const here = new URL(".", import.meta.url);
const wasm = readFileSync(process.argv[2]);
const lines = readFileSync(new URL("vehicle-cosim-granular-rig.csv", here), "utf8").split("\n");
const spec = Buffer.from(lines[0].split(",")[2], "hex").toString("utf8");
const trace = lines.slice(1).join("\n");
const tireJSON = readFileSync(new URL("../../data/vehicle/cosim/tire/RigidTire_mesh_coarse.json", here), "utf8");
const tireOBJ = readFileSync(new URL("../../data/vehicle/cosim/tire/tire_coarse.obj", here), "utf8");
// Declared before comparing (see vehicle_cosim_granular_rig.rs).
const OPEN = { pose: 0, velocity: 0, force: 0, other: 0 };
const CLOSED = { pose: 2e-12, velocity: 2e-9, force: 1e-6, other: 2e-12 };
const STEPS = 150, DT = 1e-3, MIB = 1 << 20;

async function phase(nodes, boxes, gather) {
    for (;;) {
        let progress = false;
        for (const [i, node] of nodes.entries()) {
            for (let op = node.poll(); op !== null; op = node.poll()) {
                if (op.kind === "send") {
                    boxes[op.dest].push({ from: i, tag: op.tag, frame: op.frame });
                    progress = true;
                } else if (op.kind === "recv") {
                    const at = boxes[i].findIndex(m => m.from === op.source && m.tag === op.tag);
                    if (at < 0) break;
                    const m = boxes[i].splice(at, 1)[0];
                    node.deliver(m.from, m.frame);
                    progress = true;
                } else {
                    if (gather[i] === undefined) {
                        gather[i] = op.value;
                        progress = true;
                    }
                    if (gather.filter(v => v !== undefined).length !== nodes.length) break;
                    node.deliverGathered(gather.slice());
                    progress = true;
                }
            }
        }
        if (!progress) break;
    }
    for (const node of nodes) assert.equal(node.poll(), null, "deadlock: a receive has no message");
}

async function run({ rig }) {
    const options = rank => {
        const o = { tireJSON, tireOBJ, length: 2, width: 0.6, pathLength: 2 };
        if (rank === 0 && rig) o.rig = { location: [1, 0, 0.425], mass: 100 };
        if (rank === 1) o.granularTerrain = { spec, stepSize: 1e-4, settlingTime: 0.02, compiledQuirks: true };
        return o;
    };
    const nodes = await Promise.all([0, 1, 2].map(r => createCosimReplay(wasm, trace, r, options(r))));
    const boxes = [[], [], []], gather = [];
    for (const n of nodes) n.initialize();
    await phase(nodes, boxes, gather);
    for (let step = 0; step < STEPS; step++) {
        for (const n of nodes) n.synchronize(step, step * DT);
        await phase(nodes, boxes, gather);
        for (const n of nodes) n.advance(DT);
    }
    return nodes;
}

const within = (name, e, tol) => {
    assert.ok(e.call === undefined, `${name}: call ${e.call} differs`);
    for (const k of ["pose", "velocity", "force", "other"]) assert.ok(e[k] <= tol[k], `${name} ${k}: ${e[k]} > ${tol[k]}`);
};
let nodes = await run({ rig: false });
within("open terrain", nodes[1].errors(), OPEN);
nodes = await run({ rig: true });
for (const [r, n] of nodes.entries()) {
    within(`closed rank ${r}`, n.errors(), CLOSED);
    assert.ok(n.memoryBytes() < 96 * MIB);
}
// Refused: an invalid specification or step, and the option on another rank.
await assert.rejects(createCosimReplay(wasm, trace, 1, { tireJSON, tireOBJ, granularTerrain: { spec: spec.replace("\"Radius\": 0.04", "\"Radius\": 0"), stepSize: 1e-4, settlingTime: 0.02 } }));
await assert.rejects(createCosimReplay(wasm, trace, 0, { tireJSON, tireOBJ, granularTerrain: { spec, stepSize: 1e-4, settlingTime: 0.02 } }));
await assert.rejects(createCosimReplay(wasm, trace, 1, { tireJSON, tireOBJ, granularTerrain: { spec, stepSize: 0, settlingTime: 0.02 } }));
console.log("vehicle_cosim_granular_rig.mjs: granular terrain open loop exact, closed loop within tolerance");
