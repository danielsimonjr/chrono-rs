// ChVehicleCosimTerrainNodeGranularOMP in the single-wheel rig through Wasm: the three
// ranks of vehicle-cosim-granular-rig.csv as three instances (createCosimReplay), driven
// in one thread with one mailbox per rank (the rule of vehicle_cosim::serial). Open loop
// the granular terrain computes against the recorded rig and tire; closed loop the rig
// computes too. Same tolerances as vehicle_cosim_granular_rig.rs. The DEM node of
// vehicle-cosim-granular-dem.csv (case 4) then takes rank 1 in the closed loop, as in
// vehicle_cosim_granular_compare.rs.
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
const FIRST_CONTACT = 3; // steps between the first contact of the DEM and of the OMP bed
const demLine = readFileSync(new URL("vehicle-cosim-granular-dem.csv", here), "utf8").split("\n").find(l => l.startsWith("J,4,"));
const demSpec = Buffer.from(demLine.split(",")[2], "hex").toString("utf8");

// The vertical force of each force message (six doubles, tag >= 0) in `frames`, which a
// terrain rank sent: tag (int32), datatype code, then the payload.
const verticalForces = frames => frames
    .filter(f => f.length === 5 + 48 && new DataView(f.buffer, f.byteOffset).getInt32(0, true) >= 0)
    .map(f => new DataView(f.buffer, f.byteOffset).getFloat64(5 + 16, true));

async function phase(nodes, boxes, gather, sent) {
    for (;;) {
        let progress = false;
        for (const [i, node] of nodes.entries()) {
            for (let op = node.poll(); op !== null; op = node.poll()) {
                if (op.kind === "send") {
                    boxes[op.dest].push({ from: i, tag: op.tag, frame: op.frame });
                    if (i === 1) sent.push(op.frame);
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

async function run({ rig, steps = STEPS, terrain = { granularTerrain: { spec, stepSize: 1e-4, settlingTime: 0.02, compiledQuirks: true } }, record = trace }) {
    const options = rank => {
        const o = { tireJSON, tireOBJ, length: 2, width: 0.6, pathLength: 2 };
        if (rank === 0 && rig) o.rig = { location: rig, mass: 100 };
        if (rank === 1) Object.assign(o, terrain);
        return o;
    };
    const nodes = await Promise.all([0, 1, 2].map(r => createCosimReplay(wasm, record, r, options(r))));
    const boxes = [[], [], []], gather = [], sent = [];
    for (const n of nodes) n.initialize();
    await phase(nodes, boxes, gather, sent);
    for (let step = 0; step < steps; step++) {
        for (const n of nodes) n.synchronize(step, step * DT);
        await phase(nodes, boxes, gather, sent);
        for (const n of nodes) n.advance(DT);
    }
    nodes.sent = sent;
    return nodes;
}

const within = (name, e, tol) => {
    assert.ok(e.call === undefined, `${name}: call ${e.call} differs`);
    for (const k of ["pose", "velocity", "force", "other"]) assert.ok(e[k] <= tol[k], `${name} ${k}: ${e[k]} > ${tol[k]}`);
};
let nodes = await run({ rig: false });
within("open terrain", nodes[1].errors(), OPEN);
// 70 steps with NSC contact in the terrain node and its step of 1 ms.
const nscTrace = readFileSync(new URL("vehicle-cosim-granular-nsc-rig.csv", here), "utf8").split("\n").slice(1).join("\n");
nodes = await run({ rig: false, steps: 70, record: nscTrace, terrain: { granularTerrain: { spec, stepSize: 1e-3, settlingTime: 0.02, compiledQuirks: true, contactMethod: "NSC" } } });
within("open NSC terrain", nodes[1].errors(), { pose: 0, velocity: 0, force: 1e-6, other: 1e-12 });
assert.ok(Math.max(...verticalForces(nodes.sent)) > 1e5);
assert.ok(nodes[1].memoryBytes() < 96 * MIB);
// "PlainCoulomb" is read only without compiledQuirks (the C++ reader tests "Hertz" twice):
// with compiledQuirks the bed keeps the Hertz law of the recording, without it the law
// changes and the forces leave the recording once the tire touches.
const coulomb = spec.replace('"Hertz"', '"PlainCoulomb"');
assert.notEqual(coulomb, spec);
nodes = await run({ rig: false, terrain: { granularTerrain: { spec: coulomb, stepSize: 1e-4, settlingTime: 0.02, compiledQuirks: true } } });
within("open terrain, PlainCoulomb read as compiled", nodes[1].errors(), OPEN);
nodes = await run({ rig: false, terrain: { granularTerrain: { spec: coulomb, stepSize: 1e-4, settlingTime: 0.02 } } });
assert.ok(nodes[1].errors().force > 1, `PlainCoulomb: ${JSON.stringify(nodes[1].errors())}`);
// The DEM node on rank 1 of the closed loop, the rig over the middle of the bed (the DEM
// domain is centered at the origin): the tire touches the DEM bed within FIRST_CONTACT steps
// of the recorded OMP bed, and the grains only push.
// The recorded OMP bed first pushes on the tire at step 42 (vehicle_cosim_granular_rig.rs).
const firstOmp = 42;
nodes = await run({ rig: [0, 0, 0.425], terrain: { granularDemTerrain: { spec: demSpec, stepSize: 1e-4, settlingTime: 0.02 } } });
const demForces = verticalForces(nodes.sent);
const firstDem = demForces.findIndex(f => f !== 0);
assert.ok(firstDem >= 0 && Math.abs(firstDem - firstOmp) <= FIRST_CONTACT, `first contact DEM ${firstDem}, OMP ${firstOmp}`);
assert.ok(demForces.every(f => f >= 0) && Math.max(...demForces) > 1000);
assert.ok(nodes[1].memoryBytes() < 96 * MIB);
// "FRCTIONLESS" is the frictionless model only with compiledQuirks (the C++ reader misspells
// it): with it the grains drop their friction and the forces on the tire change.
const misspelled = demSpec.replace('"MULTI_STEP"', '"FRCTIONLESS"');
assert.notEqual(misspelled, demSpec);
const dem = async compiledQuirks => (await run({ rig: [0, 0, 0.425], steps: 60,
    terrain: { granularDemTerrain: { spec: misspelled, stepSize: 1e-4, settlingTime: 0.02, compiledQuirks } } })).sent
    .map(f => Buffer.from(f).toString("hex")).join();
assert.notEqual(await dem(true), await dem(false), "FRCTIONLESS: the same messages with and without compiledQuirks");
await assert.rejects(createCosimReplay(wasm, trace, 1, { tireJSON, tireOBJ, granularDemTerrain: { spec: demSpec.replace('"Radius": 0.04', '"Radius": 0'), stepSize: 1e-4, settlingTime: 0.02 } }));
await assert.rejects(createCosimReplay(wasm, trace, 2, { tireJSON, tireOBJ, granularDemTerrain: { spec: demSpec, stepSize: 1e-4, settlingTime: 0.02 } }));
await assert.rejects(createCosimReplay(wasm, trace, 1, { tireJSON, tireOBJ, granularDemTerrain: { spec: demSpec, stepSize: Number.NaN, settlingTime: 0.02 } }));
nodes = await run({ rig: [1, 0, 0.425] });
for (const [r, n] of nodes.entries()) {
    within(`closed rank ${r}`, n.errors(), CLOSED);
    assert.ok(n.memoryBytes() < 96 * MIB);
}
// Refused: an invalid specification or step, and the option on another rank.
await assert.rejects(createCosimReplay(wasm, trace, 1, { tireJSON, tireOBJ, granularTerrain: { spec: spec.replace("\"Radius\": 0.04", "\"Radius\": 0"), stepSize: 1e-4, settlingTime: 0.02 } }));
await assert.rejects(createCosimReplay(wasm, trace, 0, { tireJSON, tireOBJ, granularTerrain: { spec, stepSize: 1e-4, settlingTime: 0.02 } }));
await assert.rejects(createCosimReplay(wasm, trace, 1, { tireJSON, tireOBJ, granularTerrain: { spec, stepSize: 0, settlingTime: 0.02 } }));
console.log(`vehicle_cosim_granular_rig.mjs: granular terrain open loop exact, closed loop within tolerance; DEM first contact ${firstDem} (OMP ${firstOmp}), peak ${Math.max(...demForces).toFixed(0)} N`);
