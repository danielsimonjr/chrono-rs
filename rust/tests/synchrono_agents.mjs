// The SynChrono agents through Wasm (createSynAgent), with the cases of
// rust/tests/synchrono_agents.rs: SynCopterAgent, SynTrackedVehicleAgent and
// SynSCMTerrainAgent (SetKey, Update, GatherMessages,
// GatherDescriptionMessages, RegisterZombie, SetTerrain, ProcessMessage and
// the zombie's SynchronizeZombie), SynAgent::SetProcessMessageCallback and
// SCMParameters. Exact values: no arithmetic.
// Usage: node rust/tests/synchrono_agents.mjs path/to/chrono_rs.wasm
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createSynAgent } from "../web/chrono.mjs";

const wasm = readFileSync(process.argv[2]);
const scmMessage = (source, nodes) => ({ source, type: "scm", time: 0.5, nodes });

// SynCopterAgent: the key, Update (setState) and both message lists.
const copter = await createSynAgent(wasm, { type: "copter_description", chassis_vis_file: "c.obj", propeller_vis_file: "p.obj", num_props: 6 });
assert.deepEqual(copter.key, [0, 0]);
assert.equal(copter.gatherMessages()[0].source[0], -1);
copter.setKey([1, 2]);
assert.deepEqual(copter.key, [1, 2]);
const state = copter.gatherMessages()[0];
assert.equal(state.type, "copter_state");
assert.throws(() => copter.setState({ ...state, type: "wheeled_state", wheels: [] }), RangeError);
copter.setState({ ...state, time: 0.25 });
copter.update();
const [description] = copter.gatherDescriptionMessages();
assert.deepEqual([description.type, description.source, description.num_props], ["copter_description", [1, 2], 6]);
assert.equal(copter.gatherMessages()[0].time, 0.25);
// The state agents ignore messages and zombies, as the C++ agents.
copter.processMessage(scmMessage([1, 1], [[0, 0, 1]]));
copter.registerZombie([1, 1]);
assert.throws(() => copter.terrain, RangeError);
assert.throws(() => copter.record([[0, 0, 1]]), RangeError);
copter.close();
assert.throws(() => copter.key);

// SynTrackedVehicleAgent.
const tracked = await createSynAgent(wasm, {
    type: "tracked_description", json: "M113.json", chassis_vis_file: "", track_shoe_vis_file: "", left_sprocket_vis_file: "",
    right_sprocket_vis_file: "", left_idler_vis_file: "", right_idler_vis_file: "", left_road_wheel_vis_file: "",
    right_road_wheel_vis_file: "", num_track_shoes: 0, num_sprockets: 0, num_idlers: 0, num_road_wheels: 0,
});
tracked.setKey([1, 3]);
tracked.update();
assert.deepEqual(tracked.gatherDescriptionMessages().map(m => [m.type, m.json, m.source]), [["tracked_description", "M113.json", [1, 3]]]);
assert.deepEqual(tracked.gatherMessages().map(m => [m.type, m.source, m.track_shoes.length]), [["tracked_state", [1, 3], 0]]);
// SetZombieVisualizationFilesFromJSON of SynTrackedVehicleAgent: the description changes.
tracked.setZombieVisualizationFilesFromJSON(`{"Name": "M113", "Type": "Vehicle", "Template": "TrackedVehicle",
  "Zombie": {"Chassis Visualization File": "c.obj", "Track Shoe Visualization File": "s.obj",
    "Left Sprocket Visualization File": "ls.obj", "Right Sprocket Visualization File": "rs.obj",
    "Left Idler Visualization File": "li.obj", "Right Idler Visualization File": "ri.obj",
    "Left Road Wheel Visualization File": "lw.obj", "Right Road Wheel Visualization File": "rw.obj",
    "Number of Track Shoes": 127, "Number of Sprockets": 2, "Number of Idlers": 2, "Number of Road Wheels": 10}}`);
const filled = tracked.gatherDescriptionMessages()[0];
assert.deepEqual([filled.json, filled.chassis_vis_file, filled.num_track_shoes, filled.num_road_wheels], ["M113.json", "c.obj", 127, 10]);
assert.throws(() => tracked.setZombieVisualizationFilesFromJSON("{}"), RangeError);
assert.deepEqual(tracked.gatherDescriptionMessages()[0], filled);
await assert.rejects(createSynAgent(wasm, { type: "simulation", quit: false }), RangeError);

// SynSCMTerrainAgent: record, Update, GatherMessages sends each change once.
const scm = await createSynAgent(wasm, "scm");
scm.setKey([2, 3]);
scm.record([[5, 1, -0.2], [-3, 0, -0.1]]);
assert.throws(() => scm.record([[5, 1, "x"]]), RangeError);
assert.deepEqual(scm.pending, [[-3, 0, -0.1], [5, 1, -0.2]]);
scm.update();
const sent = scm.gatherMessages();
assert.deepEqual(sent.map(m => [m.type, m.source, m.nodes]), [["scm", [2, 3], [[-3, 0, -0.1], [5, 1, -0.2]]]]);
assert.deepEqual(scm.pending, []);
assert.deepEqual(scm.gatherDescriptionMessages()[0].type, "scm");

// RegisterZombie keeps the zombie only with a terrain; ProcessMessage then
// writes the levels of that zombie (SetModifiedNodes).
assert.equal(scm.terrain, null);
scm.registerZombie([1, 1]);
assert.deepEqual(scm.zombies, []);
scm.setTerrain([[0, 0, -0.01], [4, 2, -0.02]]);
scm.registerZombie([1, 1]);
assert.deepEqual(scm.zombies, [[1, 1]]);
scm.processMessage(scmMessage([3, 1], [[4, 2, 9]]));
scm.processMessage({ source: [1, 1], type: "simulation", quit: false });
assert.deepEqual(scm.terrain, [[0, 0, -0.01], [4, 2, -0.02]]);
const seen = [];
scm.setProcessMessageCallback(m => seen.push(m.source));
scm.processMessage(scmMessage([1, 1], [[4, 2, -0.05], [-1, 3, 0.03]]));
assert.deepEqual(scm.terrain, [[-1, 3, 0.03], [0, 0, -0.01], [4, 2, -0.05]]);
assert.deepEqual(seen, [[1, 1]]);
scm.setProcessMessageCallback(null);
scm.processMessage(scmMessage([1, 1], []));
assert.equal(seen.length, 1);
assert.throws(() => scm.processMessage({ type: "scm" }), RangeError);
assert.throws(() => scm.setTerrain([[0, 0]]), RangeError);
assert.equal(scm.terrain.length, 3);
scm.setTerrain(null);
assert.equal(scm.terrain, null);
assert.deepEqual(scm.zombies, [[1, 1]]);

// SCMParameters: SetParameters keeps the elastic stiffness at least Kphi;
// InitializeParametersAsSoft, Mid and Hard.
assert.deepEqual(scm.soilParameters([3e6, 1, 1.2, 2, 25, 0.02, 1e6, 5]), [3e6, 1, 1.2, 2, 25, 0.02, 3e6, 5]);
assert.deepEqual(scm.soilParameters("soft"), [0.2e6, 0, 1.1, 0, 30, 0.01, 4e7, 3e4]);
assert.deepEqual(scm.soilParameters("mid"), [2e6, 0, 1.1, 0, 30, 0.01, 2e8, 3e4]);
assert.deepEqual(scm.soilParameters("hard"), [5301e3, 102e3, 0.793, 1.3e3, 31.1, 1.2e-2, 4e8, 3e4]);
assert.throws(() => scm.soilParameters("loam"), RangeError);
assert.throws(() => scm.soilParameters([1, 2]), RangeError);
assert.throws(() => tracked.soilParameters("soft"), RangeError);
scm.close();

// The agent table of one instance holds at most AGENT_BUDGET (48 MiB) of
// agent data: SCM agents filled to their node caps are refused once the
// table is full, a refused call changes nothing, and the Wasm memory stays
// below 96 MiB. A closed agent frees its share.
{
    const { instance } = await WebAssembly.instantiate(wasm);
    const w = instance.exports;
    const put = s => {
        const b = new TextEncoder().encode(s);
        const o = w.input_buffer(b.length) >>> 0;
        new Uint8Array(w.memory.buffer, o, b.length).set(b);
    };
    const text = n => new TextDecoder().decode(new Uint8Array(w.memory.buffer, w.syn_bytes() >>> 0, n));
    const full = JSON.stringify(Array.from({ length: 32768 }, (_, i) => [i % 181, Math.floor(i / 181), 0.5 + i]));
    const one = JSON.stringify([[0, 0, 1]]);
    const ids = [];
    let refused = -1;
    for (let a = 0; a < 256 && refused < 0; a++) {
        const id = w.syn_agent_open(1);
        assert.ok(id >= 0);
        ids.push(id);
        for (const op of [9, 4]) {
            put(full);
            if (w.syn_agent_call(id, op) < 0) { refused = op; break; }
        }
        if (refused < 0) {
            put("null");
            if (w.syn_agent_call(id, 2) < 0) refused = 2;
        }
    }
    // A full agent holds 3 x 32768 nodes of 32 bytes (3 MiB): 16 fill the 48
    // MiB exactly, the largest accepted table, and the 17th is refused.
    assert.equal(refused, 9);
    assert.equal(ids.length, 17);
    const last = ids[ids.length - 1];
    put("null");
    const before = text(w.syn_agent_call(last, 11)) + text(w.syn_agent_call(last, 10));
    put(full);
    assert.equal(w.syn_agent_call(last, refused === 2 ? 4 : refused), -1);
    put("null");
    assert.equal(text(w.syn_agent_call(last, 11)) + text(w.syn_agent_call(last, 10)), before);
    // One node above the budget is refused too; after closing a full agent
    // the node and then a full terrain fit again.
    const small = w.syn_agent_open(1);
    put(one);
    assert.equal(w.syn_agent_call(small, 9), -1);
    put("null");
    assert.ok(w.syn_agent_call(ids[0], 13) >= 0);
    put(one);
    assert.ok(w.syn_agent_call(small, 9) >= 0);
    put(full);
    assert.ok(w.syn_agent_call(small, 9) >= 0);
    assert.ok(w.memory.buffer.byteLength < 96 * 2 ** 20, `${w.memory.buffer.byteLength} bytes`);
    console.log(`agent table: ${ids.length - 1} full SCM agents, memory ${(w.memory.buffer.byteLength / 2 ** 20).toFixed(1)} MiB`);
}
console.log("synchrono_agents.mjs: ok");
