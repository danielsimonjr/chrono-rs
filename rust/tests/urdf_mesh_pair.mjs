// Run from the repository root after building the release Wasm module.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { parseUrdf } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const near = (a, b) => assert.ok(Math.abs(a - b) < 1e-10, a + " != " + b);
const inertia = `<inertial><mass value="1"/>
    <inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/></inertial>`;
const sheet = "v -1 -1 0\nv 1 -1 0\nv 0 1 0\nf 1 2 3";
const tip = "v 0 0 0\nv -0.25 0.25 0.5\nv 0.25 0.25 0.5\nf 1 2 3";
const assets = new Map([["sheet.obj", sheet], ["tip.obj", tip]]);
function slider(name, z, geometry) {
    return `<link name="${name}">${inertia}<collision><geometry>${geometry}</geometry></collision></link>
        <joint name="${name}" type="prismatic"><parent link="rail"/><child link="${name}"/>
        <origin xyz="0 0 ${z}"/><axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="0"/></joint>`;
}
const gap = 3 / 32;
const pair = [["plate", "probe"]];
const xml = `<robot name="press"><link name="rail">${inertia}</link>
    ${slider("plate", 0, '<mesh filename="sheet.obj"/>')}
    ${slider("probe", gap, '<mesh filename="tip.obj"/>')}</robot>`;
const loads = model => model.forward().selfLoads({ selfContact: { pairs: pair, stiffness: 800 } });
const options = (plate, probe) => ({ meshSweepRadii: new Map([["plate", plate], ["probe", probe]]) });

// Bare triangles are disjoint. The single low vertex of the tip enters the
// swept band, with an upward normal in the local coordinates of the rail.
for (const [a, b] of [[0, 1 / 8], [1 / 8, 0], [1 / 32, 3 / 32]]) {
    const settings = options(a, b);
    const robot = await parseUrdf(module, xml, assets, settings);
    settings.meshSweepRadii.clear();
    assert.equal(robot.links.get("probe").collisions[0].sweepRadius, b);
    assert.equal(robot.links.get("plate").collisions[0].sweepRadius, a);
    assert.deepEqual(robot.selfPairs(), []);
    assert.deepEqual(robot.selfPairs({ meshes: true }), pair);
    const root = { position: [2, 3, 1], rotation: [0.5, 0.5, 0.5, 0.5] };
    const pose = robot.forward(new Map(), root);
    const velocity = new Map([["plate", 0.25], ["probe", -0.25]]);
    for (const pairs of [pair, [["probe", "plate"]]]) {
        const selfContact = { pairs, stiffness: 800, damping: 20 };
        const params = { selfContact, velocity, gravity: [0, 0, 0] };
        const f = pose.selfLoads(params);
        assert.equal(f.contacts, 1);
        near(f.maxDepth, 1 / 32);
        // 25 N from penetration, 10 N from damping at 0.5 m/s approach.
        near(f.effort.get("plate"), -35);
        near(f.effort.get("probe"), 35);
        const free = pose.stepFloating(0.001, params);
        near(Math.hypot(...free.linear, ...free.angular), 0);
        for (const state of [free, pose.step(0.001, params)]) {
            near(state.velocity.get("plate"), 0.215);
            near(state.velocity.get("probe"), -0.215);
            near(state.position.get("plate"), 0.000215);
            near(state.position.get("probe"), -0.000215);
        }
        for (const dz of [1 / 32, 0.2]) {
            const clear = robot.forward(new Map([["probe", dz]]));
            assert.equal(clear.selfLoads(params).contacts, 0);
        }
    }
}

// Explicitly selecting two unswept links remains an error. Missing surfaces
// cannot be selected, and reversing the target winding exposes its back.
for (const settings of [{}, options(0, 0)]) {
    const robot = await parseUrdf(module, xml, assets, settings);
    assert.deepEqual(robot.selfPairs({ meshes: true }), []);
    assert.throws(() => loads(robot), RangeError);
}
const missing = await parseUrdf(module, xml, new Map([["sheet.obj", sheet]]), options(1 / 8, 0));
assert.deepEqual(missing.selfPairs({ meshes: true }), []);
assert.throws(() => loads(missing), RangeError);
const reversed = xml.replace('filename="sheet.obj"', 'filename="sheet.obj" scale="-1 1 1"');
assert.equal(loads(await parseUrdf(module, reversed, assets, options(1 / 8, 0))).contacts, 0);

// Two instances share the same OBJ. Only the configured link gains a sweep,
// which changes sphere contact while ground sampling stays on the bare mesh.
{
    const extra = slider("copy", 0.5, '<mesh filename="sheet.obj"/>') +
        slider("sphere", gap, '<sphere radius="0.05"/>');
    const robot = await parseUrdf(module, xml.replace("</robot>", extra + "</robot>"), assets,
        { meshSweepRadii: new Map([["plate", 1 / 8]]) });
    assert.equal(robot.links.get("copy").collisions[0].sweepRadius, 0);
    assert.deepEqual(robot.selfPairs({ meshes: true }), [
        ["plate", "probe"], ["plate", "copy"], ["plate", "sphere"],
        ["probe", "sphere"], ["copy", "sphere"],
    ]);
    const pose = robot.forward();
    const selfContact = { pairs: [["plate", "sphere"]], stiffness: 800 };
    assert.equal(pose.selfLoads({ selfContact }).contacts, 1);
    assert.equal(pose.groundLoads({ ground: { stiffness: 800 } }).contacts, 0);
}

for (const settings of [null, [], { sweepRadius: 1 }, { meshSweepRadii: {} }, { meshSweepRadii: null },
    { meshSweepRadii: new Map([[Symbol(), 1]]) },
    { meshSweepRadii: new Map([["unknown", 1]]) }, { meshSweepRadii: new Map([["rail", 1]]) },
    ...[-0.1, NaN, Infinity, "0.5", null].map(radius => options(0, radius))]) {
    await assert.rejects(parseUrdf(module, xml, assets, settings), RangeError);
}

// Each jaw of the supplied robot reuses the same two DAE assets. Fixed
// joints on each side exclude local finger-tip pairs, leaving four pairs
// across the jaws. Their efforts must be independent of query order.
{
    const read = name => readFile(new URL("../../data/robot/r2d2/" + name, import.meta.url), "utf8");
    const files = new Map();
    for (const key of ["meshes/l_finger.dae", "meshes/l_finger_tip.dae"]) files.set(key, await read(key));
    const names = ["left_gripper", "left_tip", "right_gripper", "right_tip"];
    const robot = await parseUrdf(module, await read("r2d2.urdf"), files, {
        meshSweepRadii: new Map(names.map(name => [name, 0.001])),
    });
    const pairs = robot.selfPairs({ meshes: true }).filter(p => p.every(name => names.includes(name)));
    assert.equal(pairs.length, 4);
    for (const angle of [0, 0.1, 0.5]) {
        const pose = robot.forward(new Map([["left_gripper_joint", angle], ["right_gripper_joint", angle]]));
        const run = pairs => pose.selfLoads({ selfContact: { pairs, stiffness: 10000 } });
        const a = run(pairs), b = run(pairs.map(([x, y]) => [y, x]));
        assert.ok(a.contacts > 0 && a.maxDepth > 0 && a.maxDepth <= 0.002);
        assert.equal(a.contacts, b.contacts);
        near(a.maxDepth, b.maxDepth);
        for (const [joint, effort] of a.effort) near(effort, b.effort.get(joint));
    }
}
