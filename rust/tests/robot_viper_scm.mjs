// Replay robot-viper-scm.csv through Wasm: the Viper on SCMTerrain with the rays of Bullet (variant 0) and the reference
// rays (variant 1, and 2 on a soft soil). The bounds are those of robot_viper_scm.rs, which gives their origin.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createViper } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("robot-viper-scm.csv", import.meta.url), "utf8")).trim().split("\n").map(l => l.split(",").map(Number));
const files = { chassis: "chassis", wheel: "wheel", upperLeft: "L_up_sus", upperRight: "R_up_sus", lowerLeft: "L_bt_sus",
    lowerRight: "R_bt_sus", uprightLeft: "L_steer", uprightRight: "R_steer" };
const meshes = Object.fromEntries(await Promise.all(Object.entries(files).map(async ([key, file]) =>
    [key, await readFile(new URL(`../../data/robot/viper/col/viper_${file}.obj`, import.meta.url), "utf8")])));
const BOUNDS = [[4e-5, 2e-3, 0.24, 0.24, 4e-5], [1e-10, 1e-9, 1e-3, 1e-3, 1e-10]];
const wheels = [1, 5, 9, 13];
const about = (axis, a) => [Math.cos(a / 2), ...axis.map(x => x * Math.sin(a / 2))];
const [w, x] = about([1, 0, 0], 0.004), [c, , y] = about([0, 1, 0], 0.003);
const soil = {
    origin: [-1.5, -1.5, 0], columns: 151, rows: 151, spacing: 0.02,
    soil: { kPhi: 2e6, kC: 0, n: 1.1, cohesion: 0, frictionDegrees: 30, janosi: 0.01, elastic: 2e8, damping: 3e4 },
    referenceFrame: { position: [0.01, 0, 0.244], rotation: about([0, 0, 1], 0.25) },
    bulldozing: { erosionAngleDegrees: 55, flowFactor: 1, iterations: 5, propagations: 6 },
    activeDomains: wheels.map(body => ({ body, dimensions: [0.6, 0.4, 0.6] })), compiledQuirks: true,
};
const create = async (speed = 2) => {
    const robot = await createViper(module, meshes, { position: [0, 0, 0.5], rotation: [w * c, x * c, w * y, x * y], drive: "speed", speed });
    robot.setCompiledQuirks(true);
    robot.useSmoothContacts();
    return robot;
};

const soft = { ...soil, soil: { ...soil.soil, kPhi: 2e5, kC: 3e5, elastic: 3e6, damping: 1e3 },
    bulldozing: { erosionAngleDegrees: 10, flowFactor: 1, iterations: 3, propagations: 0 } };

for (const [variant, rays, ground] of [[0, "bullet", soil], [1, "reference", soil], [2, "reference", soft]]) {
    const robot = await create(variant === 2 ? 12 : 2);
    assert.deepEqual([robot.soil(), robot.soilLoad(1)], [null, null]);
    robot.setSoil({ ...ground, rays });
    const worst = [0, 0, 0, 0, 0];
    const near = (group, actual, expected) => actual.forEach((a, i) => {
        worst[group] = Math.max(worst[group], Math.abs(a - expected[i]));
        assert.ok(Math.abs(a - expected[i]) <= BOUNDS[Math.min(variant, 1)][group], `${rays} group ${group}: ${a} vs ${expected[i]}`);
    });
    const states = rows.filter(v => v[0] === 0 && v[1] === variant), counts = rows.filter(v => v[0] === 1 && v[1] === variant);
    assert.equal(states.length, variant === 2 ? 60 : 40);
    states.forEach((v, step) => {
        if (step === 10) robot.setSteering(0.25);
        robot.step(1e-3);
        const m = robot.partMotion(0), sign = m.rotation[0] * v[6] < 0 ? -1 : 1;
        near(0, [...m.position, ...m.rotation.map(q => q * sign)], v.slice(3, 10));
        near(1, [...m.velocity, ...m.angularVelocity], v.slice(10, 16));
        wheels.forEach((part, k) => {
            const { force, torque } = robot.soilLoad(part), at = 16 + 9 * k;
            near(1, robot.partMotion(part).angularVelocity, v.slice(at, at + 3));
            near(2, force, v.slice(at + 3, at + 6));
            near(3, torque, v.slice(at + 6, at + 9));
        });
        const s = robot.soil();
        assert.deepEqual([s.rayCasts, s.hits, s.patches, s.erosionNodes], counts[step].slice(3));
    });
    const nodes = rows.filter(v => v[0] === 2 && v[1] === variant);
    for (const v of nodes) {
        const node = robot.soilNode(v[2] + 75, v[3] + 75);
        near(4, [node.level, node.plasticSinkage], [v[4], v[6]]);
    }
    console.log(`robot-viper-scm variant ${variant}, ${rays}: ${2 * states.length + nodes.length} samples, largest errors ${worst}`);
}

// Rejections keep the rover without a soil. The default rays, heights and a soil map also give a grid.
const robot = await create();
for (const bad of [{ rays: "x" }, { columns: 0 }, { columns: 1025, rows: 1024 }, { spacing: 0 }, { heights: [0] }, { bodies: [1] },
    { activeDomains: [{ body: 1000, dimensions: [1, 1, 1] }] }, { soil: { ...soil.soil, elastic: -1 } }])
    assert.throws(() => robot.setSoil({ ...soil, ...bad }), RangeError, JSON.stringify(bad).slice(0, 80));
assert.equal(robot.soil(), null);
assert.throws(() => robot.soilNode(0, 0), RangeError);
const [columns, rowCount] = [151, 151], { compiledQuirks, ...plain } = soil;
robot.setSoil({ ...plain, heights: Array(columns * rowCount).fill(0.01), soilMap: { soils: [soil.soil], indices: Array(columns * rowCount).fill(0) } });
robot.step(1e-3);
assert.equal(robot.soilNode(0, 0).level, 0.01);
assert.ok(robot.soilLoad(1).force[2] > 0 && robot.soil().active > 0);
assert.throws(() => robot.soilNode(151, 0), RangeError);

// The largest grid, 2^17 nodes with heights and a soil map, all ray-cast. One more column is refused by the Wasm entry too.
let memory;
const instantiate = WebAssembly.instantiate;
WebAssembly.instantiate = async (...args) => {
    const result = await instantiate(...args);
    memory = (result.exports ?? result.instance.exports).memory;
    return result;
};
const large = await create();
WebAssembly.instantiate = instantiate;
const { activeDomains, ...whole } = soil;
const nodes = 512 * 256;
large.setSoil({ ...whole, origin: [-5.11, -2.55, 0], columns: 512, rows: 256, heights: new Float64Array(nodes),
    soilMap: { soils: [soil.soil], indices: Array(nodes).fill(0) } });
large.step(1e-3);
assert.equal(large.soil().rayCasts, 2 ** 17);
assert.ok(large.soil().active > 0);
assert.throws(() => large.setSoil({ ...whole, columns: 513, rows: 256 }), RangeError);
assert.equal(large.soil().rayCasts, 2 ** 17);
assert.ok(memory.buffer.byteLength <= 96 << 20, `${memory.buffer.byteLength >> 20} MiB`);
console.log(`robot_viper_scm.mjs: ok, memory of the largest grid ${memory.buffer.byteLength >> 20} MiB`);
