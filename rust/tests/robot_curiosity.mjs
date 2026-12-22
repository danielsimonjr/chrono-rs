import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createCuriosity } from "../web/chrono.mjs";

// Replays robot-curiosity.csv through Wasm: parts, links of both drive variants and the driver Update calls.
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("robot-curiosity.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(line => line.split(",").map(Number));
const select = (kind, variant) => rows.filter(r => r[0] === kind && r[1] === variant);
const mesh = name => readFile(new URL(`../../data/robot/curiosity/col/${name}.obj`, import.meta.url), "utf8");
const names = ["curiosity_F_L_arm", "curiosity_F_R_arm", "curiosity_B_L_arm", "curiosity_B_R_arm", "curiosity_balancer", "curiosity_bar_L", "curiosity_bar_R"];
const [rockerLeft, rockerRight, bogieLeft, bogieRight, balancer, barLeft, barRight] = await Promise.all(names.map(mesh));
const meshes = { rockerLeft, rockerRight, bogieLeft, bogieRight, balancer, barLeft, barRight };
const turn = (axis, angle) => [Math.cos(angle / 2), ...axis.map(a => a * Math.sin(angle / 2))];
const mul = (a, b) => [a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3], a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1], a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]];
const pose = { position: [0.25, -0.5, 0.75], rotation: mul(turn([0, 0, 1], 0.75), turn([1, 0, 0], 0.125)) };
const sign = (q, ref) => q.reduce((d, v, i) => d + v * ref[i], 0) < 0 ? q.map(v => -v) : q;
// Mass properties from the mesh sums and frame products: closed-form arithmetic.
const TOLERANCE = 1e-11;
let worst = 0, samples = 0;
const near = (name, a, b) => {
    assert.equal(a.length, b.length, name);
    a.forEach((v, i) => {
        worst = Math.max(worst, Math.abs(v - b[i]));
        assert.ok(Math.abs(v - b[i]) < TOLERANCE, `${name} field ${i}: ${v} vs ${b[i]}`);
    });
};
const KINDS = ["revolute", "universal", "speedMotor", "angleMotor", "spring"];
const checkLinks = (robot, variant) => {
    const links = robot.links(), expected = select(1, variant);
    assert.equal(links.length, expected.length);
    for (const v of expected) {
        const l = links[v[2]];
        assert.deepEqual([l.kind, l.first, l.second], [KINDS[v[3]], v[4], v[5]]);
        if (l.kind === "spring") {
            const length = Math.hypot(...l.end.map((e, i) => e - l.position[i]));
            near(`spring ${v[2]}`, [...l.position, ...l.end, length], v.slice(6, 13));
        } else {
            near(`link ${v[2]}`, l.position, v.slice(6, 9));
            near(`link rotation ${v[2]}`, sign(l.rotation, v.slice(9, 13)), v.slice(9, 13));
        }
        samples++;
    }
};
// Drive motor functions, steering motors, then the shaft loads.
const values = c => [...c.drive.flat(), ...c.steer, ...c.shaftLoad];
const checkParts = (robot, variant) => {
    const parts = robot.parts();
    for (const v of select(0, variant)) {
        const p = parts[v[2]];
        near(`part ${v[2]}`, [p.mass, ...p.position, ...p.com, ...p.inertia], [...v.slice(3, 7), ...v.slice(11, 20)]);
        near(`part rotation ${v[2]}`, sign(p.rotation, v.slice(7, 11)), v.slice(7, 11));
        samples++;
    }
    return parts.length;
};

let robot = await createCuriosity(module, meshes, { ...pose, drive: "speed", ramp: 0.5, speed: Math.PI });
assert.equal(checkParts(robot, 0), select(0, 0).length);
checkLinks(robot, 0);
let calls = select(2, 0);
const call = n => {
    near(`call 0 ${n}`, values(robot.update(calls[n][3])), calls[n].slice(4));
    samples++;
};
call(0); call(1);
robot.setSteering(0.25);
call(2); call(3);
robot.setSteering(2); robot.setSteering(-0.75, 1);
assert.throws(() => robot.setSteering(0.5, 2));
call(4);
robot.setSteering(-85 * Math.PI / 180, 0);
call(5); call(6); call(7);

const scarecrow = await createCuriosity(module, meshes, { ...pose, chassis: "scarecrow", drive: "speed", ramp: 0, speed: -2 });
checkParts(scarecrow, 2);
select(2, 2).forEach((v, n) => {
    near(`call 2 ${n}`, values(scarecrow.update(v[3])), v.slice(4));
    samples++;
});

robot = await createCuriosity(module, meshes, { ...pose, drive: "dcMotor" });
robot.setStallTorque(450, 1);
robot.setNoLoadSpeed(2, 4);
checkLinks(robot, 1);
const speeds = [[0, 0, 0, 0, 0, 0], [-1, -2, -1.5, -0.5, -1.5, -4], [-4, -Math.PI, -2.5, 1, -2.5, 0.25],
    [0.5, -3.5, -2, -Math.PI, -2, -3], [-Math.PI / 2, -0.25, -1.75, 2, -1.75, -1]];
calls = select(2, 1);
assert.equal(calls.length, speeds.length);
calls.forEach((v, n) => {
    robot.setSteering(0.125 * n - 0.25);
    near(`call 1 ${n}`, values(robot.update(v[3], speeds[n])), v.slice(4));
    samples++;
});
assert.equal(samples, rows.length);
console.log(`robot-curiosity: ${samples} samples, largest error ${worst}`);

// Rejections leave the rover unchanged.
assert.throws(() => robot.setNoLoadSpeed(0, 1));
assert.throws(() => robot.setSteering(NaN));
assert.throws(() => robot.setDriveSpeed(1, 0));
assert.throws(() => robot.update(NaN));
assert.throws(() => robot.update(0, [0, 0, 0]));
assert.throws(() => robot.setLifting(0.1));
await assert.rejects(createCuriosity(module, { ...meshes, balancer: "not a mesh" }, pose));
await assert.rejects(createCuriosity(module, meshes, { ...pose, ramp: -1 }));
// The mesh text of one rover is at most 4 MiB; seven copies of a 0.75 MiB mesh exceed it.
const tetrahedra = Array.from({ length: 6000 }, (_, i) => {
    const o = 4 * i;
    return `v ${i} 0 0\nv ${i + 1} 0 0\nv ${i} 1 0\nv ${i} 0 1\nf ${o + 1} ${o + 3} ${o + 2}\nf ${o + 1} ${o + 2} ${o + 4}\nf ${o + 1} ${o + 4} ${o + 3}\nf ${o + 2} ${o + 3} ${o + 4}\n`;
}).join("");
assert.ok(7 * tetrahedra.length > 4 * 1024 * 1024 && tetrahedra.length < 4 * 1024 * 1024);
await assert.rejects(createCuriosity(module, Object.fromEntries(Object.keys(meshes).map(k => [k, tetrahedra])), pose));
await assert.rejects(createCuriosity(module, meshes, { ...pose, chassis: "rover" }));
const direct = await createCuriosity(module, meshes, { drive: "direct" });
direct.setDriveSpeed(2, 5);
direct.setSteering(0.5, 4);
const command = direct.update(0.5);
assert.deepEqual(command.drive.map(d => d[0]), [0, 0, 0, 0, 0, 2]);
assert.deepEqual(command.steer, [0, 0, 0.5, 0]);
