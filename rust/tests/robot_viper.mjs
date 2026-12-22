import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createViper } from "../web/chrono.mjs";

// Replays robot-viper.csv through Wasm: parts, links of both drive variants and the driver Update calls.
const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const rows = (await readFile(new URL("robot-viper.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(line => line.split(",").map(Number));
const select = (kind, variant) => rows.filter(r => r[0] === kind && r[1] === variant);
const mesh = name => readFile(new URL(`../../data/robot/viper/col/${name}.obj`, import.meta.url), "utf8");
const names = ["viper_chassis", "viper_wheel", "viper_L_up_sus", "viper_R_up_sus", "viper_L_bt_sus", "viper_R_bt_sus", "viper_L_steer", "viper_R_steer"];
const [chassis, wheel, upperLeft, upperRight, lowerLeft, lowerRight, uprightLeft, uprightRight] = await Promise.all(names.map(mesh));
const meshes = { chassis, wheel, upperLeft, upperRight, lowerLeft, lowerRight, uprightLeft, uprightRight };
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
// Motor functions in link order (lift, drive, steer per wheel), then the shaft loads.
const values = c => [...[0, 1, 2, 3].flatMap(i => [c.lift[i], ...(c.drive[i] ?? []), c.steer[i]]), ...c.shaftLoad];

let robot = await createViper(module, meshes, { ...pose, drive: "speed", ramp: 0.5, speed: Math.PI });
const parts = robot.parts();
for (const v of select(0, 0)) {
    const p = parts[v[2]];
    near(`part ${v[2]}`, [p.mass, ...p.position, ...p.com, ...p.inertia], [...v.slice(3, 7), ...v.slice(11, 20)]);
    near(`part rotation ${v[2]}`, sign(p.rotation, v.slice(7, 11)), v.slice(7, 11));
    samples++;
}
assert.equal(parts.length, select(0, 0).length);
checkLinks(robot, 0);
let calls = select(2, 0);
const call = n => {
    near(`call 0 ${n}`, values(robot.update(calls[n][3])), calls[n].slice(4));
    samples++;
};
call(0); call(1);
robot.setSteering(0.25); robot.setLifting(-0.125);
call(2); call(3);
robot.setSteering(1); robot.setSteering(-0.75, 3);
call(4);
robot.setSteering(-Math.PI / 6, 0); robot.setLifting(0.375);
call(5); call(6); call(7);

robot = await createViper(module, meshes, { ...pose, drive: "dcMotor" });
robot.setStallTorque(450, 1);
robot.setNoLoadSpeed(2, 2);
checkLinks(robot, 1);
const speeds = [[0, 0, 0, 0], [-1, -2, -1.5, -0.5], [-4, -Math.PI, -2.5, 1], [0.5, -3.5, -2, -Math.PI], [-Math.PI / 2, -0.25, -1.75, 2]];
calls = select(2, 1);
assert.equal(calls.length, speeds.length);
calls.forEach((v, n) => {
    robot.setSteering(0.125 * n - 0.25);
    near(`call 1 ${n}`, values(robot.update(v[3], speeds[n])), v.slice(4));
    samples++;
});
assert.equal(samples, rows.length);
console.log(`robot-viper: ${samples} samples, largest error ${worst}`);

// Rejections leave the rover unchanged.
assert.throws(() => robot.setNoLoadSpeed(0, 1));
assert.throws(() => robot.setSteering(NaN));
assert.throws(() => robot.setDriveSpeed(1, 0));
assert.throws(() => robot.update(NaN));
assert.throws(() => robot.update(0, [0, 0, 0]));
await assert.rejects(createViper(module, { ...meshes, wheel: "not a mesh" }, pose));
await assert.rejects(createViper(module, meshes, { ...pose, ramp: -1 }));
await assert.rejects(createViper(module, meshes, { ...pose, chassis: "scarecrow" }));
// The mesh text of one rover is at most 4 MiB, which bounds the memory of the
// mass integrals; the Viper meshes take 1.6 MiB. Closed tetrahedra beyond it are rejected,
// and so are 5 MiB of faces on four vertices, the densest text per byte.
const tetrahedra = Array.from({ length: 70000 }, (_, i) => {
    const o = 4 * i;
    return `v ${i} 0 0\nv ${i + 1} 0 0\nv ${i} 1 0\nv ${i} 0 1\nf ${o + 1} ${o + 3} ${o + 2}\nf ${o + 1} ${o + 2} ${o + 4}\nf ${o + 1} ${o + 4} ${o + 3}\nf ${o + 2} ${o + 3} ${o + 4}\n`;
}).join("");
assert.ok(tetrahedra.length > 4 * 1024 * 1024);
await assert.rejects(createViper(module, { ...meshes, wheel: tetrahedra }, pose));
const faces = "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\n" + "f 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n".repeat(5 * 1024 * 1024 / 32);
await assert.rejects(createViper(module, { ...meshes, wheel: faces }, pose));
const direct = await createViper(module, meshes, { drive: "direct" });
direct.setDriveSpeed(2, 3);
assert.deepEqual(direct.update(0.5).drive.map(d => d[0]), [0, 0, 0, 2]);
