// Close a 1 mm gap between two 1 kg jaws. The sphere touches the shared
// diagonal of the two OBJ triangles. It should feel a single contact.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { parseUrdf } from "./chrono.mjs";

const source = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const pad = `
v 30 -30 -30
v 30 30 -30
v 30 30 30
v 30 -30 30
f 1 2 3 4`;
const xml = `<robot name="gripper">
  <link name="rail"/>
  <link name="pad">
    <inertial><mass value="1"/>
      <inertia ixx=".0006" iyy=".0006" izz=".0006" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision><geometry><mesh filename="pad.obj" scale=".001 .001 .001"/></geometry></collision>
  </link>
  <link name="ball">
    <inertial><mass value="1"/>
      <inertia ixx=".00036" iyy=".00036" izz=".00036" ixy="0" ixz="0" iyz="0"/></inertial>
    <collision><geometry><sphere radius=".03"/></geometry></collision>
  </link>
  <joint name="left" type="prismatic">
    <parent link="rail"/><child link="pad"/><origin xyz="-.03 0 0"/><axis xyz="1 0 0"/>
    <limit lower="-.01" upper=".01" effort="10" velocity="1"/>
  </joint>
  <joint name="right" type="prismatic">
    <parent link="rail"/><child link="ball"/><origin xyz=".031 0 0"/><axis xyz="1 0 0"/>
    <limit lower="-.01" upper=".01" effort="10" velocity="1"/>
  </joint>
</robot>`;
const robot = await parseUrdf(source, xml, new Map([["pad.obj", pad]]));
assert.deepEqual(robot.selfPairs(), []);
const pairs = robot.selfPairs({ meshes: true });
assert.deepEqual(pairs, [["pad", "ball"]]);
const selfContact = { pairs, stiffness: 20000, damping: 200 };
const effort = new Map([["left", 10], ["right", -10]]);
const dt = 0.00005;
let position = new Map(), velocity = new Map(), previous = Infinity;

console.log("time_s,clearance_m,left_m_s,right_m_s,left_N,right_N,contacts,reference_N,excess_J");
for (let step = 0; step <= 2000; ++step) {
    if (step) {
        ({ position, velocity } = robot.forward(position).step(dt, { velocity, effort, selfContact }));
    }
    if (step % 50) continue;
    const pose = robot.forward(position);
    const load = pose.selfLoads({ velocity, selfContact });
    const gap = pose.poses.get("ball").position[0] - pose.poses.get("pad").position[0] - 0.06;
    const vl = velocity.get("left") ?? 0, vr = velocity.get("right") ?? 0;
    const fl = load.effort.get("left"), fr = load.effort.get("right");
    assert.equal(load.contacts, Number(gap < 0));
    assert.ok(Math.abs(load.maxDepth - Math.max(0, -gap)) < 1e-12);
    assert.ok(Math.abs(fl + fr) < 1e-10 && Math.abs(vl + vr) < 1e-12);

    // After first touch at 10 ms, penetration d obeys
    // 0.5 d'' + 200 d' + 20000 d = 10, with d(0) = 0, d'(0) = 0.2.
    const t = step * dt, u = t - 0.01;
    const reference = u < 0 ? 0 : 10 + (30 - 2000 * u) * Math.exp(-200 * u);
    assert.ok(Math.abs(fr - reference) < 0.15);
    // Include the potential of both constant drives. Set zero at equilibrium.
    const energy = pose.energy({ velocity }).kinetic + 10000 * load.maxDepth ** 2 + 10 * gap + 0.0025;
    assert.ok(energy >= -1e-12 && energy <= previous + 1e-12);
    previous = energy;
    console.log([t, gap, vl, vr, fl, fr, load.contacts, reference, energy].map(x => x.toFixed(12)).join(","));
}
assert.ok(previous < 1e-12);
