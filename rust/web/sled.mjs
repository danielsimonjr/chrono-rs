// Lower RoboSimian onto its sled with all four limbs raised. Compare the
// collision mesh against a second model with only primitive colliders.
import { readFile } from "node:fs/promises";
import { parseUrdf } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const text = await readFile(process.argv[3] ?? new URL("rs.urdf", import.meta.url), "utf8");
const stl = await readFile(process.argv[4] ?? new URL("robosim_sled_coll.stl", import.meta.url));
const filename = "./stl/robosim_sled_coll.stl";
const primitives = await parseUrdf(bytes, text);
const robot = await parseUrdf(bytes, text, new Map([[filename, stl]]));

// Independent reference for this binary STL. Adjacent triangles share
// corners, and the plane contact model samples each distinct vertex once.
const triangles = stl.readUInt32LE(80);
if (stl.length !== 84 + 50 * triangles) throw new Error("Expected binary sled STL");
const vertices = new Map();
for (let i = 0; i < triangles; i++) {
    for (let j = 0; j < 3; j++) {
        const offset = 84 + 50 * i + 12 + 12 * j;
        const point = [0, 4, 8].map(k => stl.readFloatLE(offset + k));
        vertices.set(point.join(","), point);
    }
}
const mesh = robot.links.get("sled").collisions.find(c => c.kind === "mesh");
if (mesh?.filename !== filename || mesh.vertexCount !== vertices.size || !mesh.scale.every(s => s === 1)) {
    throw new Error("Sled collider does not match the supplied STL");
}

// rs.urdf mounts the sled 0.21 m along the torso's local Z axis. Both
// fixed joints rotate about X, so their roll angles add.
const torso = 3.14159, roll = torso + 1.570796;
const samples = Array.from(vertices.values(), ([x, y, z]) => [
    x,
    -0.21 * Math.sin(torso) + y * Math.cos(roll) - z * Math.sin(roll),
    0.21 * Math.cos(torso) + y * Math.sin(roll) + z * Math.cos(roll),
]);
const q = new Map([1, 2, 3, 4].map(i => [`limb${i}_joint2`, 1.8]));
const ground = { height: 0, stiffness: 1000, damping: 0, friction: 0, slipSpeed: 0.1 };
let peakForce = 0, maxError = 0;
console.log("base_z_m,contacts,max_depth_m,primitive_N,mesh_N,reference_N,roll_Nm,pitch_Nm");
for (let mm = 302; mm >= 282; mm--) {
    const height = mm / 1000;
    const root = { position: [0, 0, height] };
    const baseline = primitives.forward(q, root).groundLoads({ ground });
    const load = robot.forward(q, root).groundLoads({ ground });
    let contacts = 0, depth = 0, normal = 0, mx = 0, my = 0;
    for (const [x, y, z] of samples) {
        const penetration = -height - z;
        if (penetration <= 0) continue;
        const force = ground.stiffness * penetration;
        contacts++;
        depth = Math.max(depth, penetration);
        normal += force;
        mx += y * force;
        my -= x * force;
    }
    maxError = Math.max(maxError, Math.abs(load.force[2] - normal));
    peakForce = Math.max(peakForce, load.force[2]);
    console.log([height, load.contacts, load.maxDepth, baseline.force[2], load.force[2],
        normal, load.torque[0], load.torque[1]].join(","));
    if (!(baseline.contacts === 0 && load.contacts === contacts && Math.abs(load.maxDepth - depth) < 1e-10
        && Math.hypot(load.torque[0] - mx, load.torque[1] - my) < 1e-8)) {
        throw new Error(`Unexpected sled contacts or moment at base height ${height} m`);
    }
}
console.error(JSON.stringify({ triangles, vertices: vertices.size, peakForce, maxError }));
if (!(peakForce > 0 && maxError < 1e-8)) throw new Error("Sled load disagrees with STL vertex depths");
