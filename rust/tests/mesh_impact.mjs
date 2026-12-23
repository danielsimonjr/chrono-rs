import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const world = await createSystem(await readFile(process.argv[2] ??
    "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
// This test checks the analytic contact path with the penalty law, not the Bullet default.
world.setSpringDamper();
world.setMeshContactMode("auto");
const csv = await readFile(new URL("mesh-impact.csv", import.meta.url), "utf8");
const patch = { vertices: [[-.5,-.25,.125], [.75,-.25,0], [-.5,.75,-.25], [.75,.75,.25]],
    triangles: [[0,1,2], [1,3,2]] };
const diff = (a, b) => Math.hypot(...a.map((x, i) => x-b[i]));
const peak = [0,0,0,0,0];
let hits = 0, misses = 0;
for (const row of csv.trim().split("\n")) {
    const v = row.split(",").map(Number);
    assert.equal(v.length, 75);
    const p = k => v.slice(k,k+3);
    const pose = k => ({ position: p(k), orientation: v.slice(k+3,k+7) });
    world.reset([0,0,-9.81]);
    world.setSpringDamper();
    world.setMeshContactMode("auto");
    for (const k of [2,24]) {
        const com = pose(k+2);
        const body = world.addBody({ fixed: !!v[k], position: com.position, mesh: { ...patch, sweepRadius: v[k+1] } });
        world.setOrientation(body, com.orientation);
        world.setVelocity(body, p(k+9));
        world.setAngularVelocity(body, p(k+12));
        world.setReferenceToCom(body, pose(k+15));
        world.setCollisionEnvelope(body, .25);
    }
    const saved = world.checkpoint();
    for (const [a,b,sign] of [[0,1,1], [1,0,-1]]) {
        const hit = world.meshImpact(a, b, v[1], 1e-10);
        const t = v[46];
        if (t < 0) {
            ++misses;
            assert.equal(hit, null);
            continue;
        }
        ++hits;
        const { lower, upper, faces, frames, witness: w } = hit;
        assert.ok(lower <= t+1e-13 && upper >= t-1e-13 && lower >= 0 && upper <= v[1]);
        assert.ok(upper >= lower && upper-lower <= 1e-10*v[1]);
        assert.deepEqual(faces, [v[47+a],v[47+b]]);
        peak[0] = Math.max(peak[0], Math.abs(upper-t));
        for (const [frame, id] of [[frames[0], a], [frames[1], b]]) {
            const target = pose(49+7*id);
            peak[1] = Math.max(peak[1], diff(frame.position, target.position), diff(frame.orientation, target.orientation));
        }
        peak[2] = Math.max(peak[2], diff(w.pointA, p(63+3*a)), diff(w.pointB, p(63+3*b)));
        peak[3] = Math.max(peak[3], diff(w.normal, p(69).map(x => x*sign)));
        peak[4] = Math.max(peak[4], diff(w.relativeVelocity, p(72).map(x => x*sign)));
        assert.ok(Math.abs(Math.hypot(...w.normal)-1) < 1e-12);
        assert.ok(diff(w.pointB, w.pointA.map((x, i) => x+w.depth*w.normal[i])) < 1e-12);
    }
    assert.deepEqual(world.checkpoint(), saved);
}
assert.deepEqual([hits, misses], [76,20]);
peak.forEach((x,i) => assert.ok(x < [2.5e-11,1e-9,1e-9,5e-9,1e-8][i]));

// A capped spin moves the displaced REF origin on an arc. Splitting the
// gravity-free step at upper leaves the regular contact solver in charge.
world.reset([0,0,0]);
world.setSpringDamper();
world.setMeshContactMode("auto");
const tri = vertices => ({ vertices, triangles: [[0,1,2]], sweepRadius: .0625 });
const base = world.addBody({ fixed: true, mesh: tri([[0,-4,-4],[0,4,-4],[0,0,4]]) });
const blade = world.addBody({ position: [.625,0,0], mesh: tri([[0,0,0],[-.5,0,.25],[-.5,0,-.25]]) });
world.setReferenceToCom(blade, { position: [1,0,0] });
world.setAngularVelocity(blade, [0,0,4]);
world.setSpeedLimits(blade, { angular: 1 });
world.setCollisionFilter(base, 3, 0);
assert.equal(world.meshImpact(base, blade, 4), null);
world.setCollisionFilter(base, 3, 0xffff);
world.setCollisionFilter(blade, 2, 1);
assert.equal(world.meshImpact(base, blade, 4), null);
world.setCollisionFilter(blade, 2, 1<<3);
assert.throws(() => world.meshImpact(base, blade, 4, 1e-20), { code: "SWEEP_NON_CONVERGENCE" });
const hit = world.meshImpact(base, blade, 4, 1e-10);
assert.ok(hit.lower <= Math.acos(-.5) && hit.upper >= Math.acos(-.5));
assert.ok(diff(hit.witness.pointA, [.0625, Math.sqrt(.75), 0]) < 1e-9);
assert.ok(diff(hit.witness.relativeVelocity, [-Math.sqrt(.75), -.5625,0]) < 1e-9);
world.step(hit.upper);
assert.ok(diff(world.state(blade).orientation, hit.frames[1].orientation) < 1e-12);
assert.deepEqual(world.contactReports(), []);
world.step(.0001);
const reports = world.contactReports();
assert.ok(reports.length > 0 && world.contactLoad(blade).force[0] > 0);
assert.equal(world.meshImpact(base, blade, 1).upper, 0);
assert.deepEqual(world.contactReports(), reports);
world.setFixed(blade, true);
assert.equal(world.meshImpact(base, blade, 1), null);

world.reset([0,0,0]);
world.setSpringDamper();
world.setMeshContactMode("auto");
const same = { mesh: { ...patch, sweepRadius: .0625 } };
world.addBody(same);
world.addBody(same);
world.addBody({ radius: .25 });
assert.equal(world.meshImpact(0, 1, 1).witness, null);
for (const args of [[0,0,1], [0,2,1], [0,3,1], [0,1,0], [0,1,NaN], [0,1,1,0]]) {
    assert.throws(() => world.meshImpact(...args), RangeError);
}
console.log({ hits, misses, peak });
