// A triangular plate settles on a larger triangle. Their geometric surfaces
// remain separated while their swept layers compress at the three corners.
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createSystem } from "./chrono.mjs";

const source = await WebAssembly.compile(await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url)));
const world = await createSystem(source, [0, 0, -10]);
// The closed form is that of the linear penalty law, not the default ChSystemNSC contact.
world.setSpringDamper();
// The closed form is the compression of the swept layers, which the analytic path reports, not the Bullet default.
world.setMeshContactMode("auto");
const triangle = (vertices, sweepRadius) => ({ vertices, triangles: [[0, 1, 2]], sweepRadius });
const floor = world.addBody({ fixed: true,
    mesh: triangle([[-2, -2, 0], [2, -2, 0], [0, 2, 0]], 0.015) });
const plate = world.addBody({ mass: 3, position: [0, 0, 0.03925],
    mesh: triangle([[-0.1, -0.1, 0], [0, 0.2, 0], [0.1, -0.1, 0]], 0.025) });

const dt = 0.001;
let replay, expectedLoad = 0;
console.log("time_s,gap_m,vertical_speed_m_s,compression_m,support_N,contacts");
for (let step = 0; step <= 400; ++step) {
    if (step) world.step(dt);
    if (replay) replay.step(dt);
    if (step === 200) {
        const saved = world.checkpoint();
        if (process.argv[3]) await writeFile(process.argv[3], saved, { flag: "wx" });
        replay = await createSystem(source);
        replay.restore(saved);
    }
    const { position: [, , gap], velocity: [, , speed] } = world.state(plate);
    const compression = 0.04 - gap;
    const hits = world.contacts();
    assert.ok(gap > 0 && compression > 0);
    assert.equal(hits.length, 3);
    for (const hit of hits) assert.ok(Math.abs(hit.depth + compression) < 1e-10);
    const support = world.contactLoad(plate).force[2];
    assert.ok(Math.abs(support - expectedLoad) < 1e-8);
    assert.ok(Math.abs(world.contactLoad(floor).force[2] + support) < 1e-8);
    // Each 10 kN/m spring and 10 N·s/m damper acts at the start of the next step.
    expectedLoad = 3 * (1e4 * compression - 10 * speed);
    if (step % 10 === 0) {
        if (replay) assert.deepEqual(replay.checkpoint(), world.checkpoint());
        console.log([world.time, gap, speed, compression, support, hits.length].map(v => v.toFixed(10)).join(","));
    }
}
