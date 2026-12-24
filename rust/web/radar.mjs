// A forward radar tracks an oncoming box, a receding sphere and a static wall.
// The off-axis wall return illustrates the difference between Doppler velocity
// and the motion of a beam's intersection along an extended surface.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const scene = await createSystem(bytes, [0, 0, 0]);
const mount = scene.addBody({ position: [-1, 0, 0], box: [2.4, 1, 1] });
const box = scene.addBody({ position: [14, 0, 0], box: [2, 2, 2] });
const angle = Math.PI / 6, c = Math.cos(angle), s = Math.sin(angle);
const sphere = scene.addBody({ position: [10 * c, 10 * s, 0], radius: 1 });
const wall = scene.addBody({ position: [30.5, 0, 0], box: [1, 50, 5], fixed: true });
scene.setVelocity(mount, [3, 0, 0]);
scene.setVelocity(box, [-1, 0, 0]);
scene.setVelocity(sphere, [3 + 2 * c, 2 * s, 0]);

// Five pixel centres at -60, -30, 0, 30, 60 degrees. The sensor is one
// metre forward of the mounting body's centre, initially at the origin.
const backscatter = [1, 0.8, 0.4, 0.6];
const radar = { mount, position: [1, 0, 0], width: 5, fov: 5 * angle, far: 40, backscatter };
function near(actual, expected) {
    assert.ok(Math.abs(actual - expected) < 1e-10, `expected ${expected}, got ${actual}`);
}

const dt = 0.05;
console.log("time_s,body,azimuth_rad,range_m,vx_m_s,vy_m_s,radial_speed_m_s,rcs");
for (let i = 0; i <= 20; i++) {
    const time = i * dt;
    const scan = scene.radar(radar);
    assert.equal(scan.hit(0), null);
    assert.equal(scan.hit(4), null);

    // The centre ray sees the box first. Clip beyond its rear face to
    // reveal the wall, then put the far plane exactly on the box at t=0.
    const behind = scene.radar({ ...radar, near: 16 }).hit(2);
    assert.equal(behind.body, wall);
    near(behind.range, 30 - 3 * time);
    if (i === 0) assert.equal(scene.radar({ ...radar, far: 13 }).hit(2), null);

    const expected = [
        [wall, (30 - 3 * time) / c, -3, 0, -3 * c, c],
        [box, 13 - 4 * time, -4, 0, -4, 1],
        [sphere, 9 + 2 * time, 2 * c, 2 * s, 2, 1],
    ];
    for (const [j, [body, range, vx, vy, speed, incidence]] of expected.entries()) {
        const hit = scan.hit(j + 1);
        assert.equal(hit.body, body);
        near(hit.azimuth, (j - 1) * angle);
        near(hit.elevation, 0);
        near(hit.range, range);
        near(hit.velocity[0], vx);
        near(hit.velocity[1], vy);
        near(hit.velocity[2], 0);
        near(hit.radialSpeed, speed);
        near(hit.rcs, backscatter[body] * incidence);
        console.log([time, body, hit.azimuth, hit.range, hit.velocity[0], hit.velocity[1],
            hit.radialSpeed, hit.rcs].join(","));
    }
    if (i < 20) scene.step(dt);
}
