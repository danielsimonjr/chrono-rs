// Two moving formations of reflectors, an isolated echo and a silent target.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const scene = await createSystem(bytes, [0, 0, 0]);
const mount = scene.addBody({ radius: 0.5 });
const speed = 3, radius = 0.05, degree = Math.PI / 180;
scene.setVelocity(mount, [speed, 0, 0]);
const backscatter = [1], targets = [];

// Each sphere stays centred on its beam in the translating radar frame.
// The 91 beams sample whole degrees from -45 to +45.
function reflector(angle, distance, rate, rcs, cluster) {
    const axis = [Math.cos(angle * degree), Math.sin(angle * degree), 0];
    const body = scene.addBody({ radius, position: axis.map(x => distance * x) });
    const velocity = axis.map(x => rate * x);
    scene.setVelocity(body, [speed + velocity[0], velocity[1], 0]);
    backscatter[body] = rcs;
    targets.push({ ray: angle + 45, axis, distance, rate, velocity, rcs, cluster });
}

// At 14–21 m range only adjacent beams are within 0.42 m. Requiring
// two neighbours excludes the two end points of each formation, which
// ChFilterRadarProcess drops with the isolated echo.
for (let i = -3; i <= 3; i++) reflector(-20 + i, 15, -1, 1 + 0.1 * i, Math.abs(i) < 3 ? 1 : 0);
reflector(0, 12, 0, 1, 0);
for (let i = -2; i <= 2; i++) reflector(16 + i, 20, 1, 0.5, Math.abs(i) < 2 ? 2 : 0);
reflector(30, 10, -2, 0, 0);

// The filter works in single precision.
function near(actual, expected) {
    assert.ok(Math.abs(actual - expected) <= 1e-6 * Math.max(1, Math.abs(expected)), `expected ${expected}, got ${actual}`);
}

console.log("time_s,cluster,count,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s,amplitude,invalid");
const dt = 0.05;
for (let step = 0; step <= 20; step++) {
    const time = step * dt;
    const scan = scene.radar({ mount, width: 91, fov: 91 * degree, backscatter });
    const { invalid, points, clusters } = scan.process({ epsilon: 0.42, minNeighbors: 2 });
    assert.equal(scan.hit(75).rcs, 0);
    assert.equal(points.length, 8);
    assert.equal(invalid, 5);
    assert.equal(clusters.length, 2);
    const expected = new Map();
    for (const target of targets) {
        if (!target.cluster) continue;
        // Normal incidence gives unit cosine and a return one radius short of the centre.
        const range = target.distance + time * target.rate - radius;
        expected.set(target.ray, { ...target, position: target.axis.map(x => range * x) });
    }
    assert.equal(new Set(points.map(p => p.ray)).size, expected.size);
    for (const point of points) {
        const target = expected.get(point.ray);
        assert.equal(point.cluster, target.cluster);
        for (let k = 0; k < 3; k++) near(point.position[k], target.position[k]);
    }
    for (const [i, cluster] of clusters.entries()) {
        const group = [...expected.values()].filter(t => t.cluster === i + 1);
        const sum = f => group.reduce((total, t) => total + f(t), 0);
        assert.equal(cluster.count, group.length);
        near(cluster.amplitude, sum(t => t.rcs));
        for (let k = 0; k < 3; k++) {
            near(cluster.centroid[k], sum(t => t.position[k]) / group.length);
            near(cluster.velocity[k], sum(t => t.velocity[k]) / group.length);
        }
        console.log([time, i + 1, cluster.count, ...cluster.centroid, ...cluster.velocity,
            cluster.amplitude, invalid].join(","));
    }
    if (step < 20) scene.step(dt);
}
