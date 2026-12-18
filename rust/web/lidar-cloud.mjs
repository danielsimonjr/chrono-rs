// Save the noisy sensor-frame XYZI cloud with node lidar-cloud.mjs > cloud.csv
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const scene = await createSystem(bytes, [0, 0, 0]);
const wall = scene.addBody({ fixed: true, position: [12.5, 0, 0], box: [1, 14, 6] });
const sphere = scene.addBody({ fixed: true, position: [5, 0, 0], radius: 1 });
const box = scene.addBody({ fixed: true, position: [7, 2.8, -0.3], box: [1, 2, 2.5] });
const width = 101, height = 49;
const scan = scene.scan({ width, height, fov: 1.3, minElevation: -0.32, maxElevation: 0.32 });
assert.equal(scan.hit(0, 0), null);
assert.equal(scan.hit(50, 24).body, sphere);
assert.ok(Math.abs(scan.hit(50, 24).range - 4) < 1e-12);

const threshold = 0.45;
const noise = { range: 0.02, horizontal: 0.001, vertical: 0.0005, intensity: 0.01 };
const options = { threshold, noise, seed: 12345 };
const ideal = scan.pointCloud({ threshold });
const noisy = scan.pointCloud(options);
const replay = scan.pointCloud(options);
assert.deepEqual(noisy.data, replay.data);
assert.equal(noisy.nextSeed, replay.nextSeed);
assert.notEqual(noisy.nextSeed, options.seed);
assert.equal(noisy.count, ideal.count);
assert.equal(noisy.data.length, noisy.count * 5);

const stats = Object.fromEntries(Object.keys(noise).map(key => [key, { n: 0, sum: 0, squares: 0 }]));
function record(key, value) {
    const stat = stats[key];
    stat.n++;
    stat.sum += value;
    stat.squares += value ** 2;
}

const bodies = new Set();
let index = 0, rejected = 0;
for (let source = 0; source < width * height; source++) {
    const column = source % width, row = Math.floor(source / width);
    const hit = scan.hit(column, row);
    if (!hit) continue;
    if (hit.intensity < threshold) {
        rejected++;
        continue;
    }
    const clean = ideal.point(index), point = noisy.point(index);
    assert.equal(clean.source, source);
    assert.equal(point.source, source);
    assert.equal(point.column, column);
    assert.equal(point.row, row);
    assert.equal(point.echo, 0);
    for (let k = 0; k < 3; k++) assert.ok(Math.abs(clean.position[k] - hit.point[k]) < 1e-10);
    assert.equal(clean.intensity, hit.intensity);
    bodies.add(hit.body);

    // Recover measured spherical coordinates independently from Cartesian output.
    const [x, y, z] = point.position;
    const rangeError = Math.hypot(x, y, z) - hit.range;
    record("range", rangeError);
    record("horizontal", Math.atan2(y, x) - 1.3 * (column / (width - 1) - 0.5));
    record("vertical", Math.atan2(z, Math.hypot(x, y)) - 0.64 * (row / (height - 1) - 0.5));
    record("intensity", point.intensity - hit.intensity);
    index++;
}
assert.equal(index, noisy.count);
assert.ok(rejected > 0);
assert.deepEqual(bodies, new Set([wall, sphere, box]));
console.error(`${noisy.count} points, ${rejected} below threshold, ${width * height - noisy.count - rejected} misses`);
for (const [key, { n, sum, squares }] of Object.entries(stats)) {
    const mean = sum / n, sigma = Math.sqrt(squares / n - mean ** 2);
    assert.ok(n > 100);
    assert.ok(Math.abs(mean) < 5 * noise[key] / Math.sqrt(n), key);
    assert.ok(Math.abs(sigma - noise[key]) < 5 * noise[key] / Math.sqrt(2 * n), key);
    console.error(`${key}: n=${n}, mean=${mean.toPrecision(4)}, stddev=${sigma.toPrecision(4)}`);
}
process.stdout.write(noisy.toCsv());
