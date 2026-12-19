// A thin panel moves laterally across a finite LiDAR beam in front of a wall.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const scene = await createSystem(bytes, [0, 0, 0]);
const halfWidth = 0.065, speed = 0.1, dt = 0.1;
const panel = scene.addBody({ position: [5.0005, -0.14, 0], box: [0.001, 2 * halfWidth, 1] });
scene.setVelocity(panel, [0, speed, 0]);
const wall = scene.addBody({ position: [15.5, 0, 0], box: [1, 4, 4], fixed: true });
const divergence = 0.03;
function near(actual, expected) {
    assert.ok(Math.abs(actual - expected) < 1e-10, `expected ${expected}, got ${actual}`);
}

// Intersect the nine sample rays with the planes x=5 and x=15.
// Both surfaces face the sensor, so intensity equals the ray's X component.
function reference(shape, y) {
    const samples = [];
    for (let i = -1; i <= 1; i++) {
        for (let j = -1; j <= 1; j++) {
            const corner = i !== 0 && j !== 0;
            const step = divergence / 3 / (shape === "elliptical" && corner ? Math.SQRT2 : 1);
            const intensity = Math.cos(i * step) * Math.cos(j * step);
            const intercepted = Math.abs(5 * Math.tan(i * step) - y) < halfWidth;
            samples.push({ range: (intercepted ? 5 : 15) / intensity, intensity, intercepted });
        }
    }
    return samples.sort((a, b) => a.range - b.range);
}

console.log("time_s,shape,panel_y_m,panel_samples,first_m,last_m,mean_m,strongest_m,first_intensity,strongest_intensity");
for (let i = 0; i <= 28; i++) {
    const time = i * dt, y = -0.14 + speed * time;
    for (const shape of ["rectangular", "elliptical"]) {
        const capture = mode => scene.scan({ beam: {
            sampleRadius: 2, horizontal: divergence, vertical: divergence, shape, mode,
        } });
        const dual = capture("dual");
        assert.equal(dual.returnsPerBeam, 2);
        const strongest = dual.hit(0, 0, 0), first = dual.hit(0, 0, 1);
        assert.deepEqual(strongest, capture("strongest").hit(0));
        assert.deepEqual(first, capture("first").hit(0));
        const last = capture("last").hit(0), mean = capture("mean").hit(0);
        const samples = reference(shape, y);
        const count = samples.filter(s => s.intercepted).length;
        const average = f => samples.reduce((sum, s) => sum + f(s), 0) / samples.length;
        // Chrono sums intensity in a triangular window of half-width 5 cm.
        const score = hit => average(s => s.intensity * Math.max(0, 1 - Math.abs(s.range - hit.range) / 0.05));
        near(first.range, samples[0].range);
        near(first.intensity, score(first));
        near(last.range, samples.at(-1).range);
        near(last.intensity, samples.at(-1).intensity);
        near(mean.range, average(s => s.range));
        near(mean.intensity, average(s => s.intensity));
        near(strongest.intensity, Math.max(...samples.map(score)));
        near(strongest.intensity, score(strongest));
        assert.equal(first.body, count ? panel : wall);
        assert.equal(last.body, count === 9 ? panel : wall);
        assert.equal(mean.body, first.body === last.body ? first.body : null);
        assert.equal(strongest.body, count >= 5 ? panel : wall);
        for (const hit of [first, last, mean, strongest]) assert.deepEqual(hit.point, [hit.range, 0, 0]);
        console.log([time, shape, y, count, first.range, last.range, mean.range, strongest.range,
            first.intensity, strongest.intensity].join(","));
    }
    if (i < 28) scene.step(dt);
}
