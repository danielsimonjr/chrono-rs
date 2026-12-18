// Save the pinhole camera's range image with node depth-camera.mjs > scene.pgm
// Optional labels: node depth-camera.mjs chrono_rs.wasm labels.ppm > scene.pgm
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { createSystem } from "./chrono.mjs";

const bytes = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
const scene = await createSystem(bytes, [0, 0, 0]);
scene.addBody({ fixed: true, position: [5, 0, -0.1], box: [24, 24, 0.2] });
scene.addBody({ fixed: true, position: [4, 0, 1], radius: 1 });
const box = scene.addBody({ fixed: true, position: [5.6, 2.72, 1.2], box: [1.6, 1.6, 2.4] });
const yaw = -Math.PI / 10;
scene.setOrientation(box, [Math.cos(yaw / 2), 0, 0, Math.sin(yaw / 2)]);
scene.addBody({ fixed: true, position: [5.2, -2.4, 1.5], capsule: [0.7, 1.6] });

// Odd dimensions put the centre pixel exactly on the sphere's centreline.
const width = 721, height = 481, maxDepth = 12, fov = 80 * Math.PI / 180;
const elevation = 2.35, pitch = Math.atan2(elevation - 1, 4);
const camera = {
    width, height, fov, maxDepth, position: [0, 0, elevation],
    rotation: [Math.cos(pitch / 2), 0, Math.sin(pitch / 2), 0],
};
const frame = scene.depthCamera(camera);
// One label per body in insertion order. Reserve zero for the background.
const labels = [[1, 101], [2, 102], [3, 103], [4, 104]];
const segments = scene.segmentationCamera({ ...camera, labels });
const palette = [[15, 23, 42], [148, 163, 184], [255, 176, 60], [34, 211, 190], [244, 92, 115]];
const mid = (width - 1) / 2;
const sphere = frame.depth(mid, (height - 1) / 2);
assert.ok(Math.abs(sphere - (Math.hypot(4, elevation - 1) - 1)) < 1e-10);
const bottomAngle = pitch + Math.atan((height - 1) / width * Math.tan(fov / 2));
const floor = frame.depth(mid, 0);
assert.ok(Math.abs(floor - elevation / Math.sin(bottomAngle)) < 1e-10);
assert.equal(frame.depth(mid, height - 1), maxDepth);
assert.deepEqual(segments.label(mid, 0), labels[0]);
assert.deepEqual(segments.label(mid, (height - 1) / 2), labels[1]);

// Map inverse range to grayscale for more contrast in the foreground.
// PGM starts at the top left, while the sensor starts at the bottom left.
const pixels = Buffer.alloc(width * height);
const rgb = process.argv[3] ? Buffer.alloc(3 * pixels.length) : null;
const counts = palette.map(() => 0);
for (let row = 0; row < height; row++) {
    for (let col = 0; col < width; col++) {
        const depth = frame.data[row * width + col];
        assert.ok(depth > 0 && depth <= maxDepth);
        const [category, instance] = segments.label(col, row);
        assert.equal(category === 0, depth === maxDepth);
        assert.equal(instance, category === 0 ? 0 : labels[category - 1][1]);
        counts[category]++;
        const pixel = (height - 1 - row) * width + col;
        if (rgb) rgb.set(palette[category], 3 * pixel);
        const intensity = (1 / depth - 1 / maxDepth) / (1 / elevation - 1 / maxDepth);
        pixels[pixel] = Math.round(255 * Math.min(1, intensity));
    }
}
assert.ok(counts.every(count => count > 0));
if (rgb) await writeFile(process.argv[3], Buffer.concat([Buffer.from(`P6\n${width} ${height}\n255\n`), rgb]));
console.error(`${width}x${height}, ${pixels.length - counts[0]} hits, centre ${sphere.toFixed(3)} m, bottom ${floor.toFixed(3)} m`);
process.stdout.write(Buffer.concat([Buffer.from(`P5\n${width} ${height}\n255\n`), pixels]));
