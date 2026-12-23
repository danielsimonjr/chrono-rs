// Usage: node rust/tests/camera_intrinsics.mjs [path/to/chrono_rs.wasm]
// GetCameraIntrinsicMatrix of ChCameraSensor and ChPhysCameraSensor through Wasm, against camera-intrinsics.csv.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { cameraIntrinsicMatrix } from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const text = await readFile(new URL("./camera-intrinsics.csv", import.meta.url), "utf8");
// glibc tanf can be one unit of f32 away from the nearest float (camera_intrinsics.rs); with the
// rounding of the product, an entry may differ by twice the f32 epsilon.
const tolerance = 2 * 2 ** -23;
const lenses = ["pinhole", "fov", "radial"];
const radial = [0.08, -0.02, 0.004];
const close = (actual, expected, context) => actual.flat().forEach((a, i) =>
    assert.ok(Math.abs(a - expected[i]) <= tolerance * Math.abs(expected[i]), `${context} ${i}: ${a} ${expected[i]}`));
const counts = [0, 0];
for (const row of text.trim().split("\n").map(line => line.split(",").map(Number))) {
    if (row[0] === 0) {
        const [, lens, width, height, fov] = row;
        const options = { width, height, fov, lens: lenses[lens], radial };
        const { matrix } = await cameraIntrinsicMatrix(source, { ...options, compiledQuirks: true });
        close(matrix, row.slice(5), row);
        // The documented focal length is the slope of the lens at the centre.
        const tangent = Math.fround(Math.tan(Math.fround(fov / 2)));
        const focal = lens === 1 ? Math.fround(width / fov) : Math.fround(Math.fround(width / 2) / tangent);
        const expected = row.slice(5);
        expected[0] = expected[4] = focal;
        close((await cameraIntrinsicMatrix(source, options)).matrix, expected, row);
        counts[0]++;
    } else {
        const [, width, height, sensorWidth, focalLength, fov] = row;
        const result = await cameraIntrinsicMatrix(source, { width, height, sensorWidth, focalLength, compiledQuirks: true });
        assert.ok(Math.abs(result.fov - fov) <= tolerance * fov, `${row}`);
        // The tangent near 90 degrees magnifies a difference of the field of view: start from the C++ value.
        close((await cameraIntrinsicMatrix(source, { width, height, fov, compiledQuirks: true })).matrix, row.slice(6), row);
        // The documented physical focal length is the focal length over the pixel pitch.
        const { matrix } = await cameraIntrinsicMatrix(source, { width, height, sensorWidth, focalLength });
        assert.ok(Math.abs(matrix[0][0] / (focalLength * width / sensorWidth) - 1) < 1e-6, `${row}`);
        counts[1]++;
    }
}
assert.deepEqual(counts, [90, 25]);
for (const bad of [{ width: 0, height: 4 }, { width: 4, height: 2 ** 24 + 1 }, { width: 4, height: 4, fov: Math.PI },
    { width: 4, height: 4, fov: 0 }, { width: 4, height: 4, fov: NaN }, { width: 4, height: 4, lens: "fisheye" },
    { width: 4, height: 4, sensorWidth: 0, focalLength: 0.01 }, { width: 4, height: 4, sensorWidth: 0.01 },
    { width: 4, height: 4, sensorWidth: 0.01, focalLength: 0.01, fov: 1 }, { width: 4, height: 4, extra: 1 },
    { width: 4, height: 4, lens: "radial", radial: [0, 1e308, 0] }])
    await assert.rejects(cameraIntrinsicMatrix(source, bad), RangeError, JSON.stringify(bad));
console.log(`camera intrinsics: ${counts[0]} sensor and ${counts[1]} physical camera rows`);
