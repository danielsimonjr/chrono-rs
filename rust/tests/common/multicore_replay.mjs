// Scene parts shared by the Wasm replays of multicore-resistance,
// multicore-inertia and multicore-assembly (the native side is
// common/multicore_replay.rs): the settings of their generators, the
// Chrono quaternion helpers and the per-contact columns of the generators.
import assert from "node:assert/strict";

// The settings of the generators: gravity (0, 0, -10), APGD with 4 normal,
// 8 sliding and `spinning` spinning iterations, tolerance 0.001, alpha 0,
// recovery speed 10000, full inertia, PRIMS, envelope 0.01, 5 bins per axis.
export function settings(mode, spinning) {
    return {
        gravity: [0, 0, -10], mode, iterations: { normal: 4, sliding: 8, spinning }, tolerance: .001, alpha: 0,
        recoverySpeed: 10000, fullInertia: true, solver: "apgd", narrowphase: "prims", envelope: .01, bins: [5, 5, 5],
    };
}

// The material of the generators (single precision as SetFriction stores it).
export const material = spinning => ({ friction: Math.fround(.45), rolling: Math.fround(1 / 32), spinning: Math.fround(spinning) });

// ChQuaternion::Normalize: Scale(1 / length).
export function normalized(w, x, y, z) {
    const s = 1 / Math.sqrt(w * w + x * x + y * y + z * z);
    return [w * s, x * s, y * s, z * s];
}

// ChQuaternion::Rotate, the matrix polynomial of Chrono core.
export function rotate([w, x, y, z], [a, b, c]) {
    const m = [
        [2 * (w * w + x * x) - 1, 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 2 * (w * w + y * y) - 1, 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 2 * (w * w + z * z) - 1],
    ];
    return m.map(r => r[0] * a + r[1] * b + r[2] * c);
}

export const add = (a, b) => a.map((x, i) => x + b[i]);
const scale = (a, k) => a.map(x => x * k);
const cross = ([x, y, z], [a, b, c]) => [y * c - z * b, z * a - x * c, x * b - y * a];

// Orthogonalize of ChConstraintUtils: the tangents V and W of a normal.
function orthogonalize(u) {
    const length = v => Math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    let w = cross(u, [0, 1, 0]);
    let len = length(w);
    if (len < .0001) {
        w = cross(u, [1, 0, 0]);
        len = length(w);
    }
    w = w.map(x => x / len);
    return [cross(w, u), w];
}

// GetAngVelParent from a body state of the step.
export const omegaParent = b => rotate(b.rotation, b.angularVelocity);

// The columns of each reported contact as the generators print them: the
// higher and the lower body index shifted by `offset`, the depth, then the
// normal, the force impulse and, with `spinning`, the couple, turned from the
// lower to the higher body. The reported force and torque are the impulses
// in the Orthogonalize basis divided by the step `dt`. With `points` the
// order is lower, higher, depth, the points on the lower and higher body.
export function contactColumns(reports, dt, { offset = 0, spinning = false, points = false } = {}) {
    return reports.flatMap(c => {
        const [a, b] = c.bodies;
        const sign = a < b ? 1 : -1;
        const u = [c.plane[0], c.plane[3], c.plane[6]];
        const [v, w] = orthogonalize(u);
        const combine = g => scale(add(add(scale(u, g[0] * dt), scale(v, g[1] * dt)), scale(w, g[2] * dt)), sign);
        const ids = [Math.max(a, b) - offset, Math.min(a, b) - offset];
        const head = points
            ? [ids[1], ids[0], c.distance, ...(sign > 0 ? c.pointA : c.pointB), ...(sign > 0 ? c.pointB : c.pointA)]
            : [...ids, c.distance];
        return [...head, ...scale(u, sign), ...combine(c.force), ...(spinning ? combine(c.torque) : [0, 0, 0])];
    });
}

// Compare column by column within `tol`; returns the largest difference.
export function compare(got, expected, tol, what) {
    assert.equal(got.length, expected.length, `${what}: column count`);
    let worst = 0;
    got.forEach((x, i) => {
        const error = Math.abs(x - expected[i]);
        worst = Math.max(worst, error);
        assert.ok(error <= tol, `${what} column ${i}: ${x} vs ${expected[i]}`);
    });
    return worst;
}

export const rows = text => text.trim().split("\n").map(line => line.split(",").map(Number));
