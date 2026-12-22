// Support of the Wasm replays of the ANCF elements: fixture reading and a comparison that judges each
// record as a whole, max|a - b| <= tolerance * max(1, max|expected|, scale). The counters of a replay
// are kept in `stats`.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";

export const stats = { compared: 0, worst: 0 };

export async function rows(url) {
    const text = await readFile(url, "utf8");
    return text.trim().split("\n").map(line => line.split(",").map(Number));
}

export function check(label, actual, expected, scale, tolerance) {
    actual = Array.from(actual);
    assert.equal(actual.length, expected.length, `${label} length`);
    const reach = expected.reduce((m, v) => Math.max(m, Math.abs(v)), Math.max(1, scale));
    const error = actual.reduce((m, a, i) => Math.max(m, Math.abs(a - expected[i])), 0) / reach;
    stats.compared += expected.length;
    stats.worst = Math.max(stats.worst, error);
    assert.ok(error <= tolerance, `${label}: relative error ${error}`);
}

export const maxAbs = (scale, values) => values.reduce((m, v) => Math.max(m, Math.abs(v)), scale);

// The material of a layer record: kind 0 isotropic, 1 orthotropic.
export const spec = (kind, rho, e, nu, g) =>
    kind === 0 ? { type: "isotropic", density: rho, young: e[0], poisson: nu[0] } : { type: "orthotropic", density: rho, e, nu, g };

export const probe = n => Array.from({ length: n }, (_, i) => Math.sin(0.7 * i + 0.3) + 0.2 * Math.cos(1.3 * i));

export const matVec = (m, w) => w.map((_, i) => w.reduce((s, x, j) => s + m[i * w.length + j] * x, 0));
