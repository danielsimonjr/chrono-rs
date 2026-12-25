// Shared support of the SPH replays through Wasm: the CSV rows and the declared tolerance.
import assert from "node:assert/strict";

// Parse a headerless CSV of numbers.
export const rows = csv => csv.trim().split("\n").map(line => line.split(",").map(Number));

// The offsets and the neighbor lists: each marker, then every other marker closer than the support
// radius in index order, measured with the periodic distance.
export function neighbors(sph, markers, { h, hMultiplier, minDistance, periods }) {
    const start = [0], list = [], radius = hMultiplier * h;
    markers.forEach((a, i) => {
        list.push(i);
        markers.forEach((b, j) => {
            if (j === i) return;
            const { separation: d } = sph.distance(a.position, b.position, { periods, minDistance: minDistance * h });
            if (d[0] * d[0] + d[1] * d[1] + d[2] * d[2] < radius * radius) list.push(j);
        });
        start.push(list.length);
    });
    return { start, list };
}

// Comparison with a tolerance relative to max(1, |reference|), plus the absolute `slack` of a value. `largest` is the largest relative error so far.
export function replay(tolerance) {
    let worst = 0;
    const close = (a, b, what, slack = 0) => {
        worst = Math.max(worst, Math.abs(a - b) / Math.max(1, Math.abs(b)));
        assert.ok(Math.abs(a - b) <= tolerance * Math.max(1, Math.abs(b)) + slack, `${what}: ${a} vs ${b}`);
    };
    const all = (a, b, what) => {
        assert.equal(a.length, b.length, what);
        a.forEach((x, i) => close(x, b[i], what));
    };
    return { close, all, largest: () => worst };
}
