// Shared support of the SPH replays through Wasm: the CSV rows and the declared tolerance.
import assert from "node:assert/strict";

// Parse a headerless CSV of numbers.
export const rows = csv => csv.trim().split("\n").map(line => line.split(",").map(Number));

// Comparison with a tolerance relative to max(1, |reference|). `largest` is the largest relative error so far.
export function replay(tolerance) {
    let worst = 0;
    const close = (a, b, what) => {
        worst = Math.max(worst, Math.abs(a - b) / Math.max(1, Math.abs(b)));
        assert.ok(Math.abs(a - b) <= tolerance * Math.max(1, Math.abs(b)), `${what}: ${a} vs ${b}`);
    };
    const all = (a, b, what) => {
        assert.equal(a.length, b.length, what);
        a.forEach((x, i) => close(x, b[i], what));
    };
    return { close, all, largest: () => worst };
}
