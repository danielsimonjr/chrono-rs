// The compiled row and its limits always run. Optional controls change only
// the plane row, or the explicitly named wrapper timing settings.
import assert from "node:assert/strict";

export const paired = process.env.CHRONO_PITMAN_PAIRS === "1";
export const planeRows = paired ? [true, false] : [true];

export function measurements(label, compiled) {
    const worst = [];
    return {
        sample(step, got, expected) {
            if (!paired) return;
            got.forEach((x, k) => {
                const error = Math.abs(x - expected[k]);
                assert.ok(Number.isFinite(error));
                if (!worst[k] || error > worst[k][0]) worst[k] = [error, step];
            });
        },
        print() {
            if (paired) console.log(`pitman ${label} compiled=${compiled}`,
                worst.map(([error, step]) => `${error.toExponential(6)}(${step})`).join(" "));
        },
    };
}
