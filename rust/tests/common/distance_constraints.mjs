import assert from "node:assert/strict";

export function setup(sys, model) {
    sys.reset();
    for (let i = 0; i < 3; ++i) {
        sys.addBody({ mass: 1.25 + i, fixed: i === 1, inertia: [.75 + i, 1.5 + i, 2.25 + i] });
    }
    const modes = ["rod", "max", "min"];
    sys.addDistanceAt(0, 1, [.25, -.125, .375], [.75, .25, 0], 1.5, modes[model]);
    sys.addDistanceAt(0, 2, [-.5, .25, .125], [.125, .5, .25], 2.125, modes[(3 - model) % 3]);
    sys.addDistance(2, 1, 2.25);
}

export function near(actual, expected, tol = 2e-14) {
    assert.equal(actual.length, expected.length);
    let peak = 0;
    actual.forEach((v, i) => {
        peak = Math.max(peak, Math.abs(v - expected[i]));
        assert.ok(Math.abs(v - expected[i]) < tol, v + " vs " + expected[i]);
    });
    return peak;
}
