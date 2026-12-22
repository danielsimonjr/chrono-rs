export function setup(sys, model, gravity = [0.125, -3.5, 0.75]) {
    sys.reset(gravity);
    for (let id = 0; id < 3; ++id) {
        sys.addBody({
            mass: 1.25 + id, fixed: id === 1, position: [1.25 * id, .125, -.75],
            inertia: [.75 + id, 1.5 + id, 2.25 + id],
        });
        sys.setUseGyroTorque(id, Boolean(model & 1));
    }
    if (model & 1) sys.setSpeedLimits(2, { linear: 1.25, angular: .75 });
    if (model & 2) sys.addSpringAt(0, 2, [.25, .125, 0], [0, -.125, .25], 1.375, 12, 2);
}
