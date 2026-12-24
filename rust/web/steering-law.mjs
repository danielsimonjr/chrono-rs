// Angle of a steered joint after each step, from the law of Chrono's ChLinkMotorRotationAngle.
// The motor adds two speeds: the rate of its function, and a correction of the angle error that the recovery speed
// bounds (rad/s, on half of the angle). A Pitman or rotary arm has a ChFunctionSetpoint, whose rate is the backward
// difference of the setpoint, so the arm leads its setpoint by one increment during a ramp. An articulated chassis
// connector has a ChFunctionConst, which has no rate: set `rate` to false.
// The angle error of an arm is that of the last Update, which holds the previous setpoint; the first step updates afresh.
// `travel` is the angle in radians at input 1, with its sign.
export function steeringLaw(travel, dt, { rate = true, recovery = 0.6 } = {}) {
    let angle = 0, last = 0, started = false;
    return {
        get angle() {
            return angle;
        },
        step(input) {
            const half = (angle - travel * (rate && started ? last : input)) / 2;
            const forward = rate && started ? travel * (input - last) / dt : 0;
            const correction = Math.max(-recovery, Math.min(recovery, Math.sin(half) / dt));
            angle += dt * (forward - 2 * correction) / Math.cos(half);
            last = input;
            started = true;
        },
    };
}
