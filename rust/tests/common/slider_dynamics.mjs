export const methods = ["EULER_EXPLICIT_I", "EULER_EXPLICIT_II", "EULER_SEMI_IMPLICIT", "RUNGE_KUTTA",
    "HEUN", "LEAPFROG", "EULER_IMPLICIT", "EULER_IMPLICIT_LINEARIZED", "EULER_IMPLICIT_PROJECTED",
    "TRAPEZOIDAL", "TRAPEZOIDAL_LINEARIZED", "NEWMARK", "HEUN", "RUNGE_KUTTA"];

export function methodSettings(id) {
    const settings = id >= 6 && id <= 11 ? {
        maxIterations: 8, relativeTolerance: 1e-5, stateTolerance: 1e-8, multiplierTolerance: 2e-8,
    } : {};
    if (id === 11) Object.assign(settings, { gamma: 0.55, beta: 0.275 });
    if (id === 12) settings.penalty = { damping: 3.5 };
    if (id === 13) settings.projection = { stabilization: 0.75, maxRecoverySpeed: 0.5, solver: { maxIterations: 6 } };
    return settings;
}
