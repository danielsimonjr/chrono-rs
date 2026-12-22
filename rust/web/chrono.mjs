import { loadApi } from "./loads.mjs";
export { createImageFilters } from "./image.mjs";

const stateVectors = new WeakMap();
const stateLayouts = new WeakSet();

// Indices are in velocity space. Each body occupies six entries in v and
// seven in x (XYZ, WXYZ). Other entries are ordinary additive coordinates.
export async function createStateLayout(source, { velocitySize, bodyOffsets = [] }) {
    const max = 1 << 20;
    const size = (n, limit) => Number.isInteger(n) && n >= 0 && n <= limit;
    const valid = (v, limit) => (Array.isArray(v) || (ArrayBuffer.isView(v) && !(v instanceof DataView)))
        && size(v.length, limit);
    check(size(velocitySize, max) && valid(bodyOffsets, Math.floor(velocitySize / 6)));
    const offsets = Array.from(bodyOffsets);
    const wasm = await instantiate(source);
    const maxValues = 2 * max + Math.floor(max / 6);
    function evaluate(op, a = [], b = [], factor = 1) {
        check(valid(a, maxValues) && valid(b, maxValues) && Number.isFinite(factor));
        writeVectors(wasm, wasm.mesh_values, offsets, a, b);
        const count = wasm.state_vector(op, velocitySize, offsets.length, a.length, factor);
        check(count > 0);
        return count === 1 ? new Float64Array() : geometryResult(wasm, count - 1);
    }
    const positionSize = evaluate(0)[0];
    function copy(input) {
        if (typeof input === "number") {
            check(size(input, maxValues));
            return new Float64Array(input);
        }
        check(valid(input, maxValues));
        const values = Array.from(input);
        check(values.every(Number.isFinite));
        return new Float64Array(values);
    }
    function make(input, delta, owner) {
        let data = copy(input);
        const result = values => make(values, delta, owner);
        const step = (other, minus) => {
            check(stateLayouts.has(owner));
            const info = stateVectors.get(other);
            check(info?.delta === true);
            return minus ? owner.decrement(data, info.values()) : owner.increment(data, info.values());
        };
        const api = Object.freeze({
            get values() { return data.slice(); },
            get integrable() { return owner; },
            clone: () => result(data),
            assign(values) {
                check(typeof values !== "number");
                data = copy(values);
            },
            setZero(length, layout = owner) {
                check(size(length, maxValues) && stateLayouts.has(layout));
                data = copy(length);
                owner = layout;
            },
            plusVector: rhs => result(evaluate(5, data, rhs)),
            minusVector: rhs => result(evaluate(6, data, rhs)),
            scaled: factor => result(evaluate(7, data, [], factor ?? NaN)),
            negated: () => result(evaluate(8, data)),
            ...(delta ? {
                scaleAssign(factor) { data = evaluate(7, data, [], factor ?? NaN); },
                plusState(state) {
                    check(stateVectors.get(state)?.delta === false);
                    return state.increment(api);
                },
                // ChIntegrable treats delta - state as state advanced by -delta.
                minusState(state) {
                    check(stateVectors.get(state)?.delta === false);
                    return state.decrement(api);
                },
            } : {
                increment: d => result(step(d, false)),
                decrement: d => result(step(d, true)),
                incrementAssign(d) { data = step(d, false); },
                decrementAssign(d) { data = step(d, true); },
            }),
        });
        stateVectors.set(api, { delta, values: () => data });
        return api;
    }
    const layout = Object.freeze({
        positionSize, velocitySize,
        state: (values = 1) => make(values, false, layout),
        delta: (values = 1) => make(values, true, layout),
        setup: () => ({
            x: layout.state(positionSize), v: layout.delta(velocitySize), a: layout.delta(velocitySize),
        }),
        setupPacked: () => ({
            y: layout.state(positionSize + velocitySize), dy: layout.delta(2 * velocitySize),
        }),
        pack: (x, v) => evaluate(1, x, v),
        split(y) {
            const data = evaluate(9, y);
            return { x: data.slice(0, positionSize), v: data.slice(positionSize) };
        },
        increment: (state, delta) => evaluate(2, state, delta),
        decrement: (state, delta) => evaluate(3, state, delta),
        getIncrement: (next, state) => evaluate(4, next, state),
    });
    stateLayouts.add(layout);
    return layout;
}

// Swinging pendulum on a spring-loaded slider, with two position constraints.
export async function createSliderPendulum(source, {
    cartMass = 1, pendulumMass = 1, inertia = 1, arm = 0.5, stiffness = 10, gravity = 10,
    cartX = 0, angle = 0, alpha = -0.2,
} = {}) {
    const wasm = await instantiate(source);
    const input = [cartMass, pendulumMass, inertia, arm, stiffness, gravity, cartX, angle, alpha];
    check(input.every(Number.isFinite) && wasm.slider_hht_init(...input));
    function decode(data) {
        return {
            time: data[0], energy: data[1], drift: data[2],
            position: data.slice(3, 7), velocity: data.slice(7, 11),
            acceleration: data.slice(11, 15), multipliers: data.slice(15),
        };
    }
    const state = () => decode(geometryResult(wasm, wasm.slider_hht_state()));
    return {
        state,
        step(dt) {
            check(Number.isFinite(dt) && wasm.slider_hht_step(dt));
            return state();
        },
        ...implicitControl(wasm, wasm.slider_hht_convergence),
        ...sliderControl(wasm, "slider_hht_controlled", decode, 17, stiffness),
    };
}

// Adaptive full guide and revolute multiplier basis for the planar slider.
// Position, velocity and acceleration have six components per body, cart
// then bob. The first five multipliers are the guide reactions. The next
// five use the revolute frame fixed to the pendulum. The anchor's prescribed
// horizontal position is amplitude * (1 - cos(angularFrequency * time)).
// EVERY_STEP reuses the predictor matrix within one attempted substep.
// EVERY_ITERATION reloads it on every correction. NEVER reuses it across
// intervals until forceSetup(), a controller reduction, or reinitialization.
// AUTOMATIC also retries a failed stale solve at unchanged step size.
// Counts include all retries.
export async function createSliderAssembly(source, {
    cartMass = 1, pendulumMass = 1, inertia = 1, arm = 0.5, stiffness = 10, gravity = 10,
    cartX = 0, angle = 0, alpha = -0.2, joint = "mate", amplitude = 0, angularFrequency = 0,
    redundantGuide = false, jacobianUpdate = "EVERY_STEP", ...unknown
} = {}) {
    check(!Object.keys(unknown).length && (joint === "lock" || joint === "mate"));
    check(typeof redundantGuide === "boolean");
    const input = [cartMass, pendulumMass, inertia, arm, stiffness, gravity,
        cartX, angle, alpha, +(joint === "mate"), amplitude, angularFrequency, +redundantGuide];
    check(input.every(Number.isFinite));
    const wasm = await instantiate(source);
    const removedConstraints = wasm.slider_assembly_init(...input);
    check(removedConstraints >= 0);
    const updates = ["EVERY_ITERATION", "EVERY_STEP", "NEVER", "AUTOMATIC"];
    function setJacobianUpdate(method) {
        const id = updates.indexOf(method);
        check(id >= 0 && wasm.slider_assembly_set_jacobian(id));
    }
    if (jacobianUpdate !== "EVERY_STEP") setJacobianUpdate(jacobianUpdate);
    function counts() {
        const data = geometryResult(wasm, wasm.slider_assembly_counts());
        check(data.length === 7);
        const work = i => ({ iterations: data[i], setupCalls: data[i + 1], solveCalls: data[i + 2] });
        return { jacobianUpdate: updates[data[0]], step: work(1), total: work(4) };
    }
    function decode(data) {
        check(data.length === 47);
        return {
            time: data[0], position: data.slice(1, 13), velocity: data.slice(13, 25),
            acceleration: data.slice(25, 37), multipliers: data.slice(37),
        };
    }
    return {
        removedConstraints, setJacobianUpdate, counts,
        get stepSize() { return wasm.slider_step_size(); },
        get numSteps() { return wasm.slider_num_steps(); },
        resetNumSteps() { check(wasm.slider_reset_num_steps()); },
        forceSetup() { check(wasm.slider_assembly_force_setup()); },
        // Pass the last returned control to preserve the current step and streak.
        // Restore into the same model and merge the returned fields with its options.
        saveCheckpoint(control = {}) {
            const size = wasm.slider_assembly_save_checkpoint(...internalValues(control));
            check(size > 0);
            return new TextDecoder().decode(new Uint8Array(wasm.memory.buffer, wasm.mesh_text() >>> 0, size));
        },
        loadCheckpoint(text) {
            check(typeof text === "string" && text.length <= 8192 && !/[^\x00-\x7f]/.test(text));
            writeText(wasm, text);
            return restoredControl(wasm, wasm.slider_assembly_load_checkpoint());
        },
        get numTerminated() { return wasm.slider_assembly_terminated(); },
        state: () => decode(geometryResult(wasm, wasm.slider_assembly_state())),
        ...implicitControl(wasm, wasm.slider_assembly_convergence),
        ...sliderControl(wasm, "slider_assembly_controlled", decode, 47, stiffness),
    };
}

function internalValues(control) {
    check(control !== null && typeof control === "object" && !Array.isArray(control));
    const { stepSize = 0, successfulSteps = 0 } = control;
    check(Number.isFinite(stepSize) && Number.isInteger(successfulSteps)
        && successfulSteps >= 0 && successfulSteps < 2 ** 32);
    return [stepSize, successfulSteps];
}

function restoredControl(wasm, count) {
    check(count === 2);
    const [stepSize, successfulSteps] = geometryResult(wasm, count);
    return { stepSize, successfulSteps };
}

// The two numeric ChCheckpointWriter entries do not include model state,
// settings or work counters. Merge the result into stepControlled options.
function implicitControl(wasm, readConvergence) {
    return {
        // Final correction of the last accepted controlled step. An undefined
        // logarithmic rate estimate is reported as null.
        convergence() {
            const count = readConvergence(0);
            if (!count) return null;
            check(count === 9);
            const [dynamicsResidual, constraintViolation, stateWrms, multiplierWrms,
                absoluteTolerance, rate, defined, residual, update] = geometryResult(wasm, count);
            function report(kind) {
                const size = readConvergence(kind);
                check(size > 0);
                return new TextDecoder().decode(new Uint8Array(wasm.memory.buffer, wasm.mesh_text() >>> 0, size));
            }
            return { dynamicsResidual, constraintViolation, stateWrms, multiplierWrms,
                absoluteTolerance, estimatedRate: defined ? rate : null,
                residualPassed: !!residual, updatePassed: !!update, converged: !!(residual || update),
                residualTestReport: report(1), convergenceReport: report(2) };
        },
        saveInternalState(control = {}) {
            return geometryResult(wasm, wasm.implicit_save_internal_state(...internalValues(control)));
        },
        loadInternalState(entries) {
            check((Array.isArray(entries) || entries instanceof Float64Array) && entries.length === 2);
            const step = entries[0], streak = entries[1];
            check(Number.isFinite(step) && Number.isFinite(streak));
            return restoredControl(wasm, wasm.implicit_load_internal_state(step, streak));
        },
    };
}

// An explicit policy follows ChTimestepperImplicit up to the first internal
// endpoint reaching or passing dt. Omit it to clip the last substep to dt.
function stepPolicy(input) {
    if (input === undefined) return undefined;
    check(Object.prototype.toString.call(input) === "[object Object]");
    const { enabled = true, acceptTerminated = true, maxSuccessIterations = 3,
        requiredSuccessfulSteps = 5, increaseFactor = 2, decreaseFactor = 0.5, ...unknown } = input;
    check(!Object.keys(unknown).length && typeof enabled === "boolean" && typeof acceptTerminated === "boolean");
    check([maxSuccessIterations, requiredSuccessfulSteps]
        .every(n => Number.isInteger(n) && n >= 0 && n < 2 ** 31) && requiredSuccessfulSteps > 0);
    check([increaseFactor, decreaseFactor].every(Number.isFinite)
        && increaseFactor > 1 && decreaseFactor > 0 && decreaseFactor < 1);
    return { enabled, acceptTerminated, maxSuccessIterations, requiredSuccessfulSteps,
        increaseFactor, decreaseFactor };
}

function controlledAdvance(wasm, name, policy, ...args) {
    if (!policy) return wasm[name](...args);
    return wasm[name + "_policy"](...args, +policy.enabled, +policy.acceptTerminated,
        policy.maxSuccessIterations, policy.requiredSuccessfulSteps, policy.increaseFactor, policy.decreaseFactor);
}

// Pass the returned control object to the next call to retain the internal
// step and success streak. A stiffness change applies to both ends of the interval.
function sliderControl(wasm, name, decode, width, stiffness) {
    function stepControlled(dt, {
        stepSize = 0, successfulSteps = 0, minStep = 1e-10, relativeTolerance = 1e-4, maxAttempts = 256,
        stateTolerance = 1e-10, multiplierTolerance = 1e-10, maxIterations = 6, stiffness: spring = stiffness, policy: input,
    } = {}) {
        check([dt, spring, stepSize, minStep, relativeTolerance, stateTolerance, multiplierTolerance]
            .every(Number.isFinite));
        check(Number.isInteger(successfulSteps) && successfulSteps >= 0 && successfulSteps < 2 ** 32);
        check([maxAttempts, maxIterations].every(n => Number.isInteger(n) && n > 0 && n <= 256));
        const policy = stepPolicy(input);
        const header = policy ? 6 : 5;
        const data = geometryResult(wasm, controlledAdvance(wasm, name, policy, dt, spring, stepSize, successfulSteps,
            minStep, relativeTolerance, maxAttempts, stateTolerance, multiplierTolerance, maxIterations));
        const [h, streak, accepted, rejected, iterations] = data;
        check(data.length === header + width * accepted);
        stiffness = spring;
        const substeps = Array.from({ length: accepted }, (_, i) =>
            decode(data.slice(header + width * i, header + width * (i + 1))));
        return { stepSize: h, successfulSteps: streak, minStep, relativeTolerance, maxAttempts,
            stateTolerance, multiplierTolerance, maxIterations, accepted, rejected, iterations, substeps,
            ...(policy && { policy, terminated: data[5] }) };
    }

    // ChTimestepperNewmark uses one fixed step. No adaptive history or
    // HHT damping is applied. Configure the full assembly's Jacobian update
    // on the model. Reduced sliders accept it in the per-step options.
    function stepNewmark(dt, {
        gamma = 0.6, beta = 0.3, maxIterations = 6, relativeTolerance = 1e-4,
        stateTolerance = 1e-10, multiplierTolerance = 1e-10, acceptTerminated = true,
        stiffness: spring = stiffness, jacobianUpdate, ...extra
    } = {}) {
        check(!Object.keys(extra).length && typeof acceptTerminated === "boolean");
        check([dt, spring, gamma, beta, relativeTolerance, stateTolerance, multiplierTolerance].every(Number.isFinite));
        check(Number.isInteger(maxIterations) && maxIterations > 0 && maxIterations <= 256);
        const full = name === "slider_assembly_controlled";
        const modes = ["EVERY_STEP", "EVERY_ITERATION", undefined, "NEVER", "AUTOMATIC"];
        check(jacobianUpdate === undefined || (!full && modes.includes(jacobianUpdate)));
        const kind = full ? 2 : modes.indexOf(jacobianUpdate ?? "EVERY_STEP");
        const count = wasm.slider_newmark(kind, dt, spring, gamma, beta, maxIterations,
            relativeTolerance, stateTolerance, multiplierTolerance, +acceptTerminated);
        check(count === 6);
        stiffness = spring;
        const [iterations, setupCalls, solveCalls, terminated, dynamicsResidual, constraintViolation] =
            geometryResult(wasm, count);
        return { iterations, setupCalls, solveCalls, terminated: !!terminated, dynamicsResidual, constraintViolation };
    }

    // Projected Euler returns position multipliers here. The physical
    // reactions from the velocity solve remain in state().multipliers.
    function stepImplicit(dt, timestepperType = "EULER_IMPLICIT", {
        maxIterations = 6, relativeTolerance = 1e-4, stateTolerance = 1e-10,
        multiplierTolerance = 1e-10, acceptTerminated = true, maxRecoverySpeed = 0.6,
        stiffness: spring = stiffness, ...extra
    } = {}) {
        const method = implicitMethods.indexOf(timestepperType);
        check(method >= 0 && !Object.keys(extra).length && typeof acceptTerminated === "boolean");
        check([dt, spring, relativeTolerance, stateTolerance, multiplierTolerance].every(Number.isFinite));
        check(Number.isInteger(maxIterations) && maxIterations > 0 && maxIterations <= 256);
        check(maxRecoverySpeed === null || (Number.isFinite(maxRecoverySpeed) && maxRecoverySpeed >= 0));
        const full = name === "slider_assembly_controlled";
        const count = wasm.slider_implicit(+full, dt, spring, method, maxIterations, relativeTolerance,
            stateTolerance, multiplierTolerance, +acceptTerminated, maxRecoverySpeed ?? -1);
        check(count === (full ? 14 : 6));
        stiffness = spring;
        const data = geometryResult(wasm, count);
        const [iterations, setupCalls, solveCalls, terminated] = data;
        return { iterations, setupCalls, solveCalls, terminated: !!terminated, multipliers: data.slice(4) };
    }

    // Use acceleration-level bilateral constraints by default. Penalty
    // coefficients select ChSolverLumped. Chrono's current StateSolveA
    // applies the stiffness term and leaves damping unused.
    function stepExplicit(dt, timestepperType = "EULER_EXPLICIT_II", {
        stiffness: spring = stiffness, penalty: input = null, ...extra
    } = {}) {
        const method = explicitMethods.indexOf(timestepperType);
        check(method >= 0 && !Object.keys(extra).length && [dt, spring].every(Number.isFinite));
        const p = explicitPenalty(input);
        const count = wasm.slider_explicit(+(name === "slider_assembly_controlled"), dt, spring, method,
            p?.stiffness ?? -1, p?.damping ?? 0);
        check(count === 2);
        stiffness = spring;
        const [solveCalls, lumpingError] = geometryResult(wasm, count);
        return { solveCalls, lumpingError };
    }

    // ChTimestepperExplicitProjected. The penalty argument belongs to
    // the inner predictor. Projection adds a lumped PSOR velocity solve.
    function stepProjected(dt, timestepperType = "EULER_EXPLICIT_II", {
        stiffness: spring = stiffness, penalty: input = null, ...projection
    } = {}) {
        const method = explicitMethods.indexOf(timestepperType);
        check(method >= 0 && [dt, spring].every(Number.isFinite));
        const p = explicitPenalty(input);
        const count = wasm.slider_projected(+(name === "slider_assembly_controlled"), dt, spring, method,
            p?.stiffness ?? -1, p?.damping ?? 0, ...projectionSettings(projection));
        check(count === 4);
        stiffness = spring;
        const [solveCalls, lumpingError, iterations, maxViolation] = geometryResult(wasm, count);
        return { timestepperType: "CUSTOM", solveCalls, lumpingError, iterations, maxViolation };
    }

    // ChAssemblyAnalysis. Masks combine 1 (position), 2 (velocity)
    // and 4 (acceleration). The analysis leaves simulation time fixed.
    const assemblyFlags = ["NOT_CONVERGED", "SUCCESS", "ABSTOL_RESIDUAL", "RELTOL_UPDATE",
        "ABSTOL_UPDATE", "ACCELERATION_INACCURATE"];
    function assemblyAction(level) {
        const levels = ["POSITION", "VELOCITY", "POSITION_VELOCITY", "ACCELERATION",
            "POSITION_ACCELERATION", "VELOCITY_ACCELERATION", "FULL"];
        const action = typeof level === "string" ? levels.indexOf(level) + 1 : level;
        check(Number.isInteger(action) && ((action > 0 && action <= 7) || action === 65535));
        return action;
    }
    function assemble(level = "FULL", options = {}) {
        const action = assemblyAction(level);
        check(isArchiveRecord(options));
        const { dt = 1e-7, maxIterations = 10, relativeToleranceUpdate = 1e-6,
            absoluteToleranceUpdate = 1e-6, absoluteToleranceResidual = 1e-10, biasInterval = 0,
            ...extra } = options;
        check(!Object.keys(extra).length && Number.isInteger(maxIterations) && maxIterations > 0 && maxIterations <= 256);
        const args = [dt, maxIterations, relativeToleranceUpdate, absoluteToleranceUpdate,
            absoluteToleranceResidual, biasInterval];
        check(args.every(Number.isFinite));
        const full = name === "slider_assembly_controlled";
        const count = wasm.slider_assemble(+full, action, ...args);
        check(count === (full ? 16 : 8));
        const data = geometryResult(wasm, count);
        const [flag, lastIterations, positionSolves, solveCalls, lastResidualNorm, lastUpdateNorm] = data;
        const exitFlag = assemblyFlags[flag];
        // Chrono's last norm getters retain their initial values.
        return { exitFlag, lastIterations, positionSolves, solveCalls, lastResidualNorm, lastUpdateNorm,
            multipliers: data.slice(6), settings: { dt, maxIterations, relativeToleranceUpdate,
                absoluteToleranceUpdate, absoluteToleranceResidual, biasInterval } };
    }

    function assemblySolver(solver) {
        check(solver === null || isArchiveRecord(solver));
        const { maxIterations: sweeps = 50, tolerance = 0, omega = 1, sharpness = 1, ...unknown } = solver ?? {};
        check(!Object.keys(unknown).length);
        checkSweepSettings(sweeps, omega, sharpness, tolerance);
        return [solver === null ? 0 : sweeps, tolerance, omega, sharpness];
    }
    function assemblyResult(data, accelerationTolerance) {
        const [flag, positionSolves, solveCalls, modelSize, positionResidual, velocityResidual, accelerationError] = data;
        return { exitFlag: assemblyFlags[flag], positionSolves, solveCalls, modelSize, positionResidual,
            velocityResidual, accelerationError, accelerationTolerance };
    }

    // ChSystem::DoAssembly solves bilateral accelerations separately.
    // A null solver selects direct elimination, an object selects PSOR.
    function doAssembly(level = "FULL", options = {}) {
        const action = assemblyAction(level);
        check(isArchiveRecord(options));
        const { maxIterations = 6, relativeToleranceUpdate = 1e-6, absoluteToleranceUpdate = 1e-6,
            absoluteToleranceResidual = 1e-10, accelerationTolerance = 1e-4, solver = null, ...extra } = options;
        check(!Object.keys(extra).length && Number.isInteger(maxIterations) && maxIterations > 0 && maxIterations <= 256);
        check([relativeToleranceUpdate, absoluteToleranceUpdate, absoluteToleranceResidual, accelerationTolerance]
            .every(Number.isFinite));
        const full = name === "slider_assembly_controlled";
        const count = wasm.slider_do_assembly(+full, action, maxIterations, relativeToleranceUpdate,
            absoluteToleranceUpdate, absoluteToleranceResidual, accelerationTolerance,
            ...assemblySolver(solver));
        check(count === 7);
        return assemblyResult(geometryResult(wasm, count), accelerationTolerance);
    }

    // Kinematics changes time and assembles the constraints. It leaves
    // unconstrained coordinates unintegrated. A no-op frame has no last
    // assembly and preserves the model's prior work counters.
    function kinematics(frame, target, stepSize, options) {
        check(isArchiveRecord(options) && [target, stepSize].every(Number.isFinite));
        const { accelerationTolerance = 1e-4, solver = null, ...extra } = options;
        check(!Object.keys(extra).length && Number.isFinite(accelerationTolerance));
        const full = name === "slider_assembly_controlled";
        const count = wasm.slider_kinematics(+full, +frame, target, stepSize, accelerationTolerance,
            ...assemblySolver(solver));
        check(count === 5 || count === 12);
        const data = geometryResult(wasm, count);
        const [flag, steps, lastStep, positionSolves, solveCalls] = data;
        const last = steps ? assemblyResult(data.slice(5), accelerationTolerance) : null;
        return { exitFlag: assemblyFlags[flag], steps, lastStep, positionSolves, solveCalls, last };
    }
    function doStepKinematics(stepSize, options = {}) {
        return kinematics(false, 0, stepSize, options);
    }
    function doFrameKinematics(frameTime, stepSize, options = {}) {
        return kinematics(true, frameTime, stepSize, options);
    }

    // The fixed-step dispatcher accepts the individual timestepper's
    // options. For an explicit predictor, projection is an optional
    // object containing stabilization, maxRecoverySpeed and solver.
    function dynamicsMethod(type, options) {
        const explicit = explicitMethods.indexOf(type);
        if (explicit >= 0) {
            const { penalty = null, projection = null, ...extra } = options;
            check(!Object.keys(extra).length);
            const p = explicitPenalty(penalty);
            const args = [p?.stiffness ?? -1, p?.damping ?? 0];
            if (projection === null) return [explicit, args];
            return [12 + explicit, [...args, ...projectionSettings(projection)]];
        }
        const { maxIterations = 6, relativeTolerance = 1e-4, stateTolerance = 1e-10,
            multiplierTolerance = 1e-10, acceptTerminated = true, ...rest } = options;
        check(typeof acceptTerminated === "boolean");
        const args = [maxIterations, relativeTolerance, stateTolerance, multiplierTolerance, +acceptTerminated];
        if (type === "NEWMARK") {
            const { gamma = 0.6, beta = 0.3, ...extra } = rest;
            check(!Object.keys(extra).length);
            return [11, [gamma, beta, ...args]];
        }
        const implicit = implicitMethods.indexOf(type);
        const { maxRecoverySpeed = 0.6, ...extra } = rest;
        check(implicit >= 0 && !Object.keys(extra).length);
        check(maxRecoverySpeed === null || (Number.isFinite(maxRecoverySpeed) && maxRecoverySpeed >= 0));
        return [6 + implicit, [...args, maxRecoverySpeed ?? -1]];
    }

    // Pass report.control into the next HHT request to preserve the
    // adaptive controller. stepSize in options is the internal step.
    function hhtDynamics(request, target, step, spring, {
        stepSize = 0, successfulSteps = 0, minStep = 1e-10, relativeTolerance = 1e-4, maxAttempts = 256,
        stateTolerance = 1e-10, multiplierTolerance = 1e-10, maxIterations = 6, policy: input = {}, ...extra
    }) {
        check(!Object.keys(extra).length);
        const policy = stepPolicy(input);
        const args = [stepSize, successfulSteps, minStep, relativeTolerance, maxAttempts,
            stateTolerance, multiplierTolerance, maxIterations, +policy.enabled, +policy.acceptTerminated,
            policy.maxSuccessIterations, policy.requiredSuccessfulSteps, policy.increaseFactor, policy.decreaseFactor];
        check(args.every(Number.isFinite));
        args.forEach(doubleWriter(wasm, args.length));
        const count = wasm.slider_hht_dynamics(request, target, step, spring);
        check(count === 10);
        const [steps, lastStep, iterations, setupCalls, solveCalls, terminated, accepted, rejected, h, streak] =
            geometryResult(wasm, count);
        if (steps) stiffness = spring;
        const control = { stepSize: h, successfulSteps: streak, minStep, relativeTolerance, maxAttempts,
            stateTolerance, multiplierTolerance, maxIterations, policy };
        return { steps, lastStep, iterations, setupCalls, solveCalls, terminated, accepted, rejected, control };
    }

    function dynamics(request, target, stepSize, type, options) {
        check(isArchiveRecord(options) && [target, stepSize].every(Number.isFinite));
        const { stiffness: spring = stiffness, ...settings } = options;
        check(Number.isFinite(spring));
        if (type === "HHT") return hhtDynamics(request, target, stepSize, spring, settings);
        const [method, args] = dynamicsMethod(type, settings);
        args.forEach(doubleWriter(wasm, args.length));
        const count = wasm.slider_dynamics(request, target, stepSize, spring, method);
        check(count === 6);
        const [steps, lastStep, iterations, setupCalls, solveCalls, terminated] = geometryResult(wasm, count);
        if (steps) stiffness = spring;
        return { steps, lastStep, iterations, setupCalls, solveCalls, terminated };
    }
    function doStepDynamics(stepSize, timestepperType = "EULER_IMPLICIT_LINEARIZED", options = {}) {
        return dynamics(0, 0, stepSize, timestepperType, options);
    }
    function doFrameDynamics(frameTime, stepSize, timestepperType = "EULER_IMPLICIT_LINEARIZED", options = {}) {
        return dynamics(1, frameTime, stepSize, timestepperType, options);
    }

    // Relaxation rewinds system time and resets velocity and
    // acceleration after each frame. Reactions and positions persist.
    function doStaticRelaxing(stepSize, numIterations = 10, timestepperType = "EULER_IMPLICIT_LINEARIZED", options = {}) {
        return dynamics(2, numIterations, stepSize, timestepperType, options);
    }

    function constraintBias(interval = 0, lookAhead = false) {
        check(Number.isFinite(interval) && typeof lookAhead === "boolean");
        const full = name === "slider_assembly_controlled";
        const count = wasm.slider_bias(+full, interval, +lookAhead);
        check(count === (full ? 10 : 2));
        return geometryResult(wasm, count);
    }
    return { stepControlled, stepNewmark, stepImplicit, stepExplicit, stepProjected, assemble, doAssembly,
        doStepKinematics, doFrameKinematics, constraintBias,
        ...(name === "slider_assembly_controlled" && { doStepDynamics, doFrameDynamics, doStaticRelaxing }) };
}

// Emit a serialized sensor_msgs/msg/Imu packet on each scheduled tick.
export async function createRosImu(source, { rate = 100, frameId = "imu" } = {}) {
    check(Number.isFinite(rate) && typeof frameId === "string" && frameId.length <= 4096);
    // TextEncoder would otherwise replace an unpaired surrogate with U+FFFD.
    check(!/[\uD800-\uDFFF]/u.test(frameId));
    const wasm = await instantiate(source);
    writeText(wasm, frameId);
    check(wasm.ros_imu_init(rate));
    return {
        get tickCount() { return wasm.ros_imu_ticks(); },
        advance(time, dt, acceleration, angularVelocity) {
            check(Number.isFinite(time) && Number.isFinite(dt));
            const n = wasm.ros_imu_advance(time, dt, ...vector(acceleration), ...vector(angularVelocity));
            check(n >= 0);
            return n ? new Uint8Array(wasm.memory.buffer, wasm.mesh_text() >>> 0, n).slice() : null;
        },
    };
}

export async function createEmitter(source, config) {
    const emitter = await import("./emitter.mjs");
    return emitter.createEmitter(source, config);
}

// Accept bytes from a browser fetch or node:fs, or a reusable WebAssembly.Module.
async function instantiate(source) {
    const module = source instanceof WebAssembly.Module ? source : await WebAssembly.compile(source);
    const { exports: wasm } = await WebAssembly.instantiate(module);
    return wasm;
}

const check = (ok) => {
    if (!ok) throw new RangeError("Invalid Chrono input or failed simulation step");
};
const vector = (v) => {
    check(v?.length === 3);
    const values = Array.from(v);
    check(values.length === 3 && values.every(Number.isFinite));
    return values;
};

function sample(fn, size, ...args) {
    check(args.every(Number.isFinite));
    const result = Array.from({ length: size }, (_, i) => fn(...args, i));
    check(result.every(Number.isFinite));
    return result;
}

function projectionSettings(options) {
    check(isArchiveRecord(options));
    const { stabilization = 0.8, maxRecoverySpeed = 0, solver = {}, ...extra } = options;
    check(!Object.keys(extra).length && isArchiveRecord(solver));
    check([stabilization, maxRecoverySpeed].every(Number.isFinite));
    const { maxIterations = 50, tolerance = 0, omega = 1, sharpness = 1, warmStart = false,
        ...unknown } = solver;
    check(!Object.keys(unknown).length && typeof warmStart === "boolean");
    checkSweepSettings(maxIterations, omega, sharpness, tolerance);
    return [stabilization, maxRecoverySpeed, maxIterations, tolerance, omega, sharpness, +warmStart];
}

// Generalized COM coordinates of active bodies, in insertion order. Angular
// velocity and acceleration use body-local axes, unlike state(i).
function rigidStateApi(wasm, counts) {
    let descriptor;
    const modes = distanceModes;
    const jointId = id => index(id, wasm.joint_count());
    const write = (...vectors) => {
        for (const input of vectors) {
            check((Array.isArray(input) || ArrayBuffer.isView(input))
                && Number.isInteger(input.length) && input.length <= Math.max(13 * counts.bodies, wasm.joint_count()));
        }
        writeVectors(wasm, wasm.mesh_values, ...vectors);
    };
    function scatter(mode, time, first, ...tail) {
        check(Number.isFinite(time));
        write(first, ...tail);
        check(wasm.system_state_scatter(mode, first.length, time));
    }
    function distanceResidual(op, output, scale, operand = [], parameter = 0, enabled = false) {
        check([scale, parameter].every(Number.isFinite) && typeof enabled === "boolean");
        write(output, operand);
        const count = wasm.system_distance_residual(op, output.length, scale, parameter, enabled);
        check(count > 0);
        return count === 1 ? new Float64Array() : geometryResult(wasm, count - 1);
    }
    function solve(op, first, second, time, dt, scatter, factor) {
        check([time, dt, factor].every(Number.isFinite) && typeof scatter === "boolean");
        write(first, second);
        const count = wasm.system_state_solve(op, first.length, time, dt, scatter, factor);
        check(count > 0);
        return count === 1 ? new Float64Array() : geometryResult(wasm, count - 1);
    }
    function residual(op, r, scale, right = [], error = 0) {
        check(Number.isFinite(scale) && Number.isFinite(error));
        write(r, right);
        const count = wasm.system_residual(op, r.length, scale, error);
        check(count > 0);
        return count === 1 ? new Float64Array() : geometryResult(wasm, count - 1);
    }
    return {
        stepExplicit(dt, timestepperType = "EULER_EXPLICIT_II", options = {}) {
            check(isArchiveRecord(options));
            const { penalty = null, ...unknown } = options;
            const method = explicitMethods.indexOf(timestepperType);
            check(method >= 0 && !Object.keys(unknown).length && Number.isFinite(dt));
            const p = explicitPenalty(penalty);
            check(wasm.system_explicit(dt, method, p?.stiffness ?? -1, p?.damping ?? 0) === 2);
            const [solveCalls, lumpingError] = geometryResult(wasm, 2);
            return { solveCalls, lumpingError };
        },
        stepProjected(dt, timestepperType = "EULER_EXPLICIT_II", options = {}) {
            check(isArchiveRecord(options));
            const { penalty = null, ...projection } = options;
            const method = explicitMethods.indexOf(timestepperType);
            check(method >= 0 && Number.isFinite(dt));
            const p = explicitPenalty(penalty);
            const n = wasm.system_projected(dt, method, p?.stiffness ?? -1, p?.damping ?? 0,
                ...projectionSettings(projection));
            check(n === 4);
            const [solveCalls, lumpingError, iterations, maxViolation] = geometryResult(wasm, n);
            return { timestepperType: "CUSTOM", solveCalls, lumpingError, iterations, maxViolation };
        },
        // One owned snapshot per standalone system. Rebuild it with
        // intToDescriptor after a topology or geometry change.
        descriptor() { return descriptor ??= descriptorApi(wasm, undefined, true); },
        // By default convert world anchors to local points and freeze the
        // initial separation as the imposed length. End indices are 0 and 1.
        addDistanceLink(a, b, pointA, pointB, options = {}) {
            check(isArchiveRecord(options));
            const { relative = false, length = null, mode = "rod", ...extra } = options;
            check(typeof relative === "boolean" && (length === null || Number.isFinite(length))
                && modes.includes(mode) && !Object.keys(extra).length);
            const handle = wasm.system_distance_add(index(a, counts.bodies), index(b, counts.bodies),
                ...vector(pointA), ...vector(pointB), relative, length === null, length ?? 0, modes.indexOf(mode));
            check(handle >= 0);
            return handle;
        },
        // Archive only the link. Body IDs belong to the caller's external
        // binding table and are independent of the current body handles.
        captureDistanceArchive(handle, bodyIds) {
            check(bodyIds?.length === 2 && distanceId(bodyIds[0]) && distanceId(bodyIds[1]));
            const size = wasm.distance_archive_capture(jointId(handle), bodyIds[0], bodyIds[1]);
            check(size > 0);
            return matrixText(wasm, size);
        },
        addDistanceArchive(text, bindings) {
            check(distanceText(text) && Array.isArray(bindings) && bindings.length === 2);
            const binding = pair => {
                check(pair?.length === 2 && distanceId(pair[0]));
                return [pair[0], index(pair[1], counts.bodies)];
            };
            writeText(wasm, text);
            const handle = wasm.distance_archive_bind(...binding(bindings[0]), ...binding(bindings[1]));
            check(handle >= 0);
            return handle;
        },
        cloneDistanceLink(handle) {
            const copy = wasm.system_distance_clone(jointId(handle));
            check(copy >= 0);
            return copy;
        },
        distanceLink(handle) {
            const data = Array.from(geometryResult(wasm, wasm.system_distance_link(jointId(handle))));
            const frames = [14, 21].map(i => ({ position: data.slice(i, i + 3), rotation: data.slice(i + 3, i + 7) }));
            return {
                bodies: data.slice(0, 2), mode: modes[data[2]], bilateralCount: data[3], unilateralCount: data[4],
                imposedDistance: data[5], currentDistance: data[6], gap: data[7],
                absolute: [data.slice(8, 11), data.slice(11, 14)], local: frames.map(f => f.position.slice()), frames,
            };
        },
        setDistanceEndpoint(handle, end, point, relative = false) {
            check(typeof relative === "boolean"
                && wasm.system_distance_endpoint(jointId(handle), index(end, 2), ...vector(point), relative));
        },
        setImposedDistance(handle, length) {
            check(Number.isFinite(length) && wasm.system_distance_length(jointId(handle), length));
        },
        setDistanceMode(handle, mode) {
            check(modes.includes(mode) && wasm.system_distance_mode(jointId(handle), modes.indexOf(mode)));
        },
        // Sparse distance rows in joint order. Only active body velocity columns appear.
        loadConstraintJacobians() {
            const data = geometryResult(wasm, wasm.system_distance_rows());
            let cursor = 1;
            return Array.from({ length: data[0] }, () => {
                const mode = modes[data[cursor++]];
                const distance = data[cursor++], gap = data[cursor++], width = data[cursor++];
                const jacobian = Array.from({ length: width }, () => [data[cursor++], data[cursor++]]);
                return { mode, distance, gap, jacobian };
            });
        },
        loadConstraintC: (qc, scale, clamp = null) =>
            distanceResidual(0, qc, scale, [], clamp ?? 0, clamp !== null),
        loadConstraintCt: (qc, scale) => distanceResidual(1, qc, scale),
        loadConstraintCqv: (qc, w, scale) => distanceResidual(2, qc, scale, w),
        loadResidualCqL: (r, lambda, scale) => distanceResidual(3, r, scale, lambda),
        loadConstraintBias: (qc, scale, interval = 0, lookAhead = false) =>
            distanceResidual(4, qc, scale, [], interval, lookAhead),
        // With scatter disabled, forces use the current system. Direct rod
        // constraints restore supplied x,v,time after bias evaluation.
        stateSolveA: (x, v, time, dt, scatter = false) => solve(0, x, v, time, dt, scatter, 1),
        stateSolve: (y, time, dt, scatter = false) => solve(1, y, [], time, dt, scatter, 1),
        stateSolveCorrection: (r, massFactor) => solve(2, r, [], 0, 0, false, massFactor),
        stateSolveAWithReactions(x, v, time, dt, scatter = false, options = {}) {
            check(isArchiveRecord(options) && [time, dt].every(Number.isFinite) && typeof scatter === "boolean");
            const { penalty = null, ...unknown } = options;
            check(!Object.keys(unknown).length);
            const p = explicitPenalty(penalty);
            write(x, v);
            const n = wasm.system_acceleration_reactions(x.length, time, dt, scatter, p?.stiffness ?? -1, p?.damping ?? 0);
            check(n > 0);
            const data = n === 1 ? new Float64Array() : geometryResult(wasm, n - 1);
            return { acceleration: data.slice(0, v.length), multipliers: data.slice(v.length) };
        },
        stateSolveCorrectionWithReactions(r, qc, massFactor) {
            const data = solve(3, r, qc, 0, 0, false, massFactor);
            return { correction: data.slice(0, r.length), multipliers: data.slice(r.length) };
        },
        stateGatherReactions: () => solve(4, [], [], 0, 0, false, 1),
        stateScatterReactions(lambda) { solve(5, lambda, [], 0, 0, false, 1); },
        // Preserve caller-owned vectors. The returned values include the input residual.
        loadResidualF: (r, scale) => residual(0, r, scale),
        loadResidualFApplied: (r, scale) => residual(1, r, scale),
        loadResidualMv: (r, w, scale) => residual(2, r, scale, w),
        loadLumpedMassMd(md, error, scale) {
            const values = residual(3, md, scale, [], error);
            return { diagonal: values.slice(0, -1), error: values.at(-1) };
        },
        stateGather() {
            const data = geometryResult(wasm, wasm.system_state_gather(false));
            return { time: data[0], x: data.slice(2, 2 + data[1]), v: data.slice(2 + data[1]) };
        },
        stateGatherPacked() {
            const data = geometryResult(wasm, wasm.system_state_gather(false));
            return { time: data[0], y: data.slice(2) };
        },
        stateGatherAcceleration() {
            return geometryResult(wasm, wasm.system_state_gather(true)).slice(1);
        },
        stateScatter: (x, v, time) => scatter(0, time, x, v),
        stateScatterPacked: (y, time) => scatter(1, time, y),
        stateScatterAcceleration: a => scatter(2, 0, a),
        stateScatterDerivative: dydt => scatter(3, 0, dydt),
        stateIncrement(state, delta) {
            write(state, delta);
            const count = wasm.system_state_increment(state.length);
            check(count > 0);
            return count === 1 ? new Float64Array() : geometryResult(wasm, count - 1);
        },
    };
}

export async function createSystem(source, gravity = [0, 0, 0]) {
    return rigidApi(await instantiate(source), gravity, { standalone: true });
}

function saveCheckpoint(wasm, kind) {
    const size = wasm.checkpoint_save(kind);
    check(size > 0);
    const offset = wasm.checkpoint_buffer() >>> 0;
    return new Uint8Array(wasm.memory.buffer, offset, size).slice();
}

function loadCheckpoint(wasm, kind, bytes) {
    check(bytes instanceof Uint8Array && bytes.length >= 16);
    writeBytes(wasm, bytes);
    const count = wasm.checkpoint_load(kind);
    check(count >= 0);
    return count;
}

// Solve contact blocks independently of the live world's bodies and solver.
// Jacobians are dense in generalized velocity order. Each N,U,V block gains
// spin,roll-U,roll-V rows when either angular coefficient is nonzero.
function solveContactRows(wasm, inverseMass, freeVelocity, rows, friction, options) {
    check(typeof wasm.solve_contact_rows === "function" &&
        Object.prototype.toString.call(options) === "[object Object]");
    const { maxIterations = 300, tolerance = 1e-11, warmStart = false, ...unknown } = options;
    check(!Object.keys(unknown).length && Number.isInteger(maxIterations) &&
        maxIterations >= 1 && maxIterations <= 10000 &&
        Number.isFinite(tolerance) && tolerance >= 0 && typeof warmStart === "boolean");
    const dense = (values, size) => (Array.isArray(values) || ArrayBuffer.isView(values)) &&
        values.length === size;
    const d = inverseMass?.length;
    check(Number.isInteger(d) && d >= 1 && d <= 4096 && dense(inverseMass, d) &&
        dense(freeVelocity, d) && Array.isArray(rows) && rows.length >= 1 &&
        rows.length <= 4096 && d * rows.length <= 1048576 &&
        Array.isArray(friction) && friction.length >= 1 && 3 * friction.length <= rows.length);
    const input = [inverseMass, freeVelocity];
    for (const row of rows) {
        check(Object.prototype.toString.call(row) === "[object Object]");
        const { jacobian, bias = 0, compliance = 0, lambda = 0, cohesion = 0, ...other } = row;
        check(!Object.keys(other).length && dense(jacobian, d));
        input.push(jacobian, [bias, compliance, lambda, cohesion]);
    }
    let required = 0;
    for (const triple of friction) {
        check(dense(triple, 3));
        required += triple[1] || triple[2] ? 6 : 3;
        input.push(triple);
    }
    check(required === rows.length);
    writeVectors(wasm, wasm.mesh_values, ...input);
    const size = wasm.solve_contact_rows(d, rows.length, friction.length, maxIterations, tolerance, warmStart);
    check(size === d + rows.length + 3);
    const data = geometryResult(wasm, size);
    const [iterations, relativeResidual, converged] = data.subarray(size - 3);
    return { velocity: data.slice(0, d), impulses: data.slice(d, size - 3),
        iterations, relativeResidual, converged: Boolean(converged) };
}

function nscParameters(material) {
    check(material && typeof material === "object" && !Array.isArray(material));
    const { friction = 0.5, restitution = 0, bounceThreshold = 0.1,
        recovery = 0.2, maxRecoverySpeed = 0.6 } = material;
    const args = [friction, restitution, bounceThreshold, recovery, maxRecoverySpeed];
    check(args.every(x => Number.isFinite(x) && x >= 0) && restitution <= 1 && recovery <= 1);
    return args;
}

const smcModels = [null, "hooke", "hertz", "plainCoulomb", "flores"];
const smcAdhesions = ["constant", "dmt", "perko"];
const meshContactModes = ["auto", "patch", "per-triangle", "scalar"];

function smcResult(wasm, count) {
    if (count === 0) return null;
    check(count === 7);
    const [model, properties, step, adhesion, slipThreshold, impactVelocity, radius] = geometryResult(wasm, count);
    return { model: smcModels[model], useMaterialProperties: Boolean(properties), oneStep: Boolean(step),
        adhesion: smcAdhesions[adhesion], slipThreshold, impactVelocity, effectiveRadius: radius || null };
}

function smcParameters(options) {
    if (options === null) return [0, 0, 0, 0, 0, 0, 0];
    check(Object.prototype.toString.call(options) === "[object Object]");
    const { model = "hertz", useMaterialProperties = true, oneStep = true, adhesion = "constant",
        slipThreshold = 1e-4, impactVelocity = 1, effectiveRadius = null, ...unknown } = options;
    check(Object.keys(unknown).length === 0);
    const code = smcModels.indexOf(model);
    const law = smcAdhesions.indexOf(adhesion);
    check(code > 0 && law >= 0 && typeof useMaterialProperties === "boolean" && typeof oneStep === "boolean");
    check([slipThreshold, impactVelocity].every(x => Number.isFinite(x) && x > 0));
    check(effectiveRadius === null || (Number.isFinite(effectiveRadius) && effectiveRadius > 0));
    return [code, useMaterialProperties, oneStep, law, slipThreshold, impactVelocity, effectiveRadius ?? 0];
}

function smcCoefficients(material) {
    check(Object.prototype.toString.call(material) === "[object Object]");
    const { kn = 2e5, kt = 2e5, gn = 40, gt = 20, adhesion = 0, adhesionDmt = 0, ...unknown } = material;
    const values = [kn, kt, gn, gt, adhesion, adhesionDmt];
    check(Object.keys(unknown).length === 0 && values.every(Number.isFinite));
    return values;
}

function lidarFrame(wasm, data, geometry, returnsPerBeam, columnTimes) {
    const [width, height] = geometry;
    return {
        width, height, returnsPerBeam, data,
        ...(columnTimes ? { columnTimes } : {}),
        pointCloud: options => lidarCloud(wasm, data, width, returnsPerBeam, options),
        clip(options = {}) {
            check(options && typeof options === "object" && !Array.isArray(options));
            const { threshold = 0, defaultRange = 0 } = options;
            check([threshold, defaultRange].every(x => Number.isFinite(x) && x >= 0));
            writeVectors(wasm, wasm.mesh_values, data);
            const size = wasm.lidar_clip(...geometry, threshold, defaultRange);
            check(size === data.length);
            return lidarFrame(wasm, geometryResult(wasm, size), geometry, returnsPerBeam, columnTimes);
        },
        // Dual echoes are strongest then first. Mixed-body means keep their range.
        hit(column, row = 0, echo = 0) {
            const beamIndex = index(row, height) * width + index(column, width);
            const k = 6 * (returnsPerBeam * beamIndex + index(echo, returnsPerBeam));
            return data[k] === 0 ? null : {
                range: data[k], intensity: data[k + 1], body: data[k + 2] < 0 ? null : data[k + 2],
                point: Array.from(data.subarray(k + 3, k + 6)),
            };
        },
    };
}

// Compact a saved scan into sensor-local points, preserving each echo's index.
function lidarCloud(wasm, rays, width, returnsPerBeam, options = {}) {
    check(options && typeof options === "object" && !Array.isArray(options));
    const { threshold = 0, noise = {}, seed = 1 } = options;
    check(noise && typeof noise === "object" && !Array.isArray(noise));
    const { range = 0, horizontal = 0, vertical = 0, intensity = 0 } = noise;
    const params = [threshold, range, horizontal, vertical, intensity];
    check(params.every(x => Number.isFinite(x) && x >= 0));
    check(Number.isInteger(seed) && seed >= 0 && seed <= 0xffffffff);
    writeVectors(wasm, wasm.mesh_values, rays);
    const result = geometryResult(wasm, wasm.lidar_cloud(...params, seed));
    const data = result.subarray(1);
    check(data.length % 5 === 0);
    const count = data.length / 5;
    return {
        nextSeed: result[0], count, data,
        // ChFilterSavePtCloud writes one headerless XYZI record per point.
        toCsv() {
            const rows = new Array(count);
            for (let i = 0; i < count; i++) {
                const k = 5 * i;
                rows[i] = `${data[k + 1]},${data[k + 2]},${data[k + 3]},${data[k + 4]}\n`;
            }
            return rows.join("");
        },
        point(i) {
            const k = 5 * index(i, count);
            const source = data[k];
            const beam = Math.floor(source / returnsPerBeam);
            return {
                source, column: beam % width, row: Math.floor(beam / width), echo: source % returnsPerBeam,
                position: [data[k + 1], data[k + 2], data[k + 3]], intensity: data[k + 4],
            };
        },
    };
}

// Process the captured rays, even if the scene has since advanced. Only core
// points receive a one-based cluster ID. Other positive returns keep ID zero.
function processRadar(wasm, rays, { epsilon = 1, minNeighbors = 1 } = {}) {
    check(Number.isFinite(epsilon) && epsilon > 0);
    check(Number.isInteger(minNeighbors) && minNeighbors > 0 && minNeighbors <= 2 ** 21);
    writeVectors(wasm, wasm.mesh_values, rays);
    const data = geometryResult(wasm, wasm.radar_process(epsilon, minNeighbors));
    const [pointCount, clusterCount, noise] = data;
    const start = 3 + 5 * pointCount;
    check(data.length === start + 8 * clusterCount);
    const xyz = k => [data[k], data[k + 1], data[k + 2]];
    const points = Array.from({ length: pointCount }, (_, i) => {
        const k = 3 + 5 * i;
        return { ray: data[k], position: xyz(k + 1), cluster: data[k + 4] };
    });
    const clusters = Array.from({ length: clusterCount }, (_, i) => {
        const k = start + 8 * i;
        return { count: data[k], centroid: xyz(k + 1), velocity: xyz(k + 4), amplitude: data[k + 7] };
    });
    return { noise, points, clusters };
}

function frameResult(wasm, count, includeMotion = true) {
    check(count === (includeMotion ? 19 : 7));
    const data = Array.from(geometryResult(wasm, count));
    const pose = { position: data.slice(0, 3), orientation: data.slice(3, 7) };
    if (!includeMotion) return pose;
    return {
        ...pose,
        velocity: data.slice(7, 10), angularVelocity: data.slice(10, 13),
        acceleration: data.slice(13, 16), angularAcceleration: data.slice(16, 19),
    };
}

function poseFields(frame) {
    check(Object.prototype.toString.call(frame) === "[object Object]");
    // Chassis reference and driver frames name their quaternion rotation.
    check(!("rotation" in frame && "orientation" in frame));
    const { position = [0, 0, 0], rotation = [1, 0, 0, 0], orientation = rotation, ...rest } = frame;
    return { p: vector(position), q: vehicleRotation(orientation), rest };
}

function hydraulicMarkerData(dt, markers) {
    const { joints, lengths } = markers ?? {};
    check(Number.isFinite(dt) && dt > 0 && Array.isArray(joints) && joints.length <= 16
        && Array.isArray(lengths) && lengths.length > 0 && lengths.length <= 42);
    const pairs = Array.from(joints, pair => {
        check(Array.isArray(pair) && pair.length === 2);
        return [...markerFields(pair[0]), ...markerFields(pair[1])];
    });
    return { pairs, lengths: Array.from(lengths) };
}

function markerFields(frame) {
    const { p, q, rest } = poseFields(frame);
    check(!Object.keys(rest).length);
    return [...p, ...q];
}

function motionFields(frame) {
    const { p, q, rest } = poseFields(frame);
    const zero = [0, 0, 0];
    const { velocity = zero, angularVelocity = zero, acceleration = zero, angularAcceleration = zero, ...unknown } = rest;
    check(Object.keys(unknown).length === 0);
    return [p, q, vector(velocity), vector(angularVelocity), vector(acceleration), vector(angularAcceleration)];
}

// Standalone ChFrameMoving operations. The world frame is the parent and
// all rates use parent axes unless explicitly named local. Quaternions are
// signed unit WXYZ. Returned motions have the same shape as world.movingFrame().
export async function createMovingFrames(source) {
    const wasm = await instantiate(source);
    check(typeof wasm.moving_frame_op === "function");
    function query(kind, fields) {
        writeVectors(wasm, wasm.mesh_values, ...fields);
        return wasm.moving_frame_op(kind);
    }
    const transform = (kind, fields) => frameResult(wasm, query(kind, fields), kind !== 4);
    function withPose(kind, motion, pose) {
        const { p, q, rest } = poseFields(pose);
        check(!Object.keys(rest).length);
        return transform(kind, [...motionFields(motion), p, q]);
    }
    function point(kind, frame, position, velocity = [0, 0, 0], acceleration = [0, 0, 0]) {
        const fields = [...motionFields(frame), vector(position), vector(velocity), vector(acceleration)];
        const values = Array.from(geometryResult(wasm, query(kind, fields)));
        check(values.length === 9);
        return { position: values.slice(0, 3), velocity: values.slice(3, 6), acceleration: values.slice(6) };
    }
    return {
        toWorld: (parent, local) => transform(0, [...motionFields(parent), ...motionFields(local)]),
        toLocal: (parent, world) => transform(1, [...motionFields(parent), ...motionFields(world)]),
        inverse: frame => transform(2, motionFields(frame)),
        // Static assignment retains the two linear rates and clears spin.
        assignPose: (frame, pose) => withPose(3, frame, pose),
        // Like ChFrameMoving * ChFrame, return just the transformed pose.
        toWorldPose: (frame, pose) => withPose(4, frame, pose),
        // Only angularVelocity and angularAcceleration use local axes here.
        fromLocalRates: frame => transform(5, motionFields(frame)),
        fromDerivatives(frame) {
            const { p, q, rest } = poseFields(frame);
            const { velocity, rotationDt, acceleration, rotationDt2, ...extra } = rest;
            check(!Object.keys(extra).length && rotationDt?.length === 4 && rotationDt2?.length === 4);
            return transform(6, [p, q, vector(velocity), rotationDt, vector(acceleration), rotationDt2]);
        },
        derivatives(frame) {
            const data = Array.from(geometryResult(wasm, query(7, motionFields(frame))));
            check(data.length === 32);
            const matrix = i => [data.slice(i, i + 3), data.slice(i + 3, i + 6), data.slice(i + 6, i + 9)];
            return {
                rotationDt: data.slice(0, 4), rotationDt2: data.slice(4, 8),
                localAngularVelocity: data.slice(8, 11), localAngularAcceleration: data.slice(11, 14),
                rotationMatrixDt: matrix(14), rotationMatrixDt2: matrix(23),
            };
        },
        pointToWorld: (frame, p, v, a) => point(8, frame, p, v, a),
        pointToLocal: (frame, p, v, a) => point(9, frame, p, v, a),
        equals(first, second, tolerance) {
            const fields = [...motionFields(first), ...motionFields(second)];
            if (tolerance !== undefined) fields.push([tolerance]);
            const count = query(tolerance === undefined ? 10 : 11, fields);
            check(count === 1);
            return Boolean(geometryResult(wasm, count)[0]);
        },
    };
}

function vehicleRotation(rotation) {
    check(rotation?.length === 4);
    const q = Array.from(rotation);
    check(q.length === 4 && q.every(Number.isFinite) && Math.hypot(...q) > 0);
    return q;
}

function antirollHandles(data) {
    if (data[0] < 0) return null;
    return { arms: data.slice(0, 2), hinges: data.slice(2, 4), droplinks: data.slice(4) };
}

function chassisHandles(data) {
    const frame = i => ({ position: data.slice(i, i + 3), rotation: data.slice(i + 3, i + 7) });
    return { body: data[0], reference: frame(1), driver: data[8] ? frame(9) : null,
        front: data[16] ? data.slice(17, 20) : null, rear: data.slice(20, 23) };
}

function rearChassisHandles(data) {
    return { chassis: chassisHandles(data), joint: data[23], actuator: data[24] < 0 ? null : data[24] };
}

function rackHandles([link, guide, actuator]) {
    return { link, guide, actuator };
}

function rotaryHandles([link, hinge, actuator, x, y, z]) {
    return { link, hinge, actuator, draglink: [x, y, z] };
}

function pitmanHandles([link, arm, hinge, actuator, universal, idler]) {
    return { link, arm, hinge, actuator, universal, idler };
}

function rigidApi(wasm, gravity, { vehicleMounted = false, standalone = false, coupled, importedBodies } = {}) {
    const counts = coupled ?? { bodies: 0 };
    const id = (i) => {
        check(Number.isInteger(i) && i >= 0 && i < counts.bodies);
        return i;
    };
    function readBounds(size) {
        check(size === 6);
        const data = geometryResult(wasm, size);
        return { min: Array.from(data.slice(0,3)), max: Array.from(data.slice(3,6)) };
    }
    function sensorPose(width, height, position = [0, 0, 0], rotation = [1, 0, 0, 0], mount) {
        check(!vehicleMounted || mount === undefined);
        check([width, height].every(n => Number.isSafeInteger(n) && n > 0) && width * height <= 2 ** 21);
        check(rotation?.length === 4 && Array.from(rotation).every(Number.isFinite));
        return [...vector(position), ...rotation, mount === undefined ? (vehicleMounted ? -2 : -1) : id(mount)];
    }
    function lidarArgs({ width = 1, height = 1, fov = 0, minElevation = 0, maxElevation = 0,
                         near = 0, far = 100, position, rotation, mount, beam } = {}) {
        check([fov, minElevation, maxElevation, near, far].every(Number.isFinite));
        const args = [width, height, fov, minElevation, maxElevation, near, far,
            ...sensorPose(width, height, position, rotation, mount)];
        let returnsPerBeam = 1;
        if (beam !== undefined) {
            check(beam && typeof beam === "object" && !Array.isArray(beam));
            const { sampleRadius = 1, horizontal = 0.003, vertical = 0.003,
                shape = "rectangular", mode = "mean" } = beam;
            const shapeCode = ["rectangular", "elliptical"].indexOf(shape);
            const modeCode = ["mean", "first", "last", "strongest", "dual"].indexOf(mode);
            check(shapeCode >= 0 && modeCode >= 0);
            check([horizontal, vertical].every(x => Number.isFinite(x) && x >= 0 && x <= Math.PI));
            check(Number.isSafeInteger(sampleRadius) && sampleRadius > 0);
            check((2 * sampleRadius - 1) ** 2 * width * height <= 2 ** 21);
            returnsPerBeam = mode === "dual" ? 2 : 1;
            check(returnsPerBeam * width * height <= 2 ** 21);
            args.push(sampleRadius, horizontal, vertical, shapeCode, modeCode);
        }
        return { args, geometry: args.slice(0, 5), returnsPerBeam,
            multi: beam !== undefined, count: 6 * returnsPerBeam * width * height };
    }
    function cameraArgs({ width = 1, height = 1, fov = Math.PI / 2, near = 0, maxDepth = 100,
                          lens = "pinhole", radial = [0, 0, 0], position, rotation, mount }) {
        check([fov, near, maxDepth].every(Number.isFinite));
        const code = ["pinhole", "fov", "radial"].indexOf(lens);
        check(code >= 0);
        return [width, height, fov, near, maxDepth, code, ...vector(radial),
            ...sensorPose(width, height, position, rotation, mount)];
    }
    function camera(capture, { stride, depth, normal, label }, options = {}) {
        const args = cameraArgs(options);
        const [width, height] = args;
        if (label !== undefined) {
            const { labels } = options;
            check(Array.isArray(labels) && labels.length === counts.bodies);
            const pairs = new Float64Array(2 * counts.bodies);
            for (let i = 0; i < counts.bodies; i++) {
                const pair = labels[i];
                check(pair?.length === 2);
                pairs[2 * i] = index(pair[0], 65536);
                pairs[2 * i + 1] = index(pair[1], 65536);
            }
            writeVectors(wasm, wasm.mesh_values, pairs);
        }
        const size = capture(...args);
        check(size === width * height * stride);
        const data = geometryResult(wasm, size);
        const pixel = (column, row) => stride * (index(row, height) * width + index(column, width));
        const frame = { width, height, data };
        if (depth !== undefined) frame.depth = (column, row = 0) => data[pixel(column, row) + depth];
        if (normal !== undefined) frame.normal = (column, row = 0) => {
            const k = pixel(column, row) + normal;
            return [data[k], data[k + 1], data[k + 2]];
        };
        if (label !== undefined) frame.label = (column, row = 0) => {
            const k = pixel(column, row) + label;
            return [data[k], data[k + 1]];
        };
        return frame;
    }
    const coefficients = ["friction", "restitution", "stiffness", "damping"];
    const drive = (kind, a, b, first, second, target, limit = Infinity) => {
        check(Number.isFinite(target) && (limit === Infinity || Number.isFinite(limit)));
        const handle = wasm.drive_add(kind, id(a), id(b), ...vector(first), ...vector(second), target, limit);
        check(handle >= 0);
        return handle;
    };
    const zero = [0, 0, 0];
    const query = (i, kind, v) =>
        Array.from(geometryResult(wasm, wasm.body_query(id(i), kind, ...vector(v))));
    function motion(i, kind, point, velocity, acceleration) {
        const count = wasm.body_motion?.(id(i), kind, ...vector(point), ...vector(velocity), ...vector(acceleration));
        return Array.from(geometryResult(wasm, count));
    }
    function anchorReactions(read, handle) {
        const count = read?.(index(handle, wasm.joint_count()));
        check(count === 30);
        const values = Array.from(geometryResult(wasm, count));
        return [0, 15].map(i => ({
            anchor: values.slice(i, i + 3),
            force: values.slice(i + 3, i + 6),
            torque: values.slice(i + 6, i + 9),
            center: values.slice(i + 9, i + 12),
            centerTorque: values.slice(i + 12, i + 15),
        }));
    }
    function jointReaction(read, handle) {
        const count = read(index(handle, wasm.joint_count()));
        check(count === 6);
        const values = Array.from(geometryResult(wasm, count));
        return { force: values.slice(0, 3), torque: values.slice(3) };
    }
    const acceleration = i => query(i, 7, zero);
    const angularAcceleration = i => query(i, 8, zero);
    const readFrame = (body, kind, other = 0) => frameResult(wasm, wasm.moving_frame?.(id(body), kind, other));
    function setReference(body, kind, frame) {
        const { p, q, rest } = poseFields(frame);
        check(Object.keys(rest).length === 0 && wasm.set_body_reference?.(id(body), kind, ...p, ...q));
    }
    function manifoldPose(frame) {
        // Accept state() and movingFrame() snapshots as well as bare poses.
        const { p, q, rest } = poseFields(frame);
        for (const field of Object.keys(rest)) {
            check(["velocity", "angularVelocity", "acceleration", "angularAcceleration"].includes(field));
        }
        return [p, q];
    }
    // ChSprocketDoublePin parameters: "m113" or the named fields, in metres.
    function doublePinSprocketValues(sprocket) {
        if (sprocket === "m113") return [10, 0.2715, 0.0223, 0.2371, 0.0464, 0.242, 0.02];
        check(sprocket && typeof sprocket === "object");
        const { teeth, outerRadius, arcRadius, arcCenterHeight, arcCenterOffset, assemblyRadius,
            backlash, ...unknown } = sprocket;
        check(!Object.keys(unknown).length);
        return [teeth, outerRadius, arcRadius, arcCenterHeight, arcCenterOffset, assemblyRadius, backlash];
    }
    // ChTrackShoeDoublePin contact geometry: "m113" (one connector) or the named fields.
    function doublePinShoeValues(shoe) {
        if (shoe === "m113") return [0, 0.2781, 0.054, 0.02, 0.045, 0, 0.0375];
        check(shoe && typeof shoe === "object");
        const { topology, width, connectorLength, connectorRadius, guidePin, ...unknown } = shoe;
        check(!Object.keys(unknown).length && (topology === "oneConnector" || topology === "twoConnectors"));
        return [topology === "oneConnector" ? 0 : 1, width, connectorLength, connectorRadius, ...vector(guidePin)];
    }
    function contactInput(first, second, third, a, b) {
        writeVectors(wasm, wasm.mesh_values, vector(first), vector(second), vector(third),
            ...manifoldPose(a), ...manifoldPose(b));
    }
    function manifoldVectors(point, cached) {
        check(Object.prototype.toString.call(point) === "[object Object]");
        const { localA, localB, normalOnB, distance, ...unknown } = point;
        check(Object.keys(unknown).length === 0);
        if (cached || "distance" in point) check(Number.isFinite(distance));
        const vectors = [vector(localA), vector(localB), vector(normalOnB)];
        if (cached) vectors.push([distance]);
        return vectors;
    }
    function manifoldPoint(data, i = 0) {
        return { localA: data.slice(i, i + 3), localB: data.slice(i + 3, i + 6), normalOnB: data.slice(i + 6, i + 9) };
    }
    function triangleContact(query, options) {
        check(typeof query === "function" && Object.prototype.toString.call(options) === "[object Object]");
        const { triangle, meshFrame = {}, primitiveFrame = {}, half, cylinder = false, meshFirst = true,
            meshMargin = 0, primitiveMargin = 0, threshold = 0, ...unknown } = options;
        check(Object.keys(unknown).length === 0 && Array.isArray(triangle) && triangle.length === 3 &&
            typeof cylinder === "boolean" && typeof meshFirst === "boolean" &&
            [meshMargin, primitiveMargin, threshold].every(Number.isFinite));
        const dimensions = vector(half);
        contactInput(triangle[0], triangle[1], triangle[2], meshFrame, primitiveFrame);
        const size = query(...dimensions, cylinder, meshFirst, meshMargin, primitiveMargin, threshold);
        if (size === 0) return null;
        check(size === 10);
        const data = Array.from(geometryResult(wasm, size));
        return { pointA: data.slice(0, 3), pointB: data.slice(3, 6), normalOnB: data.slice(6, 9), distance: data[9] };
    }
    function transformFrame(body, kind, frame) {
        check(typeof wasm.moving_frame === "function");
        writeVectors(wasm, wasm.mesh_values, ...motionFields(frame));
        return readFrame(body, kind);
    }
    function proximityPairs(mode) {
        const count = wasm.collision_proximities?.(mode);
        check(Number.isInteger(count) && count >= 0 && count % 2 === 0);
        if (!count) return [];
        const data = geometryResult(wasm, count);
        return Array.from({length: count / 2}, (_, i) => [data[2*i], data[2*i+1]]);
    }
    function readContacts(count, stride, copy) {
        if (!count) return [];
        const data = copy ?? geometryResult(wasm, count);
        const xyz = start => Array.from(data.subarray(start, start + 3));
        return Array.from({ length: count / stride }, (_, i) => {
            const k = i * stride;
            const hit = { a: data[k], b: data[k + 1], depth: data[k + 2], effectiveRadius: data[k + 3],
                normal: xyz(k + 4), pointA: xyz(k + 7), pointB: xyz(k + 10) };
            if (stride === 19) {
                hit.force = xyz(k + 13);
                hit.torque = xyz(k + 16);
            }
            return hit;
        });
    }
    function bodyLoad(read, body, ...args) {
        check(typeof read === "function" && read(id(body), ...args) === 6);
        const data = Array.from(geometryResult(wasm, 6));
        return { force: data.slice(0, 3), torque: data.slice(3) };
    }
    const solverSelectors = new Map([
        ["bb-contact", wasm.set_bb_contact_solver],
        ["pjacobi", wasm.set_pjacobi_solver],
        ["chrono-psor", wasm.set_chrono_psor_solver],
        ["apgd", wasm.set_apgd_solver],
    ]);
    function setSweepSettings(write, options, defaultOmega) {
        check(Object.prototype.toString.call(options) === "[object Object]");
        const { maxIterations = 50, omega = defaultOmega, sharpness = 1, tolerance = 0, ...unknown } = options;
        check(Object.keys(unknown).length === 0);
        checkSweepSettings(maxIterations, omega, sharpness, tolerance);
        check(write?.(maxIterations, omega, sharpness, tolerance));
    }
    function sweepSettings(read) {
        check(read?.() === 4);
        const [maxIterations, omega, sharpness, tolerance] = geometryResult(wasm, 4);
        return { maxIterations, omega, sharpness, tolerance };
    }
    function sweepStats(read) {
        const count = read?.();
        if (count === 0) return null;
        check(count === 3);
        const [iterations, maxViolation, maxDelta] = geometryResult(wasm, count);
        return { iterations, maxViolation, maxDelta };
    }
    const set = (i, kind, v) => check(wasm.set_vector(id(i), kind, ...vector(v)));
    function installSteering(chassis, json, location, rotation, kind) {
        id(chassis);
        const point = vector(location);
        const q = vehicleRotation(rotation);
        writeText(wasm, json);
        const [install, length, bodies] = {
            rack: [wasm.steering_add, 3, 1],
            pitman: [wasm.pitman_arm_add, 6, 2],
            rotary: [wasm.rotary_arm_add, 6, 1],
        }[kind];
        const size = install(chassis, ...point, ...q);
        check(size === length);
        counts.bodies += bodies;
        return geometryResult(wasm, size);
    }
    const discMethods = ["single", "four-points", "envelope"];
    let registeredPair = null, registeredPoint = null, display = null, onProximity = null;
    function collisionLines(flags, normalScale = 1) {
        check(Number.isInteger(flags) && flags >= 0 && flags <= 7 && Number.isFinite(normalScale));
        const size = wasm.collision_lines(flags, normalScale);
        if (!size) return [];
        const data = geometryResult(wasm, size);
        const triple = k => Array.from(data.subarray(k,k+3));
        return Array.from({length:size/9}, (_,i) => {
            const k = 9*i;
            return {from:triple(k),to:triple(k+3),color:triple(k+6)};
        });
    }
    function reverseHit(hit) {
        return {...hit, a:hit.b, b:hit.a, pointA:hit.pointB, pointB:hit.pointA,
            normal:hit.normal.map(x=>-x)};
    }
    function manifoldData() {
        const values=geometryResult(wasm,wasm.contact_manifolds());
        const end=1+13*values[0];
        const rows=values.subarray(1,end);
        const hits=readContacts(rows.length,13,rows);
        const groups=[];
        for(let p=end;p<values.length;) {
            const a=values[p++], b=values[p++], count=values[p++];
            const indices=values.subarray(p,p+count);
            p+=count;
            const contacts=Array.from(indices,i=>hits[i].a===a ? hits[i] : reverseHit(hits[i]));
            groups.push({a,b,indices,contacts});
        }
        return {rows,hits,groups};
    }
    function runFiltered(dt, {broadphase, narrowphase, ...extra} = {}, registered) {
        check(Number.isFinite(dt) && dt > 0 && !Object.keys(extra).length);
        check(broadphase === undefined || typeof broadphase === "function");
        check(narrowphase === undefined || typeof narrowphase === "function");
        const time = wasm.time();
        const accept = result => {
            check(typeof result === "boolean");
            return result;
        };
        if (registered) {
            const {rows,hits,groups}=manifoldData();
            const mask=new Float64Array(hits.length);
            const changes=narrowphase ? new Float64Array(11*hits.length) : [];
            for (const {a,b,indices,contacts} of groups) {
                if (broadphase && !accept(broadphase(a,b))) continue;
                for (const [k,hit] of contacts.entries()) {
                    const index=indices[k];
                    if (narrowphase) {
                        const flip=hits[index].a!==a;
                        if (!accept(narrowphase(hit))) continue;
                        check(hit.a===a && hit.b===b && Number.isFinite(hit.depth)
                            && Number.isFinite(hit.effectiveRadius));
                        const row=flip ? reverseHit(hit) : hit;
                        changes.set([row.depth,row.effectiveRadius,...vector(row.normal),
                            ...vector(row.pointA),...vector(row.pointB)],11*index);
                    }
                    mask[index]=1;
                }
            }
            writeVectors(wasm, wasm.mesh_values, rows, mask, changes);
            check(wasm.step_filtered(dt, time, hits.length));
            return;
        }
        const size=wasm.contact_geometry();
        check(size >= 0 && size % 13 === 0);
        const rows = size ? geometryResult(wasm, size) : [];
        const hits = readContacts(size, 13, rows);
        const decisions = new Map();
        const mask = hits.map(hit => {
            const {a, b} = hit;
            const key = a < b ? a + "," + b : b + "," + a;
            if (!decisions.has(key)) {
                decisions.set(key, !broadphase || accept(broadphase(a, b)));
            }
            return Number(decisions.get(key) && (!narrowphase || accept(narrowphase(hit))));
        });
        writeVectors(wasm, wasm.mesh_values, rows, mask);
        check(wasm.step_filtered(dt, time, hits.length));
    }
    const reset = (g = [0, 0, 0]) => {
        check(wasm.reset(...vector(g)));
        registeredPair = registeredPoint = display = onProximity = null;
        counts.bodies = 0;
        counts.scanGeneration = {};
    };
    if (importedBodies === undefined) reset(gravity);
    else counts.bodies = importedBodies;
    return {
        ...(coupled ? {} : {
            reset,
            step(dt) {
                if (registeredPair || registeredPoint) {
                    runFiltered(dt, {
                        broadphase: registeredPair ?? undefined,
                        narrowphase: registeredPoint ?? undefined,
                    }, true);
                } else {
                    check(Number.isFinite(dt) && wasm.step(dt));
                }
            },
        }),
        ...loadApi(wasm, id),
        ...(standalone ? {
            // World reaction on the first body, about its anchor, by joint insertion index.
            hydraulicJointReaction(handle) {
                check(typeof wasm.hydraulic_joint_reaction === "function");
                return jointReaction(wasm.hydraulic_joint_reaction, handle);
            },
            // Linearized solve for hydraulic mounts, spherical and direct revolute joints.
            // Uses the previous input and cylinder kinematics.
            stepLinearizedHydraulics(dt, solver = "reduced") {
                check(Number.isFinite(dt) && dt > 0 && (solver === "reduced" || solver === "sparse-qr"));
                const advance = solver === "reduced" ? wasm.hydraulic_step_linearized : wasm.hydraulic_step_sparse_qr;
                check(advance?.(dt));
            },
            // Capture one world marker per joint at the initial pose. Hold
            // the returned local geometry alongside any world checkpoint.
            hydraulicMarkers(frames) {
                check(Array.isArray(frames) && frames.length <= 16 && wasm.hydraulic_markers);
                writeVectors(wasm, wasm.mesh_values, ...Array.from(frames, markerFields));
                const values = Array.from(geometryResult(wasm, wasm.hydraulic_markers()));
                const local = i => ({ position: values.slice(i, i + 3), rotation: values.slice(i + 3, i + 7) });
                const joints = Array.from(frames, (_, i) => [local(i * 14), local(i * 14 + 7)]);
                return { joints, lengths: values.slice(14 * frames.length) };
            },
            stepMarkerHydraulics(dt, markers) {
                const { pairs, lengths } = hydraulicMarkerData(dt, markers);
                writeVectors(wasm, wasm.mesh_values, ...pairs, lengths);
                check(wasm.hydraulic_step_markers?.(dt, pairs.length));
            },
            // One pure function of time or current sample per valve.
            // Only the attachment kinematics come from the previous step.
            stepCommandedHydraulics(dt, markers, inputs) {
                const { pairs, lengths } = hydraulicMarkerData(dt, markers);
                check(wasm.hydraulic_step_commanded && (Array.isArray(inputs) || ArrayBuffer.isView(inputs))
                    && inputs.length === lengths.length);
                const time = wasm.time();
                const commands = Array.from(inputs, v => typeof v === "function" ? v(time) : v);
                writeVectors(wasm, wasm.mesh_values, ...pairs, lengths, commands);
                check(wasm.hydraulic_step_commanded(dt, pairs.length, time));
            },
            // Implicit Euler for hydraulic mounts, spherical and direct revolute joints.
            stepImplicitHydraulics(dt, maxIterations = 50, tolerance = 1e-8) {
                check(Number.isFinite(dt) && dt > 0 && Number.isInteger(maxIterations)
                    && maxIterations > 0 && maxIterations <= 100000
                    && Number.isFinite(tolerance) && tolerance > 0);
                const count = wasm.hydraulic_step_implicit?.(dt, maxIterations, tolerance);
                check(count >= 0);
                return count;
            },
            // Exactly two unloaded swept meshes in zero gravity with scalar
            // BB NSC. Contact reports cover the final discrete substep only.
            stepMeshPair(dt, maxContactStep, maxSteps) {
                const size = meshStepSize(wasm.mesh_pair_step, dt, maxContactStep, maxSteps);
                const data = Array.from(rotatingSweepResult(wasm, size, size === 5 || size === 23 ? size : 36));
                return { steps: data[0], loadedSteps: data[1], impulse: data.slice(2, 5),
                    first: size === 5 ? null : meshImpactRecord(data.slice(5)) };
            },
            // Impulses on the higher body ID, ordered by substep then IDs.
            stepMeshGroup(dt, maxContactStep, maxSteps) {
                return advanceMeshGroup(wasm, wasm.mesh_group_step, dt, maxContactStep, maxSteps);
            },
            // Hold the applied world loads through all discrete substeps.
            // Accelerated motion has no uniform-velocity impact prediction.
            stepLoadedMeshGroup(dt, maxContactStep, maxSteps) {
                const { steps, impulses } = advanceMeshGroup(wasm, wasm.loaded_mesh_group_step,
                    dt, maxContactStep, maxSteps);
                return { steps, impulses };
            },
            // Sum contact impulses per body in world coordinates, including
            // lever arms about each substep's COM and direct contact couples.
            stepLoadedMeshGroupWithBalance(dt, maxContactStep, maxSteps) {
                return advanceMeshGroup(wasm, wasm.loaded_mesh_group_balance_step,
                    dt, maxContactStep, maxSteps, true);
            },
            collisionLines,
            registerVisualizationCallback(drawLine, normalScale = 1) {
                check((drawLine === null || typeof drawLine === "function")
                    && Number.isFinite(normalScale) && Number.isFinite(Math.fround(normalScale)));
                display = drawLine && {drawLine, normalScale, flags:0};
            },
            visualize(flags) {
                if (!display || flags === 0) return 0;
                check(Number.isInteger(flags) && flags >= 0 && flags <= 7);
                const mode = display.flags | flags;
                const lines = collisionLines(mode, display.normalScale);
                const {drawLine} = display;
                display.flags = mode;
                for (const {from,to,color} of lines) drawLine(from,to,color);
                return lines.length;
            },
            contactManifolds() {
                return manifoldData().groups.map(({a,b,contacts})=>({a,b,contacts}));
            },
            registerBroadphaseCallback(callback) {
                check(callback === null || typeof callback === "function");
                registeredPair = callback;
            },
            getBroadphaseCallback: () => registeredPair,
            registerNarrowphaseCallback(callback) {
                check(callback === null || typeof callback === "function");
                registeredPoint = callback;
            },
            getNarrowphaseCallback: () => registeredPoint,
            stepFiltered: (dt, options) => runFiltered(dt, options, false),
            ...rigidStateApi(wasm, counts),
            checkpoint: () => saveCheckpoint(wasm, 0),
            restore(bytes) {
                counts.bodies = loadCheckpoint(wasm, 0, bytes);
                registeredPair = registeredPoint = display = onProximity = null;
                counts.scanGeneration = {};
            },
        } : {}),
        get time() { return wasm.time(); },
        // The supplied pose places the chassis reference frame. Returned
        // frames and connector points are local to the body's principal axes.
        // Supply OBJ text in parts under the exact collision Filename.
        addChassis(json, options = {}) {
            check(options && typeof options === "object" && !Array.isArray(options));
            const { position = [0, 0, 0], rotation = [1, 0, 0, 0], speed = 0,
                fixed = false, omitContact = false, parts } = options;
            const p = vector(position);
            const q = vehicleRotation(rotation);
            check(Number.isFinite(speed) && typeof fixed === "boolean" && typeof omitContact === "boolean");
            check(!fixed || speed === 0);
            const add = parts === undefined ? wasm.chassis_add : wasm.chassis_add_with_parts;
            check(typeof add === "function");
            if (parts === undefined) writeText(wasm, json);
            else writePartCatalog(wasm, json, parts);
            const size = add(...p, ...q, speed, fixed, omitContact);
            check(size === 23);
            counts.bodies++;
            return chassisHandles(Array.from(geometryResult(wasm, size)));
        },
        // Align the rear chassis front connector with the parent's rear connector.
        addRearChassis(parent, rearJSON, connectorJSON) {
            const body = id(parent?.body);
            const p = vector(parent.reference?.position);
            const q = vehicleRotation(parent.reference.rotation);
            const rear = vector(parent.rear);
            check([rearJSON, connectorJSON].every(text => typeof text === "string" && text.length > 0));
            const encoder = new TextEncoder();
            const part = encoder.encode(rearJSON);
            writeBytes(wasm, part, encoder.encode(connectorJSON));
            const size = wasm.rear_chassis_add(body, ...p, ...q, ...rear, part.length);
            check(size === 25);
            const data = Array.from(geometryResult(wasm, size));
            counts.bodies++;
            return rearChassisHandles(data);
        },
        // Read-only single-pin M113. Travel deflects the arms and idler,
        // leaving the shoe chains at their assembled chassis-relative poses.
        m113Components(options = {}) {
            return m113Components(wasm, options);
        },
        // Read-only static track layout. "left" and "right" select M113 presets.
        // A positive missingDistance signals an open, undersized chain.
        singlePinTrack(spec) {
            const model = spec === "left" ? 1 : spec === "right" ? 2 : 0;
            if (!model) {
                check(spec && typeof spec === "object");
                const { count, sprocketRadius, idlerRadius, wheelRadius, pitch, height,
                    sprocket, idler, roadWheels, ...unknown } = spec;
                check(!Object.keys(unknown).length && Array.isArray(roadWheels)
                    && roadWheels.length >= 1 && roadWheels.length <= 4096);
                writeVectors(wasm, wasm.mesh_values,
                    [count, sprocketRadius, idlerRadius, wheelRadius, pitch, height],
                    vector(sprocket), vector(idler), ...Array.from(roadWheels, vector));
            }
            const data = Array.from(geometryResult(wasm, wasm.track_single_pin(model)));
            const count = (data.length - 6) / 10;
            check(Number.isInteger(count) && count > 0);
            const shoes = Array.from({ length: count }, (_, i) => {
                const j = 3 + i * 7;
                return { position: data.slice(j, j + 3), orientation: data.slice(j + 3, j + 7) };
            });
            const start = 3 + count * 7;
            const pins = Array.from({ length: count + 1 }, (_, i) =>
                data.slice(start + i * 3, start + i * 3 + 3));
            return { ccw: Boolean(data[0]), missingDistance: data[1], closureError: data[2], shoes, pins };
        },
        // Raw ChSprocketSinglePin callback candidates, including positive gaps.
        // A is the gear and B the shoe. A guide hit uses the lateral pin.
        m113SprocketContacts(gear, shoe, lateral = true) {
            check(typeof lateral === "boolean");
            writeVectors(wasm, wasm.mesh_values, ...manifoldPose(gear), ...manifoldPose(shoe));
            const data = Array.from(geometryResult(wasm, wasm.track_m113_contacts(lateral)));
            check(data.length === 1 + 12 * data[0]);
            return Array.from({ length: data[0] }, (_, i) => {
                const j = 1 + 12 * i;
                return { guide: Boolean(data[j]), depth: data[j + 1], effectiveRadius: data[j + 2],
                    normal: data.slice(j + 3, j + 6), pointA: data.slice(j + 6, j + 9), pointB: data.slice(j + 9, j + 12) };
            });
        },
        // Four points per tooth in the XY drawing plane; a CCW arc joins points 1 and 2.
        m113SprocketProfile() {
            const data = Array.from(geometryResult(wasm, wasm.track_m113_profile()));
            check(data.length === 130);
            return Array.from({ length: 10 }, (_, i) => {
                const j = 13 * i;
                const points = Array.from({ length: 4 }, (_, k) => data.slice(j + k * 2, j + k * 2 + 2));
                return { points, center: data.slice(j + 8, j + 10), radius: data[j + 10],
                    angles: data.slice(j + 11, j + 13) };
            });
        },
        // Read-only double-pin track layout. "left" and "right" select the M113
        // one-connector tracks. A custom spec names count, topology
        // ("oneConnector" or "twoConnectors"), teeth, sprocketRadius (assembly
        // radius), idlerRadius, wheelRadius, shoeLength, connectorLength, width,
        // height, sprocket, idler and roadWheels. Each shoe has the poses of its
        // shoe and connector bodies and four pin locations. A positive
        // missingDistance signals an open, undersized chain. A one-connector
        // shoe repeats its connector as connectorRight.
        doublePinTrack(spec) {
            const model = spec === "left" ? 1 : spec === "right" ? 2 : 0;
            if (!model) {
                check(spec && typeof spec === "object");
                const { count, topology, teeth, sprocketRadius, idlerRadius, wheelRadius, shoeLength,
                    connectorLength, width, height, sprocket, idler, roadWheels, ...unknown } = spec;
                check(!Object.keys(unknown).length && Array.isArray(roadWheels)
                    && roadWheels.length >= 1 && roadWheels.length <= 4096
                    && (topology === "oneConnector" || topology === "twoConnectors"));
                writeVectors(wasm, wasm.mesh_values,
                    [count, topology === "oneConnector" ? 0 : 1, teeth, sprocketRadius, idlerRadius,
                        wheelRadius, shoeLength, connectorLength, width, height],
                    vector(sprocket), vector(idler), ...Array.from(roadWheels, vector));
            }
            const data = Array.from(geometryResult(wasm, wasm.track_double_pin(model)));
            const count = (data.length - 3) / 33;
            check(Number.isInteger(count) && count > 0);
            const body = j => ({ position: data.slice(j, j + 3), orientation: data.slice(j + 3, j + 7) });
            const shoes = Array.from({ length: count }, (_, i) => {
                const j = 3 + i * 33;
                return { shoe: body(j), connectorLeft: body(j + 7), connectorRight: body(j + 14),
                    pins: { shoeLeft: data.slice(j + 21, j + 24), shoeRight: data.slice(j + 24, j + 27),
                        nextLeft: data.slice(j + 27, j + 30), nextRight: data.slice(j + 30, j + 33) } };
            });
            return { ccw: Boolean(data[0]), missingDistance: data[1], closureError: data[2], shoes };
        },
        // Joint kinds of Connect for a shoe: [shoe to connector, connector to next shoe].
        // Without bushing data, only a one-connector shoe is valid and its first shoe
        // uses a spherical and a universal joint. Others use revolutes.
        doublePinJoints(topology, bushings, index) {
            check(topology === "oneConnector" || topology === "twoConnectors");
            check(typeof bushings === "boolean" && Number.isInteger(index) && index >= 0 && index < 2 ** 32);
            const code = wasm.track_double_pin_joints(topology === "oneConnector" ? 0 : 1, Number(bushings), index);
            if (code === 0) return null;
            const kinds = ["revolute", "spherical", "universal"];
            return [kinds[Math.floor((code - 1) / 3)], kinds[(code - 1) % 3]];
        },
        // Trailing arm of a Chrono Rotational- or TranslationalDamperSuspension
        // file placed on a chassis pose at a suspension location in the chassis
        // frame. The arm frame has x along the chassis and wheel pins.
        trackDamperSuspension(json, chassis, location) {
            check(typeof json === "string" && json.length > 0);
            writeText(wasm, json);
            writeVectors(wasm, wasm.mesh_values, ...manifoldPose(chassis), vector(location));
            const d = Array.from(geometryResult(wasm, wasm.track_damper_arm()));
            check(d.length === 34);
            const pose = j => ({ position: d.slice(j, j + 3), orientation: d.slice(j + 3, j + 7) });
            const translational = d[0] === 1;
            return { template: translational ? "TranslationalDamperSuspension" : "RotationalDamperSuspension",
                arm: pose(1), chassisPin: d.slice(8, 11), wheelPin: d.slice(11, 14), joint: pose(14),
                shock: translational ? { chassis: d.slice(21, 24), arm: d.slice(24, 27), length: d[27] } : null,
                armMass: d[28], armInertia: d.slice(29, 32), restAngle: d[32], preload: d[33] };
        },
        // Torque of the torsional spring and the shock load (torque, or force for a
        // translational shock) at a carrier angle and the rates of the angle and the
        // shock length. N·m, N, rad and rad/s.
        trackDamperLoads(json, angle, angleRate = 0, shockRate = 0) {
            check(typeof json === "string" && json.length > 0);
            writeText(wasm, json);
            writeVectors(wasm, wasm.mesh_values, [angle, angleRate, shockRate]);
            const [springTorque, shock] = geometryResult(wasm, wasm.track_damper_loads());
            return { springTorque, shock };
        },
        // Carrier of a Chrono DistanceIdler or TranslationalIdler file placed on a
        // chassis pose at an idler location in the chassis frame. The tensioner
        // points are the arm and carrier points of a distance idler, and the chassis
        // and carrier points of a translational idler.
        trackIdler(json, chassis, location) {
            check(typeof json === "string" && json.length > 0);
            writeText(wasm, json);
            writeVectors(wasm, wasm.mesh_values, ...manifoldPose(chassis), vector(location));
            const d = Array.from(geometryResult(wasm, wasm.track_idler_pose()));
            check(d.length === 32);
            const pose = j => ({ position: d.slice(j, j + 3), orientation: d.slice(j + 3, j + 7) });
            const distance = d[0] === 1;
            return { template: distance ? "DistanceIdler" : "TranslationalIdler",
                carrier: pose(1), wheel: d.slice(8, 11), joint: pose(11),
                tensioner: { points: [d.slice(18, 21), d.slice(21, 24)], length: d[24],
                    ...(distance ? { time: d[30], distance: d[31] } : { freeLength: d[30], preload: d[31] }) },
                carrierMass: d[25], carrierInertia: d.slice(26, 29), pitchAngle: d[29] };
        },
        // Force of the spring tensioner of a translational idler at a length and a
        // rate of length, in N, m and m/s. A positive force pushes the points apart.
        trackIdlerTension(json, length, rate = 0) {
            check(typeof json === "string" && json.length > 0);
            writeText(wasm, json);
            writeVectors(wasm, wasm.mesh_values, [length, rate]);
            const [force] = geometryResult(wasm, wasm.track_idler_tension());
            return force;
        },
        // Target distance in m of the linear actuator of a distance idler at time t
        // in s, ramping linearly from the assembled distance to the final distance.
        trackIdlerExtension(json, initial, t) {
            check(typeof json === "string" && json.length > 0);
            writeText(wasm, json);
            writeVectors(wasm, wasm.mesh_values, [initial, t]);
            const [distance] = geometryResult(wasm, wasm.track_idler_extension());
            return distance;
        },
        // Track wheel of a Chrono DoubleTrackWheel or SingleTrackWheel file placed on
        // a chassis pose at a wheel location in the chassis frame. The cylinders are
        // the contact shapes in the world frame, with their axis along the local z axis
        // of each pose.
        trackWheel(json, chassis, location) {
            check(typeof json === "string" && json.length > 0);
            writeText(wasm, json);
            writeVectors(wasm, wasm.mesh_values, ...manifoldPose(chassis), vector(location));
            const d = Array.from(geometryResult(wasm, wasm.track_wheel()));
            check(d.length >= 25 && d.length === 25 + 9 * d[24]);
            const pose = j => ({ position: d.slice(j, j + 3), orientation: d.slice(j + 3, j + 7) });
            return { template: d[0] === 1 ? "DoubleTrackWheel" : "SingleTrackWheel",
                radius: d[1], width: d[2], gap: d[3], mass: d[4], inertia: d.slice(5, 8),
                friction: d[8], restitution: d[9], wheel: pose(10), joint: pose(17),
                cylinders: Array.from({ length: d[24] }, (_, n) =>
                    ({ ...pose(25 + 9 * n), radius: d[32 + 9 * n], height: d[33 + 9 * n] })) };
        },
        // Seven pieces per tooth of a ChSprocketDoublePin gear outline, clockwise.
        // An arc keeps the angles that Chrono stores, without wrapping.
        doublePinSprocketProfile(sprocket = "m113") {
            writeVectors(wasm, wasm.mesh_values, doublePinSprocketValues(sprocket));
            const data = Array.from(geometryResult(wasm, wasm.track_double_pin_profile()));
            check(data.length % 8 === 0);
            return Array.from({ length: data.length / 8 }, (_, i) => {
                const j = 8 * i;
                return data[j] === 0
                    ? { type: "segment", start: data.slice(j + 1, j + 4), end: data.slice(j + 4, j + 7) }
                    : { type: "arc", origin: data.slice(j + 1, j + 4), radius: data[j + 4],
                        angle1: data[j + 5], angle2: data[j + 6], counterclockwise: Boolean(data[j + 7]) };
            });
        },
        // Raw SprocketDoublePinContactCB candidates in callback order. A is the gear.
        // The right concave arc is tested between its true end points; Chrono's
        // compiled callback never reports it (feature "arcRight"). bodies holds the
        // poses of shoe, connectorLeft and, for two connectors, connectorRight.
        doublePinSprocketContacts(sprocket, shoe, gear, bodies, lateral = true) {
            check(typeof lateral === "boolean" && bodies && typeof bodies === "object");
            const { shoe: shoeBody, connectorLeft, connectorRight = connectorLeft, ...unknown } = bodies;
            check(!Object.keys(unknown).length);
            writeVectors(wasm, wasm.mesh_values, doublePinSprocketValues(sprocket), doublePinShoeValues(shoe),
                ...[gear, shoeBody, connectorLeft, connectorRight].flatMap(manifoldPose));
            const data = Array.from(geometryResult(wasm, wasm.track_double_pin_contacts(lateral)));
            check(data.length === 1 + 12 * data[0]);
            const features = ["arcLeft", "arcRight", "segmentLeft", "segmentRight", "segmentBottom", "guidePin"];
            return Array.from({ length: data[0] }, (_, i) => {
                const j = 1 + 12 * i;
                return { feature: features[data[j]], guide: data[j] === 5, depth: data[j + 1],
                    effectiveRadius: data[j + 2], normal: data.slice(j + 3, j + 6),
                    pointA: data.slice(j + 6, j + 9), pointB: data.slice(j + 9, j + 12) };
            });
        },
        // Local Z is the axis. Height spans the flat faces of a cylinder
        // or the centers of the two hemispheres of a capsule.
        // Explicit principal moments override any shape defaults. Mesh
        // vertices are local to the body and default to unit moments.
        // For a mesh with inertiaXY = [xy,xz,yz], inertia is the diagonal
        // in the supplied reference axes. Entries use their actual matrix
        // signs. state() returns the principal pose, referenceFrame() the mesh.
        // A positive mesh.sweepRadius enables contact with other meshes.
        addBody({ mass = 1, position = [0, 0, 0], fixed = false, radius = 0,
            box, capsule, cylinder, mesh, inertia, inertiaXY } = {}) {
            if (inertiaXY !== undefined) check(mesh !== undefined && inertia !== undefined);
            check(Number.isFinite(mass) && Number.isFinite(1 / mass) && Number.isFinite(radius) && typeof fixed === "boolean");
            const p = vector(position);
            const moments = inertia === undefined ? undefined : vector(inertia);
            if (moments) check(moments.every(x => x > 0 && Number.isFinite(1 / x)));
            let i;
            if (mesh !== undefined) {
                check(radius === 0 && box === undefined && capsule === undefined && cylinder === undefined);
                const meshMoments = moments ?? [1, 1, 1];
                const { nv, nt, data } = indexedMesh(mesh, 2 ** 16);
                const { sweepRadius = 0 } = mesh;
                check(Number.isFinite(sweepRadius) && sweepRadius >= 0);
                const add = inertiaXY !== undefined ? wasm.add_mesh_body_tensor
                    : sweepRadius === 0 ? wasm.add_mesh_body : wasm.add_mesh_body_with_sweep;
                check(typeof add === "function");
                const args = [mass, ...p, fixed, ...meshMoments, nv, nt];
                if (inertiaXY !== undefined) args.push(sweepRadius, ...vector(inertiaXY));
                else if (sweepRadius > 0) args.push(sweepRadius);
                writeVectors(wasm, wasm.mesh_values, ...data);
                i = add(...args);
            } else if (capsule !== undefined || cylinder !== undefined) {
                check(radius === 0 && box === undefined && (capsule === undefined || cylinder === undefined));
                const dimensions = cylinder === undefined ? capsule : cylinder;
                const add = cylinder === undefined ? wasm.add_capsule : wasm.add_cylinder;
                check(typeof add === "function" && dimensions?.length === 2);
                const r = dimensions[0], h = dimensions[1];
                check(Number.isFinite(r) && Number.isFinite(h));
                i = add(mass, ...p, fixed, r, h);
            } else if (box !== undefined) {
                check(radius === 0);
                i = wasm.add_box(mass, ...p, fixed, ...vector(box));
            } else {
                i = wasm.add_body(mass, ...p, fixed, radius);
            }
            check(i >= 0);
            if (mesh === undefined && moments) check(wasm.set_vector(i, 4, ...moments));
            counts.bodies++;
            return i;
        },
        state(i) {
            id(i);
            const read = (start, n = 3) => Array.from({ length: n }, (_, j) => wasm.state(i, start + j));
            return { position: read(0), velocity: read(3), orientation: read(6, 4), angularVelocity: read(10) };
        },
        // The wheel center is offset along the spindle's local Y axis in metres.
        addWheel(spindle, wheelJSON, tireJSON = undefined, offset = 0) {
            id(spindle);
            check(Number.isFinite(offset));
            const hasTire = tireJSON !== undefined;
            writeText(wasm, wheelJSON);
            check(wasm.wheel_stage());
            if (hasTire) writeText(wasm, tireJSON);
            const handle = wasm.wheel_add(spindle, offset, hasTire);
            check(handle >= 0);
            return handle;
        },
        // Add a TMeasy tire to a bare wheel, including a vehicle assembly rim.
        fitTMeasy(handle, tireJSON) {
            writeText(wasm, tireJSON);
            check(wasm.wheel_fit_tmeasy(index(handle, 2 ** 31)));
        },
        // Mount a Pac89, Pac02 or TMsimple tire (the JSON Template selects the
        // model) on a wheel. A Pac02 description with a TIR Specification File
        // needs the text of that file in `tir`. `side` ("left" or "right") picks
        // the mirroring of an asymmetric Pac02 tire. `compiledQuirks` selects the Pac02
        // library as built instead of the documented behaviour.
        addHandlingWheel(spindle, wheelJSON, tireJSON, { offset = 0, side = "left", tir, compiledQuirks = false } = {}) {
            id(spindle);
            check(Number.isFinite(offset) && (side === "left" || side === "right"));
            writeText(wasm, wheelJSON);
            check(wasm.wheel_stage());
            if (tir !== undefined) {
                writeText(wasm, tir);
                check(wasm.wheel_stage_tir());
            }
            writeText(wasm, tireJSON);
            const handle = wasm.wheel_add_handling(spindle, offset, (side === "right") | (compiledQuirks ? 2 : 0));
            check(handle >= 0);
            return handle;
        },
        // Mount a RigidTire. The tire becomes a cylinder, or the triangle mesh given as
        // Wavefront text in `mesh` when the description has a Contact Mesh section, on the
        // spindle. The contact solver then makes the wheel load, so wheelState reports no
        // force. `compiledQuirks` places the cylinder as the compiled C++ does.
        addRigidWheel(spindle, wheelJSON, tireJSON, { offset = 0, mesh, compiledQuirks = false } = {}) {
            id(spindle);
            check(Number.isFinite(offset));
            writeText(wasm, wheelJSON);
            check(wasm.wheel_stage());
            if (mesh !== undefined) {
                writeText(wasm, mesh);
                check(wasm.wheel_stage_mesh());
            }
            writeText(wasm, tireJSON);
            const handle = wasm.wheel_add_rigid(spindle, offset, compiledQuirks ? 1 : 0);
            check(handle >= 0);
            return handle;
        },
        // Fit a handling tire to a bare wheel, e.g. a vehicle assembly rim.
        fitHandling(handle, tireJSON, { side = "left", tir, compiledQuirks = false } = {}) {
            check(side === "left" || side === "right");
            if (tir !== undefined) {
                writeText(wasm, tir);
                check(wasm.wheel_stage_tir());
            }
            writeText(wasm, tireJSON);
            check(wasm.wheel_fit_handling(index(handle, 2 ** 31), (side === "right") | (compiledQuirks ? 2 : 0)));
        },
        // Committed longitudinal and lateral bristle deflections of a handling tire, in metres.
        handlingBristles(handle) {
            check(wasm.wheel_handling_bristles(index(handle, 2 ** 31)) === 2);
            return Array.from(geometryResult(wasm, 2));
        },
        // Slip, radius and camber of a handling tire at the current state, in
        // radians and metres. `loaded` is false for an overlap without vertical load.
        handlingKinematics(handle) {
            const size = wasm.wheel_handling_kinematics(index(handle, 2 ** 31));
            check(size === 10);
            const [hit, loaded, depth, effectiveRadius, omega, internalSlip, internalAngle, slipAngle, camber,
                longitudinalSlip] = geometryResult(wasm, size);
            return { inContact: hit === 1, loaded: loaded === 1, depth, effectiveRadius, omega, internalSlip,
                internalAngle, slipAngle, camber, longitudinalSlip };
        },
        // TMeasy vertical law in SI units. The spring coefficients multiply
        // depth and depth². Only the handling curves use maximumLoad.
        tmeasyVertical(handle) {
            check(wasm.wheel_tmeasy_vertical(index(handle, 2 ** 31)) === 8);
            const [full, nominalLoad, maximumLoad, linear, quadratic, damping, bottomRadius, bottomStiffness]
                = geometryResult(wasm, 8);
            return { full: full === 1, nominalLoad, maximumLoad, stiffness: [linear, quadratic],
                damping, bottomRadius, bottomStiffness };
        },
        // Committed longitudinal and lateral tread deflections in metres.
        tmeasyBristles(handle) {
            check(wasm.wheel_tmeasy_bristles(index(handle, 2 ** 31)) === 2);
            return Array.from(geometryResult(wasm, 2));
        },
        setWheelRoad(handle, point = [0, 0, 0], normal = [0, 0, 1], friction = 0.8) {
            check(Number.isFinite(friction) && friction >= 0);
            check(wasm.wheel_road(index(handle, 2 ** 31), ...vector(point), ...vector(normal), friction));
        },
        // Resume sampling the shared terrain after a per-wheel road override.
        useWheelTerrain(handle) {
            check(wasm.wheel_use_terrain(index(handle, 2 ** 31)));
        },
        resetWheelTerrain(height = 0, friction = 0.8) {
            check([height, friction].every(Number.isFinite) && wasm.wheel_terrain_flat(height, friction));
        },
        addWheelPlane(point, normal, friction = 0.8) {
            check(Number.isFinite(friction) && wasm.wheel_terrain_plane(...vector(point), ...vector(normal), friction));
        },
        addWheelPatch(center, length, width, friction = 0.8, rotation = [1, 0, 0, 0]) {
            check(rotation?.length === 4 && Array.from(rotation).every(Number.isFinite));
            check([length, width, friction].every(Number.isFinite));
            check(wasm.wheel_terrain_patch(...vector(center), ...rotation, length, width, friction));
        },
        addWheelHeightfield(center, length, width, friction, columns, heights) {
            addTerrainGrid(wasm, wasm.wheel_terrain_grid, center, length, width, friction, columns, heights);
        },
        // NRMM obstacle on a level road extending along +X. Mounds use
        // the full length, trenches use the bottom length. Units are metres.
        addWheelObstacle(origin, approachDegrees, length, relief, friction = 0.8) {
            check([approachDegrees, length, relief, friction].every(Number.isFinite));
            const size = wasm.wheel_terrain_obstacle(...vector(origin), approachDegrees, length, relief, friction);
            check(size === 2);
            const [endX, effectiveLength] = geometryResult(wasm, size);
            return { endX, effectiveLength };
        },
        wheelTerrain(x, y) {
            return sampleTerrain(wasm, wasm.wheel_terrain_sample, x, y);
        },
        // Select the geometry sampler on a mounted Fiala or TMeasy tire.
        setWheelDiscMethod(handle, method) {
            const kind = discMethods.indexOf(method);
            check(kind >= 0 && wasm.wheel_set_disc_method(index(handle, 2 ** 31), kind));
        },
        wheelDiscMethod(handle) {
            const method = discMethods[wasm.wheel_disc_method(index(handle, 2 ** 31))];
            check(method !== undefined);
            return method;
        },
        // Probe shared terrain with a tire disc. The axle is a unit world vector.
        discTerrainContact(center, axle, radius, width, method = "single") {
            const kind = discMethods.indexOf(method);
            check(kind >= 0 && [radius, width].every(Number.isFinite));
            const size = wasm.disc_terrain_contact(...vector(center), ...vector(axle), radius, width, kind);
            if (size === 0) return null;
            check(size === 11);
            const data = Array.from(geometryResult(wasm, size));
            return { depth: data[0], friction: data[1], point: data.slice(2, 5),
                normal: data.slice(5, 8), forward: data.slice(8, 11) };
        },
        // Center position, relative velocity and hub yaw in the mount REF frame.
        // Camber follows ChWheelTestRig and uses the world vertical. Angles in radians.
        wheelAlignment(handle, mount) {
            const size = wasm.wheel_alignment(index(handle, 2 ** 31), id(mount));
            check(size === 8);
            const data = Array.from(geometryResult(wasm, size));
            return { position: data.slice(0, 3), velocity: data.slice(3, 6), yaw: data[6], camber: data[7] };
        },
        // Current TMeasy rolling slip and geometry without advancing bristles.
        // Geometric overlap may have zero damped force. Angles in radians.
        tmeasyKinematics(handle) {
            const size = wasm.wheel_tmeasy_kinematics(index(handle, 2 ** 31));
            // ChTire uses the previous effective radius for longitudinalSlip,
            // while the force law uses this step's radius for internalSlip.
            check(size === 8 || size === 9);
            const [hit, depth, effectiveRadius, omega, internalSlip, internalAngle, slipAngle, camber, longitudinalSlip] =
                geometryResult(wasm, size);
            return { inContact: hit === 1, depth, effectiveRadius, omega, internalSlip, internalAngle, slipAngle,
                camber, longitudinalSlip };
        },
        // Raw ChTire nominal slip, including its retained heading in flight.
        // tmeasyKinematics().longitudinalSlip stays zero without contact.
        tmeasyReportedSlip(handle) {
            const slip = wasm.wheel_tmeasy_reported_slip(index(handle, 2 ** 31));
            check(Number.isFinite(slip));
            return slip;
        },
        // Mounted Fiala kinematics. Longitudinal slip uses the unloaded radius,
        // internal slip uses the loaded radius. Angles in radians. All values
        // are zero when clear of the road. Invalid handles and models throw.
        fialaKinematics(handle) {
            const size = wasm.wheel_fiala_kinematics(index(handle, 2 ** 31));
            check(size === 6);
            const [hit, longitudinalSlip, slipAngle, camber, internalSlip, internalAngle] =
                geometryResult(wasm, size);
            return { inContact: hit === 1, longitudinalSlip, slipAngle, camber, internalSlip, internalAngle };
        },
        // Instantaneous world-frame tire loads at the wheel center.
        wheelState(handle) {
            const size = wasm.wheel_state(index(handle, 2 ** 31));
            check(size === 21);
            const data = Array.from(geometryResult(wasm, size));
            return {
                position: data.slice(0, 3), orientation: data.slice(3, 7),
                velocity: data.slice(7, 10), angularVelocity: data.slice(10, 13),
                omega: data[13], depth: data[14], force: data.slice(15, 18), moment: data.slice(18, 21),
            };
        },
        setJointSolver(name) {
            if (name === "psor" || name === "bb") {
                wasm.set_solver(name === "bb");
                return;
            }
            const select = solverSelectors.get(name);
            check(typeof select === "function");
            select();
        },
        // Configure projected solvers without switching the active solver.
        setApgdSettings(options = {}) {
            check(Object.prototype.toString.call(options) === "[object Object]");
            const { maxIterations = 50, tolerance = 0, ...unknown } = options;
            check(Object.keys(unknown).length === 0);
            checkProjectedSettings(maxIterations, tolerance);
            check(wasm.set_apgd_settings?.(maxIterations, tolerance));
        },
        apgdSettings() {
            check(wasm.apgd_settings?.() === 2);
            const [maxIterations, tolerance] = geometryResult(wasm, 2);
            return { maxIterations, tolerance };
        },
        setJacobiSettings(options = {}) {
            setSweepSettings(wasm.set_jacobi_settings, options, 0.2);
        },
        jacobiSettings: () => sweepSettings(wasm.jacobi_settings),
        setChronoPsorSettings(options = {}) {
            setSweepSettings(wasm.set_chrono_psor_settings, options, 1);
        },
        chronoPsorSettings: () => sweepSettings(wasm.chrono_psor_settings),
        setMeshContactMode(name) {
            const mode = meshContactModes.indexOf(name);
            check(mode >= 0 && wasm.set_mesh_contact_mode?.(mode));
        },
        meshContactMode() {
            const mode = wasm.mesh_contact_mode?.();
            check(Number.isInteger(mode) && mode >= 0 && mode < meshContactModes.length);
            return meshContactModes[mode];
        },
        setOrientation(i, q) {
            check(q?.length === 4 && Array.from(q).every(Number.isFinite));
            check(wasm.orientation(id(i), ...q));
        },
        // Change the body's fixed status in place, preserving its stored motion.
        setFixed(body, fixed) {
            check(typeof fixed === "boolean" && wasm.body_set_fixed?.(id(body), fixed));
        },
        setVelocity: (i, v) => set(i, 0, v),
        setAngularVelocity: (i, v) => set(i, 1, v),
        setAcceleration: (i, v) => set(i, 6, v),
        setAngularAcceleration: (i, v) => set(i, 7, v),
        acceleration,
        angularAcceleration,
        // Limits on speed magnitudes (m/s and rad/s) are stored as float32.
        // Configure them here, then call clampSpeed for an immediate update.
        setSpeedLimits(body, options = {}) {
            check(Object.prototype.toString.call(options) === "[object Object]");
            const { enabled = true, linear = 0.5, angular = Math.fround(2 * Math.PI), ...unknown } = options;
            check(Object.keys(unknown).length === 0 && typeof enabled === "boolean" &&
                Number.isFinite(linear) && Number.isFinite(angular));
            check(wasm.set_speed_limits?.(id(body), enabled, linear, angular));
        },
        speedLimits(body) {
            check(wasm.speed_limits?.(id(body)) === 3);
            const [enabled, linear, angular] = geometryResult(wasm, 3);
            return { enabled: Boolean(enabled), linear, angular };
        },
        clampSpeed(body) {
            check(wasm.clamp_speed?.(id(body)));
        },
        setUseGyroTorque(body, enabled) {
            check(typeof enabled === "boolean" && wasm.set_use_gyro_torque?.(id(body), enabled));
        },
        usesGyroTorque(body) {
            const enabled = wasm.uses_gyro_torque?.(id(body));
            check(enabled === 0 || enabled === 1);
            return Boolean(enabled);
        },
        applyForce: (i, v) => set(i, 2, v),
        applyTorque: (i, v) => set(i, 3, v),
        setInertia: (i, v) => set(i, 4, v),
        clearLoads: (i) => set(i, 5, [0, 0, 0]),
        // Accumulators persist until emptied. Entry indices belong to one body.
        addAccumulator(body) {
            const slot = wasm.add_accumulator?.(id(body));
            check(slot >= 0);
            return slot;
        },
        accumulatorCount(body) {
            const count = wasm.accumulator_count?.(id(body));
            check(count >= 0);
            return count;
        },
        emptyAccumulator(body, slot) {
            check(wasm.empty_accumulator?.(id(body), index(slot, 2 ** 32)));
        },
        // A local force and its point are both expressed in the body frame.
        accumulateForce(body, slot, force, point, local = false) {
            check(typeof local === "boolean");
            check(wasm.accumulate_force?.(id(body), index(slot, 2 ** 32), ...vector(force), ...vector(point), local));
        },
        // Both arguments are local. Use the saved ChFrame matrix directly.
        accumulateFrameForce(body, slot, force, point) {
            check(wasm.accumulate_frame_force?.(id(body), index(slot, 2 ** 32), ...vector(force), ...vector(point)));
        },
        accumulateTorque(body, slot, torque, local = false) {
            check(typeof local === "boolean");
            check(wasm.accumulate_torque?.(id(body), index(slot, 2 ** 32), ...vector(torque), local));
        },
        // Chrono stores the force in world axes and the torque in body axes.
        accumulator: (body, slot) => bodyLoad(wasm.accumulator, body, index(slot, 2 ** 32)),
        addSpring(a, b, length, stiffness, damping) {
            check([length, stiffness, damping].every(Number.isFinite));
            const handle = wasm.spring_count();
            check(wasm.spring(id(a), id(b), length, stiffness, damping));
            return handle;
        },
        // Local attachment points, with the spring-damper law supplied as JSON.
        addTsda(a, b, localA, localB, json) {
            const anchors = [...vector(localA), ...vector(localB)];
            writeText(wasm, json);
            const handle = wasm.tsda_add(id(a), id(b), ...anchors);
            check(handle >= 0);
            return handle;
        },
        springState(handle) {
            const size = wasm.spring_state(index(handle, wasm.spring_count()));
            check(size === 3);
            const [length, velocity, force] = geometryResult(wasm, size);
            return { length, velocity, force };
        },
        addHydraulic(a, b, { anchorA = [0, 0, 0], anchorB = [0, 0, 0], ...config } = {}) {
            const params = hydraulicConfig(wasm, config);
            const anchors = [...vector(anchorA), ...vector(anchorB)];
            const input = hydraulicInput(wasm);
            input.set(params);
            // The rigid system derives stroke and speed from the anchor motion.
            input.fill(0, 26);
            const handle = wasm.hydraulic_add(id(a), id(b), ...anchors);
            check(handle >= 0);
            return handle;
        },
        setHydraulicCommand(handle, command) {
            check(Number.isFinite(command) && wasm.hydraulic_command(index(handle, 2 ** 31), command));
        },
        // Scatter external pressure states before the first appliedLoad query.
        setHydraulicState(handle, state) {
            check(state && typeof state === "object" && Number.isFinite(state.spool));
            check(wasm.hydraulic_set_state?.(index(handle, 2 ** 31), state.spool, ...vector(state.pressure)));
        },
        hydraulicState(handle) {
            check(wasm.hydraulic_state(index(handle, 2 ** 31)));
            const data = hydraulicInput(wasm);
            return { spool: data[22], pressure: Array.from(data.subarray(23, 26)),
                stroke: data[26], speed: data[27], force: data[28] };
        },
        // World forces and moments from one cylinder, including fixed supports.
        hydraulicWrench(handle) {
            check(wasm.hydraulic_wrench?.(index(handle, 2 ** 31)) === 23);
            const data = Array.from(geometryResult(wasm, 23));
            const [bodyA, bodyB, axialForce, stroke, speed] = data;
            const v = i => data.slice(i, i + 3);
            return { bodyA, bodyB, axialForce, stroke, speed, pointA: v(5), pointB: v(8),
                forceA: v(11), forceB: v(14), torqueA: v(17), torqueB: v(20) };
        },
        setMaterial(body, material = {}) {
            check(material && typeof material === "object" && !Array.isArray(material));
            check(Object.keys(material).every(key => coefficients.includes(key)));
            let fields = 0;
            const values = coefficients.map((key, i) => {
                const value = material[key];
                if (value === undefined) return 0;
                check(Number.isFinite(value));
                fields |= 1 << i;
                return value;
            });
            check(wasm.body_material(id(body), fields, ...values));
        },
        // Material-based SMC uses Young's modulus (Pa) and Poisson's ratio alongside
        // the friction and restitution coefficients set by setMaterial.
        setHertzMaterial(body, material) {
            check(material && typeof material === "object" && !Array.isArray(material));
            check(Object.keys(material).every(key => key === "young" || key === "poisson"));
            const { young, poisson } = material;
            check(Number.isFinite(young) && Number.isFinite(poisson));
            check(wasm.set_hertz_material?.(id(body), young, poisson));
        },
        hertzMaterial(body) {
            check(wasm.hertz_material?.(id(body)) === 2);
            const [young, poisson] = geometryResult(wasm, 2);
            return { young, poisson };
        },
        // Direct SMC stiffness and damping coefficients, plus adhesion for either mode.
        setSmcMaterial(body, material = {}) {
            check(wasm.set_smc_material?.(id(body), ...smcCoefficients(material)));
        },
        smcMaterial(body) {
            check(wasm.smc_material?.(id(body)) === 6);
            const [kn, kt, gn, gt, adhesion, adhesionDmt] = geometryResult(wasm, 6);
            return { kn, kt, gn, gt, adhesion, adhesionDmt };
        },
        // NSC rolling and spinning coefficients are lengths in metres.
        setContactResistance(body, options = {}) {
            check(Object.prototype.toString.call(options) === "[object Object]");
            const { rolling = 0, spinning = 0, ...unknown } = options;
            check(Object.keys(unknown).length === 0 && Number.isFinite(rolling) && Number.isFinite(spinning));
            check(wasm.set_contact_resistance?.(id(body), rolling, spinning));
        },
        contactResistance(body) {
            check(wasm.contact_resistance?.(id(body)) === 2);
            const [rolling, spinning] = geometryResult(wasm, 2);
            return { rolling, spinning };
        },
        setContactCompliance(body, options = {}) {
            check(Object.prototype.toString.call(options) === "[object Object]");
            const { normal = 0, tangential = 0, rolling = 0, spinning = 0, damping = 0, ...unknown } = options;
            const values = [normal, tangential, rolling, spinning, damping];
            check(Object.keys(unknown).length === 0 && values.every(Number.isFinite));
            check(wasm.set_contact_compliance?.(id(body), ...values));
        },
        contactCompliance(body) {
            check(wasm.contact_compliance?.(id(body)) === 5);
            const [normal, tangential, rolling, spinning, damping] = geometryResult(wasm, 5);
            return { normal, tangential, rolling, spinning, damping };
        },
        // NSC cohesion is an impulse in N s. Multiply a force limit by the step duration.
        setCohesionImpulse(body, value) {
            check(Number.isFinite(value) && wasm.set_cohesion_impulse?.(id(body), value));
        },
        cohesionImpulse(body) {
            const value = wasm.cohesion_impulse?.(id(body));
            check(Number.isFinite(value));
            return value;
        },
        // Extra contact detection distance in metres, active only in NSC mode.
        setCollisionEnvelope(body, length) {
            check(Number.isFinite(length) && wasm.set_collision_envelope?.(id(body), length));
        },
        collisionEnvelope(body) {
            const value = wasm.collision_envelope?.(id(body));
            check(Number.isFinite(value));
            return value;
        },
        // Fresh proxy bounds at current poses. Local bounds omit padding.
        modelBounds(body, local = false) {
            check(typeof local === "boolean");
            const size = wasm.model_bounds(id(body), local);
            return size === 0 ? null : readBounds(size);
        },
        collisionBounds() {
            return readBounds(wasm.collision_bounds());
        },
        // Rounding radius in metres for boxes against meshes and cylinders in the scalar mesh tree.
        setMeshBoxMargin(body, metres) {
            check(Number.isFinite(metres) && wasm.set_mesh_box_margin?.(id(body), metres));
        },
        meshBoxMargin(body) {
            const value = wasm.mesh_box_margin?.(id(body));
            check(Number.isFinite(value));
            return value;
        },
        // Rounding radius in metres for cylinders against meshes, boxes and cylinders in the scalar mesh tree.
        setMeshCylinderMargin(body, metres) {
            check(Number.isFinite(metres) && wasm.set_mesh_cylinder_margin?.(id(body), metres));
        },
        meshCylinderMargin(body) {
            const value = wasm.mesh_cylinder_margin?.(id(body));
            check(Number.isFinite(value));
            return value;
        },
        setCollisionFilter(body, family = 0, mask = 0xffff) {
            check(Number.isInteger(family) && family >= 0 && family < 16);
            check(Number.isInteger(mask) && mask >= 0 && mask <= 0xffff);
            check(wasm.collision_filter(id(body), family, mask));
        },
        surfaceSettings(body) {
            const [family, mask, ...values] = geometryResult(wasm, wasm.surface_settings(id(body)));
            const material = {};
            values.forEach((value, i) => {
                if (value >= 0) material[coefficients[i]] = value;
            });
            return { family, mask, material };
        },
        // Last successful step's world load about the starting COM or a chosen world point.
        // Applied force is world XYZ and torque is body-local. The first
        // query samples accumulators for all bodies after a successful step.
        appliedLoad: body => bodyLoad(wasm.body_applied_load, body),
        contactLoad: body => bodyLoad(wasm.body_contact_load, body),
        collisionProximities: () => proximityPairs(0),
        registerAddProximityCallback(callback) {
            check(callback === null || typeof callback === "function");
            onProximity = callback;
        },
        updateProximities() {
            const pairs = proximityPairs(1);
            const callback = onProximity;
            if (callback) for (const [a,b] of pairs) callback(a,b);
            return pairs;
        },
        proximities: () => proximityPairs(2),
        reportProximities(visit) {
            check(typeof visit === "function");
            const pairs = proximityPairs(2);
            for (const [i,[a,b]] of pairs.entries()) {
                if (visit(a,b) === false) return i + 1;
            }
            return pairs.length;
        },
        clearProximities() { check(wasm.collision_proximities?.(3) === 0); },
        // The returned point excludes the collision envelope.
        rayHit(from, to, {body, group = 1, mask = 0xffff} = {}) {
            check([group, mask].every(x => Number.isInteger(x) && x >= 0 && x <= 0xffff));
            const target = body === undefined ? -1 : id(body);
            const count = wasm.ray_hit?.(...vector(from), ...vector(to), target, group, mask);
            if (count === 0) return null;
            check(count === 8);
            const data = Array.from(geometryResult(wasm, count));
            return {body: data[0], fraction: data[1], point: data.slice(2, 5), normal: data.slice(5)};
        },
        // Chrono's force moment about the accepted center excludes the
        // direct rolling and spinning couple, reported separately here.
        contactWrench(body) {
            check(wasm.body_contact_wrench?.(id(body)) === 9);
            const data = Array.from(geometryResult(wasm, 9));
            return { force: data.slice(0, 3), torque: data.slice(3, 6), couple: data.slice(6) };
        },
        contactLoadAt: (body, point) => bodyLoad(wasm.body_contact_load_at, body, ...vector(point)),
        solveContactRows: (inverseMass, freeVelocity, rows, friction, options = {}) =>
            solveContactRows(wasm, inverseMass, freeVelocity, rows, friction, options),
        apgdSolveStats() {
            const count = wasm.apgd_solve_stats?.();
            if (count === 0) return null;
            check(count === 3);
            const [iterations, residual, converged] = geometryResult(wasm, count);
            return { iterations, residual, converged: Boolean(converged) };
        },
        jacobiSolveStats: () => sweepStats(wasm.jacobi_solve_stats),
        chronoPsorSolveStats: () => sweepStats(wasm.chrono_psor_solve_stats),
        // Every BB contact solve uses its own budget, including mesh substeps.
        setBbContactSettings(options = {}) {
            check(Object.prototype.toString.call(options) === "[object Object]");
            const { maxIterations = 300, recordViolation = false, ...unknown } = options;
            check(Object.keys(unknown).length === 0 && Number.isInteger(maxIterations) &&
                maxIterations >= 1 && maxIterations <= 4096 && typeof recordViolation === "boolean" &&
                wasm.set_bb_contact_settings?.(maxIterations, +recordViolation));
        },
        bbContactSettings() {
            check(wasm.bb_contact_settings?.() === 2);
            const [maxIterations, record] = geometryResult(wasm, 2);
            return { maxIterations, recordViolation: Boolean(record) };
        },
        // History of the last successful solve. bestIteration is one-based.
        contactSolveTrace() {
            const size = wasm.contact_solve_trace?.();
            if (size === 0) return null;
            check(Number.isInteger(size) && size >= 1 && size <= 8193 && size % 2 === 1);
            const data = geometryResult(wasm, size), split = (size+1)/2;
            return { bestIteration: data[0], relativeResiduals: Array.from(data.subarray(1,split)),
                deltaLambda: Array.from(data.subarray(split)) };
        },
        contactSolveStats() {
            const count = wasm.contact_solve_stats?.();
            if (count === 0) return null;
            check(count === 3);
            const [iterations, relativeResidual, converged] = geometryResult(wasm, count);
            return { iterations, relativeResidual, converged: Boolean(converged) };
        },
        // The SCM grid acts only on its explicitly selected rigid bodies.
        setScm: options => setScm(wasm, id, options),
        // Replace only the soil coefficients. Passing null restores the base soil.
        setScmSoilMap(map) {
            check(typeof wasm.scm_set_soil_map === "function");
            if (map !== null) writeVectors(wasm, wasm.mesh_values, scmSoilMapData(map));
            check(wasm.scm_set_soil_map(map !== null));
        },
        scmSoil(column, row) {
            check(wasm.scm_soil?.(index(column, 2 ** 32), index(row, 2 ** 32)) === 8);
            const [kPhi, kC, n, cohesion, frictionDegrees, janosi, elastic, damping] = geometryResult(wasm, 8);
            return { kPhi, kC, n, cohesion, frictionDegrees, janosi, elastic, damping };
        },
        scmLoad: body => bodyLoad(wasm.scm_load, body),
        scmGrid() {
            check(wasm.scm_grid?.() === 6);
            const [x, y, z, columns, rows, spacing] = geometryResult(wasm, 6);
            return { origin: [x, y, z], columns, rows, spacing };
        },
        scmReferenceFrame() {
            check(wasm.scm_reference_frame?.() === 7);
            const [x, y, z, ...rotation] = geometryResult(wasm, 7);
            return { position: [x, y, z], rotation };
        },
        scmBulldozing() {
            const count = wasm.scm_bulldozing?.();
            if (count === 0) return null;
            check(count === 5);
            const [erosionAngleDegrees, flowFactor, iterations, propagations, erosionNodes] = geometryResult(wasm, count);
            return { erosionAngleDegrees, flowFactor, iterations, propagations, erosionNodes };
        },
        scmSoilMovement(column, row) {
            check(wasm.scm_soil_movement?.(index(column, 2 ** 32), index(row, 2 ** 32)) === 2);
            const [referenceLevel, remainder] = geometryResult(wasm, 2);
            return { referenceLevel, remainder };
        },
        scmWorldSurface(column, row) {
            check(wasm.scm_world_surface?.(index(column, 2 ** 32), index(row, 2 ** 32)) === 12);
            const data = Array.from(geometryResult(wasm, 12));
            return { position: data.slice(0, 3), normal: data.slice(3, 6),
                initialPosition: data.slice(6, 9), initialNormal: data.slice(9) };
        },
        // Levels, grid positions and sampled normals use the terrain's local frame.
        scmSurface(column, row) {
            return scmSurfaceResult(wasm, wasm.scm_surface?.(index(column, 2 ** 32), index(row, 2 ** 32)));
        },
        // Nearest node inside the grid's terrain-local XY bounds.
        scmSample(x, y) {
            check(Number.isFinite(x) && Number.isFinite(y));
            return scmSurfaceResult(wasm, wasm.scm_sample?.(x, y));
        },
        scmNode(column, row) {
            check(typeof wasm.scm_node === "function");
            check(wasm.scm_node(index(column, 2 ** 32), index(row, 2 ** 32)) === 9);
            const [level, plasticSinkage, yieldPressure, shearDisplacement, pressure, shear,
                elasticSinkage, plasticFlow, body] = geometryResult(wasm, 9);
            return { level, plasticSinkage, yieldPressure, shearDisplacement, pressure, shear,
                elasticSinkage, plasticFlow, body: body < 0 ? null : body };
        },
        scmStats() {
            check(typeof wasm.scm_stats === "function" && wasm.scm_stats() === 3);
            const [hits, patches, active] = geometryResult(wasm, 3);
            return { hits, patches, active };
        },
        // Mesh-local triangle against a box or local-Z cylinder. Half sizes
        // describe the core before either margin is applied.
        separatedTriangleContact: options => triangleContact(wasm.separated_triangle_contact, options),
        scalarTriangleContact: options => triangleContact(wasm.scalar_triangle_contact, options),
        // A cached point has two body-local anchors and a world-space normal
        // pointing from B toward A. These queries leave the simulation unchanged.
        manifoldPointFromWorld(pointA, pointB, normalOnB, a, b) {
            check(typeof wasm.manifold_point_from_world === "function");
            contactInput(pointA, pointB, normalOnB, a, b);
            check(wasm.manifold_point_from_world() === 9);
            return manifoldPoint(Array.from(geometryResult(wasm, 9)));
        },
        refreshManifoldPoint(point, a, b, threshold, reportMargin) {
            check(typeof wasm.refresh_manifold_point === "function" && Number.isFinite(threshold) &&
                Number.isFinite(reportMargin));
            writeVectors(wasm, wasm.mesh_values, ...manifoldVectors(point, false), ...manifoldPose(a), ...manifoldPose(b));
            check(wasm.refresh_manifold_point(threshold, reportMargin) === 10);
            const data = Array.from(geometryResult(wasm, 10));
            return { pointA: data.slice(0, 3), pointB: data.slice(3, 6), distance: data[6],
                transverseSquared: data[7], retained: Boolean(data[8]), reported: Boolean(data[9]) };
        },
        // The old distances select which point to replace before refresh.
        // A null candidate refreshes only the existing contacts.
        updateContactManifold(points, a, b, candidate, threshold) {
            check(typeof wasm.update_contact_manifold === "function" && Number.isFinite(threshold) &&
                Array.isArray(points) && points.length <= 4);
            const count = points.length, vectors = [];
            for (let i = 0; i < count; i++) vectors.push(...manifoldVectors(points[i], true));
            if (candidate !== null) vectors.push(...manifoldVectors(candidate, true));
            writeVectors(wasm, wasm.mesh_values, ...vectors, ...manifoldPose(a), ...manifoldPose(b));
            const size = wasm.update_contact_manifold(count, candidate !== null, threshold);
            check(size >= 0 && size <= 40 && size % 10 === 0);
            if (size === 0) return [];
            const data = Array.from(geometryResult(wasm, size));
            return Array.from({ length: size / 10 }, (_, i) =>
                ({ ...manifoldPoint(data, 10 * i), distance: data[10 * i + 9] }));
        },
        // Read-only prediction using constant world speeds. Bounds are
        // elapsed seconds, tolerance is a fraction of the supplied horizon.
        meshImpact(first, second, dt, tolerance = 1e-9) {
            check(Number.isFinite(dt) && Number.isFinite(tolerance));
            const size = wasm.mesh_impact(id(first), id(second), dt, tolerance);
            if (size === 0) return null;
            const data = Array.from(rotatingSweepResult(wasm, size, size === 31 ? 31 : 18));
            return meshImpactRecord(data);
        },
        // Surface-local witnesses, indexed by the original triangle order.
        meshSelfContacts(mesh) {
            const { nv, nt, data } = indexedMesh(mesh, 2 ** 16);
            const { sweepRadius = 0 } = mesh;
            check(typeof wasm.mesh_self_contacts === "function" && Number.isFinite(sweepRadius) && sweepRadius >= 0);
            writeVectors(wasm, wasm.mesh_values, ...data);
            const size = wasm.mesh_self_contacts(nv, nt, sweepRadius);
            check(size >= 0 && size % 12 === 0);
            if (size === 0) return [];
            const values = geometryResult(wasm, size);
            const xyz = start => Array.from(values.subarray(start, start + 3));
            return Array.from({ length: size / 12 }, (_, i) => {
                const k = i * 12;
                return { faces: [values[k], values[k + 1]], pointA: xyz(k + 2), pointB: xyz(k + 5),
                    normal: xyz(k + 8), depth: values[k + 11] };
            });
        },
        contacts() { return readContacts(wasm.contact_geometry(), 13); },
        // World force and direct rolling/spinning couple on B at the last accepted step.
        contactReports() { return readContacts(wasm.contact_reports(), 19); },
        // Signed W and J into each body. Checkpoints retain integrated work
        // and clear all instantaneous power readings, including witness rows.
        setContactWorkEnabled(enabled = true) {
            check(typeof enabled === "boolean" && wasm.set_contact_work_enabled?.(Number(enabled)));
        },
        contactWorkEnabled() {
            check(typeof wasm.contact_work_enabled === "function");
            return Boolean(wasm.contact_work_enabled());
        },
        contactWork(body) {
            check(wasm.body_contact_work?.(id(body)) === 6);
            const [power, forcePower, couplePower, work, forceWork, coupleWork] = geometryResult(wasm, 6);
            return { power, forcePower, couplePower, work, forceWork, coupleWork };
        },
        contactPowers() {
            const size = wasm.contact_powers?.();
            check(size >= 0 && size % 6 === 0);
            if (!size) return [];
            const data = geometryResult(wasm, size);
            return Array.from({ length: size / 6 }, (_, i) => {
                const [powerA, powerB, normal, sliding, rolling, spinning] = data.subarray(6 * i, 6 * i + 6);
                return { powerA, powerB, normal, sliding, rolling, spinning };
            });
        },
        // Limit joint and NSC position recovery per row. Null restores
        // the previous local settings. Prescribed rates remain independent.
        setMaxPenetrationRecoverySpeed(speed) {
            check((speed === null || Number.isFinite(speed)) &&
                wasm.set_max_penetration_recovery_speed(speed !== null, speed ?? 0));
        },
        maxPenetrationRecoverySpeed() {
            const speed = wasm.max_penetration_recovery_speed();
            return speed < 0 ? null : speed;
        },
        setNsc(material = {}) {
            if (material === null) {
                check(wasm.set_nsc(false, 0, 0, 0, 0, 0));
                return;
            }
            check(wasm.set_nsc(true, ...nscParameters(material)));
        },
        setHertz(enabled) {
            check(typeof enabled === "boolean" && wasm.set_hertz?.(enabled));
        },
        hertz() {
            check(typeof wasm.hertz === "function");
            return Boolean(wasm.hertz());
        },
        setSmc(options = {}) {
            check(wasm.set_smc?.(...smcParameters(options)));
        },
        smc() {
            return smcResult(wasm, wasm.smc?.());
        },
        setFriction(coefficient, slipSpeed = 0.2) {
            check([coefficient, slipSpeed].every(Number.isFinite) && wasm.friction(coefficient, slipSpeed));
        },
        pointToWorld: (i, v = zero) => query(i, 0, v),
        pointToLocal: (i, v = zero) => query(i, 1, v),
        directionToWorld: (i, v = zero) => query(i, 2, v),
        directionToLocal: (i, v = zero) => query(i, 3, v),
        // Points fixed to the body. The At variants take world coordinates.
        velocityAt: (i, point = zero) => query(i, 4, point),
        accelerationAt: (i, point) => query(i, 11, point),
        pointVelocity: (i, local) => query(i, 9, local),
        pointAcceleration: (i, local) => query(i, 10, local),
        // All inputs for a moving point are expressed in the source frame.
        velocityToWorld: (i, p, v) => motion(i, 0, p, v, zero),
        velocityToLocal: (i, p, v) => motion(i, 1, p, v, zero),
        accelerationToWorld: (i, p, v, a) => motion(i, 2, p, v, a),
        accelerationToLocal: (i, p, v, a) => motion(i, 3, p, v, a),
        // Moving frames carry a pose and its first and second derivatives.
        movingFrame: i => readFrame(i, 0),
        frameToWorld: (i, local) => transformFrame(i, 1, local),
        frameToLocal: (i, world) => transformFrame(i, 2, world),
        relativeFrame: (reference, body) => readFrame(reference, 3, id(body)),
        // The reference pose is fixed in the center-of-mass frame.
        referenceToCom: i => frameResult(wasm, wasm.body_reference?.(id(i), 0), false),
        referenceFrame: i => frameResult(wasm, wasm.body_reference?.(id(i), 1)),
        setReferenceToCom: (i, pose) => setReference(i, 0, pose),
        setComToReference: (i, pose) => setReference(i, 1, pose),
        setReferenceToWorld: (i, pose) => setReference(i, 2, pose),
        linearMomentum: i => query(i, 5, zero),
        angularMomentum: i => query(i, 6, zero),
        kineticEnergy: i => wasm.kinetic_energy(id(i)),
        massProperties() {
            const data = Array.from(geometryResult(wasm, wasm.mass_properties()));
            const matrix = start => [0, 3, 6].map(i => data.slice(start + i, start + i + 3));
            return { mass: data[0], center: data.slice(1, 4), inertia: matrix(4),
                moments: data.slice(13, 16), axes: matrix(16) };
        },
        applyForceAt(i, force, point) { check(wasm.point_load(id(i), false, ...vector(force), ...vector(point))); },
        applyImpulseAt(i, impulse, point) { check(wasm.point_load(id(i), true, ...vector(impulse), ...vector(point))); },
        addSpherical(a, b, point) {
            check(wasm.anchored_joint(0, id(a), id(b), ...vector(point), 0, 0, 0));
            return wasm.joint_count() - 1;
        },
        addRevolute(a, b, point, axis) {
            check(wasm.anchored_joint(1, id(a), id(b), ...vector(point), ...vector(axis)));
            return wasm.joint_count() - 1;
        },
        // ChLinkLockRevolute uses a world-space marker frame. Its scalar-first
        // quaternion orients the local +Z axis along the free rotation axis.
        addLockRevolute(a, b, point, orientation) {
            check(wasm.lock_revolute_joint?.(id(a), id(b), ...vector(point), ...vehicleRotation(orientation)));
            return wasm.joint_count() - 1;
        },
        // Supports and droplinks are left/right. The hinges attach to the chassis and center.
        addAntirollBar(chassis, supports, json, location = [0, 0, 0]) {
            id(chassis);
            check(supports?.length === 2);
            const left = id(supports[0]), right = id(supports[1]);
            const point = vector(location);
            writeText(wasm, json);
            const size = wasm.antiroll_add(chassis, left, right, ...point);
            check(size === 6);
            const data = Array.from(geometryResult(wasm, size));
            counts.bodies += 2;
            return antirollHandles(data);
        },
        // Attach a BrakeSimple or TrackBrakeSimple to an existing revolute joint.
        addSimpleBrake(hub, jsonText, canLock = false) {
            index(hub, wasm.joint_count());
            check(typeof canLock === "boolean");
            writeText(wasm, jsonText);
            const handle = wasm.simple_brake_json(hub, canLock);
            check(handle >= 0);
            return handle;
        },
        setBraking(handle, braking) {
            check(Number.isFinite(braking) && braking >= 0 && braking <= 1);
            check(wasm.simple_brake_set(index(handle, wasm.joint_count()), braking));
        },
        // Magnitude of disc/caliper relative angular velocity in rad/s.
        brakeSpeed(handle) {
            const speed = wasm.simple_brake_read(index(handle, wasm.joint_count()), 3);
            check(Number.isFinite(speed));
            return speed;
        },
        brakeState(handle) {
            const [modulation, capacity, locked] =
                sample(wasm.simple_brake_read, 3, index(handle, wasm.joint_count()));
            return { modulation, capacity, locked: Boolean(locked) };
        },
        addPointLine(a, b, point, axis) {
            check(wasm.anchored_joint(4, id(a), id(b), ...vector(point), ...vector(axis)));
        },
        addPointPlane(a, b, point, axis) {
            check(wasm.anchored_joint(5, id(a), id(b), ...vector(point), ...vector(axis)));
        },
        addCylindrical(a, b, point, axis) {
            check(wasm.anchored_joint(6, id(a), id(b), ...vector(point), ...vector(axis)));
        },
        // Signed axial travel in metres per full revolution about the world-space axis.
        addScrew(a, b, point, axis, lead) {
            check(Number.isFinite(lead) && lead !== 0);
            check(wasm.screw_joint(id(a), id(b), ...vector(point), ...vector(axis), lead));
        },
        addPlanar(a, b, point, axis) {
            check(wasm.anchored_joint(7, id(a), id(b), ...vector(point), ...vector(axis)));
        },
        addUniversal(a, b, point, axisA, axisB) {
            check(wasm.compound_joint(0, id(a), id(b), ...vector(point), ...vector(axisA), ...vector(axisB)));
            return wasm.joint_count() - 1;
        },
        // Last step's world force and torque on A about B's anchor.
        universalReaction(handle) {
            return jointReaction(wasm.universal_reaction, handle);
        },
        // Each world-space torque is about that body's own anchor.
        // centerTorque includes the force moment about its center of mass.
        universalReactions(handle) {
            return anchorReactions(wasm.universal_reactions, handle);
        },
        // ChLinkRevoluteTranslational from world-space geometry. The pivot and
        // the axis belong to A. The point, directionX and directionY belong to B.
        // Omit distance to keep the initial separation along directionX.
        addRevoluteTranslational(a, b, { pivot, axis, point, directionX, directionY, distance }) {
            const given = distance !== undefined;
            check(!given || Number.isFinite(distance));
            check(wasm.revolute_translational_joint(id(a), id(b), given ? 1 : 0, given ? distance : 0,
                ...vector(pivot), ...vector(axis), ...vector(point), ...vector(directionX),
                ...vector(directionY)));
            return wasm.joint_count() - 1;
        },
        // ChLinkLockLinActuator: the distance between a point on A and a point on B follows
        // law(t) + offset metres. The law is {kind: "constant" | "ramp" | "sine", ...}.
        // C++ defaults the offset to 0.1. Returns the joint handle.
        addLinActuator(a, b, pointA, pointB, law, offset = 0.1) {
            check(Number.isFinite(offset));
            check(wasm.lin_actuator_joint(id(a), id(b), ...vector(pointA), ...vector(pointB),
                ...modulationArguments(law), offset));
            return wasm.joint_count() - 1;
        },
        // ChLinkLockTrajectory. localA is marker 1 in A's axes. The line runs between two
        // points in B's axes, parameter s(t) = law(t), reduced modulo one when modulo is true.
        addTrajectory(a, b, localA, line, law, modulo = false) {
            check(line?.length === 2 && typeof modulo === "boolean");
            check(wasm.trajectory_joint(id(a), id(b), ...vector(localA), ...vector(line[0]),
                ...vector(line[1]), ...modulationArguments(law), modulo ? 1 : 0));
            return wasm.joint_count() - 1;
        },
        // ChLinkLockPulley with the belt length held. Each shaft is a world point and a world axis
        // (C++ shaft frame Z) on its body. The belt runs on the upper tangent of the two radii.
        addPulley(a, b, { pointA, axisA, pointB, axisB, radiusA, radiusB }) {
            check(Number.isFinite(radiusA) && Number.isFinite(radiusB));
            check(wasm.pulley_joint(id(a), id(b), ...vector(pointA), ...vector(axisA),
                ...vector(pointB), ...vector(axisB), radiusA, radiusB));
            return wasm.joint_count() - 1;
        },
        // ChLinkMotionImposed. Each frame is a world pose {position, rotation: [w, x, y, z]} on its
        // body. position and angles are three laws each (frame 2 axes, metres and radians), and
        // sequence is "euler-zxz", "cardan-zxy", "cardan-zyx" or "cardan-xyz" (the C++ default).
        addMotionImposed(a, b, frameA, frameB, position, angles, sequence = "cardan-xyz") {
            const codes = { "euler-zxz": 0, "cardan-zxy": 1, "cardan-zyx": 2, "cardan-xyz": 3 };
            check(position?.length === 3 && angles?.length === 3 && sequence in codes);
            [...position, ...angles].forEach((law, slot) => check(wasm.motion_imposed_law(slot, ...modulationArguments(law))));
            check(wasm.motion_imposed_joint(id(a), id(b), ...vector(frameA.position), ...frameA.rotation,
                ...vector(frameB.position), ...frameB.rotation, codes[sequence]));
            return wasm.joint_count() - 1;
        },
        // ChLinkLockPointSpline. point is marker 1 in world axes. The line runs between two
        // points in B's axes. The tolerance is C++'s nearest-point tolerance (default 1e-6).
        addPointSpline(a, b, point, line, tolerance = 1e-6) {
            check(line?.length === 2 && Number.isFinite(tolerance));
            check(wasm.point_spline_joint(id(a), id(b), ...vector(point), ...vector(line[0]),
                ...vector(line[1]), tolerance));
            return wasm.joint_count() - 1;
        },
        // Last step's multiplier of each row of a joint with its own rows,
        // divided by the step (force per row, in the order of the C++ rows).
        linkMultipliers(handle) {
            const count = wasm.link_multipliers(index(handle, wasm.joint_count()));
            check(count > 0);
            return Array.from(geometryResult(wasm, count));
        },
        // World loads on A and B of a joint with its own rows. Each torque is
        // about that body's anchor and centerTorque is about its mass center.
        linkReactions(handle) {
            return anchorReactions(wasm.link_reactions, handle);
        },
        addRevolutePrismatic(a, b, point, slide, hinge) {
            check(wasm.compound_joint(2, id(a), id(b), ...vector(point), ...vector(slide), ...vector(hinge)));
        },
        addRevoluteSpherical(a, b, pivot, axis, ball) {
            check(wasm.compound_joint(1, id(a), id(b), ...vector(pivot), ...vector(axis), ...vector(ball)));
        },
        addPrismatic(a, b, point, axis) {
            check(wasm.anchored_joint(3, id(a), id(b), ...vector(point), ...vector(axis)));
            return wasm.joint_count() - 1;
        },
        // Travel limits in metres along the guide's positive slide axis.
        // Each limit is optional. Passing null removes both stops.
        setPrismaticLimits(handle, limits) {
            const id = index(handle, 2 ** 31);
            check(limits === null || (limits && typeof limits === "object" && !Array.isArray(limits)
                && Object.keys(limits).every(k => k === "min" || k === "max")));
            const min = limits?.min ?? null, max = limits?.max ?? null;
            const flags = (min !== null ? 1 : 0) | (max !== null ? 2 : 0);
            check((limits === null || flags !== 0) && (min === null || Number.isFinite(min))
                && (max === null || Number.isFinite(max))
                && wasm.set_prismatic_limits?.(id, flags, min ?? 0, max ?? 0));
        },
        prismaticLimits(handle) {
            const flags = wasm.prismatic_limits?.(index(handle, 2 ** 31));
            check(flags >= 0 && flags <= 3);
            if (!flags) return null;
            const [min, max] = geometryResult(wasm, 2);
            return { min: flags & 1 ? min : null, max: flags & 2 ? max : null };
        },
        prismaticTravel(handle) {
            const x = wasm.prismatic_travel?.(index(handle, 2 ** 31));
            check(Number.isFinite(x));
            return x;
        },
        prismaticViolation(handle) {
            const dx = wasm.prismatic_violation?.(index(handle, 2 ** 31));
            check(Number.isFinite(dx));
            return dx;
        },
        // ChLinkForce (ForceZ) and ChLinkLimit (LimitZ cushion) on a prismatic joint.
        // Configure through the setters below; they use the names of createLinkForce and createLinkLimit.
        addSlideLoad(joint) {
            const handle = wasm.slide_load_add(index(joint, 2 ** 31));
            check(handle >= 0);
            return handle;
        },
        setSlideForce(handle, name, value) {
            const field = { active: 0, actuator: 1, stiffness: 2, damping: 3 }[name];
            check(field !== undefined && (name === "active" ? typeof value === "boolean" : Number.isFinite(value)));
            check(wasm.slide_load_force(index(handle, 2 ** 31), field, Number(value)));
        },
        setSlideForceModulation(handle, name, modulation) {
            const target = { actuator: 0, spring: 1, damper: 2 }[name];
            check(target !== undefined);
            check(wasm.slide_load_force_modulation(index(handle, 2 ** 31), target, ...modulationArguments(modulation)));
        },
        setSlideLimit(handle, name, value) {
            const flag = LINK_LIMIT_FLAGS[name], op = flag ?? LINK_LIMIT_SETTERS[name];
            check(op !== undefined && (flag !== undefined ? typeof value === "boolean" : Number.isFinite(value)));
            check(wasm.slide_load_limit(index(handle, 2 ** 31), op, Number(value)));
        },
        setSlideLimitModulation(handle, name, modulation) {
            const target = LINK_LIMIT_MODULATIONS[name];
            check(target !== undefined);
            check(wasm.slide_load_limit_modulation(index(handle, 2 ** 31), target, ...modulationArguments(modulation)));
        },
        slideLoad(handle) {
            const [active, actuator, stiffness, damping, min, max, minCushion, maxCushion, limitActive, penalty,
                lowerRow, upperRow] = geometryResult(wasm, wasm.slide_load_state(index(handle, 2 ** 31)));
            return { force: { active: !!active, actuator, stiffness, damping },
                limit: { min, max, minCushion, maxCushion, active: !!limitActive, penalty: !!penalty,
                    lowerRow: !!lowerRow, upperRow: !!upperRow } };
        },
        // ChLoadBodyMesh: a triangle mesh in the body frame (flat vertex array and flat index array).
        addBodyMesh(body, vertices, triangles) {
            check(vertices?.length > 0 && vertices.length % 3 === 0 && triangles?.length % 3 === 0);
            writeVectors(wasm, wasm.mesh_values, [vertices.length / 3, triangles.length / 3],
                Array.from(vertices), Array.from(triangles));
            const handle = wasm.body_mesh_add(id(body));
            check(handle >= 0);
            return handle;
        },
        // Vertex positions and velocities in world axes, as flat arrays.
        bodyMeshState(handle) {
            const out = geometryResult(wasm, wasm.body_mesh_state(index(handle, 2 ** 31)));
            const n = out.length / 2;
            return { positions: Array.from(out.slice(0, n)), velocities: Array.from(out.slice(n)) };
        },
        bodyMeshTriangles(handle) {
            return Array.from(geometryResult(wasm, wasm.body_mesh_triangles(index(handle, 2 ** 31))));
        },
        // Replace the vertex forces (flat array of newtons in world axes) at the listed vertices.
        setBodyMeshForces(handle, forces, indices) {
            check(forces?.length === 3 * indices?.length);
            writeVectors(wasm, wasm.mesh_values, Array.from(forces), Array.from(indices));
            check(wasm.body_mesh_forces(index(handle, 2 ** 31), indices.length));
        },
        // Last step's world force and torque on A about its updated guide anchor.
        prismaticReaction(handle) {
            return jointReaction(wasm.prismatic_reaction, handle);
        },
        prismaticReactions(handle) {
            return anchorReactions(wasm.prismatic_reactions, handle);
        },
        // Chassis-local mounting frame. The rack translates along its local Y axis.
        addSteering(chassis, json, location = [0, 0, 0], rotation = [1, 0, 0, 0]) {
            return rackHandles(installSteering(chassis, json, location, rotation, "rack"));
        },
        addPitmanArm(chassis, json, location = [0, 0, 0], rotation = [1, 0, 0, 0]) {
            return pitmanHandles(installSteering(chassis, json, location, rotation, "pitman"));
        },
        // Body-local draglink point on the rotary arm.
        addRotaryArm(chassis, json, location = [0, 0, 0], rotation = [1, 0, 0, 0]) {
            return rotaryHandles(installSteering(chassis, json, location, rotation, "rotary"));
        },
        setSteering(actuator, input) {
            check(Number.isFinite(input) && input >= -1 && input <= 1);
            check(wasm.steering_set(index(actuator, wasm.joint_count()), input));
        },
        // Optional rack position correction clamp in m/s. Use null to clear.
        setRackSpeedLimit(actuator, speed) {
            check(speed === null || (Number.isFinite(speed) && speed > 0));
            check(wasm.steering_rack_limit(index(actuator, wasm.joint_count()), speed !== null, speed ?? 0));
        },
        // Travel in metres for racks and angle in radians for Pitman and rotary arms.
        steeringState(actuator) {
            const size = wasm.steering_read(index(actuator, wasm.joint_count()));
            check(size === 4);
            const [input, target, displacement, velocity] = geometryResult(wasm, size);
            return { input, target, displacement, velocity };
        },
        addRotationMotor: (a, b, axis, speed, maxTorque) =>
            drive(0, a, b, axis, [0, 0, 0], speed, maxTorque),
        addLinearMotor: (a, b, point, axis, speed, maxForce) =>
            drive(1, a, b, point, axis, speed, maxForce),
        // Integrate speed and correct displacement drift. recoverySpeed
        // limits only the correction, with no bound on the motor force.
        addTrackedLinearMotor: (a, b, point, axis, speed, recoverySpeed = .6) =>
            drive(4, a, b, point, axis, speed, recoverySpeed),
        linearMotorTarget(handle) {
            const value = wasm.linear_motor_target(index(handle, 2 ** 31));
            check(Number.isFinite(value));
            return value;
        },
        // ChLinkMotorLinearPosition with a free guide: hold B at law(t) metres along A's axis.
        // The law is a constant, ramp or sine (see createLinkForce). Add a prismatic guide separately.
        addLinearPositionMotor(a, b, point, axis, law, recoverySpeed = .6) {
            check(Number.isFinite(recoverySpeed));
            const handle = wasm.motor_position_add(id(a), id(b), ...vector(point), ...vector(axis),
                ...modulationArguments(law), recoverySpeed);
            check(handle >= 0);
            return handle;
        },
        // ChLinkMotorLinearForce: law(t) newtons along the guide's axis, applied at the point.
        addLinearMotorForce(guide, slider, point, axis, law) {
            const handle = wasm.motor_force_add(id(guide), id(slider), ...vector(point), ...vector(axis),
                ...modulationArguments(law));
            check(handle >= 0);
            return handle;
        },
        setLinearMotorForce(handle, law) {
            check(wasm.motor_force_law(index(handle, 2 ** 31), ...modulationArguments(law)));
        },
        addGear: (a, b, axisA, axisB, ratio) => drive(2, a, b, axisA, axisB, ratio),
        // World directions for the pinion shaft and rack travel. Radius in metres, angles in radians.
        addRackPinion(a, b, shaft, direction, radius, pressure = 0, helix = 0) {
            if (pressure === 0 && helix === 0) return drive(3, a, b, shaft, direction, radius);
            check(Number.isFinite(radius) && radius > 0);
            check(Number.isFinite(pressure) && pressure >= 0 && pressure < Math.PI / 2);
            check(Number.isFinite(helix) && Math.abs(helix) < Math.PI / 2);
            const handle = wasm.rack_pinion_add(id(a), id(b), ...vector(shaft), ...vector(direction),
                radius, pressure, helix);
            check(handle >= 0);
            return handle;
        },
        setMotorSpeed(handle, speed) {
            check(Number.isFinite(speed) && wasm.motor_speed(index(handle, 2 ** 31), speed));
        },
        // Signed work from accepted marker speeds, integrated at step ends.
        setMotorWorkEnabled(handle, enabled = true) {
            check(typeof enabled === "boolean"
                && wasm.set_motor_work_enabled?.(index(handle, 2 ** 31), Number(enabled)));
        },
        motorWork(handle) {
            check(wasm.motor_work?.(index(handle, 2 ** 31)) === 8);
            const [effort, speed, power, work, powerA, powerB, workA, workB] = geometryResult(wasm, 8);
            return { effort, speed, power, work, powerA, powerB, workA, workB };
        },
        driveReaction(handle) {
            const effort = wasm.drive_reaction(index(handle, 2 ** 31));
            check(Number.isFinite(effort));
            return effort;
        },
        addWeld(a, b) { check(wasm.anchored_joint(2, id(a), id(b), 0, 0, 0, 0, 0, 0)); },
        addSpringAt(a, b, localA, localB, length, stiffness, damping) {
            check([length, stiffness, damping].every(Number.isFinite));
            const handle = wasm.spring_count();
            check(wasm.spring_at(id(a), id(b), ...vector(localA), ...vector(localB), length, stiffness, damping));
            return handle;
        },
        addTorsion(a, b, axis, stiffness, damping, preload = 0) {
            check([stiffness, damping, preload].every(Number.isFinite));
            // Previous modules support adding a spring but don't expose its ID.
            const handle = wasm.torsion_count?.();
            check(wasm.torsion(id(a), id(b), ...vector(axis), stiffness, damping, preload));
            return handle;
        },
        // Body-mounted spring angle in radians and world-space torques in N m.
        torsionState(handle) {
            check(typeof wasm.torsion_state === "function");
            const size = wasm.torsion_state(index(handle, wasm.torsion_count()));
            check(size === 9);
            const data = Array.from(geometryResult(wasm, size));
            return { angle: data[0], bodies: data.slice(1, 3), torques: [data.slice(3, 6), data.slice(6, 9)] };
        },
        addDistance(a, b, length, mode = "rod") {
            const kind = ["rod", "max", "min"].indexOf(mode);
            check(kind >= 0 && Number.isFinite(length));
            check(wasm.distance(id(a), id(b), length, kind));
            return wasm.joint_count() - 1;
        },
        // Signed tension in newtons, negative for compression. Also accepts axle rod IDs.
        distanceReaction(handle) {
            const value = wasm.distance_reaction(index(handle, wasm.joint_count()));
            check(Number.isFinite(value));
            return value;
        },
        distanceReactions(handle) {
            return anchorReactions(wasm.distance_reactions, handle);
        },
        addDistanceAt(a, b, pointA, pointB, length, mode = "rod") {
            const kind = ["rod", "max", "min"].indexOf(mode);
            check(kind >= 0 && Number.isFinite(length));
            const handle = wasm.distance_at(id(a), id(b), ...vector(pointA), ...vector(pointB), length, kind);
            check(handle >= 0);
            return handle;
        },
        addGuide(i, axis) { check(wasm.guide(id(i), ...vector(axis))); },
        sine(x, amplitude, hz, phase = 0, shift = 0) {
            return sample(wasm.sine, 4, x, amplitude, hz, phase, shift);
        },
        toGps(position, reference) {
            return sample(wasm.coordinates, 3, 0, ...vector(position), ...vector(reference));
        },
        fromGps(gps, reference) {
            return sample(wasm.coordinates, 3, 1, ...vector(gps), ...vector(reference));
        },
        imu(i, linear = acceleration(i), angular = angularAcceleration(i), offset = zero) {
            const v = sample(wasm.imu, 6, id(i), ...vector(offset), ...vector(linear), ...vector(angular));
            return { accelerometer: v.slice(0, 3), gyroscope: v.slice(3) };
        },
        rpm(i) { return sample(wasm.rpm, 3, id(i)); },
        scan(options) {
            const { args, geometry, returnsPerBeam, count, multi } = lidarArgs(options);
            const size = multi ? wasm.scan_beam(...args) : wasm.scan(...args);
            check(size === count);
            return lidarFrame(wasm, geometryResult(wasm, size), geometry, returnsPerBeam);
        },
        // Vulkan host conventions: trace to 1.5 * far, then clip the nearest
        // hit. Objects inside near still block farther surfaces.
        scanHost(options) {
            const { args, geometry, count, multi } = lidarArgs(options);
            check(!multi && typeof wasm.scan_host === "function");
            const size = wasm.scan_host(...args);
            check(size === count);
            return lidarFrame(wasm, geometryResult(wasm, size), geometry, 1);
        },
        // Advance the world between beginScan and finish. Body IDs and
        // collision shapes must remain stable. Multiple windows can overlap.
        beginScan(options) {
            check(!vehicleMounted && typeof wasm.scan_window === "function");
            const { args, geometry, returnsPerBeam, count, multi } = lidarArgs(options);
            if (!multi) args.push(1, 0, 0, 0, 0);
            const keys = geometryResult(wasm, wasm.scan_window(...args, true));
            const generation = counts.scanGeneration;
            return {
                startTime: keys[0],
                finish() {
                    // A replaced world may reuse every body index.
                    check(generation === counts.scanGeneration);
                    writeVectors(wasm, wasm.mesh_values, keys);
                    const size = wasm.scan_window(...args, false);
                    const width = geometry[0];
                    check(size === width + count);
                    const result = geometryResult(wasm, size);
                    return lidarFrame(wasm, result.subarray(width), geometry, returnsPerBeam, result.subarray(0, width));
                },
            };
        },
        // Input velocity is world-space. Returns are sensor-relative, positive for recession.
        radar({ width = 1, height = 1, fov = 0, verticalFov = 0, near = 0, far = 100,
                position, rotation, mount, velocity, backscatter } = {}) {
            check([fov, verticalFov, near, far].every(Number.isFinite));
            check(velocity === undefined || (!vehicleMounted && mount === undefined));
            const pose = sensorPose(width, height, position, rotation, mount);
            const speed = velocity === undefined ? [0, 0, 0] : vector(velocity);
            if (backscatter !== undefined) {
                check(backscatter?.length === counts.bodies);
                for (let i = 0; i < counts.bodies; i++) check(backscatter[i] >= 0);
            }
            writeVectors(wasm, wasm.mesh_values, backscatter ?? []);
            const size = wasm.radar(width, height, fov, verticalFov, near, far, ...pose, ...speed);
            check(size === width * height * 9);
            const data = geometryResult(wasm, size);
            return {
                width, height, data,
                process: options => processRadar(wasm, data, options),
                hit(column, row = 0) {
                    const k = 9 * (index(row, height) * width + index(column, width));
                    return data[k + 7] < 0 ? null : {
                        range: data[k], azimuth: data[k + 1], elevation: data[k + 2],
                        velocity: [data[k + 3], data[k + 4], data[k + 5]],
                        rcs: data[k + 6], body: data[k + 7], radialSpeed: data[k + 8],
                    };
                },
            };
        },
        // Bottom-up rows. A miss gives maxDepth metres, a zero world normal and IDs [0, 0].
        depthCamera: options => camera(wasm.depth_camera, { stride: 1, depth: 0 }, options),
        segmentationCamera: options => camera(wasm.segmentation_camera, { stride: 2, label: 0 }, options),
        normalCamera: options => camera(wasm.normal_camera, { stride: 3, normal: 0 }, options),
        surfaceCamera: options => camera(wasm.surface_camera, { stride: 6, depth: 0, normal: 1, label: 4 }, options),
        // Opaque RGBA8 in the same bottom-up order. Direction points toward the light in world space.
        colorCamera(options) {
            check(options && typeof wasm.color_camera === "function" && typeof wasm.color_camera_buffer === "function");
            const args = cameraArgs(options);
            const [width, height] = args;
            const { colors, direction = [0, 0, 1], ambient = 0.2, background = [0, 0, 0] } = options;
            check(Array.isArray(colors) && colors.length === counts.bodies);
            const palette = new Uint8Array(3 * (colors.length + 1));
            for (let i = 0; i <= colors.length; i++) {
                const rgb = i === 0 ? background : colors[i - 1];
                check((Array.isArray(rgb) || ArrayBuffer.isView(rgb)) && rgb.length === 3);
                for (let j = 0; j < 3; j++) palette[3 * i + j] = index(rgb[j], 256);
            }
            writeVectors(wasm, wasm.mesh_values, vector(direction), [ambient]);
            writeBytes(wasm, palette);
            const size = wasm.color_camera(...args);
            check(size === width * height * 4);
            const offset = wasm.color_camera_buffer() >>> 0;
            check(offset);
            return new Uint8Array(wasm.memory.buffer, offset, size).slice();
        },
        tireContact(depth, velocity, omega, mu) {
            const [fx, fy, fz, my, mz] = sample(wasm.tire_contact, 5, depth, ...vector(velocity), omega, mu);
            return { force: [fx, fy, fz], moment: [0, my, mz] };
        },
        drive(engine, cvt, shaftSpeed, throttle, mode = "forward") {
            const direction = ["reverse", "neutral", "forward"].indexOf(mode) - 1;
            const [ratio, motorSpeed, motorTorque, shaftTorque] = sample(wasm.drive, 4,
                engine.maxTorque, engine.maxPower, engine.maxSpeed, cvt.speedStart, cvt.ratioStart,
                cvt.speedEnd, cvt.ratioEnd, cvt.efficiency, shaftSpeed, throttle, direction);
            return { ratio, motorSpeed, motorTorque, shaftTorque };
        },
    };
}

function index(i, count) {
    check(Number.isInteger(i) && i >= 0 && i < count);
    return i;
}

function corners(ids, count) {
    check(ids?.length === 4);
    return Array.from(ids, i => index(i, count));
}

export async function createMesh(source, gravity = [0, 0, 0]) {
    return meshApi(await instantiate(source), gravity);
}

function barState(data) {
    check(data.every(Number.isFinite));
    const [length, restLength, force, strain, stress, mass] = data;
    return { length, restLength, force, strain, stress, mass };
}

function forceRows(values) {
    return Array.from({ length: 4 }, (_, j) => Array.from(values.subarray(3 * j, 3 * j + 3)));
}

function meshApi(wasm, gravity) {
    let nodes, bars, solids;
    const explicitMethods = ["euler", "heun", "rk4", "explicit"];
    const meshContactWidth = 17;
    function edgeIds(edge) {
        check((Array.isArray(edge) || ArrayBuffer.isView(edge)) && edge.length === 2);
        const a = index(edge[0], nodes), b = index(edge[1], nodes);
        check(a !== b);
        return [a, b];
    }
    function faceIds(face, limit = nodes) {
        check((Array.isArray(face) || ArrayBuffer.isView(face)) && face.length === 3);
        const a = index(face[0], limit), b = index(face[1], limit), c = index(face[2], limit);
        check(a !== b && b !== c && a !== c);
        return [a, b, c];
    }
    function faceLinkRecord(link) {
        check(Object.prototype.toString.call(link) === "[object Object]");
        const { node, face, area, offset = 0, ...extra } = link;
        check(Object.keys(extra).length === 0 && Number.isFinite(offset));
        check((Array.isArray(area) || ArrayBuffer.isView(area)) && area.length === 2);
        check(Number.isFinite(area[0]) && Number.isFinite(area[1]));
        return [index(node, nodes), ...faceIds(face), area[0], area[1], offset];
    }
    // ChStaticAnalysis preserves the final finite iterate when the
    // iteration budget expires. The report records convergence separately.
    function doStaticAnalysis(options = {}) {
        check(isArchiveRecord(options));
        const { type = "nonlinear", links = [], ...settings } = options;
        check(Array.isArray(links) && links.length <= nodes);
        check(type === "linear" || type === "nonlinear");
        const { maxIterations = 20, test = "correction", relativeTolerance = 1e-4,
            absoluteTolerance = 1e-8, ...extra } = settings;
        check(!Object.keys(extra).length && (type !== "linear" || !Object.keys(settings).length));
        check(test === "correction" || test === "residual");
        check(Number.isInteger(maxIterations) && maxIterations >= 0 && maxIterations <= 10000);
        check(Number.isFinite(absoluteTolerance) && absoluteTolerance > 0);
        check(Number.isFinite(relativeTolerance) && relativeTolerance >= 0);
        check(test !== "residual" || !("relativeTolerance" in settings));
        const pairs = new Float64Array(2 * links.length);
        for (let i = 0; i < links.length; i++) pairs.set(edgeIds(links[i]), 2 * i);
        writeVectors(wasm, wasm.mesh_values, pairs);
        const method = type === "linear" ? 0 : test === "correction" ? 1 : 2;
        const count = wasm.mesh_static_analysis(method, links.length, maxIterations, relativeTolerance, absoluteTolerance);
        check(count >= 3);
        const data = geometryResult(wasm, count);
        const [iterations, converged, active] = data;
        check(count === 3 + 3 * (active + links.length));
        const rows = (start, length) => Array.from({ length }, (_, i) =>
            Array.from(data.subarray(3 + 3 * (start + i), 6 + 3 * (start + i))));
        return { iterations, converged: !!converged, maxIterations: method === 0 ? 1 : maxIterations,
            positions: rows(0, active), reactions: rows(active, links.length) };
    }
    // Supply synchronous onLoadScaling(scale, index, { positions, reactions })
    // returning [node, loadXYZ] edits. Keep model changes in that return
    // value. State is private to the run until the final increment commits.
    function doIncrementalStatic(options) {
        check(isArchiveRecord(options));
        const { incrementalSteps = 6, maxIterations = 5, test = "correction", relativeTolerance = 1e-4,
            absoluteTolerance = 1e-8, damping = 1, adaptiveNewton = true, initialDelay = 1, growthTolerance = 1,
            links = [], onLoadScaling, ...extra } = options;
        check(!Object.keys(extra).length && typeof onLoadScaling === "function");
        check(typeof adaptiveNewton === "boolean" && (test === "correction" || test === "residual"));
        check(test !== "residual" || !("relativeTolerance" in options));
        check(Array.isArray(links) && links.length <= nodes);
        const pairs = new Float64Array(2 * links.length);
        for (let i = 0; i < links.length; i++) pairs.set(edgeIds(links[i]), 2 * i);
        const settings = [incrementalSteps, maxIterations, relativeTolerance, absoluteTolerance,
            damping, +adaptiveNewton, initialDelay, growthTolerance];
        writeVectors(wasm, wasm.mesh_values, settings, pairs);
        const read = count => {
            check(count >= 5);
            const data = geometryResult(wasm, count);
            const [scale, iterations, reductions, converged, active] = data;
            check(count === 5 + 3 * (active + links.length));
            const rows = (start, length) => Array.from({ length }, (_, i) =>
                Array.from(data.subarray(5 + 3 * (start + i), 8 + 3 * (start + i))));
            return { scale, iterations, reductions, converged: !!converged,
                state: { positions: rows(0, active), reactions: rows(active, links.length) } };
        };
        const count = wasm.mesh_incremental_begin(+(test === "residual"));
        check(count >= 5);
        const increments = [];
        let committed = false;
        try {
            let current = read(count);
            for (let i = 0; i < incrementalSteps; i++) {
                const { scale, state } = current;
                const edits = onLoadScaling(scale, i, state);
                check(Array.isArray(edits) && edits.length <= nodes);
                const data = new Float64Array(4 * edits.length);
                for (let j = 0; j < edits.length; j++) {
                    const pair = edits[j];
                    check(Array.isArray(pair) && pair.length === 2);
                    data[4 * j] = index(pair[0], nodes);
                    data.set(vector(pair[1]), 4 * j + 1);
                }
                writeVectors(wasm, wasm.mesh_values, data);
                current = read(wasm.mesh_incremental_step());
                const { iterations, reductions, converged } = current;
                increments.push({ scale, iterations, reductions, converged });
            }
            check(wasm.mesh_incremental_finish(1));
            committed = true;
            return { ...current.state, increments, maxIterations, incrementalSteps };
        } finally {
            if (!committed) wasm.mesh_incremental_finish(0);
        }
    }
    // Return one { velocity, acceleration } per active XYZ node from
    // onIterationBegin(index, { positions, reactions, motion }). The
    // analysis keeps the last prescribed rates at the corrected pose.
    function doRheonomicStatic(options, defaultIterations = 20, automatic = false) {
        check(isArchiveRecord(options));
        const { maxIterations = defaultIterations, test = "correction", relativeTolerance = 1e-4,
            absoluteTolerance = 1e-8, links = [], onIterationBegin, constraintTimeDerivatives: ct, ...extra } = options;
        check(!Object.keys(extra).length);
        check(automatic ? onIterationBegin === undefined : ct === undefined && typeof onIterationBegin === "function");
        check(test === "correction" || test === "residual");
        check(test !== "residual" || !("relativeTolerance" in options));
        check([maxIterations, relativeTolerance, absoluteTolerance].every(Number.isFinite));
        check(Array.isArray(links) && links.length <= nodes);
        check(ct === undefined || (Array.isArray(ct) && ct.length === links.length));
        const stride = automatic ? 5 : 2;
        const pairs = new Float64Array(stride * links.length);
        for (let i = 0; i < links.length; i++) {
            pairs.set(edgeIds(links[i]), i * stride);
            if (ct !== undefined) pairs.set(vector(ct[i]), i * stride + 2);
        }
        writeVectors(wasm, wasm.mesh_values, pairs);
        const read = count => {
            check(count >= 4);
            const data = geometryResult(wasm, count);
            const [calls, iterations, converged, active] = data;
            const offset = 4 + 3 * (active + links.length);
            check(count === offset + 6 * active);
            const xyz = i => Array.from(data.subarray(i, i + 3));
            const positions = Array.from({ length: active }, (_, i) => xyz(4 + 3 * i));
            const reactions = links.map((_, i) => xyz(4 + 3 * (active + i)));
            const motion = Array.from({ length: active }, (_, i) =>
                ({ velocity: xyz(offset + 6 * i), acceleration: xyz(offset + 6 * i + 3) }));
            return { calls, iterations, converged: !!converged, state: { positions, reactions, motion } };
        };
        const args = [+(test === "residual"), maxIterations, relativeTolerance, absoluteTolerance];
        if (automatic) {
            const result = read(wasm.mesh_automatic_rheonomic(...args));
            const { calls: positionSolves, iterations: velocitySolves, converged, state } = result;
            return { positionSolves, velocitySolves, maxIterations, converged, ...state };
        }
        const n = wasm.mesh_rheonomic_begin(...args);
        check(n >= 4);
        let committed = false;
        try {
            let current = read(n);
            while (!current.converged && current.calls < maxIterations) {
                const active = current.state.positions.length;
                const rates = onIterationBegin(current.calls, current.state);
                check(Array.isArray(rates) && rates.length === active);
                const data = new Float64Array(6 * active);
                for (let i = 0; i < active; i++) {
                    check(isArchiveRecord(rates[i]));
                    const { velocity, acceleration, ...unknown } = rates[i];
                    check(!Object.keys(unknown).length);
                    data.set(vector(velocity), 6 * i);
                    data.set(vector(acceleration), 6 * i + 3);
                }
                writeVectors(wasm, wasm.mesh_values, data);
                current = read(wasm.mesh_rheonomic_step());
            }
            check(wasm.mesh_rheonomic_finish(1));
            committed = true;
            const { calls, iterations, converged, state } = current;
            return { calls, iterations, maxIterations, converged, ...state };
        } finally {
            if (!committed) wasm.mesh_rheonomic_finish(0);
        }
    }
    function meshConstraints(links, maxIterations, tolerance, kind, body, dt) {
        const dynamic = kind === "dynamic";
        const multiple = dynamic || kind === "bodies";
        const movable = multiple || kind === "body";
        if (multiple) check(Array.isArray(body) && body.length > 0);
        const bodies = multiple ? body : movable ? [body] : [];
        check(Array.isArray(links) && links.length <= nodes * Math.max(1, bodies.length));
        const stepFaces = kind === "stepFaces";
        if (dynamic || stepFaces) {
            check(Number.isFinite(dt) && dt > 0);
        } else {
            check(links.length >= 2 * bodies.length);
            check(Number.isInteger(maxIterations) && maxIterations > 0 && maxIterations <= 2147483647);
            check(Number.isFinite(tolerance) && tolerance > 0);
        }
        const frameLinks = kind === "frames" || movable;
        const stride = multiple ? 10 : frameLinks ? 9 : (stepFaces || kind === "faces") ? 7 : 2;
        const records = new Float64Array(stride * links.length);
        for (let i = 0; i < links.length; i++) {
            if (kind === "links") {
                records.set(edgeIds(links[i]), 2 * i);
                continue;
            }
            check(Object.prototype.toString.call(links[i]) === "[object Object]");
            if (frameLinks) {
                const { node, position, rotation = [1, 0, 0, 0], axes = [true, true, true], ...extra } = links[i];
                if (multiple) {
                    records[stride * i] = index(extra.body, bodies.length);
                    delete extra.body;
                }
                check(Object.keys(extra).length === 0 && Array.isArray(axes) && axes.length === 3);
                check(Array.from(axes).every(v => typeof v === "boolean") && axes.some(Boolean));
                check((Array.isArray(rotation) || ArrayBuffer.isView(rotation)) && rotation.length === 4);
                check(Array.from(rotation).every(Number.isFinite));
                const mask = Number(axes[0]) + 2 * axes[1] + 4 * axes[2];
                records.set([index(node, nodes), ...vector(position), ...rotation, mask], stride * i + Number(multiple));
                continue;
            }
            records.set(faceLinkRecord(links[i]), 7 * i);
        }
        const width = dynamic ? 26 : 14;
        const header = new Float64Array(width * bodies.length);
        for (let i = 0; i < bodies.length; i++) {
            check(Object.prototype.toString.call(bodies[i]) === "[object Object]");
            const { position, rotation = [1, 0, 0, 0], mass, force = [0, 0, 0], torque = [0, 0, 0], ...extra } = bodies[i];
            if (dynamic) {
                const { inertia, inertiaXY = [0, 0, 0], velocity = [0, 0, 0], angularVelocity = [0, 0, 0] } = extra;
                const moments = vector(inertia);
                check(moments.every(x => x > 0));
                header.set([...moments, ...vector(velocity), ...vector(angularVelocity), ...vector(inertiaXY)], width * i + 14);
                delete extra.inertia;
                delete extra.inertiaXY;
                delete extra.velocity;
                delete extra.angularVelocity;
            }
            check(Object.keys(extra).length === 0 && Number.isFinite(mass) && mass > 0);
            check((Array.isArray(rotation) || ArrayBuffer.isView(rotation)) && rotation.length === 4);
            check(Array.from(rotation).every(Number.isFinite));
            header.set([...vector(position), ...rotation, mass, ...vector(force), ...vector(torque)], width * i);
        }
        writeVectors(wasm, wasm.mesh_values, header, records);
        if (stepFaces) {
            check(wasm.mesh_step_chrono_faces(dt, links.length) === links.length);
            if (!links.length) return [];
            const data = geometryResult(wasm, 3 * links.length);
            return links.map((_, i) => Array.from(data.subarray(3 * i, 3 * i + 3)));
        }
        if (dynamic) {
            const start = 13 * bodies.length;
            const size = start + 3 * links.length;
            check(wasm.mesh_step_chrono_bodies_xy(dt, bodies.length, links.length) === size);
            const data = geometryResult(wasm, size);
            const read = (offset, count = 3) => Array.from(data.subarray(offset, offset + count));
            const states = bodies.map((_, i) => ({
                position: read(13 * i),
                rotation: read(13 * i + 3, 4),
                velocity: read(13 * i + 7),
                angularVelocity: read(13 * i + 10),
            }));
            return { states, forces: links.map((_, i) => read(start + 3 * i)) };
        }
        const solve = movable ? wasm.mesh_static_body : kind === "frames" ? wasm.mesh_static_frames
            : kind === "faces" ? wasm.mesh_static_faces : wasm.mesh_static_links;
        const corrections = multiple
            ? wasm.mesh_static_bodies(bodies.length, links.length, maxIterations, tolerance)
            : solve(links.length, maxIterations, tolerance);
        check(corrections >= 0);
        const start = 7 * bodies.length;
        const data = links.length ? geometryResult(wasm, start + 3 * links.length) : [];
        const forces = Array.from({ length: links.length }, (_, i) =>
            Array.from(data.subarray(start + 3 * i, start + 3 * i + 3)));
        if (movable) {
            const poses = bodies.map((_, i) => ({
                position: Array.from(data.subarray(7 * i, 7 * i + 3)),
                rotation: Array.from(data.subarray(7 * i + 3, 7 * i + 7)),
            }));
            return multiple ? { poses, corrections, forces } : { ...poses[0], corrections, forces };
        }
        return { corrections, forces };
    }
    function contactSettings(settings) {
        check(Object.prototype.toString.call(settings) === "[object Object]");
        const { radius, friction, ...extra } = settings;
        check(Object.keys(extra).length === 0 && Number.isFinite(radius) && radius > 0);
        check(Number.isFinite(friction) && friction >= 0);
        return [radius, friction];
    }
    function contactRecords(kind, nodeIds, faces, edges, operation, settings, sweep) {
        check(typeof operation === "function");
        check(Array.isArray(nodeIds) || ArrayBuffer.isView(nodeIds));
        check(Array.isArray(faces) && Array.isArray(edges));
        const parameters = settings.flatMap(contactSettings);
        const n = nodeIds.length, m = faces.length, k = edges.length;
        check(n <= 100000 && m <= 100000 && n * m + k * (k - 1) / 2 <= 10000000);
        const counts = kind === "faces" ? [n, m] : kind === "edges" ? [k] : [n, m, k];
        const idCount = n + 3 * m + 2 * k;
        const ids = new Float64Array(idCount + (sweep ? k : 0));
        for (let i = 0; i < n; i++) ids[i] = index(nodeIds[i], nodes);
        for (let i = 0; i < m; i++) ids.set(faceIds(faces[i]), n + 3 * i);
        for (let i = 0; i < k; i++) ids.set(edgeIds(edges[i]), n + 3 * m + 2 * i);
        if (sweep) {
            const { radii, friction } = sweep;
            check((Array.isArray(radii) || ArrayBuffer.isView(radii)) && radii.length === k);
            check(Number.isFinite(friction) && friction >= 0);
            for (let i = 0; i < k; i++) {
                const radius = radii[i];
                check(Number.isFinite(radius) && radius >= 0);
                ids[idCount + i] = radius;
            }
            parameters.push(friction);
        }
        writeVectors(wasm, wasm.mesh_values, ids);
        return readContactRecords(kind, operation(...counts, ...parameters), Boolean(sweep));
    }
    function readContactRecords(kind, size, swept) {
        const header = kind === "mixed" ? 1 : 0;
        const edgeStride = swept ? 7 : 6;
        check(size >= header && size <= header + edgeStride * 33333);
        const data = size ? geometryResult(wasm, size) : [];
        const faceCount = header ? data[0] : kind === "faces" ? size / 6 : 0;
        check(Number.isInteger(faceCount) && faceCount >= 0 && faceCount <= 33333);
        const edgeStart = header + 6 * faceCount;
        const edgeCount = (size - edgeStart) / edgeStride;
        check(Number.isInteger(edgeCount) && edgeCount >= 0 && faceCount + edgeCount <= 33333);
        return {
            faces: Array.from({ length: faceCount }, (_, i) => {
                const j = header + 6 * i;
                return { node: data[j], face: [data[j + 1], data[j + 2], data[j + 3]],
                    radius: data[j + 4], friction: data[j + 5] };
            }),
            edges: Array.from({ length: edgeCount }, (_, i) => {
                const j = edgeStart + edgeStride * i;
                const first = [data[j], data[j + 1]], second = [data[j + 2], data[j + 3]];
                return swept ? { first, second, radii: [data[j + 4], data[j + 5]], friction: data[j + 6] }
                    : { first, second, radius: data[j + 4], friction: data[j + 5] };
            }),
        };
    }
    function hasBounce(contact) {
        return contact?.restitution !== undefined || contact?.bounceThreshold !== undefined;
    }
    function writeBounce(records, start, restitution = 0, bounceThreshold = 0.1) {
        check(Number.isFinite(restitution) && restitution >= 0 && restitution <= 1);
        check(Number.isFinite(bounceThreshold) && bounceThreshold >= 0);
        records[start] = restitution;
        records[start + 1] = bounceThreshold;
    }
    function nonnegativePair(values) {
        check((Array.isArray(values) || ArrayBuffer.isView(values)) && values.length === 2);
        const a = values[0], b = values[1];
        check(Number.isFinite(a) && a >= 0 && Number.isFinite(b) && b >= 0 && Number.isFinite(a + b));
        return [a, b];
    }
    function edgeRadii(radius, radii) {
        if (radii === undefined) {
            check(Number.isFinite(radius) && radius > 0);
            // Preserve the total even when halving a subnormal radius.
            return [radius / 2, radius - radius / 2];
        }
        check(radius === undefined);
        const pair = nonnegativePair(radii);
        check(pair[0] + pair[1] > 0);
        return pair;
    }
    function writeSurfaces(first, second = []) {
        const n = first.length, m = second.length;
        const ids = new Float64Array(3 * (n + m));
        for (let i = 0; i < n; i++) ids.set(faceIds(first[i]), 3 * i);
        for (let i = 0; i < m; i++) ids.set(faceIds(second[i]), 3 * (n + i));
        writeVectors(wasm, wasm.mesh_values, ids);
    }
    function surfaceContacts(operation, first, second, radii, friction, envelopes = []) {
        check(typeof operation === "function");
        check(Array.isArray(first) && Array.isArray(second));
        const n = first.length, m = second.length;
        check(n <= 100000 && m <= 100000 && 15 * n * m <= 10000000);
        const [a, b] = edgeRadii(undefined, radii);
        check(Number.isFinite(friction) && friction >= 0);
        writeSurfaces(first, second);
        return operation(n, m, a, b, ...envelopes, friction);
    }
    function meshContact(data, j, triple) {
        return { first: triple(j), second: triple(j + 3), pointA: triple(j + 6),
            pointB: triple(j + 9), normal: triple(j + 12), distance: data[j + 15], friction: data[j + 16] };
    }
    function readMeshContacts(size) {
        const count = size / meshContactWidth;
        check(Number.isInteger(count) && count >= 0 && count <= 33333);
        if (!count) return [];
        const data = geometryResult(wasm, size);
        const triple = i => [data[i], data[i + 1], data[i + 2]];
        return Array.from({ length: count }, (_, i) => meshContact(data, i * meshContactWidth, triple));
    }
    function projectionOptions(dt, count, options) {
        check(Number.isFinite(dt) && dt > 0);
        check(Object.prototype.toString.call(options) === "[object Object]");
        const { method = "explicit", stabilization = 0.8, maxRecoverySpeed = 0,
            maxIterations = 50, omega = 1, sharpness = 1, tolerance = 0, ...unknown } = options;
        const code = explicitMethods.indexOf(method);
        check(code >= 0 && Object.keys(unknown).length === 0);
        check(Number.isFinite(stabilization) && stabilization >= 0 && stabilization <= 1);
        check(Number.isFinite(maxRecoverySpeed) && maxRecoverySpeed >= 0);
        checkSweepSettings(maxIterations, omega, sharpness, tolerance);
        check(3 * count <= 100000 && 3 * count * maxIterations <= 100000000);
        return { code, settings: [stabilization, maxRecoverySpeed, maxIterations, omega, sharpness, tolerance] };
    }
    function smoothStep(dt, contacts, operation, parameters, header = [], attachments = 0) {
        check(Number.isFinite(dt) && dt > 0 && Array.isArray(contacts));
        const records = new Float64Array(meshContactWidth * contacts.length);
        for (let i = 0; i < contacts.length; i++) {
            const contact = contacts[i];
            check(Object.prototype.toString.call(contact) === "[object Object]");
            writeMeshContact(records, i * meshContactWidth, contact, false, true);
        }
        writeVectors(wasm, wasm.mesh_values, header, records);
        const total = contacts.length + attachments;
        check(operation(dt, contacts.length, ...parameters) === total);
        if (!total) return [];
        const data = geometryResult(wasm, 3 * total);
        return Array.from({ length: total }, (_, i) => Array.from(data.subarray(3 * i, 3 * i + 3)));
    }
    function smoothPairHeader(settings, surfaces) {
        check(settings !== null && Array.isArray(surfaces) && surfaces.length === 2);
        return [...smoothSurface(surfaces[0]), ...smoothSurface(surfaces[1])];
    }
    function smoothSurface(surface) {
        check(Object.prototype.toString.call(surface) === "[object Object]");
        const { restitution = 0.4, coefficients = {}, elasticity = {}, ...extra } = surface;
        check(!Object.keys(extra).length && Number.isFinite(restitution));
        check(Object.prototype.toString.call(elasticity) === "[object Object]");
        const { young = 2e5, poisson = 0.3, ...other } = elasticity;
        check(!Object.keys(other).length && Number.isFinite(young) && Number.isFinite(poisson));
        return [restitution, ...smcCoefficients(coefficients), young, poisson];
    }
    function writeMeshContact(records, start, contact, extended, smooth = false) {
        if (smooth) check(!("restitution" in contact || "bounceThreshold" in contact));
        const { first, second, pointA, pointB, normal, distance, friction,
            restitution, bounceThreshold, ...extra } = contact;
        check(Object.keys(extra).length === 0 && Number.isFinite(distance));
        check(Number.isFinite(friction) && friction >= 0);
        const a = faceIds(first), b = faceIds(second);
        check(!a.some(id => b.includes(id)));
        records.set([...a, ...b, ...vector(pointA), ...vector(pointB), ...vector(normal),
            distance, friction], start);
        if (extended) writeBounce(records, start + meshContactWidth, restitution, bounceThreshold);
    }
    function project(dt, links, contacts, options, kind, edges) {
        check(Array.isArray(links) && Array.isArray(contacts));
        const withEdges = kind === "edges" || kind === "mixed";
        check(!withEdges || Array.isArray(edges));
        const linkCount = links.length, contactCount = contacts.length, edgeCount = withEdges ? edges.length : 0;
        const count = linkCount + contactCount + edgeCount;
        const { code, settings } = projectionOptions(dt, count, options);
        // Keep the original exports when no optional fields are requested.
        // Edge-only impacts use the mixed export with zero faces.
        const swept = withEdges && edges.some(p => p?.radii !== undefined);
        const edgeImpacts = swept || (withEdges && edges.some(hasBounce));
        const edgeStride = swept ? 9 : edgeImpacts ? 8 : 6;
        const mixed = kind === "mixed" || edgeImpacts;
        const extended = mixed || ["planes", "faces", "meshContacts"].includes(kind) && contacts.some(p =>
            hasBounce(p) || (kind === "planes" && p?.velocity !== undefined));
        let operation = wasm.mesh_step_projected, stride = 0;
        if (mixed) {
            operation = swept ? wasm.mesh_step_projected_swept_mixed
                : edgeImpacts ? wasm.mesh_step_projected_mixed_impacts : wasm.mesh_step_projected_mixed;
            stride = 8;
        } else if (kind === "faces") {
            operation = extended ? wasm.mesh_step_projected_face_impacts : wasm.mesh_step_projected_faces;
            stride = extended ? 8 : 6;
        } else if (kind === "edges") {
            operation = wasm.mesh_step_projected_edges;
        } else if (kind === "triangles") {
            operation = wasm.mesh_step_projected_triangles;
            stride = 12;
        } else if (kind === "meshContacts") {
            operation = extended ? wasm.mesh_step_projected_mesh_impacts : wasm.mesh_step_projected_mesh_contacts;
            stride = extended ? meshContactWidth + 2 : meshContactWidth;
        } else if (kind === "planes") {
            operation = extended ? wasm.mesh_step_projected_surfaces : wasm.mesh_step_projected_contacts;
            stride = extended ? 11 : 6;
        }
        check(typeof operation === "function");
        const edgeStart = 2 * linkCount + stride * contactCount;
        const records = new Float64Array(edgeStart + edgeStride * edgeCount);
        for (let i = 0; i < linkCount; i++) records.set(edgeIds(links[i]), 2 * i);
        for (let i = 0; i < contactCount; i++) {
            const contact = contacts[i];
            check(Object.prototype.toString.call(contact) === "[object Object]");
            const start = 2 * linkCount + stride * i;
            if (kind === "meshContacts") {
                writeMeshContact(records, start, contact, extended);
                continue;
            }
            const { node, friction, ...geometry } = contact;
            check(Number.isFinite(friction) && friction >= 0);
            records[start] = index(node, nodes);
            if (kind === "faces" || kind === "mixed") {
                const { face, radius, restitution, bounceThreshold, ...extra } = geometry;
                check(Object.keys(extra).length === 0 && Number.isFinite(radius) && radius > 0);
                const ids = faceIds(face);
                check(!ids.includes(node));
                records.set([...ids, radius, friction], start + 1);
                if (extended) writeBounce(records, start + 6, restitution, bounceThreshold);
                continue;
            }
            if (kind === "triangles") {
                const { vertices, radius, ...extra } = geometry;
                check(Object.keys(extra).length === 0 && Number.isFinite(radius) && radius > 0);
                check(Array.isArray(vertices) && vertices.length === 3);
                for (let j = 0; j < 3; j++) records.set(vector(vertices[j]), start + 1 + 3 * j);
                records[start + 10] = radius;
                records[start + 11] = friction;
                continue;
            }
            const { normal, offset, velocity = [0, 0, 0], restitution, bounceThreshold, ...extra } = geometry;
            check(Object.keys(extra).length === 0 && Number.isFinite(offset));
            records.set([...vector(normal), offset, friction], start + 1);
            if (extended) {
                records.set(vector(velocity), start + 6);
                writeBounce(records, start + 9, restitution, bounceThreshold);
            }
        }
        for (let i = 0; i < edgeCount; i++) {
            const pair = edges[i];
            check(Object.prototype.toString.call(pair) === "[object Object]");
            const { first, second, radius, radii, friction, restitution, bounceThreshold, ...extra } = pair;
            check(Object.keys(extra).length === 0 && Number.isFinite(friction) && friction >= 0);
            const [a, b] = edgeIds(first), [c, d] = edgeIds(second);
            check(a !== c && a !== d && b !== c && b !== d);
            const start = edgeStart + edgeStride * i;
            if (swept) {
                records.set([a, b, c, d, ...edgeRadii(radius, radii), friction], start);
            } else {
                check(radii === undefined && Number.isFinite(radius) && radius > 0);
                records.set([a, b, c, d, radius, friction], start);
            }
            if (edgeImpacts) writeBounce(records, start + edgeStride - 2, restitution, bounceThreshold);
        }
        writeVectors(wasm, wasm.mesh_values, records);
        const counts = [linkCount];
        if (stride) counts.push(contactCount);
        if (withEdges) counts.push(edgeCount);
        const size = operation(dt, code, ...counts, ...settings);
        check(size === 3 * count);
        if (!size) return [];
        const data = geometryResult(wasm, size);
        return Array.from({ length: count }, (_, i) => Array.from(data.subarray(3 * i, 3 * i + 3)));
    }
    const complianceFields = ["normal", "tangent", "damping"];
    const cohesionFields = [...complianceFields, "cohesion"];
    const resistanceFields = [...cohesionFields, "rolling", "spinning", "rollingCompliance", "spinningCompliance"];
    function surfaceMaterial(value, fields) {
        check(Object.prototype.toString.call(value) === "[object Object]");
        const { friction, restitution, ...extra } = value;
        check(Number.isFinite(friction) && friction >= 0);
        check(Number.isFinite(restitution) && restitution >= 0 && restitution <= 1);
        check(Object.keys(extra).every(key => fields.includes(key)));
        const record = [friction, restitution];
        for (const key of fields) {
            const coefficient = extra[key] === undefined ? 0 : extra[key];
            check(Number.isFinite(coefficient) && coefficient >= 0);
            record.push(coefficient);
        }
        return record;
    }
    function rigidBodyInput(body, indexed, remainingVertices, remainingFaces) {
        check(Object.prototype.toString.call(body) === "[object Object]");
        const { vertices, faces: rigidFaces, mass, inertia, position = [0, 0, 0], rotation = [1, 0, 0, 0],
            velocity = [0, 0, 0], angularVelocity = [0, 0, 0], ...extra } = body;
        check(Object.keys(extra).length === 0 && Array.isArray(vertices));
        const vertexCount = vertices.length;
        if (indexed) {
            check(vertexCount >= 3 && vertexCount <= remainingVertices && Array.isArray(rigidFaces));
            check(rigidFaces.length >= 1 && rigidFaces.length <= remainingFaces);
        } else check(vertexCount === 3 && !Object.hasOwn(body, "faces"));
        const rigidCount = indexed ? rigidFaces.length : 1;
        check(Number.isFinite(mass) && mass > 0);
        const moments = vector(inertia);
        check(moments.every(x => x > 0));
        const geometryLength = 3 * (vertexCount + (indexed ? rigidCount : 0));
        const record = new Float64Array(geometryLength + 17);
        for (let i = 0; i < vertexCount; i++) record.set(vector(vertices[i]), 3 * i);
        if (indexed) {
            for (let i = 0; i < rigidCount; i++) record.set(faceIds(rigidFaces[i], vertexCount), 3 * (vertexCount + i));
        }
        record.set([mass, ...moments, ...vector(position), ...vehicleRotation(rotation),
            ...vector(velocity), ...vector(angularVelocity)], geometryLength);
        return { record, vertexCount, rigidCount };
    }
    function stepRigid(dt, body, faces, radii, material, options, kind, filters, prescribed, links) {
        const linkedResistance = kind === "stackResistanceLinked";
        const linked = linkedResistance || kind === "stackLinked";
        if (linked) check(Array.isArray(links));
        const linkCount = linked ? links.length : 0;
        const fixedStack = kind === "stackFixed";
        const kinematic = kind === "stackKinematic";
        const resistance = linkedResistance || kind === "stackResistance";
        const cohesive = resistance || kind === "stackCohesive";
        const compliant = cohesive || kind === "stackCompliant";
        const hasFlags = fixedStack || kinematic || compliant;
        const faceMargins = hasFlags || kind === "stackFaceMargins";
        const faceMaterials = faceMargins || kind === "stackFaceMaterials";
        const faceFiltered = faceMaterials || kind === "stackFaceFiltered";
        const filtered = faceFiltered || kind === "stackFiltered";
        const perSurface = filtered || kind === "stackMargins";
        const stack = linked || perSurface || kind === "stack";
        const multiple = stack || kind === "triangles" || kind === "meshes"
            || kind === "combinedMeshes" || kind === "materialMeshes";
        const indexed = kind !== "triangle" && kind !== "triangles";
        const separate = stack || kind === "materials" || kind === "materialMeshes";
        const combined = kind === "combined" || kind === "combinedMeshes" || separate;
        check(Object.prototype.toString.call(options) === "[object Object]" && Array.isArray(faces));
        check(faces.length <= 65536);
        if (perSurface) check(!("envelopes" in options));
        const { envelopes = [0, 0], restitution, bounceThreshold, ...projection } = options;
        const pair = nonnegativePair(envelopes);
        const impact = indexed || multiple || restitution !== undefined || bounceThreshold !== undefined;
        const extended = impact || pair[0] > 0 || pair[1] > 0;
        let step;
        if (linkedResistance) step = wasm.mesh_step_rigid_stack_resistance_linked;
        else if (resistance) step = wasm.mesh_step_rigid_stack_resistance;
        else if (cohesive) step = wasm.mesh_step_rigid_stack_cohesive;
        else if (compliant) step = wasm.mesh_step_rigid_stack_compliant;
        else if (kinematic) step = wasm.mesh_step_rigid_stack_kinematic;
        else if (fixedStack) step = wasm.mesh_step_rigid_stack_fixed;
        else if (faceMargins) step = wasm.mesh_step_rigid_stack_face_margins;
        else if (faceMaterials) step = wasm.mesh_step_rigid_stack_face_materials;
        else if (faceFiltered) step = wasm.mesh_step_rigid_stack_face_filtered;
        else if (filtered) step = wasm.mesh_step_rigid_stack_filtered;
        else if (perSurface) step = wasm.mesh_step_rigid_stack_with_margins;
        else if (linked) step = wasm.mesh_step_rigid_stack_linked;
        else if (stack) step = wasm.mesh_step_rigid_stack;
        else if (multiple && separate) step = wasm.mesh_step_rigid_meshes_with_materials;
        else if (multiple && combined) step = wasm.mesh_step_rigid_meshes_with_self_contact;
        else if (multiple) step = indexed ? wasm.mesh_step_rigid_meshes : wasm.mesh_step_rigid_triangles;
        else if (separate) step = wasm.mesh_step_rigid_mesh_with_materials;
        else if (combined) step = wasm.mesh_step_rigid_mesh_with_self_contact;
        else if (kind === "tracked") step = wasm.mesh_step_rigid_mesh_tracked;
        else if (indexed) step = wasm.mesh_step_rigid_mesh;
        else if (impact) step = wasm.mesh_step_rigid_triangle_impact;
        else step = extended ? wasm.mesh_step_rigid_triangle_with_envelopes : wasm.mesh_step_rigid_triangle;
        check(typeof step === "function");
        if (multiple) check(Array.isArray(body) && body.length >= 1 && body.length <= 256);
        const bodyCount = multiple ? body.length : 1, faceCount = faces.length;
        if (hasFlags) check(Array.isArray(prescribed) && prescribed.length === bodyCount);
        const records = [], layouts = [], flags = [];
        let vertices = 0, rigidFaces = 0, bodyWidth = 0, maxPairHits = 0;
        for (let i = 0; i < bodyCount; i++) {
            const input = multiple ? body[i] : body;
            const { record, vertexCount, rigidCount } =
                rigidBodyInput(input, indexed, 65536 - vertices, 65536 - rigidFaces);
            if (hasFlags) {
                const flag = prescribed[i];
                check(typeof flag === "boolean");
                // The final six values are linear and angular velocity.
                if (fixedStack && flag) check(record.subarray(-6).every(x => x === 0));
                flags.push(Number(flag));
            }
            // Count only pairs with earlier bodies. The 65,536 total face
            // limit keeps this product exact as a JavaScript number.
            if (stack) maxPairHits += 4 * rigidCount * rigidFaces;
            vertices += vertexCount;
            rigidFaces += rigidCount;
            if (multiple && indexed) {
                records.push([vertexCount, rigidCount]);
                bodyWidth += 2;
            }
            const base = bodyWidth;
            records.push(record);
            bodyWidth += record.length;
            layouts.push({ base, state: bodyWidth - 17, vertexCount, rigidCount });
        }
        const maxHits = 4 * rigidFaces * faceCount;
        const maxSelfHits = combined ? 2 * faceCount * (faceCount - 1) : 0;
        // Rust charges actual solver rows after collision filtering.
        const { code, settings } = projectionOptions(dt, linkCount, projection);
        const limit = Math.floor(Math.min(100000, 100000000 / settings[2]) / 3);
        check(explicitMethods[code] === "explicit");
        const contact = [], coefficients = [];
        if (perSurface) {
            const marginCount = bodyCount + (faceMargins ? faceCount : 1);
            check(Array.isArray(radii) && radii.length === marginCount);
            let minBodyRadius = Infinity;
            for (let i = 0; i < marginCount; i++) {
                const margins = nonnegativePair(radii[i]);
                if (i < bodyCount) minBodyRadius = Math.min(minBodyRadius, margins[0]);
                else check(minBodyRadius + margins[0] > 0);
                coefficients.push(...margins);
            }
        } else {
            contact.push(...edgeRadii(undefined, radii));
            if (extended) contact.push(...pair);
        }
        if (separate) {
            const materialCount = bodyCount + (faceMaterials ? faceCount : 1);
            check(Array.isArray(material) && material.length === materialCount && !("restitution" in options));
            const threshold = bounceThreshold === undefined ? 0.1 : bounceThreshold;
            check(Number.isFinite(threshold) && threshold >= 0);
            // The single-body export takes two pairs inline. A batch passes
            // its variable-length list through the shared data buffer.
            const target = multiple ? coefficients : contact;
            const fields = resistance ? resistanceFields : cohesive ? cohesionFields : compliant ? complianceFields : [];
            for (let i = 0; i < materialCount; i++) target.push(...surfaceMaterial(material[i], fields));
            if (filtered) {
                const filterCount = bodyCount + (faceFiltered ? faceCount : 1);
                check(Array.isArray(filters) && filters.length === filterCount);
                for (let i = 0; i < filterCount; i++) {
                    const [family, mask] = nonnegativePair(filters[i]);
                    check(Number.isInteger(family) && family < 15 && Number.isInteger(mask) && mask <= 0x7fff);
                    coefficients.push(family, mask);
                }
            }
            contact.push(threshold);
        } else {
            check(Number.isFinite(material) && material >= 0);
            contact.push(material);
            if (impact) writeBounce(contact, contact.length, restitution, bounceThreshold);
        }
        const ids = new Float64Array(3 * faceCount);
        for (let i = 0; i < faceCount; i++) ids.set(faceIds(faces[i]), 3 * i);
        const linkIds = new Float64Array(2 * linkCount);
        for (let i = 0; i < linkCount; i++) linkIds.set(edgeIds(links[i]), 2 * i);
        writeVectors(wasm, wasm.mesh_values, ...records, ids, coefficients, flags, linkIds);
        const counts = multiple ? [bodyCount, faceCount] : indexed ? [vertices, rigidFaces, faceCount] : [faceCount];
        if (linked) counts.push(linkCount);
        const size = step(dt, ...counts, ...contact, ...settings);
        const stride = 16 + Number(indexed) + Number(multiple);
        const start = bodyWidth + (combined ? 2 : 0) + Number(stack);
        const selfStride = meshContactWidth + 3, pairStride = resistance ? 20 : 17;
        check(size >= start && size <= start + 3 * linkCount + Math.min(20 * (limit - linkCount), stride * maxHits + selfStride * maxSelfHits + pairStride * maxPairHits));
        const data = geometryResult(wasm, size);
        const count = combined ? data[bodyWidth] : (size - start) / stride;
        const selfCount = combined ? data[bodyWidth + 1] : 0;
        const pairCount = stack ? data[bodyWidth + 2] : 0;
        check(Number.isInteger(count) && count >= 0 && count <= maxHits);
        check(Number.isInteger(selfCount) && selfCount >= 0 && selfCount <= maxSelfHits);
        check(Number.isInteger(pairCount) && pairCount >= 0 && pairCount <= maxPairHits);
        check(count + selfCount + pairCount + linkCount <= limit);
        const selfStart = start + stride * count, pairStart = selfStart + selfStride * selfCount;
        const linkStart = pairStart + pairStride * pairCount;
        check(size === linkStart + 3 * linkCount);
        const triple = i => [data[i], data[i + 1], data[i + 2]];
        const updated = layouts.map(({ base, state, vertexCount, rigidCount }) => {
            const result = {
                vertices: Array.from({ length: vertexCount }, (_, j) => triple(base + 3 * j)),
                mass: data[state], inertia: triple(state + 1),
                position: triple(state + 4), rotation: Array.from(data.subarray(state + 7, state + 11)),
                velocity: triple(state + 11), angularVelocity: triple(state + 14),
            };
            if (indexed) result.faces = Array.from({ length: rigidCount }, (_, j) => triple(base + 3 * (vertexCount + j)));
            return result;
        });
        const contacts = Array.from({ length: count }, (_, i) => {
            const offset = start + stride * i;
            const bodyIndex = multiple ? index(data[offset], bodyCount) : 0;
            const j = offset + Number(multiple) + Number(indexed);
            const hit = { face: triple(j), pointA: triple(j + 3), pointB: triple(j + 6), normal: triple(j + 9),
                distance: data[j + 12], force: triple(j + 13) };
            if (multiple) hit.bodyIndex = bodyIndex;
            if (indexed) hit.rigidFace = index(data[j - 1], layouts[bodyIndex].rigidCount);
            return hit;
        });
        const result = multiple ? { bodies: updated, contacts } : { body: updated[0], contacts };
        if (!combined) return result;
        result.selfContacts = Array.from({ length: selfCount }, (_, i) => {
            const j = selfStart + i * selfStride;
            return { ...meshContact(data, j, triple), force: triple(j + meshContactWidth) };
        });
        if (linked) result.linkForces = Array.from({ length: linkCount }, (_, i) => triple(linkStart + 3 * i));
        if (stack) {
            result.pairs = Array.from({ length: pairCount }, (_, i) => {
                const j = pairStart + i * pairStride;
                const bodies = [index(data[j], bodyCount), index(data[j + 1], bodyCount)];
                check(bodies[0] !== bodies[1]);
                const faces = bodies.map((id, k) => index(data[j + 2 + k], layouts[id].rigidCount));
                const hit = { bodies, faces, pointA: triple(j + 4), pointB: triple(j + 7), normal: triple(j + 10),
                    distance: data[j + 13], force: triple(j + 14) };
                if (resistance) hit.torque = triple(j + 17);
                return hit;
            });
        }
        return result;
    }
    const reset = (g = [0, 0, 0]) => {
        check(wasm.mesh_reset(...vector(g)));
        nodes = bars = solids = 0;
    };
    reset(gravity);
    return {
        reset,
        get time() { return wasm.mesh_time(); },
        addNode(position, fixed = false, mass = 0) {
            check(typeof fixed === "boolean" && Number.isFinite(mass) && mass >= 0);
            check(wasm.mesh_node_with_mass(...vector(position), fixed, mass) === nodes);
            return nodes++;
        },
        addBar(a, b, { area, density, young, damping = 0 }) {
            check([area, density, young, damping].every(Number.isFinite));
            check(wasm.mesh_bar(index(a, nodes), index(b, nodes), area, density, young, damping) === bars);
            return bars++;
        },
        addTetra(ids, { density, young, poisson }) {
            check([density, young, poisson].every(Number.isFinite));
            check(wasm.mesh_tetra(...corners(ids, nodes), density, young, poisson) === solids);
            return solids++;
        },
        setTetraDamping(i, damping) {
            const { alpha, beta } = damping ?? {};
            check(Number.isFinite(alpha) && Number.isFinite(beta));
            check(wasm.mesh_set_tetra_damping(index(i, solids), alpha, beta));
        },
        tetraDampingForces(i) {
            const size = wasm.mesh_tetra_damping_forces(index(i, solids));
            check(size === 12);
            return forceRows(geometryResult(wasm, size));
        },
        tetraCorotated(i) {
            const size = wasm.mesh_tetra_corotated(index(i, solids));
            check(size === 24);
            const data = geometryResult(wasm, size);
            check(data.every(Number.isFinite));
            return { strain: Array.from(data.subarray(0, 6)), stress: Array.from(data.subarray(6, 12)),
                forces: forceRows(data.subarray(12)) };
        },
        stress(i) { return sample(wasm.mesh_stress, 6, index(i, solids)); },
        setPointMass(i, mass) {
            check(Number.isFinite(mass) && mass >= 0 && wasm.mesh_set_point_mass(index(i, nodes), mass));
        },
        pointMass(i) {
            const mass = wasm.mesh_point_mass(index(i, nodes));
            check(Number.isFinite(mass));
            return mass;
        },
        setFixed(i, fixed) {
            check(typeof fixed === "boolean" && wasm.mesh_set_fixed(index(i, nodes), fixed));
        },
        setFixedPreservingVelocity(i, fixed) {
            check(typeof fixed === "boolean" && wasm.mesh_set_fixed_preserving_velocity(index(i, nodes), fixed));
        },
        isFixed(i) {
            const fixed = wasm.mesh_is_fixed(index(i, nodes));
            check(fixed === 0 || fixed === 1);
            return fixed === 1;
        },
        setAutomaticGravity(enabled) {
            check(typeof enabled === "boolean");
            wasm.mesh_set_automatic_gravity(enabled);
        },
        useLumpedGravity() { wasm.mesh_use_lumped_gravity(); },
        automaticGravity() {
            const mode = wasm.mesh_automatic_gravity();
            return mode === -1 ? null : Boolean(mode);
        },
        setCorotated(enabled) {
            check(typeof enabled === "boolean");
            wasm.mesh_set_corotated(enabled);
        },
        corotated() { return Boolean(wasm.mesh_corotated()); },
        forceToRest() { wasm.mesh_force_to_rest(); },
        relax() { check(wasm.mesh_relax()); },
        referencePosition(i) { return sample(wasm.mesh_reference_position, 3, index(i, nodes)); },
        setPosition(i, position) {
            check(wasm.mesh_set_position(index(i, nodes), ...vector(position)));
        },
        setPositions(edits) {
            check(Array.isArray(edits) && edits.length <= nodes);
            if (edits.length === 0) return;
            const data = new Float64Array(4 * edits.length);
            for (let i = 0; i < edits.length; i++) {
                const edit = edits[i];
                check(Array.isArray(edit) && edit.length === 2);
                data[4 * i] = index(edit[0], nodes);
                data.set(vector(edit[1]), 4 * i + 1);
            }
            writeVectors(wasm, wasm.mesh_values, data);
            check(wasm.mesh_set_positions(edits.length));
        },
        setVelocity(i, velocity) { check(wasm.mesh_set_velocity(index(i, nodes), ...vector(velocity))); },
        setLoad(i, load) { check(wasm.mesh_load(index(i, nodes), ...vector(load))); },
        node(i) {
            index(i, nodes);
            const data = Array.from({length: 7}, (_, j) => wasm.mesh_read_node(i, j));
            check(data.every(Number.isFinite));
            return { position: data.slice(0, 3), velocity: data.slice(3, 6), mass: data[6] };
        },
        bar(i) {
            index(i, bars);
            return barState(Array.from({ length: 6 }, (_, j) => wasm.mesh_read_bar(i, j)));
        },
        doStaticAnalysis, doIncrementalStatic,
        doRheonomicStatic(options) { return doRheonomicStatic(options); },
        doStaticNonlinearRheonomic(options) { return doRheonomicStatic(options, 10); },
        // One prescribed Ct per pair, with v_first - v_second = -Ct.
        doAutomaticRheonomic(options = {}) { return doRheonomicStatic(options, 20, true); },
        doStaticLinear(links = []) { return doStaticAnalysis({ type: "linear", links }); },
        doStaticNonlinear(maxIterations = 10, links = []) { return doStaticAnalysis({ maxIterations, links }); },
        solveStatic() { check(wasm.mesh_static()); },
        solveStaticCorrection(maxIterations = 20, relative = 1e-4, absolute = 1e-8) {
            check(Number.isInteger(maxIterations) && maxIterations > 0 && maxIterations <= 2147483647);
            check(Number.isFinite(relative) && relative >= 0 && Number.isFinite(absolute) && absolute > 0);
            const count = wasm.mesh_static_correction(maxIterations, relative, absolute);
            check(count >= 0);
            return count;
        },
        stepChronoLinks(dt, links) {
            check(Number.isFinite(dt) && dt > 0 && Array.isArray(links) && links.length <= nodes);
            const pairs = new Float64Array(2 * links.length);
            for (let i = 0; i < links.length; i++) pairs.set(edgeIds(links[i]), 2 * i);
            writeVectors(wasm, wasm.mesh_values, pairs);
            check(wasm.mesh_step_chrono_links(dt, links.length) === links.length);
            if (!links.length) return [];
            const data = geometryResult(wasm, 3 * links.length);
            return links.map((_, i) => Array.from(data.subarray(3 * i, 3 * i + 3)));
        },
        solveStaticLinks(links, maxIterations = 50, tolerance = 1e-10) {
            return meshConstraints(links, maxIterations, tolerance, "links");
        },
        stepChronoFaces(dt, links) {
            return meshConstraints(links, undefined, undefined, "stepFaces", undefined, dt);
        },
        solveStaticFaces(links, maxIterations = 50, tolerance = 1e-10) {
            return meshConstraints(links, maxIterations, tolerance, "faces");
        },
        stepChronoBodies(dt, bodies, links) {
            return meshConstraints(links, undefined, undefined, "dynamic", bodies, dt);
        },
        solveStaticBodies(bodies, links, maxIterations = 50, tolerance = 1e-10) {
            return meshConstraints(links, maxIterations, tolerance, "bodies", bodies);
        },
        solveStaticBody(body, links, maxIterations = 50, tolerance = 1e-10) {
            return meshConstraints(links, maxIterations, tolerance, "body", body);
        },
        solveStaticFrames(links, maxIterations = 50, tolerance = 1e-10) {
            return meshConstraints(links, maxIterations, tolerance, "frames");
        },
        solveStaticNonlinear(maxIterations = 50, tolerance = 1e-10) {
            check(Number.isInteger(maxIterations) && maxIterations > 0 && maxIterations <= 2147483647);
            check(Number.isFinite(tolerance) && tolerance > 0);
            const count = wasm.mesh_static_nonlinear(maxIterations, tolerance);
            check(count >= 0);
            return count;
        },
        step(dt, method = "explicit") {
            check(Number.isFinite(dt));
            if (method === "chronoImplicit") {
                check(wasm.mesh_step_chrono_implicit(dt));
                return;
            }
            if (method === "explicit" || method === "implicit") {
                check(wasm.mesh_step(dt, method === "implicit"));
                return;
            }
            const index = explicitMethods.indexOf(method);
            check(index >= 0 && wasm.mesh_step_explicit?.(dt, index));
        },
        // Forces on the first nodes of the links, then on the contact
        // nodes in input order. Inactive contacts return zero vectors.
        stepProjected(dt, links, options = {}) {
            return project(dt, links, [], options, "links");
        },
        stepProjectedContacts(dt, links, planes, options = {}) {
            return project(dt, links, planes, options, "planes");
        },
        stepProjectedTriangles(dt, links, triangles, options = {}) {
            return project(dt, links, triangles, options, "triangles");
        },
        // Query the current mesh without stepping. Each hit is an independent
        // record ready for stepProjectedFaces.
        nodeFaceContacts(nodeIds, faces, radius, friction) {
            return contactRecords("faces", nodeIds, faces, [], wasm.mesh_node_face_contacts,
                [{ radius, friction }]).faces;
        },
        stepProjectedFaces(dt, links, faces, options = {}) {
            return project(dt, links, faces, options, "faces");
        },
        // Query unordered pairs of edges using their combined sweep radius.
        edgeContacts(edges, radius, friction) {
            return contactRecords("edges", [], [], edges, wasm.mesh_edge_contacts, [{ radius, friction }]).edges;
        },
        sweptEdgeContacts(edges, radii, friction) {
            return contactRecords("edges", [], [], edges, wasm.mesh_swept_edge_contacts, [], { radii, friction }).edges;
        },
        // Each pair reports the total force on its first edge.
        stepProjectedEdges(dt, links, pairs, options = {}) {
            return project(dt, links, [], options, "edges", pairs);
        },
        mixedContacts(nodeIds, faces, edges, radius, friction) {
            return contactRecords("mixed", nodeIds, faces, edges, wasm.mesh_mixed_contacts, [{ radius, friction }]);
        },
        mixedContactsWith(nodeIds, faces, edges, faceSettings, edgeSettings) {
            return contactRecords("mixed", nodeIds, faces, edges, wasm.mesh_mixed_contacts_with,
                [faceSettings, edgeSettings]);
        },
        sweptMixedContacts(nodeIds, faces, edges, radii, faceSettings, edgeFriction) {
            return contactRecords("mixed", nodeIds, faces, edges, wasm.mesh_swept_mixed_contacts,
                [faceSettings], { radii, friction: edgeFriction });
        },
        // Detect only contacts between the two triangle lists.
        surfacePairContacts(first, second, radii, friction) {
            const size = surfaceContacts(wasm.mesh_surface_pair_contacts, first, second, radii, friction);
            return readContactRecords("mixed", size, true);
        },
        // Recompute witnesses on the current triangles before each projected step.
        bulletSurfaceContacts(first, second, radii, friction, envelopes = [0, 0]) {
            const pair = nonnegativePair(envelopes);
            const extended = pair[0] > 0 || pair[1] > 0;
            const query = extended ? wasm.mesh_bullet_surface_contacts_with_envelopes : wasm.mesh_bullet_surface_contacts;
            return readMeshContacts(surfaceContacts(query, first, second, radii, friction, extended ? pair : []));
        },
        // Retain contact history across successful queries for this mesh.
        trackedBulletSurfaceContacts(first, second, radii, friction, envelopes = [0, 0]) {
            const size = surfaceContacts(wasm.mesh_tracked_bullet_surface_contacts,
                first, second, radii, friction, nonnegativePair(envelopes));
            return readMeshContacts(size);
        },
        clearBulletHistory() {
            check(typeof wasm.mesh_clear_bullet_history === "function");
            wasm.mesh_clear_bullet_history();
        },
        // Each face uses the same sweep. Pairs sharing a node are excluded.
        bulletSelfContacts(faces, radius, friction, envelope = 0) {
            check(Number.isFinite(envelope) && envelope >= 0 && Number.isFinite(2 * envelope));
            const query = envelope > 0 ? wasm.mesh_bullet_self_contacts_with_envelope : wasm.mesh_bullet_self_contacts;
            check(typeof query === "function" && Array.isArray(faces));
            const n = faces.length;
            check(15 * n * (n - 1) / 2 <= 10000000);
            check(Number.isFinite(radius) && radius > 0 && Number.isFinite(2 * radius));
            check(Number.isFinite(friction) && friction >= 0);
            writeSurfaces(faces);
            return readMeshContacts(envelope > 0 ? query(n, radius, envelope, friction) : query(n, radius, friction));
        },
        stepSmcContacts(dt, contacts, material) {
            check(Object.prototype.toString.call(material) === "[object Object]");
            const { kn, kt, gn, gt, adhesion = 0, ...extra } = material;
            check(Object.keys(extra).length === 0);
            check([kn, kt, gn, gt, adhesion].every(v =>
                Number.isFinite(v) && v >= 0 && Number.isFinite(Math.fround(v))));
            return smoothStep(dt, contacts, wasm.mesh_step_smc_contacts, [kn, kt, gn, gt, adhesion]);
        },
        stepSmcPair(dt, contacts, settings, surfaces) {
            const header = smoothPairHeader(settings, surfaces);
            return smoothStep(dt, contacts, wasm.mesh_step_smc_pair, smcParameters(settings), header);
        },
        stepSmcLinked(dt, contacts, settings, surfaces, links, faces) {
            check(Array.isArray(links) && Array.isArray(faces) && links.length + faces.length <= nodes);
            const header = smoothPairHeader(settings, surfaces);
            for (const link of links) header.push(...edgeIds(link));
            for (const face of faces) header.push(...faceLinkRecord(face));
            const parameters = [...smcParameters(settings), links.length, faces.length];
            const forces = smoothStep(dt, contacts, wasm.mesh_step_smc_linked, parameters,
                header, links.length + faces.length);
            const end = contacts.length + links.length;
            return { contacts: forces.slice(0, contacts.length),
                links: forces.slice(contacts.length, end), faces: forces.slice(end) };
        },
        // Link forces first, then the reaction on the second triangle of each contact.
        stepProjectedMeshContacts(dt, links, contacts, options = {}) {
            return project(dt, links, contacts, options, "meshContacts");
        },
        // Semi-implicit step with caller-owned rigid geometry. Contact forces
        // act on the deformable mesh. Indexed contacts identify both faces.
        stepRigidTriangle(dt, body, faces, radii, friction, options = {}) {
            return stepRigid(dt, body, faces, radii, friction, options, "triangle");
        },
        // Each triangle moves independently. Contacts identify its input index.
        stepRigidTriangles(dt, bodies, faces, radii, friction, options = {}) {
            return stepRigid(dt, bodies, faces, radii, friction, options, "triangles");
        },
        // Each mesh owns its local vertex and face indices. Batch history is
        // shared with stepRigidTriangles and cleared by clearRigidHistory.
        stepRigidMeshes(dt, bodies, faces, radii, friction, options = {}) {
            return stepRigid(dt, bodies, faces, radii, friction, options, "meshes");
        },
        stepRigidMeshesWithSelfContact(dt, bodies, faces, radii, friction, options = {}) {
            return stepRigid(dt, bodies, faces, radii, friction, options, "combinedMeshes");
        },
        // One material per body, followed by the deformable surface material.
        stepRigidMeshesWithMaterials(dt, bodies, faces, radii, materials, options = {}) {
            return stepRigid(dt, bodies, faces, radii, materials, options, "materialMeshes");
        },
        // Include direct contact between all pairs of rigid meshes.
        stepRigidStackLinked(dt, bodies, faces, links, radii, materials, options = {}) {
            return stepRigid(dt, bodies, faces, radii, materials, options, "stackLinked", undefined, undefined, links);
        },
        stepRigidStack(dt, bodies, faces, radii, materials, options = {}) {
            return stepRigid(dt, bodies, faces, radii, materials, options, "stack");
        },
        // One [radius, envelope] per rigid body, then one for the deformable surface.
        stepRigidStackWithMargins(dt, bodies, faces, margins, materials, options = {}) {
            return stepRigid(dt, bodies, faces, margins, materials, options, "stackMargins");
        },
        // The [family, mask] entries use the same surface order as the margins.
        stepRigidStackFiltered(dt, bodies, faces, margins, materials, filters, options = {}) {
            return stepRigid(dt, bodies, faces, margins, materials, options, "stackFiltered", filters);
        },
        // One filter per rigid body followed by one per deformable face.
        stepRigidStackFaceFiltered(dt, bodies, faces, margins, materials, filters, options = {}) {
            return stepRigid(dt, bodies, faces, margins, materials, options, "stackFaceFiltered", filters);
        },
        // Materials and filters follow body then face order. The skin shares one margin.
        stepRigidStackFaceMaterials(dt, bodies, faces, margins, materials, filters, options = {}) {
            return stepRigid(dt, bodies, faces, margins, materials, options, "stackFaceMaterials", filters);
        },
        // All three lists have one entry per rigid body followed by one per deformable face.
        stepRigidStackFaceMargins(dt, bodies, faces, margins, materials, filters, options = {}) {
            return stepRigid(dt, bodies, faces, margins, materials, options, "stackFaceMargins", filters);
        },
        // One boolean per rigid body. Fixed supports must start at rest.
        stepRigidStackFixed(dt, bodies, faces, margins, materials, filters, fixed, options = {}) {
            return stepRigid(dt, bodies, faces, margins, materials, options, "stackFixed", filters, fixed);
        },
        // Prescribed bodies keep constant world linear and local angular velocity.
        stepRigidStackKinematic(dt, bodies, faces, margins, materials, filters, prescribed, options = {}) {
            return stepRigid(dt, bodies, faces, margins, materials, options, "stackKinematic", filters, prescribed);
        },
        // Each rigid body and deformable face can specify compliance and damping.
        stepRigidStackCompliant(dt, bodies, faces, margins, materials, filters, prescribed, options = {}) {
            return stepRigid(dt, bodies, faces, margins, materials, options, "stackCompliant", filters, prescribed);
        },
        // Each compliant material can also specify a cohesion impulse, default zero.
        stepRigidStackCohesive(dt, bodies, faces, margins, materials, filters, prescribed, options = {}) {
            return stepRigid(dt, bodies, faces, margins, materials, options, "stackCohesive", filters, prescribed);
        },
        // Rigid pairs also report the contact torque from rolling and spinning resistance.
        stepRigidStackResistance(dt, bodies, faces, margins, materials, filters, prescribed, options = {}) {
            return stepRigid(dt, bodies, faces, margins, materials, options, "stackResistance", filters, prescribed);
        },
        stepRigidStackResistanceLinked(dt, bodies, faces, links, margins, materials, filters, prescribed, options = {}) {
            return stepRigid(dt, bodies, faces, margins, materials, options, "stackResistanceLinked", filters, prescribed, links);
        },
        stepRigidMesh(dt, body, faces, radii, friction, options = {}) {
            return stepRigid(dt, body, faces, radii, friction, options, "mesh");
        },
        // Keep the rigid pair's contact history separate from Bullet surface queries.
        stepRigidMeshTracked(dt, body, faces, radii, friction, options = {}) {
            return stepRigid(dt, body, faces, radii, friction, options, "tracked");
        },
        // Solve tracked rigid contacts and self-contacts together. Internal forces
        // are reported on the second deformable triangle in each pair.
        stepRigidMeshWithSelfContact(dt, body, faces, radii, friction, options = {}) {
            return stepRigid(dt, body, faces, radii, friction, options, "combined");
        },
        // Material pairs are ordered rigid then deformable, like the radii.
        stepRigidMeshWithMaterials(dt, body, faces, radii, materials, options = {}) {
            return stepRigid(dt, body, faces, radii, materials, options, "materials");
        },
        clearRigidHistory() {
            check(typeof wasm.mesh_clear_rigid_history === "function");
            wasm.mesh_clear_rigid_history();
        },
        // Supply one force on the second triangle per contact, excluding link forces.
        // The two torques use their respective world witnesses about a common origin.
        triangleReactions(contacts, forces, origin = [0, 0, 0]) {
            check(typeof wasm.mesh_triangle_reactions === "function");
            check(Array.isArray(contacts) && Array.isArray(forces) && contacts.length === forces.length);
            const count = contacts.length;
            check(count <= 33333);
            const point = vector(origin);
            const records = new Float64Array(9 * count);
            for (let i = 0; i < count; i++) {
                const hit = contacts[i];
                records.set(vector(hit?.pointA), 9 * i);
                records.set(vector(hit?.pointB), 9 * i + 3);
                records.set(vector(forces[i]), 9 * i + 6);
            }
            writeVectors(wasm, wasm.mesh_values, records);
            check(wasm.mesh_triangle_reactions(count, ...point) === 12);
            const data = Array.from(geometryResult(wasm, 12));
            return [0, 6].map(i => ({ force: data.slice(i, i + 3), torque: data.slice(i + 3, i + 6) }));
        },
        // Solve together and return link, face, then edge forces.
        stepProjectedMixed(dt, links, faces, edges, options = {}) {
            return project(dt, links, faces, options, "mixed", edges);
        },
    };
}

export async function createFluid(source, options) {
    const wasm = await instantiate(source);
    function piston(tank, dt, { moving, fixed = [], delay = 0.25, stroke = 0.2, frequency = 1, surface } = {}) {
        check([dt, delay, stroke, frequency].every(Number.isFinite));
        check(Array.isArray(moving) && moving.length > 0 && Array.isArray(fixed));
        const points = new Float64Array(3 * (moving.length + fixed.length));
        let offset = 0;
        for (const group of [moving, fixed]) {
            for (const point of group) {
                points.set(vector(point), offset);
                offset += 3;
            }
        }
        writeVectors(wasm, wasm.mesh_values, points);
        let params = [0, 0, 0, 0, 0];
        if (tank && surface !== undefined) {
            check(surface && typeof surface === "object" && !Array.isArray(surface));
            const { xMin, width, bins, spacing, threshold = 2.4 } = surface;
            check(Number.isInteger(bins) && bins > 0 && bins <= 65536);
            params = [xMin, width, bins, spacing, threshold];
            check(params.every(Number.isFinite));
        }
        const n = tank ? wasm.fluid_step_tank?.(dt, delay, stroke, frequency, moving.length, ...params)
            : wasm.fluid_step_piston?.(dt, delay, stroke, frequency, moving.length);
        check(n === (tank ? 15 + 2 * params[2] : 9));
        const d = geometryResult(wasm, n);
        const load = { displacement: d[0], velocity: d[1], acceleration: d[2],
            force: Array.from(d.slice(3, 6)), impulse: Array.from(d.slice(6, 9)) };
        if (!tank) return load;
        const profile = [];
        for (let k = 15; k < n; k += 2) {
            profile.push({ count: d[k], height: d[k] ? d[k + 1] : null });
        }
        return { ...load, fixedForce: Array.from(d.slice(9, 12)),
            fixedImpulse: Array.from(d.slice(12, 15)), surface: profile };
    }
    return {
        get time() { return wasm.fluid_time(); },
        ...fluidApi(wasm, options, "fluid"),
        step(dt, method = "midpoint") {
            check(Number.isFinite(dt) && ["midpoint", "euler", "symplectic"].includes(method));
            check(method === "symplectic" ? wasm.fluid_step_symplectic?.(dt) : wasm.fluid_step(dt, method === "euler"));
        },
        // Align a step boundary with the delay to resolve the initial acceleration jump.
        stepPiston: (dt, wave) => piston(false, dt, wave),
        // Optional X strips measure the highest free-surface Z after stepping.
        stepWaveTank: (dt, wave) => piston(true, dt, wave),
        timeStepLimits() { return fluidLimits(wasm, wasm.fluid_time_step_limits); },
        stepAdaptive(maxDt, method = "midpoint") {
            if (method === "symplectic") return adaptiveFluidStep(wasm.fluid_step_symplectic_adaptive, maxDt);
            check(["midpoint", "euler"].includes(method));
            return adaptiveFluidStep(wasm.fluid_step_adaptive, maxDt, method === "euler");
        },
    };
}

function fluidLimits(wasm, estimate) {
    check(estimate?.() === 3);
    const [courant, acceleration, recommended] = geometryResult(wasm, 3);
    return { courant, acceleration, recommended };
}

function adaptiveFluidStep(advance, maxDt, ...args) {
    check(Number.isFinite(maxDt) && maxDt > 0);
    const used = advance?.(maxDt, ...args);
    check(Number.isFinite(used) && used > 0 && used <= maxDt);
    return used;
}

function configureShifting(wasm, shifting) {
    check(shifting && typeof shifting === "object" && !Array.isArray(shifting));
    const { method, spacing, ...parameters } = shifting;
    check(Number.isFinite(spacing) && spacing > 0);
    const nonnegative = x => Number.isFinite(x) && x >= 0;
    if (method === "ppst") {
        check(Object.keys(parameters).every(k => k === "push" || k === "pull"));
        const { push = 3, pull = 1 } = parameters;
        check(nonnegative(push) && nonnegative(pull));
        check(wasm.fluid_ppst?.(spacing, push, pull));
    } else {
        check(method === "diffusion" && Object.keys(parameters).every(k => ["coefficient", "lower", "upper"].includes(k)));
        const { coefficient = 1, lower = 2, upper = 2.9 } = parameters;
        check([coefficient, lower, upper].every(nonnegative) && upper > lower);
        check(wasm.fluid_diffusion_shifting?.(spacing, coefficient, lower, upper));
    }
}

function densityMethod(method = "shepard") {
    const code = ["shepard", "summation"].indexOf(method);
    check(code >= 0);
    return code;
}

// All three systems share particle storage. Coupled queries also include
// markers at the current rigid-body or shell pose.
function fluidApi(wasm, {
    h, mass, restDensity, soundSpeed, viscosity, artificialViscosity, periodic, gravity = [0, 0, 0],
    kernel = "cubic", eos = "isothermal", basePressure = 0, deltaSph = 0, xsph = 0, shifting, densityReinit, consistency,
}, family) {
    if (artificialViscosity !== undefined) {
        check(Number.isFinite(artificialViscosity) && artificialViscosity >= 0);
        if (viscosity === undefined) viscosity = 0;
    }
    check([h, mass, restDensity, soundSpeed, viscosity, basePressure].every(Number.isFinite));
    check([deltaSph, xsph].every(x => Number.isFinite(x) && x >= 0 && x <= 1));
    check(wasm.fluid_init(h, mass, restDensity, soundSpeed, viscosity, ...vector(gravity),
        ["cubic", "quadratic", "quintic", "wendland"].indexOf(kernel),
        ["isothermal", "tait"].indexOf(eos), basePressure));
    if (deltaSph || xsph) {
        check(typeof wasm.fluid_stabilization === "function" && wasm.fluid_stabilization(deltaSph, xsph));
    }
    if (consistency !== undefined) {
        check(consistency && typeof consistency === "object" && !Array.isArray(consistency));
        const { spacing } = consistency;
        check(Number.isFinite(spacing) && spacing > 0 && wasm.fluid_consistency?.(spacing));
    }
    if (shifting !== undefined) configureShifting(wasm, shifting);
    if (artificialViscosity !== undefined) {
        check(wasm.fluid_artificial_viscosity?.(artificialViscosity));
    }
    if (periodic !== undefined) {
        check(periodic && typeof periodic === "object" && !Array.isArray(periodic));
        const { min, max, axes = [true, true, true] } = periodic;
        check(Array.isArray(axes) && axes.length === 3 && Array.from(axes).every(x => typeof x === "boolean"));
        check(wasm.fluid_periodic_domain?.(...vector(min), ...vector(max), ...axes));
    }
    if (densityReinit !== undefined) {
        check(densityReinit && typeof densityReinit === "object" && !Array.isArray(densityReinit));
        const { method, interval } = densityReinit;
        check(Number.isInteger(interval) && interval > 0 && interval <= 0xffffffff);
        check(wasm.fluid_density_schedule?.(densityMethod(method), interval));
    }
    let count = 0;
    return {
        addParticle(position, velocity = [0, 0, 0], density = restDensity) {
            check(Number.isFinite(density));
            check(wasm.fluid_particle(...vector(position), ...vector(velocity), density) === count);
            return count++;
        },
        seed({ shape, size, radius, height, spacing, center = [0, 0, 0], pattern = "grid",
               seed = 0, velocity = [0, 0, 0], density = restDensity }) {
            const dimensions = shape === "box" ? vector(size) : vector([radius, 0, shape === "sphere" ? 0 : height]);
            check(Number.isInteger(seed) && seed >= 0 && seed <= 0xffffffff);
            check(Number.isFinite(spacing) && spacing > 0 && Number.isFinite(density));
            const added = wasm.seed_fluid(["box", "sphere", "cylinder"].indexOf(shape),
                ["grid", "hcp", "poisson"].indexOf(pattern), ...vector(center), ...dimensions,
                spacing, seed, ...vector(velocity), density);
            check(added >= 0);
            count += added;
            return added;
        },
        particle(i) {
            const data = sample(wasm.fluid_read, 8, index(i, count));
            return { position: data.slice(0, 3), velocity: data.slice(3, 6), density: data[6], pressure: data[7] };
        },
        reinitializeDensity(method = "shepard") {
            const applied = wasm[family + "_reinitialize_density"]?.(densityMethod(method));
            check(applied >= 0 && applied <= count);
            return applied;
        },
        fluidDiagnostics(options) {
            check(options && typeof options === "object" && !Array.isArray(options));
            const { spacing, threshold = 2.4 } = options;
            check(Number.isFinite(spacing) && spacing > 0 && Number.isFinite(threshold) && threshold >= 0);
            check(wasm[family + "_diagnostics"]?.(spacing, threshold) === count);
            if (!count) return [];
            const data = geometryResult(wasm, 13 * count);
            return Array.from({ length: count }, (_, i) => {
                const k = 13 * i;
                return { acceleration: Array.from(data.subarray(k, k + 3)), force: Array.from(data.subarray(k + 3, k + 6)),
                    densityRate: data[k + 6], positionDivergence: data[k + 7], freeSurface: data[k + 8] === 1,
                    fluidNeighbors: data[k + 9], boundaryNeighbors: data[k + 10],
                    summedDensity: data[k + 11], shepardDensity: data[k + 12] };
            });
        },
        findParticlesInBox(options) {
            check(options && typeof options === "object" && !Array.isArray(options));
            const { center = [0, 0, 0], size, rotation = [1, 0, 0, 0] } = options;
            const lengths = vector(size);
            check(lengths.every(x => x > 0));
            const n = wasm.fluid_find_particles_in_box?.(...vector(center), ...lengths, ...vehicleRotation(rotation));
            check(n >= 0 && n <= count);
            return n ? Array.from(geometryResult(wasm, n)) : [];
        },
    };
}

export async function createThermalMesh(source) {
    const wasm = await instantiate(source);
    let nodes = 0, elements = 0;
    function readBalance(size, offset = 0) {
        check(size === offset + 1 + 2 * nodes);
        const data = geometryResult(wasm, size);
        const balance = { thermalEnergy: data[offset], rates: data.subarray(offset + 1, offset + 1 + nodes),
            reactions: data.subarray(offset + 1 + nodes) };
        return offset ? { iterations: data[0], residual: data[1], ...balance } : balance;
    }
    function elementData(id, fn, size, ...args) {
        check(args.every(Number.isFinite) && fn?.(index(id, elements), ...args) === size);
        return Array.from(geometryResult(wasm, size));
    }
    function rows(data, start, count, width) {
        return Array.from({ length: count }, (_, i) =>
            data.slice(start + i * width, start + (i + 1) * width));
    }
    return {
        addNode(position, temperature, fixed = false) {
            check(Number.isFinite(temperature) && typeof fixed === "boolean");
            check(wasm.heat_node(...vector(position), temperature, fixed) === nodes);
            return nodes++;
        },
        addTetra(ids, { conductivity, density, specificHeat }) {
            check([conductivity, density, specificHeat].every(Number.isFinite));
            check(wasm.heat_tetra(...corners(ids, nodes), conductivity, density, specificHeat) === elements);
            return elements++;
        },
        setTemperatureRate(i, rate) {
            check(Number.isFinite(rate) && wasm.heat_set_rate?.(index(i, nodes), rate));
        },
        temperatureRate(i) {
            const rate = wasm.heat_rate?.(index(i, nodes));
            check(Number.isFinite(rate));
            return rate;
        },
        setMaterial(i, { conductivity, density, specificHeat }) {
            check([conductivity, density, specificHeat].every(Number.isFinite)
                && wasm.heat_set_material?.(index(i, elements), conductivity, density, specificHeat));
        },
        // Local scalar state and operators for a constant-material tetrahedron.
        // Gradients are the four columns of B. Stiffness is row-major.
        element(i) {
            const d = elementData(i, wasm.heat_element, 60);
            return { nodes: d.slice(0, 4), active: d.slice(4, 8).map(Boolean), offsets: d.slice(8, 12),
                temperatures: d.slice(12, 16), rates: d.slice(16, 20), volume: d[20],
                conductivity: d[21], density: d[22], specificHeat: d[23], nodalCapacity: d[24],
                gradient: d.slice(25, 28), gradients: rows(d, 28, 4, 3),
                stiffness: rows(d, 40, 4, 4), internal: d.slice(56, 60) };
        },
        elementKrm(i, k = 1, r = 0, m = 0) {
            return rows(elementData(i, wasm.heat_element_krm, 16, k, r, m), 0, 4, 4);
        },
        // The fourth weight is 1-u-v-w. Pure evaluation permits extrapolation.
        elementLoad(i, uvw, value) {
            const d = elementData(i, wasm.heat_element_load, 10, ...vector(uvw), value);
            return { shape: d.slice(0, 4), powers: d.slice(4, 8), detJ: d[8], temperature: d[9] };
        },
        elementIncrement(i, delta) {
            check(delta?.length === 4);
            return elementData(i, wasm.heat_element_increment, 4, delta[0], delta[1], delta[2], delta[3]);
        },
        // Reference-to-current polar rotation, returned as three columns.
        elementRotation(i, positions) {
            check(Array.isArray(positions) && positions.length === 4);
            writeVectors(wasm, wasm.mesh_values, ...positions.map(vector));
            return rows(elementData(i, wasm.heat_element_rotation, 9), 0, 3, 3);
        },
        // Add a persistent point source distributed to all four nodes.
        addPointPower(i, uvw, watts) {
            check(Number.isFinite(watts)
                && wasm.heat_add_point_power?.(index(i, elements), ...vector(uvw), watts));
        },
        setPower(i, watts) { check(Number.isFinite(watts) && wasm.heat_power(index(i, nodes), watts)); },
        setFixed(i, fixed) {
            check(typeof fixed === "boolean" && wasm.heat_set_fixed?.(index(i, nodes), fixed));
        },
        isFixed(i) {
            const value = wasm.heat_is_fixed?.(index(i, nodes));
            check(value === 0 || value === 1);
            return value === 1;
        },
        thermalEnergy() {
            const energy = wasm.heat_energy?.();
            check(Number.isFinite(energy));
            return energy;
        },
        // Map fixed node IDs to endpoint temperatures. An omitted fixed node
        // holds its current value. Positive reactions supply heat in watts.
        stepPrescribed(dt, prescribed = new Map(), { direct = false } = {}) {
            check(typeof wasm.heat_step_prescribed === "function" && Number.isFinite(dt) && dt > 0
                && prescribed instanceof Map && typeof direct === "boolean");
            const pairs = [];
            for (const [id, value] of prescribed) pairs.push(index(id, nodes), value);
            writeVectors(wasm, wasm.mesh_values, pairs);
            return readBalance(wasm.heat_step_prescribed(dt, direct));
        },
        // Piecewise linear [temperature, conductivity] values. Null restores
        // the original constant. Use stepImplicit while any table is set.
        setConductivityCurve(i, points) {
            index(i, elements);
            check(typeof wasm.heat_curve === "function");
            if (points !== null) {
                check(Array.isArray(points) && points.length > 0);
                const pairs = [];
                for (const pair of points) {
                    check(pair?.length === 2);
                    pairs.push(pair[0], pair[1]);
                }
                writeVectors(wasm, wasm.mesh_values, pairs);
            }
            check(wasm.heat_curve(i, points === null));
        },
        heatFluxSamples(i) {
            check(wasm.heat_flux_samples?.(index(i, elements)) === 12);
            const data = geometryResult(wasm, 12);
            return Array.from({ length: 4 }, (_, j) => Array.from(data.subarray(3*j, 3*j+3)));
        },
        // ChFEModelThermal uses consistent capacity. The absolute residual
        // tolerance is in joules and is tested before each correction.
        stepImplicit(dt, { maxIterations = 40, tolerance = 1e-8 } = {}) {
            check(Number.isFinite(dt) && dt > 0 && Number.isInteger(maxIterations)
                && maxIterations > 0 && maxIterations <= 100000 && Number.isFinite(tolerance) && tolerance > 0);
            return readBalance(wasm.heat_step_implicit?.(dt, maxIterations, tolerance), 2);
        },
        solveSteady() { check(wasm.heat_steady()); },
        step(dt) { check(Number.isFinite(dt) && wasm.heat_step(dt)); },
        stepDirect(dt) { check(Number.isFinite(dt) && wasm.heat_step_direct(dt)); },
        temperature(i) { return wasm.temperature(index(i, nodes)); },
        heatFlux(i) { return sample(wasm.heat_flux, 3, index(i, elements)); },
    };
}

function buildFrame(wasm, nodes, beams, allowSections = false) {
    for (const { position, fixed = false, force = [0, 0, 0], torque = [0, 0, 0] } of nodes) {
        check(typeof fixed === "boolean");
        wasm.frame_node(...vector(position), fixed, ...vector(force), ...vector(torque));
    }
    for (const { a, b, up, ea, gj, eiy, eiz, section } of beams) {
        check([ea, gj, eiy, eiz].every(Number.isFinite));
        wasm.frame_beam(index(a, nodes.length), index(b, nodes.length), ...vector(up), ea, gj, eiy, eiz);
        if (section !== undefined) {
            check(allowSections && typeof wasm.frame_section === "function");
            check(section && typeof section === "object" && !Array.isArray(section)
                && Object.keys(section).every(k => ["centroid", "shearCenter", "rotation"].includes(k)));
            const { centroid = [0, 0], shearCenter = [0, 0], rotation = 0 } = section;
            check(centroid?.length === 2 && shearCenter?.length === 2);
            const values = [centroid[0], centroid[1], shearCenter[0], shearCenter[1], rotation];
            check(values.every(Number.isFinite) && wasm.frame_section(...values));
        }
    }
}

export async function solveFrame(source, nodes, beams) {
    const wasm = await instantiate(source);
    buildFrame(wasm, nodes, beams, true);
    check(wasm.frame_solve());
    return frameDisplacements(wasm, nodes);
}

// Optional per-beam section {centroid:[Cy,Cz], shearCenter:[Sy,Sz], rotation}
// uses local y,z offsets in metres and Chrono's section rotation in radians.
// Reactions are world forces and moments on the structure at each clamp.
export async function solveFrameSections(source, nodes, beams) {
    const wasm = await instantiate(source);
    buildFrame(wasm, nodes, beams, true);
    check(typeof wasm.frame_solve_sections === "function" && wasm.frame_solve_sections());
    return { displacements: frameDisplacements(wasm, nodes), reactions: frameReactions(wasm, nodes.length) };
}

function frameReactions(wasm, count) {
    return Array.from({ length: count }, (_, i) => {
        const data = sample(wasm.frame_reaction, 6, i);
        return { force: data.slice(0, 3), torque: data.slice(3) };
    });
}

function frameDisplacements(wasm, nodes) {
    return nodes.map((_, i) => {
        const data = sample(wasm.frame_read, 6, i);
        return { translation: data.slice(0, 3), rotation: data.slice(3) };
    });
}

function doubleWriter(wasm, count) {
    // The byte buffer has no f64 alignment guarantee. Write little-endian
    // doubles directly into Wasm memory to avoid a second allocation.
    const size = 8 * count;
    check(Number.isSafeInteger(count) && count >= 0 && size <= 0xffffffff);
    const offset = wasm.input_buffer(size) >>> 0;
    check(offset);
    const input = new DataView(wasm.memory.buffer, offset, size);
    let cursor = 0;
    return value => {
        check(Number.isFinite(value));
        input.setFloat64(cursor, value, true);
        cursor += 8;
    };
}

function writeEntries(put, entries, rows, columns, width = 3) {
    for (const entry of entries) {
        check(entry?.length === width);
        put(index(entry[0], rows));
        put(index(entry[1], columns));
        put(entry[2]);
        if (width === 4) put(entry[3]);
    }
}

function writeSparse(wasm, rows, columns, entries, ...vectors) {
    check(Number.isInteger(rows) && rows > 0 && rows <= 100000);
    check(Number.isInteger(columns) && columns > 0 && columns <= rows);
    check(Array.isArray(entries) && entries.length <= 1000000);
    check(vectors.every(v => v?.length === rows));
    const nnz = entries.length;
    const put = doubleWriter(wasm, 3 * nnz + vectors.length * rows);
    writeEntries(put, entries, rows, columns);
    for (const v of vectors) {
        for (let i = 0; i < rows; i++) put(v[i]);
    }
    return nnz;
}

function sparseCount(count) {
    if (count < 0) {
        const errors = ["Invalid sparse solver input or limits", "Invalid sparse matrix entry",
            "Sparse solver numerical breakdown", "Sparse solver did not converge",
            "Sparse factor storage limit exceeded", "Sparse matrix is rank deficient"];
        throw new RangeError(errors[-count - 1] ?? "Sparse solver failed");
    }
    return count;
}

function checkProjectedSettings(maxIterations, tolerance) {
    check(Number.isInteger(maxIterations) && maxIterations > 0 && maxIterations <= 100000);
    check(Number.isFinite(tolerance) && tolerance >= 0);
}

function checkSweepSettings(maxIterations, omega, sharpness, tolerance) {
    checkProjectedSettings(maxIterations, tolerance);
    check(Number.isFinite(omega) && omega > 0 && omega < 2 &&
        Number.isFinite(sharpness) && sharpness > 0 && sharpness <= 1);
}

function diagonalSize(diagonal, vector) {
    const n = diagonal?.length;
    check(Number.isInteger(n) && n > 0 && n <= 100000 && vector?.length === n);
    return n;
}

function writeDiagonal(wasm, diagonal, vector, n, extra = 0) {
    const put = doubleWriter(wasm, 2 * n + extra);
    for (let i = 0; i < n; i++) put(diagonal[i]);
    for (let i = 0; i < n; i++) put(vector[i]);
    return put;
}

// Chrono class flags for ChSolverLumped and ChSolverLumpedPSOR.
export async function lumpedSolverInfo(source, kind = "lumped") {
    check(kind === "lumped" || kind === "lumped-psor");
    const wasm = await instantiate(source);
    const count = wasm.lumped_solver_info(+(kind === "lumped-psor"));
    check(count === 3);
    const [iterative, direct, matrix] = geometryResult(wasm, count);
    return { solverType: "CUSTOM", isIterative: !!iterative, isDirect: !!direct, solveRequiresMatrix: !!matrix };
}

// Unconstrained acceleration for a lumped mass diagonal and a force RHS.
export async function solveLumped(source, mass, rhs) {
    const n = diagonalSize(mass, rhs);
    const wasm = await instantiate(source);
    check(typeof wasm.solve_lumped === "function");
    writeDiagonal(wasm, mass, rhs, n);
    const count = wasm.solve_lumped(n);
    if (count === -3) throw new RangeError("Lumped acceleration numerical overflow");
    check(count === n);
    return geometryResult(wasm, count);
}

// The projected solvers take either inverse masses and free velocities
// or a lumped mass diagonal and RHS. Sparse
// Jacobians contain [degree of freedom, coefficient] pairs. Supply
// unilateral: true or finite lower/upper bounds to project the impulse.
// Friction groups trailing rows as N,U,V for a scalar or [slide,roll,spin].
// Nonzero roll or spin adds spin, roll-U, roll-V to that contact.
async function projectedInput(source, diagonal, vector, rows, friction, maxIterations, method, previous, blocks = false, instance) {
    const descriptor = method === "descriptor";
    const n = diagonalSize(blocks || descriptor ? vector : diagonal, vector);
    check(Array.isArray(rows) && rows.length <= 100000);
    const size = rows.length;
    check(Array.isArray(friction) && 3 * friction.length <= size);
    const contacts = friction.length;
    let contactRows = 0;
    const coefficients = new Float64Array(3 * contacts);
    for (let i = 0; i < contacts; i++) {
        const mu = friction[i];
        const triple = Array.isArray(mu) ? mu : [mu, 0, 0];
        check(triple.length === 3);
        for (const value of triple) check(Number.isFinite(value) && value >= 0);
        coefficients.set(triple, 3 * i);
        contactRows += triple[1] || triple[2] ? 6 : 3;
    }
    check(contactRows <= size);
    const resistance = contactRows > 3 * contacts;
    let entries = 0;
    for (const row of rows) {
        check(Object.prototype.toString.call(row) === "[object Object]" && Array.isArray(row.jacobian));
        entries += row.jacobian.length;
        check(entries <= 1000000);
    }
    check((size + entries + (method === "apgd" || method === "bb" ? n : 0)) * maxIterations <= 100000000);

    const wasm = instance ?? await instantiate(source);
    if (method === "admm") check(typeof wasm.solve_admm_contacts === "function" && !resistance);
    if (method === "bb") check(typeof wasm.solve_bb_contacts === "function" && !resistance);
    if (method === "apgd") check(typeof wasm.solve_apgd === "function");
    if (method === "chrono-psor") check(typeof wasm.solve_chrono_psor === "function");
    if (method === "lumped-psor") check(typeof wasm.solve_lumped_psor === "function");
    // Preserve the original Jacobi scalar and sliding-only entry points.
    const width = descriptor ? 0 : (method === "pjacobi" || method === "bb" || method === "admm") && !resistance ? 1 : 3;
    if (previous !== undefined) check(method === "admm" && previous?.length === n);
    const extra = 7 * size + 2 * entries + width * contacts + (previous === undefined ? 0 : n);
    const put = blocks || descriptor ? doubleWriter(wasm, diagonal.length + n + extra)
        : writeDiagonal(wasm, diagonal, vector, n, extra);
    if (blocks || descriptor) {
        for (const value of diagonal) put(value);
        for (let i = 0; i < n; i++) put(vector[i]);
    }
    for (const row of rows) {
        const { jacobian, unilateral = false, lower, upper, bias = 0, compliance = 0, lambda = 0, ...extra } = row;
        check(Object.keys(extra).length === 0 && typeof unilateral === "boolean");
        check(!unilateral || (lower === undefined && upper === undefined));
        put(Number(unilateral) | (lower === undefined ? 0 : 2) | (upper === undefined ? 0 : 4));
        put(lower === undefined ? 0 : lower);
        put(upper === undefined ? 0 : upper);
        put(bias);
        put(compliance);
        put(lambda);
        put(jacobian.length);
        for (const entry of jacobian) {
            check(entry?.length === 2);
            put(index(entry[0], n));
            put(entry[1]);
        }
    }
    for (let i = 0; i < contacts; i++) {
        for (let j = 0; j < width; j++) put(coefficients[3 * i + j]);
    }
    if (previous !== undefined) for (let i = 0; i < n; ++i) put(previous[i]);
    return { wasm, n, size, entries, contacts, resistance };
}

// Evaluate ChSystemDescriptor residuals at the supplied velocity and row
// impulses. Scalar locks and unilateral rows precede the sliding triples.
// Friction normals contribute their full residual, tangents contribute
// only to residuals, and only scalar unilateral rows affect maxFeasibility.
export async function evaluateDescriptor(source, velocity, rows, contacts = 0) {
    check(Array.isArray(rows) && rows.length <= 100000);
    check(Number.isInteger(contacts) && contacts >= 0 && contacts <= rows.length / 3);
    const { wasm, n, size, entries } =
        await projectedInput(source, [], velocity, rows, Array(contacts).fill(0), 1, "descriptor");
    check(typeof wasm.descriptor_diagnostics === "function");
    const count = wasm.descriptor_diagnostics(n, size, entries, contacts);
    if (count === -3) throw new RangeError("Constraint residual overflow");
    check(count === 2 + size);
    const data = geometryResult(wasm, count);
    return { maxViolation: data[0], maxFeasibility: data[1], residuals: data.subarray(2) };
}

// For Jacobi and Chrono PSOR, recordViolation adds histories of maximum
// violation and absolute impulse change. Both include the converged sweep.
export async function solvePJacobi(source, inverseMass, freeVelocity, rows, options = {}) {
    return solveSweeps("pjacobi", source, inverseMass, freeVelocity, rows, options);
}

// Chrono's sequential projected SOR uses the same rows and diagnostics as Jacobi.
export async function solveChronoPsor(source, inverseMass, freeVelocity, rows, options = {}) {
    return solveSweeps("chrono-psor", source, inverseMass, freeVelocity, rows, options);
}

// Build free velocities and inverse masses in the native lumped solver.
export async function solveLumpedPsor(source, mass, rhs, rows, options = {}) {
    return solveSweeps("lumped-psor", source, mass, rhs, rows, options);
}

async function solveSweeps(method, source, diagonal, vector, rows, options) {
    const psor = method !== "pjacobi";
    check(Object.prototype.toString.call(options) === "[object Object]");
    const { maxIterations = 50, tolerance = 0, omega = psor ? 1 : 0.2, sharpness = 1,
        warmStart = false, friction = [], recordViolation = false, ...unknown } = options;
    check(typeof recordViolation === "boolean");
    check(Object.keys(unknown).length === 0 && typeof warmStart === "boolean");
    checkSweepSettings(maxIterations, omega, sharpness, tolerance);
    const { wasm, n, size, entries, contacts, resistance } =
        await projectedInput(source, diagonal, vector, rows, friction, maxIterations,
            recordViolation && !psor ? "pjacobi-recorded" : method);
    const args = [n, size, entries, maxIterations, tolerance, omega, sharpness, warmStart];
    let count;
    if (recordViolation) {
        const operation = method === "lumped-psor" ? wasm.solve_lumped_psor_recorded :
            psor ? wasm.solve_chrono_psor_recorded : wasm.solve_pjacobi_recorded;
        check(typeof operation === "function");
        count = operation(...args, contacts);
    } else if (psor) {
        const operation = method === "lumped-psor" ? wasm.solve_lumped_psor : wasm.solve_chrono_psor;
        count = operation(...args, contacts);
    } else {
        const operation = resistance ? wasm.solve_pjacobi_resistance : wasm.solve_pjacobi_contacts;
        count = contacts ? operation?.(...args, contacts) : wasm.solve_pjacobi?.(...args);
    }
    if (count === -2) throw new RangeError(psor ? "Singular Chrono PSOR constraint" : "Singular projected Jacobi constraint");
    if (count === -3) throw new RangeError(psor ? "Chrono PSOR numerical overflow" : "Projected Jacobi numerical overflow");
    const start = 4 + n + size;
    check(count === start + (recordViolation ? 2 * maxIterations : 0));
    const data = geometryResult(wasm, count);
    const result = {
        iterations: data[0], maxViolation: data[1], maxDelta: data[2], converged: Boolean(data[3]),
        velocity: data.subarray(4, 4 + n), lambda: data.subarray(4 + n, start),
    };
    if (recordViolation) {
        result.violationHistory = data.subarray(start, start + maxIterations);
        result.deltaLambdaHistory = data.subarray(start + maxIterations);
    }
    return result;
}

// Chrono BB on sliding contacts only. For rigid-body reduction order, keep
// all six entries per body, including zero coefficients, in each Jacobian.
// Tolerance applies to the relative norm. residual is the absolute norm.
export async function solveBbContacts(source, inverseMass, freeVelocity, rows, options = {}) {
    return bbSolve(source, inverseMass, freeVelocity, rows, options, true);
}

// Chrono BB with leading scalar rows and optional sliding contacts. Raw
// history values use the best relative residual and maximum absolute change
// in impulse for each iteration, with zeros after early convergence.
export async function solveBb(source, inverseMass, freeVelocity, rows, options = {}) {
    return bbSolve(source, inverseMass, freeVelocity, rows, options, false);
}

async function bbSolve(source, inverseMass, freeVelocity, rows, options, contactsOnly) {
    check(Object.prototype.toString.call(options) === "[object Object]");
    const { maxIterations = 50, tolerance = 0, warmStart = false, precondition = true,
        friction = [], armijoWindow = 10, armijoBacktrace = 3, recordViolation = false, ...unknown } = options;
    check(Object.keys(unknown).length === 0 && typeof warmStart === "boolean" && typeof precondition === "boolean");
    check(Number.isInteger(armijoWindow) && armijoWindow >= 0 && armijoWindow <= 0x7fffffff);
    check(Number.isInteger(armijoBacktrace) && armijoBacktrace >= 0 && armijoBacktrace <= 256);
    check(typeof recordViolation === "boolean");
    checkProjectedSettings(maxIterations, tolerance);
    const { wasm, n, size, entries, contacts } =
        await projectedInput(source, inverseMass, freeVelocity, rows, friction, maxIterations, "bb");
    if (contactsOnly) check(size === 3 * contacts);
    const args = [n, size, entries, maxIterations, tolerance, warmStart, contacts, precondition];
    const count = contactsOnly && !recordViolation && armijoWindow === 10 && armijoBacktrace === 3
        ? wasm.solve_bb_contacts(...args)
        : wasm.solve_bb_configured(...args, armijoWindow, armijoBacktrace, recordViolation);
    if (count === -2) throw new RangeError("Singular BB constraint");
    if (count === -3) throw new RangeError("BB numerical overflow");
    const start = 4 + n + size;
    check(count === start + (recordViolation ? 2 * maxIterations : 0));
    const data = geometryResult(wasm, count);
    const result = {
        iterations: data[0], residual: data[1], relativeResidual: data[2], converged: Boolean(data[3]),
        velocity: data.subarray(4, 4 + n), lambda: data.subarray(4 + n, start),
    };
    if (recordViolation) {
        result.violationHistory = data.subarray(start, start + maxIterations);
        result.deltaLambdaHistory = data.subarray(start + maxIterations);
    }
    return result;
}

// APGD returns Chrono's best projected gradient norm and the zero-based
// iteration index on early exit, or the full budget when exhausted.
// recordViolation adds GetError as error and both padded histories. Chrono
// stops before recording a converged trial. With no rows, residual is zero
// while error retains the 1e31 initial value.
export async function solveApgd(source, inverseMass, freeVelocity, rows, options = {}) {
    check(Object.prototype.toString.call(options) === "[object Object]");
    const { maxIterations = 50, tolerance = 0, warmStart = false, friction = [],
        recordViolation = false, ...unknown } = options;
    check(typeof recordViolation === "boolean");
    check(Object.keys(unknown).length === 0 && typeof warmStart === "boolean");
    checkProjectedSettings(maxIterations, tolerance);
    const { wasm, n, size, entries, contacts } =
        await projectedInput(source, inverseMass, freeVelocity, rows, friction, maxIterations, "apgd");
    const args = [n, size, entries, maxIterations, tolerance, warmStart, contacts];
    const count = recordViolation ? wasm.solve_apgd_diagnostics(...args, 1) : wasm.solve_apgd(...args);
    if (count === -2) throw new RangeError("Singular APGD constraint");
    if (count === -3) throw new RangeError("APGD numerical overflow");
    const start = 3 + n + size;
    check(count === start + (recordViolation ? 1 + 2 * maxIterations : 0));
    const data = geometryResult(wasm, count);
    const result = {
        iterations: data[0], residual: data[1], converged: Boolean(data[2]),
        velocity: data.subarray(3, 3 + n), lambda: data.subarray(3 + n, start),
    };
    if (recordViolation) {
        result.error = data[start];
        result.violationHistory = data.subarray(start + 1, start + 1 + maxIterations);
        result.deltaLambdaHistory = data.subarray(start + 1 + maxIterations);
    }
    return result;
}

// Solve a square sparse system from zero-based [row, column, value] entries.
export async function solveSparse(source, { entries, rhs, initial, method = "gmres", tolerance = 1e-10,
    maxIterations = 1000, restart = 30, precondition = true } = {}) {
    const solver = ["gmres", "bicgstab"].indexOf(method);
    const n = rhs?.length;
    const guess = initial !== undefined;
    check(solver >= 0 && Number.isFinite(tolerance) && tolerance > 0 && typeof precondition === "boolean");
    check(Number.isInteger(maxIterations) && maxIterations > 0 && maxIterations <= 100000);
    check(Number.isInteger(restart) && restart >= 0 && restart <= 256);
    if (solver === 0) check(restart > 0 && n * Math.min(restart, n, maxIterations) <= 4000000);

    const wasm = await instantiate(source);
    const nnz = writeSparse(wasm, n, n, entries, rhs, ...(guess ? [initial] : []));
    const count = sparseCount(wasm.sparse_solve(solver, n, nnz, guess, tolerance, maxIterations, restart, precondition));
    check(count === n + 2);
    const result = geometryResult(wasm, count);
    return { x: result.subarray(2), iterations: result[0], relativeResidual: result[1] };
}

// Each instance retains its own LU factorization for repeated right-hand sides.
export async function factorSparse(source, { size, entries, maxEntries = 1000000 } = {}) {
    check(Number.isInteger(maxEntries) && maxEntries > 0 && maxEntries <= 1000000);
    const wasm = await instantiate(source);
    const nnz = writeSparse(wasm, size, size, entries);
    const storedEntries = sparseCount(wasm.sparse_factor(size, nnz, maxEntries));
    function solve(rhs, transpose) {
        writeSparse(wasm, size, size, [], rhs);
        const count = sparseCount(wasm.sparse_direct(transpose));
        check(count === size);
        return geometryResult(wasm, count);
    }
    return {
        storedEntries,
        solve: rhs => solve(rhs, false),
        solveTranspose: rhs => solve(rhs, true),
    };
}

// Full-rank square QR with Chrono's structural ordering, including explicit zeros.
// columns[k] is the original column of pivot k. x is in original input order.
export async function solveOrderedQr(source, { entries, rhs } = {}) {
    const n = rhs?.length;
    check(Number.isInteger(n) && n >= 1 && n <= 128 && Array.isArray(entries) && entries.length <= 65536);
    const wasm = await instantiate(source);
    const nnz = writeSparse(wasm, n, n, entries, rhs);
    const count = sparseCount(wasm.sparse_ordered_qr?.(n, nnz));
    check(count === 2 * n);
    const result = geometryResult(wasm, count);
    return { x: result.subarray(0, n), columns: Array.from(result.subarray(n)) };
}

// Reuse a sparse QR factorization for square or overdetermined systems.
export async function factorSparseQr(source, { rows, columns, entries, maxEntries = 1000000 } = {}) {
    check(Number.isInteger(maxEntries) && maxEntries > 0 && maxEntries <= 1000000);
    const wasm = await instantiate(source);
    const nnz = writeSparse(wasm, rows, columns, entries);
    const storedEntries = sparseCount(wasm.sparse_qr_factor(rows, columns, nnz, maxEntries));
    return {
        storedEntries,
        solve(rhs) {
            writeSparse(wasm, rows, columns, [], rhs);
            const count = sparseCount(wasm.sparse_qr_solve());
            check(count === columns + 1);
            const result = geometryResult(wasm, count);
            return { x: result.subarray(1), residualNorm: result[0] };
        },
    };
}

function complexFactor(wasm, size, count) {
    const storedEntries = sparseCount(count);
    const zero = new Float64Array(size);
    function solve(adjoint, real, imaginary = zero) {
        writeSparse(wasm, size, size, [], real, imaginary);
        const n = sparseCount(wasm.sparse_complex_solve(adjoint));
        check(n === 2 * size);
        const data = geometryResult(wasm, n);
        return { real: data.subarray(0, size), imaginary: data.subarray(size) };
    }
    return {
        storedEntries,
        solve: (real, imaginary) => solve(false, real, imaginary),
        solveAdjoint: (real, imaginary) => solve(true, real, imaginary),
    };
}

function checkComplexSize(size, maxEntries) {
    check(Number.isInteger(size) && size > 0 && size <= 50000);
    check(Number.isInteger(maxEntries) && maxEntries > 0 && maxEntries <= 1000000);
}

// Each complex entry is [row, column, real, imaginary]. The adjoint is A*.
export async function factorComplex(source, { size, entries, maxEntries = 1000000 } = {}) {
    const wasm = await instantiate(source);
    checkComplexSize(size, maxEntries);
    check(Array.isArray(entries) && entries.length <= 250000);
    const put = doubleWriter(wasm, 4 * entries.length);
    writeEntries(put, entries, size, size, 4);
    return complexFactor(wasm, size, wasm.sparse_complex_factor(size, entries.length, maxEntries));
}

// Real stiffness and mass triplets, frequency in Hz and Rayleigh damping.
export async function factorHarmonic(source, { size, stiffness, mass, frequency,
    alpha = 0, beta = 0, maxEntries = 1000000 } = {}) {
    const wasm = await instantiate(source);
    checkComplexSize(size, maxEntries);
    check([frequency, alpha, beta].every(value => Number.isFinite(value) && value >= 0));
    check(Array.isArray(stiffness) && Array.isArray(mass) && stiffness.length + mass.length <= 250000);
    const put = doubleWriter(wasm, 3 * (stiffness.length + mass.length));
    writeEntries(put, stiffness, size, size);
    writeEntries(put, mass, size, size);
    const count = wasm.sparse_harmonic_factor(size, stiffness.length, mass.length, frequency, alpha, beta, maxEntries);
    return complexFactor(wasm, size, count);
}

// The input allocation can grow Wasm memory. Take a view only afterwards.
function writeVectors(wasm, allocate, ...vectors) {
    const size = vectors.reduce((n, v) => n + v.length, 0);
    check(Number.isInteger(size) && size >= 0 && size <= 0x7fffffff);
    const offset = allocate(size) >>> 0;
    check(offset !== 0);
    const view = new Float64Array(wasm.memory.buffer, offset, size);
    let start = 0;
    for (const v of vectors) {
        for (let i = 0; i < v.length; i++) check(Number.isFinite(v[i]));
        view.set(v, start);
        start += v.length;
    }
}

function motionInput(wasm, ...vectors) {
    writeVectors(wasm, wasm.motion_input, ...vectors);
}

function periRotation(rotation) {
    check(rotation?.length === 4);
    const q = Array.from(rotation);
    check(q.every(Number.isFinite) && Math.hypot(...q) > 0);
    return q;
}

// Generate a configuration for createPeridynamics. For supplied points,
// volume is the total volume shared equally among the samples.
export async function fillPeridynamics(source, { type, lengths, radius, height, points, volume,
    spacing, position = [0, 0, 0], rotation = [1, 0, 0, 0], horizonFactor = 1.6,
    collisionFactor = 0.3, randomness = 0, seed = 0 } = {}) {
    check([spacing, horizonFactor, collisionFactor].every(x => Number.isFinite(x) && x > 0));
    check(Number.isFinite(randomness) && randomness >= 0 && randomness <= 1);
    check(Number.isInteger(seed) && seed >= 0 && seed <= 0xffffffff);
    check(type === "box" || randomness === 0);
    const pose = [...vector(position), ...periRotation(rotation)];
    let kind, shape;
    if (type === "box") {
        kind = 0;
        shape = vector(lengths);
        check(shape.every(x => x > 0));
    } else if (type === "sphere" || type === "cylinder") {
        kind = type === "sphere" ? 1 : 3;
        check(Number.isFinite(radius) && radius > 0);
        shape = [radius];
        if (type === "cylinder") {
            check(Number.isFinite(height) && height > 0);
            shape.push(height);
        }
    } else {
        kind = 2;
        check(type === "points" && Array.isArray(points) && points.length > 0 && points.length <= 100000);
        check(Number.isFinite(volume) && volume > 0);
        shape = new Float64Array(1 + 3 * points.length);
        shape[0] = volume;
        for (let i = 0; i < points.length; i++) shape.set(vector(points[i]), 1 + 3 * i);
    }
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, pose, shape);
    const size = wasm.peri_fill(kind, spacing, horizonFactor, collisionFactor, randomness, seed);
    const count = (size - 2) / 5;
    check(Number.isInteger(count) && count > 0 && count <= 100000);
    const data = geometryResult(wasm, size);
    const nodes = Array.from({ length: count }, (_, i) => {
        const k = 2 + 5 * i;
        return { position: Array.from(data.subarray(k, k + 3)), volume: data[k + 3], boundary: data[k + 4] !== 0 };
    });
    return { nodes, horizon: data[0], contact: { radius: data[1] } };
}

function packObstacles(obstacles) {
    check(Array.isArray(obstacles) && obstacles.length <= 256);
    const data = new Float64Array(12 * obstacles.length);
    for (const [i, obstacle] of obstacles.entries()) {
        check(obstacle && typeof obstacle === "object");
        const position = vector(obstacle.position);
        if (obstacle.type === "sphere") {
            const { velocity = [0, 0, 0], spin = [0, 0, 0], radius, mass } = obstacle;
            check(Number.isFinite(radius) && radius > 0 && Number.isFinite(mass) && mass > 0);
            data.set([0, ...position, ...vector(velocity), ...vector(spin), radius, mass], 12 * i);
        } else {
            check(obstacle.type === "box");
            const lengths = vector(obstacle.lengths);
            const { rotation = [1, 0, 0, 0] } = obstacle;
            check(lengths.every(x => x > 0));
            data.set([1, ...position, ...lengths, ...periRotation(rotation), 0], 12 * i);
        }
    }
    return data;
}

// Solid or liquid peridynamics. Loads are packed XYZ forces in node
// order. The reported forces are internal and exclude both loads and gravity.
export async function createPeridynamics(source, { nodes, young, density, horizon,
    damping, maxStretch, gravity = [0, 0, 0], normalization = "intact",
    implicit, contact, obstacles, linearElastic, springs, liquid } = {}) {
    check(Array.isArray(nodes) && nodes.length > 0 && nodes.length <= 100000);
    check(normalization === "intact" || normalization === "reference");
    check([density, horizon].every(x => Number.isFinite(x) && x > 0));
    let properties, constructor;
    const useImplicit = implicit !== undefined;
    const linear = linearElastic !== undefined;
    const fluid = liquid !== undefined;
    if (springs !== undefined || fluid) {
        check(!linear && !useImplicit && normalization === "intact");
        check(young === undefined && damping === undefined && maxStretch === undefined);
    } else {
        check(Number.isFinite(young) && young > 0);
    }
    if (fluid) {
        check(springs === undefined && liquid && typeof liquid === "object" && !Array.isArray(liquid));
        const { viscosity = 0.01, pressureStiffness = 100 } = liquid;
        check([viscosity, pressureStiffness].every(x => Number.isFinite(x) && x >= 0));
        constructor = "peri_new_liquid";
        properties = [density, horizon, viscosity, pressureStiffness];
    } else if (springs !== undefined) {
        check(springs && typeof springs === "object" && !Array.isArray(springs));
        const { stiffness = 100, damping: viscous = 10, maxStretch: limit } = springs;
        check(Number.isFinite(stiffness) && stiffness > 0 && Number.isFinite(viscous) && viscous >= 0);
        check(limit === undefined || (Number.isFinite(limit) && limit >= 0));
        constructor = "peri_new_springs";
        properties = [density, horizon, stiffness, viscous, limit ?? -1];
    } else if (linear) {
        check(linearElastic && typeof linearElastic === "object" && !Array.isArray(linearElastic));
        check(!useImplicit && normalization === "intact" && maxStretch === undefined);
        check(damping === undefined || damping === 0);
        const { poisson } = linearElastic;
        check(Number.isFinite(poisson) && poisson > -1 && poisson < 0.5);
        constructor = "peri_new_linear";
        properties = [young, density, horizon, poisson];
    } else {
        if (damping === undefined) damping = 0.001;
        if (maxStretch === undefined) maxStretch = 1e30;
        check(Number.isFinite(damping) && damping >= 0 && Number.isFinite(maxStretch) && maxStretch >= 0);
        constructor = useImplicit ? "peri_new_implicit" : "peri_new";
        properties = [young, density, horizon, damping, maxStretch];
    }
    properties.push(...vector(gravity));
    if (useImplicit) {
        check(implicit && typeof implicit === "object" && !Array.isArray(implicit));
        const { breakStretch = maxStretch, tolerance = 1e-10, maxIterations = 200 } = implicit;
        check(Number.isFinite(breakStretch) && breakStretch >= maxStretch);
        check(Number.isFinite(tolerance) && tolerance > 0);
        check(Number.isInteger(maxIterations) && maxIterations >= 1 && maxIterations <= 100000);
        properties.push(breakStretch, tolerance, maxIterations);
    }
    const n = nodes.length;
    const material = contact === undefined ? null : nscParameters(contact);
    const flags = material && new Float64Array(n);
    const radius = contact?.radius;
    if (material) check(Number.isFinite(radius) && radius > 0);
    check(obstacles === undefined || material);
    const obstacleData = obstacles === undefined ? null : packObstacles(obstacles);
    const obstacleCount = obstacleData ? obstacleData.length / 12 : 0;
    const input = new Float64Array(8 * n);
    for (const [i, node] of nodes.entries()) {
        check(node && typeof node === "object");
        const { position, velocity = [0, 0, 0], volume, fixed = false, boundary = false } = node;
        check(Number.isFinite(volume) && volume > 0 && typeof fixed === "boolean");
        check(typeof boundary === "boolean" && (!boundary || flags));
        if (flags) flags[i] = Number(boundary);
        input.set([...vector(position), ...vector(velocity), volume, Number(fixed)], 8 * i);
    }
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, input);
    const read = useImplicit ? wasm.peri_state_implicit : wasm.peri_state;
    const bonds = wasm[constructor](...properties);
    check(bonds >= 0);
    if (normalization === "reference") check(wasm.peri_normalization(1) === 0);
    if (flags) {
        writeVectors(wasm, wasm.mesh_values, flags);
        check(wasm.peri_contact(radius, ...material) === 0);
        // Optional Bullet sphere queries use [node, projectile] envelopes in meters.
        const envelopes = contact.projectileEnvelopes;
        if (envelopes !== undefined) {
            check(Array.isArray(envelopes) && envelopes.length === 2 &&
                envelopes.every(v => Number.isFinite(v) && v >= 0));
            check(wasm.peri_projectile_envelopes?.(...envelopes) === 0);
        }
        // Optional fragment contact uses [node envelope, box envelope, box safe margin].
        const fragments = contact.fragmentEnvelopes;
        if (fragments !== undefined) {
            check(Array.isArray(fragments) && fragments.length === 3 &&
                fragments.every(v => Number.isFinite(v) && v >= 0));
            check(wasm.peri_fragment_envelopes?.(...fragments) === 0);
        }
        if (obstacleCount) {
            writeVectors(wasm, wasm.mesh_values, obstacleData);
            check(wasm.peri_obstacles() === obstacleCount);
        }
    }
    const header = useImplicit ? 4 : 3;
    const stride = useImplicit ? 5 : 4;
    const bondStart = header + 10 * n;
    return {
        step(dt, loads = []) {
            check(Number.isFinite(dt) && dt > 0 && (loads?.length === 0 || loads?.length === 3 * n));
            writeVectors(wasm, wasm.mesh_values, loads);
            const broken = wasm.peri_step(dt);
            if (broken === -2) throw new RangeError("Peridynamics solver did not converge");
            check(broken >= 0);
            return broken;
        },
        // Committed damage only. Fractured includes broken bonds.
        damage() {
            const size = wasm.peri_damage?.();
            check(size === 5);
            const [intact, fractured, broken, fracture, failure] = geometryResult(wasm, size);
            return { intact, fractured, broken, firstFractureTime: fracture < 0 ? null : fracture,
                firstBreakTime: failure < 0 ? null : failure };
        },
        liquidState() {
            check(fluid);
            const size = wasm.peri_liquid_state();
            check(size === 3 * n);
            const data = geometryResult(wasm, size);
            return Array.from({ length: n }, (_, i) => ({
                density: data[3 * i], pressure: data[3 * i + 1], volume: data[3 * i + 2],
            }));
        },
        linearState() {
            check(linear);
            const size = wasm.peri_linear_state();
            check(size === 3 * n);
            const data = geometryResult(wasm, size);
            return Array.from({ length: n }, (_, i) => ({
                weightedVolume: data[3 * i], dilatation: data[3 * i + 1], elasticEnergy: data[3 * i + 2],
            }));
        },
        energy() {
            const size = wasm.peri_energy();
            check(size === 5);
            const [translation, rotation, potential, elastic, total] = geometryResult(wasm, size);
            return { translation, rotation, potential, elastic, total };
        },
        obstacles() {
            if (!obstacleCount) return [];
            const size = wasm.peri_obstacle_state();
            check(size === 12 * obstacleCount);
            const data = geometryResult(wasm, size);
            const xyz = k => Array.from(data.subarray(k, k + 3));
            return Array.from({ length: obstacleCount }, (_, i) => {
                const k = 12 * i;
                const position = xyz(k + 1);
                if (data[k] === 0) return { type: "sphere", position, velocity: xyz(k + 4),
                    spin: xyz(k + 7), radius: data[k + 10], mass: data[k + 11] };
                check(data[k] === 1);
                return { type: "box", position, lengths: xyz(k + 4),
                    rotation: Array.from(data.subarray(k + 7, k + 11)) };
            });
        },
        // Impulse on b during the most recent successful step. Obstacle
        // indices follow the n peridynamic nodes, in the input order.
        impacts() {
            const size = wasm.peri_impacts();
            if (size === 0) return [];
            check(size > 0 && size % 9 === 0);
            const data = geometryResult(wasm, size);
            return Array.from({ length: size / 9 }, (_, i) => {
                const k = 9 * i;
                return { a: data[k], b: data[k + 1], normal: Array.from(data.subarray(k + 2, k + 5)),
                    impulse: Array.from(data.subarray(k + 5, k + 8)), penetration: data[k + 8] };
            });
        },
        state() {
            const size = read();
            check(size === bondStart + stride * bonds);
            const data = geometryResult(wasm, size);
            const xyz = start => Array.from(data.subarray(start, start + 3));
            return {
                time: data[0], elasticEnergy: data[1], pendingFractures: data[2],
                ...(useImplicit ? { pendingBreaks: data[3] } : {}),
                nodes: Array.from({ length: n }, (_, i) => {
                    const k = header + 10 * i;
                    return { position: xyz(k), velocity: xyz(k + 3), force: xyz(k + 6), boundary: data[k + 9] !== 0 };
                }),
                bonds: Array.from({ length: bonds }, (_, i) => {
                    const k = bondStart + stride * i;
                    return { a: data[k], b: data[k + 1], rest: data[k + 2], broken: data[k + 3] !== 0,
                        ...(useImplicit ? { fractured: data[k + 4] !== 0 } : {}) };
                }),
            };
        },
    };
}

function networkSettings({ hhtAlpha = 0, tolerance = 1e-10, maxIterations = 20 }) {
    check(Number.isFinite(hhtAlpha) && hhtAlpha >= -1 / 3 && hhtAlpha <= 0);
    check(Number.isFinite(tolerance) && tolerance > 0);
    check(Number.isInteger(maxIterations) && maxIterations > 0 && maxIterations <= 100);
    return [hhtAlpha, tolerance, maxIterations];
}

function networkStatus(code, expected = 1) {
    if (code === -2) throw new RangeError("Network did not converge");
    if (code === -3) throw new RangeError("Network numerical failure");
    if (code !== expected) throw new RangeError("Invalid network input");
}

// One translational coordinate per mass. A null second endpoint grounds a spring.
export async function createSpringNetwork(source, { masses, springs, ...options } = {}) {
    const settings = networkSettings(options);
    const n = masses?.length;
    check(Number.isInteger(n) && n > 0 && n <= 256);
    check(Array.isArray(springs) && springs.length <= 4096);
    const ns = springs.length;
    const data = new Float64Array(n + 5 * ns);
    for (let i = 0; i < n; i++) {
        check(Number.isFinite(masses[i]) && masses[i] > 0);
        data[i] = masses[i];
    }
    for (const [i, spring] of springs.entries()) {
        check(spring && typeof spring === "object");
        const { a, b = null, stiffness = 0, cubic = 0, damping = 0 } = spring;
        check(a !== b && [stiffness, cubic, damping].every(x => Number.isFinite(x) && x >= 0));
        data.set([index(a, n), b === null ? -1 : index(b, n), stiffness, cubic, damping], n + 5 * i);
    }
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, data);
    networkStatus(wasm.network_new(n, ns, ...settings));
    return networkApi(wasm, n);
}

// Vectors contain XYZ triples for free nodes in input order. Step loads
// supplement the persistent nodal loads and gravity supplied at construction.
export async function createTrussNetwork(source, options = {}) {
    const wasm = await instantiate(source);
    return spatialApi(wasm, options, [], wasm.network_truss);
}

export async function createSpatialNetwork(source, { tetrahedra = [], ...options } = {}) {
    const wasm = await instantiate(source);
    let damped = false;
    const plastic = new Set();
    const api = spatialApi(wasm, options, tetrahedra, (...settings) => {
        // Preserve the compact layouts used by earlier elastic and von Mises builds.
        const hasCone = tetrahedra.some(t => t.druckerPrager !== undefined);
        const width = hasCone ? 6 : tetrahedra.some(t => t.elasticYield !== undefined) ? 3 : 2;
        const coefficients = new Float64Array(width * tetrahedra.length);
        for (const [i, { alpha = 0, beta = 0, elasticYield, druckerPrager }] of tetrahedra.entries()) {
            check(Number.isFinite(alpha) && alpha >= 0 && Number.isFinite(beta) && beta >= 0);
            coefficients[width * i] = alpha;
            coefficients[width * i + 1] = beta;
            if (alpha || beta) damped = true;
            if (druckerPrager !== undefined) {
                check(elasticYield === undefined && druckerPrager && typeof druckerPrager === "object");
                check(Object.keys(druckerPrager).every(key => ["intercept", "alpha", "dilatancy"].includes(key)));
                const { intercept, alpha: slope, dilatancy = 0 } = druckerPrager;
                checkCone(intercept, slope, dilatancy);
                plastic.add(i);
                coefficients.set([intercept, slope, dilatancy], width * i + 3);
            } else if (elasticYield !== undefined) {
                check(Number.isFinite(elasticYield) && elasticYield > 0);
                plastic.add(i);
                coefficients[width * i + 2] = elasticYield;
            }
        }
        if (!damped && !plastic.size) return wasm.network_spatial(...settings);
        writeVectors(wasm, wasm.mesh_values, coefficients);
        if (hasCone) return wasm.network_spatial_materials(...settings);
        return plastic.size ? wasm.network_spatial_plastic(...settings) : wasm.network_spatial_damped(...settings);
    });
    const count = tetrahedra.length;
    return {
        ...api,
        // Strain and stress are in the element frame, forces in world XYZ
        // in the element's input node order.
        solid(i) {
            const size = wasm.network_solid(index(i, count));
            networkStatus(size, 24);
            const data = geometryResult(wasm, size);
            check(data.every(Number.isFinite));
            // network_solid supplies elastic strain. Report total strain and
            // recoverable energy from the accepted history for plastic solids.
            const material = plastic.has(i) ? plasticResponse(wasm, wasm.network_plastic_state(i)) : undefined;
            const strain = Array.from(material?.strain ?? data.subarray(0, 6));
            const stress = Array.from(data.subarray(6, 12));
            const strainEnergyDensity = material?.elasticEnergy ??
                0.5 * strain.reduce((sum, e, j) => sum + e * stress[j], 0);
            check(Number.isFinite(strainEnergyDensity));
            const forces = forceRows(data.subarray(12));
            if (damped) networkStatus(wasm.network_damping(i), 12);
            const dampingForces = forceRows(damped ? geometryResult(wasm, 12) : new Float64Array(12));
            const totalForces = forces.map((row, j) => row.map((value, k) => value + dampingForces[j][k]));
            check(totalForces.every(row => row.every(Number.isFinite)));
            return { strain, stress, strainEnergyDensity, forces, dampingForces, totalForces,
                ...(material ? { material } : {}) };
        },
    };
}

function spatialApi(wasm, { nodes, bars = [], gravity = [0, 0, 0], ...options }, tetrahedra, build) {
    const settings = networkSettings(options);
    check(Array.isArray(nodes) && nodes.length > 0 && nodes.length <= 4096);
    check(Array.isArray(bars) && Array.isArray(tetrahedra));
    const elements = bars.length + tetrahedra.length;
    check(elements <= 4096);
    const mesh = meshApi(wasm, gravity);
    let free = 0;
    for (const node of nodes) {
        check(node && typeof node === "object");
        const { position, fixed = false, mass = 0, load = [0, 0, 0], velocity } = node;
        const id = mesh.addNode(position, fixed, mass);
        if (velocity !== undefined) mesh.setVelocity(id, velocity);
        mesh.setLoad(id, load);
        if (!fixed) free++;
    }
    check(free > 0 && free <= 85);
    for (const bar of bars) {
        check(bar && typeof bar === "object");
        mesh.addBar(bar.a, bar.b, bar);
    }
    for (const tetra of tetrahedra) {
        check(tetra && typeof tetra === "object");
        mesh.addTetra(tetra.ids, tetra);
    }
    const count = bars.length;
    networkStatus(build(...settings));
    return {
        ...networkApi(wasm, 3 * free),
        bar(i) {
            const size = wasm.network_bar(index(i, count));
            networkStatus(size, 6);
            return barState(geometryResult(wasm, size));
        },
    };
}

function networkApi(wasm, n) {
    const zero = new Float64Array(n);
    return {
        ...implicitControl(wasm, wasm.network_convergence),
        initialize({ displacement = zero, velocity = zero, load = zero } = {}) {
            check([displacement, velocity, load].every(v => v?.length === n));
            writeVectors(wasm, wasm.mesh_values, displacement, velocity, load);
            networkStatus(wasm.network_initialize());
        },
        step(dt, load = zero) {
            check(Number.isFinite(dt) && dt > 0 && load?.length === n);
            writeVectors(wasm, wasm.mesh_values, load);
            networkStatus(wasm.network_step(dt));
        },
        stepControlled(dt, load = zero, {
            policy: input, stepSize = 0, successfulSteps = 0, minStep = 1e-10, relativeTolerance = 1e-4, maxAttempts = 256,
        } = {}) {
            check([dt, stepSize, minStep, relativeTolerance].every(Number.isFinite) && load?.length === n);
            check(Number.isInteger(successfulSteps) && successfulSteps >= 0 && successfulSteps < 2 ** 32);
            check(Number.isInteger(maxAttempts) && maxAttempts > 0 && maxAttempts <= 256);
            const policy = stepPolicy(input);
            const header = policy ? 6 : 5;
            writeVectors(wasm, wasm.mesh_values, load);
            networkStatus(controlledAdvance(wasm, "network_controlled", policy, dt, stepSize, successfulSteps,
                minStep, relativeTolerance, maxAttempts), header);
            const [h, streak, accepted, rejected, iterations, terminated] = geometryResult(wasm, header);
            return { stepSize: h, successfulSteps: streak, minStep, relativeTolerance, maxAttempts,
                accepted, rejected, iterations, ...(policy && { policy, terminated }) };
        },
        stepRamp(dt, load, maxHalvings = 6) {
            check(Number.isFinite(dt) && dt > 0 && load?.length === n);
            check(Number.isInteger(maxHalvings) && maxHalvings >= 0 && maxHalvings <= 8);
            writeVectors(wasm, wasm.mesh_values, load);
            const count = wasm.network_ramp(dt, maxHalvings);
            if (count <= 0) networkStatus(count);
            return count;
        },
        state() {
            const count = wasm.network_state();
            networkStatus(count, 3 + 3 * n);
            const values = geometryResult(wasm, count);
            const part = i => values.subarray(3 + i * n, 3 + (i + 1) * n);
            return { time: values[0], iterations: values[1], residual: values[2],
                displacement: part(0), velocity: part(1), acceleration: part(2) };
        },
    };
}

function beamSectionMass({ massPerLength, polarInertiaPerLength,
    massCenter = [0, 0], transverseInertiaPerLength }) {
    check(massCenter?.length === 2);
    const custom = transverseInertiaPerLength !== undefined;
    const j = custom ? vector(transverseInertiaPerLength) : [0, 0, 0];
    return [massPerLength, polarInertiaPerLength, massCenter[0], massCenter[1], +custom, ...j];
}

function cosseratValues(x, size = 6) {
    check((Array.isArray(x) || ArrayBuffer.isView(x)) && x.length === size);
    return Array.from({length: size}, (_, i) => x[i]);
}
// Linear Cosserat beam section. Use a circular or rectangular solid
// (diameter or widthY/widthZ, young, shear), six principal rigidities
// [EA, KyGA, KzGA, GJ, EIy, EIz], or a full 6x6 material matrix.
// Alternatively pass mesh: {vertices, triangles, materials}. Vertices
// are local [y,z] pairs. Supply one {young,shear} material or one per
// vertex. For the two-triangle rectangle or twelve-triangle disk replace
// vertices and triangles with widthY and widthZ, or diameter.
// Damping is either a Rayleigh beta or six diagonal coefficients.
// Strain and rate use axial, shear Y/Z, twist and curvature Y/Z order.
export async function createCosseratSection(source, options) {
    return installCosseratSection(await instantiate(source), options);
}

function installCosseratSection(wasm, options) {
    const values = cosseratValues;
    check(Object.prototype.toString.call(options) === "[object Object]");
    const {rotation = 0, centroid = [0,0], shearRotation = 0, shearCenter = [0,0],
        damping = 0, mesh, matrix, rigidities, diameter, widthY, widthZ, young, shear, ...other} = options;
    check(!Object.keys(other).length);
    const axes = [rotation, ...values(centroid, 2), shearRotation, ...values(shearCenter, 2)];
    const damp = typeof damping === "number" ? [damping] : values(damping);
    let kind, parameters, meshArgs;
    if (mesh !== undefined) {
        check([matrix, rigidities, diameter, widthY, widthZ, young, shear].every(x => x === undefined));
        check(axes.every(x => x === 0) && Object.prototype.toString.call(mesh) === "[object Object]");
        const {vertices, triangles, materials, diameter: d, widthY: y, widthZ: z, ...unknown} = mesh;
        check(!Object.keys(unknown).length && Array.isArray(materials) &&
            materials.length >= 1 && materials.length <= 65536);
        parameters = [];
        for (const item of materials) {
            check(Object.prototype.toString.call(item) === "[object Object]");
            const {young, shear, ...extra} = item;
            check(!Object.keys(extra).length);
            parameters.push(young, shear);
        }
        if (vertices !== undefined || triangles !== undefined) {
            check(d === undefined && y === undefined && z === undefined);
            check(Array.isArray(vertices) && vertices.length >= 3 && vertices.length <= 65536);
            check(Array.isArray(triangles) && triangles.length >= 1 && triangles.length <= 65536);
            check(materials.length === 1 || materials.length === vertices.length);
            for (const v of vertices) parameters.push(...values(v, 2));
            for (const t of triangles) parameters.push(...values(t, 3));
            meshArgs = [0, vertices.length, triangles.length, materials.length];
        } else {
            check(materials.length === 1);
            if (d !== undefined) {
                check(y === undefined && z === undefined);
                parameters.push(d);
                meshArgs = [1, 0, 0, 1];
            } else {
                parameters.push(y, z);
                meshArgs = [2, 0, 0, 1];
            }
        }
    } else if (matrix !== undefined || rigidities !== undefined) {
        check([diameter, widthY, widthZ, young, shear].every(x => x === undefined));
        if (matrix !== undefined) {
            check(rigidities === undefined && Array.isArray(matrix) && matrix.length === 6);
            kind = 3;
            parameters = Array.from(matrix, row => values(row)).flat();
        } else {
            kind = 2;
            parameters = values(rigidities);
        }
    } else if (diameter !== undefined) {
        check(widthY === undefined && widthZ === undefined);
        kind = 0;
        parameters = [diameter, young, shear];
    } else {
        kind = 1;
        parameters = [widthY, widthZ, young, shear];
    }
    check(typeof wasm.cosserat_section === "function" && typeof wasm.cosserat_resultants === "function");
    if (meshArgs) check(typeof wasm.cosserat_mesh === "function" && typeof wasm.cosserat_vertex_stresses === "function");
    writeVectors(wasm, wasm.mesh_values, meshArgs ? [] : axes, parameters, damp);
    const data = geometryResult(wasm, meshArgs ? wasm.cosserat_mesh(...meshArgs) : wasm.cosserat_section(kind));
    check(data.length === 108);
    const block = k => Array.from({length: 6}, (_, i) => Array.from(data.subarray(k + i*6, k + i*6 + 6)));
    return {
        stiffness: block(0), damping: block(36), transform: block(72),
        // Each point owns its plastic history. Chrono keeps Y shear
        // elastic even beyond its yield limit. Viscous loads are separate.
        plasticity(options = {}) {
            return cosseratPlasticPoint(wasm, options);
        },
        // Elastic [sigma_xx, sigma_xy, sigma_xz] in Pa, in mesh vertex order.
        vertexStresses(strain) {
            check(meshArgs);
            writeVectors(wasm, wasm.mesh_values, values(strain));
            const result = geometryResult(wasm, wasm.cosserat_vertex_stresses());
            return Array.from({length: result.length / 3}, (_, i) => Array.from(result.subarray(3*i, 3*i+3)));
        },
        evaluate(strain, rate = [0,0,0,0,0,0]) {
            writeVectors(wasm, wasm.mesh_values, values(strain), values(rate));
            const result = geometryResult(wasm, wasm.cosserat_resultants());
            check(result.length === 12);
            const xyz = i => Array.from(result.subarray(i, i + 3));
            return {force: xyz(0), torque: xyz(3), dampingForce: xyz(6), dampingTorque: xyz(9)};
        },
    };
}

// Constant yield limits with optional linear isotropic and kinematic
// hardening, all in [N_x,N_y,N_z,M_x,M_y,M_z] order.
function cosseratPlasticLaw(options) {
    const values = cosseratValues;
    check(Object.prototype.toString.call(options) === "[object Object]");
    const {yieldLimits = Array(6).fill(1000), isotropic = Array(6).fill(0), kinematic = Array(6).fill(0),
        tolerance = 1e-7, maxIterations = 5, ...extra} = options;
    check(!Object.keys(extra).length);
    return [...values(yieldLimits), ...values(isotropic), ...values(kinematic), tolerance, maxIterations];
}

function cosseratPlasticPoint(wasm, options) {
    check(typeof wasm.cosserat_plastic === "function");
    const values = cosseratValues;
    const law = cosseratPlasticLaw(options);
    function run(mode, block, strain = []) {
        writeVectors(wasm, wasm.mesh_values, law, block, strain);
        return geometryResult(wasm, wasm.cosserat_plastic(mode));
    }
    let history = run(0, new Float64Array(13));
    function trial(strain, commit) {
        const r = run(1, history, values(strain));
        check(r.length === 25);
        const result = {force: Array.from(r.subarray(0,3)), torque: Array.from(r.subarray(3,6)),
            elastic: Array.from(r.subarray(6,12)), totalFlow: r[12],
            accumulated: Array.from(r.subarray(13,19)), plastic: Array.from(r.subarray(19))};
        if (commit) history = r.slice(12);
        return result;
    }
    return {
        trial(strain) { return trial(strain, false); },
        advance(strain) { return trial(strain, true); },
        stiffness(strain) {
            const k = run(2, history, values(strain));
            check(k.length === 36);
            return Array.from({length: 6}, (_, i) => Array.from(k.subarray(6*i, 6*i+6)));
        },
        // ChInternalDataLumpedCosserat checkpoint, thirteen doubles.
        checkpoint() { return history.slice(); },
        restore(block) { history = run(0, values(block, 13)); },
        reset() { history.fill(0); },
    };
}

function beamWrench(v, i) {
    return { force: Array.from(v.subarray(i,i+3)), torque: Array.from(v.subarray(i+3,i+6)) };
}

function beamInertiaResponse(data) {
    check(data.length === 120);
    return { quadratic: beamWrench(data,0), total: beamWrench(data,6), mass: data.slice(12,48),
        damping: data.slice(48,84), stiffness: data.slice(84,120) };
}

function cosseratInertiaInput(definition) {
    check(Object.prototype.toString.call(definition) === "[object Object]");
    const {density, diameter, widthY, widthZ, area, iyy, izz,
        massPerLength, massCenter, reference, principal, ...extra} = definition;
    check(!Object.keys(extra).length);
    let kind, properties;
    if (reference !== undefined || principal !== undefined) {
        check([density, diameter, widthY, widthZ, area, iyy, izz].every(x => x === undefined));
        check(reference === undefined || principal === undefined);
        const center = massCenter === undefined ? [0,0] : massCenter;
        check((Array.isArray(center) || ArrayBuffer.isView(center)) && center.length === 2);
        kind = reference === undefined ? 4 : 3;
        properties = [massPerLength, center[0], center[1], ...vector(kind === 3 ? reference : principal)];
    } else {
        check(massPerLength === undefined && massCenter === undefined);
        if (diameter !== undefined) {
            check([widthY, widthZ, area, iyy, izz].every(x => x === undefined));
            kind = 0;
            properties = [density, diameter];
        } else if (widthY !== undefined || widthZ !== undefined) {
            check([area, iyy, izz].every(x => x === undefined));
            kind = 1;
            properties = [density, widthY, widthZ];
        } else {
            kind = 2;
            properties = [density, area, iyy, izz];
        }
    }
    return {kind, properties};
}

// Cosserat mass per unit length in material axes. Supply a uniform density
// with diameter, widthY/widthZ, or area/iyy/izz. Alternatively specify
// massPerLength and either reference [Jyy,Jzz,Jyz] about the reference
// line (signed off-diagonal -Jyz), or principal [Jyy,Jzz,angle] about
// the mass center. massCenter is the Y/Z offset in metres, angle in radians.
// evaluate returns wrenches and flat row-major 6x6 matrices as in createBeamInertia.
// sectionMass holds the centroidal moments for that API and lumped beam assembly.
export async function createCosseratInertia(source, definition) {
    const {kind, properties} = cosseratInertiaInput(definition);
    const wasm = await instantiate(source);
    check(typeof wasm.cosserat_inertia === "function");
    function run(w, alpha, acceleration, flags) {
        writeVectors(wasm, wasm.mesh_values, properties, vector(w), vector(alpha), vector(acceleration));
        const data = geometryResult(wasm, wasm.cosserat_inertia(kind, flags));
        check(data.length === 133);
        return data;
    }
    const zero = [0,0,0];
    const data = run(zero, zero, zero, 0);
    return {
        massPerLength: data[0],
        reference: Array.from(data.subarray(1,4)),
        principal: Array.from(data.subarray(4,7)),
        sectionMass: {massPerLength: data[0], polarInertiaPerLength: data[7],
            massCenter: Array.from(data.subarray(8,10)),
            transverseInertiaPerLength: Array.from(data.subarray(10,13))},
        evaluate(angularVelocity, angularAcceleration, acceleration, options = {}) {
            const flags = cosseratInertiaFlags(options);
            return beamInertiaResponse(run(angularVelocity, angularAcceleration, acceleration, flags).subarray(13));
        },
    };
}

function cosseratInertiaFlags(options) {
    check(Object.prototype.toString.call(options) === "[object Object]");
    const {numerical = false, damping = true, stiffness = true, ...other} = options;
    check(!Object.keys(other).length && [numerical,damping,stiffness].every(x => typeof x === "boolean"));
    return +damping + 2*stiffness + 4*numerical;
}

function igaMaterial(definition) {
    check(Object.prototype.toString.call(definition) === "[object Object]");
    const {section, inertia, integrationPoints, plasticity, gyroscopic = true, lumpedMass = true, ...extra} = definition;
    check(!Object.keys(extra).length && typeof gyroscopic === "boolean" && typeof lumpedMass === "boolean");
    check(integrationPoints === undefined ||
        (Number.isInteger(integrationPoints) && integrationPoints >= 1 && integrationPoints <= 10));
    const {kind, properties} = cosseratInertiaInput(inertia);
    const law = plasticity === undefined ? [] : cosseratPlasticLaw(plasticity);
    const flags = 2*(plasticity !== undefined) + 4*gyroscopic + 8*lumpedMass;
    return {section,law,properties,flags,kind,integrationPoints,plasticity};
}

function igaInput(definition, degree, points, up) {
    check(Object.prototype.toString.call(definition) === "[object Object]");
    const {reference, knots, ...material} = definition;
    const curve = points !== undefined;
    check(curve ? reference === undefined : up === undefined);
    const controls = curve ? points : reference;
    check(Array.isArray(controls) && controls.length >= 2 && controls.length <= (degree === undefined ? 20 : 128));
    const n = controls.length;
    if (degree !== undefined) check(degree < n);
    function encode(nodes, moving) {
        check(Array.isArray(nodes) && nodes.length === n);
        const data = [];
        for (let i = 0; i < n; i++) {
            const node = nodes[i];
            check(Object.prototype.toString.call(node) === "[object Object]");
            const {position, rotation = [1,0,0,0], velocity, spin, ...unknown} = node;
            check(!Object.keys(unknown).length);
            data.push(...vector(position), ...cosseratValues(rotation, 4));
            if (moving) {
                data.push(...vector(velocity === undefined ? [0,0,0] : velocity),
                    ...vector(spin === undefined ? [0,0,0] : spin));
            } else {
                check(velocity === undefined && spin === undefined);
            }
        }
        return data;
    }
    const frames = curve
        ? [...Array.from(points,vector).flat(), ...vector(up === undefined ? [0,1,0] : up)]
        : encode(reference, false);
    const window = knots === undefined ? [] : cosseratValues(knots, n+1+(degree ?? n-1));
    const input = igaMaterial(material);
    const flags = input.flags + (knots === undefined ? 0 : 1) + 16*curve;
    return {...input,n,encode,frames,window,flags};
}

// One ChElementBeamIGA span. The section, inertia and optional plasticity
// definitions follow createCosseratSection, createCosseratInertia and
// section.plasticity. Nodes use world positions and velocities, quaternion
// rotations [w,x,y,z], and local spin. advance commits material history only.
export async function createIgaBeam(source, definition) {
    const {n,section,encode,frames,window,law,properties,flags,kind,integrationPoints,plasticity} =
        igaInput(definition);
    const wasm = await instantiate(source);
    check(typeof wasm.iga_beam === "function" && typeof wasm.iga_forces === "function" &&
        typeof wasm.iga_checkpoint === "function");
    installCosseratSection(wasm, section);
    writeVectors(wasm, wasm.mesh_values, frames, window, law, properties);
    const info = geometryResult(wasm, wasm.iga_beam(n, integrationPoints ?? 0, flags, kind));
    check(info.length === 3+2*n);
    const count = info[2];
    function evaluate(nodes, commit) {
        writeVectors(wasm, wasm.mesh_values, encode(nodes, true));
        const data = geometryResult(wasm, wasm.iga_forces(commit));
        check(data.length === n*6 + count*12);
        let index = 0;
        const read = length => {
            const values = Array.from(data.subarray(index, index+length));
            index += length;
            return values;
        };
        const loads = Array.from({length:n}, () => ({force: read(3), torque: read(3)}));
        const points = Array.from({length:count}, () => ({strain: read(6), stress: read(6)}));
        return {loads, points};
    }
    return {
        length: info[0], mass: info[1], integrationPoints: count, knots: Array.from(info.subarray(3)),
        nodalMass: info[1]/n,
        gravity(nodes, acceleration) {
            check(typeof wasm.iga_gravity === "function");
            writeVectors(wasm, wasm.mesh_values, encode(nodes,true));
            const data = geometryResult(wasm, wasm.iga_gravity(...vector(acceleration)));
            check(data.length === 6*n);
            return Array.from({length:n}, (_,i) => beamWrench(data,6*i));
        },
        // Row-major K*stiffness + R*damping + M*mass in world XYZ, local spin order.
        krm(nodes, options = {}) {
            check(typeof wasm.iga_krm === "function" && Object.prototype.toString.call(options) === "[object Object]");
            const {stiffness = 0, damping = 0, mass = 1, delta = 1e-10, inertia = {},
                accelerations, ...other} = options;
            check(!Object.keys(other).length && [stiffness,damping,mass,delta].every(Number.isFinite));
            const flags = cosseratInertiaFlags(inertia);
            const input = encode(nodes,true);
            if (accelerations !== undefined) {
                check(Array.isArray(accelerations) && accelerations.length === n);
                for (const a of accelerations) {
                    check(Object.prototype.toString.call(a) === "[object Object]");
                    const {linear,angular,...unknown} = a;
                    check(!Object.keys(unknown).length);
                    input.push(...vector(linear),...vector(angular));
                }
            }
            writeVectors(wasm, wasm.mesh_values, input);
            const data = geometryResult(wasm, wasm.iga_krm(stiffness,damping,mass,delta,flags));
            check(data.length === 36*n*n);
            return data;
        },
        trial(nodes) { return evaluate(nodes, 0); },
        advance(nodes) { return evaluate(nodes, 1); },
        checkpoint() { return geometryResult(wasm, wasm.iga_checkpoint(0)); },
        restore(block) {
            const size = plasticity === undefined ? 1 : 1+26*count;
            writeVectors(wasm, wasm.mesh_values, cosseratValues(block, size));
            check(wasm.iga_checkpoint(1) === size);
        },
    };
}

function beamStepInput(wasm, count, dt, supports, gravity, loads, wrench) {
    check(Number.isFinite(dt) && Array.isArray(loads));
    check(loads.length === 0 || loads.length === count);
    check(Array.isArray(supports) && supports.length <= count);
    const input = vector(gravity);
    for (const motion of supports) {
        check(motion && typeof motion === "object" && !Array.isArray(motion));
        const {node, velocity = [0, 0, 0], spin = [0, 0, 0], ...rest} = motion;
        check(Object.keys(rest).length === 0 && Number.isInteger(node) && node >= 0 && node < count);
        input.push(node, ...vector(velocity), ...vector(spin));
    }
    for (const load of loads) input.push(...wrench(load));
    writeVectors(wasm, wasm.mesh_values, input);
}

// Implicit linearized Euler for a complete IGA spline at rest. The section
// inputs follow createIgaBeam. Supply degree, full control frames, optional
// global knots, fixed node indices and positive force-difference step delta.
// Alternatively replace reference frames with control points plus an optional
// up direction (default +Y) to build rotations from the spline tangents.
export async function createIgaMotion(source, definition) {
    check(Object.prototype.toString.call(definition) === "[object Object]");
    const {degree, points, up, fixed = [], delta = 1e-10, ...span} = definition;
    check(Number.isInteger(degree) && degree >= 1 && degree <= 9);
    check(Number.isFinite(delta) && delta > 0 && Number.isFinite(1/delta));
    const {n,section,frames,window,law,properties,flags,kind,integrationPoints} =
        igaInput(span, degree, points, up);
    check(Array.isArray(fixed) && fixed.length <= n);
    for (const i of fixed) check(Number.isInteger(i) && i >= 0 && i < n);
    const wasm = await instantiate(source);
    check([wasm.iga_motion,wasm.iga_motion_step,wasm.iga_motion_state,wasm.iga_motion_history]
        .every(fn => typeof fn === "function"));
    installCosseratSection(wasm, section);
    writeVectors(wasm, wasm.mesh_values, fixed, frames, window, law, properties);
    const knots = geometryResult(wasm, wasm.iga_motion(n,degree,integrationPoints ?? 0,flags,kind,fixed.length));
    check(knots.length === n+degree+1);
    function state() {
        const data = geometryResult(wasm, wasm.iga_motion_state());
        check(data.length === 1+25*n);
        let k = 1;
        const xyz = () => [data[k++],data[k++],data[k++]];
        const nodes = Array.from({length:n}, () => ({
            position: xyz(), rotation: [data[k++],...xyz()], velocity: xyz(), spin: xyz(),
            acceleration: xyz(), angularAcceleration: xyz(),
            reaction: {force: xyz(), torque: xyz()},
        }));
        return {time:data[0],nodes};
    }
    function wrench(load) {
        check(Object.prototype.toString.call(load) === "[object Object]");
        const {force = [0,0,0], torque = [0,0,0], ...extra} = load;
        check(!Object.keys(extra).length);
        return [...vector(force),...vector(torque)];
    }
    function location(index, eta) {
        check(Number.isInteger(index) && index >= 0 && index < n-degree && Number.isFinite(eta));
    }
    function project(index, eta, load, distributed) {
        location(index, eta);
        check(typeof wasm.iga_motion_load === "function");
        writeVectors(wasm, wasm.mesh_values, wrench(load));
        const data = geometryResult(wasm, wasm.iga_motion_load(index,eta,distributed));
        const start = distributed ? 0 : 2;
        check(data.length === start+6*n);
        const loads = Array.from({length:n}, (_,i) => beamWrench(data,start+6*i));
        return distributed ? loads : {loads, jacobian:data[0], volumeJacobian:data[1]};
    }
    function advance(dt, supports, gravity, loads) {
        beamStepInput(wasm, n, dt, supports, gravity, loads, wrench);
        if (supports.length) {
            check(typeof wasm.iga_motion_step_supported === "function");
            check(wasm.iga_motion_step_supported(dt, delta, supports.length));
        } else {
            check(wasm.iga_motion_step(dt, delta));
        }
        return state();
    }
    return {
        state, knots: Array.from(knots), spans: n-degree,
        // Replace the entire span material and integration settings before the first step.
        setSpan(index, material) {
            location(index, 0);
            check(typeof wasm.iga_motion_span === "function");
            const input = igaMaterial(material);
            installCosseratSection(wasm, input.section);
            writeVectors(wasm, wasm.mesh_values, input.law, input.properties);
            check(wasm.iga_motion_span(index, input.integrationPoints ?? 0, input.flags, input.kind));
        },
        frame(index, eta) {
            location(index, eta);
            check(typeof wasm.iga_motion_frame === "function");
            const data = geometryResult(wasm, wasm.iga_motion_frame(index,eta));
            check(data.length === 7);
            return {position:Array.from(data.subarray(0,3)), rotation:Array.from(data.subarray(3))};
        },
        // Full control order, including zeros outside the loaded span.
        pointLoad(index, eta, load) { return project(index,eta,load,0); },
        distributedLoad(index, density) { return project(index,0,density,1); },
        // Committed material states only, in the same format as beam.checkpoint().
        spanHistory(index) {
            check(Number.isInteger(index) && index >= 0 && index < n-degree);
            return geometryResult(wasm, wasm.iga_motion_history(index));
        },
        step(dt, gravity = [0,0,-9.81], loads = []) {
            return advance(dt, [], gravity, loads);
        },
        // Each command specifies one clamp's world velocity and local
        // spin for this step. Unlisted clamps brake at the current pose.
        stepWithSupports(dt, supports, gravity = [0,0,-9.81], loads = []) {
            return advance(dt, supports, gravity, loads);
        },
        supportPower(node) {
            check(Number.isInteger(node) && node >= 0 && node < n);
            check(typeof wasm.iga_motion_support_power === "function");
            const power = wasm.iga_motion_support_power(node);
            check(Number.isFinite(power));
            return power;
        },
    };
}

// Inertial forces and analytic 6x6 tangents per unit length, in material axes.
// support() instead takes a moving world frame and returns the root wrench for
// one straight, undeformed beam extending along the frame's positive X axis.
export async function createBeamInertia(source, properties) {
    check(Object.prototype.toString.call(properties) === "[object Object]");
    const mass = beamSectionMass(properties);
    const wasm = await instantiate(source);
    const zero = [0,0,0];
    function section(angularVelocity, angularAcceleration, acceleration) {
        writeVectors(wasm, wasm.mesh_values, mass, vector(angularVelocity), vector(angularAcceleration), vector(acceleration));
        const data = geometryResult(wasm, wasm.beam_section_inertia());
        return beamInertiaResponse(data);
    }
    section(zero, zero, zero);
    return {
        section,
        support(length, root, gravity = zero) {
            check(Number.isFinite(length) && length > 0 && Object.prototype.toString.call(root) === "[object Object]");
            const { position = zero, orientation = [1,0,0,0], velocity = zero, angularVelocity = zero,
                acceleration = zero, angularAcceleration = zero, ...unknown } = root;
            check(!Object.keys(unknown).length && orientation?.length === 4);
            writeVectors(wasm, wasm.mesh_values, mass, vector(position), orientation, vector(velocity),
                vector(angularVelocity), vector(acceleration), vector(angularAcceleration));
            const data = geometryResult(wasm, wasm.beam_lumped_support(length, ...vector(gravity)));
            return { ...beamWrench(data,0), power: data[6], kineticEnergy: data[7], potentialEnergy: data[8] };
        }
    };
}

// beamMass: "lumped" uses the Chrono Euler nodal model and accepts the same
// section as solveFrameSections. Per-beam massCenter: [My,Mz] uses reference
// y,z axes. All inertia inputs are about the COM. Supply transverseInertiaPerLength:
// [Jyy,Jzz,Jyz] for Rayleigh rotary inertia or omit for the Euler regularizer.
export async function createDynamics(source, { modes = 0, ...definition }) {
    const wasm = await instantiate(source);
    const { dofs, loads } = buildDynamics(wasm, definition, modes);
    const api = dynamicsApi(wasm, dofs, modes, loads);
    if (definition.beamMass === "lumped") {
        const count = definition.nodes.length;
        api.reactions = () => {
            check(wasm.motion_lumped_reactions());
            return frameReactions(wasm, count);
        };
    }
    if (definition.tetrahedra) {
        const count = definition.tetrahedra.length;
        api.stress = (element, displacement, bary = [0.25, 0.25, 0.25, 0.25]) => {
            check(displacement?.length === dofs && bary?.length === 4 && Array.from(bary).every(Number.isFinite));
            motionInput(wasm, displacement);
            return geometryResult(wasm, wasm.motion_stress(index(element, count), ...bary));
        };
    }
    return api;
}

function buildDynamics(wasm, { nodes, beams, tetrahedra, beamMass }, modes) {
    check(Array.isArray(nodes) && (Array.isArray(beams) !== Array.isArray(tetrahedra)));
    const solid = Array.isArray(tetrahedra);
    const stride = solid ? 3 : 6;
    const dofs = stride * nodes.filter(node => !node.fixed).length;
    check(dofs > 0 && dofs <= 256 && Number.isInteger(modes) && modes >= 0 && modes <= dofs);
    const lumped = beamMass === "lumped";
    check(beamMass === undefined || (!solid && (lumped || beamMass === "consistent")));
    buildFrame(wasm, nodes, solid ? [] : beams, lumped);
    if (solid) {
        const width = tetrahedra[0]?.ids?.length;
        check(width === 4 || width === 10);
        for (const { ids, young, poisson, density } of tetrahedra) {
            check([young, poisson, density].every(Number.isFinite));
            check(ids?.length === width);
            if (width === 10) {
                motionInput(wasm, Array.from(ids, i => index(i, nodes.length)));
                check(wasm.motion_tetra10(young, poisson, density));
            } else {
                wasm.motion_tetra(...corners(ids, nodes.length), young, poisson, density);
            }
        }
    } else if (lumped) {
        check(beams.length > 0 && typeof wasm.motion_assemble_lumped === "function");
        motionInput(wasm, beams.flatMap(beamSectionMass));
    } else {
        check(beams.length > 0 && beams.every(b =>
            b.massCenter === undefined && b.transverseInertiaPerLength === undefined));
        motionInput(wasm, beams.map(b => b.massPerLength), beams.map(b => b.polarInertiaPerLength));
    }
    check((lumped ? wasm.motion_assemble_lumped(modes) : wasm.motion_assemble(solid, modes)) === dofs);
    const loads = [];
    for (const { fixed, force = [0, 0, 0], torque = [0, 0, 0] } of nodes) {
        if (solid) check(vector(torque).every(x => x === 0));
        if (!fixed) loads.push(...force, ...(solid ? [] : torque));
    }
    return { dofs, loads };
}

export async function createAssembly(source, { parts, modes = 0 }) {
    check(Array.isArray(parts) && parts.length > 0);
    check(Number.isInteger(modes) && modes >= 0 && modes <= 256);
    const wasm = await instantiate(source);
    const sizes = [], loads = [];
    for (const { boundary, connect, retain = 0, ...definition } of parts) {
        const part = buildDynamics(wasm, definition, 0);
        check(boundary?.length > 0 && boundary.length === connect?.length);
        check(Number.isInteger(retain) && retain >= 0 && retain <= part.dofs - boundary.length);
        motionInput(wasm, boundary, connect);
        check(wasm.component_add(retain));
        sizes.push(part.dofs);
        loads.push(part.loads);
    }
    const dofs = wasm.component_join(modes);
    check(dofs > 0);
    // Copy mode data before projecting the default forces into the shared buffer.
    const values = modes ? geometryResult(wasm, (dofs + 1) * modes) : [];
    function projectLoad(vectors) {
        check(vectors?.length === sizes.length && sizes.every((n, i) => vectors[i]?.length === n));
        motionInput(wasm, ...vectors);
        return geometryResult(wasm, wasm.component_transform(false));
    }
    return {
        ...dynamicsApi(wasm, dofs, modes, projectLoad(loads), values),
        projectLoad,
        expand(coordinates) {
            check(coordinates?.length === dofs);
            motionInput(wasm, coordinates);
            const data = geometryResult(wasm, wasm.component_transform(true));
            let offset = 0;
            return sizes.map(n => {
                const part = data.subarray(offset, offset + n);
                offset += n;
                return part;
            });
        },
    };
}

function dynamicsApi(wasm, dofs, modes, loads, values = modes ? geometryResult(wasm, (dofs + 1) * modes) : []) {
    const zero = new Float64Array(dofs);
    return {
        dofs,
        modes: Array.from({ length: modes }, (_, i) => {
            const start = i * (dofs + 1);
            return { frequency: values[start], shape: values.slice(start + 1, start + 1 + dofs) };
        }),
        harmonic(frequency, { load = loads, alpha = 0, beta = 0 } = {}) {
            check([frequency, alpha, beta].every(Number.isFinite) && load?.length === dofs);
            motionInput(wasm, load);
            const data = geometryResult(wasm, wasm.motion_harmonic(frequency, alpha, beta));
            return { real: data.subarray(0, dofs), imaginary: data.subarray(dofs) };
        },
        initialize({ dt, alpha = 0, beta = 0, hhtAlpha = 0, newmark, retain = 0,
            displacement = zero, velocity = zero, load = loads }) {
            check([dt, alpha, beta].every(Number.isFinite) && Number.isInteger(retain) && retain >= 0 && retain <= modes);
            check(Number.isFinite(hhtAlpha) && hhtAlpha >= -1 / 3 && hhtAlpha <= 0);
            check([displacement, velocity, load].every(v => v?.length === dofs));
            motionInput(wasm, displacement, velocity, load);
            if (newmark !== undefined) {
                // Outer alpha/beta are Rayleigh damping, independent of these integration weights.
                check(hhtAlpha === 0 && isArchiveRecord(newmark));
                const { gamma = 0.6, beta: weight = 0.3, ...unknown } = newmark;
                check(!Object.keys(unknown).length && Number.isFinite(gamma) && Number.isFinite(weight));
                check(wasm.motion_start_newmark(dt, alpha, beta, retain, gamma, weight));
            } else {
                check(hhtAlpha === 0 ? wasm.motion_start(dt, alpha, beta, retain)
                    : wasm.motion_start_hht(dt, alpha, beta, retain, hhtAlpha));
            }
        },
        step(load = loads) {
            check(load?.length === dofs);
            motionInput(wasm, load);
            check(wasm.motion_step());
        },
        state() {
            const data = geometryResult(wasm, wasm.motion_state());
            const part = i => data.subarray(1 + i * dofs, 1 + (i + 1) * dofs);
            return { time: data[0], displacement: part(0), velocity: part(1), acceleration: part(2) };
        },
    };
}

// Coupled estimates include marker kinematics. Both two-stage methods
// advance the fluid and its solid together using one clock.
function coupledFluidApi(wasm, options, family) {
    const stepName = method => {
        check(method === "midpoint" || method === "symplectic");
        return method === "symplectic" ? family + "_step_symplectic" : family + "_step";
    };
    return {
        ...fluidApi(wasm, options, family),
        fluidTimeStepLimits() { return fluidLimits(wasm, wasm[family + "_fluid_time_step_limits"]); },
        step(dt, method = "midpoint") {
            check(Number.isFinite(dt) && wasm[stepName(method)]?.(dt));
        },
        stepAdaptive(maxDt, method = "midpoint") {
            return adaptiveFluidStep(wasm[stepName(method) + "_adaptive"], maxDt);
        },
    };
}

export async function createCoupledSystem(source, options) {
    const wasm = await instantiate(source);
    const rigid = rigidApi(wasm, options.gravity);
    const fluid = coupledFluidApi(wasm, options, "coupled");
    let bodies = 0;
    const { reset, step, time, ...operations } = rigid;
    return {
        ...operations,
        addBody(options) {
            const id = rigid.addBody(options);
            bodies++;
            return id;
        },
        ...fluid,
        get time() { return rigid.time; },
        attachMarker(i, point) { check(wasm.attach_marker(index(i, bodies), ...vector(point))); },
        attachShape(i, { shape, size, radius, spacing, layers = 1, faces = [2, 2, -1],
                         exterior = false, polar = true }) {
            check(Number.isInteger(layers) && layers > 0 && layers <= 0xffffffff);
            check(typeof exterior === "boolean" && typeof polar === "boolean" && Number.isFinite(spacing));
            const faceCodes = vector(faces);
            check(faceCodes.every(f => Number.isInteger(f) && f >= -1 && f <= 2));
            const dimensions = shape === "sphere" ? [radius, 0, 0] :
                shape === "plate" ? [size?.[0], size?.[1], 0] : size;
            const added = wasm.attach_shape(index(i, bodies),
                ["plate", "container", "box", "sphere"].indexOf(shape), ...vector(dimensions),
                spacing, layers, exterior, polar, ...faceCodes);
            check(added > 0);
            return added;
        },
        fluidLoad(i) {
            const data = sample(wasm.fluid_load, 6, index(i, bodies));
            return { force: data.slice(0, 3), torque: data.slice(3) };
        },
    };
}

export async function createShell(source, gravity = [0, 0, 0]) {
    return shellApi(await instantiate(source), gravity);
}

function shellSurface(options, second = false) {
    check(Object.prototype.toString.call(options) === "[object Object]");
    const { sweepRadius, friction = 0.6, restitution = 0.4, smc = {}, coefficients = {},
        elasticity = {}, ...unknown } = options;
    check(Object.keys(unknown).length === 0 && smc !== null);
    if (second) check(!("smc" in options));
    check([sweepRadius, friction, restitution].every(Number.isFinite) &&
        sweepRadius > 0 && friction >= 0 && restitution >= 0 && restitution <= 1);
    check(Object.prototype.toString.call(elasticity) === "[object Object]");
    const { young = 2e5, poisson = 0.3, ...extra } = elasticity;
    check(Object.keys(extra).length === 0 && Number.isFinite(young) && Number.isFinite(poisson));
    return {
        surface: [sweepRadius, friction, restitution, ...smcCoefficients(coefficients), young, poisson],
        law: second ? null : smcParameters(smc),
    };
}

function evaluateShellContacts(operation, dt, options) {
    check(typeof operation === "function" && Number.isFinite(dt) && dt > 0);
    const { surface: [radius, friction, restitution, ...properties], law } = shellSurface(options);
    const count = operation(dt, radius, friction, restitution, ...law, ...properties);
    check(count >= 0);
    return count;
}

function shellContactRecords(wasm, count, grouped = false) {
    if (!count) return [];
    const stride = grouped ? 13 : 11;
    const width = wasm.shell_contact_geometry_width?.() ?? 0;
    check(width === 0 || width === 5);
    const data = geometryResult(wasm, count * (stride + width));
    return Array.from({ length: count }, (_, i) => {
        const j = i * stride + (grouped ? 2 : 0);
        const k = count * stride + i * width;
        return {
            ...(grouped ? { meshes: [data[j - 2], data[j - 1]] } : {}),
            ...(width ? {
                normal: Array.from(data.subarray(k, k + 3)),
                depth: data[k + 3],
                effectiveRadius: data[k + 4],
            } : {}),
            faces: [data[j], data[j + 1]],
            pointA: Array.from(data.subarray(j + 2, j + 5)),
            pointB: Array.from(data.subarray(j + 5, j + 8)),
            force: Array.from(data.subarray(j + 8, j + 11)),
        };
    });
}

// Select a mesh only for the synchronous Wasm call, after converting
// JavaScript inputs. All shells in an instance share the output buffer.
function shellSlot(wasm, swap) {
    const slot = Object.create(wasm);
    for (const [name, operation] of Object.entries(wasm)) {
        if (!name.startsWith("shell_") || typeof operation !== "function") continue;
        Object.defineProperty(slot, name, { value: (...args) => {
            swap();
            try { return operation(...args); }
            finally { swap(); }
        } });
    }
    return slot;
}

export async function createShellSphereSystem(source, gravity = [0, 0, 0]) {
    const wasm = await instantiate(source);
    const world = rigidApi(wasm, gravity, { standalone: true });
    const shell = shellApi(wasm, gravity);
    return { world, shell, ...shellRigidApi(wasm) };
}

export async function createShellRigidMeshSystem(source, gravity = [0, 0, 0]) {
    const wasm = await instantiate(source);
    check(typeof wasm.shell_rigid_meshes === "function");
    const world = rigidApi(wasm, gravity, { standalone: true });
    const shell = shellApi(wasm, gravity);
    return { world, shell, ...shellRigidApi(wasm, "shell_rigid_meshes") };
}

function shellRigidApi(wasm, name = "shell_spheres") {
    const operation = wasm[name];
    const rigidMeshes = name === "shell_rigid_meshes";
    const stride = rigidMeshes ? 17 : 16;
    function evaluate(report, dt, options, selfContact = false) {
        check(typeof operation === "function" && Number.isFinite(dt) && dt > 0);
        const { surface, law } = shellSurface(options);
        writeVectors(wasm, wasm.mesh_values, surface);
        check(typeof selfContact === "boolean");
        // Older modules ignore extra arguments. Reject unsupported self-contact.
        check(!selfContact || operation.length === law.length + 3);
        const count = operation(report, dt, ...law, selfContact);
        check(count >= 0);
        return count;
    }
    return {
        contacts(dt, options) {
            const count = evaluate(true, dt, options);
            if (!count) return [];
            const data = geometryResult(wasm, stride * count);
            const xyz = i => Array.from(data.subarray(i, i + 3));
            return Array.from({ length: count }, (_, i) => {
                const k = stride * i + (rigidMeshes ? 1 : 0);
                return {
                    ...(rigidMeshes
                        ? { body: data[k - 1], faces: [data[k], data[k + 1]] }
                        : { face: data[k], body: data[k + 1] }),
                    pointA: xyz(k + 2), pointB: xyz(k + 5), normal: xyz(k + 8),
                    depth: data[k + 11], effectiveRadius: data[k + 12], force: xyz(k + 13),
                };
            });
        },
        step(dt, options, selfContact) { return evaluate(false, dt, options, selfContact); },
    };
}

export async function createShellGroup(source, count, gravities) {
    return shellGroupApi(await instantiate(source), count, gravities);
}

export async function createShellSphereGroup(source, count, gravity = [0, 0, 0]) {
    const wasm = await instantiate(source);
    check(typeof wasm.shell_group_step_with_spheres === "function" && typeof wasm.shell_spheres === "function");
    const world = rigidApi(wasm, gravity, { standalone: true });
    return shellGroupApi(wasm, count, gravity, world);
}

export async function createShellRigidGroup(source, count, gravity = [0, 0, 0]) {
    const wasm = await instantiate(source);
    check(typeof wasm.shell_group_step_with_rigid_bodies === "function" &&
        typeof wasm.shell_spheres === "function" && typeof wasm.shell_rigid_meshes === "function");
    const world = rigidApi(wasm, gravity, { standalone: true });
    return shellGroupApi(wasm, count, gravity, world, true);
}

function shellGroupApi(wasm, count, gravity, world, rigidMeshes = false) {
    check(Number.isSafeInteger(count) && count > 0 && count <= 256 && wasm.shell_group_init?.(count));
    const advance = rigidMeshes ? wasm.shell_group_step_with_rigid_bodies
        : world ? wasm.shell_group_step_with_spheres : wasm.shell_group_step;
    const gravities = world ? Array(count).fill(gravity) : gravity;
    if (gravities !== undefined) check(Array.isArray(gravities) && gravities.length === count);
    const slots = Array.from({ length: count }, (_, i) => shellSlot(wasm, () => check(wasm.shell_group_swap(i))));
    const shells = slots.map((slot, i) => shellApi(slot, gravities === undefined ? [0, 0, 0] : gravities[i]));
    function evaluate(operation, dt, options, selfContact) {
        check(typeof operation === "function");
        check(Number.isFinite(dt) && dt > 0 && Array.isArray(options) && options.length === count);
        check(Array.isArray(selfContact) && selfContact.length === count);
        const records = new Float64Array(count * 12);
        let law;
        for (let i = 0; i < count; i++) {
            const flag = selfContact[i];
            check(typeof flag === "boolean");
            const settings = shellSurface(options[i], i !== 0);
            if (i === 0) law = settings.law;
            records.set(settings.surface, 12 * i);
            records[12 * i + 11] = Number(flag);
        }
        writeVectors(wasm, wasm.mesh_values, records);
        const hits = operation(dt, ...law);
        check(hits >= 0);
        return hits;
    }
    return {
        shells: Object.freeze(shells),
        ...(world && {
            world,
            sphereContacts(i, dt, options) {
                return shellRigidApi(slots[index(i, count)]).contacts(dt, options);
            },
        }),
        ...(rigidMeshes && {
            rigidMeshContacts(i, dt, options) {
                return shellRigidApi(slots[index(i, count)], "shell_rigid_meshes").contacts(dt, options);
            },
            capsuleContacts(i, dt, options) {
                return shellRigidApi(slots[index(i, count)], "shell_capsules").contacts(dt, options);
            },
            boxContacts(i, dt, options) {
                return shellRigidApi(slots[index(i, count)], "shell_boxes").contacts(dt, options);
            },
            cylinderContacts(i, dt, options) {
                return shellRigidApi(slots[index(i, count)], "shell_cylinders").contacts(dt, options);
            },
        }),
        contacts(dt, options, selfContact) {
            const report = wasm.shell_group_evaluate?.bind(null, true);
            return shellContactRecords(wasm, evaluate(report, dt, options, selfContact), true);
        },
        step(dt, options, selfContact) {
            return evaluate(advance, dt, options, selfContact);
        },
    };
}

export async function createShellPair(source, gravityA = [0, 0, 0], gravityB = [0, 0, 0]) {
    const wasm = await instantiate(source);
    check(typeof wasm.shell_swap === "function" && typeof wasm.shell_evaluate_contacts === "function");
    const second = shellSlot(wasm, wasm.shell_swap);
    const evaluate = (report, dt, options, other) => {
        if (typeof other === "number") {
            check(Number.isFinite(other) && other > 0);
            const operation = wasm.shell_evaluate_contacts.bind(null, true, other, report);
            return evaluateShellContacts(operation, dt, options);
        }
        check(typeof wasm.shell_pair_materials === "function" && Number.isFinite(dt) && dt > 0);
        const { surface, law } = shellSurface(options);
        const partner = shellSurface(other, true);
        writeVectors(wasm, wasm.mesh_values, surface, partner.surface);
        const count = wasm.shell_pair_materials(report, dt, ...law);
        check(count >= 0);
        return count;
    };
    return {
        a: shellApi(wasm, gravityA),
        b: shellApi(second, gravityB),
        contacts(dt, options, other) {
            return shellContactRecords(wasm, evaluate(true, dt, options, other));
        },
        step(dt, options, other) {
            return evaluate(false, dt, options, other);
        },
        stepCombined(dt, options, other, selfContact) {
            check(typeof wasm.shell_step_combined === "function" && Number.isFinite(dt) && dt > 0);
            check(Array.isArray(selfContact) && selfContact.length === 2);
            const [selfA, selfB] = selfContact;
            check(typeof selfA === "boolean" && typeof selfB === "boolean");
            const { surface, law } = shellSurface(options);
            const partner = typeof other === "number" ? [other, ...surface.slice(1)] : shellSurface(other, true).surface;
            writeVectors(wasm, wasm.mesh_values, surface, partner);
            const count = wasm.shell_step_combined(selfA, selfB, dt, ...law);
            check(count >= 0);
            return count;
        },
    };
}

function shellApi(wasm, gravity, coupled = false) {
    check(wasm.shell_init(...vector(gravity)));
    let nodes = 0, triangles = 0;
    const shell = {
        get time() { return wasm.shell_time(); },
        addNode(position, fixed = false) {
            check(typeof fixed === "boolean");
            check(wasm.shell_node(...vector(position), fixed) === nodes);
            return nodes++;
        },
        addTriangle(ids, material) {
            check(ids?.length === 3);
            const vertices = Array.from(ids, i => index(i, nodes));
            const plies = Array.isArray(material) ? material : [material];
            check(plies.length > 0);
            for (const [i, ply] of plies.entries()) {
                const { density, thickness, angle = 0, young, poisson, ex, ey, gxy } = ply;
                const ortho = young === undefined;
                const properties = ortho ? [ex, ey, poisson, gxy] : [young, 0, poisson, 0];
                check([density, thickness, angle, ...properties].every(Number.isFinite));
                check(wasm.shell_ply(i === 0, density, thickness, angle, ortho, ...properties));
            }
            check(wasm.shell_triangle(...vertices) === triangles);
            return triangles++;
        },
        setLoad(i, load) { check(wasm.shell_load(index(i, nodes), ...vector(load))); },
        node(i) {
            const data = sample(wasm.shell_read_node, 7, index(i, nodes));
            return { position: data.slice(0, 3), velocity: data.slice(3, 6), mass: data[6] };
        },
        triangle(i) {
            const d = sample(wasm.shell_read_triangle, 16, index(i, triangles));
            return { area: d[0], normal: d.slice(1, 4), strain: d.slice(4, 7), curvature: d.slice(7, 10),
                     force: d.slice(10, 13), moment: d.slice(13) };
        },
        contactVelocity(face, point) {
            check(wasm.shell_contact_velocity?.(index(face, triangles), ...vector(point)) === 3);
            return Array.from(geometryResult(wasm, 3));
        },
        step(dt) { check(Number.isFinite(dt) && wasm.shell_step(dt)); },
    };
    // A coupled shell must advance through the fluid integrator.
    if (!coupled) {
        shell.setCollisionFilter = (family = 0, mask = 0xffff) => {
            check(Number.isInteger(family) && family >= 0 && family < 16);
            check(Number.isInteger(mask) && mask >= 0 && mask <= 0xffff);
            check(wasm.shell_set_collision_filter?.(family, mask));
        };
        shell.collisionFilter = () => {
            check(typeof wasm.shell_collision_filter === "function");
            const bits = wasm.shell_collision_filter();
            return { family: bits >>> 16, mask: bits & 0xffff };
        };
        shell.setBendingModel = model => {
            check(model === "exact" || model === "chrono");
            check(wasm.shell_set_bending_model?.(model === "chrono" ? 1 : 0));
        };
        shell.setScalarContacts = enabled => {
            check(typeof enabled === "boolean" && typeof wasm.shell_set_scalar_contacts === "function");
            wasm.shell_set_scalar_contacts(enabled);
        };
        shell.setVelocity = (i, v) => {
            check(wasm.shell_set_velocity?.(index(i, nodes), ...vector(v)));
        };
        shell.stepWithSelfContact = (dt, options) => evaluateShellContacts(wasm.shell_step_with_self_contact, dt, options);
        shell.selfContacts = (dt, options) => {
            const count = evaluateShellContacts(wasm.shell_evaluate_self_contact?.bind(null, true), dt, options);
            return shellContactRecords(wasm, count);
        };
        shell.stepWithContacts = (dt, contacts) => {
            check(typeof wasm.shell_step_with_contacts === "function" && Number.isFinite(dt) && dt > 0);
            check(Array.isArray(contacts) && contacts.length <= 65536);
            const data = new Float64Array(contacts.length * 7);
            for (let i = 0; i < contacts.length; i++) {
                const contact = contacts[i];
                check(contact && typeof contact === "object" && !Array.isArray(contact));
                data[7 * i] = index(contact.face, triangles);
                data.set(vector(contact.point), 7 * i + 1);
                data.set(vector(contact.force), 7 * i + 4);
            }
            writeVectors(wasm, wasm.mesh_values, data);
            check(wasm.shell_step_with_contacts(dt));
        };
    }
    return shell;
}

export async function createFlexibleSystem(source, options) {
    const wasm = await instantiate(source);
    const shell = shellApi(wasm, options.gravity ?? [0, 0, 0], true);
    const fluid = coupledFluidApi(wasm, options, "flex");
    let markers = 0;
    return {
        ...shell,
        get time() { return shell.time; },
        ...fluid,
        attachMarker(triangle, weights) {
            check(wasm.flex_attach(index(triangle, 0x100000000), ...vector(weights)) === markers);
            return markers++;
        },
        fluidLoad(node) { return sample(wasm.flex_load, 3, index(node, 0x100000000), 0); },
        markerForce(i) { return sample(wasm.flex_load, 3, index(i, markers), 1); },
    };
}

export const palettes = Object.freeze(["Black body", "Blue", "Brown", "Copper", "Fast", "Inferno",
    "Jet", "Kindlmann", "Plasma", "Red-blue", "Regolith", "Viridis"]);

export async function createColormap(source) {
    const wasm = await instantiate(source);
    return (name, fraction) => {
        check(Number.isFinite(fraction));
        return wasm.colormap(index(palettes.indexOf(name), palettes.length), fraction);
    };
}

export async function createPid(source, kp = 1, ki = 0, kd = 0) {
    const wasm = await instantiate(source);
    const setGains = (p, i, d) => check([p, i, d].every(Number.isFinite) && wasm.pid_gains(p, i, d));
    setGains(kp, ki, kd);
    return {
        setGains,
        reset: () => wasm.pid_reset(),
        checkpoint: () => saveCheckpoint(wasm, 1),
        restore(bytes) { loadCheckpoint(wasm, 1, bytes); },
        update(error, time) {
            check([error, time].every(Number.isFinite));
            const value = wasm.pid_update(error, time);
            check(Number.isFinite(value));
            return value;
        },
        updateLimited(error, time, lower = -1, upper = 1) {
            check(wasm.pid_update_limited && [error, time, lower, upper].every(Number.isFinite));
            const clipped = wasm.pid_update_limited(error, time, lower, upper);
            check(Number.isFinite(clipped));
            return clipped;
        },
        output: () => sample(wasm.pid_term, 3).reduce((sum, value) => sum + value, 0),
        terms: () => sample(wasm.pid_term, 3),
    };
}

// ChPowertrainAssembly exchanges the previous motor speed and torque on each update.
export async function createPowertrain(source, engineJSON, transmissionJSON) {
    const wasm = await geometryInput(source, engineJSON);
    check(wasm.power_engine());
    writeText(wasm, transmissionJSON);
    check(wasm.power_transmission());
    return {
        reset() {
            check(wasm.power_reset());
        },
        synchronize(shaftSpeed, throttle, mode = "forward") {
            const code = ["reverse", "neutral", "forward"].indexOf(mode) - 1;
            check(code >= -1 && Number.isFinite(shaftSpeed) && Number.isFinite(throttle));
            check(throttle >= 0 && throttle <= 1);
            check(wasm.power_sync(shaftSpeed, throttle, code));
            const [gear, ratio, motorSpeed, motorTorque, shaftTorque] = sample(wasm.power_read, 5);
            return { gear, ratio, motorSpeed, motorTorque, shaftTorque };
        },
    };
}

export async function createShaftSystem(source) {
    return shaftApi(await instantiate(source));
}

function shaftApi(wasm, coupled) {
    const counts = coupled ?? { shafts: 0, links: 0 };
    function endpoints(a, b) {
        index(a, counts.shafts);
        index(b, counts.shafts);
        check(a !== b);
    }
    function threeShafts(a, b, c) {
        endpoints(a, b);
        index(c, counts.shafts);
        check(c !== a && c !== b);
    }
    function planetaryWeights(ratios) {
        const weights = Number.isFinite(ratios) ? [1 - ratios, ratios, -1] : vector(ratios);
        check(weights.filter(x => x !== 0).length >= 2);
        return weights;
    }
    function toothMode(id, mode, x = 0, y = 0) {
        check(Number.isFinite(x) && Number.isFinite(y) && wasm.phased_gear_mode(index(id, counts.links), mode, x, y));
    }
    function writeMaps(first, second, valid) {
        check(Array.isArray(first) && first.length > 0 && Array.isArray(second));
        const put = doubleWriter(wasm, 2 * (first.length + second.length));
        for (const map of [first, second]) {
            let previous = -Infinity;
            for (const pair of map) {
                check(pair?.length === 2);
                const x = pair[0], value = pair[1];
                check(Number.isFinite(x) && x > previous && Number.isFinite(value));
                if (valid) check(valid(map, x, value));
                put(x);
                put(value);
                previous = x;
            }
        }
    }
    function setCurve(id, kind, curve) {
        index(id, 2 ** 31);
        check(Array.isArray(curve));
        if (kind === 1 && curve.length === 0) doubleWriter(wasm, 0);
        else writeMaps(curve, []);
        check(wasm.shaft_curve_set(id, kind, curve.length));
    }
    function readCurves(id, converter) {
        const data = geometryResult(wasm, wasm.shaft_curves(index(id, 2 ** 31), converter));
        const count = converter ? 3 : 2;
        const shafts = Array.from(data.subarray(0, count));
        const start = count + 1, split = start + 2 * data[count];
        function pairs(from, end) {
            const result = [];
            for (let i = from; i < end; i += 2) result.push([data[i], data[i + 1]]);
            return result;
        }
        const first = pairs(start, split), second = pairs(split, data.length);
        return converter ? { shafts, capacity: first, torqueRatio: second } :
            { shafts, torque: first, losses: second };
    }
    const validThrottle = value => Number.isFinite(value) && value >= 0 && value <= 1;
    const motorModes = ["speed", "position", "torque"];
    function driveLaw(law) {
        if (Number.isFinite(law)) return [0, law, 0, 0, 0];
        check(law?.kind === "ramp" || law?.kind === "sine");
        const values = law.kind === "ramp" ? [1, law.intercept, law.slope, 0, 0] :
            [2, law.amplitude, law.frequency, law.phase === undefined ? 0 : law.phase, law.shift === undefined ? 0 : law.shift];
        check(values.every(Number.isFinite));
        return values;
    }
    function shaftMotion(id) {
        const size = wasm.shaft_motion(index(id, counts.shafts));
        check(size === 14);
        const [inertia, angle, speed, torque, fixed, acceleration, limitSpeed, maxSpeed, sleepingAllowed, sleeping,
            sleepTime, sleepMinSpeed, sleepStart, tracked] = geometryResult(wasm, size);
        return {
            inertia, angle, speed, torque, fixed: !!fixed, acceleration: tracked ? acceleration : null,
            limitSpeed: !!limitSpeed, maxSpeed, sleepingAllowed: !!sleepingAllowed, sleeping: !!sleeping,
            sleepTime, sleepMinSpeed, sleepStart, active: !(fixed || sleeping),
        };
    }
    return {
        ...(coupled ? {} : {
            checkpoint: () => saveCheckpoint(wasm, 3),
            restore(bytes) {
                counts.shafts = loadCheckpoint(wasm, 3, bytes);
                counts.links = wasm.shaft_link_count();
            },
            step(dt) { check(Number.isFinite(dt) && wasm.shaft_step(dt)); },
            // ChSystemNSC linearized Euler. The final sweep is applied even at the iteration cap.
            // Blocks use active shaft order. Keep link order stable when reusing warm reactions.
            stepSweep(dt, { solver = "psor", maxIterations = 50, tolerance = 0, warmStart = false,
                omega = solver === "psor" ? 1 : 0.2, sharpness = 1 } = {}) {
                check(["psor", "pjacobi"].includes(solver) && typeof warmStart === "boolean");
                check([dt, tolerance, omega, sharpness].every(Number.isFinite));
                check(Number.isInteger(maxIterations) && maxIterations > 0 && maxIterations <= 100000);
                const data = geometryResult(wasm, wasm.shaft_step_sweep(dt, solver === "psor",
                    maxIterations, tolerance, omega, sharpness, warmStart));
                const [iterations, maxViolation, maxDelta, converged] = data;
                const variables = [];
                for (let i = 4; i < data.length; i += 6) {
                    const [shaft, inertia, angle, speed, rhs, solvedSpeed] = data.subarray(i, i + 6);
                    variables.push({ shaft, offset: variables.length, inertia, angle, speed, rhs, solvedSpeed,
                        increment(delta) {
                            check(Number.isFinite(delta) && Number.isFinite(angle + delta));
                            return angle + delta;
                        },
                    });
                }
                return { iterations, maxViolation, maxDelta, converged: !!converged, variables };
            },
        }),
        addShaft({ inertia = 1, angle = 0, speed = 0, torque = 0, fixed = false } = {}) {
            check([inertia, angle, speed, torque].every(Number.isFinite) && inertia > 0 && typeof fixed === "boolean");
            wasm.shaft_add(inertia, angle, speed, torque, fixed);
            return counts.shafts++;
        },
        // Targets are A minus B in rad/s or unwrapped radians at step end,
        // or signed torque in N·m on A with the opposite torque on B.
        addMotor(a, b, mode, target, maxTorque = Infinity) {
            endpoints(a, b);
            const code = motorModes.indexOf(mode);
            check(code >= 0 && Number.isFinite(target));
            check(maxTorque === Infinity || (Number.isFinite(maxTorque) && maxTorque >= 0));
            check(wasm.shaft_motor_add(a, b, code, target, maxTorque) === counts.links);
            return counts.links++;
        },
        setMotorTarget(id, value) {
            check(Number.isFinite(value) && wasm.shaft_motor_target(index(id, counts.links), value));
        },
        motorState(id) {
            const [code, target] = sample(wasm.shaft_motor_read, 2, index(id, counts.links));
            // An unlimited motor returns +Infinity for its third field.
            const maxTorque = wasm.shaft_motor_read(id, 2);
            check(maxTorque >= 0);
            return { mode: motorModes[index(code, motorModes.length)], target, maxTorque };
        },
        // ChShaftsMotor commands use elapsed seconds from attachment. Frequency
        // is in Hz, phase and offset in radians. Replacing a law keeps time.
        addDrivenMotor(a, b, mode, law = mode === "position" ? { kind: "ramp", intercept: 0, slope: 1 } : 0) {
            endpoints(a, b);
            const code = motorModes.indexOf(mode);
            check(code >= 0 && wasm.shaft_drive_add(a, b, code, ...driveLaw(law)) === counts.links);
            return counts.links++;
        },
        setMotorFunction(id, law) {
            check(wasm.shaft_drive_function(index(id, counts.links), ...driveLaw(law)));
        },
        setMotorOffset(id, offset) {
            check(Number.isFinite(offset) && wasm.shaft_drive_offset(index(id, counts.links), offset));
        },
        setMotorAvoidDrift(id, enabled) {
            check(typeof enabled === "boolean" && wasm.shaft_drive_drift(index(id, counts.links), enabled));
        },
        // Speed motors integrate a separate unit-mass reference. Preview
        // the current phase (rad), its rate (rad/s) and the next Euler solve.
        motorReference(id, dt) {
            check(Number.isFinite(dt) && dt > 0);
            const [phase, rate, command, mass, increment, nextPhase, nextRate, correction, target] =
                geometryResult(wasm, wasm.shaft_drive_reference(index(id, counts.links), dt));
            return { phase, rate, command, mass, increment, nextPhase, nextRate, correction, target };
        },
        // Keep the command clock, last reactions and actual shaft motion.
        setMotorReference(id, phase, rate) {
            check(Number.isFinite(phase) && Number.isFinite(rate) &&
                wasm.shaft_drive_reference_set(index(id, counts.links), phase, rate));
        },
        drivenMotorState(id) {
            const size = wasm.shaft_drive_state(index(id, counts.links));
            check(size === 24);
            const [a, b, mode, kind, x, y, z, w, time, offset, integrated, avoid, value, derivative, angle, speed,
                tracked, acceleration, turns, wrapped, load, reactionA, reactionB, violation] = geometryResult(wasm, size);
            const law = kind === 0 ? x : kind === 1 ? { kind: "ramp", intercept: x, slope: y } :
                { kind: "sine", amplitude: x, frequency: y, phase: z, shift: w };
            return {
                shafts: [a, b], mode: motorModes[mode], law, time, offset, integrated: mode === 0 ? integrated : null,
                avoidDrift: !!avoid, command: [value, derivative], angle, speed, acceleration: tracked ? acceleration : null,
                turns, wrapped, load, reactions: [reactionA, reactionB], violation: mode === 1 ? violation : null,
            };
        },
        // ChShaftsTorsionSpring, sampled before solving like a torque motor.
        addTorsionLoad(a, b, stiffness = 0, damping = 0) {
            endpoints(a, b);
            check(Number.isFinite(stiffness) && Number.isFinite(damping));
            check(wasm.shaft_torsion_load_add(a, b, stiffness, damping) === counts.links);
            return counts.links++;
        },
        setTorsionCoefficients(id, stiffness, damping) {
            check(Number.isFinite(stiffness) && Number.isFinite(damping));
            check(wasm.shaft_torsion_coefficients(index(id, counts.links), stiffness, damping));
        },
        // Explicit torsion loads and torque-mode motors. Reactions use
        // the current states. reaction(id) is the last step's applied value.
        torqueState(id) {
            const size = wasm.shaft_torque_state(index(id, counts.links));
            check(size === 9 || size === 11);
            const [a, b, angle, speed, tracked, acceleration, ta, tb, bilateralConstraints, stiffness, damping] =
                geometryResult(wasm, size);
            return { shafts: [a, b], angle, speed, acceleration: tracked ? acceleration : null,
                reactions: [ta, tb], bilateralConstraints, spring: size === 11 ? [stiffness, damping] : null };
        },
        // Rest is the unloaded angle of shaft A relative to B in radians.
        addTorsion(a, b, stiffness, damping = 0, rest = 0) {
            endpoints(a, b);
            check([stiffness, damping, rest].every(Number.isFinite) && stiffness >= 0 && damping >= 0);
            check(wasm.shaft_torsion_add(a, b, stiffness, damping, rest) === counts.links);
            return counts.links++;
        },
        torsionState(id) {
            const [twist, rate, torque, energy, lossPower] = sample(wasm.shaft_torsion_read, 5, index(id, counts.links));
            return { twist, rate, torque, energy, lossPower };
        },
        addGear(a, b, ratio) {
            endpoints(a, b);
            check(Number.isFinite(ratio) && ratio !== 0);
            wasm.shaft_link(a, b, false, ratio, 0);
            return counts.links++;
        },
        // Constrain the weighted sum of the three shaft speeds to zero.
        // An ordinary ratio t gives speedC - speedA = t * (speedB - speedA).
        addPlanetary(a, b, c, ratios) {
            threeShafts(a, b, c);
            check(wasm.shaft_planetary(a, b, c, ...planetaryWeights(ratios)) === counts.links);
            return counts.links++;
        },
        // Capture shaft angles once at attachment. Ratio edits keep these
        // origins and can induce up to 0.6 rad/s of phase recovery.
        addPhasedGear(a, b, ratio = 1) {
            endpoints(a, b);
            check(Number.isFinite(ratio) && wasm.phased_gear_add(a, b, ratio) === counts.links);
            return counts.links++;
        },
        addPhasedPlanetary(a, b, c, ratios = [1, 1, 1]) {
            threeShafts(a, b, c);
            check(wasm.phased_planetary_add(a, b, c, ...planetaryWeights(ratios)) === counts.links);
            return counts.links++;
        },
        setPhaseCorrection(id, enabled) {
            check(typeof enabled === "boolean" && wasm.shaft_phase_correction(index(id, counts.links), +enabled));
        },
        setGearRatio(id, ratio) {
            check(Number.isFinite(ratio) && wasm.phased_gear_ratio(index(id, counts.links), ratio));
        },
        setGearRigid(id) { toothMode(id, 0); },
        setGearCompliant(id, enabled, stiffness = 1e4, damping = 1) {
            check(typeof enabled === "boolean");
            toothMode(id, enabled ? 1 : 2, stiffness, damping);
        },
        setGearStiffness(id, stiffness) { toothMode(id, 3, stiffness); },
        setGearDamping(id, damping) {
            check(Number.isFinite(damping));
            toothMode(id, 4, damping);
        },
        setGearTeethStiffness(id, tangential, radius) {
            toothMode(id, 5, tangential, radius);
        },
        gearTangentialForce(id, radius) {
            check(Number.isFinite(radius));
            const force = wasm.phased_gear_force(index(id, counts.links), radius);
            check(Number.isFinite(force));
            return force;
        },
        setPlanetaryRatios(id, ratios) {
            check(wasm.phased_planetary_ratios(index(id, counts.links), ...planetaryWeights(ratios)));
        },
        setPlanetaryDisabled(id, disabled) {
            check(typeof disabled === "boolean" && wasm.phased_planetary_disabled(index(id, counts.links), +disabled));
        },
        // The two solver reactions exclude the explicit tooth loads. Add
        // both contributions when checking the change of angular momentum.
        phasedGearState(id) {
            const size = wasm.phased_gear_state(index(id, counts.links));
            check(size === 14);
            const [a, b, ratio, correction, compliant, stiffness, damping, violation, rate, ta, tb, fa, fb, bilateralConstraints] =
                geometryResult(wasm, size);
            return { shafts: [a, b], ratio, avoidPhaseDrift: !!correction, compliant: !!compliant,
                stiffness, damping, violation, rate, reactions: [ta, tb], loads: [fa, fb], bilateralConstraints };
        },
        // Disabled planetary getters retain the previous multiplier. Use
        // planetaryTorques(id) for the transmitted torques at the last solve.
        phasedPlanetaryState(id) {
            const size = wasm.phased_planetary_state(index(id, counts.links));
            check(size === 16 || size === 17);
            const d = Array.from(geometryResult(wasm, size));
            return { shafts: d.slice(0, 3), ratios: d.slice(3, 6), speeds: d.slice(6, 9),
                reactions: d.slice(9, 12), avoidPhaseDrift: !!d[12], disabled: !!d[13],
                violation: d[14], rate: d[15], ordinary: d[16] ?? null };
        },
        // Watts at the carrier and left/right half-shafts, plus locking loss.
        // Read after stepping, before changing speeds or link topology.
        differentialPower(differential, clutch) {
            const size = wasm.differential_power(index(differential, counts.links), index(clutch, counts.links));
            check(size === 4);
            const [input, left, right, lockLoss] = geometryResult(wasm, size);
            return { input, outputs: [left, right], lockLoss };
        },
        planetaryTorques(link) {
            return sample(wasm.shaft_planetary_torque, 3, index(link, counts.links));
        },
        // Impeller, turbine and stator. Converter IDs are independent of link IDs.
        addTorqueConverter(a, b, c, capacity = [[0, 0.9]], torqueRatio = [[0, 0.9]]) {
            threeShafts(a, b, c);
            check(torqueRatio?.length > 0);
            writeMaps(capacity, torqueRatio, (map, x, value) =>
                x >= 0 && x <= 1 && (map === capacity ? value > 0 : value >= 0));
            const id = wasm.shaft_converter_add(a, b, c, capacity.length, torqueRatio.length);
            check(id >= 0);
            return id;
        },
        converterCurves(id) { return readCurves(id, true); },
        setCapacityCurve(id, curve) { setCurve(id, 2, curve); },
        setTorqueRatioCurve(id, curve) { setCurve(id, 3, curve); },
        converterSlippage(id) {
            const slip = wasm.shaft_converter_read(index(id, 2 ** 31), 6);
            check(Number.isFinite(slip));
            return slip;
        },
        converterState(id) {
            const data = sample(wasm.shaft_converter_read, 6, index(id, 2 ** 31));
            return { speedRatio: data[0], torques: data.slice(1, 4),
                reverseFlow: Boolean(data[4]), wrongDirection: Boolean(data[5]) };
        },
        // Signed crank speed relative to the block (rad/s), torque in N·m.
        // Throttle scales drive torque only. Losses are added with their sign.
        addEngine(a, b, torque = [[0, 0]], losses = [], throttle = 1) {
            endpoints(a, b);
            check(validThrottle(throttle));
            writeMaps(torque, losses);
            const id = wasm.shaft_engine_add(a, b, torque.length, losses.length, throttle);
            check(id >= 0);
            return id;
        },
        engineCurves(id) { return readCurves(id, false); },
        setTorqueCurve(id, curve) { setCurve(id, 0, curve); },
        setLossCurve(id, curve) { setCurve(id, 1, curve); },
        engineReactions(id) {
            index(id, 2 ** 31);
            const torques = [wasm.shaft_engine_read(id, 6), wasm.shaft_engine_read(id, 7)];
            check(torques.every(Number.isFinite));
            return torques;
        },
        engineState(id) {
            const [speed, drive, loss, torque, backward, throttle] =
                sample(wasm.shaft_engine_read, 6, index(id, 2 ** 31));
            return { speed, drive, loss, torque, backward: Boolean(backward), throttle };
        },
        setThrottle(id, value) {
            check(validThrottle(value) && wasm.shaft_throttle(index(id, 2 ** 31), value));
        },
        // Shift thresholds in rad/s, latency in seconds. Starts in automatic first gear.
        addAutomatic(input, output, block, options) {
            threeShafts(input, output, block);
            check(options && typeof options === "object" && !Array.isArray(options));
            const { forward, reverse, downshift, upshift, latency = 0.5 } = options;
            check((Array.isArray(forward) || ArrayBuffer.isView(forward)) && forward.length > 0);
            check([reverse, downshift, upshift, latency].every(Number.isFinite));
            check(reverse < 0 && downshift >= 0 && downshift < upshift && latency >= 0);
            const put = doubleWriter(wasm, forward.length);
            for (const ratio of forward) {
                check(Number.isFinite(ratio) && ratio > 0);
                put(ratio);
            }
            const id = wasm.shaft_automatic_add(input, output, block, forward.length,
                reverse, downshift, upshift, latency);
            check(id >= 0);
            return id;
        },
        selectGear(id, gear, automatic = false) {
            check(Number.isInteger(gear) && gear >= -1 && gear < 2 ** 31 && typeof automatic === "boolean");
            check(wasm.shaft_select(index(id, 2 ** 31), gear, automatic));
        },
        transmissionState(id) {
            const [gear, ratio, automatic, elapsed, outputTorque] =
                sample(wasm.shaft_automatic_read, 5, index(id, 2 ** 31));
            return { gear, ratio, automatic: Boolean(automatic), elapsed, outputTorque };
        },
        addCompliantGear(a, b, ratio, stiffness, damping = 0) {
            endpoints(a, b);
            check([ratio, stiffness, damping].every(Number.isFinite));
            check(wasm.shaft_compliant(a, b, ratio, stiffness, damping));
            return counts.links++;
        },
        compliantGearState(id) {
            return compliantGearFields(geometryResult(wasm, wasm.shaft_compliant_state(index(id, counts.links))));
        },
        gearLoad(radiusA, radiusB, torqueB, pressure = 0, helix = 0, stiffness = 0) {
            const params = [radiusA, radiusB, torqueB, pressure, helix, stiffness];
            check(params.every(Number.isFinite));
            const [ratio, tangential, radial, axial, normal, tangentialStiffness, torsionalStiffness,
                deformation, slip] = geometryResult(wasm, wasm.gear_load(...params));
            return { ratio, tangential, radial, axial, normal, tangentialStiffness, torsionalStiffness,
                deformation, slip };
        },
        addClutch(a, b, capacity, modulation = 1) {
            endpoints(a, b);
            check(Number.isFinite(capacity) && capacity >= 0 && Number.isFinite(modulation) && modulation >= 0 && modulation <= 1);
            wasm.shaft_link(a, b, true, capacity, modulation);
            return counts.links++;
        },
        // Zero pitch jams immediately on reversal. A toothed ratchet allows
        // backlash up to the last tooth, with pitch and phase in radians.
        addFreewheel(a, b, options = {}) {
            endpoints(a, b);
            check(options && typeof options === "object" && !Array.isArray(options));
            const { forward = true, pitch = 0, teeth, phase = 0 } = options;
            check(typeof forward === "boolean" && Number.isFinite(phase));
            check(Number.isFinite(pitch) && pitch >= 0);
            if (teeth !== undefined) {
                check(options.pitch === undefined && Number.isSafeInteger(teeth) && teeth > 0);
            }
            const spacing = teeth === undefined ? pitch : 2 * Math.PI / teeth;
            check(wasm.shaft_freewheel(a, b, forward, spacing, phase) === counts.links);
            return counts.links++;
        },
        freewheelState(id) {
            const [record, gap] = sample(wasm.shaft_freewheel_read, 2, index(id, counts.links));
            return { record, gap };
        },
        setTorque(id, torque) {
            check(Number.isFinite(torque) && wasm.shaft_torque(index(id, counts.shafts), torque));
        },
        // Opt in with setShaftMotion(id). Untracked shafts have null acceleration.
        // Slept or fixed shafts retain stored velocity. Torque is set via setTorque.
        shaftMotion,
        setShaftMotion(id, options = {}) {
            const state = shaftMotion(id);
            check(options !== null && typeof options === "object" && !Array.isArray(options));
            const fields = ["inertia", "angle", "speed", "fixed", "acceleration", "limitSpeed",
                "maxSpeed", "sleepingAllowed", "sleeping", "sleepTime", "sleepMinSpeed"];
            check(Object.keys(options).every(k => fields.includes(k)));
            const next = { ...state, acceleration: state.acceleration ?? 0, ...options };
            for (const k of fields) {
                check(typeof state[k] === "boolean" ? typeof next[k] === "boolean" : Number.isFinite(next[k]));
            }
            check(wasm.shaft_motion_set(id, ...fields.map(k => +next[k])));
        },
        forceToRest(id) { check(wasm.shaft_to_rest(index(id, counts.shafts))); },
        clampSpeed(id) { check(wasm.shaft_clamp_speed(index(id, counts.shafts))); },
        // Like ChShaft::TrySleeping, called explicitly with simulation time in seconds.
        trySleeping(id, time) {
            check(Number.isFinite(time));
            const sleeping = wasm.shaft_try_sleeping(index(id, counts.shafts), time);
            check(sleeping >= 0);
            return sleeping === 1;
        },
        // ChShaftsClutch defaults to ±1 N·m, full modulation and bounded impulses.
        addControlledClutch(a, b) {
            endpoints(a, b);
            check(wasm.shaft_clutch_add(a, b) === counts.links);
            return counts.links++;
        },
        // One argument sets ±abs(limit), two set signed backward/forward limits.
        setClutchTorqueLimit(id, low, high = undefined) {
            index(id, counts.links);
            check(Number.isFinite(low));
            if (high === undefined) check(wasm.shaft_clutch_limit(id, low));
            else check(Number.isFinite(high) && wasm.shaft_clutch_limits(id, low, high));
        },
        setClutchDisabled(id, disabled) {
            check(typeof disabled === "boolean" && wasm.shaft_clutch_disabled(index(id, counts.links), +disabled));
        },
        // Chrono clamps finite pedal commands. setModulation remains strict.
        setClutchModulation(id, value) {
            check(Number.isFinite(value) && wasm.shaft_clutch_modulation(index(id, counts.links), value));
        },
        // A−B in radians and seconds. Cached reactions (N·m) can outlast
        // disabling. Use reaction(id) for torque transmitted in the last solve.
        clutchState(id) {
            const size = wasm.shaft_clutch_state(index(id, counts.links));
            check(size === 13);
            const [low, high, modulation, linear, disabled, slipping, angle, speed, measured,
                acceleration, a, b, bilateralConstraints] = geometryResult(wasm, size);
            return { limits: [low, high], modulation, linear: !!linear, disabled: !!disabled, slipping: !!slipping,
                angle, speed, acceleration: measured ? acceleration : null, reactions: [a, b], bilateralConstraints };
        },
        // Chrono's linear-solver clutch law holds the angle when stuck.
        // A change of mode clears the slip direction and overload history.
        setLinearClutch(id, enabled) {
            check(typeof enabled === "boolean" && wasm.shaft_linear_clutch(index(id, counts.links), +enabled));
        },
        // A minus B in radians and rad/s, N·m on A and the last step's mode.
        linearClutchState(id) {
            const size = wasm.shaft_linear_clutch_state(index(id, counts.links));
            check(size === 4);
            const [angle, speed, reaction, slipping] = geometryResult(wasm, size);
            return { angle, speed, reaction, slipping: slipping === 1 };
        },
        setModulation(id, value) {
            check(Number.isFinite(value) && value >= 0 && value <= 1 && wasm.shaft_modulation(index(id, counts.links), value));
        },
        state(id) {
            const [angle, speed] = sample(wasm.shaft_read, 2, index(id, counts.shafts));
            return { angle, speed };
        },
        reaction(id) {
            const torque = wasm.shaft_read(index(id, counts.links), 2);
            check(Number.isFinite(torque));
            return torque;
        },
    };
}

// Rigid bodies and shafts share a clock, constraint solve and checkpoint.
// Both the coupling axis and the translation anchor are body-local.
export async function createShaftCoupledSystem(source, gravity = [0, 0, 0]) {
    const wasm = await instantiate(source);
    const counts = { bodies: 0, shafts: 0, links: 0 };
    const world = rigidApi(wasm, gravity, { coupled: counts });
    const train = shaftApi(wasm, counts);
    function couple(kind, shaft, body, axis, point) {
        const id = wasm.coupling_add(kind, index(shaft, counts.shafts), index(body, counts.bodies),
            ...vector(axis), ...vector(point));
        check(id >= 0);
        return id;
    }
    function brakeLimit(brake) {
        const limit = wasm.brake_limit(index(brake?.clutch, counts.links));
        check(Number.isFinite(limit));
        return limit;
    }
    function axleIds(axles, n) {
        check(axles?.length === n);
        const ids = Array.from({ length: n }, (_, i) => index(axles[i], counts.shafts));
        check(new Set(ids).size === n);
        return ids;
    }
    function refreshTrain() {
        counts.shafts = wasm.shaft_count();
        counts.links = wasm.shaft_link_count();
    }
    function axleHandles(data) {
        const axle = {
            spindles: data.slice(0, 2), hubs: data.slice(2, 4),
            shafts: data.slice(4, 6), couplings: data.slice(6, 8),
        };
        if (data.length === 11) {
            const [tube, pin, track] = data.slice(8);
            return { ...axle, tube: tube < 0 ? null : tube, pin: pin < 0 ? null : pin, track };
        }
        if (data.length === 22) {
            // Each group is contiguous in JSON order, excluding the spindles and hubs.
            const ids = i => Array.from({ length: data[i + 1] }, (_, j) => data[i] + j);
            return { ...axle, bodies: ids(8), joints: ids(10), distances: ids(12),
                springs: ids(14), torsions: ids(16),
                antiroll: data[18] === 0 ? null : data.slice(19, 21), track: data[21] };
        }
        if (data.length === 38) {
            const steering = data[22] < 0 ? null : {
                knuckles: data.slice(22, 24), kingpins: data.slice(24, 26), tierods: data.slice(26, 28),
                knuckleBalls: data.slice(28, 30), bellBalls: data.slice(30, 32),
                bellCrank: data[32], bellHinge: data[33], draglink: data[34],
                draglinkBall: data[35], draglinkUniversal: data[36],
            };
            return { ...axle, springs: data.slice(8, 10), shocks: data.slice(10, 12),
                links: data.slice(12, 14), balls: data.slice(14, 16), universals: data.slice(16, 18),
                tube: data[18], triangle: data[19], triangleHinge: data[20], triangleBall: data[21],
                steering, track: data[37] };
        }
        if (data.length === 42) {
            // Four longitudinal links. Joint pairs are upper/lower on each side.
            return { ...axle, springs: data.slice(8, 10), shocks: data.slice(10, 12),
                tube: data[12], trackbar: data[13], tierod: data[14], draglink: data[15], bellCrank: data[16],
                knuckles: data.slice(17, 19), kingpins: data.slice(19, 21),
                upper: data.slice(21, 23), lower: data.slice(23, 25),
                universals: [data.slice(25, 27), data.slice(27, 29)],
                balls: [data.slice(29, 31), data.slice(31, 33)], trackbarBalls: data.slice(33, 35),
                tierodBall: data[35], tierodUniversal: data[36], draglinkBall: data[37],
                draglinkUniversal: data[38], bellHinge: data[39], bellPlane: data[40], track: data[41] };
        }
        if (data.length === 26 || data.length === 36 || data.length === 58) {
            const deDion = data.length === 36 && data[26] === 1;
            const steering = data[14] < 0 ? null : {
                knuckles: data.slice(14, 16), kingpins: data.slice(16, 18),
                tierod: data[18], draglink: data[19], tierodBall: data[20], tierodUniversal: data[21],
                draglinkBall: data[22], [deDion ? "draglinkKnuckleBall" : "draglinkUniversal"]: data[23],
                actuated: data[24],
            };
            const base = { ...axle, springs: data.slice(8, 10), shocks: data.slice(10, 12),
                tube: data[12], guide: data[13], steering, track: data[25] };
            if (data.length === 26) return base;
            if (data.length === 58) {
                // SAE leaf assemblies are left/right with front/rear component pairs.
                const side = i => ({
                    shackle: data[i], shackleHinge: data[i + 1],
                    leaves: data.slice(i + 2, i + 4), clamps: data.slice(i + 4, i + 6),
                    balls: data.slice(i + 6, i + 8), leafHinges: data.slice(i + 8, i + 10),
                    clampHinges: data.slice(i + 10, i + 12),
                    vertical: data.slice(i + 12, i + 14), lateral: data.slice(i + 14, i + 16),
                });
                return { ...base, sides: [side(26), side(42)] };
            }
            if (deDion) {
                base.guidance = { kind: "deDion", center: data[27], sides: data.slice(28, 30),
                    pivot: data[30], centerBalls: data.slice(31, 33), chassisBalls: data.slice(33, 35) };
            } else {
                const bar = data[30] < 0 ? null : {
                    arms: data.slice(30, 32), hinges: data.slice(32, 34), slides: data.slice(34, 36),
                };
                base.guidance = { kind: "panhard", rod: data[27], balls: data.slice(28, 30), bar };
            }
            return base;
        }
        if (data.length === 17) {
            return { ...axle, arms: data.slice(8, 10), hinges: data.slice(10, 12),
                springs: data.slice(12, 14), shocks: data.slice(14, 16), track: data[16] };
        }
        if (data.length === 29) {
            // Ball joints on each side connect the arm to chassis, upper link and lower link.
            return { ...axle, arms: data.slice(8, 10), upper: data.slice(10, 12), lower: data.slice(12, 14),
                springs: data.slice(14, 16), shocks: data.slice(16, 18),
                balls: [data.slice(18, 21), data.slice(21, 24)],
                universals: [data.slice(24, 26), data.slice(26, 28)], track: data[28] };
        }
        axle.uprights = data.slice(8, 10);
        axle.shocks = data.slice(10, 12);
        if (data.length === 21) {
            return { ...axle, arms: data.slice(12, 14), hinges: data.slice(14, 16),
                kingpins: data.slice(16, 18), tierods: data.slice(18, 20), track: data[20] };
        }
        if (data.length === 23) {
            return { ...axle, rods: [data.slice(12, 17), data.slice(17, 22)], track: data[22] };
        }
        if (data.length === 30 || data.length === 35) {
            axle.springs = data.slice(12, 14);
            axle.hinges = data.slice(14, 16);
            axle.tierods = data.slice(16, 18);
            if (data.length === 30) {
                return { ...axle, lower: data.slice(18, 20), struts: data.slice(20, 22), balls: data.slice(22, 24),
                    cylinders: data.slice(24, 26), universals: data.slice(26, 28), track: data[29] };
            }
            return { ...axle, upper: data.slice(18, 20), lateral: data.slice(20, 22), trailing: data.slice(22, 24),
                balls: [data.slice(24, 27), data.slice(27, 30)],
                universals: [data.slice(30, 32), data.slice(32, 34)], track: data[34] };
        }
        const optionalPair = i => data.slice(i, i + 2).map(id => id < 0 ? null : id);
        const link = i => ({ body: data[i], universal: data[i + 1], ball: data[i + 2] });
        return { ...axle, upper: data.slice(12, 14), lower: data.slice(14, 16),
            springs: data.slice(16, 18), tierods: optionalPair(18),
            hinges: [optionalPair(20), optionalPair(22)],
            balls: [data.slice(24, 26), data.slice(26, 28)], track: data[28],
            bushings: [optionalPair(29), optionalPair(31)],
            links: data[33] < 0 ? null : [link(33), link(36)] };
    }
    function powerHandles([motor, block, input, engine, converter, transmission, clutch, coupling]) {
        return { motor, block, input, engine, converter: converter < 0 ? null : converter,
            transmission, clutch: clutch < 0 ? null : clutch, coupling };
    }
    function vehiclePose(options, height = 0) {
        check(options && typeof options === "object" && !Array.isArray(options));
        const { position = [0, 0, height], rotation = [1, 0, 0, 0], speed = 0 } = options;
        check(Number.isFinite(speed));
        return [...vector(position), ...vehicleRotation(rotation), speed];
    }
    function vehicleMotion(options, height = 0, rolling = false) {
        const pose = vehiclePose(options, height);
        const { spin = Array(4).fill(rolling ? pose[7] / 0.44 : 0) } = options;
        check(spin?.length === 4);
        const rates = Array.from(spin);
        check(rates.length === 4 && rates.every(Number.isFinite));
        return [...pose, ...rates];
    }
    function installHmmwv(options, full) {
        const install = full ? wasm.hmmwv_full_add : wasm.hmmwv_reduced_add;
        const size = install(...vehicleMotion(options, full ? 0.466 : 0.44, true));
        check(size === (full ? 114 : 79));
        const data = Array.from(geometryResult(wasm, size));
        const chassis = data[0];
        const start = full ? 7 : 4;
        const ids = data.slice(1, start);
        const steering = full ? { pitman: pitmanHandles(ids) } : { rack: rackHandles(ids) };
        const width = full ? 39 : 23;
        const front = axleHandles(data.slice(start, start + width));
        const rear = axleHandles(data.slice(start + width, start + 2 * width));
        counts.bodies += (full ? 19 : 10) + (front.links?.length ?? 0) + (rear.links?.length ?? 0);
        refreshTrain();
        // Both layouts end in wheel, brake, driveline and powertrain handles.
        const tail = data.slice(start + 2 * width);
        const line = {
            drive: tail[8], branches: tail.slice(9, 11), carriers: tail.slice(11, 13),
            differentials: tail.slice(13, 16), locks: tail.slice(16, 19), gears: tail.slice(19, 21),
        };
        return { chassis, ...steering, front, rear,
            wheels: tail.slice(0, 4), brakes: tail.slice(4, 8), line,
            power: powerHandles(tail.slice(21)) };
    }
    function installAxle(chassis, json, location, spin, kind, steering, lockHubs = false) {
        index(chassis, counts.bodies);
        const point = vector(location);
        check(spin?.length === 2 && Number.isFinite(spin[0]) && Number.isFinite(spin[1]));
        const args = [chassis, ...point, spin[0], spin[1]];
        const [add, size, steerable] = {
            rigid: [wasm.rigid_axle_add, 11, false],
            leaf: [wasm.leaf_axle_add, 26, true],
            guided: [wasm.guided_axle_add, 36, true],
            sae: [wasm.sae_axle_add, 58, true],
            generic: [wasm.generic_axle_add, 22, true],
            solid: [wasm.solid_axle_add, 42, true],
            truck: [wasm.truck_axle_add, 38, true],
            three: [wasm.three_axle_add, 29, false],
            semi: [wasm.semi_axle_add, 17, false],
            reduced: [lockHubs ? wasm.reduced_axle_add_with_hubs : wasm.reduced_axle_add, 23, true],
            double: [wasm.double_axle_add, 39, true],
            strut: [wasm.strut_axle_add, 30, true],
            multi: [wasm.multi_axle_add, 35, true],
            single: [wasm.single_axle_add, 21, true],
        }[kind];
        // A browser may still have the previous binary cached. Check for
        // newer constructors before they can change the coupled system.
        check(typeof add === "function");
        if (steerable) args.push(steering === undefined ? -1 : index(steering, counts.bodies));
        if (lockHubs) args.push(true);
        writeText(wasm, json);
        check(add(...args) === size);
        const axle = axleHandles(Array.from(geometryResult(wasm, size)));
        if (wasm.body_count) {
            counts.bodies = wasm.body_count();
        } else {
            // Older modules expose fixed layouts but no body counter.
            const added = { rigid: axle.tube === null ? 2 : 3, leaf: axle.steering ? 7 : 3,
                three: 8, semi: 4, reduced: 4, double: 8, strut: 8, multi: 10, single: 6 };
            counts.bodies += added[kind] + (axle.links?.length ?? 0);
        }
        refreshTrain();
        return axle;
    }
    // Wheel shafts are left/right pairs in axle order.
    function addDriveline(model, chassis, axles) {
        const code = ["hmmwv", "mrole"].indexOf(model);
        const n = axles?.length;
        check(code >= 0 && [2, 4, 6, 8].includes(n) && (code === 1 || n <= 4));
        const ids = axleIds(axles, n);
        while (ids.length < 8) ids.push(0);
        check(wasm.driveline_add(code, index(chassis, counts.bodies), n, ...ids));
        return readDriveline();
    }
    // Copy the IDs before another installation replaces the Wasm handle table.
    function readDriveline() {
        const handles = field => {
            const result = [];
            for (let i = 0; i < 7; i++) {
                const id = wasm.driveline_id(field, i);
                if (id < 0) break;
                result.push(id);
            }
            return result;
        };
        const hangOn = wasm.driveline_id(7, 0);
        const driveline = {
            drive: wasm.driveline_id(0, 0), branches: handles(1), carriers: handles(2),
            groups: handles(3), differentials: handles(4), locks: handles(5),
            gears: handles(6), hangOn: hangOn < 0 ? undefined : hangOn,
        };
        refreshTrain();
        return driveline;
    }
    // Resolve each manifest filename against the supplied texts, without any file I/O.
    function installVehicle(manifestJson, parts, options, mode) {
        const xwd = mode === "xwd";
        const walking = mode === "walking";
        const multi = walking || xwd || mode === "multi";
        const simple = mode === "simple";
        const add = {
            shaft: wasm.wheeled_with_brakes_add,
            simple: wasm.simple_vehicle_add,
            multi: wasm.multi_axle_vehicle_add,
            xwd: wasm.xwd_vehicle_add,
            walking: wasm.walking_beam_vehicle_add,
        }[mode];
        check(typeof add === "function");
        const motion = multi ? vehiclePose(options) : vehicleMotion(options);
        const { omitContact = false } = options;
        check(typeof omitContact === "boolean");
        if (walking) {
            check(!omitContact);
            const inertia = options.rearSpindleInertia;
            if (inertia === undefined) motion.push(0, 0, 0, 0);
            else motion.push(1, ...vector(inertia));
        } else {
            motion.push(Number(omitContact));
        }
        writePartCatalog(wasm, manifestJson, parts, options);
        if (multi) {
            // Rust checks the exact length against the decoded axle count.
            const { spin } = options;
            if (spin !== undefined) check([4, 6, 8].includes(spin?.length));
            writeVectors(wasm, wasm.mesh_values, spin ?? []);
        }
        const data = Array.from(geometryResult(wasm, add(...motion)));
        counts.bodies = data[0];
        const wheelbase = data[1];
        const chassis = chassisHandles(data.slice(2, 25));
        // Steering and axle records are length-prefixed to support mixed suspension types.
        let offset = 25;
        function take(count) {
            const start = offset;
            offset += count;
            return data.slice(start, offset);
        }
        const record = () => take(data[offset++]);
        const [n, steeringCount] = multi ? take(2) : [2, 1];
        let rearChassis;
        const steering = Array.from({ length: steeringCount }, () => {
            const ids = record();
            if (ids.length === 25) {
                // An articulated vehicle steers at the joint between its two chassis bodies.
                const connector = rearChassisHandles(ids);
                rearChassis = connector.chassis;
                return { link: rearChassis.body, joint: connector.joint, actuator: connector.actuator };
            }
            return ids.length === 3 ? rackHandles(ids)
                : ids.length === 7 ? rotaryHandles(ids) : pitmanHandles(ids);
        });
        const steeringIndices = multi ? take(n).map(i => i < 0 ? null : i) : undefined;
        const axles = Array.from({ length: n }, () => axleHandles(record()));
        const wheels = take(2 * n);
        const brakes = Array.from({ length: 2 * n }, () => {
            const [shaft, clutch, coupling] = take(3);
            return clutch < 0 ? shaft : { shaft, clutch, coupling };
        });
        const bars = Array.from({ length: n }, () => antirollHandles(take(6)));
        const outerPair = () => {
            const pair = take(2);
            return pair[0] < 0 ? null : pair;
        };
        if (multi) {
            const outerWheels = Array.from({ length: n }, outerPair);
            let line;
            if (xwd) {
                refreshTrain();
                line = { bias: take(1)[0], axles: record() };
            } else {
                line = readDriveline();
            }
            const vehicle = { chassis, steering, steeringIndices, axles, wheels, outerWheels, brakes, bars, line, wheelbase };
            if (walking) {
                vehicle.rearChassis = chassisHandles(take(23));
                const [joint, torsion] = take(2);
                vehicle.connector = { joint, torsion };
                vehicle.balancer = { beams: take(2), hinges: take(2), limits: take(2) };
            }
            vehicle.driven = data.slice(offset);
            return vehicle;
        }
        let line;
        if (simple) {
            refreshTrain();
            line = { axles: take(4), frontFraction: take(1)[0], ratios: take(2), biases: take(2) };
        } else {
            line = readDriveline();
        }
        // The one or two driven indices are followed by two outer wheel pairs only on duals.
        const hasDuals = data.length - offset > 2;
        const driven = take(data.length - offset - (hasDuals ? 4 : 0));
        const outerWheels = hasDuals ? [outerPair(), outerPair()] : [null, null];
        const vehicle = { chassis, steering: steering[0], front: axles[0], rear: axles[1],
            wheels, outerWheels, brakes, bars, line, wheelbase, driven };
        if (rearChassis) vehicle.rearChassis = rearChassis;
        return vehicle;
    }
    function simpleArgs(line) {
        const ids = axleIds(line?.axles, 4);
        const { frontFraction, ratios, biases } = line;
        check(ratios?.length === 2 && biases?.length === 2);
        const params = [frontFraction, ratios[0], ratios[1], biases[0], biases[1]];
        check(params.every(Number.isFinite));
        return [...ids, ...params];
    }
    function writeXwdDrive(line) {
        const n = line?.axles?.length;
        check([2, 4, 6, 8].includes(n) && Number.isFinite(line.bias));
        writeVectors(wasm, wasm.mesh_values, axleIds(line.axles, n));
        return n;
    }
    function splitResult(size, n) {
        check(size === 1 || size === n + 1);
        const data = geometryResult(wasm, size);
        return { speed: data[0], torques: size === 1 ? null : Array.from(data.subarray(1)) };
    }
    return {
        world, train,
        get time() { return world.time; },
        coupleRotation: (shaft, body, axis) => couple(0, shaft, body, axis, [0, 0, 0]),
        coupleTranslation: (shaft, body, axis, point) => couple(1, shaft, body, axis, point),
        // Edit a single-shaft coupling in body coordinates without moving the
        // shaft or body. The point is relative to the body's center of mass.
        setShaftDirection(id, axis) {
            check(wasm.shaft_body_edit(index(id, 2 ** 31), 0, ...vector(axis)));
        },
        setShaftPoint(id, point) {
            check(wasm.shaft_body_edit(index(id, 2 ** 31), 1, ...vector(point)));
        },
        // Residual is shaft minus projected speed at the current pose.
        // chronoReaction reproduces Chrono's getters. Its shaft value has
        // opposite sign to reaction(id), the actual load on the shaft.
        shaftBodyState(id) {
            const d = geometryResult(wasm, wasm.shaft_body_state(index(id, 2 ** 31)));
            return {
                shaft: d[0], body: d[1], axis: [d[2], d[3], d[4]], point: d[5] ? [d[6], d[7], d[8]] : null,
                shaftSpeed: d[9], bodySpeed: d[10], residual: d[11],
                chronoReaction: d.length === 12 ? null : { shaft: d[12], body: [d[13], d[14], d[15]] },
            };
        },
        // Axes and housing reaction torque are expressed in the body's local frame.
        addGearbox(a, b, body, ratio, axis = [1, 0, 0], outputAxis) {
            if (ratio === undefined) ratio = outputAxis === undefined ? 0.5 : 1;
            check(a !== b && Number.isFinite(ratio) && ratio !== 0);
            const angled = outputAxis !== undefined;
            const id = wasm.gearbox_add(index(a, counts.shafts), index(b, counts.shafts),
                index(body, counts.bodies), ratio, angled, ...vector(axis),
                ...(angled ? vector(outputAxis) : [0, 0, 0]));
            check(id >= 0);
            return id;
        },
        setGearboxRatio(id, ratio) {
            check(Number.isFinite(ratio) && wasm.gearbox_set_ratio(index(id, 2 ** 31), ratio));
        },
        setGearboxAxis(id, axis, output = false) {
            check(typeof output === "boolean" && wasm.gearbox_set_axis(index(id, 2 ** 31), ...vector(axis), output));
        },
        // Speeds in rad/s, spin in housing axes. Read powers in W just after
        // stepping, before changing the geometry used with the last multiplier.
        gearboxState(id) {
            const d = geometryResult(wasm, wasm.gearbox_state(index(id, 2 ** 31)));
            const vec = i => Array.from(d.subarray(i, i + 3));
            return {
                a: d[0], b: d[1], body: d[2], ratio: d[3], axis: vec(4), outputAxis: d[7] ? vec(8) : null,
                speeds: [d[11], d[12]], spin: vec(13), residual: d[16],
                power: d.length === 17 ? null : { input: d[17], output: d[18], housing: d[19] },
            };
        },
        gearboxReactions(id) {
            const [input, output, ...housing] = sample(wasm.gearbox_read, 5, index(id, 2 ** 31));
            return { input, output, housing };
        },
        addRigidAxle(chassis, json, location = [0, 0, 0], spin = [0, 0]) {
            return installAxle(chassis, json, location, spin, "rigid");
        },
        addLeafspringAxle(chassis, json, location = [0, 0, 0], spin = [0, 0], steering = undefined) {
            return installAxle(chassis, json, location, spin, "leaf", steering);
        },
        addGuidedAxle(chassis, json, location = [0, 0, 0], spin = [0, 0], steering = undefined) {
            return installAxle(chassis, json, location, spin, "guided", steering);
        },
        addSaeAxle(chassis, json, location = [0, 0, 0], spin = [0, 0], steering = undefined) {
            return installAxle(chassis, json, location, spin, "sae", steering);
        },
        addGenericAxle(chassis, json, location = [0, 0, 0], spin = [0, 0], steering = undefined) {
            return installAxle(chassis, json, location, spin, "generic", steering);
        },
        addSolidAxle(chassis, json, location = [0, 0, 0], spin = [0, 0], steering = undefined) {
            return installAxle(chassis, json, location, spin, "solid", steering);
        },
        addTruckAxle(chassis, json, location = [0, 0, 0], spin = [0, 0], steering = undefined) {
            return installAxle(chassis, json, location, spin, "truck", steering);
        },
        addSemiTrailingArm(chassis, json, location = [0, 0, 0], spin = [0, 0]) {
            return installAxle(chassis, json, location, spin, "semi");
        },
        addThreeLinkIRS(chassis, json, location = [0, 0, 0], spin = [0, 0]) {
            return installAxle(chassis, json, location, spin, "three");
        },
        // Set lockHubs for ChLinkLockRevolute markers on both spindles.
        addReducedAxle(chassis, json, location = [0, 0, 0], spin = [0, 0], steering = undefined, lockHubs = false) {
            check(typeof lockHubs === "boolean");
            return installAxle(chassis, json, location, spin, "reduced", steering, lockHubs);
        },
        addSingleWishbone(chassis, json, location = [0, 0, 0], spin = [0, 0], steering = undefined) {
            return installAxle(chassis, json, location, spin, "single", steering);
        },
        addMacPhersonStrut(chassis, json, location = [0, 0, 0], spin = [0, 0], steering = undefined) {
            return installAxle(chassis, json, location, spin, "strut", steering);
        },
        addMultiLink(chassis, json, location = [0, 0, 0], spin = [0, 0], steering = undefined) {
            return installAxle(chassis, json, location, spin, "multi", steering);
        },
        addDoubleWishbone(chassis, json, location = [0, 0, 0], spin = [0, 0], steering = undefined) {
            return installAxle(chassis, json, location, spin, "double", steering);
        },
        addWheeledVehicle(manifestJson, parts, options = {}) {
            return installVehicle(manifestJson, parts, options, "shaft");
        },
        addMultiAxleVehicle(manifestJson, parts, options = {}) {
            return installVehicle(manifestJson, parts, options, "multi");
        },
        addWalkingBeamVehicle(manifestJson, parts, options = {}) {
            return installVehicle(manifestJson, parts, options, "walking");
        },
        addXwdVehicle(manifestJson, parts, options = {}) {
            return installVehicle(manifestJson, parts, options, "xwd");
        },
        applyXwdDrive(line, torque) {
            check(typeof wasm.xwd_drive_apply === "function" && Number.isFinite(torque));
            const n = writeXwdDrive(line);
            return splitResult(wasm.xwd_drive_apply(line.bias, torque), n);
        },
        releaseXwdDrive(line) {
            check(typeof wasm.xwd_drive_release === "function");
            writeXwdDrive(line);
            check(wasm.xwd_drive_release(line.bias));
        },
        addSimpleVehicle(manifestJson, parts, options = {}) {
            return installVehicle(manifestJson, parts, options, "simple");
        },
        // Commands below 20 Nm in magnitude leave all four previous shaft loads in place.
        applySimpleTorque(line, torque) {
            check(Number.isFinite(torque));
            return splitResult(wasm.simple_drive_apply(...simpleArgs(line), torque), 4);
        },
        releaseSimpleTorque(line) {
            check(wasm.simple_drive_release(...simpleArgs(line)));
        },
        // Four wheel spins in rad/s, front left/right then rear left/right.
        addHmmwvReduced(options = {}) { return installHmmwv(options, false); },
        addHmmwvFull(options = {}) { return installHmmwv(options, true); },
        addShaftPowertrain(chassis, drive, engineJSON, transmissionJSON) {
            index(chassis, counts.bodies);
            index(drive, counts.shafts);
            writeText(wasm, engineJSON);
            check(wasm.shaft_power_engine());
            writeText(wasm, transmissionJSON);
            check(wasm.shaft_power_install(chassis, drive));
            refreshTrain();
            return powerHandles(sample(wasm.shaft_power_id, 8));
        },
        // A pressed clutch pedal disengages the manual clutch. Neutral always releases it.
        controlShaftPowertrain(power, throttle, gear, clutchPedal = 0) {
            const engine = index(power?.engine, 2 ** 31);
            const transmission = index(power.transmission, 2 ** 31);
            const converter = power.converter === null ? -1 : index(power.converter, 2 ** 31);
            const clutch = power.clutch === null ? -1 : index(power.clutch, counts.links);
            check((converter < 0) !== (clutch < 0));
            check([throttle, clutchPedal].every(v => Number.isFinite(v) && v >= 0 && v <= 1));
            check(gear === "auto" || (Number.isInteger(gear) && gear >= -1 && gear < 2 ** 31));
            check(wasm.shaft_power_control(engine, transmission, converter, clutch,
                throttle, gear === "auto" ? -2 : gear, clutchPedal));
        },
        addDriveline,
        addDrivelineJSON(chassis, axles, json) {
            const n = axles?.length;
            check(n === 2 || n === 4);
            const ids = axleIds(axles, n);
            if (n === 2) ids.push(0, 0);
            writeText(wasm, json);
            check(wasm.driveline_json(index(chassis, counts.bodies), n, ...ids));
            return readDriveline();
        },
        // Read-only torque split. A null result for torques leaves existing loads unchanged.
        simpleDriveline(axles, torque, json) {
            const n = axles?.length;
            check(Number.isInteger(n) && n > 0 && n <= counts.shafts && n % 2 === 0);
            check(Number.isFinite(torque));
            const speeds = axleIds(axles, n).map(id => wasm.shaft_read(id, 1));
            writeText(wasm, json);
            writeVectors(wasm, wasm.mesh_values, speeds);
            return splitResult(wasm.simple_driveline(n, torque), n);
        },
        addTrackDriveline(chassis, axles, json) {
            index(chassis, counts.bodies);
            const [left, right] = axleIds(axles, 2);
            if (json !== undefined) writeText(wasm, json);
            check(wasm.track_add(chassis, left, right, json !== undefined));
            return readDriveline();
        },
        // ChTrackDrivelineBDS reports differential torque without the locking clutch.
        sprocketTorques(line) {
            check(line?.differentials?.length === 1);
            return sample(wasm.track_torque, 2, index(line.differentials[0], counts.links));
        },
        trackBraking(steering, braking) {
            return sample(wasm.track_braking, 2, steering, braking);
        },
        simpleTrackBias(json) {
            writeText(wasm, json);
            const bias = wasm.track_bias();
            check(Number.isFinite(bias));
            return bias;
        },
        // Query only. Apply the negative sprocket torques to the axle shafts if desired.
        simpleTrack(axles, torque, steering, bias, gyration = false) {
            check(typeof gyration === "boolean");
            const [a, b] = axleIds(axles, 2);
            const [speed, left, right] = sample(wasm.track_simple, 3, train.state(a).speed,
                train.state(b).speed, torque, steering, bias, Number(gyration));
            return { speed, left, right };
        },
        // The brake shaft follows the body's local -Y axis for wheels and +Y
        // for tracks. Apply braking with train.setModulation(brake.clutch, value).
        addBrake(body, axle, spec) {
            index(body, counts.bodies);
            index(axle, counts.shafts);
            let coupling;
            if (typeof spec === "string") {
                writeText(wasm, spec);
                coupling = wasm.brake_json(body, axle);
            } else {
                check(spec && typeof spec === "object" && !Array.isArray(spec));
                const { inertia, maxTorque, tracked = false } = spec;
                check(Number.isFinite(inertia) && inertia > 0 && Number.isFinite(maxTorque) && maxTorque > 0);
                check(typeof tracked === "boolean");
                coupling = wasm.brake_add(body, axle, inertia, maxTorque, tracked);
            }
            check(coupling >= 0);
            return { shaft: counts.shafts++, clutch: counts.links++, coupling };
        },
        brakeLimit,
        brakeTorque(brake) {
            brakeLimit(brake);
            return -train.reaction(brake.clutch);
        },
        addHmmwv4WD(chassis, axles) {
            check(axles?.length === 4);
            const { drive, branches, carriers, differentials, locks, gears } = addDriveline("hmmwv", chassis, axles);
            return { drive, branches, carriers, differentials, locks, gears };
        },
        spindleTorques(driveline) {
            const n = driveline?.gears?.length;
            check([1, 2, 3, 4].includes(n));
            // Center and group links precede the axle differentials and clutches.
            const start = n === 1 ? 0 : n === 4 ? 3 : 1;
            check(driveline.differentials?.length === start + n && driveline.locks?.length === start + n);
            const torques = [];
            for (let i = start; i < start + n; i++) {
                torques.push(...sample(wasm.spindle_torque, 2,
                    index(driveline.differentials[i], counts.links), index(driveline.locks[i], counts.links)));
            }
            return torques;
        },
        reaction(id) {
            const value = wasm.coupling_read(index(id, 2 ** 31));
            check(Number.isFinite(value));
            return value;
        },
        // Chrono PSOR and PJacobi can seed existing shaft and coupling rows
        // from the previous reactions. Other rigid constraints stay cold.
        step(dt, options = {}) {
            check(Number.isFinite(dt) && Object.prototype.toString.call(options) === "[object Object]");
            const { warmStart = false, ...other } = options;
            check(typeof warmStart === "boolean" && Object.keys(other).length === 0);
            check(warmStart ? wasm.shaft_coupled_step_warm(dt) : wasm.shaft_coupled_step(dt));
        },
        checkpoint: () => saveCheckpoint(wasm, 4),
        restore(bytes) {
            counts.bodies = loadCheckpoint(wasm, 4, bytes);
            counts.scanGeneration = {};
            refreshTrain();
        },
    };
}

async function geometryInput(source, text) {
    const wasm = await instantiate(source);
    writeText(wasm, text);
    return wasm;
}

function writeText(wasm, text) {
    check(typeof text === "string" && text.length > 0);
    writeBytes(wasm, new TextEncoder().encode(text));
}

// Complete vehicle manifests reserve a second field for the optional tire.
function writePartCatalog(wasm, json, parts, vehicleOptions) {
    const validText = text => typeof text === "string" && text.length > 0 && !text.includes("\0");
    check(validText(json) && parts && typeof parts === "object" && !Array.isArray(parts));
    const fields = [json];
    if (vehicleOptions !== undefined) {
        const { tire } = vehicleOptions;
        check(tire === undefined || validText(tire));
        fields.push(tire ?? "");
    }
    for (const [name, text] of Object.entries(parts)) {
        check(validText(name) && validText(text));
        fields.push(name, text);
    }
    writeText(wasm, fields.join("\0"));
}

function writeBytes(wasm, bytes, suffix) {
    const size = bytes.length + (suffix?.length ?? 0);
    check(size <= 0xffffffff);
    const offset = wasm.input_buffer(size) >>> 0;
    check(offset);
    const buffer = new Uint8Array(wasm.memory.buffer, offset, size);
    buffer.set(bytes);
    if (suffix) buffer.set(suffix, bytes.length);
}

function geometryResult(wasm, count) {
    check(count > 0);
    const offset = wasm.output_buffer() >>> 0;
    return new Float64Array(wasm.memory.buffer, offset, count).slice();
}

export async function parseObj(source, text) {
    const wasm = await geometryInput(source, text);
    return surfaceData(geometryResult(wasm, wasm.parse_obj()));
}

function writeSurface(wasm, asset) {
    const bytes = typeof asset === "string" ? new TextEncoder().encode(asset)
        : asset instanceof ArrayBuffer ? new Uint8Array(asset) : asset;
    check(bytes instanceof Uint8Array && bytes.length > 0 && bytes.length <= 8 * 1024 * 1024);
    writeBytes(wasm, bytes);
}

export async function parseStl(source, asset) {
    const wasm = await instantiate(source);
    writeSurface(wasm, asset);
    return surfaceData(geometryResult(wasm, wasm.parse_stl()));
}

export async function parseCollada(source, asset) {
    const wasm = await instantiate(source);
    writeSurface(wasm, asset);
    return surfaceData(geometryResult(wasm, wasm.parse_collada()));
}

function surfaceData(data) {
    const [vertices, faces, area, signedVolume, closed] = data;
    const split = 5 + vertices * 3;
    return {
        positions: data.subarray(5, split),
        normals: data.subarray(split, split + vertices * 3),
        indices: Uint32Array.from(data.subarray(split + vertices * 3, split + vertices * 3 + faces * 3)),
        area, signedVolume, closed: Boolean(closed),
    };
}

export async function parsePath(source, text, closed = false) {
    const wasm = await geometryInput(source, text);
    check(typeof closed === "boolean" && wasm.parse_path(closed));
    return pathApi(wasm, closed, "curve");
}

// The by-value JSON archive stores the full control polygon. ChBezierCurve
// omits the closure flag, so it is supplied independently at load time.
export async function loadBezierArchive(source, text, closed = false) {
    check(typeof text === "string" && text.length <= 4 * 1024 * 1024 && !/[\uD800-\uDFFF]/u.test(text));
    const wasm = await geometryInput(source, text);
    check(typeof closed === "boolean" && typeof wasm.path_archive_load === "function");
    const name = pathString(wasm, wasm.path_archive_load(closed));
    return pathApi(wasm, closed, name);
}

function pathString(wasm, size) {
    check(size > 0);
    return new TextDecoder("utf-8", { ignoreBOM: true }).decode(
        new Uint8Array(wasm.memory.buffer, wasm.mesh_text() >>> 0, size));
}

function writeBezierKnots(wasm, knots) {
    check(Array.isArray(knots) && knots.length >= 2 && knots.length <= 0x7fffffff / 72);
    const values = new Float64Array(knots.length * 9);
    for (let i = 0; i < knots.length; ++i) {
        const row = knots[i];
        check(Array.isArray(row) && row.length === 3);
        for (let j = 0; j < 3; ++j) values.set(vector(row[j]), 9 * i + 3 * j);
    }
    writeVectors(wasm, wasm.mesh_values, values);
}

function pathApi(wasm, closed, name) {
    function read(size) {
        const data = geometryResult(wasm, size);
        const [segment, t, curvature] = data;
        const xyz = i => Array.from(data.slice(i, i + 3));
        const sample = { segment, t, curvature: Number.isFinite(curvature) ? curvature : null,
            position: xyz(3), derivative: xyz(6), secondDerivative: xyz(9) };
        if (data.length > 12) {
            sample.flag = data[12];
            sample.axes = data.length === 22 ? [xyz(13), xyz(16), xyz(19)] : null;
        }
        return sample;
    }
    const api = {
        sample(t) { check(Number.isFinite(t) && t >= 0 && t <= 1); return read(wasm.path_query(false, t, 0, 0)); },
        closestPoint(point) { return read(wasm.path_query(true, ...vector(point))); },
    };
    if (typeof wasm.path_segment !== "function") return api;
    const segment = i => index(i, wasm.path_point_count() - 1);
    return {
        ...api, closed, name,
        get pointCount() { return wasm.path_point_count(); },
        get segmentCount() { return wasm.path_point_count() - 1; },
        knots() {
            const data = geometryResult(wasm, wasm.path_knots());
            const xyz = i => Array.from(data.slice(i, i + 3));
            return Array.from({ length: data.length / 9 }, (_, i) =>
                [xyz(9 * i), xyz(9 * i + 3), xyz(9 * i + 6)]);
        },
        setPoints(knots) {
            writeBezierKnots(wasm, knots);
            check(wasm.path_set_points());
        },
        toText() { return pathString(wasm, wasm.path_text(false)); },
        toJson(label = name) {
            check(typeof label === "string" && label.length <= 1024 && !/[\uD800-\uDFFF]/u.test(label));
            writeText(wasm, label);
            return pathString(wasm, wasm.path_text(true));
        },
        sampleSegment(i, t) {
            check(Number.isFinite(t) && t >= 0 && t <= 1);
            return read(wasm.path_segment(0, segment(i), t, 0, 0));
        },
        projectSegment(i, point) { return read(wasm.path_segment(1, segment(i), ...vector(point))); },
        seedSegment(point) { return segment(wasm.path_seed_segment(...vector(point))); },
        trackSegment(i, point) { return read(wasm.path_segment(2, segment(i), ...vector(point))); },
    };
}

// Vertex heights are relative to center.z, with X varying fastest from (-X, -Y).
function addTerrainGrid(wasm, install, center, length, width, friction, columns, heights) {
    const point = vector(center);
    check(Number.isInteger(columns) && columns >= 2 && columns <= 0xffffffff);
    check([length, width, friction].every(Number.isFinite) && length > 0 && width > 0 && friction >= 0);
    const count = heights?.length;
    check(Number.isSafeInteger(count) && count >= 2 * columns && count % columns === 0);
    const put = doubleWriter(wasm, count);
    for (let i = 0; i < count; i++) put(heights[i]);
    check(install(...point, length, width, columns, friction));
}

function sampleTerrain(wasm, query, x, y) {
    check(Number.isFinite(x) && Number.isFinite(y));
    const [height, friction, ...normal] = geometryResult(wasm, query(x, y));
    return { height, friction, normal };
}

export async function createVehicle(source, { position = [0, 0, 0], yaw = 0, speed = 0, friction = 0.8 } = {}) {
    const wasm = await instantiate(source);
    const scene = rigidApi(wasm, [0, 0, 0], { vehicleMounted: true });
    const validFriction = mu => Number.isFinite(mu) && mu >= 0 && mu <= 1;
    check([yaw, speed].every(Number.isFinite) && validFriction(friction));
    check(wasm.car_init(...vector(position), yaw, speed, friction));
    return {
        enableSuspension(enabled = true) {
            check(typeof enabled === "boolean" && wasm.suspension_enable(enabled));
        },
        suspension() {
            const count = wasm.suspension_read();
            if (!count) return null;
            const d = Array.from(geometryResult(wasm, count));
            return { heave: d[0], pitch: d[1], roll: d[2], heaveRate: d[3], pitchRate: d[4], rollRate: d[5],
                wheelHeights: d.slice(6, 10), wheelRates: d.slice(10, 14), normalLoads: d.slice(14, 18) };
        },
        addObstacle(options) { return scene.addBody({ ...options, fixed: true }); },
        scan: scene.scan,
        radar: scene.radar,
        depthCamera: scene.depthCamera,
        segmentationCamera: scene.segmentationCamera,
        normalCamera: scene.normalCamera,
        surfaceCamera: scene.surfaceCamera,
        colorCamera: scene.colorCamera,
        gps(reference) { return scene.toGps(geometryResult(wasm, wasm.car_state()).subarray(1, 4), reference); },
        addHeightfield(center, length, width, mu, columns, heights) {
            check(validFriction(mu));
            addTerrainGrid(wasm, wasm.road_grid, center, length, width, mu, columns, heights);
        },
        addPatch(center, length, width, mu, heading = 0) {
            check([heading, length, width].every(Number.isFinite) && validFriction(mu));
            check(wasm.road_patch(...vector(center), heading, length, width, mu));
        },
        road(x, y) {
            return sampleTerrain(wasm, wasm.road_sample, x, y);
        },
        follow(text, { targetSpeed, lookahead = 5, steeringGains = [0.5, 0, 0],
                       speedGains = [0.4, 0, 0], closed = false, hold = 0, ramp = 0 }) {
            check([targetSpeed, lookahead, hold, ramp].every(Number.isFinite) && typeof closed === "boolean");
            writeText(wasm, text);
            check(wasm.car_driver(false, closed, targetSpeed, lookahead, ...vector(steeringGains),
                ...vector(speedGains), hold, ramp));
        },
        playback(text) {
            writeText(wasm, text);
            check(wasm.car_driver(true, false, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0));
        },
        setTargetSpeed(value) { check(Number.isFinite(value) && wasm.car_speed(value)); },
        step(dt, inputs) {
            const { steering = 0, throttle = 0, brake = 0 } = inputs ?? {};
            check([dt, steering, throttle, brake].every(Number.isFinite));
            check(wasm.car_step(dt, inputs !== undefined, steering, throttle, brake));
        },
        state() {
            const d = Array.from(geometryResult(wasm, wasm.car_state()));
            return { time: d[0], position: d.slice(1, 4), yaw: d[4], yawRate: d[5], speed: d[6],
                velocity: d.slice(7, 10), acceleration: d.slice(10, 13), wheelSpeeds: d.slice(13, 17),
                friction: d.slice(17, 21), inputs: d.length === 21 ? null :
                    { steering: d[21], throttle: d[22], brake: d[23] } };
        },
    };
}

export async function createSampler(source, { rate, lag = 0, seed = 0, model = "ideal", mean = [0, 0, 0],
    stdev = [0, 0, 0], bias = 0, tau = 1, sigma = 0, walkRate = rate, maxVelocity = 1, maxAcceleration = 1 }) {
    const wasm = await instantiate(source);
    check([rate, lag, bias, tau, sigma, walkRate, maxVelocity, maxAcceleration].every(Number.isFinite));
    check(Number.isInteger(seed) && seed >= 0 && seed <= 0xffffffff);
    check(wasm.sampler_init(rate, lag, seed, ["ideal", "normal", "drift", "walk"].indexOf(model),
        ...vector(mean), ...vector(stdev), bias, tau, sigma, walkRate, maxVelocity, maxAcceleration));
    return {
        update(time, reading) {
            check(Number.isFinite(time));
            const count = wasm.sampler_update(time, ...vector(reading));
            if (count === 0) return null;
            const [timestamp, ...value] = geometryResult(wasm, count);
            return { time: timestamp, value };
        },
    };
}

function plasticResponse(wasm, count, expected = 64) {
    check(count === expected);
    const data = geometryResult(wasm, count);
    const result = {
        strain: data.subarray(0, 6), elastic: data.subarray(6, 12),
        plastic: data.subarray(12, 18), stress: data.subarray(18, 24),
        equivalentStress: data[24], yieldStress: data[25], elasticEnergy: data[26],
        dissipated: data[27], tangent: data.subarray(28, 64),
    };
    if (count === 67) {
        result.meanStress = data[64];
        result.radius = data[65];
        result.yieldFunction = data[66];
    }
    return result;
}

// Total engineering strain in xx, yy, zz, xy, yz, xz order. The tangent is
// the row-major 6x6 derivative of stress with respect to the supplied strain.
function materialPoint(wasm, initialize, update, state, expected, increment) {
    function reset() {
        check(initialize() === 1);
    }
    function evaluate(strain, commit, apply) {
        check(strain?.length === 6);
        writeVectors(wasm, wasm.mesh_values, strain);
        return plasticResponse(wasm, apply(commit), expected);
    }
    reset();
    const point = {
        trial: strain => evaluate(strain, false, update),
        update: strain => evaluate(strain, true, update),
        state: () => plasticResponse(wasm, state(), expected),
        reset,
    };
    if (increment) {
        // Add to the previous elastic strain. Results still report total strain and work.
        point.trialIncrement = delta => evaluate(delta, false, increment);
        point.updateIncrement = delta => evaluate(delta, true, increment);
    }
    return point;
}

export async function createVonMises(source, { young, poisson, elasticYield } = {}) {
    check([young, poisson, elasticYield].every(Number.isFinite));
    check(young > 0 && poisson > -1 && poisson < 0.5 && elasticYield > 0);
    const wasm = await instantiate(source);
    return materialPoint(wasm, () => wasm.plastic_new(young, poisson, elasticYield),
        wasm.plastic_update, wasm.plastic_state, 64, wasm.plastic_increment);
}

function checkCone(intercept, alpha, dilatancy) {
    check([intercept, alpha, dilatancy].every(Number.isFinite));
    check(intercept >= 0 && alpha >= dilatancy && dilatancy >= 0 && (intercept > 0 || alpha > 0));
}

// Supply either cone parameters or Mohr-Coulomb cohesion and angle in radians.
export async function createDruckerPrager(source, { young, poisson, intercept, alpha,
    cohesion, phi, inner, dilatancy = 0 } = {}) {
    check([young, poisson, dilatancy].every(Number.isFinite));
    check(young > 0 && poisson > -1 && poisson < 0.5 && dilatancy >= 0);
    const mohr = cohesion !== undefined || phi !== undefined;
    if (mohr) {
        check(intercept === undefined && alpha === undefined);
        check(Number.isFinite(cohesion) && cohesion >= 0 && Number.isFinite(phi) && phi >= 0 && phi < Math.PI / 2);
        check(inner === undefined || typeof inner === "boolean");
        // Rust checks dilatancy against the slope after converting the cone.
    } else {
        check(inner === undefined);
        checkCone(intercept, alpha, dilatancy);
    }
    const wasm = await instantiate(source);
    const initialize = mohr
        ? () => wasm.drucker_mohr(young, poisson, cohesion, phi, inner ?? true, dilatancy)
        : () => wasm.drucker_new(young, poisson, intercept, alpha, dilatancy);
    return materialPoint(wasm, initialize, wasm.drucker_update, wasm.drucker_state, 67);
}

function soilProperties({ kPhi = 2e6, kC = 0, n = 1.1, cohesion = 50,
    frictionDegrees = 20, janosi = 0.01, elastic = 5e7, damping = 0 } = {}) {
    const properties = [kPhi, kC, n, cohesion, frictionDegrees, janosi, elastic, damping];
    check(properties.every(Number.isFinite));
    return properties;
}

function scmSoilMapData(map) {
    check(map && typeof map === "object" && !Array.isArray(map));
    const { soils, indices } = map;
    check(Array.isArray(soils) && soils.length > 0 && soils.length <= 2 ** 18);
    check((Array.isArray(indices) || ArrayBuffer.isView(indices)) && indices.length > 0 && indices.length <= 2 ** 18);
    const start = 1 + 8 * soils.length;
    const data = new Float64Array(start + indices.length);
    data[0] = soils.length;
    for (let i = 0; i < soils.length; i++) {
        const soil = soils[i];
        check(soil && typeof soil === "object" && !Array.isArray(soil) && !ArrayBuffer.isView(soil));
        data.set(soilProperties(soil), 1 + 8 * i);
    }
    for (let i = 0; i < indices.length; i++) data[start + i] = index(indices[i], soils.length);
    return data;
}

function scmSurfaceResult(wasm, count) {
    check(count === 10);
    const [column, row, initialLevel, level, ...normals] = geometryResult(wasm, count);
    return { column, row, initialLevel, level, initialNormal: normals.slice(0, 3), normal: normals.slice(3) };
}

function appendTriangles(values, vertices, triangles) {
    for (const v of vertices) values.push(...vector(v));
    for (const face of triangles) {
        check(face?.length === 3);
        for (let j = 0; j < 3; j++) values.push(index(face[j], vertices.length));
    }
}

function indexedMesh(mesh, limit) {
    check(mesh && typeof mesh === "object" && !Array.isArray(mesh));
    const { positions, indices, vertices, triangles } = mesh;
    if (positions !== undefined || indices !== undefined) {
        // Parsed OBJ/STL surfaces already have flat position and index arrays.
        check(vertices === undefined && triangles === undefined);
        check([positions, indices].every(v => (Array.isArray(v) || ArrayBuffer.isView(v)) && v.length % 3 === 0));
        const nv = positions.length / 3, nt = indices.length / 3;
        check(nv >= 3 && nv <= limit && nt >= 1 && nt <= limit);
        return { nv, nt, data: [positions, indices] };
    }
    check(Array.isArray(vertices) && vertices.length >= 3 && vertices.length <= limit);
    check(Array.isArray(triangles) && triangles.length > 0 && triangles.length <= limit);
    const triples = [];
    appendTriangles(triples, vertices, triangles);
    return { nv: vertices.length, nt: triangles.length, data: [triples] };
}

function scmFrameData(wasm, frame) {
    check(typeof wasm.scm_reference_frame === "function" && typeof wasm.scm_world_surface === "function");
    check(frame && typeof frame === "object" && Object.prototype.toString.call(frame) === "[object Object]");
    check(Object.keys(frame).every(key => key === "position" || key === "rotation"));
    const { position = [0, 0, 0], rotation = [1, 0, 0, 0] } = frame;
    check(Array.isArray(position) || ArrayBuffer.isView(position));
    check(Array.isArray(rotation) || ArrayBuffer.isView(rotation));
    const q = vehicleRotation(rotation);
    check(Math.abs(Math.hypot(...q) - 1) <= 1e-10);
    // Negative marker distinguishes a frame from the positive soil palette size.
    return [-1, ...vector(position), ...q];
}

function scmBulldozingData(wasm, settings) {
    check(typeof wasm.scm_bulldozing === "function" && typeof wasm.scm_soil_movement === "function");
    check(settings && typeof settings === "object" && Object.prototype.toString.call(settings) === "[object Object]");
    const { erosionAngleDegrees = 40, flowFactor = 1.2, iterations = 3, propagations = 10, ...extra } = settings;
    check(Object.keys(extra).length === 0);
    check(Number.isFinite(erosionAngleDegrees) && erosionAngleDegrees >= 0 && erosionAngleDegrees < 90);
    check(Number.isFinite(flowFactor) && flowFactor >= 0);
    return [-2, erosionAngleDegrees, flowFactor, index(iterations, 17), index(propagations, 2 ** 18 + 1)];
}

function setScm(wasm, id, options) {
    if (options === null) {
        check(typeof wasm.scm_clear === "function" && wasm.scm_clear());
        return;
    }
    check(typeof wasm.scm_set === "function" && options && typeof options === "object");
    const { origin = [0, 0, 0], columns, rows, spacing, soil = {}, soilMap, bodies, heights, heightMap, terrainMesh } = options;
    const limit = 2 ** 18;
    check(Number.isFinite(spacing) && spacing > 0 && soil && typeof soil === "object" && !Array.isArray(soil));
    check(Array.isArray(bodies) && bodies.length > 0 && bodies.length <= limit);
    let terrain;
    if (terrainMesh !== undefined) {
        check(typeof wasm.scm_set_terrain_mesh === "function");
        check(options.origin === undefined && columns === undefined && rows === undefined);
        check(heights === undefined && heightMap === undefined);
        const geometry = indexedMesh(terrainMesh, limit);
        const { center = [0, 0, 0], baseHeight = -1000 } = terrainMesh;
        check(Number.isFinite(baseHeight));
        terrain = { ...geometry, center, baseHeight };
    } else {
        check([columns, rows].every(n => Number.isInteger(n) && n > 0) && columns * rows <= limit);
    }
    const header = [...vector(terrain ? terrain.center : origin), spacing, ...soilProperties(soil)];
    check(soilMap === undefined || typeof wasm.scm_set_soil_map === "function");
    const map = soilMap === undefined ? [] : scmSoilMapData(soilMap);
    const values = [];
    let vertexCount = 0, triangleCount = 0;
    for (const item of bodies) {
        const { body, mesh, material } = typeof item === "number" ? { body: item } : item ?? {};
        const handle = id(body);
        const { vertices = [], triangles = [], margin = 0 } = mesh ?? {};
        if (mesh !== undefined) {
            check(mesh && Array.isArray(vertices) && vertices.length >= 3);
            check(Array.isArray(triangles) && triangles.length > 0);
            vertexCount += vertices.length;
            triangleCount += triangles.length;
            check(vertexCount <= limit && triangleCount <= limit);
        }
        values.push(handle, vertices.length, triangles.length, margin, Number(material !== undefined));
        if (material !== undefined) {
            check(material && typeof material === "object" && !Array.isArray(material));
            values.push(material.cohesion, material.frictionDegrees, material.janosi, material.areaRatio);
        }
        appendTriangles(values, vertices, triangles);
    }
    if (options.referenceFrame !== undefined) values.push(...scmFrameData(wasm, options.referenceFrame));
    if (options.bulldozing !== undefined) values.push(...scmBulldozingData(wasm, options.bulldozing));
    // Heights are relative to local origin.z, with the lowest Y row first.
    // Grayscale image pixels start at the top left and are resampled by Rust.
    if (terrain) {
        writeVectors(wasm, wasm.mesh_values, header, ...terrain.data, values, map);
        check(wasm.scm_set_terrain_mesh(bodies.length, terrain.nv, terrain.nt, terrain.baseHeight));
    } else if (heights !== undefined) {
        check(heightMap === undefined && typeof wasm.scm_set_heights === "function");
        check((Array.isArray(heights) || ArrayBuffer.isView(heights)) && heights.length === columns * rows);
        writeVectors(wasm, wasm.mesh_values, header, values, map, heights);
        check(wasm.scm_set_heights(columns, rows, bodies.length));
    } else if (heightMap !== undefined) {
        check(typeof wasm.scm_set_height_map === "function" && columns >= 2 && rows >= 2);
        check(heightMap && typeof heightMap === "object" && !Array.isArray(heightMap));
        const { width, height, pixels, min, max } = heightMap;
        check([width, height].every(n => Number.isInteger(n) && n >= 2) && width * height <= 2 ** 24);
        check(Number.isFinite(min) && Number.isFinite(max) && min <= max);
        check(Array.isArray(pixels) || pixels instanceof Uint8Array || pixels instanceof Uint8ClampedArray);
        check(pixels.length === width * height);
        if (Array.isArray(pixels)) {
            for (let i = 0; i < pixels.length; i++) index(pixels[i], 256);
        }
        writeBytes(wasm, pixels);
        writeVectors(wasm, wasm.mesh_values, header, values, map);
        check(wasm.scm_set_height_map(columns, rows, bodies.length, width, height, min, max));
    } else {
        writeVectors(wasm, wasm.mesh_values, header, values, map);
        check(wasm.scm_set(columns, rows, bodies.length));
    }
}

export async function createSoilNode(source, options) {
    const wasm = await instantiate(source);
    const properties = soilProperties(options);
    return {
        step(dt, { sinkage, normalSpeed = 0, slipSpeed = 0, patchArea, patchPerimeter }) {
            const inputs = [sinkage, normalSpeed, slipSpeed, patchArea, patchPerimeter, dt];
            check(inputs.every(Number.isFinite));
            const [pressure, shear, elasticSinkage, plasticFlow, plasticSinkage, yieldPressure, shearDisplacement] =
                geometryResult(wasm, wasm.soil_step(...properties, ...inputs));
            return { pressure, shear, elasticSinkage, plasticFlow, plasticSinkage, yieldPressure, shearDisplacement };
        },
    };
}

function demMaterial(material) {
    check(material !== null && typeof material === "object");
    const values = [material.young, material.poisson, material.restitution];
    check(values.every(Number.isFinite));
    return values;
}

const demIntegrators = ["centeredDifference", "forwardEuler", "extendedTaylor", "chung"];

function demPlane(wasm, id) {
    check(wasm.dem_plane?.(id) === 13);
    const data = Array.from(geometryResult(wasm, 13));
    return { position: data.slice(0, 3), normal: data.slice(3, 6), velocity: data.slice(6, 9),
        spin: data[9], force: data.slice(10) };
}

function demCylinder(wasm, id) {
    check(wasm.dem_cylinder?.(id) === 12);
    const data = Array.from(geometryResult(wasm, 12));
    return { center: data.slice(0, 3), radius: data[3], outward: data[4] === 1,
        velocity: data.slice(5, 8), spin: data[8], force: data.slice(9) };
}

function demCone(wasm, id) {
    check(wasm.dem_cone?.(id) === 13);
    const data = Array.from(geometryResult(wasm, 13));
    return { tip: data.slice(0, 3), slope: data[3], hmin: data[4], hmax: data[5],
        outward: data[6] === 1, velocity: data.slice(7, 10), force: data.slice(10) };
}

function demSphere(wasm, id) {
    check(wasm.dem_sphere?.(id) === 19);
    const data = Array.from(geometryResult(wasm, 19));
    return { center: data.slice(0, 3), radius: data[3], mass: data[4], outward: data[5] === 1,
        fixed: data[6] === 1, velocity: data.slice(7, 10), angularVelocity: data.slice(10, 13),
        force: data.slice(13, 16), torque: data.slice(16) };
}

function demMesh(wasm, id) {
    check(wasm.dem_mesh?.(id) === 22);
    const data = Array.from(geometryResult(wasm, 22));
    return { mass: data[0], vertexCount: data[1], triangleCount: data[2],
        position: data.slice(3, 6), rotation: data.slice(6, 10), velocity: data.slice(10, 13),
        angularVelocity: data.slice(13, 16), force: data.slice(16, 19), torque: data.slice(19) };
}

function demMeshMotion(motion) {
    check(motion && typeof motion === "object" && !Array.isArray(motion));
    return { position: vector(motion.position), rotation: vehicleRotation(motion.rotation),
        velocity: vector(motion.velocity), angularVelocity: vector(motion.angularVelocity) };
}

function writeMeshMotion(wasm, motion, ...geometry) {
    writeVectors(wasm, wasm.mesh_values, motion.position, motion.rotation,
        motion.velocity, motion.angularVelocity, ...geometry);
}

function addDemMeshes(wasm, meshes, useGpu) {
    const gpuMeshes = [];
    let vertices = 0, triangles = 0;
    for (const [id, mesh] of meshes.entries()) {
        check(mesh && typeof mesh === "object" && !Array.isArray(mesh));
        const { positions, indices, mass, position = [0, 0, 0], rotation = [1, 0, 0, 0],
            velocity = [0, 0, 0], angularVelocity = [0, 0, 0] } = mesh;
        check(Number.isFinite(mass) && mass > 0);
        check([positions, indices].every(v => (Array.isArray(v) || ArrayBuffer.isView(v)) && v.length % 3 === 0));
        const nv = positions.length / 3, nt = indices.length / 3;
        vertices += nv;
        triangles += nt;
        check(nv >= 3 && nt >= 1 && vertices <= 12288 && triangles <= 4096);
        const motion = demMeshMotion({ position, rotation, velocity, angularVelocity });
        const xyz = Float64Array.from(positions, x => { check(Number.isFinite(x)); return x; });
        const faces = Uint32Array.from(indices, i => index(i, nv));
        writeMeshMotion(wasm, motion, xyz, faces);
        check(wasm.dem_add_mesh?.(nv, nt, mass) === id);
        if (useGpu) {
            const { position, rotation, velocity, angularVelocity } = demMesh(wasm, id);
            gpuMeshes.push({ positions: xyz, indices: faces, mass, position, rotation, velocity, angularVelocity });
        }
    }
    check((wasm.dem_mesh_count?.() ?? 0) === meshes.length);
    return gpuMeshes;
}

function addDemBoundaries(wasm, planes, cylinders, cones, spheres) {
    for (const [id, plane] of planes.entries()) {
        check(plane && typeof plane === "object" && !Array.isArray(plane));
        const { position, normal, velocity = [0, 0, 0], spin = 0 } = plane;
        check(Number.isFinite(spin));
        check(wasm.dem_add_plane?.(...vector(position), ...vector(normal), ...vector(velocity), spin) === id);
    }
    for (const [id, cylinder] of cylinders.entries()) {
        check(cylinder && typeof cylinder === "object" && !Array.isArray(cylinder));
        const { center, radius, outward = false, velocity = [0, 0, 0], spin = 0 } = cylinder;
        check(Number.isFinite(radius) && radius > 0 && typeof outward === "boolean" && Number.isFinite(spin));
        check(wasm.dem_add_cylinder?.(...vector(center), radius, outward, ...vector(velocity), spin) === id);
    }
    for (const [id, cone] of cones.entries()) {
        check(cone && typeof cone === "object" && !Array.isArray(cone));
        const { tip, slope, hmin, hmax, outward = false, velocity = [0, 0, 0] } = cone;
        check([slope, hmin, hmax].every(Number.isFinite) && slope !== 0 && hmin < hmax && typeof outward === "boolean");
        check(wasm.dem_add_cone?.(...vector(tip), slope, hmin, hmax, outward, ...vector(velocity)) === id);
    }
    for (const [id, sphere] of spheres.entries()) {
        check(sphere && typeof sphere === "object" && !Array.isArray(sphere));
        const { center, radius, mass, outward = false, fixed = false,
            velocity = [0, 0, 0], angularVelocity = [0, 0, 0] } = sphere;
        check(Number.isFinite(radius) && radius > 0 && Number.isFinite(mass) && mass > 0);
        check(typeof outward === "boolean" && typeof fixed === "boolean");
        check(wasm.dem_add_sphere?.(...vector(center), radius, mass, outward, fixed,
            ...vector(velocity), ...vector(angularVelocity)) === id);
    }
    check((wasm.dem_plane_count?.() ?? 0) === planes.length);
    check((wasm.dem_cylinder_count?.() ?? 0) === cylinders.length);
    check((wasm.dem_cone_count?.() ?? 0) === cones.length);
    check((wasm.dem_sphere_count?.() ?? 0) === spheres.length);
}

// The WebAssembly reference backend and the optional WebGPU backend share
// validation, particle order and a transactional asynchronous batch API.
export async function createDem(source, { radius, mass, stiffness, damping, gravity = [0, 0, -9.81],
    min, max, particles, planes = [], cylinders = [], cones = [], spheres = [], meshes = [],
    material, wallMaterial = material, friction, rollingResistance,
    cohesionRatio = 0, adhesionRatio = 0, integrator = "centeredDifference", backend = "wasm", device }) {
    const wasm = await instantiate(source);
    const method = demIntegrators.indexOf(integrator);
    check(method >= 0 && ["wasm", "webgpu"].includes(backend) && particles?.length > 0);
    check([planes, cylinders, cones, spheres, meshes].every(Array.isArray));
    check(planes.length + cylinders.length + cones.length + spheres.length + meshes.length <= 64);
    check([cohesionRatio, adhesionRatio].every(x => Number.isFinite(x) && x >= 0));
    if (material !== undefined) {
        // dem_init requires a positive stiffness until dem_material replaces the contact law.
        check(stiffness === undefined && damping === undefined);
        stiffness = 1;
    } else {
        check(wallMaterial === undefined);
    }
    if (damping === undefined) damping = 0;
    check([radius, mass, stiffness, damping].every(Number.isFinite));
    gravity = vector(gravity);
    min = vector(min);
    max = vector(max);
    check(wasm.dem_init(radius, mass, stiffness, damping, ...gravity, ...min, ...max));
    if (method !== 0) {
        check(typeof wasm.dem_integrator === "function" && wasm.dem_set_integrator?.(method));
    }
    let materialParameters;
    if (material !== undefined) {
        if (friction !== undefined) {
            check(Number.isFinite(friction?.coefficient));
            check(friction.stiffness === undefined && friction.damping === undefined);
            check(friction.mode === undefined || friction.mode === "multi");
        }
        const coefficient = friction?.coefficient ?? 0;
        const count = wasm.dem_material(...demMaterial(material), ...demMaterial(wallMaterial), coefficient);
        materialParameters = geometryResult(wasm, count);
        friction = { coefficient, mode: "multi" };
    } else if (friction !== undefined) {
        check(friction !== null && typeof friction === "object");
        const { coefficient, stiffness, damping, mode = "single" } = friction;
        check(mode === "single" || mode === "multi");
        check([coefficient, stiffness, damping].every(Number.isFinite));
        const configure = mode === "multi" ? wasm.dem_multi_friction : wasm.dem_friction;
        check(configure(coefficient, stiffness, damping));
        friction = { coefficient, stiffness, damping, mode };
    }
    if (rollingResistance !== undefined) {
        check(rollingResistance !== null && typeof rollingResistance === "object" && !Array.isArray(rollingResistance));
        const { pair = 0, wall = 0, mesh } = rollingResistance;
        check([pair, wall].every(value => Number.isFinite(value) && value >= 0));
        check(wasm.dem_rolling(pair, wall));
        if (mesh !== undefined) check(Number.isFinite(mesh) && mesh >= 0 && wasm.dem_mesh_rolling?.(mesh));
        rollingResistance = { pair, wall, mesh };
    }
    if (cohesionRatio || adhesionRatio) {
        check(typeof wasm.dem_attraction === "function" && wasm.dem_attraction(cohesionRatio, adhesionRatio));
    }
    addDemBoundaries(wasm, planes, cylinders, cones, spheres);
    const gpuMeshes = addDemMeshes(wasm, meshes, backend === "webgpu");
    const data = new Float64Array(particles.length * 6);
    const spins = backend === "webgpu" ? new Float64Array(particles.length * 3) : null;
    const fixed = backend === "webgpu" ? new Uint8Array(particles.length) : null;
    for (const [i, particle] of particles.entries()) {
        check(particle && typeof particle === "object");
        const { fixed: pinned = false } = particle;
        check(typeof pinned === "boolean");
        const p = vector(particle.position);
        const v = vector(particle.velocity ?? [0, 0, 0]);
        check(wasm.dem_add(...p, ...v));
        if (pinned) {
            check(typeof wasm.dem_is_fixed === "function" && wasm.dem_set_fixed?.(i, 1));
            if (fixed) fixed[i] = 1;
        }
        if (particle.angularVelocity !== undefined) {
            const spin = vector(particle.angularVelocity);
            check(wasm.dem_set_spin(i, ...spin));
            spins?.set(spin, i * 3);
        }
        data.set([...p, ...v], i * 6);
    }
    let gpu = null;
    if (backend === "webgpu") {
        // Snapshot Rust's validated geometry and normalized plane directions before awaiting the GPU.
        const shapes = (list, read) => list.map((_, id) => {
            const { force, torque, ...shape } = read(wasm, id);
            return shape;
        });
        const options = { radius, mass, stiffness, damping, gravity, min, max, friction, spins, rollingResistance,
            cohesionRatio, adhesionRatio, materialParameters, integrator: method, fixed,
            planes: shapes(planes, demPlane), cylinders: shapes(cylinders, demCylinder),
            cones: shapes(cones, demCone), spheres: shapes(spheres, demSphere), meshes: gpuMeshes };
        gpu = await (await import("./dem-gpu.mjs")).gpuSolver(options, data, device);
    }
    return demApi(wasm, gpu, data);
}

export async function resumeDem(source, bytes) {
    const wasm = await instantiate(source);
    const size = loadCheckpoint(wasm, 2, bytes);
    return demApi(wasm, null, size ? geometryResult(wasm, size) : new Float64Array());
}

function demApi(wasm, gpu, data) {
    const backend = gpu ? "webgpu" : "wasm";
    // Earlier modules supported only centered differences and free particles.
    const integrator = demIntegrators[wasm.dem_integrator?.() ?? 0];
    check(integrator !== undefined);
    const planeCount = wasm.dem_plane_count?.() ?? 0;
    const cylinderCount = wasm.dem_cylinder_count?.() ?? 0;
    const coneCount = wasm.dem_cone_count?.() ?? 0;
    const sphereCount = wasm.dem_sphere_count?.() ?? 0;
    const meshCount = wasm.dem_mesh_count?.() ?? 0;
    let time = wasm.dem_time(), busy = false, disposed = false;
    return {
        backend,
        get integrator() { return integrator; },
        get planeCount() { return planeCount; },
        plane(id) {
            index(id, planeCount);
            return gpu ? gpu.plane(id) : demPlane(wasm, id);
        },
        get cylinderCount() { return cylinderCount; },
        cylinder(id) {
            index(id, cylinderCount);
            return gpu ? gpu.cylinder(id) : demCylinder(wasm, id);
        },
        get coneCount() { return coneCount; },
        cone(id) {
            index(id, coneCount);
            return gpu ? gpu.cone(id) : demCone(wasm, id);
        },
        get sphereCount() { return sphereCount; },
        sphere(id) {
            index(id, sphereCount);
            return gpu ? gpu.sphere(id) : demSphere(wasm, id);
        },
        get meshCount() { return meshCount; },
        mesh(id) {
            index(id, meshCount);
            return gpu ? gpu.mesh(id) : demMesh(wasm, id);
        },
        setMeshMotion(id, values) {
            index(id, meshCount);
            const motion = demMeshMotion(values);
            check(!busy && !disposed);
            if (gpu) {
                // Match the native quaternion validation. Only the active
                // backend commits the new motion after all its checks pass.
                const length = Math.hypot(...motion.rotation);
                check(Number.isFinite(length) && length >= 2 ** -1022);
                if (Math.abs(length - 1) > 1e-14) motion.rotation = motion.rotation.map(x => x / length);
                gpu.setMeshMotion(id, motion);
            } else {
                writeMeshMotion(wasm, motion);
                check(wasm.dem_set_mesh_motion?.(id));
            }
        },
        get time() { return time; },
        isFixed(id) {
            index(id, data.length / 6);
            const flag = wasm.dem_is_fixed?.(id) ?? 0;
            check(flag === 0 || flag === 1);
            return flag === 1;
        },
        particle(id) {
            const start = 6 * index(id, data.length / 6);
            return { position: Array.from(data.slice(start, start + 3)), velocity: Array.from(data.slice(start + 3, start + 6)) };
        },
        // Current CPU state, independent of the last completed step's mesh reactions.
        meshContacts(particle, mesh) {
            check(!gpu && !busy && !disposed);
            const count = wasm.dem_mesh_contacts(index(particle, data.length / 6), index(mesh, meshCount));
            check(count >= 0);
            if (!count) return [];
            const d = geometryResult(wasm, 8 * count);
            const hits = [];
            for (let i = 0; i < d.length; i += 8) {
                hits.push({ face: d[i], overlap: d[i + 1], point: Array.from(d.subarray(i + 2, i + 5)),
                    normal: Array.from(d.subarray(i + 5, i + 8)) });
            }
            return hits;
        },
        particlesKineticEnergy() {
            check(!gpu && !busy && !disposed);
            const energy = wasm.dem_kinetic_energy();
            check(Number.isFinite(energy));
            return energy;
        },
        angularVelocity(id) {
            index(id, data.length / 6);
            return gpu ? gpu.angularVelocity(id) : Array.from(geometryResult(wasm, wasm.dem_spin(id)));
        },
        snapshot() { return data.slice(); },
        checkpoint() {
            check(!gpu && !busy && !disposed);
            return saveCheckpoint(wasm, 2);
        },
        wallForces() {
            return gpu ? gpu.wallForces() : geometryResult(wasm, wasm.dem_reactions());
        },
        async step(dt, steps = 1) {
            check(!busy && !disposed && Number.isInteger(steps) && steps >= 1 && steps <= 4096);
            check(Number.isFinite(dt) && dt > 0 && time + dt > time && Number.isFinite(time + dt * steps));
            busy = true;
            try {
                if (gpu) {
                    data = await gpu.run(dt, steps);
                    time += dt * steps;
                } else {
                    const size = wasm.dem_run(dt, steps);
                    // A native checkpoint can contain boundaries but no grains.
                    // In that case a successful step also returns zero scalars.
                    // Only an accepted batch can advance the solver clock.
                    const nextTime = wasm.dem_time();
                    check(nextTime > time && size === data.length);
                    if (size) data = geometryResult(wasm, size);
                    time = nextTime;
                }
            } finally {
                busy = false;
            }
        },
        dispose() {
            check(!busy);
            if (!disposed) gpu?.dispose();
            disposed = true;
        },
    };
}

export async function createSeatLogger(source, dt = 0.001) {
    const wasm = await instantiate(source);
    const reset = () => check(Number.isFinite(dt) && wasm.ride_init(dt));
    reset();
    return {
        reset,
        add(speed, acceleration) {
            check(Number.isFinite(speed));
            return Array.from(geometryResult(wasm, wasm.ride_sample(speed, ...vector(acceleration))));
        },
        metrics() {
            const d = Array.from(geometryResult(wasm, wasm.ride_metrics()));
            return { duration: d[0], meanSpeed: d[1], inputRms: d.slice(2, 5), weightedRms: d.slice(5, 8),
                combinedRms: d[8], crestFactor: d[9], vdv: d[10], severity: d[11], absorbedPower: d[12] };
        },
    };
}

const FILTER_KINDS = {
    integral: [0, "step", "ti"], derivative: [1, "step", "td"], pt1: [2, "step", "t1", "gain"],
    pd1: [3, "step", "td1", "gain"], pdt1: [4, "step", "td1", "t1", "kp"],
    lowpass: [5, "step", "poles", "fc"], highpass: [6, "step", "poles", "fc"],
    wk: [7, "step"], wd: [8, "step"], wf: [9, "step"], absorbedPower: [10, "step"],
    transition: [11, "step", "f4", "q4"], transitionF3: [12, "step", "f3", "f4", "q4"],
    upwardStep: [13, "step", "f5", "f6", "q5", "q6"], shockHorizontal: [14],
};
const FILTER_DEFAULTS = { ti: 1, td: 1, t1: 1, gain: 1, td1: 1, kp: 1 };

// ChFilters.h time-domain filters. `kind` names the class: integral, derivative,
// pt1, pd1, pdt1, lowpass, highpass (ChButterworth*), wk, wd, wf (ISO 2631-1),
// absorbedPower, transition, transitionF3, upwardStep (ISO 2631-1 stages) or
// shockHorizontal (ISO 2631-5 Wxy at 160 Hz). Parameters follow the C++ Config
// arguments by name; defaults are those of the C++ declarations.
export async function createFilter(source, kind, parameters = {}) {
    const spec = FILTER_KINDS[kind];
    check(spec && parameters && typeof parameters === "object" && !Array.isArray(parameters));
    check(Object.keys(parameters).every(k => spec.includes(k)));
    const values = spec.slice(1).map(k => parameters[k] ?? FILTER_DEFAULTS[k]);
    check(values.every(Number.isFinite));
    const wasm = await instantiate(source);
    check(wasm.filter_init && wasm.filter_init(spec[0], ...[...values, 0, 0, 0, 0, 0].slice(0, 5)));
    return {
        filter(u) {
            check(Number.isFinite(u));
            const y = wasm.filter_step(u);
            check(!Number.isNaN(y));
            return y;
        },
        reset() { check(wasm.filter_reset()); },
    };
}

export async function createRunningAverage(source, span) {
    check(Number.isInteger(span) && span > 0);
    const wasm = await instantiate(source);
    check(wasm.running_average_init && wasm.running_average_init(span));
    return {
        add(value) {
            check(Number.isFinite(value));
            return wasm.running_average_add(value);
        },
        stdDev: () => wasm.running_average_std(),
        reset() { check(wasm.running_average_reset()); },
    };
}

// ChMovingAverage: centered average over 2 * halfSpan + 1 points, shrinking at the ends.
export async function movingAverage(source, data, halfSpan) {
    check(Number.isInteger(halfSpan) && halfSpan >= 0 && data?.length > 0);
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, Array.from(data));
    return Array.from(geometryResult(wasm, wasm.moving_average_run(halfSpan)));
}

// ChISO2631_5_Wz on a 160 Hz series.
export async function weightVertical(source, data) {
    check(data?.length > 0);
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, Array.from(data));
    return Array.from(geometryResult(wasm, wasm.weight_vertical_run()));
}

// ChMotionFilterSecondOrder (order 2) and ChMotionFilterThirdOrder (order 3).
export async function createMotionFilter(source, { order, vmax, amax, jmax = 1, step }) {
    check(order === 2 || order === 3);
    check([vmax, amax, jmax, step].every(Number.isFinite));
    const wasm = await instantiate(source);
    check(wasm.motion_filter_init && wasm.motion_filter_init(order, vmax, amax, jmax, step));
    return {
        filter(position, velocity = 0, acceleration = 0) {
            check([position, velocity, acceleration].every(Number.isFinite));
            const d = geometryResult(wasm, wasm.motion_filter_step(position, velocity, acceleration));
            return { position: d[0], velocity: d[1], acceleration: d[2], jerk: d[3] };
        },
        reset() { check(wasm.motion_filter_reset()); },
    };
}

// ChISO2631_Shock_SeatCushionLogger. Samples are seat accelerations in m/s^2.
export async function createShockLogger(source, step = 0.001) {
    check(Number.isFinite(step));
    const wasm = await instantiate(source);
    check(wasm.shock_init && wasm.shock_init(step));
    return {
        add(acceleration) { check(wasm.shock_add(...vector(acceleration))); },
        reset() { check(wasm.shock_reset()); },
        duration: () => wasm.shock_duration(),
        se: () => wasm.shock_se(),
        legacyAz: () => wasm.shock_legacy_az(),
        weighted() {
            const n = wasm.shock_weighted();
            if (n === 0) return null;
            const d = Array.from(geometryResult(wasm, n)), m = n / 3;
            return [d.slice(0, m), d.slice(m, 2 * m), d.slice(2 * m)];
        },
    };
}

// Keep topology in its own instance so the solver can advance independently.
// Returned arrays are copies of the reference mesh.
export async function parseMesh(source, format, text, elements) {
    const kind = ["tetgen", "abaqus", "medit", "abaqus10", "abaqus10-straight"].indexOf(format);
    check(kind >= 0 && typeof text === "string");
    // TextEncoder would silently rename unpaired UTF-16 surrogates to U+FFFD.
    check(!/[\uD800-\uDFFF]/u.test(text));
    if (kind === 0) {
        check(!text.includes("\0") && typeof elements === "string" && !elements.includes("\0"));
        text += "\0" + elements;
    } else check(elements === undefined);
    const wasm = await geometryInput(source, text);
    // Each set name is a string within the mesh. A leading U+FEFF in a
    // name is data, so do not silently merge two distinct boundary sets.
    const decoder = new TextDecoder("utf-8", { ignoreBOM: true });
    const message = size => decoder.decode(new Uint8Array(wasm.memory.buffer, wasm.mesh_text() >>> 0, size));
    function result(count) {
        if (count < 0) throw new RangeError(message(-count));
        return count ? geometryResult(wasm, count) : new Float64Array();
    }
    const input = values => writeVectors(wasm, wasm.mesh_values, values);
    const data = result(wasm.mesh_parse(kind));
    const [n, nt, nf, ns] = data;
    let offset = 4;
    const take = size => {
        const block = data.subarray(offset, offset + size);
        offset += size;
        return block;
    };
    const rows = (values, width) => Array.from({ length: values.length / width },
        (_, i) => Array.from(values.subarray(i * width, (i + 1) * width)));
    const points = rows(take(n * 3), 3);
    const order = kind >= 3 ? 10 : 4;
    const faceSize = kind >= 3 ? 6 : 3;
    const tetrahedra = rows(take(nt * order), order);
    const triangles = rows(take(nf * 3), 3);
    const sets = new Map();
    for (let i = 0; i < ns; i++) {
        const [size, count] = take(2);
        sets.set(decoder.decode(Uint8Array.from(take(size))), Array.from(take(count)));
    }
    function faceInput(faces) {
        check(Array.isArray(faces));
        const values = [];
        for (const face of faces) {
            check(face?.length === faceSize);
            for (const id of face) values.push(index(id, n));
        }
        input(values);
    }
    return {
        points, tetrahedra, triangles, sets,
        boundary() { return rows(result(wasm.mesh_boundary()), faceSize); },
        pressureLoad(faces, pressure) {
            check(Number.isFinite(pressure));
            faceInput(faces);
            return rows(result(wasm.mesh_pressure(pressure)), 3);
        },
        surfaceFlux(faces, flux) {
            check(Number.isFinite(flux));
            faceInput(faces);
            return result(wasm.mesh_flux(flux));
        },
        // A world flux vector q contributes −q·n to inward power per unit area.
        // Reversing face winding changes the sign, unlike scalar surfaceFlux.
        directionalFlux(faces, flux) {
            faceInput(faces);
            return result(wasm.mesh_directional_flux(...vector(flux)));
        },
        // Integrate interpolated W/m³ to nodal watts for solveField.
        volumeSources(density) {
            check(nt > 0 && density?.length === n && typeof wasm.field_volume_sources === "function");
            input(density);
            return result(wasm.field_volume_sources());
        },
        // Outward watts from the physical temperature gradient in boundary()
        // order. Use solveField reactions for exact discrete heat balance.
        boundaryHeatFlow(temperature, conductivity) {
            check(nt > 0 && temperature?.length === n && Number.isFinite(conductivity)
                && conductivity > 0 && typeof wasm.field_boundary_heat_flow === "function");
            input(temperature);
            return result(wasm.field_boundary_heat_flow(conductivity));
        },
        solveField({ coefficient, capacity = 0, capacityMode = "consistent", prescribed = new Map(), sources,
                     previous, dt, tolerance = 1e-9, maxIterations = 5000 }) {
            check(nt > 0 && [coefficient, capacity, tolerance].every(Number.isFinite));
            check(coefficient > 0 && capacity >= 0 && tolerance > 0 && tolerance < 1);
            check(Number.isInteger(maxIterations) && maxIterations > 0 && maxIterations <= 0xffffffff);
            check(capacityMode === "consistent" || (capacityMode === "lumped" && capacity > 0 && order === 4));
            const transient = previous !== undefined;
            if (transient) {
                check(capacity > 0 && previous?.length === n && Number.isFinite(dt) && dt > 0);
            } else check(dt === undefined);
            check(prescribed instanceof Map);
            const data = new Float64Array(n * (transient ? 4 : 3));
            for (const [i, value] of prescribed) {
                check(Number.isFinite(value));
                data[index(i, n)] = 1;
                data[n + i] = value;
            }
            if (sources !== undefined) {
                check(sources?.length === n && Array.from(sources).every(Number.isFinite));
                data.set(sources, 2 * n);
            }
            if (transient) {
                check(Array.from(previous).every(Number.isFinite));
                data.set(previous, 3 * n);
            }
            input(data);
            const solved = result(capacity > 0
                ? wasm.field_thermal(coefficient, capacity, dt ?? 0, tolerance, maxIterations, +(capacityMode === "lumped"))
                : wasm.field_solve(coefficient, capacity, dt ?? 0, tolerance, maxIterations));
            const solution = {
                energy: solved[0], values: solved.subarray(1, n + 1),
                reactions: solved.subarray(n + 1, 2 * n + 1),
            };
            if (capacity > 0) solution.thermalEnergy = solved[2 * n + 1];
            return solution;
        },
        // Backward Euler on a shared linear tetrahedral mesh. Reuse the
        // returned state as previous. Reactions and flux use SI units.
        // Stress is mean PK2 in Chrono order [xx, yy, zz, yz, xz, xy].
        stepThermoelastic({ density, young, poisson, expansion, referenceTemperature,
            conductivity, specificHeat, dt, previous, fixed = [], prescribed = new Map(),
            heat, forces, tolerance = 1e-9, maxIterations = 40 } = {}) {
            check(order === 4 && nt > 0 && nt <= 16384 && n <= 4096);
            const args = [density, young, poisson, expansion, referenceTemperature,
                conductivity, specificHeat, dt, tolerance];
            check(args.every(Number.isFinite) && Number.isInteger(maxIterations)
                && maxIterations > 0 && maxIterations <= 256);
            check(previous?.temperature?.length === n && prescribed instanceof Map && Array.isArray(fixed));
            const data = new Float64Array(14 * n);
            for (const id of fixed) {
                const flag = 14 * index(id, n) + 7;
                check(!data[flag]);
                data[flag] = 1;
            }
            for (const [id, value] of prescribed) {
                const offset = 14 * index(id, n);
                check(Number.isFinite(value));
                data[offset + 8] = 1;
                data[offset + 9] = value;
            }
            check(heat === undefined || heat?.length === n);
            for (let i = 0; i < n; ++i) {
                const t = previous.temperature[i], q = heat === undefined ? 0 : heat[i];
                check(Number.isFinite(t) && Number.isFinite(q));
                data[14 * i] = t;
                data[14 * i + 10] = q;
            }
            for (const [field, start] of [[previous.displacement, 1], [previous.velocity, 4], [forces, 11]]) {
                if (field === undefined) continue;
                check(field?.length === n);
                for (let i = 0; i < n; ++i) data.set(vector(field[i]), 14 * i + start);
            }
            input(data);
            const values = result(wasm.mesh_thermoelastic(...args, maxIterations));
            const group = (start, end, width = 3) => rows(values.subarray(start, end), width);
            return { iterations: values[0],
                state: {
                    temperature: values.subarray(1, n + 1),
                    displacement: group(2*n + 1, 5*n + 1),
                    velocity: group(5*n + 1, 8*n + 1)
                },
                heatReactions: values.subarray(n + 1, 2*n + 1),
                reactions: group(8*n + 1, 11*n + 1),
                flux: group(11*n + 1, 11*n + 3*nt + 1),
                stress: group(11*n + 3*nt + 1, values.length, 6)
            };
        },
        solveElectrostatics({ permittivity, electrodes, tolerance = 1e-9, maxIterations = 5000 } = {}) {
            check(nt > 0 && Number.isFinite(permittivity) && permittivity > 0);
            check(Number.isFinite(tolerance) && tolerance > 0 && tolerance < 1);
            check(Number.isInteger(maxIterations) && maxIterations > 0 && maxIterations <= 0xffffffff);
            check(electrodes instanceof Map && electrodes.size > 0);
            const names = Array.from(electrodes.keys());
            check(names.every(name => typeof name === "string" && name.length && !/[\0\uD800-\uDFFF]/u.test(name)));
            writeText(wasm, names.join("\0"));
            input(Array.from(electrodes.values()));
            const solved = result(wasm.field_electrostatics(permittivity, tolerance, maxIterations));
            const start = 1 + names.length;
            const charges = new Map(names.map((name, i) => [name, solved[i + 1]]));
            return {
                values: solved.subarray(start, start + n),
                reactions: solved.subarray(start + n, start + 2 * n),
                charges, energy: solved[0],
                electricField: rows(solved.subarray(start + 2 * n), 3),
            };
        },
        gradients(values, bary = [0.25, 0.25, 0.25, 0.25]) {
            check(nt > 0 && values?.length === n && bary?.length === 4 && Array.from(bary).every(Number.isFinite));
            input(values);
            return rows(result(wasm.field_gradients(...bary)), 3);
        },
        fieldVtk(values, scalar, vectorName, scale = -1) {
            check(nt > 0 && values?.length === n && Number.isFinite(scale));
            check([scalar, vectorName].every(name => typeof name === "string" && !name.includes("\0")));
            writeText(wasm, scalar + "\0" + vectorName);
            input(values);
            const size = wasm.field_vtk(scale);
            if (size < 0) throw new RangeError(message(-size));
            return message(size);
        },
        // Complex nodal loads and displacements use the same XYZ order as points.
        solveHarmonic({ young, poisson, density, frequency, alpha = 0, beta = 0,
            fixed, loads, imaginaryLoads, maxEntries = 1000000 } = {}) {
            const params = [young, poisson, density, frequency, alpha, beta];
            check(nt > 0 && params.every(Number.isFinite));
            check(young > 0 && density > 0 && poisson > -1 && poisson < 0.5);
            check(frequency >= 0 && alpha >= 0 && beta >= 0);
            check(Number.isInteger(maxEntries) && maxEntries > 0 && maxEntries <= 1000000);
            check(fixed?.length > 0 && loads?.length === n);
            check(imaginaryLoads === undefined || imaginaryLoads?.length === n);
            const values = new Float64Array(n * 7);
            let free = n;
            for (const id of fixed) {
                const k = 7 * index(id, n);
                if (!values[k]) free--;
                values[k] = 1;
            }
            check(free > 0 && 3 * free <= 50000);
            for (let i = 0; i < n; i++) {
                values.set(vector(loads[i]), 7 * i + 1);
                if (imaginaryLoads !== undefined) values.set(vector(imaginaryLoads[i]), 7 * i + 4);
            }
            input(values);
            const solved = result(wasm.mesh_harmonic(...params, maxEntries));
            check(solved.length === 6 * n);
            return { real: rows(solved.subarray(0, 3 * n), 3), imaginary: rows(solved.subarray(3 * n), 3) };
        },
        ...(order === 10 ? {
            solveStatic({ young, poisson, fixed, loads, tolerance = 1e-9, maxIterations = 5000 }) {
                check([young, poisson, tolerance].every(Number.isFinite) && tolerance > 0 && tolerance < 1);
                check(Number.isInteger(maxIterations) && maxIterations > 0 && maxIterations <= 0xffffffff);
                check(fixed?.length > 0 && loads?.length === n);
                const values = new Float64Array(n * 4);
                for (const id of fixed) values[4 * index(id, n)] = 1;
                for (let i = 0; i < n; i++) values.set(vector(loads[i]), 4 * i + 1);
                input(values);
                return rows(result(wasm.quadratic_static(young, poisson, tolerance, maxIterations)), 3);
            },
        } : {}),
        vtk({ displacement, scalar } = {}) {
            const values = [];
            if (displacement !== undefined) {
                check(displacement?.length === n);
                for (const v of displacement) values.push(...vector(v));
            }
            if (scalar !== undefined) {
                check(scalar?.values?.length === n);
                writeText(wasm, scalar.name);
                for (const v of scalar.values) values.push(v);
            }
            input(values);
            const size = wasm.mesh_vtk(displacement !== undefined, scalar !== undefined);
            if (size < 0) throw new RangeError(message(-size));
            return message(size);
        },
    };
}

// After setup the model is immutable. Each JS evaluation retains its own
// coordinates so a later forward() cannot change an earlier Jacobian.
// meshSweepRadii maps link names to radii in metres for mesh-mesh contact.
export async function parseUrdf(source, text, assets = new Map(), options = {}) {
    check(assets instanceof Map);
    check(options && Object.prototype.toString.call(options) === "[object Object]");
    check(Object.keys(options).every(key => key === "meshSweepRadii"));
    const { meshSweepRadii = new Map() } = options;
    check(meshSweepRadii instanceof Map);
    const wasm = await geometryInput(source, text);
    const decode = length => new TextDecoder().decode(
        new Uint8Array(wasm.memory.buffer, wasm.urdf_text() >>> 0, length));
    const result = size => {
        if (size < 0) throw new RangeError(decode(-size));
        return size ? geometryResult(wasm, size) : new Float64Array();
    };
    const data = result(wasm.urdf_parse());
    const [nameBytes, n, rootIndex] = data;
    const names = decode(nameBytes).split("\0");
    const linkNames = names.slice(1, 1 + n);
    // A rooted tree has n-1 joints. Mesh filenames follow in collider order.
    const jointNames = names.slice(1 + n, 2 * n);
    let meshName = 2 * n;
    const meshes = new Map();
    const indices = names => new Map(names.map((name, i) => [name, i]));
    const linkIndex = indices(linkNames), jointIndex = indices(jointNames);
    const frame = (v, k) => ({
        position: Array.from(v.subarray(k, k + 3)),
        rotation: Array.from(v.subarray(k + 3, k + 7)),
    });
    const links = new Map(linkNames.map((name, i) => [name, { mass: data[3 + i], collisions: [] }]));
    for (let k = 3 + n + 19 * jointNames.length; k < data.length; k += 12) {
        const kind = ["unsupported", "sphere", "box", "cylinder", "mesh"][data[k + 8]];
        const shape = { kind, origin: frame(data, k + 1) };
        if (kind === "box") shape.size = Array.from(data.subarray(k + 9, k + 12));
        if (kind === "sphere" || kind === "cylinder") shape.radius = data[k + 9];
        if (kind === "cylinder") shape.length = data[k + 10];
        const collisions = links.get(linkNames[data[k]]).collisions;
        if (kind === "mesh") {
            shape.filename = names[meshName++];
            shape.scale = Array.from(data.subarray(k + 9, k + 12));
            shape.vertexCount = 0;
            shape.sweepRadius = 0;
            if (!meshes.has(shape.filename)) {
                meshes.set(shape.filename, { link: data[k], collider: collisions.length, shapes: [] });
            }
            meshes.get(shape.filename).shapes.push(shape);
        }
        collisions.push(shape);
    }
    for (const [filename, asset] of assets) {
        const entry = meshes.get(filename);
        if (!entry) throw new RangeError("Unknown URDF collision mesh " + filename);
        const extension = filename.toLowerCase();
        const format = extension.endsWith(".obj") ? 0 : extension.endsWith(".stl") ? 1
            : extension.endsWith(".dae") ? 2 : -1;
        if (format < 0) throw new RangeError("Expected OBJ, STL or DAE for " + filename);
        writeSurface(wasm, asset);
        const count = wasm.urdf_attach_mesh(entry.link, entry.collider, format);
        if (count < 0) throw new RangeError(filename + " " + decode(-count));
        for (const shape of entry.shapes) shape.vertexCount = count;
    }
    for (const [name, radius] of meshSweepRadii) {
        check(typeof name === "string");
        if (!linkIndex.has(name)) throw new RangeError("Unknown mesh sweep link " + name);
        check(Number.isFinite(radius) && radius >= 0);
        check(typeof wasm.urdf_set_mesh_sweep_radius === "function");
        result(wasm.urdf_set_mesh_sweep_radius(linkIndex.get(name), radius));
        for (const shape of links.get(name).collisions) {
            if (shape.kind === "mesh") shape.sweepRadius = radius;
        }
    }
    function plane(ground) {
        check(ground && typeof ground === "object");
        const { height = 0, stiffness, damping = 0, friction = 0, slipSpeed = 0.01 } = ground;
        const parameters = [height, stiffness, damping, friction, slipSpeed];
        check(parameters.every(Number.isFinite));
        return parameters;
    }
    const joints = new Map(jointNames.map((name, i) => {
        const k = 3 + n + 19 * i;
        const kind = ["fixed", "continuous", "revolute", "prismatic"][data[k]];
        return [name, {
            kind, parent: linkNames[data[k + 1]], child: linkNames[data[k + 2]],
            axis: Array.from(data.subarray(k + 3, k + 6)),
            limits: data[k] >= 2 ? [data[k + 6], data[k + 7]] : null,
            effort: data[k + 8] < 0 ? null : data[k + 8],
            velocity: data[k + 9] < 0 ? null : data[k + 9],
            damping: data[k + 10], friction: data[k + 11], origin: frame(data, k + 12),
        }];
    }));
    function jointValues(entries) {
        check(entries instanceof Map);
        const values = new Float64Array(jointNames.length);
        for (const [name, value] of entries) {
            if (!jointIndex.has(name)) throw new RangeError("Unknown joint " + name);
            check(Number.isFinite(value));
            values[jointIndex.get(name)] = value;
        }
        return values;
    }
    return {
        name: names[0], root: linkNames[rootIndex], links, joints,
        // With meshes enabled, facing mesh pairs require a positive radius
        // on at least one link. Explicit unswept mesh pairs are rejected.
        selfPairs(options = {}) {
            check(options && typeof options === "object" && !Array.isArray(options));
            const { meshes = false } = options;
            check(typeof meshes === "boolean");
            const pairs = meshes ? wasm.urdf_self_pairs_with_meshes : wasm.urdf_self_pairs;
            check(typeof pairs === "function");
            const ids = result(pairs());
            return Array.from({ length: ids.length / 2 }, (_, i) =>
                [linkNames[ids[2 * i]], linkNames[ids[2 * i + 1]]]);
        },
        forward(q = new Map(), { position = [0, 0, 0], rotation = [1, 0, 0, 0] } = {}) {
            check(rotation?.length === 4 && Array.from(rotation).every(Number.isFinite));
            const coords = new Float64Array(7 + jointNames.length);
            coords.set(vector(position));
            coords.set(rotation, 3);
            coords.set(jointValues(q), 7);
            function restore() {
                new Float64Array(wasm.memory.buffer, wasm.urdf_coords() >>> 0, coords.length).set(coords);
            }
            function evaluate(link, point) {
                restore();
                return result(wasm.urdf_evaluate(link, ...point));
            }
            function prepare(velocity = new Map(), input = new Map(), gravity = [0, 0, -9.81]) {
                const speed = jointValues(velocity), load = jointValues(input), g = vector(gravity);
                restore();
                const ptr = wasm.urdf_rates() >>> 0;
                const rates = new Float64Array(wasm.memory.buffer, ptr, 2 * jointNames.length);
                rates.set(speed);
                rates.set(load, jointNames.length);
                return g;
            }
            function internal(mode, dt, config, g, v = [0, 0, 0], w = [0, 0, 0], ground = null) {
                check(config && typeof config === "object");
                const { pairs, stiffness, damping = 0, friction = 0, slipSpeed = 0.01 } = config;
                check(Array.isArray(pairs) && pairs.length <= 250000);
                check([stiffness, damping, friction, slipSpeed].every(Number.isFinite));
                const ptr = wasm.urdf_pairs(pairs.length) >>> 0;
                check(ptr);
                const ids = new Uint32Array(wasm.memory.buffer, ptr, pairs.length * 2);
                for (let i = 0; i < pairs.length; i++) {
                    const pair = pairs[i];
                    check(Array.isArray(pair) && pair.length === 2);
                    for (let j = 0; j < 2; j++) {
                        if (!linkIndex.has(pair[j])) throw new RangeError("Unknown link " + pair[j]);
                        ids[2 * i + j] = linkIndex.get(pair[j]);
                    }
                }
                return result(wasm.urdf_self(mode, dt, ...g, ...v, ...w, stiffness, damping,
                    friction, slipSpeed, ...(ground ?? [0, 0, 0, 0, 0])));
            }
            function jointMap(values, offset = 0) {
                return new Map(jointNames.map((name, i) => [name, values[offset + i]]));
            }
            function dynamics(mode, velocity, input, gravity) {
                return jointMap(result(wasm.urdf_dynamics(mode, ...prepare(velocity, input, gravity))));
            }
            const values = evaluate(-1, [0, 0, 0]);
            return {
                poses: new Map(linkNames.map((name, i) => [name, frame(values, 13 + i * 7)])),
                mass: values[0],
                com: values[0] ? Array.from(values.subarray(1, 4)) : null,
                inertia: values[0] ? Array.from(values.subarray(4, 13)) : null,
                massMatrix() {
                    restore();
                    return result(wasm.urdf_dynamics(0, 0, 0, 0));
                },
                floatingMassMatrix() {
                    restore();
                    return result(wasm.urdf_dynamics(5, 0, 0, 0));
                },
                inverseDynamics({ velocity, acceleration, gravity } = {}) {
                    return dynamics(1, velocity, acceleration, gravity);
                },
                accelerations({ velocity, effort, gravity } = {}) {
                    return dynamics(2, velocity, effort, gravity);
                },
                passiveEffort(velocity) {
                    return dynamics(3, velocity);
                },
                selfLoads({ velocity, selfContact } = {}) {
                    const loads = internal(0, 0, selfContact, prepare(velocity));
                    return { contacts: loads[0], maxDepth: loads[1], effort: jointMap(loads, 2) };
                },
                step(dt, { velocity, effort, gravity, selfContact } = {}) {
                    check(Number.isFinite(dt) && dt > 0);
                    const g = prepare(velocity, effort, gravity);
                    const next = selfContact === undefined ? result(wasm.urdf_step(dt, ...g))
                        : internal(1, dt, selfContact, g);
                    return { position: jointMap(next), velocity: jointMap(next, jointNames.length) };
                },
                groundLoads({ velocity, linear = [0, 0, 0], angular = [0, 0, 0], ground } = {}) {
                    const v = vector(linear), w = vector(angular), parameters = plane(ground);
                    const loads = result(wasm.urdf_ground(0, ...prepare(velocity), ...v, ...w, ...parameters));
                    return {
                        contacts: loads[0], maxDepth: loads[1],
                        force: Array.from(loads.subarray(2, 5)),
                        torque: Array.from(loads.subarray(5, 8)),
                        effort: jointMap(loads, 8),
                    };
                },
                stepFloating(dt, { velocity, effort, gravity, linear = [0, 0, 0], angular = [0, 0, 0], ground, selfContact } = {}) {
                    check(Number.isFinite(dt) && dt > 0);
                    const v = vector(linear), w = vector(angular);
                    const parameters = ground === undefined ? null : plane(ground);
                    const g = prepare(velocity, effort, gravity);
                    let next;
                    if (selfContact !== undefined) {
                        next = internal(parameters ? 3 : 2, dt, selfContact, g, v, w, parameters);
                    } else {
                        next = result(parameters
                            ? wasm.urdf_ground(dt, ...g, ...v, ...w, ...parameters)
                            : wasm.urdf_step_floating(dt, ...g, ...v, ...w));
                    }
                    return {
                        root: frame(next, 0),
                        linear: Array.from(next.subarray(7, 10)),
                        angular: Array.from(next.subarray(10, 13)),
                        position: jointMap(next, 13),
                        velocity: jointMap(next, 13 + jointNames.length),
                    };
                },
                energy({ velocity, gravity } = {}) {
                    const [kinetic, potential] = result(wasm.urdf_dynamics(4, ...prepare(velocity, undefined, gravity)));
                    return { kinetic, potential };
                },
                jacobian(name, point = [0, 0, 0]) {
                    if (!linkIndex.has(name)) throw new RangeError("Unknown link " + name);
                    const columns = evaluate(linkIndex.get(name), vector(point));
                    return new Map(jointNames.map((joint, i) =>
                        [joint, Array.from(columns.subarray(6 * i, 6 * i + 6))]));
                },
            };
        },
    };
}

function hydraulicInput(wasm) {
    const ptr = wasm.hydraulic_input() >>> 0;
    return new Float64Array(wasm.memory.buffer, ptr, 34);
}

// Shared PARAMS layout: 22 model parameters, initial spool and three pressures.
function hydraulicConfig(wasm, config) {
    const defaults = geometryResult(wasm, wasm.hydraulic_query(3));
    const { pump = defaults[0], tank = defaults[1], oilBulk = defaults[2],
        hoseBulk = defaults[3], cylinderBulk = defaults[4], hoses = defaults.slice(5, 8),
        cylinder = {}, valve = {}, throttle = false, spool = defaults[22],
        pressure = defaults.subarray(23, 26) } = config;
    check(typeof throttle === "boolean" || (throttle && typeof throttle === "object"));
    const { pistonDiameter = defaults[8], rodDiameter = defaults[9],
        lengths = defaults.slice(10, 12) } = cylinder;
    const { limit = defaults[12], deadZone = defaults[13], frequency = defaults[14],
        nominalFlow = defaults[15], nominalDrop = defaults[16] } = valve;
    const throttleConfig = typeof throttle === "object" ? throttle : {};
    const { diameter = defaults[18], density = defaults[19], limit: throttleLimit = defaults[20],
        discharge = defaults[21] } = throttleConfig;
    check(lengths?.length === 2);
    const params = [pump, tank, oilBulk, hoseBulk, cylinderBulk, ...vector(hoses),
        pistonDiameter, rodDiameter, lengths[0], lengths[1], limit, deadZone, frequency,
        nominalFlow, nominalDrop, Number(Boolean(throttle)), diameter, density, throttleLimit, discharge,
        spool, ...vector(pressure)];
    check(params.every(Number.isFinite));
    return params;
}

// Prescribed cylinder speed or a translating mass coupled at each RK4 stage.
export async function createHydraulic(source, config = {}) {
    const wasm = await instantiate(source);
    const params = hydraulicConfig(wasm, config);

    function query(mode, state, command, dt, load) {
        const { spool, pressure, stroke, speed } = state;
        const args = [spool, ...vector(pressure), stroke, speed, command, dt];
        if (load !== undefined) {
            const { mass, force = 0, stiffness = 0, damping = 0 } = load;
            args.push(mass, force, stiffness, damping);
        }
        check(args.every(Number.isFinite));
        const input = hydraulicInput(wasm);
        input.set(params);
        input.set(args, 22);
        const n = wasm.hydraulic_query(mode);
        if (n < 0) {
            const offset = wasm.diagnostic_buffer() >>> 0;
            throw new RangeError(new TextDecoder().decode(new Uint8Array(wasm.memory.buffer, offset, -n)));
        }
        return geometryResult(wasm, n);
    }

    function initial() {
        return { spool: params[22], pressure: params.slice(23, 26), stroke: 0, speed: 0 };
    }
    query(0, initial(), 0, 0);
    return {
        initial,
        evaluate(state, command = 0) {
            const values = query(0, state, command, 0);
            return { force: values[0], flows: Array.from(values.slice(1, 3)),
                throttleFlow: values[3], spoolRate: values[4], pressureRates: Array.from(values.slice(5)) };
        },
        step(state, command, dt, load) {
            const values = query(load === undefined ? 1 : 2, state, command, dt, load);
            return { spool: values[0], pressure: Array.from(values.slice(1, 4)), stroke: values[4], speed: values[5] };
        },
    };
}

// Evaluate local weights and derivatives with respect to the knot parameter.
// The endpoint polynomials extend beyond the natural knot domain.
export async function createBSplineBasis(source, { degree, count, knots } = {}) {
    check(Number.isInteger(degree) && degree >= 0 && degree <= 128 &&
        Number.isInteger(count) && count > degree && count <= 1000000);
    if (knots !== undefined) {
        check((Array.isArray(knots) || ArrayBuffer.isView(knots)) && knots.length === count + degree + 1);
    }
    const wasm = await instantiate(source);
    if (knots !== undefined) writeVectors(wasm, wasm.mesh_values, knots);
    check(wasm.bspline_basis_init(degree, count));
    return {
        evaluate(u, derivatives = 0) {
            check(Number.isFinite(u) && Number.isInteger(derivatives) && derivatives >= 0 && derivatives <= 1024);
            const result = geometryResult(wasm, wasm.bspline_basis_evaluate(u, derivatives));
            const width = degree + 1;
            const rows = Array.from({ length: derivatives + 1 }, (_, i) =>
                Array.from(result.subarray(1 + i * width, 1 + (i + 1) * width)));
            return { first: result[0], rows };
        },
    };
}

// Gauss quadrature for finite scalars, vectors and rectangular matrices.
// Copy each rule once so callbacks can safely evaluate nested integrals.
// The table methods return fresh rows. Simplex weights sum to one in these
// tables, with the reference area or volume applied during integration.
export async function createQuadrature(source) {
    const wasm = await instantiate(source);
    const rules = new Map();
    function rule(kind, order) {
        check(Number.isInteger(order) && order >= 1 && order <= (kind === 1 ? 64 : 5));
        const key = kind * 100 + order;
        if (!rules.has(key)) {
            const read = wasm.quadrature_table ?? wasm.quadrature_rule;
            const data = geometryResult(wasm, read(kind, order));
            // Earlier Wasm modules return simplex weights including area or volume.
            if (!wasm.quadrature_table && kind !== 1)
                for (let i = kind; i < data.length; i += kind + 1) data[i] *= kind === 2 ? 2 : 6;
            rules.set(key, data);
        }
        return rules.get(key);
    }
    function table(kind, order) {
        const data = rule(kind, order);
        const rows = [];
        for (let i = 0; i < data.length; i += kind + 1) {
            rows.push(Array.from(data.subarray(i, i + kind + 1)));
        }
        return rows;
    }
    function finite(value) {
        check(Number.isFinite(value));
        return value;
    }
    function size(value) {
        check((Array.isArray(value) || ArrayBuffer.isView(value)) && value.length > 0);
        return value.length;
    }
    // Own the accumulator, so an integrand can reuse its output buffer.
    function add(sum, value, weight) {
        if (typeof value === "number") {
            check(sum === undefined || typeof sum === "number");
            return finite((sum ?? 0) + weight * value);
        }
        const n = size(value);
        const matrix = typeof value[0] !== "number";
        const m = matrix ? size(value[0]) : 0;
        const first = sum === undefined;
        if (first) sum = [];
        else check(sum.length === n && Array.isArray(sum[0]) === matrix);
        for (let i = 0; i < n; ++i) {
            const sample = value[i];
            if (!matrix) sum[i] = finite((sum[i] ?? 0) + weight * finite(sample));
            else {
                check(size(sample) === m);
                const row = sum[i] ??= [];
                check(first || row.length === m);
                for (let j = 0; j < m; ++j)
                    row[j] = finite((row[j] ?? 0) + weight * finite(sample[j]));
            }
        }
        return sum;
    }
    function box(order, bounds, f) {
        const points = rule(1, order);
        const intervals = bounds.map(pair => {
            check(pair?.length === 2);
            const a = finite(pair[0]), b = finite(pair[1]);
            return [a / 2 + b / 2, b / 2 - a / 2];
        });
        const args = [];
        function integrate(axis) {
            const [mid, half] = intervals[axis];
            let sum;
            for (let i = 0; i < points.length; i += 2) {
                args[axis] = mid + half * points[i];
                const value = axis + 1 === intervals.length ? f(...args) : integrate(axis + 1);
                sum = add(sum, value, points[i + 1]);
            }
            return add(undefined, sum, half);
        }
        return integrate(0);
    }
    function simplex(dim, order, f) {
        const points = rule(dim, order);
        let sum;
        for (let i = 0; i < points.length; i += dim + 1) {
            sum = add(sum, f(...points.subarray(i, i + dim)), points[i + dim] / (dim === 2 ? 2 : 6));
        }
        return sum;
    }
    return {
        lineRules(first = 1, last = 10) {
            check(Number.isInteger(first) && Number.isInteger(last) && first >= 1 && first <= last && last <= 64);
            return Array.from({ length: last - first + 1 }, (_, i) => table(1, first + i));
        },
        printTables(first = 1, last = 10) {
            check(Number.isInteger(first) && Number.isInteger(last) && first >= 1 && first <= last && last <= 64);
            return pathString(wasm, wasm.quadrature_report(first, last));
        },
        lineRule: order => table(1, order),
        triangleRule: order => table(2, order),
        tetrahedronRule: order => table(3, order),
        integrate1D: (order, a, b, f) => box(order, [[a, b]], f),
        integrate2D: (order, x, y, f) => box(order, [x, y], f),
        integrate3D: (order, x, y, z, f) => box(order, [x, y, z], f),
        triangle: (order, f) => simplex(2, order, f),
        tetrahedron: (order, f) => simplex(3, order, f)
    };
}

// ChCubicSpline uses the left parameter for a prescribed right second
// derivative. Choose independent: true to use the right parameter instead.
export async function createCubicSpline(source, knots, values, options = {}) {
    const record = obj => obj !== null && typeof obj === "object" &&
        [Object.prototype, null].includes(Object.getPrototypeOf(obj));
    const boundary = (side, update = false) => {
        if (side === undefined) return [0, 0];
        check(record(side) && Object.keys(side).every(k => k === "type" || k === "value"));
        if (side.type === "default") {
            if (side.value === undefined) return [0, 0];
            // SetLeftBC retains the numeric argument even for DEFAULT_BC.
            check(update && Number.isFinite(side.value));
            return [0, side.value];
        }
        check((side.type === "first" || side.type === "second") && Number.isFinite(side.value));
        return [side.type === "first" ? 1 : 2, side.value];
    };
    check(record(options) && Object.keys(options).every(k => ["left", "right", "independent"].includes(k)));
    const { left, right, independent = false } = options;
    check(typeof independent === "boolean");
    check([knots, values].every(v => Array.isArray(v) || ArrayBuffer.isView(v)));
    const n = knots.length;
    check(n >= 2 && n <= 100000 && values.length === n);
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, knots, values);
    check(wasm.cubic_spline_new?.(n, ...boundary(left), ...boundary(right), independent));
    return {
        setLeftBC(condition) {
            check(wasm.cubic_spline_set_bc?.(0, ...boundary(condition, true)));
        },
        setRightBC(condition) {
            check(wasm.cubic_spline_set_bc?.(1, ...boundary(condition, true)));
        },
        evaluate(t) {
            check(Number.isFinite(t));
            const size = wasm.cubic_spline_evaluate(t);
            check(size === 3);
            const [value, first, second] = geometryResult(wasm, size);
            return { value, first, second };
        },
    };
}

function rotationSequence(name) {
    const index = ["ZXZ", "ZXY", "ZYX", "XYZ"].indexOf(name);
    check(index >= 0);
    return index + 2;
}

// ChRotation angle sets in radians, scalar-first quaternions and Rodrigues parameters.
export async function createRotation(source) {
    const wasm = await instantiate(source);
    check(typeof wasm.rotation_convert === "function");
    function convert(from, input, to) {
        check((Array.isArray(input) || ArrayBuffer.isView(input)) && input.length === (from === 0 ? 4 : 3));
        writeVectors(wasm, wasm.mesh_values, Array.from(input));
        return Array.from(geometryResult(wasm, wasm.rotation_convert(from, to)));
    }
    return {
        quatFromAngles: (seq, angles) => convert(rotationSequence(seq), angles, 0),
        anglesFromQuat: (seq, q) => convert(0, q, rotationSequence(seq)),
        convertAngles: (from, angles, to) => convert(rotationSequence(from), angles, rotationSequence(to)),
        anglesFromRodrigues: (seq, params) => convert(1, params, rotationSequence(seq)),
        rodriguesFromAngles: (seq, angles) => convert(rotationSequence(seq), angles, 1),
        quatFromRodrigues: params => convert(1, params, 0),
        rodriguesFromQuat: q => convert(0, q, 1),
        ...rotationOperations(wasm),
    };
}

// ChRotation.cpp uses a full-turn angle with a cutoff at the scalar poles.
// Its finite differences preserve the signs selected by ChMatrix33, and
// even the centered second difference is divided by h (1e-4), not h².
function rotationOperations(wasm) {
    function quaternion(input) {
        check((Array.isArray(input) || ArrayBuffer.isView(input)) && input.length === 4);
        const values = Array.from(input);
        check(values.length === 4);
        return values;
    }
    function evaluate(kind, seq, ...fields) {
        check(typeof wasm.rotation_operation === "function");
        writeVectors(wasm, wasm.mesh_values, ...fields);
        return Array.from(geometryResult(wasm, wasm.rotation_operation(kind, seq)));
    }
    const quatFromAngleAxis = (angle, axis) => evaluate(1, 0, [angle], vector(axis));
    return {
        angleAxisFromQuat(q) {
            const [angle, ...axis] = evaluate(0, 0, quaternion(q));
            return { angle, axis };
        },
        quatFromAngleAxis,
        quatFromAngleX: angle => quatFromAngleAxis(angle, [1, 0, 0]),
        quatFromAngleY: angle => quatFromAngleAxis(angle, [0, 1, 0]),
        quatFromAngleZ: angle => quatFromAngleAxis(angle, [0, 0, 1]),
        quatDtFromAngleAxis: (q, speed, axis) => evaluate(2, 0, quaternion(q), [speed], vector(axis)),
        quatDt2FromAngleAxis: (acceleration, axis, q, dt) =>
            evaluate(3, 0, [acceleration], vector(axis), quaternion(q), quaternion(dt)),
        quatFromRotVec: v => evaluate(4, 0, vector(v)),
        rotVecFromQuat: q => evaluate(5, 0, quaternion(q)),
        quatFromVec2Vec: (start, end) => evaluate(6, 0, vector(start), vector(end)),
        quatDtFromRodrigues: (rates, q) => evaluate(7, 1, vector(rates), quaternion(q)),
        quatDt2FromRodrigues: (rates, q) => evaluate(8, 1, vector(rates), quaternion(q)),
        quatDtFromAngles: (seq, rates, q) => evaluate(7, rotationSequence(seq), vector(rates), quaternion(q)),
        quatDt2FromAngles: (seq, rates, q) => evaluate(8, rotationSequence(seq), vector(rates), quaternion(q)),
    };
}

// Each live path or spline has its own Wasm memory. Copy only the sample
// coordinates between instances so edits and retiming are always visible.
const curveInstances = new WeakMap();
function registerCurve(wasm, line) {
    curveInstances.set(line, wasm);
    function measure(other, samples, directed) {
        const peer = curveInstances.get(other);
        check(peer && Number.isInteger(samples) && samples > 0 && samples <= 1_000_000);
        function pass(source, target, mode, sum = 0, maximum = 0) {
            const xyz = geometryResult(source, source.line_distance_samples(samples));
            writeVectors(target, target.mesh_values, xyz);
            return geometryResult(target, target.line_distance_pass(samples, sum, maximum, mode));
        }
        const [mean, maximum] = directed ? pass(peer, wasm, 2)
            : pass(wasm, peer, 1, ...pass(peer, wasm, 0));
        return { mean, maximum };
    }
    line.curveDistance = (other, samples = 32) => measure(other, samples, false);
    // As in ChLine::CurveSegmentDist, sample only the argument.
    line.segmentDistance = (other, samples = 32) => measure(other, samples, true);
    // Local wireframe geometry. Chrono uses constant +X normals and zero UVs.
    line.irrlichtLine = ({ points = 200, color = [1,1,1] } = {}) => {
        check(Number.isInteger(points) && points >= 1 && points <= 65536 && points !== 2);
        const rgb = vector(color);
        for (const x of rgb) check(x >= 0 && x <= 1);
        const data = geometryResult(wasm, wasm.line_irrlicht(points, ...rgb));
        return {
            wireframe: true, lighting: false, backfaceCulling: false, automaticCulling: false,
            argb: data[0], bounds: { min: Array.from(data.slice(1,4)), max: Array.from(data.slice(4,7)) },
            positions: Float32Array.from(data.subarray(7, 7 + 3*points)),
            indices: Uint32Array.from(data.subarray(7 + 3*points)),
        };
    };
    return line;
}

// The public input is normalized. GetTangent returns dP/du in knot coordinates.
export async function createNurbs(source, options) {
    return buildSplineCurve(source, options, true);
}

export async function createLineBSpline(source, options) {
    return buildSplineCurve(source, options, false);
}

async function buildSplineCurve(source, { degree, points, knots, weights, closed = false }, rational) {
    check(Number.isInteger(degree) && degree >= 1 && degree <= 128);
    check(typeof closed === "boolean" && (!rational || !closed));
    check(Array.isArray(points) && points.length > degree && points.length <= 1_000_000);
    const count = points.length;
    check(knots === undefined || knots?.length === count + degree + 1);
    check(weights === undefined || (rational && weights?.length === count));
    const xyz = new Float64Array(3 * count);
    for (let i = 0; i < count; i++) xyz.set(vector(points[i]), 3 * i);
    const module = source instanceof WebAssembly.Module ? source : await WebAssembly.compile(source);
    const wasm = await instantiate(module);
    writeVectors(wasm, wasm.mesh_values, xyz, knots ?? [], weights ?? []);
    if (rational) check(wasm.nurbs_new(degree, count, knots !== undefined, weights !== undefined));
    else check(wasm.line_bspline_new(degree, count, knots !== undefined, closed));
    return splineApi(wasm, module, rational);
}

// Read one exact control polygon from Rust. All views refer to an owned
// snapshot so the parent curve remains usable while children instantiate.
function packedNurbs(data) {
    const [degree, count] = data;
    const size = 3 + 5 * count + degree;
    check(Number.isInteger(degree) && degree > 0 && Number.isInteger(count) && count > degree && size <= data.length);
    return { degree, count, size, controls: data.subarray(2, size) };
}

function splineApi(wasm, module, rational) {
    async function child({ degree, count, controls }) {
        const instance = await instantiate(module);
        writeVectors(instance, instance.mesh_values, controls);
        check(instance.nurbs_new(degree, count, true, true));
        return splineApi(instance, module, true);
    }
    function sample(t, tangent) {
        check(Number.isFinite(t) && (!rational || (t >= 0 && t <= 1)));
        return Array.from(geometryResult(wasm, wasm.nurbs_sample(t, tangent)));
    }
    const line = {
        evaluate: t => sample(t, false),
        tangent: t => sample(t, true),
        sampledLength(sampling = 1) {
            check(Number.isInteger(sampling) && sampling > 0 && sampling <= 1_000_000);
            const length = wasm.line_sampled_length(sampling);
            check(Number.isFinite(length));
            return length;
        },
        nearest(point, tolerance = 1e-4) {
            check(Number.isFinite(tolerance) && tolerance >= 0);
            const [parameter, ok] = geometryResult(wasm, wasm.line_nearest(...vector(point), tolerance));
            return { parameter, converged: Boolean(ok) };
        }
    };
    if (rational) Object.assign(line, {
        // Return a detached set of createNurbs options including all weights.
        definition() {
            check(typeof wasm.nurbs_definition === "function");
            const { degree, count, controls } = packedNurbs(geometryResult(wasm, wasm.nurbs_definition()));
            const points = Array.from({ length: count }, (_, i) => Array.from(controls.subarray(3 * i, 3 * i + 3)));
            const weights = Array.from(controls.subarray(-count));
            const knots = Array.from(controls.subarray(3 * count, -count));
            return { degree, points, knots, weights };
        },
        async elevateDegree() {
            check(typeof wasm.nurbs_elevate_degree === "function");
            return child(packedNurbs(geometryResult(wasm, wasm.nurbs_elevate_degree())));
        },
        // Remove one redundant occurrence of an exact knot coordinate.
        async removeKnot(u) {
            check(typeof wasm.nurbs_remove_knot === "function" && Number.isFinite(u));
            return child(packedNurbs(geometryResult(wasm, wasm.nurbs_remove_knot(u))));
        },
        // Parameters are normalized on the source. Each child's tangent
        // remains dP/du on its original (unscaled) knot interval.
        async split(t) {
            check(typeof wasm.nurbs_split === "function" && Number.isFinite(t) && t > 0 && t < 1);
            const data = geometryResult(wasm, wasm.nurbs_split(t));
            const left = packedNurbs(data);
            const right = packedNurbs(data.subarray(left.size));
            return Promise.all([child(left), child(right)]);
        },
        async trim(start, end) {
            check(typeof wasm.nurbs_trim === "function" && Number.isFinite(start) && Number.isFinite(end));
            check(0 <= start && start < end && end <= 1);
            return child(packedNurbs(geometryResult(wasm, wasm.nurbs_trim(start, end))));
        },
        arcLength() {
            const length = wasm.nurbs_length();
            check(Number.isFinite(length));
            return length;
        },
        secondDerivative(t) {
            check(Number.isFinite(t) && t >= 0 && t <= 1);
            return Array.from(geometryResult(wasm, wasm.nurbs_second_derivative(t)));
        },
        curvature(t) {
            check(Number.isFinite(t) && t >= 0 && t <= 1);
            const k = wasm.nurbs_curvature(t);
            return Number.isFinite(k) ? k : null;
        },
        project(target, tolerance = 1e-4) {
            check(Number.isFinite(tolerance) && tolerance >= 0);
            const [parameter, ok, x, y, z, distance, k] =
                geometryResult(wasm, wasm.nurbs_project(...vector(target), tolerance));
            return { parameter, converged: Boolean(ok), point: [x, y, z], distance,
                curvature: Number.isFinite(k) ? k : null };
        },
    });
    return registerCurve(wasm, line);
}

// Scalar motion spline. Supply either controlPoints or [x, derivative, value]
// constraints. Returned arrays are snapshots of the independent Wasm instance.
export async function createBSplineFunction(source, options) {
    check(Object.prototype.toString.call(options) === "[object Object]");
    const { degree, controlPoints, constraints, knots, ...unknown } = options;
    const array = v => (Array.isArray(v) || ArrayBuffer.isView(v)) && Number.isInteger(v.length);
    const interpolate = constraints !== undefined;
    check(!Object.keys(unknown).length && Number.isInteger(degree) && degree >= 1 && degree <= 128 &&
        (interpolate ? controlPoints === undefined && Array.isArray(constraints) : array(controlPoints)));
    const count = interpolate ? constraints.length : controlPoints.length;
    check(count > degree && count <= (interpolate ? 4096 : 1000000));
    check(knots === undefined || (array(knots) && knots.length === count + degree + 1));
    let data = controlPoints;
    if (interpolate) {
        data = [];
        for (const row of constraints) {
            check(array(row) && row.length === 3 && Number.isInteger(row[1]) && row[1] >= 0 && row[1] <= degree);
            data.push(row[0], row[1], row[2]);
        }
    }
    const wasm = await instantiate(source);
    check(typeof wasm.spline_function_create === "function" && typeof wasm.spline_function_evaluate === "function");
    writeVectors(wasm, wasm.mesh_values, data, knots ?? []);
    const size = wasm.spline_function_create(degree, count, Number(interpolate));
    check(size === 3 * count + degree + 1);
    const values = geometryResult(wasm, size);
    const knotValues = values.slice(2 * count);
    return {
        degree,
        controlPoints: values.slice(0, count),
        abscissae: values.slice(count, 2 * count),
        knots: knotValues,
        domain: [knotValues[degree], knotValues[count]],
        evaluate(x, derivative = 0) {
            check(Number.isFinite(x) && Number.isInteger(derivative) && derivative >= 0 && derivative <= 1024);
            const result = wasm.spline_function_evaluate(x, derivative);
            check(Number.isFinite(result));
            return result;
        },
    };
}

// FEA element order and natural coordinates. The count is the total number
// of points. Chrono's single triangle point has weight 4 at the origin.
export async function gaussPoints(source, domain, count) {
    const kind = ["triangle", "square", "cube"].indexOf(domain);
    check(kind >= 0 && Number.isInteger(count) && count >= 1 && count <= 64);
    const wasm = await instantiate(source);
    const data = geometryResult(wasm, wasm.fea_gauss_points(kind, count));
    return Array.from({ length: count }, (_, i) => {
        const [number, x, y, z, weight] = data.subarray(5 * i, 5 * i + 5);
        return { number, coordinates: [x, y, z], weight };
    });
}

// Corotational hexahedra ChElementHexaCorot_8 ("hexa8") and ChElementHexaCorot_20
// ("hexa20"), with a hexahedron mesh. Each instance holds one element and one
// mesh; creating another replaces it. Matrices are flat row-major arrays. Units
// are metres, pascals, kg/m^3, newtons and seconds. The material is
// {young, poisson, density, alpha = 0, beta = 0} with Rayleigh damping.
export async function createHexahedra(source) {
    const wasm = await instantiate(source);
    const nodeCounts = { hexa8: 8, hexa20: 20 };
    const finiteVector = (v, n) => check(Array.isArray(v) && v.length === n && v.every(Number.isFinite));
    const vector3 = v => finiteVector(v, 3);
    const write = values => {
        const data = Float64Array.from(values);
        check(data.every(Number.isFinite));
        writeBytes(wasm, new Uint8Array(data.buffer));
    };
    const read = count => geometryResult(wasm, count);
    const family = name => {
        check(Object.hasOwn(nodeCounts, name));
        return [name === "hexa8" ? 0 : 1, nodeCounts[name]];
    };
    const materialArgs = ({ young, poisson, density, alpha = 0, beta = 0 }) => {
        check([young, poisson, density, alpha, beta].every(Number.isFinite));
        return [young, poisson, density, alpha, beta];
    };
    const points = (n = 0) => (check(Number.isInteger(n) && n >= 0 && n <= 64), n);
    return {
        element(name, reference, material, rule = 0) {
            const [code, n] = family(name);
            check(Array.isArray(reference) && reference.length === n);
            reference.forEach(vector3);
            write(reference.flat());
            check(wasm.hexa_create(code, points(rule), ...materialArgs(material)) === 0);
            return {
                nodes: n,
                shape(z) {
                    vector3(z);
                    const d = read(wasm.hexa_shape(...z));
                    return {
                        functions: d.slice(0, n),
                        jacobian: d.slice(n, n + 9),
                        derivatives: d.slice(n + 9, 4 * n + 9),
                        determinant: d[4 * n + 9],
                        strainMatrix: d.slice(4 * n + 10),
                    };
                },
                stiffness() {
                    const d = read(wasm.hexa_stiffness());
                    return { volume: d[0], nodeMass: d[1], matrix: d.slice(2) };
                },
                state(positions, velocities) {
                    check(positions.length === n && velocities.length === n);
                    write([...positions.flat(), ...velocities.flat()]);
                    const d = read(wasm.hexa_state());
                    return {
                        rotation: d.slice(0, 9),
                        displacement: d.slice(9, 9 + 3 * n),
                        forces: d.slice(9 + 3 * n),
                    };
                },
                strain(z) {
                    vector3(z);
                    const d = read(wasm.hexa_strain(...z));
                    return { strain: d.slice(0, 6), stress: d.slice(6) };
                },
                krm(kFactor, rFactor, mFactor) {
                    check([kFactor, rFactor, mFactor].every(Number.isFinite));
                    return read(wasm.hexa_krm(kFactor, rFactor, mFactor));
                },
                load(z, force) {
                    vector3(z);
                    vector3(force);
                    const d = read(wasm.hexa_load(...z, ...force));
                    return { loads: d.slice(0, 3 * n), determinant: d[3 * n] };
                },
                gravity(rule, g) {
                    vector3(g);
                    check(Number.isInteger(rule) && rule >= 1 && rule <= 64);
                    return read(wasm.hexa_gravity(rule, ...g));
                },
                // Pressure on face 0..5 of the stored state. The load sums to pressure x area.
                // { chrono: true } reproduces ChHexahedronFace, whose Jacobian is four times too large.
                face(face, rule, pressure, { chrono = false } = {}) {
                    check(Number.isInteger(face) && Number.isFinite(pressure) && typeof chrono === "boolean");
                    return read(wasm.hexa_face(face, points(rule), pressure, chrono ? 1 : 0));
                },
                faceGeometry(face, u, v) {
                    check(Number.isInteger(face) && Number.isFinite(u) && Number.isFinite(v));
                    const d = read(wasm.hexa_face_geometry(face, u, v));
                    return { determinant: d[0], normal: d.slice(1) };
                },
            };
        },
        // Elasticity matrix of ChMaterialHexaANCF as 36 row-major values. Pass
        // scalars for an isotropic material or [x, y, z] triples for an orthotropic
        // one: young (E_x, E_y, E_z), poisson (nu_xy, nu_xz, nu_yz), shear (G_xy, G_xz, G_yz).
        ancfMaterial({ density, young, poisson, shear }) {
            const triple = (v, f = x => x) => (Array.isArray(v) ? (vector3(v), v) : (check(Number.isFinite(v)), [f(v), f(v), f(v)]));
            const e = triple(young);
            const g = shear === undefined ? triple(0.5 * young / (1 + poisson)) : triple(shear);
            check(Number.isFinite(density));
            write([density, ...e, ...triple(poisson), ...g]);
            return read(wasm.hexa_ancf_material());
        },
        mesh(gravity = [0, 0, 0]) {
            vector3(gravity);
            check(wasm.hexa_mesh_new(...gravity));
            const ids = [];
            return {
                addNode(position, fixed = false) {
                    vector3(position);
                    const id = wasm.hexa_mesh_node(...position, fixed ? 1 : 0);
                    check(id >= 0);
                    return id;
                },
                addElement(name, nodes, material, rule = 0) {
                    const [code, n] = family(name);
                    check(Array.isArray(nodes) && nodes.length === n);
                    write(nodes);
                    const id = wasm.hexa_mesh_element(code, points(rule), ...materialArgs(material));
                    check(id >= 0);
                    ids.push(id);
                    return id;
                },
                setLoad(node, force) {
                    vector3(force);
                    check(Number.isInteger(node) && wasm.hexa_mesh_load(node, ...force));
                },
                solveStatic(tolerance = 1e-12, maxIterations = 10000) {
                    check(wasm.hexa_mesh_static(tolerance, maxIterations));
                },
                step(dt, tolerance = 1e-12, maxIterations = 10000) {
                    check(Number.isFinite(dt) && wasm.hexa_mesh_step(dt, tolerance, maxIterations));
                },
                state() {
                    const d = read(wasm.hexa_mesh_state());
                    const nodes = [];
                    for (let i = 1; i + 5 < d.length; i += 6) {
                        nodes.push({ position: d.slice(i, i + 3), velocity: d.slice(i + 3, i + 6) });
                    }
                    return { time: d[0], nodes };
                },
            };
        },
    };
}

// Reissner shell ChElementShellReissner4 with layers of ChMaterialShellReissner. Each instance
// holds one element and one mesh; creating another replaces it. Matrices are flat row-major
// arrays; the 24 element degrees of freedom are the position and the rotation about the node
// axes of the nodes A, B, C, D. Units are metres, pascals, kg/m^3, newtons and seconds.
// A node is {position, rotation: [w, x, y, z], velocity = [0, 0, 0], angularVelocity = [0, 0, 0]},
// the angular velocity in the node frame. A layer is {thickness, angle = 0, material} with a material
// {type: "isotropic", young, poisson}, {type: "orthotropic", ex, ey, nuXY, gXY, gXZ, gYZ},
// {type: "orthotropicIsotropic", young, poisson} or {type: "generic", matrix: [144 values]},
// each with density, shearFactor = 1, torqueFactor = 0.1 and damping = 0 (Rayleigh beta).
export async function createReissnerShell(source) {
    const wasm = await instantiate(source);
    const write = values => {
        const data = Float64Array.from(values);
        check(data.every(Number.isFinite));
        writeBytes(wasm, new Uint8Array(data.buffer));
    };
    const read = count => geometryResult(wasm, count);
    const triple = (v, name) => (check(v?.length === 3 && Array.from(v).every(Number.isFinite), name), Array.from(v));
    const nodeValues = ({ position, rotation, velocity = [0, 0, 0], angularVelocity = [0, 0, 0] }) => {
        check(rotation?.length === 4);
        return [...triple(position), ...Array.from(rotation), ...triple(velocity), ...triple(angularVelocity)];
    };
    const kinds = { isotropic: 0, orthotropic: 1, orthotropicIsotropic: 2, generic: 3 };
    const materialValues = m => {
        check(Object.hasOwn(kinds, m?.type));
        const { density, shearFactor = 1, torqueFactor = 0.1, damping = 0 } = m;
        const p = new Array(8).fill(0);
        let extra = [];
        if (m.type === "isotropic" || m.type === "orthotropicIsotropic") {
            [p[0], p[2]] = [m.young, m.poisson];
        } else if (m.type === "orthotropic") {
            [p[0], p[1], p[2], p[3], p[4], p[5]] = [m.ex, m.ey, m.nuXY, m.gXY, m.gXZ, m.gYZ];
        } else {
            check(m.matrix?.length === 144);
            extra = Array.from(m.matrix);
        }
        [p[6], p[7]] = [shearFactor, torqueFactor];
        return { kind: kinds[m.type], p, density, damping, extra };
    };
    const layerValues = layers => {
        check(Array.isArray(layers) && layers.length > 0);
        return layers.flatMap(({ thickness, angle = 0, material }) => {
            const { kind, p, density, damping, extra } = materialValues(material);
            return [thickness, angle, kind, ...p, density, damping, ...extra];
        });
    };
    const bottom = ({ zBottom } = {}) => (zBottom === undefined ? [0, 0] : (check(Number.isFinite(zBottom)), [1, zBottom]));
    return {
        // Stress, tangent matrix and damping of a layer between z levels zInf and zSup for a
        // strain [eps_u, eps_v, kur_u, kur_v] (12 values) and a strain rate.
        material(spec, { zInf, zSup, angle = 0, strain, rate = new Array(12).fill(0) }) {
            check(strain?.length === 12 && rate?.length === 12 && [zInf, zSup, angle].every(Number.isFinite));
            const { kind, p, density, damping, extra } = materialValues(spec);
            write([...p, density, damping, zInf, zSup, angle, ...strain, ...rate, ...extra]);
            const d = read(wasm.reissner_material(kind));
            return {
                stress: d.slice(0, 12),
                stiffness: d.slice(12, 156),
                dampingStress: d.slice(156, 168),
                dampingMatrix: d.slice(168, 312),
            };
        },
        element(reference, layers, options = {}) {
            check(Array.isArray(reference) && reference.length === 4);
            const [hasBottom, z] = bottom(options);
            write([...reference.flatMap(nodeValues), ...layerValues(layers)]);
            check(wasm.reissner_create(layers.length, hasBottom, z) === 0);
            return {
                properties() {
                    const d = read(wasm.reissner_properties());
                    return { thickness: d[0], density: d[1], lengthX: d[2], lengthY: d[3] };
                },
                // Evaluates and stores the state of the four nodes. Returns internal forces and the K, R, M matrices.
                state(nodes) {
                    check(Array.isArray(nodes) && nodes.length === 4);
                    write(nodes.flatMap(nodeValues));
                    const d = read(wasm.reissner_state());
                    return {
                        forces: d.slice(0, 24),
                        stiffness: d.slice(24, 600),
                        damping: d.slice(600, 1176),
                        mass: d.slice(1176, 1752),
                    };
                },
                krm(kFactor, rFactor, mFactor) {
                    check([kFactor, rFactor, mFactor].every(Number.isFinite));
                    return read(wasm.reissner_krm(kFactor, rFactor, mFactor));
                },
                shape(x, y) {
                    check(Number.isFinite(x) && Number.isFinite(y));
                    const d = read(wasm.reissner_shape(x, y));
                    return { functions: d.slice(0, 4), derivativeX: d.slice(4, 8), derivativeY: d.slice(8, 12), normal: d.slice(12, 15) };
                },
                // Nodal load of a force and torque (6 values) at (u, v): the surface load and the volume load.
                load(u, v, force) {
                    check(Number.isFinite(u) && Number.isFinite(v) && force?.length === 6);
                    write(force);
                    const d = read(wasm.reissner_load(u, v));
                    return { surface: { loads: d.slice(0, 24), determinant: d[24] }, volume: { loads: d.slice(25, 49), determinant: d[49] } };
                },
                strain(point) {
                    check(Number.isInteger(point) && point >= 0 && point < 4);
                    return read(wasm.reissner_strain(point));
                },
            };
        },
        mesh() {
            check(wasm.reissner_mesh_new());
            return {
                addNode(node, fixed = false) {
                    write(nodeValues(node));
                    const id = wasm.reissner_mesh_node(fixed ? 1 : 0);
                    check(id >= 0);
                    return id;
                },
                // The element is set up on the current states of its nodes A, B, C, D.
                addElement(nodes, layers, options = {}) {
                    check(Array.isArray(nodes) && nodes.length === 4 && nodes.every(Number.isInteger));
                    const [hasBottom, z] = bottom(options);
                    write(layerValues(layers));
                    const id = wasm.reissner_mesh_element(...nodes, layers.length, hasBottom, z);
                    check(id >= 0);
                    return id;
                },
                setLoad(node, force, torque = [0, 0, 0]) {
                    check(Number.isInteger(node) && wasm.reissner_mesh_load(node, ...triple(force), ...triple(torque)));
                },
                setVelocity(node, velocity, angularVelocity) {
                    check(Number.isInteger(node) && wasm.reissner_mesh_velocity(node, ...triple(velocity), ...triple(angularVelocity)));
                },
                solveStatic() {
                    check(wasm.reissner_mesh_static());
                },
                step(dt) {
                    check(Number.isFinite(dt) && wasm.reissner_mesh_step(dt));
                },
                state() {
                    const d = read(wasm.reissner_mesh_state());
                    const nodes = [];
                    for (let i = 1; i + 12 < d.length; i += 13) {
                        nodes.push({
                            position: d.slice(i, i + 3),
                            rotation: d.slice(i + 3, i + 7),
                            velocity: d.slice(i + 7, i + 10),
                            angularVelocity: d.slice(i + 10, i + 13),
                        });
                    }
                    return { time: d[0], nodes };
                },
            };
        },
    };
}

// ANCF shell ChElementShellANCF_3423 with the layer material ChMaterialShellANCF. The 24
// coordinates of an element are the position and slope vector of the nodes A, B, C and D.
export async function createAncfShell(source) {
    const wasm = await instantiate(source);
    const write = values => {
        const data = Float64Array.from(values);
        check(data.every(Number.isFinite));
        writeBytes(wasm, new Uint8Array(data.buffer));
    };
    const read = count => geometryResult(wasm, count);
    const list = (v, n) => (check(v?.length === n && Array.from(v).every(Number.isFinite)), Array.from(v));
    // { type: "isotropic", density, young, poisson } or
    // { type: "orthotropic", density, e: [Ex, Ey, Ez], nu: [nuXY, nuXZ, nuYZ], g: [Gxy, Gxz, Gyz] }
    const materialValues = m => {
        check(m?.type === "isotropic" || m?.type === "orthotropic");
        if (m.type === "isotropic") return { kind: 0, density: m.density, values: [m.young, 0, 0, m.poisson, 0, 0, 0, 0, 0] };
        return { kind: 1, density: m.density, values: [...list(m.e, 3), ...list(m.nu, 3), ...list(m.g, 3)] };
    };
    const layerValues = layers => {
        check(Array.isArray(layers) && layers.length > 0);
        return layers.flatMap(({ thickness, angle = 0, material }) => {
            const { kind, density, values } = materialValues(material);
            return [thickness, angle, kind, density, ...values];
        });
    };
    const elementValues = (lengthX, lengthY, alpha, layers) => [lengthX, lengthY, alpha, ...layerValues(layers)];
    return {
        // The 6 x 6 matrix of elastic coefficients (strain order xx, yy, xy, zz, xz, yz).
        material(spec) {
            const { kind, density, values } = materialValues(spec);
            write([density, ...values]);
            return read(wasm.ancf_shell_material(kind));
        },
        // coordinates: the 24 reference coordinates; layers are listed from bottom to top.
        element(coordinates, { lengthX, lengthY, alpha = 0, layers }) {
            write([...list(coordinates, 24), ...elementValues(lengthX, lengthY, alpha, layers)]);
            check(wasm.ancf_shell_create(layers.length) === 0);
            return {
                properties() {
                    const d = read(wasm.ancf_shell_properties());
                    return { density: d[0], thickness: d[1], lengthX: d[2], lengthY: d[3], layers: d[4] };
                },
                // Internal forces, K, R and M of a state, and the EAS parameters of the layers.
                state(x, v = new Array(24).fill(0)) {
                    write([...list(x, 24), ...list(v, 24)]);
                    const d = read(wasm.ancf_shell_state());
                    return {
                        forces: d.slice(0, 24),
                        stiffness: d.slice(24, 600),
                        damping: d.slice(600, 1176),
                        mass: d.slice(1176, 1752),
                        eas: d.slice(1752),
                    };
                },
                krm(k, r, m) {
                    return read(wasm.ancf_shell_krm(k, r, m));
                },
                gravity(g) {
                    return read(wasm.ancf_shell_gravity(...list(g, 3)));
                },
                shape(x, y, z = 0) {
                    const d = read(wasm.ancf_shell_shape(x, y, z));
                    return { n: d.slice(0, 8), nx: d.slice(8, 16), ny: d.slice(16, 24), nz: d.slice(24, 32), detJ0: d[32] };
                },
                // Generalised force of a force and moment at (u, v) of the mid-surface, or at (u, v, w) with volume.
                load(x, u, v, f, { w = 0, volume = false } = {}) {
                    write([...list(x, 24), ...list(f, 6)]);
                    const d = read(wasm.ancf_shell_load(u, v, w, volume ? 1 : 0));
                    return { generalizedForce: d.slice(0, 24), jacobian: d[24] };
                },
                normal(x, u, v) {
                    write(list(x, 24));
                    return read(wasm.ancf_shell_normal(u, v));
                },
                // Strain and stress of a layer at a point of the last evaluated state.
                section(layer, point) {
                    const d = read(wasm.ancf_shell_section(layer, ...list(point, 3)));
                    return { strain: d.slice(0, 6), stress: d.slice(6, 12) };
                },
            };
        },
        mesh(gravity = [0, 0, 0]) {
            check(wasm.ancf_shell_mesh_new(...list(gravity, 3)));
            return {
                addNode({ coordinates, velocity = new Array(6).fill(0), force = [0, 0, 0] }, fixed = false) {
                    write([...list(coordinates, 6), ...list(velocity, 6), ...list(force, 3)]);
                    const id = wasm.ancf_shell_mesh_node(fixed ? 1 : 0);
                    check(id >= 0);
                    return id;
                },
                setVelocity(id, velocity) {
                    write(list(velocity, 6));
                    check(wasm.ancf_shell_mesh_velocity(id));
                },
                // The element is set up on the current coordinates of its nodes A, B, C, D.
                addElement(nodes, { lengthX, lengthY, alpha = 0, layers }) {
                    check(Array.isArray(nodes) && nodes.length === 4 && nodes.every(Number.isInteger));
                    write(elementValues(lengthX, lengthY, alpha, layers));
                    const id = wasm.ancf_shell_mesh_element(...nodes, layers.length);
                    check(id >= 0);
                    return id;
                },
                solveStatic() {
                    check(wasm.ancf_shell_mesh_static());
                },
                step(dt) {
                    check(Number.isFinite(dt) && wasm.ancf_shell_mesh_step(dt));
                },
                state() {
                    const d = read(wasm.ancf_shell_mesh_state());
                    return { time: d[0], nodes: Array.from({ length: (d.length - 1) / 12 }, (_, i) => ({ coordinates: d.slice(1 + 12 * i, 7 + 12 * i), velocity: d.slice(7 + 12 * i, 13 + 12 * i) })) };
                },
            };
        },
    };
}

// Mass-less spring-damper ChElementSpring between two nodes. Positions are
// [[x, y, z], [x, y, z]] in metres, k in N/m and r in N s/m. Each instance
// holds one spring; creating another replaces it.
export async function createSpring(source) {
    const wasm = await instantiate(source);
    const pair = p => (check(Array.isArray(p) && p.length === 2 && p.every(v => v?.length === 3 && Array.from(v).every(Number.isFinite))), p.flat());
    const write = values => writeBytes(wasm, new Uint8Array(Float64Array.from(values).buffer));
    return {
        spring(stiffness, damping, reference) {
            check(Number.isFinite(stiffness) && Number.isFinite(damping));
            write(pair(reference));
            check(wasm.spring_create(stiffness, damping));
            return {
                evaluate(positions, velocities, kFactor = 1, rFactor = 0, mFactor = 0) {
                    check([kFactor, rFactor, mFactor].every(Number.isFinite));
                    write([...pair(positions), ...pair(velocities)]);
                    const d = geometryResult(wasm, wasm.spring_evaluate(kFactor, rFactor, mFactor));
                    return { force: d[0], forces: d.slice(1, 7), matrix: d.slice(7) };
                },
            };
        },
    };
}

// Dynamic f64 matrices are {rows, columns, data} with flat row-major values.
// ChMatrix JSON lacks a storage-order field. Pass "column" when the C++
// destination or source uses Eigen::ColMajor, such as ChMatrixDynamic_col.
const denseLimit = 262144;
function denseArray(values) {
    check((Array.isArray(values) || ArrayBuffer.isView(values)) && values.length <= denseLimit);
    return values;
}
function denseShape(m) {
    check(m !== null && typeof m === "object");
    const { rows, columns, data } = m;
    for (const n of [rows, columns]) check(Number.isInteger(n) && n >= 0 && n <= denseLimit);
    check(denseArray(data).length === rows * columns);
    return [rows, columns];
}
function matrixText(wasm, count) {
    check(count >= 0);
    return new TextDecoder().decode(new Uint8Array(wasm.memory.buffer, wasm.mesh_text() >>> 0, count));
}
export async function createDenseMatrices(source) {
    const wasm = await instantiate(source);
    check(typeof wasm.dense_matrix_op === "function");
    function result(count) {
        const out = geometryResult(wasm, count);
        return { rows: out[0], columns: out[1], data: out.subarray(2) };
    }
    function op(mode, m, ...extra) {
        const shape = denseShape(m);
        writeVectors(wasm, wasm.mesh_values, m.data, ...extra);
        return result(wasm.dense_matrix_op(mode, ...shape));
    }
    function column(order) {
        check(order === "row" || order === "column");
        return order === "column";
    }
    const asVector = data => ({ rows: denseArray(data).length, columns: 1, data });
    return {
        fromColumnMajor: (rows, columns, data) => op(0, { rows, columns, data }),
        toColumnMajor: m => op(1, m).data,
        fillDiagonal: (m, value) => op(2, m, [value]),
        addScalar: (m, value) => op(3, m, [value]),
        // Supply one draw in [0,1] per entry, in row order.
        fromUniform: (rows, columns, min, max, samples) =>
            op(4, { rows, columns, data: samples }, [min, max]),
        rmsNorm: m => op(5, m).data[0],
        wrmsNorm: (values, weights) => op(6, asVector(values), denseArray(weights)).data[0],
        sliceVector: (values, indices) => op(7, asVector(values), denseArray(indices)).data,
        fromJson(json, order = "row") {
            check(typeof json === "string" && json.length <= 8 * 1024 * 1024);
            writeText(wasm, json);
            return result(wasm.dense_matrix_load(column(order)));
        },
        toJson(m, order = "row") {
            const shape = denseShape(m);
            writeVectors(wasm, wasm.mesh_values, m.data);
            const count = wasm.dense_matrix_save(...shape, column(order));
            check(count > 0);
            return matrixText(wasm, count);
        },
        streamOut(m, precision = 6) {
            check(Number.isInteger(precision) && precision >= 0 && precision <= 17);
            const shape = denseShape(m);
            writeVectors(wasm, wasm.mesh_values, m.data);
            return matrixText(wasm, wasm.dense_matrix_stream_precision(...shape, precision));
        },
    };
}

// Learn zero-based [row, column] writes once, preserving structural zeros.
// Each assembly supplies one value per original write in the same order.
export async function createSparsity(source, rows, columns, entries) {
    const dimension = n => Number.isInteger(n) && n > 0 && n <= 250000;
    check(dimension(rows) && dimension(columns));
    check(Array.isArray(entries) && entries.length <= 1000000);
    const count = entries.length;
    const wasm = await instantiate(source);
    const coordinates = new Float64Array(2 * count);
    for (let i = 0; i < count; i++) {
        const pair = entries[i];
        check(pair?.length === 2 && Number.isInteger(pair[0]) && Number.isInteger(pair[1]));
        coordinates.set(pair, 2 * i);
    }
    writeVectors(wasm, wasm.mesh_values, coordinates);
    check(wasm.sparsity_learn(rows, columns));
    return {
        rows, columns,
        assemble(values, overwrite = false) {
            check(values?.length === count && typeof overwrite === "boolean");
            writeVectors(wasm, wasm.mesh_values, values);
            check(wasm.sparsity_assemble(overwrite));
        },
        setElement(row, column, value, overwrite = true) {
            check(Number.isInteger(row) && row >= 0 && row < rows);
            check(Number.isInteger(column) && column >= 0 && column < columns);
            check(Number.isFinite(value) && typeof overwrite === "boolean");
            check(wasm.sparsity_set(row, column, value, overwrite));
        },
        // The entire rectangle must already be in the learned pattern.
        pasteMatrix(block, row, column, overwrite = true) {
            const shape = denseShape(block);
            check(Number.isInteger(row) && row >= 0 && row <= rows);
            check(Number.isInteger(column) && column >= 0 && column <= columns);
            check(typeof overwrite === "boolean");
            writeVectors(wasm, wasm.mesh_values, block.data);
            check(wasm.sparsity_paste(row, column, ...shape, overwrite));
        },
        streamOut(oneIndexed = false, precision = 6) {
            check(typeof oneIndexed === "boolean");
            check(Number.isInteger(precision) && precision >= 0 && precision <= 17);
            return matrixText(wasm, wasm.sparsity_stream_precision(oneIndexed, precision));
        },
        clear() {
            check(wasm.sparsity_clear());
        },
        compressed() {
            const data = geometryResult(wasm, wasm.sparsity_compressed());
            const end = rows + 1 + data[rows];
            return {
                offsets: Uint32Array.from(data.subarray(0, rows + 1)),
                indices: Uint32Array.from(data.subarray(rows + 1, end)),
                values: data.subarray(end)
            };
        },
        multiply(x) {
            check(x?.length === columns);
            writeVectors(wasm, wasm.mesh_values, x);
            return geometryResult(wasm, wasm.sparsity_multiply());
        }
    };
}

const sparseInstances = new WeakMap();

// Growable Chrono sparse matrices. Choose real row-major or complex column-major.
// Construct with {rows, columns} or import one named archive field via {json,name}.
export async function createSparseMatrix(source, options) {
    check(Object.prototype.toString.call(options) === "[object Object]");
    const { rows: nr, columns: nc, json, name = "myMat", complex = false, ...unknown } = options;
    check(!Object.keys(unknown).length && typeof complex === "boolean");
    const validateName = key => {
        check(typeof key === "string" && key.length > 0 && key.length <= 256);
        check(!/[\0\uD800-\uDFFF]/u.test(key) && new TextEncoder().encode(key).length <= 256);
    };
    validateName(name);
    const wasm = await instantiate(source);
    if (json === undefined) {
        const valid = n => Number.isInteger(n) && n > 0 && n <= 250000;
        check(valid(nr) && valid(nc));
        check(wasm.sparse_matrix_new(nr, nc, complex));
    } else {
        check(nr === undefined && nc === undefined && typeof json === "string");
        check(json.length <= 16 * 1024 * 1024 && !/[\uD800-\uDFFF]/u.test(json));
        writeText(wasm, name + "\0" + json);
        check(wasm.sparse_matrix_read(complex));
    }
    const rows = wasm.sparse_matrix_dimension(0), columns = wasm.sparse_matrix_dimension(1);
    const matrix = {
        rows, columns, complex,
        setElement(row, column, value, overwrite = true) {
            check(Number.isInteger(row) && row >= 0 && row < rows);
            check(Number.isInteger(column) && column >= 0 && column < columns);
            check(typeof overwrite === "boolean");
            if (complex) check(value?.length === 2);
            const real = complex ? value[0] : value, imag = complex ? value[1] : 0;
            check(Number.isFinite(real) && Number.isFinite(imag));
            check(wasm.sparse_matrix_set(row, column, real, imag, overwrite));
        },
        clear() {
            check(wasm.sparse_matrix_clear());
        },
        // Ordered [row, column, real] or [row, column, real, imaginary] entries.
        entries() {
            const data = geometryResult(wasm, wasm.sparse_matrix_entries());
            return Array.from({ length: data[0] }, (_, i) =>
                Array.from(data.subarray(1 + 4*i, 4 + 4*i + Number(complex))));
        },
        archive(key = name) {
            validateName(key);
            writeText(wasm, key);
            const n = wasm.sparse_matrix_archive();
            check(n > 0);
            return new TextDecoder().decode(new Uint8Array(wasm.memory.buffer, wasm.mesh_text() >>> 0, n));
        }
    };
    sparseInstances.set(matrix, wasm);
    return matrix;
}

const variableInstances = new WeakSet();

// Dense ChVariablesGeneric or ChVariablesGenericDiagonalMass. Dense mass and
// inverse are independent row-major arrays. Diagonal blocks divide directly.
export async function createVariables(source, options = {}) {
    check(Object.prototype.toString.call(options) === "[object Object]");
    const { dof = 1, diagonal = false, ...unknown } = options;
    check(!Object.keys(unknown).length && typeof diagonal === "boolean");
    check(Number.isInteger(dof) && dof >= 1 && dof <= (diagonal ? 250000 : 1024));
    const module = source instanceof WebAssembly.Module ? source : await WebAssembly.compile(source);
    const wasm = await instantiate(module);
    check(wasm.variables_new(dof, diagonal));
    const get = field => geometryResult(wasm, wasm.variables_get(field));
    const set = (field, v) => {
        check(v?.length === (field < 2 || diagonal ? dof : dof*dof));
        writeVectors(wasm, wasm.mesh_values, v);
        check(wasm.variables_set(field));
    };
    const offset = () => wasm.variables_offset() >>> 0;
    const disabled = () => Boolean(wasm.variables_disabled());
    const product = (kind, result, x, scale) => {
        check(Number.isFinite(scale));
        for (const v of [result, x]) {
            check(Number.isInteger(v?.length) && v.length >= 0 && v.length <= 1000000);
        }
        writeVectors(wasm, wasm.mesh_values, result, x);
        return geometryResult(wasm, wasm.variables_product(kind, result.length, scale));
    };
    const block = {
        dof, diagonal, offset, disabled,
        active: () => !disabled(),
        setOffset(value) {
            check(Number.isInteger(value) && value >= 0 && value <= 0xffffffff);
            wasm.variables_set_offset(value);
        },
        setDisabled(value) {
            check(typeof value === "boolean");
            wasm.variables_set_disabled(value);
        },
        state: () => get(0),
        force: () => get(1),
        mass: () => get(2),
        inverseMass: () => diagonal ? null : get(3),
        setState: v => set(0, v),
        setForce: v => set(1, v),
        setMass: v => set(2, v),
        setInverseMass: v => set(3, v),
        // Return fresh vectors. The input arrays remain unchanged.
        inverseTimes: x => product(0, [], x, 1),
        addMassTimes: (result, x) => product(1, result, x, 1),
        addMassTimesInto: (result, x, scale) => product(2, result, x, scale),
        addMassDiagonalInto: (result, scale) => product(3, result, [], scale),
        pasteMassInto(matrix, startRow, startColumn, scale) {
            const target = sparseInstances.get(matrix);
            const valid = n => Number.isInteger(n) && n >= 0 && n + offset() < 250000;
            check(target && valid(startRow) && valid(startColumn) && Number.isFinite(scale));
            writeVectors(target, target.mesh_values, get(2));
            check(target.sparse_matrix_block(startRow + offset(), startColumn + offset(), dof, diagonal, scale));
        },
        // Linux C++ ChVariables serializes only block size, offset and activation.
        metadataJSON() {
            const n = wasm.variables_archive();
            return new TextDecoder().decode(new Uint8Array(wasm.memory.buffer, wasm.mesh_text() >>> 0, n));
        },
        readMetadata(text) {
            check(typeof text === "string" && text.length <= 4096);
            writeText(wasm, text);
            check(wasm.variables_read());
        },
        async clone() {
            const snapshot = [get(0), get(1), get(2), diagonal ? null : get(3), offset(), disabled()];
            const copy = await createVariables(module, { dof, diagonal });
            copy.setState(snapshot[0]);
            copy.setForce(snapshot[1]);
            copy.setMass(snapshot[2]);
            if (!diagonal) copy.setInverseMass(snapshot[3]);
            copy.setOffset(snapshot[4]);
            copy.setDisabled(snapshot[5]);
            return copy;
        }
    };
    variableInstances.add(block);
    return block;
}

// Snapshot createVariables instances in insertion order, with optional local
// KRM blocks and scalar two-variable Jacobians. Input objects stay independent.
function loadDescriptor(wasm, options, editing = false) {
    const record = o => Object.prototype.toString.call(o) === "[object Object]";
    check(record(options));
    const { variables, blocks = [], constraints = [], massFactor = 1, ...unknown } = options;
    check(!Object.keys(unknown).length && Number.isFinite(massFactor));
    for (const a of [variables, blocks, constraints]) check(Array.isArray(a) && a.length <= 4096);
    const parts = [];
    let total = 0;
    const append = (...arrays) => {
        for (const a of arrays) {
            check(Array.isArray(a) || ArrayBuffer.isView(a));
            total += a.length;
            check(total <= 4000000);
            parts.push(a);
        }
    };
    const valid = i => Number.isInteger(i) && i >= 0 && i < variables.length;
    for (const v of variables) {
        if (editing && !variableInstances.has(v)) {
            check(record(v));
            const {dof, diagonal, offset, disabled, state, force, mass, inverseMass, ...extra} = v;
            check(!Object.keys(extra).length && Number.isInteger(dof) && dof > 0 &&
                Number.isInteger(offset) && offset >= 0 && offset <= 0xffffffff &&
                typeof diagonal === "boolean" && typeof disabled === "boolean");
            check(state?.length === dof && force?.length === dof &&
                mass?.length === (diagonal ? dof : dof*dof));
            check(diagonal ? inverseMass === null : inverseMass?.length === dof*dof);
            append([dof, Number(diagonal), offset, Number(disabled)], state, force, mass);
            if (!diagonal) append(inverseMass);
            continue;
        }
        check(variableInstances.has(v));
        append([v.dof, Number(v.diagonal), v.offset(), Number(v.disabled())], v.state(), v.force(), v.mass());
        if (!v.diagonal) append(v.inverseMass());
    }
    for (const b of blocks) {
        check(record(b));
        const { variables: ids, matrix, hasKR = true, ...rest } = b;
        check(!Object.keys(rest).length && typeof hasKR === "boolean");
        check(Array.isArray(ids) && ids.length <= variables.length && ids.every(valid));
        const n = ids.reduce((size, id) => size + variables[id].dof, 0);
        check(matrix?.length === n*n);
        append([ids.length, Number(hasKR)], ids, matrix);
    }
    for (const r of constraints) {
        check(record(r));
        const { variables: ids, jacobian, bias = 0, compliance = 0, lambda = 0,
            disabled = false, unilateral = false, ...rest } = r;
        check(!Object.keys(rest).length && typeof disabled === "boolean" && typeof unilateral === "boolean");
        check(Array.isArray(ids) && ids.length === 2 && valid(ids[0]) && valid(ids[1]));
        check(jacobian?.length === 2 && jacobian[0]?.length === variables[ids[0]].dof &&
            jacobian[1]?.length === variables[ids[1]].dof);
        append([ids[0], ids[1], bias, compliance, lambda, Number(disabled), Number(unilateral)],
            jacobian[0], jacobian[1]);
    }
    writeVectors(wasm, wasm.mesh_values, ...parts);
    check(wasm.descriptor_new(variables.length, blocks.length, constraints.length, massFactor));
    return blocks.length;
}

export async function createDescriptor(source, options) {
    return descriptorApi(await instantiate(source), options, false);
}

function descriptorApi(wasm, options, rigid) {
    let blockCount = 0;
    let revision = 0;
    if (options === undefined) wasm.descriptor_default();
    else blockCount = loadDescriptor(wasm, options);
    const integer = i => Number.isInteger(i) && i >= 0 && i <= 250000;
    const query = (kind, a = [], b = [], index = 0, scale = 1) => {
        check(integer(a?.length) && integer(b?.length) && integer(index) && Number.isFinite(scale));
        if ((kind >= 9 && kind <= 14) || (kind >= 20 && kind <= 23)) writeVectors(wasm, wasm.mesh_values, a, b);
        const values = geometryResult(wasm, wasm.descriptor_vector(kind, scale, index, a.length)).subarray(1);
        if ([13, 14, 22, 23].includes(kind)) revision++;
        return values;
    };
    const set = (kind, v, scale = 1) => {
        check(integer(v?.length) && Number.isFinite(scale));
        writeVectors(wasm, wasm.mesh_values, v);
        check(wasm.descriptor_set(kind, scale));
        revision++;
    };
    // Return the file contents to the host. No ambient filesystem access.
    const diagnostic = (field, oneIndexed) => {
        check(typeof oneIndexed === "boolean");
        return matrixText(wasm, wasm.descriptor_diagnostic(field, oneIndexed));
    };
    const record = o => Object.prototype.toString.call(o) === "[object Object]";
    const project = (values, rules, packed) => {
        if (rules === undefined) return query(packed ? 14 : 13, values);
        check(Array.isArray(rules) && rules.length <= meta[1]);
        const data = [];
        for (const rule of rules) {
            check(record(rule) && integer(rule.row));
            if (Object.hasOwn(rule, "friction")) {
                const {row, friction, rolling = 0, spinning = 0, cohesion = 0, ...extra} = rule;
                check(!Object.keys(extra).length);
                data.push(row, 1, friction, rolling, spinning, cohesion);
            } else {
                const {row, lower, upper, ...extra} = rule;
                check(!Object.keys(extra).length);
                data.push(row, 0, lower, upper);
            }
        }
        return query(packed ? 23 : 22, values, data);
    };
    function variables() {
        return Array.from({length: meta.length-4}, (_, i) => {
            const v = query(24, [], [], i), dof = v[0], diagonal = Boolean(v[1]);
            const start = 4 + 2*dof;
            const end = start + (diagonal ? dof : dof*dof);
            return {dof, diagonal, offset: v[2], disabled: Boolean(v[3]),
                state: v.subarray(4, 4+dof), force: v.subarray(4+dof, start),
                mass: v.subarray(start, end), inverseMass: diagonal ? null : v.subarray(end)};
        });
    }
    function constraints() {
        return Array.from({length: query(26)[0]}, (_, i) => {
            const r = query(25, [], [], i);
            return {variables: [r[0],r[1]], bias: r[2], compliance: r[3], lambda: r[4],
                disabled: Boolean(r[5]), unilateral: Boolean(r[6]),
                jacobian: [r.subarray(8, 8+r[7]), r.subarray(8+r[7])]};
        });
    }
    let meta = query(0);
    let generation = 0;
    return {
        ...(rigid ? {
            intToDescriptor(offV, v, r, offL, lambda, qc) {
                check(integer(offV) && integer(offL) && [v, r, lambda, qc].every(a => integer(a?.length)));
                writeVectors(wasm, wasm.mesh_values, v, r, lambda, qc);
                check(wasm.descriptor_rigid_input(offV, offL, v.length, r.length, lambda.length));
                blockCount = 0;
                meta = query(0);
                generation++;
                revision++;
            },
            intFromDescriptor(offV, v, offL, lambda) {
                check(integer(offV) && integer(offL) && integer(v?.length) && integer(lambda?.length));
                writeVectors(wasm, wasm.mesh_values, v, lambda);
                const data = geometryResult(wasm, wasm.descriptor_rigid_output(offV, offL, v.length));
                return { v: data.slice(0, v.length), multipliers: data.slice(v.length) };
            },
            constraintsBiReset() {
                check(wasm.descriptor_rigid_constraints(0, 0, 0, false));
                revision++;
            },
            constraintsBiLoadC(factor = 1, clamp = null) {
                check(Number.isFinite(factor) && (clamp === null || Number.isFinite(clamp)));
                check(wasm.descriptor_rigid_constraints(1, factor, clamp ?? 0, clamp !== null));
                revision++;
            },
            constraintsFetchReactions(factor = 1) {
                check(Number.isFinite(factor) && wasm.descriptor_rigid_constraints(2, factor, 0, false));
            },
        } : {}),
        get activeDofs() { return meta[0]; },
        get activeConstraints() { return meta[1]; },
        get offsets() { return Array.from(meta.subarray(4)); },
        variables,
        constraints,
        beginEdit() {
            const version = revision;
            const draft = {
                variables: variables(),
                constraints: constraints(),
                blocks: Array.from({length: blockCount}, (_, i) => this.block(i)),
                endInsertion() {
                    check(version === revision);
                    const {variables, constraints, blocks} = draft;
                    blockCount = loadDescriptor(wasm, {variables, constraints, blocks, massFactor: query(0)[2]}, true);
                    meta = query(0);
                    generation++;
                    revision++;
                }
            };
            return draft;
        },
        // Collect references, then snapshot all of them at endInsertion.
        // Reject a stale writer after a competing submission succeeds.
        beginInsertion() {
            const version = generation;
            const variables = [], constraints = [], blocks = [];
            const insert = list => value => {
                check(version === generation && list.length < 4096);
                return list.push(value) - 1;
            };
            return {
                insertVariables: insert(variables),
                insertConstraint: insert(constraints),
                insertKrmBlock: insert(blocks),
                endInsertion() {
                    check(version === generation);
                    blockCount = loadDescriptor(wasm, {variables, constraints, blocks, massFactor:query(0)[2]});
                    meta = query(0);
                    generation++;
                    revision++;
                }
            };
        },
        matrixBlocks(oneIndexed = true) {
            return {H: diagnostic(0,oneIndexed), Cq: diagnostic(1,oneIndexed), E: diagnostic(2,oneIndexed),
                f: diagnostic(3,oneIndexed), b: diagnostic(4,oneIndexed)};
        },
        matrixFiles(oneIndexed = true, fromProducts = false) {
            check(typeof fromProducts === "boolean");
            return {Z: diagnostic(fromProducts ? 7 : 5,oneIndexed), rhs: diagnostic(6,oneIndexed)};
        },
        metadataJSON: () => diagnostic(8,false),
        readMetadata(text) {
            check(typeof text === "string" && text.length <= 4096);
            writeText(wasm, text);
            check(wasm.descriptor_read_metadata());
            revision++;
        },
        get supportsSchur() { return Boolean(query(0)[3]); },
        get hasMassInverse() { return Boolean(query(16)[0]); },
        get blockCount() { return blockCount; },
        setMassInverse: values => set(4, values),
        feasibility() {
            const [violation, complementarity] = query(17);
            return {violation, complementarity};
        },
        setFrictionAveraging(starts) {
            check(Array.isArray(starts) && starts.length <= meta[1] / 3 && starts.every(integer));
            set(8, starts);
        },
        schurDiagonal: () => query(18),
        schurRhs: () => query(19),
        schurProduct(lambda, inverseDiagonal = false) {
            check(typeof inverseDiagonal === "boolean" && lambda?.length === meta[1]);
            const data = query(inverseDiagonal ? 21 : 20, lambda);
            return {product: data.subarray(0, meta[1]),
                inverseDiagonal: inverseDiagonal ? data.subarray(meta[1]) : null};
        },
        schurIncrement: base => base === undefined ? set(5, []) : set(6, base),
        schurIncrementBy: lambda => set(7, lambda),
        massFactor: () => query(0)[2],
        setMassFactor: factor => set(0, [], factor),
        state: () => query(1), multipliers: () => query(2), unknowns: () => query(3),
        setState: v => set(1, v), setMultipliers: l => set(2, l),
        setUnknowns: (x, scale = 1) => set(3, x, scale),
        forces: () => query(4), biases: () => query(5), rhs: (scale = 1) => query(6, [], [], 0, scale),
        diagonal: () => query(7), lowerDiagonal: () => query(8),
        product: x => query(9, x),
        productParts(v, lambda, negateLambda = false) {
            check(v?.length === meta[0] && lambda?.length === meta[1] && typeof negateLambda === "boolean");
            const result = query(negateLambda ? 10 : 9, v, lambda);
            return { upper: result.slice(0, meta[0]), lower: result.slice(meta[0]) };
        },
        projectMultipliers: (l, rules) => project(l, rules, false),
        projectUnknowns: (x, rules) => project(x, rules, true),
        block(index) {
            check(integer(index));
            const data = query(15, [], [], index);
            return { hasKR: Boolean(data[0]), variables: Array.from(data.subarray(2, 2+data[1])),
                matrix: data.slice(2+data[1]) };
        },
        blockAdd(index, y, x) {
            check(integer(index) && y != null);
            return x === undefined ? query(12, y, [], index) : query(11, y, x, index);
        },
        assemble(scale = 1) {
            check(Number.isFinite(scale));
            const data = geometryResult(wasm, wasm.descriptor_assemble(scale));
            const entries = Array.from({ length: data[0] }, (_, i) => Array.from(data.subarray(1+3*i, 4+3*i)));
            return { entries, rhs: query(6, [], [], 0, scale) };
        },
        pasteInto(matrix, settings = {}) {
            check(record(settings));
            const { part = "massKrm", index = 0, row = 0, column = 0, scale = 1,
                overwrite = false, bilateralOnly = false, ...rest } = settings;
            const kind = ["massKrm", "block", "jacobian", "transpose", "compliance"].indexOf(part);
            const target = sparseInstances.get(matrix);
            check(!Object.keys(rest).length && kind >= 0 && target && !matrix.complex);
            check(integer(index) && integer(row) && integer(column) && Number.isFinite(scale));
            check(typeof overwrite === "boolean" && typeof bilateralOnly === "boolean");
            check((kind === 1 || !overwrite) && (kind > 1 || !bilateralOnly));
            writeText(wasm, matrix.archive("target"));
            const n = wasm.descriptor_paste(kind, index, row, column, scale, overwrite || bilateralOnly);
            check(n > 0);
            const json = new Uint8Array(wasm.memory.buffer, wasm.mesh_text() >>> 0, n);
            writeBytes(target, new TextEncoder().encode("target\0"), json);
            check(target.sparse_matrix_read(0));
        }
    };
}

// Signed WXYZ controls. Rates use the same local-frame finite differences
// as ChFunctionRotation, including a forward sample across the end knot.
export async function createRotationSpline(source, options) {
    check(Object.prototype.toString.call(options) === "[object Object]");
    const { degree, rotations, knots, closed = false, ...unknown } = options;
    check(!Object.keys(unknown).length && typeof closed === "boolean");
    check(Number.isInteger(degree) && degree >= 1 && degree <= 128);
    check(Array.isArray(rotations) && rotations.length > degree &&
        rotations.length + (closed ? degree : 0) <= 1_000_000);
    const count = rotations.length;
    const array = a => Array.isArray(a) || ArrayBuffer.isView(a);
    check(knots === undefined || (array(knots) && knots.length === count + degree + 1));
    const controls = new Float64Array(4 * count);
    for (let i = 0; i < count; i++) {
        const q = rotations[i];
        check(array(q) && q.length === 4 && Array.from(q).every(Number.isFinite));
        controls.set(q, 4 * i);
    }
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, controls, knots ?? []);
    check(wasm.rotation_spline_new?.(degree, count, Number(closed)));
    return {
        orientation(s) {
            check(Number.isFinite(s));
            return Array.from(geometryResult(wasm, wasm.rotation_spline_sample(s, 0, 0, 0)));
        },
        evaluate(t, space = x => x) {
            check(Number.isFinite(t) && typeof space === "function");
            const before = space(t - 1e-4), s = space(t), after = space(t + 1e-4);
            check([before, s, after].every(Number.isFinite));
            const size = wasm.rotation_spline_sample(s, before, after, 1);
            check(size === 10);
            const values = Array.from(geometryResult(wasm, size));
            return { rotation: values.slice(0, 4), angularVelocity: values.slice(4, 7),
                angularAcceleration: values.slice(7) };
        },
    };
}

// Component inertiaXY holds the signed xy, xz and yz entries in local axes.
// The returned orientation aligns the body's axes with the sorted moments.
export async function compositeInertia(source, components) {
    check(Array.isArray(components) && components.length > 0 && components.length <= 100000);
    const count = components.length, data = new Float64Array(15 * count);
    for (const [i, component] of components.entries()) {
        check(Object.prototype.toString.call(component) === "[object Object]");
        const { mass, position = [0, 0, 0], rotation = [1, 0, 0, 0], inertia,
            inertiaXY = [0, 0, 0], isVoid = false, ...unknown } = component;
        check(Object.keys(unknown).length === 0 && Number.isFinite(mass) && mass > 0 && typeof isVoid === "boolean");
        data.set([mass, ...vector(position), ...vehicleRotation(rotation),
            ...vector(inertia), ...vector(inertiaXY), Number(isVoid)], 15 * i);
    }
    const wasm = await instantiate(source);
    check(typeof wasm.composite_inertia === "function");
    writeVectors(wasm, wasm.mesh_values, data);
    check(wasm.composite_inertia(count) === 38);
    const result = Array.from(geometryResult(wasm, 38));
    const matrix = start => [0, 3, 6].map(i => result.slice(start + i, start + i + 3));
    return { mass: result[0], center: result.slice(1, 4), inertia: matrix(4), moments: result.slice(13, 16),
        axes: matrix(16), orientation: result.slice(25, 29), referenceInertia: matrix(29) };
}

// Rational surface with normalized U,V and a control net indexed points[u][v].
export async function createNurbsSurface(source, { degreeU, degreeV, points, knotsU, knotsV, weights, wireframe = false } = {
    degreeU: 1, degreeV: 1, points: [[[-1,-1,0],[-1,1,0]],[[1,-1,0],[1,1,0]]],
}) {
    check(typeof wireframe === "boolean");
    for (const d of [degreeU, degreeV]) check(Number.isInteger(d) && d >= 1 && d <= 128);
    check(Array.isArray(points) && points.length > degreeU && Array.isArray(points[0]));
    const nu = points.length, nv = points[0].length;
    check(nv > degreeV && nu * nv <= 1_000_000);
    check(knotsU === undefined || knotsU?.length === nu + degreeU + 1);
    check(knotsV === undefined || knotsV?.length === nv + degreeV + 1);
    check(weights === undefined || (Array.isArray(weights) && weights.length === nu));
    const xyz = new Float64Array(3 * nu * nv);
    const w = new Float64Array(weights === undefined ? 0 : nu * nv);
    for (let i = 0; i < nu; i++) {
        check(Array.isArray(points[i]) && points[i].length === nv);
        check(weights === undefined || weights[i]?.length === nv);
        for (let j = 0; j < nv; j++) {
            const k = i * nv + j;
            xyz.set(vector(points[i][j]), 3 * k);
            if (weights !== undefined) {
                const weight = weights[i][j];
                check(Number.isFinite(weight) && weight > 0);
                w[k] = weight;
            }
        }
    }
    const module = source instanceof WebAssembly.Module ? source : await WebAssembly.compile(source);
    const wasm = await instantiate(module);
    writeVectors(wasm, wasm.mesh_values, xyz, knotsU ?? [], knotsV ?? [], w);
    check(wasm.nurbs_surface_new(degreeU, degreeV, nu, nv,
        knotsU !== undefined, knotsV !== undefined, weights !== undefined));
    if (wireframe) wasm.nurbs_surface_set_wireframe(true);
    return surfaceApi(wasm, module, degreeU, degreeV, nu, nv);
}

// A standalone ChArchiveOutJSON value under the "patch" key.
export async function readNurbsSurfaceArchive(source, text) {
    check(typeof text === "string" && text.length > 0 && text.length <= 16 * 1024 * 1024);
    const module = source instanceof WebAssembly.Module ? source : await WebAssembly.compile(source);
    const wasm = await geometryInput(module, text);
    const size = geometryResult(wasm, wasm.nurbs_surface_read());
    return surfaceApi(wasm, module, ...size);
}

function surfaceApi(wasm, module, degreeU, degreeV, nu, nv) {
    async function child(len) {
        const data = geometryResult(wasm, len);
        const [du, dv, rows, cols] = data;
        const wireframe = wasm.nurbs_surface_wireframe?.();
        check([du, dv, rows, cols].every(Number.isInteger) && rows > du && cols > dv);
        check(data.length === 6 + 4 * rows * cols + rows + cols + du + dv);
        const instance = await instantiate(module);
        writeVectors(instance, instance.mesh_values, data.subarray(4));
        check(instance.nurbs_surface_new(du, dv, rows, cols, true, true, true));
        if (wireframe) instance.nurbs_surface_set_wireframe(true);
        return surfaceApi(instance, module, du, dv, rows, cols);
    }
    function sample(u, v, kind) {
        check(Number.isFinite(u) && Number.isFinite(v) && u >= 0 && u <= 1 && v >= 0 && v <= 1);
        return Array.from(geometryResult(wasm, wasm.nurbs_surface_query(u, v, kind)));
    }
    function setLoops(loops) {
        check(Array.isArray(loops));
        const packed = [];
        let count = 0;
        for (const ring of loops) {
            check(Array.isArray(ring) && ring.length >= 3 && count + ring.length <= 4096);
            count += ring.length;
            packed.push(ring.length);
            for (const p of ring) {
                check(p?.length === 2);
                packed.push(p[0], p[1]);
            }
        }
        writeVectors(wasm, wasm.mesh_values, packed);
    }
    function coordinate(axis, x, inverse) {
        check((axis === "u" || axis === "v") && Number.isFinite(x));
        const result = wasm.nurbs_surface_coordinate(axis === "v", x, inverse);
        check(Number.isFinite(result));
        return result;
    }
    return {
        degreeU, degreeV, size: [nu, nv],
        toKnot: (axis, x) => coordinate(axis, x, false),
        fromKnot: (axis, x) => coordinate(axis, x, true),
        displayNormal: (u, v) => sample(u, v, 3),
        // This flag belongs to ChSurface. The visual shape has its own setting.
        isWireframe: () => Boolean(wasm.nurbs_surface_wireframe()),
        setWireframe(value) {
            check(typeof value === "boolean");
            wasm.nurbs_surface_set_wireframe(value);
        },
        definition() {
            const data = geometryResult(wasm, wasm.nurbs_surface_definition());
            const u = 4 + 3*nu*nv, v = u + nu + degreeU + 1, w = v + nv + degreeV + 1;
            check(data.length === w + nu*nv);
            const points = Array.from({length: nu}, (_, i) => Array.from({length: nv}, (_, j) => {
                const p = 4 + 3*(i*nv + j);
                return Array.from(data.subarray(p,p+3));
            }));
            const weights = Array.from({length: nu}, (_, i) => Array.from(data.subarray(w+i*nv,w+(i+1)*nv)));
            return {degreeU, degreeV, points, weights, knotsU: data.slice(u,v), knotsV: data.slice(v,w),
                wireframe: Boolean(wasm.nurbs_surface_wireframe())};
        },
        archive() {
            const n = wasm.nurbs_surface_archive();
            check(n > 0);
            return new TextDecoder().decode(new Uint8Array(wasm.memory.buffer, wasm.surface_bytes() >>> 0, n));
        },
        setControl(i, j, point, weight) {
            check(Number.isInteger(i) && i >= 0 && i < nu && Number.isInteger(j) && j >= 0 && j < nv);
            check(weight === undefined || (Number.isFinite(weight) && weight > 0));
            check(wasm.nurbs_surface_control(i, j, ...vector(point), weight !== undefined, weight ?? 0));
        },
        // Local CPU mesh snapshot. Wireframe segments use repeated start
        // indices [a,a,b] as in Irrlicht, unsuitable for collision input.
        irrlichtSurface({ resolution = [5,5], wireframe = false, color = [1,1,1] } = {}) {
            check(Array.isArray(resolution) && resolution.length === 2 && typeof wireframe === "boolean");
            for (const n of resolution) check(Number.isInteger(n) && n >= 1 && n <= 65536);
            const rgb = vector(color);
            for (const x of rgb) check(x >= 0 && x <= 1);
            const data = geometryResult(wasm, wasm.nurbs_surface_irrlicht(...resolution, wireframe, ...rgb));
            const n = data[0];
            return {
                resolution: resolution.slice(), wireframe, lighting: !wireframe, backfaceCulling: false,
                argb: data[1], bounds: {min: Array.from(data.slice(2,5)), max: Array.from(data.slice(5,8))},
                positions: Float32Array.from(data.subarray(8, 8 + 3*n)),
                normals: Float32Array.from(data.subarray(8 + 3*n, 8 + 6*n)),
                indices: Uint32Array.from(data.subarray(8 + 6*n)),
            };
        },
        async elevateDegree(axis) {
            check(typeof wasm.nurbs_surface_elevate_degree === "function" && (axis === "u" || axis === "v"));
            return child(wasm.nurbs_surface_elevate_degree(axis === "v"));
        },
        // Use an exact knot coordinate on the selected axis.
        async removeKnot(axis, knot) {
            check(typeof wasm.nurbs_surface_remove_knot === "function");
            check((axis === "u" || axis === "v") && Number.isFinite(knot));
            return child(wasm.nurbs_surface_remove_knot(axis === "v", knot));
        },
        // Tolerance applies to seven physical error probes per triangle.
        // Fails if the requested mesh cannot be produced within the budget.
        tessellateAdaptive({loops = [], tolerance, maxFaces = 65536, reverse = false}) {
            check(Number.isFinite(tolerance) && tolerance > 0 && typeof reverse === "boolean");
            check(Number.isInteger(maxFaces) && maxFaces >= 1 && maxFaces <= 65536);
            setLoops(loops);
            const out = geometryResult(wasm, wasm.nurbs_surface_adaptive(tolerance, maxFaces, reverse));
            const data = out.subarray(0,-2);
            return { ...surfaceData(data), uv: data.subarray(data.length - 2 * data[0]),
                passes: out.at(-2), maxDeviation: out.at(-1) };
        },
        // Polygon loops use normalized [u,v] pairs, outer boundary then holes.
        // As in parseObj, positions/indices are flat. uv and normals share the same indices.
        tessellate({ loops = [], levels = 3, reverse = false } = {}) {
            check(typeof wasm.nurbs_surface_mesh === "function");
            check(Number.isInteger(levels) && levels >= 0 && levels <= 7 && typeof reverse === "boolean");
            setLoops(loops);
            const data = geometryResult(wasm, wasm.nurbs_surface_mesh(levels, reverse));
            return { ...surfaceData(data), uv: data.subarray(data.length - 2 * data[0]) };
        },
        evaluate: (u, v) => sample(u, v, 0),
        normal: (u, v) => sample(u, v, 1),
        derivatives(u, v) {
            const d = sample(u, v, 2);
            return { du: d.slice(0, 3), dv: d.slice(3, 6), duu: d.slice(6, 9),
                duv: d.slice(9, 12), dvv: d.slice(12) };
        },
    };
}

// Chrono ChCheckpointASCII COMPONENT files store COM motion and shaft pairs
// in assembly order. The native system's binary checkpoint is separate.
export async function readChronoCheckpoint(source, text) {
    check(typeof text === "string" && text.length <= 64 * 1024 * 1024 && /^[\x00-\x7f]*$/.test(text));
    const wasm = await geometryInput(source, text);
    check(typeof wasm.chrono_checkpoint_read === "function");
    const data = geometryResult(wasm, wasm.chrono_checkpoint_read());
    const [time, n, m] = data;
    check(Number.isInteger(n) && Number.isInteger(m) && n >= 0 && m >= 0 && n + m <= 100000 &&
        data.length === 3 + 17 * n + 2 * m);
    const row = (i, width) => Array.from(data.subarray(i, i + width));
    const bodies = Array.from({ length: n }, (_, id) => {
        const i = 3 + 17 * id;
        return {
            position: row(i, 3), orientation: row(i + 3, 4), velocity: row(i + 7, 3),
            orientationRate: row(i + 10, 4), angularVelocity: row(i + 14, 3),
        };
    });
    const shafts = Array.from({ length: m }, (_, id) => row(3 + 17 * n + 2 * id, 2));
    return { time, bodies, shafts };
}

// Use angularVelocity in world axes or supply the original wxyz quaternion
// derivative as orientationRate. If both are given, they must agree.
export async function writeChronoCheckpoint(source, state) {
    check(Object.prototype.toString.call(state) === "[object Object]");
    const { time, bodies, shafts = [], ...unknown } = state;
    check(!Object.keys(unknown).length && Number.isFinite(time) && Array.isArray(bodies) &&
        Array.isArray(shafts) && bodies.length + shafts.length <= 100000);
    const data = new Float64Array(18 * bodies.length + 2 * shafts.length);
    let i = 0;
    function put(values, width) {
        check(values?.length === width);
        for (let j = 0; j < width; j++) {
            check(Number.isFinite(values[j]));
            data[i++] = values[j];
        }
    }
    for (const body of bodies) {
        check(Object.prototype.toString.call(body) === "[object Object]");
        const { position, orientation, velocity, angularVelocity, orientationRate, ...extra } = body;
        const mode = Number(angularVelocity !== undefined) + 2 * Number(orientationRate !== undefined);
        check(!Object.keys(extra).length && mode && angularVelocity !== null && orientationRate !== null);
        put(position, 3);
        put(orientation, 4);
        put(velocity, 3);
        put(orientationRate ?? [0, 0, 0, 0], 4);
        put(angularVelocity ?? [0, 0, 0], 3);
        data[i++] = mode;
    }
    for (const shaft of shafts) put(shaft, 2);
    const wasm = await instantiate(source);
    check(typeof wasm.chrono_checkpoint_write === "function");
    writeVectors(wasm, wasm.mesh_values, data);
    const length = wasm.chrono_checkpoint_write(time, bodies.length, shafts.length);
    check(length > 0);
    return new TextDecoder().decode(new Uint8Array(wasm.memory.buffer, wasm.mesh_text() >>> 0, length));
}

function isFunctionOrder(value) {
    return Number.isInteger(value) && value >= -2147483648 && value <= 2147483647;
}

function isScalarOperand(fn) {
    return typeof fn === "function" || typeof fn?.value === "function";
}

function scalarValue(fn, x) {
    return typeof fn === "function" ? fn(x) : fn.value(x);
}

// ChFunctionDerivative delegates to the operand's first derivative even
// when its own order metadata differs. Higher derivatives use Wasm stencils.
export async function createDerivative(source, operand, options = {}) {
    check(Object.prototype.toString.call(options) === "[object Object]");
    let { order = 1, ...extra } = options;
    check(!Object.keys(extra).length && isFunctionOrder(order));
    const { finite, difference, wrap } = scalarDifferences(await instantiate(source));
    let evaluating = false;
    const result = wrap(x => {
        check(!evaluating && Number.isFinite(x));
        evaluating = true;
        try {
            return operand.derivative === undefined
                ? difference(t => scalarValue(operand, t), x, 1)
                : finite(operand.derivative(x, 1));
        } finally {
            evaluating = false;
        }
    });
    Object.defineProperties(result, {
        order: { get: () => order },
        operand: { get: () => operand },
    });
    result.setOrder = value => {
        check(!evaluating && isFunctionOrder(value));
        order = value;
    };
    result.setOperand = fn => {
        check(!evaluating && fn !== result && isScalarOperand(fn));
        check(fn.derivative === undefined || typeof fn.derivative === "function");
        operand = fn;
    };
    result.setOperand(operand);
    return result;
}

// Sample the callback at Chrono's two endpoints per interval before
// transferring them together to the Wasm trapezoidal integrator.
export async function createIntegral(source, integrand, { start = 0, end = 1, samples = 2000, offset = 0, order = 1 } = {}) {
    const wasm = await instantiate(source);
    const extended = typeof wasm.integral_setup === "function";
    let current = { start, end, samples, offset, order };
    let building = false;
    function setup(options = {}) {
        check(!building && Object.prototype.toString.call(options) === "[object Object]");
        building = true;
        try {
            const { integrand: fn = integrand, start = current.start, end = current.end, samples = current.samples,
                offset = current.offset, order = current.order, ...extra } = options;
            check(Object.keys(extra).length === 0);
            check(isScalarOperand(fn) && Number.isInteger(samples) && samples >= 2 && samples <= 1_000_000);
            check([start, end, offset].every(Number.isFinite));
            check(isFunctionOrder(order) && (extended || order === 1));
            const step = (end - start) / (samples - 1);
            check(Number.isFinite(step) && step > 0 && start + step !== start && end - step !== end);
            const values = new Float64Array(2 * (samples - 1));
            for (let i = 1; i < samples; i++) {
                const b = start + i * step, a = b - step;
                check(Number.isFinite(b) && Number.isFinite(a));
                const left = scalarValue(fn, a), right = scalarValue(fn, b);
                check(Number.isFinite(left) && Number.isFinite(right));
                values[2 * i - 2] = left;
                values[2 * i - 1] = right;
            }
            writeVectors(wasm, wasm.mesh_values, values);
            check(extended ? wasm.integral_setup(start, end, samples, offset, order) :
                wasm.integral_init(start, end, samples, offset));
            current = { start, end, samples, offset, order };
            integrand = fn;
        } finally {
            building = false;
        }
    }
    setup();
    function read(x, onlyValue) {
        check(Number.isFinite(x));
        return geometryResult(wasm, wasm.integral_sample(x, onlyValue));
    }
    function setInterval(start, end) {
        check(!building && Number.isFinite(start) && Number.isFinite(end));
        check(wasm.integral_set_interval?.(start, end));
        current.start = start;
        current.end = end;
    }
    return {
        value: x => read(x, true)[0],
        sample: x => Array.from(read(x, false)),
        setup,
        // Only setup() evaluates a new integrand. Interval edits remap
        // the old table. SetNumSamples clears it even for the same count.
        get integrand() { return integrand; },
        setIntegrand(fn) {
            check(!building && isScalarOperand(fn));
            integrand = fn;
        },
        setInterval,
        setStart(start) { setInterval(start, current.end); },
        setEnd(end) { setInterval(current.start, end); },
        setSamples(samples) {
            check(!building && Number.isInteger(samples) && samples >= 2 && samples <= 1_000_000);
            check(wasm.integral_set_samples?.(samples));
            current.samples = samples;
        },
        setOffset(offset) {
            check(!building && Number.isFinite(offset) && wasm.integral_set_offset?.(offset));
            current.offset = offset;
        },
        setOrder(order) {
            check(!building && isFunctionOrder(order) && wasm.integral_set_order?.(order));
            current.order = order;
        },
        // Chrono records order but always performs one integration pass.
        settings() {
            if (!extended) return { ...current };
            const [start, end, samples, offset, order] = geometryResult(wasm, wasm.integral_settings());
            return { start, end, samples, offset, order };
        },
    };
}

// Both profiles return [value, velocity, acceleration, jerk].
export async function createMotionProfiles(source) {
    const wasm = await instantiate(source);
    function evaluate(kind, ...args) {
        check(args.every(Number.isFinite));
        return Array.from(geometryResult(wasm, wasm.motion_profile_sample(kind, ...args)));
    }
    return {
        constAcc(x, displacement, accelEnd, decelStart, duration) {
            return evaluate(0, x, displacement, accelEnd, decelStart, duration, 0);
        },
        fillet3(x, width, start, end, startDer, endDer) {
            return evaluate(1, x, width, start, end, startDer, endDer);
        },
    };
}

// Choose symmetric [duration, acceleration time, jerk time] or positive
// [maximum speed, acceleration, jerk]. Samples follow ChFunctionConstJerk,
// including its final-state fallback for negative times.
export async function createConstantJerk(source, { q0, q1, v0 = 0, v1 = 0, times, limits } = {}) {
    check([q0, q1, v0, v1].every(Number.isFinite));
    check((times === undefined) !== (limits === undefined));
    const params = vector(times === undefined ? limits : times);
    const wasm = await instantiate(source);
    const count = wasm.constant_jerk_setup(Number(times === undefined), q0, q1, v0, v1, ...params);
    const data = geometryResult(wasm, count);
    return {
        duration: data[0],
        times: Array.from(data.subarray(0, 6)),
        limits: Array.from(data.subarray(6, 9)),
        reached: Array.from(data.subarray(9)),
        sample(t) {
            check(Number.isFinite(t));
            return Array.from(geometryResult(wasm, wasm.constant_jerk_sample(t)));
        }
    };
}

// ChFunctionRotationSQUAD interpolates signed WXYZ controls at the knots.
export async function createSquad(source, options) {
    check(Object.prototype.toString.call(options) === "[object Object]");
    const { rotations, knots, closed = false, ...unknown } = options;
    check(!Object.keys(unknown).length && typeof closed === "boolean");
    check(Array.isArray(rotations) && rotations.length >= 2 &&
        rotations.length + (closed ? 1 : 0) <= 1_000_000);
    const count = rotations.length;
    const array = a => Array.isArray(a) || ArrayBuffer.isView(a);
    check(knots === undefined || (array(knots) && knots.length === count));
    const controls = new Float64Array(4 * count);
    for (let i = 0; i < count; i++) {
        const q = rotations[i];
        check(array(q) && q.length === 4 && Array.from(q).every(Number.isFinite));
        controls.set(q, 4 * i);
    }
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, controls, knots ?? []);
    check(wasm.squad_new?.(count, Number(closed)));
    return {
        orientation(s) {
            check(Number.isFinite(s));
            return Array.from(geometryResult(wasm, wasm.squad_sample(s, 0, 0, 0)));
        },
        evaluate(t, space = x => x) {
            check(Number.isFinite(t) && typeof space === "function");
            const before = space(t - 1e-4), s = space(t), after = space(t + 1e-4);
            check([before, s, after].every(Number.isFinite));
            const size = wasm.squad_sample(s, before, after, 1);
            check(size === 10);
            const values = Array.from(geometryResult(wasm, size));
            return { rotation: values.slice(0, 4), angularVelocity: values.slice(4, 7),
                angularAcceleration: values.slice(7) };
        },
    };
}

async function rotationLaw(source, mode, inputs) {
    const wasm = await instantiate(source);
    check(typeof wasm.rotation_law_sample === "function");
    function sample(t, rates) {
        check(Number.isFinite(t));
        writeVectors(wasm, wasm.mesh_values, ...inputs(t, rates));
        const size = wasm.rotation_law_sample(mode, Number(rates));
        check(size === (rates ? 10 : 4));
        return Array.from(geometryResult(wasm, size));
    }
    return {
        orientation: t => sample(t, false),
        evaluate(t) {
            const values = sample(t, true);
            return { rotation: values.slice(0, 4), angularVelocity: values.slice(4, 7),
                angularAcceleration: values.slice(7) };
        },
    };
}

// Each scalar function supplies radians. Like ChFunctionRotation, evaluate
// samples neighboring times even when t lies at an endpoint of the motion.
export async function createRotationAngles(source, options = {}) {
    check(Object.prototype.toString.call(options) === "[object Object]");
    const zero = () => 0;
    const { sequence = "XYZ", a = zero, b = zero, c = zero, ...unknown } = options;
    const index = ["ZXZ", "ZXY", "ZYX", "XYZ"].indexOf(sequence);
    check(index >= 0 && !Object.keys(unknown).length && [a, b, c].every(f => typeof f === "function"));
    const angles = t => [a(t), b(t), c(t)];
    return rotationLaw(source, index + 2, (t, rates) => rates
        ? [angles(t - 1e-4), angles(t), angles(t + 1e-4)] : [angles(t)]);
}

// angle(t) supplies [angle, speed, acceleration] in radians. Four-entry
// Chrono scalar samples are also accepted. The third derivative is unused.
export async function createRotationAxis(source, options = {}) {
    check(Object.prototype.toString.call(options) === "[object Object]");
    const { axis = [0, 0, 1], angle = () => [0, 0, 0], ...unknown } = options;
    const unit = vector(axis);
    check(!Object.keys(unknown).length && typeof angle === "function" && Math.abs(Math.hypot(...unit) - 1) <= 1e-10);
    return rotationLaw(source, 1, t => {
        const sample = angle(t);
        check((Array.isArray(sample) || ArrayBuffer.isView(sample)) && (sample.length === 3 || sample.length === 4));
        return [unit, [sample[0], sample[1], sample[2]]];
    });
}

// ChLinePath times use the sum of the piece durations. Arc angles are radians.
export async function createLinePath(source, { pieces, closed = false }) {
    check(typeof closed === "boolean" && Array.isArray(pieces) &&
        pieces.length >= 1 && pieces.length <= 100_000);
    function encode(piece) {
        const data = new Float64Array(13);
        check(piece && typeof piece === "object");
        const { type, duration = 1 } = piece;
        check(Number.isFinite(duration) && duration > 0);
        if (type === "segment") {
            data.set([0, duration, ...vector(piece.start), ...vector(piece.end)]);
        } else if (type === "bspline") {
            const { degree, points, knots, closed = false } = piece;
            check(Number.isInteger(degree) && degree >= 1 && degree <= 128 && typeof closed === "boolean");
            check(Array.isArray(points) && points.length > degree && points.length <= 1_000_000);
            const n = points.length;
            check(knots === undefined || knots?.length === n + degree + 1);
            const row = new Float64Array(13 + n * 3 + (knots?.length ?? 0));
            row.set([2, duration, degree, n, Number(knots !== undefined), Number(closed)]);
            for (let i = 0; i < n; i++) row.set(vector(points[i]), 13 + 3 * i);
            if (knots !== undefined) {
                check(Array.from(knots).every(Number.isFinite));
                row.set(knots, 13 + 3 * n);
            }
            return row;
        } else {
            check(type === "arc");
            const { center = [0, 0, 0], rotation = [1, 0, 0, 0], radius = 1,
                angle1 = 2 * Math.PI, angle2 = 0, counterclockwise = false } = piece;
            check([radius, angle1, angle2].every(Number.isFinite) &&
                radius > 0 && typeof counterclockwise === "boolean");
            data.set([1, duration, ...vector(center), ...vehicleRotation(rotation),
                radius, angle1, angle2, Number(counterclockwise)]);
        }
        return data;
    }
    const rows = Array.from(pieces, encode);
    const data = new Float64Array(rows.reduce((sum, row) => sum + row.length, 0));
    let offset = 0;
    for (const row of rows) {
        data.set(row, offset);
        offset += row.length;
    }
    const validIndex = i => Number.isInteger(i) && i >= 0 && i < 100_000;
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, data);
    check(wasm.line_path_new(closed));
    function sample(t, tangent) {
        check(Number.isFinite(t));
        return Array.from(geometryResult(wasm, wasm.line_path_sample(t, tangent)));
    }
    return registerCurve(wasm, {
        evaluate: t => sample(t, false),
        tangent: t => sample(t, true),
        duration: () => wasm.line_path_info(0),
        length(sampling = 1) {
            check(Number.isInteger(sampling) && sampling > 0 && sampling <= 1_000_000);
            const length = wasm.line_path_length(sampling);
            check(Number.isFinite(length));
            return length;
        },
        nearest(point, tolerance = 1e-4) {
            check(Number.isFinite(tolerance) && tolerance >= 0);
            const [parameter, ok] = geometryResult(wasm, wasm.line_path_nearest(...vector(point), tolerance));
            return { parameter, converged: Boolean(ok) };
        },
        durations: () => Array.from(geometryResult(wasm, wasm.line_path_durations())),
        insert(i, piece) {
            check(validIndex(i));
            writeVectors(wasm, wasm.mesh_values, encode(piece));
            check(wasm.line_path_insert(i));
        },
        erase(i) {
            check(validIndex(i) && wasm.line_path_erase(i));
        },
        setPieceDuration(i, duration) {
            check(validIndex(i) && Number.isFinite(duration) && wasm.line_path_retime(i, duration));
        },
        continuityMaxError: () => wasm.line_path_info(2),
        setDuration(total) {
            check(Number.isFinite(total) && total > 0 && wasm.line_path_set_duration(total));
        },
    });
}

// Mutable motion sample with its own backward-difference history. Rotation
// samples use wxyz quaternions and local angular velocity and acceleration.
export async function createSetpoint(source, kind = "scalar") {
    const code = ["scalar", "position", "rotation"].indexOf(kind);
    const modes = ["zero", "first", "second", "override"];
    check(code >= 0);
    const wasm = await instantiate(source);
    check(typeof wasm.setpoint_set === "function" && typeof wasm.setpoint_sample === "function" &&
        typeof wasm.setpoint_reset === "function" && typeof wasm.setpoint_mode === "function" &&
        typeof wasm.setpoint_set_mode === "function");
    const ordinate = value => code === 0 ? [value] : code === 1 ? vector(value) : vehicleRotation(value);
    const rate = value => code === 0 ? [value] : vector(value);
    function set(value, x) {
        check(Number.isFinite(x));
        writeVectors(wasm, wasm.mesh_values, ordinate(value));
        check(wasm.setpoint_set(code, x));
    }
    return {
        set,
        setWithDerivatives(value, velocity, acceleration) {
            writeVectors(wasm, wasm.mesh_values, ordinate(value), rate(velocity), rate(acceleration));
            check(wasm.setpoint_set(code, 0));
        },
        sample(x) {
            check(Number.isFinite(x));
            const count = wasm.setpoint_sample(code, x);
            check(count === [3, 9, 10][code]);
            const row = Array.from(geometryResult(wasm, count));
            if (code === 0) return { value: row[0], velocity: row[1], acceleration: row[2] };
            return { value: row.slice(0, -6), velocity: row.slice(-6, -3), acceleration: row.slice(-3) };
        },
        reset(x = 0) { check(Number.isFinite(x) && wasm.setpoint_reset(code, x)); },
        mode() { return modes[wasm.setpoint_mode(code)]; },
        setMode(mode) {
            const index = modes.indexOf(mode);
            check(index >= 0 && wasm.setpoint_set_mode(code, index));
        },
        ...(code === 0 ? {
            update(x, callback) {
                check(Number.isFinite(x) && typeof callback === "function");
                set(callback(x), x);
            },
        } : {}),
    };
}

// Standalone scalar laws share the Rust functions used by the native library.
export async function createScalarFunctions(source) {
    const wasm = await instantiate(source);
    check(typeof wasm.scalar_sample === "function" && typeof wasm.scalar_table === "function");
    const sample = (kind, ...inputs) => {
        check(inputs.every(Number.isFinite));
        return Array.from(geometryResult(wasm, wasm.scalar_sample(kind, ...inputs, 0, 0, 0, 0)));
    };
    let current;
    function polynomial(kind, x, coefficients) {
        check((Array.isArray(coefficients) || ArrayBuffer.isView(coefficients)) &&
            coefficients.length > 0 && coefficients.length <= 1_000_000);
        writeVectors(wasm, wasm.mesh_values, coefficients);
        return sample(kind, x);
    }
    function interpolator(points, extrapolate = false) {
        check(Array.isArray(points) && points.length <= 1_000_000 && typeof extrapolate === "boolean");
        const pairs = new Float64Array(2 * points.length);
        for (let i = 0; i < points.length; i++) {
            const p = points[i];
            check(p?.length === 2 && Number.isFinite(p[0]) && Number.isFinite(p[1]));
            pairs[2 * i] = p[0];
            pairs[2 * i + 1] = p[1];
        }
        // Keep only one compiled table in Wasm. Each closure owns a snapshot
        // of its input so callers can switch between independent functions.
        function select() {
            if (current === pairs) return;
            writeVectors(wasm, wasm.mesh_values, pairs);
            check(wasm.scalar_table(extrapolate));
            current = pairs;
        }
        select();
        return x => {
            select();
            return sample(8, x);
        };
    }
    return {
        constant: value => sample(0, value),
        ramp: (x, intercept, slope) => sample(1, x, intercept, slope),
        sine: (x, amplitude, hz, phase = 0, shift = 0) => sample(2, x, amplitude, hz, phase, shift),
        polynomial: (x, coefficients) => polynomial(3, x, coefficients),
        chronoPolynomial: (x, coefficients) => polynomial(9, x, coefficients),
        poly23: (x, amplitude, start, end) => sample(4, x, amplitude, start, end),
        poly345: (x, height, width) => sample(5, x, height, width),
        cycloidal: (x, height, width) => sample(6, x, height, width),
        sineStep: (x, x1, y1, x2, y2) => sample(7, x, x1, y1, x2, y2),
        interpolator,
        interpolate: (x, points, extrapolate) => interpolator(points, extrapolate)(x)
    };
}

// Callbacks return [value, velocity, acceleration, jerk]. Copy the grid before
// invoking user code so nested analysis cannot overwrite the current samples.
export async function createFunctionAnalysis(source) {
    const wasm = await instantiate(source);
    function grid(f, xmin, xmax, step, table) {
        check(typeof f === "function" && [xmin, xmax, step].every(Number.isFinite));
        const size = wasm.analysis_grid(xmin, xmax, step, table);
        check(size > 0);
        return size === 1 ? [] : geometryResult(wasm, size - 1);
    }
    function sampleValues(values) {
        check((Array.isArray(values) || ArrayBuffer.isView(values)) && values.length === 4);
        return values;
    }
    return {
        // OutputToASCIIFile accepts a sample count. Include both ends by
        // repeated addition, and preserve Chrono's eight significant digits.
        outputAscii(f, xmin, xmax, samples, delimiter = ",") {
            check(typeof wasm.analysis_ascii_grid === "function" && typeof f === "function");
            check([xmin, xmax].every(Number.isFinite) && Number.isInteger(samples) && samples >= 2 && samples <= 1_000_000);
            check(typeof delimiter === "string" && delimiter.length === 1 && /[\t -~]/.test(delimiter));
            const values = geometryResult(wasm, wasm.analysis_ascii_grid(xmin, xmax, samples));
            for (let i = 0; i < values.length; ++i) {
                const v = f(values[i]);
                const y = typeof v === "number" ? v : sampleValues(v)[0];
                check(Number.isFinite(y));
                values[i] = y;
            }
            writeVectors(wasm, wasm.mesh_values, values);
            const size = wasm.analysis_ascii(xmin, xmax, delimiter.charCodeAt(0));
            check(size > 0);
            return new TextDecoder().decode(new Uint8Array(wasm.memory.buffer, wasm.mesh_text() >>> 0, size));
        },
        coefficients(kind = "default", ...args) {
            const code = ["default", "poly23", "poly345", "constAcc"].indexOf(kind);
            check(typeof wasm.analysis_coefficients === "function" && code >= 0);
            check(args.length === (code === 3 ? 3 : 0) && args.every(Number.isFinite));
            const [positiveAcceleration, negativeAcceleration, velocity] = geometryResult(wasm,
                wasm.analysis_coefficients(code, ...args));
            return { positiveAcceleration, negativeAcceleration, velocity };
        },
        // Chrono seeds max with 2^-1022, even for all-negative data.
        // squaredMean is RMS. Integral includes only complete trapezoids.
        analyze(f, xmin, xmax, step, derivative = 0) {
            check(Number.isInteger(derivative) && derivative >= -2147483648 && derivative <= 2147483647);
            const index = derivative >= 1 && derivative <= 3 ? derivative : 0;
            const values = grid(f, xmin, xmax, step, 0);
            for (let i = 0; i < values.length; ++i) {
                const value = sampleValues(f(values[i]))[index];
                check(Number.isFinite(value));
                values[i] = value;
            }
            writeVectors(wasm, wasm.mesh_values, values);
            const data = geometryResult(wasm, wasm.analysis_statistics(step));
            const [count, max, min, mean, squaredMean, integral] = data;
            return { count, max, min, mean, squaredMean, integral };
        },
        // SampleUpToDerN truncates (xmax - xmin) / step to get the row count.
        sampleUpTo(f, xmin, xmax, step, order = 0) {
            check(Number.isInteger(order) && order >= 0 && order <= 3);
            return Array.from(grid(f, xmin, xmax, step, 1), x => {
                const row = Array.from(sampleValues(f(x))).slice(0, order + 1);
                check(row.every(Number.isFinite));
                return [x, ...row];
            });
        },
    };
}

// Compose scalar callbacks using Chrono's operator and forward-difference
// rules. For "derivative", options.derivative can supply the analytic slope.
export async function createFunctionOperator(source, kind, first, second, options = {}) {
    const code = ["add", "sub", "mul", "div", "pow", "max", "min", "modulo",
        "abs", "compose", "mirror", "repeat", "derivative"].indexOf(kind);
    const binary = code < 8 || code === 9;
    check(code >= 0 && typeof first === "function" && (!binary || typeof second === "function"));
    const { axis = 0, start = 0, width = 1, shift = 0, derivative } = options;
    const params = code === 10 ? [axis, 1, 0] : [start, width, shift];
    check(params.every(Number.isFinite) && (code !== 11 || width > 0));
    check(derivative === undefined || typeof derivative === "function");
    const wasm = await instantiate(source);
    const { finite, difference, wrap } = scalarDifferences(wasm);
    function value(x) {
        finite(x);
        if (code === 12) return derivative ? finite(derivative(x)) : difference(first, x, 1);
        const b = binary ? finite(second(x)) : 0;
        const argument = finite(wasm.operator_argument(code, x, b, ...params));
        return finite(wasm.operator_combine(code, finite(first(argument)), b));
    }
    return wrap(value);
}

// ChFunctionSequence. Supply a deterministic sample(localTime) returning
// [value, d1, d2, d3] per segment, or fillet:true for an automatic cubic.
export async function createSequence(source, segments, options = {}) {
    check(Array.isArray(segments) && segments.length > 0 && segments.length <= 100_000);
    check(Object.prototype.toString.call(options) === "[object Object]");
    let { start = 0, clamped = false, ...unknown } = options;
    check(!Object.keys(unknown).length && Number.isFinite(start) && typeof clamped === "boolean");
    function definition(segment, edit) {
        check(Object.prototype.toString.call(segment) === "[object Object]");
        const { duration, weight = 1, c0 = false, c1 = false, c2 = false,
            fillet = false, sample, ...rest } = segment;
        check(!Object.keys(rest).length && Number.isFinite(duration) && Number.isFinite(weight));
        check([c0, c1, c2, fillet].every(v => typeof v === "boolean"));
        check(fillet ? sample === undefined : typeof sample === "function");
        check(duration > 0 || (edit && !fillet));
        return { duration: Math.max(0, duration), weight, c0, c1, c2, fillet, sample };
    }
    function read(callback, t) {
        const result = callback(t);
        check(result?.length === 4);
        const values = Array.from(result);
        check(values.length === 4 && values.every(Number.isFinite));
        return values;
    }
    function endpoints(list, refresh = true) {
        const data = new Float64Array(11 * list.length);
        for (const [i, { duration, weight, c0, c1, c2, fillet, sample }] of list.entries()) {
            data.set([duration, weight, c0 | c1 << 1 | c2 << 2 | fillet << 3], 11 * i);
            if (refresh && !fillet) {
                data.set(read(sample, 0), 11 * i + 3);
                data.set(read(sample, duration), 11 * i + 7);
            }
        }
        return data;
    }
    let list = Array.from(segments, segment => definition(segment, false));
    const data = endpoints(list);
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, data);
    let end = wasm.sequence_new(start, clamped);
    check(Number.isFinite(end));

    // Callbacks may inspect the sequence, but must not change a fit while
    // the endpoint table or the forward derivative stencil is in use.
    let busy = false;
    function guarded(action) {
        check(!busy);
        busy = true;
        try { return action(); } finally { busy = false; }
    }
    function node(index) {
        check(Number.isInteger(index) && index >= 0 && index < list.length && wasm.sequence_node);
        const [start, end, duration, weight, mask, ...offsets] =
            geometryResult(wasm, wasm.sequence_node(index));
        return { start, end, duration, weight, c0: !!(mask & 1), c1: !!(mask & 2), c2: !!(mask & 4),
            fillet: !!(mask & 8), sample: list[index].sample, offsets };
    }
    function update(next, operation, index, refresh = true) {
        check(typeof operation === "function");
        writeVectors(wasm, wasm.mesh_values, endpoints(next, refresh));
        const result = operation(index);
        check(Number.isFinite(result));
        list = next;
        end = result;
    }
    return {
        get start() { return start; },
        get end() { return end; },
        get clamped() { return clamped; },
        get length() { return list.length; },
        node,
        // SetStartArg changes the declared start. Setup moves the actual nodes.
        setStart(value) {
            check(!busy && Number.isFinite(value) && wasm.sequence_set_start?.(value));
            start = value;
        },
        setClamped(value) {
            check(!busy && typeof value === "boolean" && wasm.sequence_set_clamped?.(value));
            clamped = value;
        },
        setup() {
            guarded(() => update(list, wasm.sequence_setup));
        },
        setNode(index, changes) {
            guarded(() => {
                const active = node(index);
                check(Object.prototype.toString.call(changes) === "[object Object]");
                const patch = { ...changes };
                if ("end" in patch) {
                    check(!("duration" in patch) && Number.isFinite(patch.end));
                    patch.duration = Math.max(patch.end, active.start) - active.start;
                    delete patch.end;
                }
                if (patch.fillet === true && !("sample" in patch)) patch.sample = undefined;
                if ("sample" in patch && !("fillet" in patch)) patch.fillet = false;
                const next = list.slice();
                next[index] = definition({ ...next[index], ...patch }, true);
                update(next, wasm.sequence_setup);
            });
        },
        // Insert before a zero-based node, or append at length. The new
        // fit uses the retained cubic metadata at the shifted indices.
        insert(index, segment) {
            guarded(() => {
                check(Number.isInteger(index) && index >= 0 && index <= list.length && list.length < 100_000);
                const next = list.slice();
                next.splice(index, 0, definition(segment, false));
                update(next, wasm.sequence_insert, index);
            });
        },
        // As in RemoveFunct(0) and RemoveFunct(-1), removing either end
        // does not evaluate any callback or refresh surviving segments.
        remove(index) {
            guarded(() => {
                check(Number.isInteger(index) && index >= 0 && index < list.length && list.length > 1);
                const next = list.slice();
                next.splice(index, 1);
                update(next, wasm.sequence_remove, index, index > 0 && index < next.length);
            });
        },
        weight(x) {
            check(Number.isFinite(x));
            return wasm.sequence_weight(x);
        },
        sample(x) {
            return guarded(() => {
                check(Number.isFinite(x));
                const requests = geometryResult(wasm, wasm.sequence_requests(x));
                const values = [];
                for (let i = 0; i < requests.length; i += 2) {
                    if (requests[i] >= 0) values.push(...read(list[requests[i]].sample, requests[i + 1]));
                }
                writeVectors(wasm, wasm.mesh_values, values);
                return Array.from(geometryResult(wasm, wasm.sequence_sample(x)));
            });
        },
    };
}

async function positionLaw(source, mode, position, inputs) {
    const wasm = await instantiate(source);
    check(typeof wasm.position_law_sample === "function");
    return {
        position(t) {
            check(Number.isFinite(t));
            return vector(position(t));
        },
        evaluate(t) {
            check(Number.isFinite(t));
            writeVectors(wasm, wasm.mesh_values, ...inputs(t));
            const size = wasm.position_law_sample(mode);
            check(size === 9);
            const values = Array.from(geometryResult(wasm, size));
            return { position: values.slice(0, 3), velocity: values.slice(3, 6), acceleration: values.slice(6) };
        },
    };
}

// Each position callback supplies XYZ. ChFunctionPosition uses two successive
// forward differences, each with step 1e-4, for the default acceleration.
export async function createPositionFunction(source, position) {
    check(typeof position === "function");
    return positionLaw(source, 0, position, t => [
        vector(position(t)), vector(position(t + 1e-4)), vector(position(t + 1e-4 + 1e-4)),
    ]);
}

// Scalar laws supply [value, first derivative, second derivative]. Accept the
// four-component samples from Chrono profiles, ignoring the third derivative.
function positionScalar(law, t) {
    const s = law(t);
    check((Array.isArray(s) || ArrayBuffer.isView(s)) && (s.length === 3 || s.length === 4));
    return vector([s[0], s[1], s[2]]);
}

export async function createPositionXYZ(source, options = {}) {
    check(Object.prototype.toString.call(options) === "[object Object]");
    const zero = () => [0, 0, 0];
    const { x = zero, y = zero, z = zero, ...unknown } = options;
    const axes = [x, y, z];
    check(!Object.keys(unknown).length && axes.every(f => typeof f === "function"));
    const samples = t => axes.map(f => positionScalar(f, t));
    return positionLaw(source, 1, t => samples(t).map(s => s[0]), samples);
}

// Accept a LinePath, LineBSpline or Nurbs object. ChFunctionPositionLine
// differences the original line at t for acceleration, even with a space law.
export async function createPositionLine(source, options = {}) {
    check(Object.prototype.toString.call(options) === "[object Object]");
    const zero = () => [0, 0, 0];
    const { line = { evaluate: zero, tangent: zero }, space = t => [t, 1, 0], ...unknown } = options;
    check(!Object.keys(unknown).length && typeof space === "function" &&
        typeof line?.evaluate === "function" && typeof line.tangent === "function");
    const at = u => vector(line.evaluate(u));
    return positionLaw(source, 2, t => at(positionScalar(space, t)[0]), t => {
        const [u, speed] = positionScalar(space, t);
        return [at(u), vector(line.tangent(u)), [speed], at(t - 1e-4), at(t), at(t + 1e-4)];
    });
}

// ChLineCam. The motion callback receives radians and returns displacement
// plus its first two angular derivatives, or a four-entry Chrono sample.
export async function createCam(source, options) {
    check(Object.prototype.toString.call(options) === "[object Object]");
    const { type, origin = [0, 0], phase = 0, negative = false, internal = false,
        motion = () => [0, 0, 0], ...geometry } = options;
    const kinds = ["translatingInline", "translatingOffset", "translatingFlat",
        "oscillatingRoller", "oscillatingFlat"];
    const kind = kinds.indexOf(type);
    check(kind >= 0 && typeof negative === "boolean" && typeof internal === "boolean" &&
        typeof motion === "function" && Number.isFinite(phase) && origin?.length === 2);
    const [x, y] = Array.from(origin);
    const names = [
        ["baseRadius", "rollerRadius"], ["baseRadius", "rollerRadius", "offset"],
        ["baseRadius"], ["rollerRadius", "armLength", "distance", "angle0"],
        ["offset", "distance", "angle0"],
    ][kind];
    const args = names.map(name => geometry[name]);
    check(Object.keys(geometry).length === names.length && [x, y, ...args].every(Number.isFinite));
    while (args.length < 4) args.push(0);
    const wasm = await instantiate(source);
    const baseRadius = wasm.cam_new(kind, ...args, x, y, phase, negative, internal);
    check(Number.isFinite(baseRadius));
    return {
        baseRadius,
        evaluate(u) {
            check(Number.isFinite(u) && u >= 0 && u <= 1);
            const value = motion(wasm.cam_motion_angle(u));
            check((Array.isArray(value) || ArrayBuffer.isView(value)) &&
                (value.length === 3 || value.length === 4));
            const law = vector([value[0], value[1], value[2]]);
            const [px, py, pz, pressureAngle, curvatureRadius] =
                geometryResult(wasm, wasm.cam_evaluate(u, ...law));
            return { point: [px, py, pz], pressureAngle, curvatureRadius };
        },
    };
}


// ChFunction evaluates numerical derivatives by repeatedly applying
// the same forward rule. Wasm selects the stencil for each callback.
function scalarDifferences(wasm) {
    function finite(value) {
        check(Number.isFinite(value));
        return value;
    }
    function difference(f, x, order) {
        const points = geometryResult(wasm, wasm.operator_points(x, order));
        const values = points.map(t => finite(f(finite(t))));
        writeVectors(wasm, wasm.mesh_values, values);
        return finite(wasm.operator_difference(x, order));
    }
    function wrap(value, { first, second, third } = {}) {
        const methods = [value, first, second, third];
        function derivative(x, order = 1) {
            finite(x);
            check(Number.isInteger(order) && order >= -2147483648 && order <= 2147483647);
            if (order < 1 || order > 3) return value(x);
            let base = order;
            while (methods[base] === undefined) --base;
            const callback = methods[base];
            return base === order ? finite(callback(x)) : difference(callback, x, order - base);
        }
        value.derivative = derivative;
        value.sample = x => [value(x), derivative(x, 1), derivative(x, 2), derivative(x, 3)];
        return value;
    }
    return { finite, difference, wrap };
}

// Custom ChFunction overrides are optional. Missing derivatives difference
// the nearest lower callback, matching the virtual GetDer/GetDer2 calls.
export async function createFunctionLambda(source, f, overrides = {}) {
    check(typeof f === "function" && Object.prototype.toString.call(overrides) === "[object Object]");
    const { first, second, third, weight = () => 1, update = () => {}, ...extra } = overrides;
    check(!Object.keys(extra).length && typeof weight === "function" && typeof update === "function");
    check([first, second, third].every(v => v === undefined || typeof v === "function"));
    const { finite, wrap } = scalarDifferences(await instantiate(source));
    const value = wrap(x => finite(f(finite(x))), { first, second, third });
    value.weight = x => finite(weight(finite(x)));
    value.update = x => { update(finite(x)); };
    return value;
}

function packArmPose(frame) {
    check(frame && typeof frame === "object");
    return [...vector(frame.position), ...vehicleRotation(frame.rotation)];
}

function armPose(values, i = 0) {
    return { position: values.slice(i, i + 3), rotation: values.slice(i + 3, i + 7) };
}

// Marker geometry, gravity compensation and inverse dynamics of IndustrialRobot6dof.
export async function createIndustrialArm(source, {
    lengths, base = { position: [0, 0, 0], rotation: [1, 0, 0, 0] }, masses = [1, 1, 1, 1, 1, 1], payload, ...extra
} = {}) {
    check(!Object.keys(extra).length && lengths?.length === 4 && masses?.length === 6);
    const wasm = await instantiate(source);
    const attached = [];
    if (payload !== undefined) {
        check(payload && typeof payload === "object");
        // Kilograms, tool-local COM offset (m) and diagonal central inertia (kg m²).
        const { mass, offset = [0, 0, 0], inertia = [0, 0, 0], ...unknown } = payload;
        check(!Object.keys(unknown).length && Number.isFinite(mass) && mass > 0);
        attached.push([mass], vector(offset), vector(inertia));
    }
    writeVectors(wasm, wasm.mesh_values, lengths, packArmPose(base), masses, ...attached);
    const data = Array.from(geometryResult(wasm, wasm.industrial_arm_new()));
    let activeDrive;
    function snapshot(size) {
        check(size === 44);
        const row = Array.from(geometryResult(wasm, size));
        return { time: row[0], tool: armPose(row, 1), joints: row.slice(8, 14), rates: row.slice(14, 20),
            drift: row.slice(20, 26), reactions: Array.from({ length: 6 }, (_, i) => row.slice(26 + 3 * i, 29 + 3 * i)) };
    }
    return {
        frames: Array.from({ length: 7 }, (_, i) => armPose(data, 7 * i)),
        // Start at rest. Each arm owns one active drive. A successful restart
        // invalidates its previous drive. Payload moments must be positive.
        torqueDrive(gravity = [0, -9.81, 0]) {
            check(typeof wasm.industrial_arm_drive === "function" && wasm.industrial_arm_drive(...vector(gravity)));
            const drive = {
                state() {
                    check(activeDrive === drive);
                    return snapshot(wasm.industrial_arm_drive_state());
                },
                // Six torques in N m. Reactions are forces in the parent joint frames.
                step(dt, torques) {
                    check(Number.isFinite(dt) && dt > 0 && torques?.length === 6);
                    writeVectors(wasm, wasm.mesh_values, torques);
                    check(activeDrive === drive);
                    return snapshot(wasm.industrial_arm_drive_step(dt));
                },
            };
            activeDrive = drive;
            return drive;
        },
        // Radians and seconds in shoulder-to-tool order. Returns six motor torques in N m.
        // Load on the tool: world force and moment, tool-local offset from the tool center.
        inverseDynamics(joints, rates, accelerations, gravity = [0, -9.81, 0], load = undefined) {
            check(joints?.length === 6 && rates?.length === 6 && accelerations?.length === 6);
            const wrench = [];
            if (load !== undefined) {
                check(load && typeof load === "object" && !Array.isArray(load) && !ArrayBuffer.isView(load));
                const { force = [0, 0, 0], moment = [0, 0, 0], offset = [0, 0, 0], ...extra } = load;
                check(!Object.keys(extra).length);
                wrench.push(vector(force), vector(moment), vector(offset));
            }
            writeVectors(wasm, wasm.mesh_values, joints, rates, accelerations, vector(gravity), ...wrench);
            return Array.from(geometryResult(wasm, wasm.industrial_arm_inverse()));
        },
        sample(joints, gravity = [0, -9.81, 0]) {
            check(joints?.length === 6);
            writeVectors(wasm, wasm.mesh_values, joints, vector(gravity));
            const row = Array.from(geometryResult(wasm, wasm.industrial_arm_sample()));
            return { tool: armPose(row), compensation: row.slice(7, 13),
                centers: Array.from({ length: 6 }, (_, i) => row.slice(13 + i * 3, 16 + i * 3)) };
        }
    };
}

// SCARA frames are absolute shoulder, elbow, wrist, screw and tool poses.
// Joint values are [angle1, angle2, angle3, travel], angles in radians.
export async function createScara(source, { frames, lengths }) {
    check(Array.isArray(frames) && frames.length === 5 && lengths?.length === 5);
    const poses = Array.from(frames, packArmPose);
    const dimensions = Array.from(lengths);
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, ...poses, dimensions);
    check(wasm.scara_new());
    return {
        forward(joints) {
            check(joints?.length === 4);
            const q = Array.from(joints);
            check(q.length === 4 && q.every(Number.isFinite));
            const pose = Array.from(geometryResult(wasm, wasm.scara_forward(...q)));
            return armPose(pose);
        },
        // Chrono clamps unreachable wrist radii and uses rotation magnitude.
        inverse(target, rightElbow = true) {
            check(typeof rightElbow === "boolean");
            writeVectors(wasm, wasm.mesh_values, packArmPose(target));
            return Array.from(geometryResult(wasm, wasm.scara_inverse(rightElbow)));
        },
    };
}

// Six revolute joints and tool, in absolute zero-angle poses. The two
// shoulder/elbow corrections and all motor angles are expressed in radians.
// Omit [H, L1, L2, L3] to measure lengths from the initial frames.
export async function createSphericalArm(source, options) {
    check(Object.prototype.toString.call(options) === "[object Object]");
    const { frames, verticalAngles, lengths, ...unknown } = options;
    check(!Object.keys(unknown).length && Array.isArray(frames) && frames.length === 7);
    function numbers(values, size) {
        check((Array.isArray(values) || ArrayBuffer.isView(values)) && values.length === size);
        return Array.from(values);
    }
    const poses = Array.from(frames, packArmPose);
    const angles = numbers(verticalAngles, 2);
    const dimensions = lengths === undefined ? [] : numbers(lengths, 4);
    const wasm = await instantiate(source);
    check(typeof wasm.spherical_arm_new === "function");
    writeVectors(wasm, wasm.mesh_values, ...poses, angles, dimensions);
    check(wasm.spherical_arm_new());
    function output(count, expected) {
        check(count === expected);
        return Array.from(geometryResult(wasm, count));
    }
    function initial(relative) {
        const values = output(wasm.spherical_arm_frames(relative), 49);
        return Array.from({ length: 7 }, (_, i) => armPose(values, 7 * i));
    }
    function link(joints, index) {
        check(Number.isInteger(index) && index >= 0 && index <= 6);
        writeVectors(wasm, wasm.mesh_values, numbers(joints, 6));
        return armPose(output(wasm.spherical_arm_link(index), 7));
    }
    return {
        absoluteFrames: () => initial(0),
        relativeFrames: () => initial(1),
        lengths: () => output(wasm.spherical_arm_lengths(), 4),
        link,
        forward: joints => link(joints, 6),
        // Assumes IndustrialRobot6dof wrist axes. Chrono clamps unreachable
        // targets and sets angle 6 to zero at wrist lock. Verify with forward().
        inverse(target) {
            writeVectors(wasm, wasm.mesh_values, packArmPose(target));
            return output(wasm.spherical_arm_inverse(), 6);
        },
    };
}

// Procedural IndustrialRobotSCARA model. The supplied base is rotated from
// Z-up to Y-up exactly as in Chrono. Body masses include the fixed base.
export async function createScaraModel(source, options) {
    check(options && Object.keys(options).every(key => ["lengths", "base", "masses"].includes(key)));
    const { base = { position: [0, 0, 0], rotation: [1, 0, 0, 0] } } = options;
    const array = (input, size) => {
        check(input?.length === size);
        const values = Array.from(input);
        check(values.length === size && values.every(Number.isFinite));
        return values;
    };
    const lengths = array(options.lengths, 5);
    const masses = array(options.masses === undefined ? [1, 1, 1, 1, 1] : options.masses, 5);
    const position = array(base?.position, 3), rotation = array(base?.rotation, 4);
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, lengths, position, rotation, masses);
    const model = Array.from(geometryResult(wasm, wasm.scara_model_create()));
    const poses = (data, start) => Array.from({ length: 5 }, (_, i) => {
        const offset = start + 7 * i;
        return armPose(data, offset);
    });
    return {
        lengths, masses, mass: model[0], frames: poses(model, 1),
        // q = [shoulder, elbow, wrist, travel], with angles in radians.
        sample(q, gravity = [0, -9.81, 0]) {
            writeVectors(wasm, wasm.mesh_values, array(q, 4), array(gravity, 3));
            const data = Array.from(geometryResult(wasm, wasm.scara_model_sample()));
            const markers = poses(data, 35);
            return {
                bodies: poses(data, 0), markers, tool: markers[4],
                centerOfMass: data.slice(70, 73), potential: data[73], compensation: data.slice(74),
            };
        },
    };
}

// Absolute home frames from base through tool. Joint angles are radians
// around each parent frame's local Z axis.
export async function createNumericalArm(source, frames) {
    check(Array.isArray(frames) && frames.length >= 2 && frames.length <= 65);
    const dof = frames.length - 1;
    const home = Array.from(frames, packArmPose);
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, ...home);
    check(wasm.numerical_arm_setup());
    return {
        dof,
        forward(q, link = dof) {
            check(q?.length === dof && Number.isInteger(link) && link >= 0 && link <= dof);
            writeVectors(wasm, wasm.mesh_values, q);
            const data = Array.from(geometryResult(wasm, wasm.numerical_arm_forward(link)));
            return armPose(data);
        },
        inverse(target, initial, { tolerance = 1e-6, maxIterations = 10, substeps = 0 } = {}) {
            check(initial?.length === dof && Number.isFinite(tolerance) && tolerance > 0);
            check(Number.isInteger(maxIterations) && maxIterations > 0 && Number.isInteger(substeps)
                && substeps >= 0 && maxIterations * (substeps + 1) <= 10000);
            writeVectors(wasm, wasm.mesh_values, packArmPose(target), initial);
            const count = wasm.numerical_arm_inverse(tolerance, maxIterations, substeps);
            if (!count) throw new RangeError("Inverse kinematics failed to converge");
            return Array.from(geometryResult(wasm, count));
        }
    };
}

// Copter<nop>: a chassis with propellers on speed motors. Thrust and back torque follow
// Ct rho rps^2 Dp^4 and Cp rho rps^2 Dp^5 / 2 pi. The model "littleHexy" is Little_Hexy.
export async function createCopter(source, options = {}) {
    check(Object.prototype.toString.call(options) === "[object Object]");
    const { model = "littleHexy", position = [0, 0, 0], gravity = -9.81, drag, air, ...unknown } = options;
    check(!Object.keys(unknown).length && (model === "littleHexy" || Object.prototype.toString.call(model) === "[object Object]") &&
        Number.isFinite(gravity));
    const [x, y, z] = vector(position);
    const wasm = await instantiate(source);
    if (model === "littleHexy") {
        check(wasm.copter_init(0, x, y, z, gravity));
    } else {
        const { chassisMass, chassisInertia, propeller, positions, clockwise, zUp = true } = model;
        check(propeller && Array.isArray(positions) && positions.length > 0 && positions.length <= 64 &&
            Array.isArray(clockwise) && clockwise.length === positions.length && typeof zUp === "boolean" &&
            clockwise.every(c => typeof c === "boolean"));
        const { mass, inertia, diameter, thrustCoeff, powerCoeff, maxRpm } = propeller;
        const values = [chassisMass, ...vector(chassisInertia), mass, ...vector(inertia), diameter, thrustCoeff, powerCoeff,
            maxRpm, Number(zUp), ...positions.flatMap((p, i) => [...vector(p), Number(clockwise[i])])];
        writeVectors(wasm, wasm.mesh_values, values);
        check(wasm.copter_init(1, x, y, z, gravity));
    }
    if (drag !== undefined || air !== undefined) {
        const { coefficient = 0, surface = 0 } = drag ?? {};
        const { initialAltitude = 0, groundTemperature = 298, temperature = 298, groundPressure = 101325 } = air ?? {};
        check(wasm.copter_air(coefficient, surface, initialAltitude, groundTemperature, temperature, groundPressure));
    }
    const control = (values, absolute) => {
        check(Array.isArray(values));
        writeVectors(wasm, wasm.mesh_values, values);
        check(wasm.copter_control(absolute));
    };
    return {
        // Bodies (chassis first): mass, position, rotation, principal inertia; and the world frame of each motor.
        model() {
            const data = geometryResult(wasm, wasm.copter_model());
            const n = (data.length / 18) | 0;
            check(data.length === 11 * (n + 1) + 7 * n);
            const bodies = Array.from({ length: n + 1 }, (_, i) => data.subarray(11 * i, 11 * i + 11)).map(r => ({
                mass: r[0], position: Array.from(r.slice(1, 4)), rotation: Array.from(r.slice(4, 8)), inertia: Array.from(r.slice(8, 11)),
            }));
            const motors = Array.from({ length: n }, (_, i) => data.subarray(11 * (n + 1) + 7 * i, 11 * (n + 1) + 7 * i + 7))
                .map(r => ({ position: Array.from(r.slice(0, 3)), rotation: Array.from(r.slice(3, 7)) }));
            return { bodies, motors };
        },
        // Thrusts, back torques, air data and drag for given motor speeds, chassis velocity and position.
        laws({ speeds, velocity, position }) {
            check(Array.isArray(speeds));
            const [vx, vy, vz] = vector(velocity), [px, py, pz] = vector(position);
            writeVectors(wasm, wasm.mesh_values, speeds);
            const n = speeds.length;
            const r = geometryResult(wasm, wasm.copter_laws(vx, vy, vz, px, py, pz));
            check(r.length === 3 * n + 5);
            const at = k => Array.from(r.slice(k * n, (k + 1) * n));
            return { fractions: at(0), thrusts: at(1), torques: at(2), altitude: r[3 * n], temperature: r[3 * n + 1],
                pressure: r[3 * n + 2], density: r[3 * n + 3], drag: r[3 * n + 4] };
        },
        controlIncremental: values => control(values, false),
        controlAbsolute: values => control(values, true),
        step(dt) {
            check(Number.isFinite(dt) && dt > 0);
            const r = geometryResult(wasm, wasm.copter_step(dt));
            const n = (r.length - 19) / 4;
            check(Number.isInteger(n) && n > 0);
            const at = k => Array.from(r.slice(1 + k * n, 1 + (k + 1) * n));
            const t = 1 + 4 * n;
            return {
                time: r[0], fractions: at(0), thrusts: at(1), torques: at(2), speeds: at(3),
                altitude: r[t], temperature: r[t + 1], pressure: r[t + 2], density: r[t + 3], drag: r[t + 4],
                chassis: { position: Array.from(r.slice(t + 5, t + 8)), rotation: Array.from(r.slice(t + 8, t + 12)),
                    speed: Array.from(r.slice(t + 12, t + 15)), angularVelocity: Array.from(r.slice(t + 15, t + 18)) },
            };
        },
    };
}

const ROBOT_PHASES = ["pose", "hold", "start", "cycle", "stop"];

// ChRobotActuation: Pose, Hold, Start, Cycle and Stop phases over text tables
// of "time value..." lines. Every update returns the phase, the phase change
// of the call ({ from, to } or null) and the actuation of each motor.
export async function createRobotActuation(source, options) {
    check(Object.prototype.toString.call(options) === "[object Object]");
    const { motors, start, cycle, stop, repeat = false, driven = false, offsets, ...unknown } = options;
    const table = text => check(text === undefined || (typeof text === "string" && text.length > 0 &&
        !text.includes("\0")));
    table(start);
    table(stop);
    check(!Object.keys(unknown).length && Number.isInteger(motors) && motors > 0 && motors <= 65536 &&
        typeof cycle === "string" && cycle.length > 0 && !cycle.includes("\0") &&
        typeof repeat === "boolean" && typeof driven === "boolean" &&
        (offsets === undefined || (Array.isArray(offsets) && offsets.length === 2)));
    const wasm = await geometryInput(source, [start ?? "", cycle, stop ?? ""].join("\0"));
    check(wasm.robot_actuation_init(motors, repeat));
    if (offsets !== undefined) {
        check(offsets.every(Number.isFinite) && wasm.robot_actuation_offsets(...offsets));
    }
    check(wasm.robot_actuation_driven(driven));
    const phaseName = i => ROBOT_PHASES[i];
    return {
        update(time) {
            check(Number.isFinite(time));
            const out = geometryResult(wasm, wasm.robot_actuation_update(time));
            return {
                phase: phaseName(out[0]),
                change: out[1] < 0 ? null : { from: phaseName(out[1]), to: phaseName(out[2]) },
                actuation: Array.from(out.slice(3)),
            };
        },
        setActuation(values) {
            check(Array.isArray(values) && values.length === motors);
            writeVectors(wasm, wasm.mesh_values, values);
            check(wasm.robot_actuation_set());
        },
        setPhase(name) {
            check(ROBOT_PHASES.includes(name) && wasm.robot_actuation_phase(ROBOT_PHASES.indexOf(name)));
        },
        setDrivingMode(on) {
            check(typeof on === "boolean" && wasm.robot_actuation_driven(on));
        },
    };
}

const TURTLEBOT_MESHES = ["chassis", "activeWheel", "passiveWheel", "rodShort", "rodLong", "plate1", "plate2", "plate3"];
const TURTLEBOT_LINKS = ["lock", "revolute", "motor"];

// TurtleBot: 26 bodies with mass properties from the eight OBJ meshes, 40 links and
// two wheel speed motors. Meshes are the OBJ texts of data/robot/turtlebot.
// The base pose is the chassis reference frame. Gravity acts along z.
export async function createTurtlebot(source, meshes, options = {}) {
    check(Object.prototype.toString.call(meshes) === "[object Object]" &&
        Object.prototype.toString.call(options) === "[object Object]");
    const { position = [0, 0, 0], rotation = [1, 0, 0, 0], gravity = -9.81, ...unknown } = options;
    const texts = TURTLEBOT_MESHES.map(name => meshes[name]);
    check(!Object.keys(unknown).length && Object.keys(meshes).length === 8 &&
        texts.every(t => typeof t === "string" && t.length > 0 && !t.includes("\0")) &&
        Number.isFinite(gravity) && position?.length === 3 && rotation?.length === 4);
    const [x, y, z] = vector(position);
    const q = Array.from(rotation);
    check(q.every(Number.isFinite) && Math.hypot(...q) > 0);
    const wasm = await geometryInput(source, texts.join("\0"));
    check(wasm.turtlebot_init(x, y, z, ...q, gravity));
    const table = (count, width) => {
        const data = geometryResult(wasm, count);
        check(data.length % width === 0);
        return Array.from({ length: data.length / width }, (_, i) => Array.from(data.subarray(i * width, (i + 1) * width)));
    };
    const side = name => {
        check(name === "left" || name === "right");
        return name === "left" ? 0 : 1;
    };
    return {
        // Mass, reference frame, center of mass and world inertia (xx, yy, zz, xy, xz, yz).
        parts() {
            return table(wasm.turtlebot_parts(), 17).map(r => ({
                mass: r[0], position: r.slice(1, 4), rotation: r.slice(4, 8), com: r.slice(8, 11), inertia: r.slice(11, 17),
            }));
        },
        links() {
            return table(wasm.turtlebot_links(), 10).map(r => ({
                kind: TURTLEBOT_LINKS[r[0]], first: r[1], second: r[2], position: r.slice(3, 6), rotation: r.slice(6, 10),
            }));
        },
        setMotorSpeed(speed, wheel) {
            check(Number.isFinite(speed) && wasm.turtlebot_motor(speed, side(wheel)));
        },
        step(dt) {
            check(Number.isFinite(dt) && dt > 0);
            const r = geometryResult(wasm, wasm.turtlebot_step(dt));
            return {
                time: r[0],
                left: { speed: Array.from(r.slice(1, 4)), angularVelocity: Array.from(r.slice(4, 7)) },
                right: { speed: Array.from(r.slice(7, 10)), angularVelocity: Array.from(r.slice(10, 13)) },
                chassis: {
                    position: Array.from(r.slice(13, 16)), rotation: Array.from(r.slice(16, 20)),
                    speed: Array.from(r.slice(20, 23)), angularVelocity: Array.from(r.slice(23, 26)),
                },
            };
        },
    };
}

// Chrono joint trajectories yield displacements relative to waypoint zero.
// The sequence is unclamped and returns zero from its final boundary onward.
export async function createJointTrajectory(source, options) {
    check(Object.prototype.toString.call(options) === "[object Object]");
    const { duration, waypoints, law = "linear", durations, ...unknown } = options;
    const code = ["linear", "poly345", "constAcc", "cycloidal"].indexOf(law);
    check(!Object.keys(unknown).length && code >= 0 && Number.isFinite(duration) && duration > 0 &&
        Array.isArray(waypoints) && waypoints.length >= 2 && waypoints.length <= 65536);
    const count = waypoints.length;
    const width = waypoints[0]?.length;
    check(Number.isInteger(width) && width > 0 && width <= 4096 && count * width <= 1000000);
    const manual = durations !== undefined;
    const data = new Float64Array(count * width + (manual ? count - 1 : 0));
    function put(values, length, offset) {
        check((Array.isArray(values) || ArrayBuffer.isView(values)) && values.length === length);
        for (let i = 0; i < length; i++) check(Number.isFinite(values[i]));
        data.set(values, offset);
    }
    for (let i = 0; i < count; i++) put(waypoints[i], width, i * width);
    if (manual) put(durations, count - 1, count * width);
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, data);
    const times = geometryResult(wasm, wasm.joint_trajectory_create(duration, count, width, code));
    function state(time) {
        check(Number.isFinite(time));
        return geometryResult(wasm, wasm.joint_trajectory_sample(time));
    }
    return {
        durations: Array.from(times.subarray(0, count - 1)),
        cumulative: Array.from(times.subarray(count - 1)),
        evaluate(time) {
            const values = state(time);
            return Array.from({ length: width }, (_, i) => values[4 * i]);
        },
        sample(time) {
            const values = state(time);
            return Array.from({ length: width }, (_, i) => Array.from(values.subarray(4 * i, 4 * i + 4)));
        },
    };
}

// TrajectoryInterpolatorOperationSpace uses one law for both channels.
// The path restarts at its first pose at and beyond the sequence end.
export async function createPoseTrajectory(source, options) {
    check(Object.prototype.toString.call(options) === "[object Object]");
    const { waypoints, duration, durations, position = "line", rotation = "bspline1",
        law = "linear", piecewise = false, ...rest } = options;
    check(!Object.keys(rest).length && Number.isFinite(duration) && duration > 0);
    const p = ["line", "bspline2", "bezier"].indexOf(position);
    const r = ["bspline1", "bspline2", "squad"].indexOf(rotation);
    const profile = ["linear", "poly345", "constAcc", "cycloidal"].indexOf(law);
    check(p >= 0 && r >= 0 && profile >= 0 && typeof piecewise === "boolean");
    check(Array.isArray(waypoints) && waypoints.length >= 2 && waypoints.length <= 100_000);
    const n = waypoints.length;
    const poses = new Float64Array(7 * n);
    for (const [i, frame] of waypoints.entries()) {
        check(Object.prototype.toString.call(frame) === "[object Object]");
        const { position: xyz, rotation: wxyz, ...extra } = frame;
        check(!Object.keys(extra).length && wxyz?.length === 4);
        const q = Array.from(wxyz);
        check(q.length === 4 && q.every(Number.isFinite));
        poses.set(vector(xyz), 7 * i);
        poses.set(q, 7 * i + 3);
    }
    check(durations === undefined || durations?.length === n - 1);
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, poses, durations ?? []);
    const times = geometryResult(wasm, wasm.pose_trajectory_new(n, duration, p, r, profile + (piecewise ? 4 : 0)));
    return {
        duration,
        durations: Array.from(times.subarray(0, n - 1)),
        cumulative: Array.from(times.subarray(n - 1)),
        parameter(time) {
            check(Number.isFinite(time));
            const u = wasm.pose_trajectory_parameter(time);
            check(Number.isFinite(u));
            return u;
        },
        evaluate(time) {
            check(Number.isFinite(time));
            const pose = geometryResult(wasm, wasm.pose_trajectory_evaluate(time));
            return { position: Array.from(pose.subarray(0, 3)), rotation: Array.from(pose.subarray(3)) };
        },
    };
}

// The instance is private and its buffer is allocated just once. Views remain
// live for the lifetime of the arena. The initial array is copied.
export async function createMappedMath(source, values) {
    check((Array.isArray(values) || values instanceof Float64Array) &&
        values.length > 0 && values.length <= 1048576);
    const input = Float64Array.from(values, x => {
        check(Number.isFinite(x));
        return x;
    });
    const wasm = await instantiate(source);
    const pointer = wasm.mesh_values(input.length) >>> 0;
    check(pointer !== 0);
    const data = new Float64Array(wasm.memory.buffer, pointer, input.length);
    data.set(input);
    const handles = new WeakMap();
    function view(offset, width) {
        check(Number.isSafeInteger(offset) && offset >= 0 && offset <= data.length - width);
        const window = data.subarray(offset, offset + width);
        function index(handle) {
            const record = handles.get(handle);
            check(record?.width === width);
            return record.offset;
        }
        function run(op, a, b, scale = 1) {
            check(Number.isFinite(scale));
            const value = wasm.mapped_math(width, op, offset, index(a), index(b), scale);
            check(Number.isFinite(value));
            return op === 3 ? value : result;
        }
        const result = {
            data: window,
            get: () => Array.from(window),
            set(value) {
                check((Array.isArray(value) || value instanceof Float64Array) && value.length === width);
                const copy = Array.from(value);
                check(copy.every(Number.isFinite));
                window.set(copy);
                return result;
            },
            assign: (a, scale = 1) => run(0, a, a, scale),
            addScaled: (a, b, scale) => run(1, a, b, scale),
            normalize: () => run(2, result, result),
            dot: b => run(3, result, b),
        };
        if (width === 3) result.cross = (a,b) => run(4,a,b);
        if (width === 4) result.multiply = (a,b) => run(4,a,b);
        handles.set(result, {offset, width});
        return Object.freeze(result);
    }
    return Object.freeze({ data, planar: i => view(i,2), vector: i => view(i,3), quaternion: i => view(i,4) });
}

// Common double-precision vector arithmetic. Each operation runs in Rust.
function vectorMath(wasm, run, point, zero, component) {
    check(typeof run === "function");
    function operate(op, a, b, s) {
        check(Number.isFinite(s));
        return Array.from(geometryResult(wasm, run(op, ...point(a), ...point(b), s)));
    }
    const pair = op => (a, b) => operate(op, a, b, 0);
    const scalar = op => (a, s) => operate(op, a, zero, s);
    const unary = op => a => operate(op, a, zero, 0);
    const common = {
        add: pair(0), subtract: pair(1), multiply: pair(2), divide: pair(3),
        scale: scalar(4), divideScalar: scalar(5), negate: unary(6), abs: unary(7),
        withLength: scalar(8),
        normalize(a) {
            const [valid, ...direction] = unary(11)(a);
            return { valid: Boolean(valid), direction };
        },
        lengths(a) {
            const [norm, squared, infinity, index] = unary(12)(a);
            return { norm, squared, infinity, [component]: index };
        },
        compare(a, b, tolerance = 0) {
            const [equal, within, lt, le, gt, ge] = operate(13, a, b, tolerance).map(Boolean);
            return { equal, within, lt, le, gt, ge };
        },
        dot: (a,b) => pair(14)(a,b)[0],
    };
    return { common, unary, pair, scalar };
}

export async function createVector3Math(source) {
    const wasm = await instantiate(source);
    const { common, unary, pair } = vectorMath(wasm, wasm.vector3_op, vector, [0,0,0], "chronoMaxComponent");
    const angles = unary(19);
    return {
        ...common, min: pair(15), max: pair(16), cross: pair(17), chronoOrthogonal: unary(10),
        fromPolar: (polar, azimuth) => unary(18)([polar, azimuth, 0]),
        unitAngles(direction) {
            const [yz, polar, rx] = angles(direction);
            return { yz, polar, rx };
        },
    };
}

// ChVector2d operations and ChConvexHull2D's Jarvis traversal.
export async function createPlanarMath(source) {
    const wasm = await instantiate(source);
    const point = p => {
        check((Array.isArray(p) || ArrayBuffer.isView(p)) && p.length === 2 &&
            Number.isFinite(p[0]) && Number.isFinite(p[1]));
        return [p[0], p[1]];
    };
    const { common, unary, scalar } = vectorMath(wasm, wasm.planar_vector, point, [0,0], "maxComponent");
    return {
        ...common, rotate: scalar(9), orthogonal: unary(10),
        jarvis(points) {
            check(Array.isArray(points) && points.length > 0 && points.length <= 65536);
            const data = new Float64Array(2 * points.length);
            for (let i = 0; i < points.length; ++i) data.set(point(points[i]), 2*i);
            writeVectors(wasm, wasm.mesh_values, data);
            const result = geometryResult(wasm, wasm.planar_hull());
            const hull = [];
            for (let i = 2; i < result.length; i += 2) hull.push([result[i], result[i+1]]);
            return { perimeter: result[0], area: result[1], points: hull };
        },
    };
}

// Right-handed columns [X,Y,Z]. The suggestion is for the next cyclic axis.
export async function createBasis(source, { axis, direction, suggestion }) {
    const index = ["x", "y", "z"].indexOf(axis);
    check(index >= 0);
    const primary = vector(direction);
    const hint = suggestion === undefined ? [] : vector(suggestion);
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, primary, hint);
    const values = Array.from(geometryResult(wasm, wasm.basis_new(index)));
    function transform(v, inverse) {
        return Array.from(geometryResult(wasm, wasm.basis_transform(...vector(v), inverse)));
    }
    return {
        axes: [values.slice(0, 3), values.slice(3, 6), values.slice(6, 9)],
        quaternion: values.slice(9),
        transform: v => transform(v, false),
        inverseTransform: v => transform(v, true),
    };
}

// Fixed-size multibody matrices use rows of 3 or 4 numbers. Preserve WXYZ
// coefficients, including zero and non-unit quaternions used for rates.
export async function createMbdMatrices(source) {
    const wasm = await instantiate(source);
    check(typeof wasm.mbd_operator === "function" && typeof wasm.mbd_product === "function");
    const array = a => Array.isArray(a) || ArrayBuffer.isView(a);
    const size = n => n === 3 || n === 4;
    function tuple(a, n) {
        check(array(a) && a.length === n);
        return Array.from(a);
    }
    function matrix(a, rows = a?.length, cols = a?.[0]?.length) {
        check(Array.isArray(a) && size(rows) && size(cols) && a.length === rows);
        return Array.from(a, row => tuple(row, cols));
    }
    function read(count, rows, cols) {
        check(count === rows * cols);
        const data = Array.from(geometryResult(wasm, count));
        return cols === 1 ? data : Array.from({ length: rows }, (_, i) => data.slice(i * cols, (i + 1) * cols));
    }
    function operator(mode, rows, cols, ...input) {
        writeVectors(wasm, wasm.mesh_values, ...input);
        return read(wasm.mbd_operator(mode), rows, cols);
    }
    return {
        fp: q => operator(0, 3, 4, tuple(q, 4)),
        fm: q => operator(1, 3, 4, tuple(q, 4)),
        gl: q => operator(2, 3, 4, tuple(q, 4)),
        gw: q => operator(3, 3, 4, tuple(q, 4)),
        star33: (a, b) => b === undefined ? operator(4, 3, 3, tuple(a, 3))
            : operator(5, 3, 3, tuple(a, 3), tuple(b, 3)),
        star44: q => operator(6, 4, 4, tuple(q, 4)),
        semiTranspose: m => operator(7, 4, 4, ...matrix(m, 4, 4)),
        semiNegate: m => operator(8, 4, 4, ...matrix(m, 4, 4)),
        glTimesQ: (q, rate) => operator(9, 3, 1, tuple(q, 4), tuple(rate, 4)),
        glTTimesV: (q, v) => operator(10, 4, 1, tuple(q, 4), tuple(v, 3)),
        // ChMatrix43::data() is column-major. Matrices in JS always use logical rows.
        fromColumnMajor43: data => operator(17, 4, 3, tuple(data, 12)),
        toColumnMajor43: m => operator(18, 12, 1, ...matrix(m, 4, 3)),
        // Row-major ChMatrix33 constructors. Off-diagonal entries are XY, XZ, YZ.
        scale: value => operator(11, 3, 3, [value]),
        diagonal: diag => operator(12, 3, 3, tuple(diag, 3)),
        symmetric: (diag, offDiag) => operator(13, 3, 3, tuple(diag, 3), tuple(offDiag, 3)),
        tensorProduct: (a, b) => operator(14, 3, 3, tuple(a, 3), tuple(b, 3)),
        fromColumns: (x, y, z) => operator(15, 3, 3, tuple(x, 3), tuple(y, 3), tuple(z, 3)),
        // Rotations require a unit axis or quaternion, or a proper rotation matrix.
        fromAngleAxis: (angle, axis) => operator(16, 3, 3, [angle], tuple(axis, 3)),
        fromQuaternion: q => operator(20, 3, 3, tuple(q, 4)),
        fromRodrigues: params => operator(21, 3, 3, tuple(params, 3)),
        fromAngles: (seq, angles) => operator(20 + rotationSequence(seq), 3, 3, tuple(angles, 3)),
        quaternion: m => operator(30, 4, 1, ...matrix(m, 3, 3)),
        rodrigues: m => operator(31, 3, 1, ...matrix(m, 3, 3)),
        angles: (seq, m) => operator(30 + rotationSequence(seq), 3, 1, ...matrix(m, 3, 3)),
        // Raw ChMatrix33 operators preserve non-unit coefficients. The
        // result can be nonorthogonal and is not necessarily a rotation.
        fromRawAxis(axis, direction, suggestion) {
            const index = ["x", "y", "z"].indexOf(axis);
            check(index >= 0);
            return operator(40 + index, 3, 3, vector(direction),
                suggestion === undefined ? [] : vector(suggestion));
        },
        fromRawQuaternion: q => operator(43, 3, 3, tuple(q, 4)),
        fromRawAngleAxis: (angle, axis) => operator(44, 3, 3, [angle], tuple(axis, 3)),
        rawQuaternion: m => operator(50, 4, 1, ...matrix(m, 3, 3)),
        rawRodrigues: m => operator(51, 3, 1, ...matrix(m, 3, 3)),
        rawAngles: (seq, m) => operator(50 + rotationSequence(seq), 3, 1, ...matrix(m, 3, 3)),
        // Eigen's self-adjoint solver reads the lower triangle only.
        selfAdjointEigen(m) {
            const [values, ...vectors] = operator(45, 4, 3, ...matrix(m, 3, 3));
            return { values, vectors };
        },
        transpose(a) {
            const left = matrix(a);
            const rows = left.length, cols = left[0].length;
            writeVectors(wasm, wasm.mesh_values, ...left);
            return read(wasm.mbd_product(rows, cols, 0), cols, rows);
        },
        multiply(a, b) {
            const left = matrix(a);
            const rows = left.length, cols = left[0].length;
            const right = array(b?.[0]) ? matrix(b, cols) : [tuple(b, cols)];
            const width = right.length === 1 ? 1 : right[0].length;
            writeVectors(wasm, wasm.mesh_values, ...left, ...right);
            return read(wasm.mbd_product(rows, cols, width), rows, width);
        },
    };
}

// All methods on one object share one MT19937 stream and a spare normal
// variate. Create separate objects for independent seeded distributions.
export async function createRandom(source, seed = 5489) {
    const wasm = await instantiate(source);
    function reseed(value) {
        check(Number.isInteger(value) && value >= 0 && value <= 0xffffffff);
        wasm.random_seed(value);
    }
    reseed(seed);
    function scalar(kind, a, b) {
        check(Number.isFinite(a) && Number.isFinite(b));
        const value = wasm.random_scalar(kind, a, b);
        check(Number.isFinite(value));
        return value;
    }
    // A reusable law draws on the same stream as the direct methods.
    // Inspecting the parameters leaves both the stream and normal cache alone.
    function law(kind, a, b, first, second) {
        check(Number.isFinite(a) && Number.isFinite(b));
        const [x, y] = geometryResult(wasm, wasm.random_parameters(kind, a, b));
        return Object.freeze({ [first]: x, [second]: y, sample: () => scalar(kind, a, b) });
    }
    // Keep a private snapshot per object and one active table in Wasm.
    // Repeated draws from the same table only need a binary search.
    let active;
    function table(points, continuous) {
        check(Array.isArray(points) && points.length > 0 && points.length <= 1_000_000);
        const n = points.length;
        const data = new Float64Array(2 * n);
        for (let i = 0; i < n; ++i) {
            const pair = points[i];
            check(pair?.length === 2 && Number.isFinite(pair[0]) && Number.isFinite(pair[1]));
            data[2 * i] = pair[0];
            data[2 * i + 1] = pair[1];
        }
        function activate() {
            if (active === data) return;
            writeVectors(wasm, wasm.mesh_values, data);
            check(wasm.random_table(continuous) === 2 * n);
            active = data;
        }
        activate();
        const values = geometryResult(wasm, 2 * n);
        function quantile(probability) {
            check(Number.isFinite(probability));
            activate();
            const value = wasm.random_quantile(probability);
            check(Number.isFinite(value));
            return value;
        }
        return {
            x: values.subarray(0, n), cdf: values.subarray(n), quantile,
            sample: () => quantile(wasm.random_get()),
            points() {
                activate();
                const pairs = geometryResult(wasm, wasm.random_points());
                return Array.from({ length: n }, (_, i) => [pairs[2 * i], pairs[2 * i + 1]]);
            },
        };
    }
    return {
        reseed, get: () => wasm.random_get(),
        // ChRandom::SetSeed accepts a double. Keep reseed integer-only.
        setSeed(value) {
            check(Number.isFinite(value) && wasm.random_set_seed(value));
        },
        constant: value => scalar(0, value, 0),
        uniform: (min = 0, max = 1) => scalar(1, min, max),
        normal: (mean = 0, stdDev = 1) => scalar(2, mean, stdDev),
        weibull: (shape, scale) => scalar(3, shape, scale),
        zhang: (average, minimum) => scalar(4, average, minimum),
        normalDistribution: (mean = 0, stdDev = 1) => law(2, mean, stdDev, "mean", "stdDev"),
        weibullDistribution: (shape, scale) => law(3, shape, scale, "shape", "scale"),
        zhangDistribution: (average, minimum) => law(4, average, minimum, "average", "minimum"),
        continuum: points => table(points, true),
        discrete: points => table(points, false),
    };
}

// Symmetric 3x3 matrix, supplied by rows. The columns of vectors correspond
// to the ascending eigenvalues. Repeated eigenvalues admit many valid bases.
export async function symmetricEigen(source, matrix) {
    check(Array.isArray(matrix) && matrix.length === 3);
    const rows = Array.from(matrix, vector);
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, ...rows);
    const data = Array.from(geometryResult(wasm, wasm.symmetric_eigen3()));
    return { values: data.slice(0, 3), vectors: [3, 6, 9].map(i => data.slice(i, i + 3)) };
}

/** ChTensors.h order [xx, yy, zz, yz, xz, xy]. Engineering strains have doubled shear. */
export async function createTensorTools(source) {
    const wasm = await instantiate(source);
    const vector = (v, n) => (Array.isArray(v) || ArrayBuffer.isView(v)) && v.length === n;
    const matrix = m => {
        check(Array.isArray(m) && m.length === 3 && [0, 1, 2].every(i => vector(m[i], 3)));
        return m;
    };
    const query = (mode, engineering, ...data) => {
        check(typeof engineering === "boolean");
        writeVectors(wasm, wasm.mesh_values, ...data);
        return Array.from(geometryResult(wasm, wasm.tensor_query(mode, Number(engineering))));
    };
    return {
        analyze(values, engineering = false) {
            check(vector(values, 6));
            const v = query(0, engineering, values);
            const rows = i => [0, 3, 6].map(j => v.slice(i + j, i + j + 3));
            return {
                voigt: v.slice(0, 6), engineering: v.slice(6, 12), matrix: rows(12),
                deviator: v.slice(21, 27), invariants: v.slice(27, 30),
                deviatoricInvariants: v.slice(30, 33), vonMises: v[33], mean: v[34],
                trace: v[27], octahedralNormal: v[34], octahedralShear: v[35],
                principal: v.slice(36, 39), directions: rows(39),
            };
        },
        rotate(values, rotation, engineering = false) {
            check(vector(values, 6));
            return query(1, engineering, values, ...matrix(rotation));
        },
        fromMatrix(m, engineering = false) {
            return query(2, engineering, ...matrix(m));
        },
        fromUpperTriangle(m, engineering = false) {
            return query(4, engineering, ...matrix(m));
        },
        // Row and column are zero-based. The component is always physical.
        component(values, row, column, engineering = false) {
            check(vector(values, 6));
            return query(5, engineering, values, [row, column])[0];
        },
        withComponent(values, row, column, value, engineering = false) {
            check(vector(values, 6));
            return query(6, engineering, values, [row, column, value]);
        },
        // Largest, smallest, middle, as in Chrono's values-only methods.
        // analyze().principal stays in ascending order paired with directions.
        principalValues(values, engineering = false) {
            check(vector(values, 6));
            return query(7, engineering, values);
        },
        // Preserve the input convention, including doubled engineering shear.
        deviator(values, engineering = false) {
            check(vector(values, 6));
            return query(8, engineering, values);
        },
        work(stress, engineeringStrain) {
            check(vector(stress, 6) && vector(engineeringStrain, 6));
            return query(3, false, stress, engineeringStrain)[0];
        },
    };
}

function quaternionTuple(v, n) {
    check((Array.isArray(v) || ArrayBuffer.isView(v)) && v.length === n);
    const result = Array.from(v);
    check(result.length === n);
    return result;
}

// Static poses are {position, rotation} in XYZ, WXYZ order. Accept
// orientation as an alternative input spelling. Wrenches include the
// total moment about the origin of the frame expressing the load.
export async function createFrameOps(source) {
    return poseOperators(source, false);
}

// ChCoordsys stores raw coefficients including zero and non-unit WXYZ.
// force2D drops Z position and X,Y quaternion components without normalizing.
// Inverse transforms use the transpose, valid as inverses for unit inputs.
export async function createCoordsysOps(source) {
    return poseOperators(source, true);
}

async function poseOperators(source, raw) {
    const wasm = await instantiate(source);
    const operation = raw ? wasm.coordsys_op : wasm.frame_op;
    check(typeof operation === "function");
    const q = rotation => quaternionTuple(rotation, 4);
    function pose(frame) {
        check(Object.prototype.toString.call(frame) === "[object Object]");
        check(("rotation" in frame) !== ("orientation" in frame));
        const { position, rotation, orientation = rotation, ...extra } = frame;
        check(Object.keys(extra).length === 0);
        return [...vector(position), ...q(orientation)];
    }
    function run(mode, ...input) {
        writeVectors(wasm, wasm.mesh_values, ...input);
        return Array.from(geometryResult(wasm, operation(mode)));
    }
    function wrench(mode, frame, value) {
        check(Object.prototype.toString.call(value) === "[object Object]");
        const { force, torque, ...extra } = value;
        check(Object.keys(extra).length === 0);
        const out = run(mode, pose(frame), vector(force), vector(torque));
        return { force: out.slice(0, 3), torque: out.slice(3) };
    }
    const common = {
        fromAngleAxis: (position, angle, axis) => armPose(run(2, vector(position), [angle], vector(axis))),
        transformPoint: (f, p) => run(5, pose(f), vector(p)),
        inverseTransformPoint: (f, p) => run(6, pose(f), vector(p)),
        transformDirection: (f, v) => run(7, pose(f), vector(v)),
        inverseTransformDirection: (f, v) => run(8, pose(f), vector(v)),
        transformWrench: (f, w) => wrench(9, f, w),
        inverseTransformWrench: (f, w) => wrench(10, f, w),
        compose: (outer, local) => armPose(run(11, pose(outer), pose(local))),
        followedBy: (local, outer) => armPose(run(12, pose(local), pose(outer))),
        translated: (f, offset) => armPose(run(15, pose(f), vector(offset))),
        rotated: (f, rotation) => armPose(run(16, pose(f), q(rotation))),
        transformRotation: (f, rotation) => run(17, pose(f), q(rotation)),
        equals: (a, b) => Boolean(run(18, pose(a), pose(b))[0]),
        equalsWithin: (a, b, tolerance) => Boolean(run(19, pose(a), pose(b), [tolerance])[0]),
    };
    if (raw) return {
        ...common,
        components: c => run(0, pose(c)),
        fromComponents: values => armPose(run(0, quaternionTuple(values, 7))),
        force2D: c => armPose(run(1, pose(c))),
        inverseTransformCoordsys: (c, parent) => armPose(run(13, pose(c), pose(parent))),
        allLessEqual: (a, b) => Boolean(run(20, pose(a), pose(b))[0]),
        toFrame: c => armPose(run(21, pose(c))),
        transformFrame: (c, localFrame) => armPose(run(22, pose(c), pose(localFrame))),
        inFrame: (frame, local) => armPose(run(23, pose(frame), pose(local))),
    };
    return {
        ...common,
        normalized: f => armPose(run(0, pose(f))),
        fromRotationMatrix(position, rows) {
            check(Array.isArray(rows) && rows.length === 3);
            return armPose(run(1, vector(position), vector(rows[0]), vector(rows[1]), vector(rows[2])));
        },
        rotationMatrix(frame) {
            const m = run(3, pose(frame));
            return [m.slice(0, 3), m.slice(3, 6), m.slice(6)];
        },
        angleAxis(frame) {
            const [angle, ...axis] = run(4, pose(frame));
            return { angle, axis };
        },
        inverseTransformFrame: (f, parent) => armPose(run(13, pose(f), pose(parent))),
        inverse: f => armPose(run(14, pose(f))),
    };
}

// Arithmetic keeps the supplied WXYZ signs and lengths. Direct ChQuaternion
// Cardan conversions use atan2, with XYZ = roll, pitch, yaw and ZYX = pitch,
// roll, yaw. Use createRotation for the matrix-based angle conventions.
export async function createQuaternionOps(source) {
    const wasm = await instantiate(source);
    check(typeof wasm.quaternion_op === "function");
    const q = a => quaternionTuple(a, 4);
    const v = a => quaternionTuple(a, 3);
    function run(mode, ...args) {
        writeVectors(wasm, wasm.mesh_values, ...args);
        return Array.from(geometryResult(wasm, wasm.quaternion_op(mode)));
    }
    const names = ["ZERO", "IDENTITY",
        "ROTATE_Y_TO_X", "ROTATE_Y_TO_Z", "ROTATE_X_TO_Y",
        "ROTATE_X_TO_Z", "ROTATE_Z_TO_Y", "ROTATE_Z_TO_X",
        "FLIP_AROUND_X", "FLIP_AROUND_Y", "FLIP_AROUND_Z"];
    const raw = run(31);
    check(raw.length === 4 * names.length);
    const constants = Object.freeze(Object.fromEntries(names.map((name, i) =>
        [name, Object.freeze(raw.slice(4*i, 4*i+4))])));
    return {
        constants,
        negate: a => run(0, q(a)),
        add: (a, b) => run(1, q(a), q(b)),
        subtract: (a, b) => run(2, q(a), q(b)),
        multiply: (a, b) => run(3, q(a), q(b)),
        followedBy: (a, b) => run(4, q(a), q(b)),
        componentDiv: (a, b) => run(5, q(a), q(b)),
        scale: (a, s) => run(6, q(a), [s]),
        divide: (a, s) => run(7, q(a), [s]),
        dot: (a, b) => run(8, q(a), q(b))[0],
        norm: a => run(9, q(a))[0],
        normSquared: a => run(10, q(a))[0],
        normInf: a => run(11, q(a))[0],
        normalized: a => run(12, q(a)),
        conjugate: a => run(13, q(a)),
        inverse: a => run(14, q(a)),
        compare(a, b) {
            const [equal, less, lessEqual, greater, greaterEqual] = run(15, q(a), q(b)).map(Boolean);
            return { equal, less, lessEqual, greater, greaterEqual };
        },
        equalsWithin: (a, b, tol) => Boolean(run(16, q(a), q(b), [tol])[0]),
        rotate: (a, direction) => run(20, q(a), v(direction)),
        rotateBack: (a, direction) => run(21, q(a), v(direction)),
        axes(a) {
            const data = run(22, q(a));
            return [data.slice(0, 3), data.slice(3, 6), data.slice(6)];
        },
        fromRotationVector: vector => run(23, v(vector)),
        rotationVector: a => run(24, q(a)),
        fromAngleAxis: (angle, axis) => run(25, [angle], v(axis)),
        angleAxis(a) {
            const [angle, ...axis] = run(26, q(a));
            return { angle, axis };
        },
        fromCardanXYZ: angles => run(27, v(angles)),
        cardanXYZ: a => run(28, q(a)),
        fromCardanZYX: angles => run(29, v(angles)),
        cardanZYX: a => run(30, q(a)),
    };
}

// Scalar-first quaternion derivatives. Velocity is in rad/s, acceleration in rad/s².
export async function createQuaternionRates(source) {
    const wasm = await instantiate(source);
    check(typeof wasm.quaternion_rate === "function");
    function convert(mode, rotation, first, second) {
        const width = mode === 4 ? 4 : 3;
        writeVectors(wasm, wasm.mesh_values, quaternionTuple(rotation, 4),
            quaternionTuple(first, width), quaternionTuple(second, mode === 5 ? 2 : width));
        const values = Array.from(geometryResult(wasm, wasm.quaternion_rate(mode)));
        const rates = i => ({ velocity: values.slice(i, i + 3), acceleration: values.slice(i + 3, i + 6) });
        return {
            rotation: values.slice(0, 4), dt: values.slice(4, 8), dt2: values.slice(8, 12),
            parent: rates(12), local: rates(18),
        };
    }
    return {
        rotationFromImaginary(v) {
            writeVectors(wasm, wasm.mesh_values, quaternionTuple(v, 3));
            return Array.from(geometryResult(wasm, wasm.quaternion_rate(0)));
        },
        fromAngleAxis: (q, axis, speed, acceleration) => convert(5, q, axis, [speed, acceleration]),
        fromParent: (q, velocity, acceleration) => convert(1, q, velocity, acceleration),
        fromLocal: (q, velocity, acceleration) => convert(2, q, velocity, acceleration),
        fromImaginary: (q, first, second) => convert(3, q, first, second),
        fromDerivatives: (q, dt, dt2) => convert(4, q, dt, dt2),
    };
}

function frameNames(names) {
    check(Array.isArray(names) && names.length > 0 && names.length <= 256);
    for (const name of names) {
        check(typeof name === "string" && name.length > 0 && name.length <= 1024 &&
            !/[\0\uD800-\uDFFF]/u.test(name));
    }
    check(new Set(names).size === names.length);
    return names.join("\0");
}

// Supply roots in Chrono extraction order. Repeated pointers return the
// same JS object, including references from a different root.
export async function loadFrameArchive(source, text, names) {
    check(typeof text === "string" && text.length <= 4 * 1024 * 1024 && !/[\0\uD800-\uDFFF]/u.test(text));
    const header = frameNames(names);
    const order = names.slice();
    const wasm = await geometryInput(source, header + "\0" + text);
    const data = geometryResult(wasm, wasm.frame_archive_read());
    let offset = 1;
    const next = n => Array.from(data.subarray(offset, offset += n));
    const frames = Array.from({length:data[0]}, () => ({
        position:next(3), rotation:next(4), velocity:next(3), rotationDt:next(4),
        acceleration:next(3), rotationDt2:next(4)
    }));
    return order.map(name => {
        const count = data[offset++];
        return {name, frames:next(count).map(id => id === 0 ? null : frames[id-1])};
    });
}

// Assign object IDs by identity. Equal-valued copies stay independent.
export async function writeFrameArchive(source, groups) {
    check(Array.isArray(groups) && groups.length <= 256);
    const header = frameNames(groups.map(group => group?.name));
    const ids = new Map(), values = [], slots = [];
    let total = 0;
    for (const {frames} of groups) {
        check(Array.isArray(frames));
        total += frames.length;
        check(total <= 65536);
        slots.push(frames.length);
        for (const item of frames) {
            if (item === null) {
                slots.push(0);
                continue;
            }
            if (!ids.has(item)) {
                const fields = mathFields("movingFrame", item).flat();
                ids.set(item, ids.size + 1);
                values.push(fields.length, ...fields);
            }
            slots.push(ids.get(item));
        }
    }
    const wasm = await geometryInput(source, header);
    writeVectors(wasm, wasm.mesh_values, [ids.size], values, slots);
    const size = wasm.frame_archive_write();
    check(size > 0);
    return matrixText(wasm, size);
}

// Read one named ChVector2d, ChVector3d, ChQuaterniond, ChCoordsys, ChFrame or ChFrameMoving.
// Moving values preserve both raw quaternion derivatives. Additional
// parent and local angular rates are derived from them, in rad/s and rad/s².
export async function loadMathArchive(source, text) {
    check(typeof text === "string" && text.length <= 4 * 1024 * 1024 && !/[\uD800-\uDFFF]/u.test(text));
    const wasm = await geometryInput(source, text);
    check(typeof wasm.math_archive_read === "function");
    const [size, ...data] = geometryResult(wasm, wasm.math_archive_read());
    check(Number.isInteger(size) && size > 0 && size <= 1024);
    const name = new TextDecoder("utf-8", { ignoreBOM: true }).decode(
        new Uint8Array(wasm.memory.buffer, wasm.mesh_text() >>> 0, size));
    if (data.length === 2) return { name, kind: "vector2", value: data };
    if (data.length === 3) return { name, kind: "vector", value: data };
    if (data.length === 4) return { name, kind: "quaternion", value: data };
    if (data.length === 8) {
        check(data[0] === 0);
        return { name, kind: "coordsys", value: { position: data.slice(1, 4), rotation: data.slice(4, 8) } };
    }
    const pose = { position: data.slice(0, 3), rotation: data.slice(3, 7) };
    if (data.length === 7) return { name, kind: "frame", value: pose };
    check(data.length === 33);
    const rates = i => ({ velocity: data.slice(i, i + 3), acceleration: data.slice(i + 3, i + 6) });
    return {
        name, kind: "movingFrame",
        value: {
            ...pose, velocity: data.slice(7, 10), rotationDt: data.slice(10, 14),
            acceleration: data.slice(14, 17), rotationDt2: data.slice(17, 21),
        },
        parent: rates(21), local: rates(27),
    };
}

function mathFields(kind, value) {
    function tuple(v, n) {
        check((Array.isArray(v) || ArrayBuffer.isView(v)) && v.length === n);
        const out = Array.from(v);
        check(out.length === n && out.every(Number.isFinite));
        return out;
    }
    let fields;
    if (kind === "vector2") {
        fields = [tuple(value, 2)];
    } else if (kind === "vector" || kind === "quaternion") {
        fields = [tuple(value, kind === "vector" ? 3 : 4)];
    } else {
        check((kind === "frame" || kind === "coordsys" || kind === "movingFrame") && value && typeof value === "object");
        const { position, rotation, ...motion } = value;
        fields = [tuple(position, 3), tuple(rotation, 4)];
        if (kind !== "movingFrame") {
            check(Object.keys(motion).length === 0);
            if (kind === "coordsys") fields.unshift([0]);
        } else {
            const derivatives = Object.hasOwn(motion, "rotationDt");
            const width = derivatives ? 4 : 3;
            check(Object.keys(motion).length === 4);
            fields.push(tuple(motion.velocity, 3), tuple(derivatives ? motion.rotationDt : motion.angularVelocity, width),
                tuple(motion.acceleration, 3), tuple(derivatives ? motion.rotationDt2 : motion.angularAcceleration, width));
        }
    }
    return fields;
}

// Classic-locale component text, with C++ defaultfloat significant digits.
export async function formatMathValue(source, kind, value, precision = 6) {
    check(Number.isInteger(precision) && precision >= 0 && precision <= 1075);
    check(kind !== "movingFrame");
    const fields = mathFields(kind, value);
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, ...fields);
    const size = wasm.math_format(precision);
    check(size > 0);
    return new TextDecoder().decode(new Uint8Array(wasm.memory.buffer, wasm.mesh_text() >>> 0, size));
}

// Moving frames may supply parent-axis angularVelocity and angularAcceleration
// in place of rotationDt and rotationDt2. These representations cannot be mixed.
export async function writeMathArchive(source, name, kind, value) {
    check(typeof name === "string" && name.length <= 1024 && !/[\uD800-\uDFFF]/u.test(name));
    const fields = mathFields(kind, value);
    const wasm = await geometryInput(source, name);
    check(typeof wasm.math_archive_write === "function");
    writeVectors(wasm, wasm.mesh_values, ...fields);
    const size = wasm.math_archive_write();
    check(size > 0);
    return new TextDecoder().decode(new Uint8Array(wasm.memory.buffer, wasm.mesh_text() >>> 0, size));
}

function exchangeText(wasm, size) {
    check(Number.isInteger(size) && size > 0);
    return new TextDecoder().decode(new Uint8Array(wasm.memory.buffer, wasm.mesh_text() >>> 0, size));
}

function exchangeNames(names) {
    check(Array.isArray(names) && names.every(k => typeof k === "string" && !/[\t\n\r\0]/.test(k)));
    return names.join("\t");
}

// Convert ChArchiveXML text to a JSON archive document. XML stores no types: a text that
// reads as a number or a boolean becomes one, unless its member is in stringKeys. An empty
// element is an empty array, or an empty object when its member is in emptyObjectKeys.
export async function xmlArchiveToJson(source, xml, { stringKeys = ["m_name"], emptyObjectKeys = ["composition_strategy"] } = {}) {
    check(typeof xml === "string" && xml.length > 0 && xml.length <= 4 * 1024 * 1024 && !/[\uD800-\uDFFF]/u.test(xml));
    const wasm = await geometryInput(source, `${exchangeNames(stringKeys)}\n${exchangeNames(emptyObjectKeys)}\n${xml}`);
    check(typeof wasm.exchange_xml_to_json === "function");
    return exchangeText(wasm, wasm.exchange_xml_to_json());
}

// Convert a JSON archive document to ChArchiveXML text. A member name that is not a valid
// XML name, such as one with a space, is rejected.
export async function jsonArchiveToXml(source, json) {
    check(typeof json === "string" && json.length <= 4 * 1024 * 1024 && !/[\uD800-\uDFFF]/u.test(json));
    const wasm = await geometryInput(source, json);
    check(typeof wasm.exchange_json_to_xml === "function");
    return exchangeText(wasm, wasm.exchange_json_to_xml());
}

const MATH_BINARY_KINDS = ["vector", "quaternion", "frame", "movingFrame", "vector2", "coordsys"];

// Write a JSON math archive as a ChArchiveOutBinary stream (little endian, 64-bit size_t).
// longBytes is the width of C++ unsigned long: 4 on Windows, 8 on Linux and macOS.
export async function writeMathArchiveBinary(source, json, { longBytes = 4 } = {}) {
    check(typeof json === "string" && (longBytes === 4 || longBytes === 8));
    const wasm = await geometryInput(source, json);
    check(typeof wasm.exchange_math_binary_write === "function");
    const size = wasm.exchange_math_binary_write(longBytes);
    check(size > 0);
    return new Uint8Array(wasm.memory.buffer, wasm.mesh_text() >>> 0, size).slice();
}

// Read one standalone math value from a ChArchiveOutBinary stream into a JSON math archive.
// The stream has no names or types, so the caller supplies both.
export async function readMathArchiveBinary(source, name, kind, bytes, { longBytes = 4 } = {}) {
    check(typeof name === "string" && name.length > 0 && !name.includes("\0") && !/[\uD800-\uDFFF]/u.test(name));
    check(MATH_BINARY_KINDS.includes(kind) && bytes instanceof Uint8Array && bytes.length > 0 && bytes.length <= 1024);
    check(longBytes === 4 || longBytes === 8);
    const wasm = await instantiate(source);
    check(typeof wasm.exchange_math_binary_read === "function");
    const head = new TextEncoder().encode(name);
    const all = new Uint8Array(head.length + 1 + bytes.length);
    all.set(head);
    all.set(bytes, head.length + 1);
    writeBytes(wasm, all);
    return exchangeText(wasm, wasm.exchange_math_binary_read(MATH_BINARY_KINDS.indexOf(kind), longBytes));
}

// Build the script of ChGnuPlot. An operation is [name, ...arguments], for example
// ["title", "Speed"], ["plot", "v", " with lines ", [0, 1], [2, 3]] or ["grid", true, 1, 0, 0, 0].
// The result is text. Nothing starts gnuplot.
export async function writeGnuPlot(source, operations) {
    check(Array.isArray(operations) && operations.length > 0 && operations.length <= 100000);
    const cell = a => {
        if (Array.isArray(a)) { check(a.every(Number.isFinite)); return a.join(" "); }
        if (typeof a === "boolean") return a ? "1" : "0";
        if (typeof a === "number") { check(Number.isFinite(a)); return String(a); }
        check(typeof a === "string" && !/[\t\n\r\0\uD800-\uDFFF]/u.test(a));
        return a;
    };
    check(operations.every(op => Array.isArray(op) && typeof op[0] === "string"));
    const wasm = await geometryInput(source, operations.map(op => op.map(cell).join("\t")).join("\n") + "\n");
    check(typeof wasm.exchange_gnuplot === "function");
    return exchangeText(wasm, wasm.exchange_gnuplot());
}

// Build the file text of ChWriterCSV. A cell is a number (real), {int: n}, a boolean or a string.
// The header is written first. precision and format ("g", "f" or "e") follow the C++ stream.
export async function writeCsv(source, { delimiter = ",", precision = 6, format = "g", header = "", rows }) {
    check(Array.isArray(rows) && rows.length <= 1000000 && Number.isInteger(precision));
    check([delimiter, header].every(s => typeof s === "string" && !/[\t\n\r\0\uD800-\uDFFF]/u.test(s)));
    const cell = c => {
        if (typeof c === "number") { check(Number.isFinite(c)); return `r${c}`; }
        if (typeof c === "boolean") return c ? "b1" : "b0";
        if (typeof c === "string") { check(!/[\t\n\r\0\uD800-\uDFFF]/u.test(c)); return `s${c}`; }
        check(c && Number.isSafeInteger(c.int));
        return `i${c.int}`;
    };
    check(rows.every(Array.isArray));
    const text = [[delimiter, precision, format, header].join("\t"), ...rows.map(r => r.map(cell).join("\t"))].join("\n") + "\n";
    const wasm = await geometryInput(source, text);
    check(typeof wasm.exchange_csv === "function");
    return exchangeText(wasm, wasm.exchange_csv());
}

// The PovRay include file of WriteCurvePovray for a Bezier curve in the ChBezierCurve text format.
export async function writeCurvePovray(source, name, curveText, { radius = 0.03, color = [0.8, 0.8, 0.2] } = {}) {
    check(typeof name === "string" && typeof curveText === "string" && Number.isFinite(radius));
    check(Array.isArray(color) && color.length === 3 && color.every(Number.isFinite));
    const wasm = await geometryInput(source, `${name}\n${curveText}`);
    check(typeof wasm.exchange_curve_povray === "function");
    return exchangeText(wasm, wasm.exchange_curve_povray(radius, ...color));
}

// The PovRay include file of WriteMeshPovray for Wavefront OBJ text. The mesh is moved to
// position and rotation (WXYZ quaternion) before it is written.
export async function writeMeshPovray(source, name, objText, { position = [0, 0, 0], rotation = [1, 0, 0, 0], color = [0.4, 0.4, 0.4] } = {}) {
    check(typeof name === "string" && typeof objText === "string");
    check(position.length === 3 && rotation.length === 4 && color.length === 3);
    check([...position, ...rotation, ...color].every(Number.isFinite));
    const wasm = await geometryInput(source, `${name}\n${objText}`);
    check(typeof wasm.exchange_mesh_povray === "function");
    return exchangeText(wasm, wasm.exchange_mesh_povray(...position, ...rotation, ...color));
}

// Load a ChArchiveJSON document. Edits affect its initial conditions and
// invalidate the running simulation. Reading or writing JSON never steps it.
// Default PSOR and fixed-sweep PJacobi are supported. PJacobi requires
// centered speed motors and at most 100,000 motor sweeps per step.
// Motors and passive revolute mates must form trees with one path from
// each rotor to ground. Passive ChLinkMateGeneric records constrain XYZ,
// RX and RY, with free marker Z rotation. Marker axes on the same moving
// body must be parallel and can be tilted relative to its principal axes.
// PJacobi requires motors only.
// BB and APGD allow 128 links and 10,000 link iterations per step,
// with BB Armijo window at most 1,000. ADMM allows 16 links, 10,000
// iterations and iterations × link count squared at most 40,000.
// Excessive pose or rate error prevents export as a checkpoint.
export async function loadSystemArchive(source, text) {
    return systemArchive(source, text, false);
}

// Restart a saved ChArchiveJSON motor system. reset() restores the saved
// clock and motion with zero reactions until the next step. Torque commands
// remain live at the restored clock. Motor edits are
// disabled. toJson() recovers the speed motors' omitted drift angle and
// preserves the command offset of each angle motor. Displaced rotor
// markers keep their orbital velocity and accumulated separation.
// Reload restores the warm-start setting. Chrono omits the multipliers,
// so live and restarted runs can report different torques at equal speed.
export async function loadSystemCheckpoint(source, text) {
    return systemArchive(source, text, true);
}

function systemArchiveBytes(text) {
    const limit = 4 * 1024 * 1024;
    check(typeof text === "string" && text.length > 0 && text.length <= limit);
    // Reject unpaired UTF-16 surrogates before TextEncoder replaces them.
    check(!/[\uD800-\uDFFF]/u.test(text));
    const bytes = new TextEncoder().encode(text);
    check(bytes.length <= limit);
    return bytes;
}

async function systemArchive(source, text, checkpoint) {
    const bytes = systemArchiveBytes(text);
    const wasm = await instantiate(source);
    const read = checkpoint ? wasm.chrono_archive_read_checkpoint : wasm.chrono_archive_read;
    check(typeof read === "function");
    writeBytes(wasm, bytes);
    const ids = geometryResult(wasm, read());
    const [n, m] = ids;
    check(Number.isInteger(n) && n >= 0 && Number.isInteger(m) && m >= 0 && ids.length === 2 + n + 4 * m);
    const bodyIds = Array.from(ids.subarray(2, 2 + n));
    const motors = Array.from({ length: m }, (_, i) => {
        const j = 2 + n + 4 * i;
        return { id: ids[j], first: ids[j + 1], second: ids[j + 2], functionId: ids[j + 3] };
    });
    function functionId(id) {
        check(Number.isInteger(id) && id > 0 && id <= 0x7fffffff);
        return id;
    }
    function attachments(read, width = 3) {
        const ids = read ? geometryResult(wasm, read()) : [0];
        const count = ids[0];
        check(Number.isInteger(count) && count >= 0 && ids.length === 1 + width * count);
        return Array.from({ length: count }, (_, i) => {
            const j = 1 + width * i;
            if (width === 2) return { id: ids[j], body: ids[j + 1] };
            return { id: ids[j], first: ids[j + 1], second: ids[j + 2] };
        });
    }
    const markers = attachments(wasm.chrono_archive_markers, 2);
    const markerCount = markers.length;
    const hinges = attachments(wasm.chrono_archive_hinges);
    const sliders = attachments(wasm.chrono_archive_sliders);
    const sliderCount = sliders.length;
    const sphericalJoints = attachments(wasm.chrono_archive_spherical_joints);
    const sphericalCount = sphericalJoints.length;
    const springs = attachments(wasm.chrono_archive_springs);
    const h = hinges.length;
    const ns = springs.length;
    const linearSprings = attachments(wasm.chrono_archive_linear_springs);
    const nl = linearSprings.length;
    function snapshot(count) {
        check(count === 1 + 13 * n + m);
        const data = geometryResult(wasm, count);
        const row = (start, size) => Array.from(data.subarray(start, start + size));
        const bodies = Array.from({ length: n }, (_, i) => {
            const j = 1 + 13 * i;
            return {
                position: row(j, 3), rotation: row(j + 3, 4),
                velocity: row(j + 7, 3), angularVelocity: row(j + 10, 3),
            };
        });
        return { time: data[0], bodies, torques: row(1 + 13 * n, m) };
    }
    function json(write) {
        check(typeof write === "function");
        const length = write();
        check(length > 0);
        return new TextDecoder().decode(new Uint8Array(wasm.memory.buffer, wasm.mesh_text() >>> 0, length));
    }
    return {
        bodyIds, motors, hinges, sliders, sphericalJoints, springs, linearSprings, markers,
        // Body order, then marker order. Local motion uses the COM frame.
        markerFrame(index) {
            check(Number.isInteger(index) && index >= 0 && index < markerCount);
            return {
                local: frameResult(wasm, wasm.chrono_archive_marker_frame(index, true)),
                world: frameResult(wasm, wasm.chrono_archive_marker_frame(index, false)),
            };
        },
        // ChBodyAuxRef keeps reference motion separate from the COM state.
        // Its acceleration cache precedes the final COM acceleration scatter.
        referenceFrame(index) {
            check(Number.isInteger(index) && index >= 0 && index < n);
            return frameResult(wasm, wasm.chrono_archive_reference_frame(index, false));
        },
        referenceToCom(index) {
            check(Number.isInteger(index) && index >= 0 && index < n);
            return frameResult(wasm, wasm.chrono_archive_reference_frame(index, true), false);
        },
        // Effective law for setSmc on a separate world. Archive bodies
        // have no collision shapes. NSC archives return null.
        smc: () => smcResult(wasm, wasm.chrono_archive_smc()),
        // Relative angle, deformation, speed and torque on body 2 about
        // marker 1's Z axis. Units are rad, rad, rad/s and N m.
        springState(index) {
            check(Number.isInteger(index) && index >= 0 && index < ns);
            const row = geometryResult(wasm, wasm.chrono_archive_spring_state(index));
            check(row.length === 4);
            const [angle, deformation, speed, torque] = row;
            return { angle, deformation, speed, torque };
        },
        // ChLinkTSDA length and deformation in m, extension rate in m/s,
        // force in N (positive pushes apart), world points in body order.
        linearSpringState(index) {
            check(Number.isInteger(index) && index >= 0 && index < nl);
            const row = geometryResult(wasm, wasm.chrono_archive_linear_spring_state(index));
            check(row.length === 10);
            const [length, deformation, speed, force] = row;
            const points = [Array.from(row.subarray(4, 7)), Array.from(row.subarray(7))];
            return { length, deformation, speed, force, points };
        },
        // ChForce loads at the current state, excluding weight and reactions.
        // Force is world XYZ and torque is body XYZ about the center of mass.
        appliedLoad(index) {
            check(Number.isInteger(index) && index >= 0 && index < n);
            const row = geometryResult(wasm, wasm.chrono_archive_applied_load(index));
            check(row.length === 6);
            return { force: Array.from(row.subarray(0, 3)), torque: Array.from(row.subarray(3)) };
        },
        // ChLinkLockPrismatic guides allow axial motion. The reaction is
        // reported at marker 2 in its axes, including the force moment.
        sliderMarkers(index) {
            check(Number.isInteger(index) && index >= 0 && index < sliderCount);
            const row = geometryResult(wasm, wasm.chrono_archive_slider_markers(index));
            check(row.length === 2);
            return { first: row[0], second: row[1] };
        },
        sliderReaction(index) {
            check(Number.isInteger(index) && index >= 0 && index < sliderCount);
            const row = geometryResult(wasm, wasm.chrono_archive_slider_reaction(index));
            check(row.length === 6);
            return { force: Array.from(row.subarray(0, 3)), torque: Array.from(row.subarray(3)) };
        },
        // ChLinkLockSpherical leaves all rotations free. The second
        // marker moment is due only to the remaining separation.
        sphericalMarkers(index) {
            check(Number.isInteger(index) && index >= 0 && index < sphericalCount);
            const row = geometryResult(wasm, wasm.chrono_archive_spherical_markers(index));
            check(row.length === 2);
            return { first: row[0], second: row[1] };
        },
        sphericalReaction(index) {
            check(Number.isInteger(index) && index >= 0 && index < sphericalCount);
            const row = geometryResult(wasm, wasm.chrono_archive_spherical_reaction(index));
            check(row.length === 6);
            return { force: Array.from(row.subarray(0, 3)), torque: Array.from(row.subarray(3)) };
        },
        // ChLinkLockRevolute references attached marker IDs. Other hinges
        // carry their frames by value and return null.
        hingeMarkers(index) {
            check(Number.isInteger(index) && index >= 0 && index < h);
            const row = geometryResult(wasm, wasm.chrono_archive_hinge_markers(index));
            check(row.length === 2);
            return row[0] ? { first: row[0], second: row[1] } : null;
        },
        // GetReaction2 force and moment about the second hinge frame in
        // that marker's axes. Passive and driven links have separate indices.
        hingeReaction(index) {
            check(Number.isInteger(index) && index >= 0 && index < h);
            const row = geometryResult(wasm, wasm.chrono_archive_hinge_reaction(index));
            check(row.length === 6);
            return { force: Array.from(row.subarray(0, 3)), torque: Array.from(row.subarray(3)) };
        },
        motorKind(index) {
            check(Number.isInteger(index) && index >= 0 && index < m);
            // Earlier readers accepted only rotation speed motors.
            const kind = wasm.chrono_archive_motor_kind?.(index) ?? 0;
            check(kind === 0 || kind === 1 || kind === 2);
            return ["speed", "angle", "torque"][kind];
        },
        // Torque drives only. Spindle wrench on body 2 at its local
        // marker excludes the commanded couple on body 1.
        torqueMotorState(index) {
            check(Number.isInteger(index) && index >= 0 && index < m);
            const row = geometryResult(wasm, wasm.chrono_archive_torque_motor_state(index));
            check(row.length === 9);
            return { angle: row[0], speed: row[1], torque: row[2],
                reaction: { force: Array.from(row.subarray(3, 6)), torque: Array.from(row.subarray(6)) } };
        },
        toJson: () => json(wasm.chrono_archive_json),
        // Save the live clock and motion after a successful step. Loading,
        // resetting or editing the model requires another step before saving.
        // Each angle step must stay below half a turn to retain the turn count.
        checkpointJson: () => json(wasm.chrono_archive_checkpoint_json),
        sample(id, time) {
            check(Number.isFinite(time));
            const count = wasm.chrono_archive_sample(functionId(id), time);
            check(count === 4);
            return Array.from(geometryResult(wasm, count));
        },
        // Body and motor user tags are independent of archive object IDs.
        item(id) {
            check(typeof wasm.chrono_archive_item === "function");
            const [tag, split, length] = geometryResult(wasm, wasm.chrono_archive_item(functionId(id)));
            const text = pathString(wasm, length);
            return {type: text.slice(0, split), name: text.slice(split), tag};
        },
        // As with command edits, a successful change restarts the simulation.
        setTag(id, tag) {
            check(Number.isInteger(tag) && tag >= -0x80000000 && tag <= 0x7fffffff &&
                typeof wasm.chrono_archive_set_tag === "function" && wasm.chrono_archive_set_tag(functionId(id), tag));
        },
        setConstant(id, value) {
            check(Number.isFinite(value) && wasm.chrono_archive_set_constant(functionId(id), value));
        },
        // Edits update the one definition shared by motor and operator
        // references. Successful changes restart the simulation clock.
        setPolynomial(id, coefficients) {
            functionId(id);
            check(typeof wasm.chrono_archive_set_polynomial === "function" &&
                (Array.isArray(coefficients) || ArrayBuffer.isView(coefficients)) &&
                coefficients.length >= 1 && coefficients.length <= 64);
            writeVectors(wasm, wasm.mesh_values, coefficients);
            check(wasm.chrono_archive_set_polynomial(id));
        },
        setHeight(id, height) {
            check(Number.isFinite(height) && typeof wasm.chrono_archive_set_height === "function" &&
                wasm.chrono_archive_set_height(functionId(id), height));
        },
        reset() {
            check(wasm.chrono_archive_reset());
        },
        state: () => snapshot(wasm.chrono_archive_state()),
        step(dt) {
            check(Number.isFinite(dt) && dt > 0);
            return snapshot(wasm.chrono_archive_step(dt));
        },
    };
}

// Compact column-major Mat33 batches, with no SIMD padding. Each method
// returns a flat Float64Array. normalEquations returns 11,21,31,22,32,33.
// Chrono's inverse and inverseTranspose return zero for determinant <= 0.
export async function createMatrixBatch(source) {
    const wasm = await instantiate(source);
    check(typeof wasm.multicore_matrix === "function");
    const methods = [
        "multiply", "transposeMultiply", "multiplyTranspose", "multiplyVector",
        "transpose", "normalEquations", "outerProduct", "skewSymmetric",
        "add", "subtract", "scale", "abs", "determinant", "trace", "adjoint",
        "adjointTranspose", "inverse", "inverseTranspose", "norm", "normSquared",
        "innerProduct", "doubleDot", "largestColumnNormalized", "skewSymmetricAlt",
        "diagonalMultiply",
        // U[9], sigma[3], V[9] or R[9], S[9], all matrices by columns.
        "svd", "polar",
    ];
    function batch(code, left, right = []) {
        for (const v of [left, right]) {
            check((Array.isArray(v) || ArrayBuffer.isView(v)) && v.length <= 9 * 65536);
        }
        writeVectors(wasm, wasm.mesh_values, left, right);
        const size = wasm.multicore_matrix(code, left.length);
        check(size >= 0);
        return size ? geometryResult(wasm, size) : new Float64Array();
    }
    // Mixed operations store f32 matrices and factors. The Jacobi sweeps
    // and right polar products run in f64 inside WebAssembly.
    function mixed(input, polar) {
        check((Array.isArray(input) || ArrayBuffer.isView(input)) &&
            input.length <= 9 * 65536 && input.length % 9 === 0);
        writeVectors(wasm, wasm.mesh_values, input);
        const size = wasm.multicore_mixed(polar);
        check(size >= 0);
        return size ? new Float32Array(geometryResult(wasm, size)) : new Float32Array();
    }
    return {
        ...Object.fromEntries(methods.map((name, code) => [name, (a, b) => batch(code, a, b)])),
        threadInfo(length, requested = 1, override) {
            const valid = n => Number.isInteger(n) && n >= 1 && n <= 8;
            check(Number.isInteger(length) && length >= 0 && length <= 0xffffffff);
            check(valid(requested) && (override === undefined || valid(override)));
            const [numProcs, maxThreads, numThreads, threadNum, start, end] =
                geometryResult(wasm, wasm.thread_team(requested, override ?? 0, length));
            return {numProcs, maxThreads, numThreads, threadNum, start, end};
        },
        mixedSvd: input => mixed(input, false),
        mixedPolar: input => mixed(input, true),
    };
}

// Compact 3×2 matrices have two XYZ columns. Symmetric 3×3 inputs use
// 11,21,31,22,32,33 and symmetric 2×2 outputs use 11,21,22. Await products
// on both backends. WebGPU executes f32 only and does not instantiate Wasm.
export async function createRectangularBatch(source, {
    backend = "wasm", precision = backend === "webgpu" ? "f32" : "f64", device,
} = {}) {
    check(backend === "wasm" || backend === "webgpu");
    check(precision === "f32" || (backend === "wasm" && precision === "f64"));
    const Typed = precision === "f32" ? Float32Array : Float64Array;
    let gpu;
    if (backend === "webgpu") {
        const { rectangularGpu } = await import("./matrix-gpu.mjs");
        gpu = await rectangularGpu(device);
    }
    const wasm = gpu ? null : await instantiate(source);
    let disposed = false;
    async function batch(code, left, right) {
        check(!disposed);
        for (const a of [left, right]) {
            check((Array.isArray(a) || ArrayBuffer.isView(a)) && a.length <= 6 * 65536);
            if (gpu) {
                for (let i = 0; i < a.length; ++i) check(Number.isFinite(a[i]));
            }
        }
        check(left.length % 6 === 0 && right.length === left.length / 6 * (code === 0 ? 2 : 6));
        if (gpu) {
            const a = new Float32Array(left), b = new Float32Array(right);
            check(a.every(Number.isFinite) && b.every(Number.isFinite));
            return gpu.run(code, a, b);
        }
        writeVectors(wasm, wasm.mesh_values, left, right);
        const size = wasm.multicore_rectangular(code, left.length, precision === "f32");
        check(size >= 0);
        return size ? new Typed(geometryResult(wasm, size)) : new Typed();
    }
    return {
        backend, precision,
        multiplyVector: (a, v) => batch(0, a, v),
        symmetricMultiply: (s, a) => batch(1, s, a),
        transposeProduct: (a, b) => batch(2, a, b),
        conjugate: (a, s) => batch(3, a, s),
        dispose() {
            if (!disposed) gpu?.dispose();
            disposed = true;
        },
    };
}

const MODULATION_KINDS = ["constant", "ramp", "sine", "sineStep"];

// A modulation is { kind: "constant", value } | { kind: "ramp", intercept, slope } |
// { kind: "sine", amplitude, frequencyHz, phase, shift } | { kind: "sineStep", start, end, from, to }.
function modulationArguments(modulation) {
    check(modulation && typeof modulation === "object" && !Array.isArray(modulation));
    const kind = MODULATION_KINDS.indexOf(modulation.kind);
    check(kind >= 0);
    const fields = [["value"], ["intercept", "slope"], ["amplitude", "frequencyHz", "phase", "shift"],
        ["start", "end", "from", "to"]][kind];
    check(Object.keys(modulation).length === fields.length + 1);
    const values = fields.map(name => modulation[name]);
    check(values.every(Number.isFinite));
    return [kind, ...values, 0, 0, 0].slice(0, 5);
}

// ChLinkForce: actuator, spring and damper terms of one link coordinate.
export async function createLinkForce(source, { active = false, actuator = 0, stiffness = 0, damping = 0,
    actuatorModulation, springModulation, damperModulation } = {}) {
    check(typeof active === "boolean" && [actuator, stiffness, damping].every(Number.isFinite));
    const wasm = await instantiate(source);
    wasm.link_force_init();
    const set = (field, value) => check(wasm.link_force_set(field, value));
    const modulate = (target, modulation) =>
        check(wasm.link_force_modulation(target, ...modulationArguments(modulation)));
    const object = {
        setActive(value) { check(typeof value === "boolean"); set(0, Number(value)); },
        setActuatorForceTorque(value) { check(Number.isFinite(value)); set(1, value); },
        setSpringCoefficient(value) { check(Number.isFinite(value)); set(2, value); },
        setDampingCoefficient(value) { check(Number.isFinite(value)); set(3, value); },
        setActuatorModulation(modulation) { modulate(0, modulation); },
        setSpringModulation(modulation) { modulate(1, modulation); },
        setDamperModulation(modulation) { modulate(2, modulation); },
        evaluate(x, xDt, t) {
            check([x, xDt, t].every(Number.isFinite));
            const [actuator, spring, damper, total] = geometryResult(wasm, wasm.link_force_eval(x, xDt, t));
            return { actuator, spring, damper, total };
        },
    };
    object.setActive(active);
    object.setActuatorForceTorque(actuator);
    object.setSpringCoefficient(stiffness);
    object.setDampingCoefficient(damping);
    if (actuatorModulation) object.setActuatorModulation(actuatorModulation);
    if (springModulation) object.setSpringModulation(springModulation);
    if (damperModulation) object.setDamperModulation(damperModulation);
    return object;
}

const LINK_LIMIT_SETTERS = { max: 0, min: 1, maxCushion: 2, minCushion: 3, springMax: 4, springMin: 5,
    dampingMax: 6, dampingMin: 7 };
const LINK_LIMIT_FLAGS = { active: 8, penalty: 9, lowerRow: 10, upperRow: 11 };
const LINK_LIMIT_MODULATIONS = { springMax: 0, springMin: 1, damperMax: 2, damperMin: 3, polarMax: 4 };

// ChLinkLimit: bounds, cushions and the penalty law of one link coordinate.
// Setters run in call order, as in Chrono: SetMax can move the minimum and the cushions.
export async function createLinkLimit(source) {
    const wasm = await instantiate(source);
    wasm.link_limit_init();
    return {
        set(name, value) {
            const op = LINK_LIMIT_SETTERS[name];
            check(op !== undefined && Number.isFinite(value));
            check(wasm.link_limit_set(op, value));
        },
        setFlag(name, value) {
            const op = LINK_LIMIT_FLAGS[name];
            check(op !== undefined && typeof value === "boolean");
            check(wasm.link_limit_set(op, Number(value)));
        },
        setModulation(name, modulation) {
            const target = LINK_LIMIT_MODULATIONS[name];
            check(target !== undefined);
            check(wasm.link_limit_modulation(target, ...modulationArguments(modulation)));
        },
        state() {
            const [min, max, minCushion, maxCushion, active, penalty, lowerRow, upperRow] =
                geometryResult(wasm, wasm.link_limit_state());
            return { min, max, minCushion, maxCushion, active: !!active, penalty: !!penalty,
                lowerRow: !!lowerRow, upperRow: !!upperRow };
        },
        evaluate(x, xDt, polar = 0) {
            check([x, xDt, polar].every(Number.isFinite));
            const [violation, force, polarMax, polarForce] =
                geometryResult(wasm, wasm.link_limit_eval(x, xDt, polar));
            return { violation, force, polarMax, polarForce };
        },
    };
}

// ChPathSteeringControllerPID on a Chrono 3-column or 9-column Bezier path.
export async function createPathSteering(source, path, options = {}) {
    check(options && typeof options === "object" && !Array.isArray(options) &&
        Object.keys(options).every(k => ["closed", "rear", "lookahead", "gains", "json"].includes(k)));
    const { closed = false, rear = false, lookahead = 5, gains = [0.5, 0, 0], json } = options;
    check(typeof closed === "boolean" && typeof rear === "boolean" && Number.isFinite(lookahead));
    check(json === undefined || (typeof json === "string" && json.length > 0 && !json.includes("\0")));
    // `json` is the text of a steering controller file: it replaces `gains` and `lookahead`.
    const wasm = await geometryInput(source, json === undefined ? path : `${json}\0${path}`);
    check(json === undefined
        ? wasm.path_steering_init && wasm.path_steering_init(closed, rear, lookahead, ...vector(gains))
        : wasm.path_steering_init_json && wasm.path_steering_init_json(closed, rear));
    const writePose = pose => writeVectors(wasm, wasm.mesh_values, packArmPose(pose));
    return {
        trackedSegment() {
            check(typeof wasm.path_steering_segment === "function");
            const index = wasm.path_steering_segment();
            check(index >= 0);
            return index;
        },
        reset(pose) {
            writePose(pose);
            check(wasm.path_steering_reset());
        },
        advance(pose, dt) {
            check(Number.isFinite(dt) && dt > 0);
            writePose(pose);
            const out = geometryResult(wasm, wasm.path_steering_advance(dt));
            return {
                sentinel: Array.from(out.slice(0, 3)), target: Array.from(out.slice(3, 6)),
                error: out[6], raw: out[7], steering: out[8],
            };
        },
    };
}

// The other four path steering controllers of ChSteeringController.cpp.
// `type` is "xt", "sr", "stanley" or "pp". A `json` text gives the controller
// its file description; the numeric options then supply the vehicle limits.
const PATH_CONTROLLER_TYPES = {
    xt: { kind: 1, keys: ["gains", "maxWheelAngle"], defaults: { gains: [0.4, 1, 1, 1], maxWheelAngle: 0 } },
    sr: { kind: 2, keys: ["gains", "previewTime", "maxWheelAngle", "axleSpace"],
        defaults: { gains: [0.1, 0], previewTime: 0.5, maxWheelAngle: 0.5, axleSpace: 2.5 } },
    stanley: { kind: 3, keys: ["gains", "deadZone", "maxWheelAngle"],
        defaults: { gains: [0, 0, 0], deadZone: 0, maxWheelAngle: 0.5 } },
    pp: { kind: 4, keys: ["gain", "startSpeed", "maxWheelAngle", "wheelBase"],
        defaults: { gain: 0, startSpeed: 2, maxWheelAngle: 0.5, wheelBase: 2 } },
};

const fixed = (values, n) => {
    check(values?.length === n);
    const result = Array.from(values);
    check(result.every(Number.isFinite));
    return result;
};

function pathControllerParameters(options) {
    check(options && typeof options === "object" && !Array.isArray(options));
    const spec = PATH_CONTROLLER_TYPES[options.type];
    check(spec && Object.keys(options).every(k => ["type", "json", "closed", "rear", "lookahead", ...spec.keys].includes(k)));
    const { closed = false, rear = false, lookahead = 5, json } = options;
    check(typeof closed === "boolean" && typeof rear === "boolean" && Number.isFinite(lookahead));
    check(json === undefined || (typeof json === "string" && json.length > 0 && !json.includes("\0")));
    const v = { ...spec.defaults, ...Object.fromEntries(spec.keys.filter(k => k in options).map(k => [k, options[k]])) };
    const numbers = {
        xt: () => [...fixed(v.gains, 4), v.maxWheelAngle],
        sr: () => [...fixed(v.gains, 2), v.previewTime, v.maxWheelAngle, v.axleSpace],
        stanley: () => [...fixed(v.gains, 3), v.deadZone, v.maxWheelAngle],
        pp: () => [v.gain, v.startSpeed, v.maxWheelAngle, v.wheelBase],
    }[options.type]();
    const values = [lookahead, ...numbers, 0].slice(0, 6);
    check(values.every(Number.isFinite));
    return { spec, closed, rear, json, values };
}

function initPathController(wasm, text, options) {
    const { spec, closed, rear, json, values } = pathControllerParameters(options);
    writeVectors(wasm, wasm.mesh_values, values);
    check(wasm.path_controller_init(spec.kind, closed, rear, json !== undefined));
}

export async function createPathController(source, path, options) {
    const { json } = options ?? {};
    const wasm = await geometryInput(source, json === undefined ? path : `${json}\0${path}`);
    initPathController(wasm, path, options);
    return {
        trackedSegment() {
            const index = wasm.path_controller_segment();
            check(index >= 0);
            return index;
        },
        reset(frame) {
            writeVectors(wasm, wasm.mesh_values, packArmPose(frame));
            check(wasm.path_controller_reset());
        },
        // `frame.velocity` is the world velocity of the reference origin.
        advance(frame, time, dt) {
            check(Number.isFinite(time) && Number.isFinite(dt) && dt > 0);
            writeVectors(wasm, wasm.mesh_values, packArmPose(frame), vector(frame.velocity));
            const out = geometryResult(wasm, wasm.path_controller_advance(time, dt));
            return {
                sentinel: Array.from(out.slice(0, 3)), target: Array.from(out.slice(3, 6)),
                error: out[6], raw: out[7], steering: out[8],
            };
        },
    };
}

function compliantGearFields([slip, rate, toothTorque, a, b, energy, lossPower]) {
    return { slip, rate, toothTorque, torques: [a, b], energy, lossPower };
}

function gearShaftInput(shafts) {
    const input = [];
    for (const shaft of shafts) {
        check(shaft && typeof shaft === "object");
        const { inertia, angle = 0, speed = 0, fixed = false, acceleration = 0 } = shaft;
        check(typeof fixed === "boolean");
        input.push(inertia, angle, speed, Number(fixed), acceleration);
    }
    return input;
}

// Standalone compliant gear pair with Chrono's fixed-step HHT algorithm.
export async function createShaftGear(source, options) {
    check(options && typeof options === "object");
    const { shafts, ratio, stiffness, damping = 0, alpha = -0.2, multiplier = 0 } = options;
    check(Array.isArray(shafts) && shafts.length === 2 &&
        [ratio, stiffness, damping, alpha, multiplier].every(Number.isFinite));
    const input = gearShaftInput(shafts);
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, input);
    check(wasm.gear_pair_init && wasm.gear_pair_init(ratio, stiffness, damping, alpha, multiplier));
    const state = () => {
        const values = geometryResult(wasm, wasm.gear_pair_state());
        const read = i => ({ angle: values[i], speed: values[i + 1], acceleration: values[i + 2] });
        return { ...compliantGearFields(values), shafts: [read(7), read(10)],
            reactions: [values[13], values[14]], multiplier: values[15] };
    };
    return {
        state,
        step(dt, torqueA, torqueB) {
            check([dt, torqueA, torqueB].every(Number.isFinite) && wasm.gear_pair_step(dt, torqueA, torqueB));
            return state();
        },
    };
}

// Shared visual shapes are independent of the rigid system and its colliders.
// Mesh buffers use local coordinates. A snapshot supplies each world pose.
export async function createVisualModel(source) {
    const wasm = await instantiate(source);
    const validId = id => Number.isInteger(id) && id >= 0 && id < 100_000;
    function material(id, { diffuse = [1, 1, 1], opacity = 1 } = {}) {
        const rgb = vector(diffuse);
        check([...rgb, opacity].every(v => Number.isFinite(v) && v >= 0 && v <= 1));
        const result = wasm.visual_material(id, ...rgb, opacity);
        check(result >= 0);
        return result;
    }
    function numericArray(data, limit) {
        check((Array.isArray(data) || ArrayBuffer.isView(data)) &&
            Number.isInteger(data.length) && data.length <= limit);
    }
    // BlenderScene uses degrees. Omitting a body places the camera or light
    // in world space. A custom scene frame replaces the up-axis conversion.
    function blenderScene(scene) {
        const object = (value, keys) => check(value && typeof value === "object" &&
            !Array.isArray(value) && !ArrayBuffer.isView(value) && Object.keys(value).every(k => keys.includes(k)));
        object(scene, ["resolution", "frame", "itemAxes", "assetAxes", "wireframeThickness", "cameras", "lights"]);
        const { resolution, frame, itemAxes, assetAxes, wireframeThickness = .001, cameras = [], lights = [] } = scene;
        for (const list of [cameras, lights]) check(Array.isArray(list) && list.length <= 1024);
        if (resolution !== undefined) check(Array.isArray(resolution) && resolution.length === 2 &&
            resolution.every(x => Number.isInteger(x) && x >= 4 && x <= 65536));
        for (const size of [itemAxes, assetAxes, wireframeThickness])
            check(size === undefined || (Number.isFinite(size) && size > 0));
        const values = [...(resolution ?? [0, 0]), wireframeThickness, itemAxes ?? 0, assetAxes ?? 0,
            Number(frame !== undefined), cameras.length, lights.length];
        if (frame !== undefined) {
            object(frame, ["position", "rotation"]);
            values.push(...vector(frame.position ?? [0, 0, 0]), ...vehicleRotation(frame.rotation ?? [1, 0, 0, 0]));
        }
        for (const camera of cameras) {
            object(camera, ["body", "position", "aim", "up", "angleDeg", "orthographic"]);
            const { body, position, aim, up = [0, 1, 0], angleDeg, orthographic = false } = camera;
            check(body === undefined || validId(body));
            check(Number.isFinite(angleDeg) && typeof orthographic === "boolean");
            values.push(body ?? -1, ...vector(position), ...vector(aim), ...vector(up), angleDeg, Number(orthographic));
        }
        for (const light of lights) {
            object(light, ["body", "position", "color", "energy", "castShadow"]);
            const { body, position, color = [1, 1, 1], energy, castShadow = true } = light;
            check(body === undefined || validId(body));
            check(Number.isFinite(energy) && typeof castShadow === "boolean");
            values.push(body ?? -1, ...vector(position), ...vector(color), energy, Number(castShadow));
        }
        check(values.every(Number.isFinite));
        return values;
    }
    // Contact reports are in Chrono world coordinates, before the exporter
    // applies the scene frame. One immutable style per animation.
    function blenderContacts(frames, contacts, style = {}) {
        check(Array.isArray(contacts) && contacts.length === frames);
        check(style && typeof style === "object" && !Array.isArray(style) && !ArrayBuffer.isView(style));
        const { type = "arrow", color = [1, 0, 0], range = [0, 10] } = style;
        const kind = ["bar", "arrow", "sphere"].indexOf(type);
        const dimensions = kind === 2 ? ["size"] : ["length", "width"];
        check(kind >= 0 && Object.keys(style).every(k => ["type", "color", "range", ...dimensions].includes(k)));
        check(Array.isArray(range) && range.length === 2 && range.every(Number.isFinite));
        const scale = value => {
            if (Number.isFinite(value)) return [0, value];
            check(value && typeof value === "object" && Object.keys(value).length === 1 &&
                Object.hasOwn(value, "perNewton") && Number.isFinite(value.perNewton));
            return [1, value.perNewton];
        };
        const length = kind === 2 ? [0, 0] : scale(style.length === undefined ? { perNewton: .1 } : style.length);
        const width = kind === 2 ? scale(style.size === undefined ? .01 : style.size) :
            scale(style.width === undefined ? .001 : style.width);
        const rgb = color === "force" ? [0,0,0] : vector(color);
        let count = 0;
        for (const row of contacts) {
            check(Array.isArray(row));
            count += row.length;
            check(count <= 100_000);
        }
        const packet = new Float64Array(11 + frames + 9 * count);
        packet.set([kind, ...length, ...width, Number(color !== "force"), ...rgb, ...range]);
        let i = 11;
        for (const row of contacts) {
            packet[i++] = row.length;
            for (const { pointA, normal, force } of row) {
                packet.set(vector(pointA), i);
                packet.set(vector(normal), i + 3);
                packet.set(vector(force), i + 6);
                i += 9;
            }
        }
        return packet;
    }
    // Optional texture-coordinate seams and per-frame overrides for every
    // material in model order. Image files must be accessible to Blender.
    // Mesh IDs are listed once. Every frame supplies a complete triangle
    // snapshot for each listed shape, shared across all its attachments.
    function blenderMeshes(frames, records) {
        check(Array.isArray(records) && records.length === frames && Array.isArray(records[0]));
        const width = records[0].length;
        check(width > 0 && width * frames <= 100_000);
        const ids = Array.from(records[0], shape => shape?.mesh);
        check(ids.every(validId) && new Set(ids).size === width);
        const chunks = [[width], ids];
        let size = 1 + width;
        function add(...parts) {
            for (const values of parts) {
                size += values.length;
                check(size <= 18_000_000);
                chunks.push(values);
            }
        }
        for (const row of records) {
            check(Array.isArray(row) && row.length === width);
            for (const [i, shape] of row.entries()) {
                check(shape && shape.mesh === ids[i] && Object.keys(shape).every(k =>
                    ["mesh", "positions", "indices", "colors", "uv"].includes(k)));
                const { mesh, positions, indices, colors = [], uv } = shape;
                for (const v of [positions, indices, colors]) numericArray(v, 3_000_000);
                check(positions.length >= 9 && positions.length % 3 === 0 &&
                    indices.length >= 3 && indices.length % 3 === 0 &&
                    (colors.length === 0 || colors.length === positions.length));
                add([positions.length / 3, indices.length / 3, Number(colors.length > 0), Number(uv !== undefined)],
                    positions, indices, colors);
                if (uv !== undefined) {
                    check(uv && Object.keys(uv).every(k => k === "coords" || k === "indices"));
                    const { coords, indices: corners = [] } = uv;
                    numericArray(coords, 6_000_000);
                    numericArray(corners, 3_000_000);
                    check(coords.length > 0 && coords.length % 2 === 0 &&
                        (!corners.length || corners.length === indices.length));
                    add([mesh, coords.length / 2, corners.length / 3], coords, corners);
                }
            }
        }
        const packed = new Float64Array(size);
        let offset = 0;
        for (const chunk of chunks) {
            for (const v of chunk) {
                check(Number.isFinite(v));
                packed[offset++] = v;
            }
        }
        return packed;
    }
    // frameBodies is a list of active owner IDs per frame. The pose and
    // frameMeshes arrays keep their complete, stable indexing throughout.
    function blenderItems(frames, count, rank, visibleOnly, bodyTags, frameBodies) {
        check(Number.isInteger(rank) && rank >= -1 && rank <= 2147483647 && typeof visibleOnly === "boolean");
        const tagged = bodyTags !== undefined, masked = frameBodies !== undefined;
        if (!tagged && !masked && rank === -1 && !visibleOnly) return null;
        check(count > 0);
        const data = new Float64Array(4 + (tagged ? count : 0) + (masked ? frames * count : 0));
        data.set([rank, Number(visibleOnly), Number(tagged), Number(masked)]);
        let offset = 4;
        if (tagged) {
            check(Array.isArray(bodyTags) && bodyTags.length === count && new Set(bodyTags).size === count);
            for (const tag of bodyTags) {
                check(Number.isInteger(tag) && tag >= -2147483648 && tag <= 2147483647);
                data[offset++] = tag;
            }
        }
        if (masked) {
            check(Array.isArray(frameBodies) && frameBodies.length === frames);
            let total = 0;
            for (const list of frameBodies) {
                check(Array.isArray(list));
                total += list.length;
                check(total <= 1_000_000);
                for (const id of list) {
                    check(validId(id) && id < count);
                    data[offset + id] = 1;
                }
                offset += count;
            }
        }
        return data;
    }
    // Each link uses two owner-local frames. Its membership is independent
    // of the bodies currently selected for display.
    function blenderLinks(frames, count, rows, size = .04) {
        check(Array.isArray(rows) && rows.length === frames && count > 0 && Number.isFinite(size) && size > 0);
        let total = 0;
        for (const row of rows) {
            check(Array.isArray(row));
            total += row.length;
            check(total <= 100_000);
        }
        const packet = new Float64Array(1 + frames + total * 16);
        packet[0] = size;
        let offset = 1;
        for (const row of rows) {
            packet[offset++] = row.length;
            for (const link of row) {
                check(link && Object.keys(link).every(k => k === "bodies" || k === "anchors"));
                const { bodies, anchors } = link;
                check(Array.isArray(bodies) && bodies.length === 2 && Array.isArray(anchors) && anchors.length === 2);
                for (const owner of bodies) {
                    check(validId(owner) && owner < count);
                    packet[offset++] = owner;
                }
                for (const anchor of anchors) {
                    check(anchor && typeof anchor === "object" && !Array.isArray(anchor) && !ArrayBuffer.isView(anchor)
                        && Object.keys(anchor).every(k => k === "position" || k === "rotation"));
                    packet.set(vector(anchor.position ?? [0,0,0]), offset);
                    packet.set(vehicleRotation(anchor.rotation ?? [1,0,0,0]), offset + 3);
                    offset += 7;
                }
            }
        }
        return packet;
    }
    function mappedExport(owners, count, yUp, data, frames, maps, materials, scene, glyphs, geometry, items, links) {
        check(typeof wasm.visual_blender_mapped === "function");
        check(materials.length === 0 || Array.isArray(materials[0]));
        const width = materials[0]?.length ?? 0;
        check(materials.length === 0 || (materials.length === frames && width > 0 && frames * width <= 100_000));
        let size = 0;
        const layers = Array.from(maps, layer => {
            check(layer && validId(layer.mesh) && Object.keys(layer).every(k => ["mesh", "coords", "indices"].includes(k)));
            const { mesh, coords, indices = [] } = layer;
            numericArray(coords, 6_000_000);
            numericArray(indices, 3_000_000);
            check(coords.length > 0 && coords.length % 2 === 0 && indices.length % 3 === 0);
            size += 3 + coords.length + indices.length;
            check(size <= 9_300_000);
            return { mesh, coords, indices };
        });
        const uv = new Float64Array(size);
        let offset = 0;
        for (const { mesh, coords, indices } of layers) {
            uv.set([mesh, coords.length / 2, indices.length / 3], offset);
            offset += 3;
            for (const values of [coords, indices]) {
                for (const v of values) {
                    check(Number.isFinite(v));
                    uv[offset++] = v;
                }
            }
        }
        const textures = ["diffuseTexture", "metallicTexture", "roughnessTexture", "bumpMap"];
        const keys = ["diffuse", "opacity", "metallic", "roughness", "emissive", ...textures];
        const values = new Float64Array(9 * width * frames);
        const paths = [];
        let chars = 0;
        offset = 0;
        for (const frame of materials) {
            check(Array.isArray(frame) && frame.length === width);
            for (const mat of frame) {
                check(mat && typeof mat === "object" && !Array.isArray(mat) && !ArrayBuffer.isView(mat) &&
                    Object.keys(mat).every(k => keys.includes(k)));
                const { diffuse = [1, 1, 1], opacity = 1, metallic = 0, roughness = 0, emissive = [0, 0, 0] } = mat;
                const row = [...vector(diffuse), opacity, metallic, roughness, ...vector(emissive)];
                check(row.every(x => Number.isFinite(x) && x >= 0 && x <= 1));
                values.set(row, offset);
                offset += 9;
                for (const key of textures) {
                    const path = mat[key];
                    check(path === undefined || typeof path === "string" && path.length > 0 &&
                        path.length <= 4096 && !path.includes("\0"));
                    chars += (path?.length ?? 0) + 1;
                    check(chars <= 4 * 1024 * 1024);
                    paths.push(path ?? "");
                }
            }
        }
        paths.push("");
        writeBytes(wasm, new TextEncoder().encode(paths.join("\0")));
        const header = scene === undefined && !glyphs && !geometry && !items && !links ? [] : blenderScene(scene === undefined ? {} : scene);
        writeVectors(wasm, wasm.mesh_values, links ?? [], items ?? [], geometry ?? [], glyphs ?? [], header, owners, data, [layers.length, width], uv, values);
        if (links) return wasm.visual_blender_links(owners.length, count, yUp, frames, glyphs?.length ?? 0,
            geometry?.length ?? 0, items?.length ?? 0, links.length);
        if (items) return wasm.visual_blender_list(owners.length, count, yUp, frames, glyphs?.length ?? 0,
            geometry?.length ?? 0, items.length);
        if (geometry) return wasm.visual_blender_dynamic(owners.length, count, yUp, frames, glyphs?.length ?? 0, geometry.length);
        if (glyphs) return wasm.visual_blender_contacts(owners.length, count, yUp, frames, glyphs.length);
        if (header.length) return wasm.visual_blender_scene(owners.length, count, yUp, frames);
        return wasm.visual_blender_mapped(owners.length, count, yUp, frames);
    }
    function pose({ position = [0, 0, 0], rotation = [1, 0, 0, 0] } = {}) {
        writeVectors(wasm, wasm.mesh_values, vector(position), vehicleRotation(rotation));
    }
    return {
        addMaterial: options => material(-1, options),
        setMaterial(id, options) {
            check(validId(id));
            material(id, options);
        },
        addMesh({ positions, indices, colors = [] }, materialId) {
            check(validId(materialId));
            for (const v of [positions, indices, colors]) {
                numericArray(v, 3_000_000);
                check(v.length % 3 === 0);
            }
            check(positions.length && indices.length && (!colors.length || colors.length === positions.length));
            writeVectors(wasm, wasm.mesh_values, positions, indices, colors);
            const id = wasm.visual_mesh_add(positions.length / 3, indices.length / 3, materialId);
            check(id >= 0);
            return id;
        },
        mesh(id) {
            check(validId(id));
            const d = geometryResult(wasm, wasm.visual_mesh(id));
            const n = 3 * d[0];
            const count = wasm.visual_colors(id);
            const colors = count ? Float32Array.from(geometryResult(wasm, count)) : new Float32Array();
            return { positions: d.subarray(1, 1 + n), normals: d.subarray(1 + n, 1 + 2 * n),
                indices: Uint32Array.from(d.subarray(1 + 2 * n)), colors };
        },
        updateMesh(id, { heights, colors }) {
            check(validId(id) && (heights !== undefined || colors !== undefined));
            if (heights !== undefined) {
                numericArray(heights, 1_000_000);
                check(heights.length > 0);
            }
            if (colors !== undefined) numericArray(colors, 3_000_000);
            writeVectors(wasm, wasm.mesh_values, heights ?? [], colors ?? []);
            check(wasm.visual_update(id, heights?.length ?? 0, colors !== undefined));
        },
        // Scale the original local heights and map the result to an RGB gradient.
        modulateHeights(id, factor, { range = [-1, 1], low = [0.1, 0, 0.9], high = [0.8, 0.1, 0.1] } = {}) {
            check(validId(id) && Number.isFinite(factor) && range?.length === 2 &&
                Number.isFinite(range[0]) && Number.isFinite(range[1]));
            writeVectors(wasm, wasm.mesh_values, vector(low), vector(high));
            check(wasm.visual_modulate(id, factor, range[0], range[1]));
        },
        resetMesh(id) {
            check(validId(id) && wasm.visual_reset_mesh(id));
        },
        meshBuffers(id) {
            check(validId(id));
            const n = wasm.visual_buffers(id);
            check(n > 0);
            const copy = (slot, width) =>
                new Float32Array(wasm.memory.buffer, wasm.visual_buffer(slot) >>> 0, n * width).slice();
            return { positions: copy(0, 3), normals: copy(1, 3), colors: copy(2, 4) };
        },
        // Bind a portable preview to the current instances. Rebinding resets masks.
        bindVsg(bindings) {
            check(Array.isArray(bindings) && bindings.length <= 100_000);
            const values = new Float64Array(2 * bindings.length);
            for (let i = 0; i < bindings.length; ++i) {
                const { tag = 0, dynamic = false } = bindings[i];
                check(tag === (tag | 0) && typeof dynamic === "boolean");
                values[i*2] = tag;
                values[i*2+1] = Number(dynamic);
            }
            writeVectors(wasm, wasm.mesh_values, values);
            check(wasm.visual_vsg_bind());
        },
        updateVsg(parent) {
            pose(parent);
            check(wasm.visual_vsg_update());
        },
        setVsgVisible(tag, show) {
            check(tag === (tag | 0) && typeof show === "boolean" && wasm.visual_vsg_visible(tag, show));
        },
        vsgDraws() {
            const d = geometryResult(wasm, wasm.visual_vsg_draws());
            return Array.from({ length: d[0] }, (_, i) => {
                const k = 1 + 19*i;
                return { buffer: d[k], tag: d[k+1], visible: Boolean(d[k+2]),
                    matrix: Float32Array.from(d.subarray(k+3,k+19)) };
            });
        },
        vsgBuffer(id) {
            check(validId(id));
            const [mesh, dynamic, n, count, p, normal, uv, rgba, index] =
                geometryResult(wasm, wasm.visual_vsg_buffer(id));
            const floats = (offset, width) => new Float32Array(wasm.memory.buffer, offset, n*width).slice();
            return { mesh, dynamic: Boolean(dynamic), positions: floats(p,3), normals: floats(normal,3),
                uv: floats(uv,2), colors: floats(rgba,4),
                indices: new Uint32Array(wasm.memory.buffer, index, count).slice() };
        },
        // Unlit XY, positive-height viewport, no depth or blending. Top-left RGBA8.
        renderVsg(width, height, halfExtent = 1) {
            check(Number.isFinite(halfExtent) && halfExtent > 0);
            check(Number.isInteger(width) && Number.isInteger(height) &&
                width > 0 && height > 0 && width*height <= 4_000_000);
            const p = wasm.visual_vsg_render(width, height, halfExtent) >>> 0;
            check(p !== 0);
            return new Uint8Array(wasm.memory.buffer, p, width*height*4).slice();
        },
        // Right-handed look-at camera, vertical angle in degrees. Near maps to
        // depth 1, far and the transparent clear color map to depth 0.
        renderVsgPerspective(width, height, { eye, target, up, fovYDeg, near, far }) {
            check(Number.isInteger(width) && Number.isInteger(height) &&
                width > 0 && height > 0 && width*height <= 4_000_000);
            writeVectors(wasm, wasm.mesh_values, vector(eye), vector(target), vector(up), [fovYDeg, near, far]);
            const [color, depth] = geometryResult(wasm, wasm.visual_vsg_perspective(width, height));
            return { rgba: new Uint8Array(wasm.memory.buffer, color, width*height*4).slice(),
                depth: new Float32Array(wasm.memory.buffer, depth, width*height).slice() };
        },
        // Texture paths are opaque UTF-8 metadata. No file is read.
        setTexture(material, texture) {
            check(validId(material));
            if (texture === null) {
                check(wasm.visual_set_texture(material, true, 1, 1));
                return;
            }
            const { filename, scale = [1, 1] } = texture;
            check(typeof filename === "string" && filename.length <= 4096 && !/[\uD800-\uDFFF]/u.test(filename));
            check(scale?.length === 2 && Number.isFinite(scale[0]) && Number.isFinite(scale[1]));
            writeText(wasm, filename);
            check(wasm.visual_set_texture(material, false, scale[0], scale[1]));
        },
        texture(material) {
            check(validId(material));
            const count = wasm.visual_texture(material);
            check(count >= 0);
            if (!count) return null;
            const values = geometryResult(wasm, count);
            return { filename: new TextDecoder("utf-8", { ignoreBOM: true }).decode(Uint8Array.from(values.subarray(2))),
                scale: Array.from(values.subarray(0, 2)) };
        },
        // Supply flat streams. Omit indices for UVs or normals per vertex.
        setChannels(mesh, { uv = [], uvIndices = [], normals = [], normalIndices = [] }) {
            check(validId(mesh));
            numericArray(uv, 6_000_000);
            check(uv.length % 2 === 0);
            numericArray(normals, 9_000_000);
            numericArray(uvIndices, 3_000_000);
            numericArray(normalIndices, 3_000_000);
            check([uvIndices, normals, normalIndices].every(v => v.length % 3 === 0));
            writeVectors(wasm, wasm.mesh_values, uv, uvIndices, normals, normalIndices);
            check(wasm.visual_set_channels(mesh, uv.length / 2, uvIndices.length / 3,
                normals.length / 3, normalIndices.length / 3));
        },
        // Original local streams and seam indices, without material scaling.
        channels(mesh) {
            check(validId(mesh));
            const d = geometryResult(wasm, wasm.visual_channels(mesh));
            const a = 3 + 2*d[0], b = a + 3*d[1], c = b + 3*d[2];
            return { uv: d.subarray(3, a), uvIndices: Uint32Array.from(d.subarray(a, b)),
                normals: d.subarray(b, c), normalIndices: Uint32Array.from(d.subarray(c)) };
        },
        // Expanded world-space positions, normals and scaled UVs, in face order.
        instanceCorners(id, parent) {
            check(validId(id));
            pose(parent);
            const d = geometryResult(wasm, wasm.visual_corners(id));
            const n = d[0] * 3;
            return { positions: d.subarray(1, 1+n), normals: d.subarray(1+n, 1+2*n), uv: d.subarray(1+2*n) };
        },
        addNode({ parent = null, ...frame } = {}) {
            check(parent === null || validId(parent));
            pose(frame);
            const id = wasm.visual_add_node(parent ?? -1);
            check(id >= 0);
            return id;
        },
        nodeFrame(id) {
            check(validId(id));
            const d = Array.from(geometryResult(wasm, wasm.visual_node_frame(id)));
            return { position: d.slice(0, 3), rotation: d.slice(3) };
        },
        setNodeFrames(edits) {
            check(Array.isArray(edits) && edits.length <= 100_000);
            const poses = new Float64Array(8 * edits.length);
            for (let i = 0; i < edits.length; i++) {
                const { id, position = [0, 0, 0], rotation = [1, 0, 0, 0] } = edits[i];
                check(validId(id));
                poses[8*i] = id;
                poses.set(vector(position), 8*i+1);
                poses.set(vehicleRotation(rotation), 8*i+4);
            }
            writeVectors(wasm, wasm.mesh_values, poses);
            check(wasm.visual_set_nodes());
        },
        addInstance(mesh, { wireframe = false, node = null, ...frame } = {}) {
            check(validId(mesh) && typeof wireframe === "boolean" && (node === null || validId(node)));
            pose(frame);
            const id = node === null ? wasm.visual_add_instance(mesh, wireframe) :
                wasm.visual_add_child(mesh, node, wireframe);
            check(id >= 0);
            return id;
        },
        setFrame(id, frame) {
            check(validId(id));
            pose(frame);
            check(wasm.visual_set_frame(id));
        },
        setVisible(mesh, visible) {
            check(validId(mesh) && typeof visible === "boolean" && wasm.visual_set_visible(mesh, visible));
        },
        // Files for the Chrono Blender add-on. Each frame contains one world
        // pose per body. Owners map the model's instances to those body IDs.
        // frameContacts[i] accepts the result of world.contactReports().
        exportBlender(frames, { owners = [], up = "Y", startFrame = 0, uvMaps = [], frameMaterials = [],
            scene, frameContacts, contactStyle, frameMeshes, frameBodies, rank = -1, bodyTags, visibleOnly = false,
            frameLinks, linkSize } = {}) {
            check(Array.isArray(uvMaps) && uvMaps.length <= 100_000 && Array.isArray(frameMaterials));
            check(Array.isArray(frames) && frames.length > 0 && Array.isArray(frames[0]));
            const count = frames[0].length;
            check((count > 0 || frameContacts !== undefined) && count <= 100_000 &&
                frames.length * Math.max(1, count) <= 1_000_000);
            check(frameContacts !== undefined || contactStyle === undefined);
            check(frameLinks !== undefined || linkSize === undefined);
            const links = frameLinks === undefined ? null : blenderLinks(frames.length, count, frameLinks, linkSize);
            const items = blenderItems(frames.length, count, rank, visibleOnly, bodyTags, frameBodies);
            const geometry = frameMeshes === undefined ? null : blenderMeshes(frames.length, frameMeshes);
            const glyphs = frameContacts === undefined ? null : blenderContacts(frames.length, frameContacts, contactStyle);
            check(Number.isInteger(startFrame) && startFrame >= 0 &&
                startFrame + frames.length <= 0x100000000 && (up === "Y" || up === "Z"));
            check(Array.isArray(owners) && owners.length <= 100_000 && owners.every(validId));
            const data = new Float64Array(7 * frames.length * count);
            let i = 0;
            for (const frame of frames) {
                check(Array.isArray(frame) && frame.length === count);
                for (const body of frame) {
                    check(body && typeof body === "object");
                    data.set(vector(body.position ?? [0, 0, 0]), i);
                    data.set(vehicleRotation(body.rotation ?? [1, 0, 0, 0]), i + 3);
                    i += 7;
                }
            }
            let n;
            if (uvMaps.length || frameMaterials.length || scene !== undefined || glyphs || geometry || items || links) {
                n = mappedExport(owners, count, up === "Y", data, frames.length, uvMaps, frameMaterials, scene, glyphs, geometry, items, links);
            } else {
                writeVectors(wasm, wasm.mesh_values, owners, data);
                n = wasm.visual_blender(owners.length, count, up === "Y");
            }
            check(n > 0);
            const bytes = new Uint8Array(wasm.memory.buffer, wasm.mesh_text() >>> 0, n);
            return new TextDecoder().decode(bytes).split("\0").map((text, j) => ({
                path: j ? `output/state${String(startFrame + j - 1).padStart(5, "0")}.py` : "exported.assets.py",
                text,
            }));
        },
        snapshot(parent) {
            pose(parent);
            const d = Array.from(geometryResult(wasm, wasm.visual_snapshot()));
            const box = i => ({ min: d.slice(i, i + 3), max: d.slice(i + 3, i + 6) });
            const instances = [];
            for (let i = 14; i < d.length; i += 21) {
                instances.push({ mesh: d[i], material: d[i + 1],
                    visible: Boolean(d[i + 2]), wireframe: Boolean(d[i + 3]),
                    diffuse: d.slice(i + 4, i + 7), opacity: d[i + 7],
                    position: d.slice(i + 8, i + 11), rotation: d.slice(i + 11, i + 15),
                    bounds: box(i + 15) });
            }
            return { bounds: d[0] ? box(1) : null, visibleBounds: d[7] ? box(8) : null, instances };
        },
    };
}

// In-process Fluid_BUOY + Solid exchange. No socket or preCICE runtime.
export async function createSphereDrop(source, options = {}) {
    const defaults = {
        mass: 3.522, gravity: -9.8, height: 0.18, velocity: 0, windowSize: 0.001,
        solidStep: 0.001, radius: 0.12, density: 1000, dragCoefficient: 0.47, fluidGravity: 9.81,
    };
    check(options && typeof options === "object" && !Array.isArray(options));
    check(Object.keys(options).every(key => key === "windows" || Object.hasOwn(defaults, key)));
    const { windows = 1000, ...config } = options;
    check(Number.isInteger(windows) && windows > 0 && windows <= 0xffffffff);
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, Object.values({ ...defaults, ...config }));
    check(wasm.drop_init(windows));
    const state = ([window, time, height, velocity, acceleration]) => ({ window, time, height, velocity, acceleration });
    function unpack(data) {
        const [substeps, depth, applied, solidImpulse, fluidImpulse] = data.subarray(10);
        return { start: state(data), end: state(data.subarray(5)), substeps, depth, force: applied, solidImpulse, fluidImpulse };
    }
    function exchange(action, force = 0) {
        check(Number.isFinite(force));
        return unpack(geometryResult(wasm, wasm.drop_exchange(action, force)));
    }
    return {
        state: () => state(geometryResult(wasm, wasm.drop_exchange(0, 0))),
        sample(height, velocity) {
            check(Number.isFinite(height) && Number.isFinite(velocity));
            const [depth, buoyancy, drag, force] = geometryResult(wasm, wasm.drop_sample(height, velocity));
            return { depth, buoyancy, drag, force };
        },
        trial: force => force === undefined ? exchange(1) : exchange(2, force),
        // An unconverged trial leaves nothing pending. Accept or reject
        // a converged window before requesting the next trial.
        trialImplicit(options = {}) {
            check(options && typeof options === "object" && !Array.isArray(options));
            const { fluidStep = 0.01, tolerance = 1e-7, relaxation = 1, maxIterations = 50, ...other } = options;
            check(Object.keys(other).length === 0 && [fluidStep, tolerance, relaxation].every(Number.isFinite));
            check(Number.isInteger(maxIterations) && maxIterations >= 1 && maxIterations <= 1000);
            const data = geometryResult(wasm, wasm.drop_implicit(fluidStep, tolerance, relaxation, maxIterations));
            const [converged, solid, fluid] = data;
            const solidSteps = Array.from(data.subarray(3, 3 + solid));
            const fluidSteps = Array.from(data.subarray(3 + solid, 3 + solid + fluid));
            const iterations = [];
            for (let k = 3 + solid + fluid; k < data.length; k += 20) {
                const [depth, buoyancy, drag, force, residual] = data.subarray(k + 15);
                iterations.push({ exchange: unpack(data.subarray(k)), response: { depth, buoyancy, drag, force }, residual });
            }
            return { converged: Boolean(converged), solidSteps, fluidSteps, iterations };
        },
        accept: () => exchange(3),
        reject() { check(wasm.drop_exchange(4, 0)); },
        step: () => exchange(5),
    };
}

// Nearest reference vertices for consistent kinematics and conservative loads.
export async function createInterfaceMap(source, solid, fluid) {
    const count = points => Array.isArray(points) && points.length > 0 && points.length <= 100000;
    check(count(solid) && count(fluid) && solid.length * fluid.length <= 16000000);
    const ns = solid.length, nf = fluid.length;
    function pack(points, expected) {
        check(Array.isArray(points) && points.length === expected);
        const data = new Float64Array(3 * expected);
        for (let i = 0; i < expected; ++i) data.set(vector(points[i]), 3 * i);
        return data;
    }
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, pack(solid, ns), pack(fluid, nf));
    const indices = Array.from(geometryResult(wasm, wasm.coupling_map_init(ns)));
    function apply(values, conservative) {
        writeVectors(wasm, wasm.mesh_values, pack(values, conservative ? nf : ns));
        const data = geometryResult(wasm, wasm.coupling_map_apply(conservative));
        return Array.from({ length: data.length / 3 }, (_, i) => Array.from(data.subarray(3 * i, 3 * i + 3)));
    }
    return {
        indices,
        consistent: values => apply(values, false),
        conservative: loads => apply(loads, true),
        resultant(loads, positions, center) {
            writeVectors(wasm, wasm.mesh_values, pack(loads, nf), vector(center), pack(positions, ns));
            const result = geometryResult(wasm, wasm.coupling_map_resultant());
            return { force: Array.from(result.subarray(0, 3)), moment: Array.from(result.subarray(3)) };
        },
    };
}

// Restore a standalone sequence or rotation commands with optional shared
// ChFunctionPositionXYZFunctions. setDuration(i, duration) retimes and runs Setup.
// setRampSlope affects every alias. Call setup() to refresh join corrections.
export async function loadSequenceArchive(source, text) {
    check(typeof text === "string" && text.length > 0 && text.length <= 4 * 1024 * 1024);
    check(!/[\uD800-\uDFFF]/u.test(text));
    const wasm = await geometryInput(source, text);
    check(typeof wasm.sequence_archive_read === "function");
    const info = geometryResult(wasm, wasm.sequence_archive_read());
    function readRamps() {
        const count = wasm.sequence_archive_ramps();
        return count ? Array.from(geometryResult(wasm, count)) : [];
    }
    let rampIds = readRamps();
    let functionIds = Array.from(info.subarray(2));
    const width = wasm.sequence_archive_axes?.() ?? 0;
    const axes = width ? Array.from(geometryResult(wasm, width)) : [];
    const count = wasm.sequence_archive_position_ids?.() ?? 0;
    const channels = count ? Array.from(geometryResult(wasm, count)) : [];
    let end = info[1];
    function eventTimes() {
        check(typeof wasm.sequence_archive_times === "function");
        return Array.from(geometryResult(wasm, wasm.sequence_archive_times()));
    }
    function refresh() {
        functionIds = Array.from(geometryResult(wasm, wasm.sequence_archive_ids()));
        rampIds = readRamps();
        end = eventTimes().at(-1);
    }
    return {
        eventTimes,
        get rampIds() { return rampIds.slice(); },
        get functionIds() { return functionIds.slice(); },
        start: info[0], get end() { return end; },
        axes: Array.from({ length: width / 3 }, (_, i) => axes.slice(3 * i, 3 * i + 3)),
        positionIds: Array.from({ length: count / 3 }, (_, i) => channels.slice(3 * i, 3 * i + 3)),
        positions(t) {
            check(Number.isFinite(t));
            if (!count) return [];
            const n = wasm.sequence_archive_positions(t);
            check(n === 3 * count);
            const values = Array.from(geometryResult(wasm, n));
            return Array.from({ length: count / 3 }, (_, i) => {
                const j = 9 * i;
                return { position: values.slice(j, j + 3), velocity: values.slice(j + 3, j + 6),
                    acceleration: values.slice(j + 6, j + 9) };
            });
        },
        rotations(t) {
            check(Number.isFinite(t));
            if (!width) return [];
            const values = Array.from(geometryResult(wasm, wasm.sequence_archive_rotations(t)));
            return Array.from({ length: width / 3 }, (_, i) => {
                const n = 10 * i;
                return { rotation: values.slice(n, n + 4), angularVelocity: values.slice(n + 4, n + 7),
                    angularAcceleration: values.slice(n + 7, n + 10) };
            });
        },
        // Alias a reachable function. Insertion always refits the sequence.
        insertShared(i, id, duration, weight = 1, continuity = [false, false, false]) {
            index(i, functionIds.length + 1);
            check(Number.isInteger(id) && id > 0 && id <= 0x7fffffff);
            check(Number.isFinite(duration) && duration > 0 && Number.isFinite(weight));
            check(Array.isArray(continuity) && continuity.length === 3);
            let flags = 0;
            for (let j = 0; j < 3; j++) {
                const enabled = continuity[j];
                check(typeof enabled === "boolean");
                if (enabled) flags |= 1 << j;
            }
            check(typeof wasm.sequence_archive_insert === "function");
            check(wasm.sequence_archive_insert(i, id, duration, weight, flags));
            refresh();
        },
        // Removing the first or last segment preserves timing until setup().
        remove(i) {
            index(i, functionIds.length);
            check(typeof wasm.sequence_archive_remove === "function" && wasm.sequence_archive_remove(i));
            refresh();
        },
        setDuration(i, duration) {
            index(i, functionIds.length);
            check(Number.isFinite(duration) && duration > 0 && typeof wasm.sequence_archive_duration === "function");
            check(wasm.sequence_archive_duration(i, duration));
            end = eventTimes().at(-1);
        },
        setRampSlope(id, slope) {
            check(Number.isInteger(id) && id > 0 && id <= 0x7fffffff && Number.isFinite(slope));
            check(wasm.sequence_archive_slope(id, slope));
        },
        setup() {
            check(wasm.sequence_archive_setup());
            if (wasm.sequence_archive_times) end = eventTimes().at(-1);
        },
        sample(x) {
            check(Number.isFinite(x));
            return Array.from(geometryResult(wasm, wasm.sequence_archive_sample(x)));
        },
        weight(x) {
            check(Number.isFinite(x));
            return wasm.sequence_archive_weight(x);
        },
        toJson() {
            const size = wasm.sequence_archive_write();
            check(size > 0);
            return new TextDecoder().decode(new Uint8Array(wasm.memory.buffer, wasm.mesh_text() >>> 0, size));
        },
    };
}

// Analyze [row, column] writes once, then refactor with new scalar values
// in that order. Portable partial-pivot LU, independent of vendor libraries.
// symmetricLower mirrors off-diagonal lower entries. permutation[i] gives
// the new position of variable i for both dimensions. All user vectors,
// pivot rows and null columns are in the original coordinate system.
export async function createDirectSolver(source, {
    size, pattern, maxEntries = 1000000, symmetricLower = false, permutation,
} = {}) {
    check(Number.isInteger(size) && size > 0 && size <= 100000);
    check(Number.isInteger(maxEntries) && maxEntries > 0 && maxEntries <= 1000000);
    check(Array.isArray(pattern) && pattern.length <= 1000000);
    const count = pattern.length;
    check(typeof symmetricLower === "boolean");
    const ordered = permutation !== undefined;
    // Snapshot writes and order before yielding to module compilation.
    const coordinates = new Uint32Array(2 * count + (ordered ? size : 0));
    if (ordered) {
        check((Array.isArray(permutation) || ArrayBuffer.isView(permutation)) && permutation.length === size);
        for (let i = 0; i < size; ++i) coordinates[2 * count + i] = index(permutation[i], size);
    }
    for (let i = 0; i < count; i++) {
        const pair = pattern[i];
        check(pair?.length === 2);
        coordinates[2 * i] = index(pair[0], size);
        coordinates[2 * i + 1] = index(pair[1], size);
    }
    const wasm = await instantiate(source);
    const put = doubleWriter(wasm, coordinates.length);
    for (const value of coordinates) put(value);
    const flags = Number(symmetricLower) + 2 * Number(ordered);
    const status = flags ? wasm.direct_analyze_ordered(size, count, maxEntries, flags)
        : wasm.direct_analyze(size, count, maxEntries);
    check(sparseCount(status) === 1);
    function solveMany(vectors, transpose = false) {
        check(typeof transpose === "boolean" && Array.isArray(vectors));
        check(vectors.length >= 1 && vectors.length <= 64 && size * vectors.length <= 2000000);
        writeSparse(wasm, size, size, [], ...vectors);
        const length = sparseCount(wasm.direct_solve(vectors.length, transpose));
        check(length === (size + 2) * vectors.length);
        const result = geometryResult(wasm, length);
        return Array.from({ length: vectors.length }, (_, i) => {
            const k = (size + 2) * i;
            return { residualInf: result[k], backwardError: result[k + 1], x: result.subarray(k + 2, k + 2 + size) };
        });
    }
    return {
        factor(values, pivotTolerance = 0) {
            check(values?.length === count && Number.isFinite(pivotTolerance) && pivotTolerance >= 0);
            const put = doubleWriter(wasm, count);
            for (let i = 0; i < count; i++) put(values[i]);
            const result = geometryResult(wasm, sparseCount(wasm.direct_factor(count, pivotTolerance)));
            return { storedEntries: result[0], nullPivots: Array.from(result.subarray(1)) };
        },
        factorInfo() {
            const data = geometryResult(wasm, sparseCount(wasm.direct_factor_info()));
            check(data.length === size + 2);
            return { determinantSign: data[0], logAbsDeterminant: data[1], pivotRows: Array.from(data.subarray(2)) };
        },
        solve: (rhs, transpose = false) => solveMany([rhs], transpose)[0],
        solveMany,
        // Reuse the current factors for residual corrections and count
        // only improvements. Tolerance applies to normwise backward error.
        solveRefined(rhs, { transpose = false, maxRefinements = 2, tolerance = 0 } = {}) {
            check(typeof transpose === "boolean" && Number.isFinite(tolerance) && tolerance >= 0);
            check(Number.isInteger(maxRefinements) && maxRefinements >= 0 && maxRefinements <= 100);
            writeSparse(wasm, size, size, [], rhs);
            const count = sparseCount(wasm.direct_refine(transpose, maxRefinements, tolerance));
            check(count === size + 3);
            const data = geometryResult(wasm, count);
            return { refinements: data[0], residualInf: data[1], backwardError: data[2], x: data.subarray(3) };
        },
        errors(x, rhs, transpose = false) {
            check(typeof transpose === "boolean");
            writeSparse(wasm, size, size, [], x, rhs);
            const length = sparseCount(wasm.direct_errors(transpose));
            check(length === 2);
            const [residualInf, backwardError] = geometryResult(wasm, length);
            return { residualInf, backwardError };
        },
    };
}

function synAgent(pair) {
    check((Array.isArray(pair) || ArrayBuffer.isView(pair)) && pair.length === 2);
    const ids = Array.from(pair);
    check(ids.every(i => Number.isInteger(i) && i >= 0 && i <= 0x7fffffff));
    return ids;
}

function synFrame(data, i, motion) {
    const pose = { position: data.slice(i, i + 3), orientation: data.slice(i + 3, i + 7) };
    if (!motion) return pose;
    return {
        ...pose, velocity: data.slice(i + 7, i + 10), rotationDt: data.slice(i + 10, i + 14),
        acceleration: data.slice(i + 14, i + 17), rotationDt2: data.slice(i + 17, i + 21),
        angularVelocity: data.slice(i + 21, i + 24), angularAcceleration: data.slice(i + 24, i + 27),
    };
}

function synWriteFrames(data, state) {
    for (const f of [state.chassis, ...state.wheels]) {
        check(f?.orientation?.length === 4 && Array.from(f.orientation).every(Number.isFinite));
        data.push(...vector(f.position), ...Array.from(f.orientation), ...vector(f.velocity),
            ...vector(f.angularVelocity), ...vector(f.acceleration), ...vector(f.angularAcceleration));
    }
}

// One in-process SynChrono-style channel per remote vehicle. Input frames
// match system.movingFrame(). The receiver holds snapshots between heartbeats.
export async function createWheeledChannel(source, { key, wheelCount, heartbeat = .01 }) {
    const owner = synAgent(key);
    check(Number.isInteger(wheelCount) && wheelCount >= 1 && wheelCount <= 256 && Number.isFinite(heartbeat));
    const wasm = await instantiate(source);
    check(wasm.syn_wheeled_init?.(...owner, wheelCount, heartbeat));

    function read(size, motion) {
        if (size === 0) return null;
        const data = Array.from(geometryResult(wasm, size));
        const frame = index => synFrame(data, motion ? 1 + index * 27 : index * 7, motion);
        const poses = { chassis: frame(0), wheels: Array.from({ length: wheelCount }, (_, i) => frame(i + 1)) };
        return motion ? { source: owner.slice(), time: data[0], ...poses } : poses;
    }
    return {
        synchronize(state) {
            const ids = synAgent(state?.source);
            check(Number.isFinite(state.time) && Array.isArray(state.wheels) && state.wheels.length === wheelCount);
            const data = [];
            synWriteFrames(data, state);
            writeVectors(wasm, wasm.mesh_values, data);
            const status = wasm.syn_wheeled_update(...ids, state.time);
            check(status >= 0);
            return status === 1;
        },
        nextSync() {
            const t = wasm.syn_wheeled_next();
            return Number.isFinite(t) ? t : null;
        },
        latest: () => read(wasm.syn_wheeled_latest(), true),
        poseAt(time) {
            check(Number.isFinite(time));
            return read(wasm.syn_wheeled_pose(time), false);
        },
        disconnect: () => wasm.syn_wheeled_disconnect(),
        reset: () => wasm.syn_wheeled_reset(),
    };
}

// Size-prefixed SynFlatBuffers state and quit broadcasts. Each exchange
// takes a complete packet list in rank order, including the local packet.
export async function createWheeledReceiver(source, { rank, ranks } = {}) {
    check(Number.isInteger(ranks) && ranks >= 1 && ranks <= 256);
    check(Number.isInteger(rank) && rank >= 0 && rank < ranks);
    const wasm = await instantiate(source);
    check(wasm.syn_receiver_init(rank, ranks));

    function unpack(data, at) {
        const [node, agent, time, count] = data.slice(at, at + 4);
        if (node === -1) return { quit: true };
        const chassis = synFrame(data, at + 4, true);
        const wheels = Array.from({ length: count }, (_, i) => synFrame(data, at + 4 + 27 * (i + 1), true));
        return { source: [node, agent], time, chassis, wheels };
    }

    function receive(packets, exchange) {
        check(Array.isArray(packets) && packets.length === (exchange ? ranks : 1));
        let bytes = 0;
        for (const p of packets) {
            check(p instanceof Uint8Array && p.length >= 8 && p.length <= 2 * 1024 * 1024);
            check(new DataView(p.buffer, p.byteOffset, 4).getUint32(0, true) === p.length - 4);
            bytes += p.length;
        }
        check(bytes <= 16 * 1024 * 1024);
        let offset = wasm.input_buffer(bytes) >>> 0;
        check(offset !== 0);
        for (const p of packets) {
            new Uint8Array(wasm.memory.buffer, offset, p.length).set(p);
            offset += p.length;
        }
        const data = Array.from(geometryResult(wasm, wasm.syn_receive(exchange)));
        const result = [];
        let at = 1;
        for (let i = 0; i < data[0]; ++i) {
            const state = unpack(data, at);
            result.push(state);
            at += 4 + (state.quit ? 0 : 27 * (1 + state.wheels.length));
        }
        return result;
    }

    return {
        encode(messages) {
            check(Array.isArray(messages) && messages.length <= 512);
            let frames = 0;
            const data = [];
            for (const state of messages) {
                if (state?.quit === true) {
                    check(Object.keys(state).length === 1);
                    data.push(-1, -1, 0, 0);
                    continue;
                }
                check(state?.quit === undefined && Number.isFinite(state?.time) &&
                    Array.isArray(state.wheels) && state.wheels.length >= 1 && state.wheels.length <= 256);
                frames += 1 + state.wheels.length;
                check(frames <= 4096);
                data.push(...synAgent(state.source), state.time, state.wheels.length);
                synWriteFrames(data, state);
            }
            writeVectors(wasm, wasm.mesh_values, data);
            const count = wasm.syn_encode();
            check(count > 0);
            return new Uint8Array(wasm.memory.buffer, wasm.syn_bytes() >>> 0, count).slice();
        },
        decode: packet => receive([packet], false),
        exchange: packets => receive(packets, true),
        latest(key) {
            const count = wasm.syn_replica(...synAgent(key));
            if (!count) return null;
            return unpack(Array.from(geometryResult(wasm, count)), 0);
        },
        connected: () => Boolean(wasm.syn_receiver_control(0)),
        disconnect() { check(wasm.syn_receiver_control(1)); },
        reset() { check(wasm.syn_receiver_control(2)); },
    };
}

// Isolated in-process imposed-slip rig. Sample once, then advance the prescribed
// +X spindle motion by dt seconds. Loads on the road are at the contact point.
export async function createSlipRig(source, tireJSON, options) {
    const {wasm, terrain, read, state, sample} = await wheelRig(source, tireJSON, options);
    return {
        terrain,
        state() { return state(read(wasm.slip_rig_state(), 6)); },
        synchronize() { return sample(wasm.slip_rig_sync()); },
        advance(dt) {
            check(Number.isFinite(dt));
            return state(read(wasm.slip_rig_advance(dt), 6));
        },
    };
}

// Freely heaving spindle with separate chassis, tire and terrain clocks.
// Each participant advances to the deadline before the next synchronize.
export async function createCarrierRig(source, tireJSON, options = {}) {
    const {supportedMass, spindleInertia, gravityZ = -9.81} = options;
    check([supportedMass, spindleInertia, gravityZ].every(Number.isFinite));
    const {wasm, terrain, read, state, sample} = await wheelRig(source, tireJSON, options);
    check(wasm.carrier_init(supportedMass, spindleInertia, gravityZ));
    function result(count) {
        const d = read(count, 18);
        return {
            spindle: state(d), speed: d[6], verticalSpeed: d[7], omega: d[8],
            drawbarPull: d[9], motorTorque: d[10], tireTime: d[11], terrainTime: d[12],
            tireWork: d[13], terrainImpulse: d.slice(14, 17), deadline: d[17] || null,
        };
    }
    return {
        terrain,
        state() { return result(wasm.carrier_state()); },
        synchronize(interval) {
            check(Number.isFinite(interval));
            return sample(wasm.carrier_sync(interval));
        },
        advance(participant, dt) {
            const node = ["chassis", "tire", "terrain"].indexOf(participant);
            check(node >= 0 && Number.isFinite(dt));
            return result(wasm.carrier_advance(node, dt));
        },
    };
}

async function wheelRig(source, tireJSON,
    {center, actuation, baseSpeed, slip, delay = 0.2, ramp = 0.5} = {}) {
    const mode = ["linear", "angular"].indexOf(actuation);
    check(mode >= 0 && [baseSpeed, slip, delay, ramp].every(Number.isFinite));
    const wasm = await instantiate(source);
    const {resetWheelTerrain, addWheelPlane, addWheelPatch, addWheelHeightfield, addWheelObstacle, wheelTerrain}
        = rigidApi(wasm, [0, 0, 0]);
    writeText(wasm, tireJSON);
    check(wasm.slip_rig_init(...vector(center), mode, baseSpeed, slip, delay, ramp));
    function read(count, expected) {
        check(count === expected);
        return Array.from(geometryResult(wasm, count));
    }
    function state(d) {
        return {time: d[0], center: d.slice(1, 4), angle: d[4], work: d[5]};
    }
    function sample(count) {
        const d = read(count, 34);
        return {
            state: state(d), speed: d[6], omega: d[7], slip: d[8],
            contact: d[9] === 0 ? null : {depth: d[9], friction: d[10], point: d.slice(11, 14),
                normal: d.slice(14, 17), forward: d.slice(17, 20)},
            force: d.slice(20, 23), moment: d.slice(23, 26),
            terrainForce: d.slice(26, 29), terrainMoment: d.slice(29, 32),
            power: d[32], patchPower: d[33],
        };
    }
    const terrain = {resetWheelTerrain, addWheelPlane, addWheelPatch, addWheelHeightfield, addWheelObstacle, wheelTerrain};
    return {wasm, terrain, read, state, sample};
}

// Impulses, bias and diagonal use the multicore layout. Pack all normals
// first, then U/V pairs for sliding, then spin/roll-U/roll-V triples for spinning.
export async function createContactProjector(source, {
    mode = "sliding", contacts, dt, alpha = 0, recoverySpeed = 10000,
} = {}) {
    const modes = ["normal", "sliding", "spinning"];
    const code = modes.indexOf(mode);
    check(code >= 0 && Number.isFinite(dt) && dt > 0 && Number.isFinite(alpha) && alpha >= 0);
    check(Number.isFinite(recoverySpeed) && Array.isArray(contacts) && contacts.length <= 65536);
    const data = new Float64Array(9 * contacts.length);
    const size = contacts.length * [1, 3, 6][code];
    for (let i = 0; i < contacts.length; i++) {
        const c = contacts[i];
        check(Object.prototype.toString.call(c) === "[object Object]");
        const { depth = 0, cohesion = 0, friction = 0, compliance = [0, 0, 0, 0], ...unknown } = c;
        check(!Object.keys(unknown).length && Number.isFinite(depth) && Number.isFinite(cohesion));
        const mu = typeof friction === "number" ? [friction, 0, 0] : friction;
        check(mu?.length === 3 && compliance?.length === 4);
        const row = [depth, cohesion, mu[0], mu[1], mu[2],
            compliance[0], compliance[1], compliance[2], compliance[3]];
        check(row.every(Number.isFinite));
        data.set(row, 9 * i);
    }
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, data);
    check(wasm.multicore_contacts(code, dt, alpha, recoverySpeed));
    const terms = size ? geometryResult(wasm, 2 * size) : new Float64Array();
    return {
        bias: terms.subarray(0, size),
        diagonal: terms.subarray(size),
        project(gamma, stage = mode) {
            const pass = modes.indexOf(stage);
            check(pass >= 0 && pass <= code && gamma?.length === size);
            writeVectors(wasm, wasm.mesh_values, gamma);
            check(wasm.multicore_project(pass));
            return size ? geometryResult(wasm, size) : new Float64Array();
        },
    };
}

// Both importers stage a complete standalone world before replacing WORLD.
// The side buffer retains original names, including numeric IDs with leading zeros.
async function importWorld(source, text, parse, limit, bodySize, jointSize) {
    check(typeof text === "string" && text.length <= limit);
    const wasm = await geometryInput(source, text);
    check(typeof wasm[parse] === "function");
    const values = geometryResult(wasm, wasm[parse]());
    const [n, m, length] = values;
    check(values.length === 6 + bodySize * n + jointSize * m);
    const [name, ...ids] = new TextDecoder().decode(
        new Uint8Array(wasm.memory.buffer, wasm.mesh_text() >>> 0, length)).split("\n");
    check(ids.length >= n + m);
    let offset = 3;
    const read = () => values[offset++];
    const vector = () => [read(), read(), read()];
    const frame = () => ({ position: vector(), rotation: [read(), read(), read(), read()] });
    const gravity = vector();
    const world = rigidApi(wasm, gravity, { standalone: true, importedBodies: n });
    return { name, gravity, world, n, m, ids, read, vector, frame };
}

// ADAMS/View rigid SI deck. IDs are strings, first and second index parts
// (and world bodies). Pose records use XYZ position and WXYZ rotation.
export async function parseAdams(source, text) {
    const { name, gravity, world, n, m, ids, read, vector, frame } =
        await importWorld(source, text, "parse_adams", 4 * 1024 * 1024, 12, 23);
    check(ids.length === n + m);
    const parts = Array.from({ length: n }, (_, i) => ({
        id: ids[i], fixed: !!read(), mass: read(), inertia: vector(), com: frame(),
    }));
    const kinds = ["revolute", "prismatic", "cylindrical", "spherical", "universal"];
    const joints = Array.from({ length: m }, (_, i) => ({
        id: ids[n + i], kind: kinds[read()], first: read(), second: read(),
        firstFrame: frame(), secondFrame: frame(), firstAxis: vector(), secondAxis: vector(),
    }));
    return { name, gravity, parts, joints, world };
}

// OpenSim 30000 rigid tree. Reference and joint frames are initial world
// poses. massCenter is expressed in the body's reference frame.
export async function parseOpenSim(source, text) {
    const { name, gravity, world, n, m, ids, read, vector, frame } =
        await importWorld(source, text, "parse_opensim", 8 * 1024 * 1024, 14, 10);
    const bodies = Array.from({ length: n }, (_, i) => {
        const mass = read();
        return { name: ids[i], fixed: mass === 0, mass, massCenter: vector(), inertia: vector(), reference: frame() };
    });
    const kinds = ["PinJoint", "BallJoint", "UniversalJoint", "WeldJoint"];
    const joints = Array.from({ length: m }, (_, i) => ({
        name: ids[n + i], kind: kinds[read()], parent: read(), child: read(), frame: frame(),
    }));
    return { name, gravity, bodies, joints, ignoredCoordinateActuators: ids.slice(n + m), world };
}

// Marker playback of absolute body poses, one array per fixed time step.
// Uses the initial demo_IRR_paths camera unless overridden. Starts paused.
export async function createPathView(source, { frames, dt, camera }) {
    const bodies = frames?.[0]?.length;
    check(Array.isArray(frames) && Array.isArray(frames[0]) && bodies > 0 &&
        frames.length * bodies <= 262144 && Number.isFinite(dt) && dt > 0);
    const values = new Float64Array(frames.length * bodies * 7);
    let offset = 0;
    for (const row of frames) {
        check(Array.isArray(row) && row.length === bodies);
        for (const pose of row) {
            const q = pose?.orientation ?? pose?.rotation;
            check(q?.length === 4 && Array.from(q).every(Number.isFinite));
            values.set(vector(pose.position), offset);
            values.set(Array.from(q), offset + 3);
            offset += 7;
        }
    }
    let wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, values);
    check(wasm.path_view_init?.(bodies, dt));
    let viewport = [800, 600], binding;
    function setCamera({
        eye = [0, 4, -6], target = [0, 0, 0], up = [0, 1, 0], width = 800, height = 600,
        fovY = Math.fround(Math.fround(Math.PI) / 2.5), near = Math.fround(.1), far = 3000,
    } = {}) {
        check(wasm && [width, height].every(n => Number.isInteger(n) && n > 0 && n <= 0xffffffff));
        check([fovY, near, far].every(Number.isFinite));
        writeVectors(wasm, wasm.mesh_values, [...vector(eye), ...vector(target), ...vector(up), fovY, near, far]);
        if (binding) check(width <= 8192 && height <= 8192 && width * height <= 4194304);
        check(wasm.path_view_camera(width, height));
        viewport = [width, height];
        binding?.draw();
    }
    if (camera !== undefined) setCamera(camera);
    function control(op) {
        check(wasm);
        const [index, time, paused] = geometryResult(wasm, wasm.path_view_control(op));
        if (op) binding?.draw();
        return { index, time, paused: !!paused };
    }
    function markerValues(markers, background) {
        check(wasm && Array.isArray(markers) && markers.length <= 16384);
        const bytes = rgb => vector(rgb).map(x => index(x, 256));
        const data = new Float64Array(3 + 7 * markers.length);
        data.set(bytes(background));
        for (const [i, marker] of markers.entries()) {
            check(marker && typeof marker === "object");
            const { body, local = [0, 0, 0], color } = marker;
            data.set([index(body, bodies), ...vector(local), ...bytes(color)], 3 + i * 7);
        }
        return data;
    }
    function render(values) {
        check(wasm?.path_view_render && wasm.path_view_pixels);
        writeVectors(wasm, wasm.mesh_values, values);
        const n = wasm.path_view_render();
        const [width, height] = viewport;
        check(n > 0 && n === 4 * width * height);
        const rgba = new Uint8ClampedArray(wasm.memory.buffer, wasm.path_view_pixels() >>> 0, n);
        return { width, height, rgba };
    }
    function dispose() {
        binding?.detach();
        wasm?.path_view_dispose();
        wasm = null;
    }
    const codes = ["Space", "KeyN", "KeyR", "Escape"];
    function key(code, pressed) {
        check(wasm?.path_view_key && codes.includes(code) && typeof pressed === "boolean");
        const open = wasm.path_view_key(codes.indexOf(code) + 1, pressed);
        check(open >= 0);
        if (!open) dispose();
        else if (!pressed) binding?.draw();
        return !!open;
    }
    // The caller chooses tick timing. Attach keyboard handlers only to the
    // supplied canvas and release them on detach, Escape release or dispose.
    function bindCanvas(canvas, markers, background = [0, 0, 0]) {
        check(!binding && wasm?.path_view_key && typeof canvas?.getContext === "function");
        const values = markerValues(markers, background);
        const context = canvas.getContext("2d");
        check(context && typeof canvas.addEventListener === "function" &&
            typeof canvas.removeEventListener === "function" && typeof canvas.hasAttribute === "function");
        function draw() {
            const { width, height, rgba } = render(values);
            if (canvas.width !== width) canvas.width = width;
            if (canvas.height !== height) canvas.height = height;
            const frame = context.createImageData(width, height);
            frame.data.set(rgba);
            context.putImageData(frame, 0, 0);
        }
        function handle(event) {
            if (!codes.includes(event.code)) return;
            event.preventDefault();
            key(event.code, event.type === "keydown");
        }
        const addFocus = !canvas.hasAttribute("tabindex");
        function detach() {
            if (binding?.detach !== detach) return;
            canvas.removeEventListener("keydown", handle);
            canvas.removeEventListener("keyup", handle);
            if (addFocus) canvas.removeAttribute("tabindex");
            binding = undefined;
        }
        draw();
        if (addFocus) canvas.tabIndex = 0;
        canvas.addEventListener("keydown", handle);
        canvas.addEventListener("keyup", handle);
        binding = { draw, detach };
        return detach;
    }
    function projection(data) {
        const [x, y, depth, visible] = data;
        return data.length ? { pixel: [x, y], depth, visible: !!visible } : null;
    }
    return {
        state: () => control(0), play: () => control(1), pause: () => control(2),
        tick: () => control(3), singleStep: () => control(4), reset: () => control(5),
        setCamera,
        project(point) {
            check(wasm);
            const count = wasm.path_view_project(...vector(point));
            return count ? projection(geometryResult(wasm, count)) : null;
        },
        track(body, local = [0, 0, 0]) {
            check(wasm && Number.isInteger(body) && body >= 0 && body < bodies);
            const data = Array.from(geometryResult(wasm, wasm.path_view_track(body, ...vector(local))));
            return {
                position: data.slice(0, 3), orientation: data.slice(3, 7),
                point: data.slice(7, 10), projection: projection(data.slice(10)),
            };
        },
        renderMarkers(markers, background = [0, 0, 0]) {
            const { width, height, rgba } = render(markerValues(markers, background));
            return { width, height, rgba: rgba.slice() };
        },
        key, bindCanvas, dispose,
    };
}

// Single-heading hydrodynamics with velocity-history radiation damping.
// The optional model holds dimensional heave coefficients. Excitation rows
// are [omega, magnitude, phase], radiation rows are [time lag, kernel value].
export async function createHeave(source, options = {}) {
    const defaults = {
        mass: 261800, gravity: -9.81, position: -2, velocity: 0, damping: 1e5,
        amplitude: 2.5, period: 5, phase: 0, rampDuration: 0,
    };
    check(options && typeof options === "object" && !Array.isArray(options));
    check(Object.keys(options).every(key => key === "model" || Object.hasOwn(defaults, key)));
    const { model, ...config } = options;
    const wasm = await instantiate(source);
    const values = Object.values({ ...defaults, ...config });
    if (model === undefined) {
        writeVectors(wasm, wasm.mesh_values, values);
        check(wasm.heave_init(0, 0));
    } else {
        const keys = ["referenceZ", "buoyancy", "stiffness", "addedMass", "excitation", "radiation"];
        check(model && typeof model === "object" && Object.keys(model).every(key => keys.includes(key)));
        const { referenceZ, buoyancy, stiffness, addedMass, excitation, radiation } = model;
        check(Array.isArray(excitation) && excitation.every(row => Array.isArray(row) && row.length === 3));
        check(Array.isArray(radiation) && radiation.every(row => Array.isArray(row) && row.length === 2));
        writeVectors(wasm, wasm.mesh_values, values, [referenceZ, buoyancy, stiffness, addedMass],
            excitation.flat(), radiation.flat());
        check(wasm.heave_init(excitation.length, radiation.length));
    }
    const state = ([time, position, velocity]) => ({ time, position, velocity });
    function query(action, argument = 0) {
        check(Number.isFinite(argument));
        return geometryResult(wasm, wasm.heave_query(action, argument));
    }
    return {
        state: () => state(query(0)),
        reset: () => state(query(1)),
        regularResponse(dt = 0.015) {
            const [mean, amplitude, lag] = query(4, dt);
            return { mean, amplitude, lag };
        },
        excitationTransfer: omega => {
            check(Number.isFinite(omega));
            return Array.from(query(3, omega));
        },
        step(dt = 0.015) {
            const data = query(2, dt);
            const [elevation, hydrostatic, radiation, excitation, damping, acceleration] = data.subarray(6);
            return { start: state(data), end: state(data.subarray(3)), elevation,
                hydrostatic, radiation, excitation, damping, acceleration };
        },
    };
}

// FMI 2.0 co-simulation subset for the fixed HMMWV driveline. These are the
// same value references as the optional packaged FMU. No FMU loader is needed.
export async function createFmiDrive(source) {
    const wasm = await instantiate(source);
    const variables = Object.freeze(["step_size", "driveshaft_torque", "wheel_FL.moment.y",
        "wheel_FR.moment.y", "wheel_RL.moment.y", "wheel_RR.moment.y", "driveshaft_speed",
        "wheel_FL.ang_vel.y", "wheel_FR.ang_vel.y", "wheel_RL.ang_vel.y", "wheel_RR.ang_vel.y"]);
    return fmiComponent(wasm, variables);
}

// Free chassis with HMMWV shaft ratios and spinning spindles. The steering
// signal commands normalized kingpin torque. Wheel loads use world axes.
export async function createFmiVehicle(source) {
    const wasm = await instantiate(source);
    check(typeof wasm.fmi_vehicle_instantiate === "function");
    wasm.fmi_vehicle_instantiate();
    const wheels = ["wheel_FL", "wheel_FR", "wheel_RL", "wheel_RR"];
    const names = ["step_size", "driveshaft_torque", "steering"];
    function add(part, signals) {
        for (const signal of signals) {
            const suffixes = signal.startsWith("rot") ? ["e0", "e1", "e2", "e3"] : ["x", "y", "z"];
            for (const axis of suffixes) names.push(`${part}.${signal}.${axis}`);
        }
    }
    for (const wheel of wheels) add(wheel, ["point", "force", "moment"]);
    names.push("driveshaft_speed");
    add("ref_frame", ["pos", "rot", "pos_dt", "rot_dt"]);
    for (const wheel of wheels) add(wheel, ["pos", "rot", "lin_vel", "ang_vel"]);
    return fmiComponent(wasm, Object.freeze(names));
}

function fmiComponent(wasm, variables) {
    function reference(name) {
        const id = variables.indexOf(name);
        check(id >= 0);
        return id;
    }
    return {
        variables,
        setupExperiment(start = 0, stop) {
            check(Number.isFinite(start) && (stop === undefined || Number.isFinite(stop)));
            check(wasm.fmi_drive_setup(start, stop ?? 0, stop !== undefined));
        },
        enterInitializationMode() { check(wasm.fmi_drive_enter()); },
        exitInitializationMode() { check(wasm.fmi_drive_exit()); },
        setReal(name, value) {
            check(Number.isFinite(value) && wasm.fmi_drive_set(reference(name), value));
        },
        getReal(name) {
            const value = wasm.fmi_drive_get(reference(name));
            check(Number.isFinite(value));
            return value;
        },
        doStep(current, interval) {
            check(Number.isFinite(current) && Number.isFinite(interval) && wasm.fmi_drive_step(current, interval));
        },
        time() { return wasm.fmi_drive_time(); },
        terminate() { check(wasm.fmi_drive_terminate()); },
        reset() { wasm.fmi_drive_reset(); },
    };
}

// Read a bounded ASCII STEP mapped assembly. Paths are product names joined
// with a slash. Each occurrence has a parent index (null at a root), world
// XYZ and WXYZ placement, volume in m³ and world volume centroid in metres.
// Optional uniform density in kg/m³ adds centroidal tensors and principal
// moments. Matrices are row-major with principal directions in columns.
export async function parseStep(source, text, { density } = {}) {
    check(typeof text === "string" && text.length <= 2097152 && !/[^\x00-\x7f]/.test(text));
    const wasm = await geometryInput(source, text);
    if (density !== undefined) {
        check(Number.isFinite(density) && density > 0 && typeof wasm.parse_step_density === "function");
    }
    const count = density === undefined ? wasm.parse_step() : wasm.parse_step_density(density);
    if (!count) throw new RangeError("Malformed or unsupported STEP assembly");
    const data = geometryResult(wasm, count);
    let cursor = 1;
    const read = n => Array.from(data.subarray(cursor, cursor += n));
    const shapes = Array.from({ length: data[0] }, () => {
        const parent = data[cursor++];
        const position = read(3), rotation = read(4);
        const volume = data[cursor++], center = read(3);
        const path = String.fromCharCode(...read(data[cursor++]));
        const shape = { path, parent: parent < 0 ? null : parent, position, rotation, volume, center };
        if (density !== undefined) {
            const matrix = () => [read(3), read(3), read(3)];
            Object.assign(shape, { mass: data[cursor++], inertia: matrix(),
                principalMoments: read(3), principalAxes: matrix(), localCenter: read(3), localInertia: matrix() });
        }
        return shape;
    });
    check(cursor === count);
    return shapes;
}

// Select a solid-bearing leaf by parseStep index. Positions are in local
// metres so its frame can be used directly as the collision shape pose.
export async function tessellateStep(source, text, index, segments = 64) {
    check(typeof text === "string" && text.length <= 2097152 && !/[^\x00-\x7f]/.test(text));
    check(Number.isInteger(index) && index >= 0 && index < 4096);
    check(Number.isInteger(segments) && segments >= 8 && segments <= 256);
    const wasm = await geometryInput(source, text);
    check(typeof wasm.tessellate_step === "function");
    return surfaceData(geometryResult(wasm, wasm.tessellate_step(index, segments)));
}

const admmPolicies = ["none", "balanced-unscaled", "balanced-fast", "balanced-range"];

function isArchiveRecord(value) {
    return Object.prototype.toString.call(value) === "[object Object]";
}

const distanceModes = ["rod", "max", "min"];
const distanceId = id => Number.isInteger(id) && id > 0 && id <= 0x7fffffff;
const distanceText = text => typeof text === "string" && text.length <= 4 * 1024 * 1024 && !/[\uD800-\uDFFF]/u.test(text);

// Standalone by-value or shared ChLinkDistance with two external ChBody IDs.
export async function readDistanceArchive(source, text) {
    check(distanceText(text));
    const wasm = await geometryInput(source, text);
    const size = wasm.distance_archive_read();
    check(size === 17);
    const v = Array.from(geometryResult(wasm, size));
    return {
        objectId: v[0] || null, bodyIds: v.slice(1, 3), name: matrixText(wasm, v[16]), tag: v[3], time: v[4],
        disabled: !!v[5], valid: !!v[6], broken: !!v[7], local: [v.slice(8, 11), v.slice(11, 14)],
        length: v[14], mode: distanceModes[v[15]],
    };
}

export async function writeDistanceArchive(source, archive) {
    check(isArchiveRecord(archive));
    const { objectId, bodyIds, name, tag, time, disabled, valid, broken, local, length, mode, ...extra } = archive;
    check(!Object.keys(extra).length && (objectId === null || distanceId(objectId))
        && bodyIds?.length === 2 && distanceId(bodyIds[0]) && distanceId(bodyIds[1])
        && distanceText(name) && local?.length === 2 && distanceModes.includes(mode)
        && [disabled, valid, broken].every(b => typeof b === "boolean"));
    const wasm = await instantiate(source);
    writeBytes(wasm, new TextEncoder().encode(name));
    writeVectors(wasm, wasm.mesh_values, [objectId ?? 0, bodyIds[0], bodyIds[1], tag, time, +disabled, +valid, +broken,
        ...vector(local[0]), ...vector(local[1]), length, distanceModes.indexOf(mode)]);
    const n = wasm.distance_archive_write();
    check(n > 0);
    return matrixText(wasm, n);
}

async function readSettingsArchive(source, text, reader, width) {
    check(typeof text === "string" && text.length <= 4 * 1024 * 1024 && !/[\uD800-\uDFFF]/u.test(text));
    const wasm = await geometryInput(source, text);
    const count = wasm[reader]();
    check(count === width);
    return geometryResult(wasm, count);
}

async function writeSettingsArchive(source, values, writer) {
    const wasm = await instantiate(source);
    values.forEach(doubleWriter(wasm, values.length));
    const size = wasm[writer]();
    check(size > 0);
    return new TextDecoder().decode(new Uint8Array(wasm.memory.buffer, wasm.mesh_text() >>> 0, size));
}

const explicitMethods = ["EULER_EXPLICIT_I", "EULER_EXPLICIT_II", "EULER_SEMI_IMPLICIT",
    "RUNGE_KUTTA", "HEUN", "LEAPFROG"];

function explicitPenalty(input) {
    if (input === null) return null;
    check(isArchiveRecord(input));
    const { stiffness = 1000, damping = 0, ...extra } = input;
    check(!Object.keys(extra).length && [stiffness, damping].every(v => Number.isFinite(v) && v >= 0));
    return { stiffness, damping };
}

export async function readExplicitArchive(source, text) {
    const [id, method, pid, stiffness, damping] =
        await readSettingsArchive(source, text, "explicit_archive_read", 5);
    return {
        objectId: id || null, timestepperType: explicitMethods[method], penaltyId: pid || null,
        options: { penalty: pid ? { stiffness, damping } : null },
    };
}

export async function writeExplicitArchive(source, settings) {
    check(isArchiveRecord(settings));
    const { objectId, timestepperType, penaltyId, options, ...extra } = settings;
    const method = explicitMethods.indexOf(timestepperType);
    check(method >= 0 && isArchiveRecord(options) && !Object.keys(extra).length);
    check([objectId, penaltyId].every(v => v === null || (Number.isInteger(v) && v > 0)));
    const { penalty: input, ...unknown } = options;
    check(!Object.keys(unknown).length && (penaltyId === null) === (input === null));
    const penalty = explicitPenalty(input);
    return writeSettingsArchive(source, [objectId ?? 0, method, penaltyId ?? 0,
        penalty?.stiffness ?? 0, penalty?.damping ?? 0], "explicit_archive_write");
}

// Only the wrapper's own penalty coefficients are archived. Its inner
// integrator, stabilization and speed limit are configured at run time.
export async function readProjectedExplicitArchive(source, text) {
    const [pid, stiffness, damping] =
        await readSettingsArchive(source, text, "projected_explicit_archive_read", 3);
    return { timestepperType: "CUSTOM", penaltyId: pid || null,
        options: { penalty: pid ? { stiffness, damping } : null } };
}

export async function writeProjectedExplicitArchive(source, settings) {
    check(isArchiveRecord(settings));
    const { timestepperType, penaltyId, options, ...extra } = settings;
    check(timestepperType === "CUSTOM" && isArchiveRecord(options) && !Object.keys(extra).length);
    check(penaltyId === null || (Number.isInteger(penaltyId) && penaltyId > 0));
    const { penalty: input, ...unknown } = options;
    check(!Object.keys(unknown).length && (penaltyId === null) === (input === null));
    const p = explicitPenalty(input);
    return writeSettingsArchive(source, [penaltyId ?? 0, p?.stiffness ?? 0, p?.damping ?? 0],
        "projected_explicit_archive_write");
}

// Additive second-order state with 1 to 128 coordinates. Pass a synchronous
// acceleration(time, position, velocity, penalty) to step. Each callback
// sees a copy of its stage state. It may update penalty.error, which is
// carried forward only when all stages succeed. Leapfrog needs the current
// acceleration at initialization.
export async function createExplicitStepper(source, {
    timestepperType = "EULER_EXPLICIT_II", time = 0, position, velocity, acceleration, penalty: initial = null,
    ...extra
} = {}) {
    const method = explicitMethods.indexOf(timestepperType);
    check(method >= 0 && Number.isFinite(time) && !Object.keys(extra).length);
    const n = position?.length;
    check(Number.isInteger(n) && n >= 1 && n <= 128);
    function vector(values) {
        check((Array.isArray(values) || ArrayBuffer.isView(values)) && values.length === n);
        const result = Array.from(values);
        check(result.every(Number.isFinite));
        return result;
    }
    let x = vector(position), v = vector(velocity);
    let a = acceleration === undefined ? Array(n).fill(0) : vector(acceleration);
    let penalty = explicitPenalty(initial), error = 0, busy = false;
    const wasm = await instantiate(source);
    const state = () => ({ time, position: Float64Array.from(x), velocity: Float64Array.from(v),
        acceleration: Float64Array.from(a) });
    return {
        timestepperType, state,
        get penalty() { return penalty && { ...penalty }; },
        get lumpingError() { return error; },
        resetLumpingError() { check(!busy); error = 0; },
        setConstraintsAsPenalty(input = {}) {
            check(!busy);
            penalty = explicitPenalty(input);
            error = 0;
        },
        step(dt, evaluate) {
            check(!busy && Number.isFinite(dt) && dt > 0 && typeof evaluate === "function");
            busy = true;
            try {
                const data = [penalty?.stiffness ?? -1, penalty?.damping ?? 0, error, ...x, ...v, ...a];
                for (let samples = 0; samples <= 4; samples++) {
                    data.forEach(doubleWriter(wasm, data.length));
                    const result = geometryResult(wasm, wasm.explicit_stage(method, n, time, dt, samples));
                    const [done, t, stageError] = result;
                    check(result.length === 3 + (done ? 3 : 2) * n);
                    const q = result.slice(3, 3 + n), speed = result.slice(3 + n, 3 + 2 * n);
                    if (done) {
                        time = t;
                        x = q;
                        v = speed;
                        a = result.slice(3 + 2 * n);
                        error = stageError;
                        return state();
                    }
                    const p = penalty && { ...penalty, error: stageError };
                    const force = vector(evaluate(t, q, speed, p));
                    check(p === null || (p.stiffness === penalty.stiffness && p.damping === penalty.damping
                        && Number.isFinite(p.error)));
                    data.push(p?.error ?? 0, ...force);
                }
                throw new RangeError("Too many explicit stages");
            } finally {
                busy = false;
            }
        },
    };
}

// Clamp integration weights using ChTimestepperNewmark::SetGammaBeta.
export async function newmarkParameters(source, gamma = 0.6, beta = 0.3) {
    check(Number.isFinite(gamma) && Number.isFinite(beta));
    const wasm = await instantiate(source);
    const count = wasm.newmark_parameters(gamma, beta);
    check(count === 2);
    [gamma, beta] = geometryResult(wasm, count);
    return { gamma, beta };
}

// Pass options directly to a slider's stepNewmark. The Jacobian strategy
// and acceptance of terminated solves are excluded from Chrono archives.
export async function readNewmarkArchive(source, text) {
    const [id, gamma, beta, maxIterations, relativeTolerance, stateTolerance, multiplierTolerance] =
        await readSettingsArchive(source, text, "newmark_archive_read", 7);
    return {
        timestepperType: "NEWMARK", objectId: id || null,
        options: { gamma, beta, maxIterations, relativeTolerance, stateTolerance, multiplierTolerance },
    };
}

export async function writeNewmarkArchive(source, settings) {
    check(isArchiveRecord(settings));
    const { timestepperType, objectId, options, ...extra } = settings;
    check(timestepperType === "NEWMARK" && isArchiveRecord(options) && !Object.keys(extra).length);
    check(objectId === null || (Number.isInteger(objectId) && objectId > 0));
    const { gamma, beta, maxIterations, relativeTolerance, stateTolerance, multiplierTolerance, ...unknown } = options;
    check(!Object.keys(unknown).length);
    return writeSettingsArchive(source, [objectId ?? 0, gamma, beta, maxIterations,
        relativeTolerance, stateTolerance, multiplierTolerance], "newmark_archive_write");
}

const implicitMethods = ["EULER_IMPLICIT", "EULER_IMPLICIT_LINEARIZED", "EULER_IMPLICIT_PROJECTED",
    "TRAPEZOIDAL", "TRAPEZOIDAL_LINEARIZED"];

// Use stepImplicit(dt, timestepperType, options) on either slider model.
export async function readImplicitArchive(source, text) {
    const [id, method, maxIterations, relativeTolerance, stateTolerance, multiplierTolerance] =
        await readSettingsArchive(source, text, "implicit_archive_read", 6);
    return {
        timestepperType: implicitMethods[method], objectId: id || null,
        options: { maxIterations, relativeTolerance, stateTolerance, multiplierTolerance },
    };
}

export async function writeImplicitArchive(source, settings) {
    check(isArchiveRecord(settings));
    const { timestepperType, objectId, options, ...extra } = settings;
    const method = implicitMethods.indexOf(timestepperType);
    check(method >= 0 && isArchiveRecord(options) && !Object.keys(extra).length);
    check(objectId === null || (Number.isInteger(objectId) && objectId > 0));
    const { maxIterations, relativeTolerance, stateTolerance, multiplierTolerance, ...unknown } = options;
    check(!Object.keys(unknown).length);
    return writeSettingsArchive(source, [objectId ?? 0, method, maxIterations,
        relativeTolerance, stateTolerance, multiplierTolerance], "implicit_archive_write");
}

// ChTimestepperHHT::SetAlpha clamps finite inputs to [-1/3, 0].
// To edit damping, spread the returned coefficients into an archive record.
export async function hhtParameters(source, value) {
    check(Number.isFinite(value));
    const wasm = await instantiate(source);
    const count = wasm.hht_parameters(value);
    check(count === 3);
    const [alpha, beta, gamma] = geometryResult(wasm, count);
    return { timestepperType: "HHT", alpha, beta, gamma };
}

// A standalone HHT record contains Newton tolerances and coefficients.
// Pass alpha to createSliderAssembly, then options to its stepControlled.
export async function readHhtArchive(source, text) {
    const [id, alpha, beta, gamma, maxIterations, relativeTolerance, stateTolerance, multiplierTolerance] =
        await readSettingsArchive(source, text, "hht_archive_read", 8);
    return {
        timestepperType: "HHT", objectId: id || null, alpha, beta, gamma,
        options: { maxIterations, relativeTolerance, stateTolerance, multiplierTolerance },
    };
}

export async function writeHhtArchive(source, settings) {
    check(isArchiveRecord(settings));
    const { timestepperType, objectId, alpha, beta, gamma, options, ...extra } = settings;
    check(timestepperType === "HHT" && isArchiveRecord(options) && !Object.keys(extra).length);
    check(objectId === null || (Number.isInteger(objectId) && objectId > 0));
    const { maxIterations, relativeTolerance, stateTolerance, multiplierTolerance, ...unknown } = options;
    check(!Object.keys(unknown).length);
    const values = [objectId ?? 0, alpha, beta, gamma, maxIterations,
        relativeTolerance, stateTolerance, multiplierTolerance];
    return writeSettingsArchive(source, values, "hht_archive_write");
}

// Projected sweeps use all five inherited VI controls. Pass options to
// the corresponding solve function with the matching rows and warm seeds.
async function readSweepArchive(source, text, kind, solverType) {
    const reader = kind + "_archive_read";
    const [id, verbose, warmStart, tolerance, omega, sharpness, maxIterations] =
        await readSettingsArchive(source, text, reader, 7);
    return {
        solverType, objectId: id || null, verbose: !!verbose,
        options: { maxIterations, warmStart: !!warmStart, tolerance, omega, sharpness },
    };
}

async function writeSweepArchive(source, settings, kind, type) {
    check(isArchiveRecord(settings));
    const { solverType, objectId, verbose, options, ...extra } = settings;
    check(solverType === type && isArchiveRecord(options));
    check(Object.keys(extra).length === 0 && typeof verbose === "boolean");
    check(objectId === null || (Number.isInteger(objectId) && objectId > 0));
    const { maxIterations, warmStart, tolerance, omega, sharpness, ...unknown } = options;
    check(Object.keys(unknown).length === 0 && typeof warmStart === "boolean");
    const values = [objectId ?? 0, +verbose, +warmStart, tolerance, omega, sharpness, maxIterations];
    return writeSettingsArchive(source, values, kind + "_archive_write");
}

export async function readPJacobiArchive(source, text) {
    return readSweepArchive(source, text, "pjacobi", "PJACOBI");
}

export async function writePJacobiArchive(source, settings) {
    return writeSweepArchive(source, settings, "pjacobi", "PJACOBI");
}

export async function readChronoPsorArchive(source, text) {
    return readSweepArchive(source, text, "psor", "PSOR");
}

export async function writeChronoPsorArchive(source, settings) {
    return writeSweepArchive(source, settings, "psor", "PSOR");
}

// Both CUSTOM solvers receive the diagonal mass separately at solve time.
export async function readLumpedArchive(source, text) {
    const [id, verbose] = await readSettingsArchive(source, text, "lumped_archive_read", 2);
    return { solverType: "CUSTOM", objectId: id || null, verbose: !!verbose };
}

export async function writeLumpedArchive(source, settings) {
    check(isArchiveRecord(settings));
    const { solverType, objectId, verbose, ...extra } = settings;
    check(solverType === "CUSTOM" && Object.keys(extra).length === 0 && typeof verbose === "boolean");
    check(objectId === null || (Number.isInteger(objectId) && objectId > 0));
    return writeSettingsArchive(source, [objectId ?? 0, +verbose], "lumped_archive_write");
}

export async function readLumpedPsorArchive(source, text) {
    return readSweepArchive(source, text, "lumped_psor", "CUSTOM");
}

export async function writeLumpedPsorArchive(source, settings) {
    return writeSweepArchive(source, settings, "lumped_psor", "CUSTOM");
}

// ChSolverAPGD serializes only its inherited VI settings. Pass options
// directly to solveApgd, supplying the descriptor and any warm impulses separately.
export async function readApgdArchive(source, text) {
    const [id, verbose, warmStart, tolerance, omega, sharpnessLambda, maxIterations] =
        await readSettingsArchive(source, text, "apgd_archive_read", 7);
    return {
        solverType: "APGD", objectId: id || null, verbose: !!verbose, omega, sharpnessLambda,
        options: { maxIterations, warmStart: !!warmStart, tolerance },
    };
}

export async function writeApgdArchive(source, settings) {
    check(isArchiveRecord(settings));
    const { solverType, objectId, verbose, omega, sharpnessLambda, options, ...extra } = settings;
    check(solverType === "APGD" && isArchiveRecord(options) && Object.keys(extra).length === 0);
    check(objectId === null || (Number.isInteger(objectId) && objectId > 0));
    const { maxIterations, warmStart, tolerance, ...unknown } = options;
    check(Object.keys(unknown).length === 0 && typeof warmStart === "boolean" && typeof verbose === "boolean");
    const values = [objectId ?? 0, +verbose, +warmStart, tolerance, omega, sharpnessLambda, maxIterations];
    return writeSettingsArchive(source, values, "apgd_archive_write");
}

// Read a standalone ChSolverBB record named "solver". Pass its options to
// solveBb, supplying warm row impulses separately when warmStart is true.
export async function readBbArchive(source, text) {
    const [id, verbose, warmStart, tolerance, omega, sharpnessLambda, maxIterations, precondition,
        armijoWindow, armijoBacktrace] = await readSettingsArchive(source, text, "bb_archive_read", 10);
    return {
        solverType: "BARZILAIBORWEIN", objectId: id || null, verbose: !!verbose, omega, sharpnessLambda,
        options: { maxIterations, warmStart: !!warmStart, tolerance, precondition: !!precondition,
            armijoWindow, armijoBacktrace },
    };
}

// Serialize edited BB settings. The latest error and recording state are transient.
export async function writeBbArchive(source, settings) {
    check(isArchiveRecord(settings));
    const { solverType, objectId, verbose, omega, sharpnessLambda, options, ...extra } = settings;
    check(solverType === "BARZILAIBORWEIN" && isArchiveRecord(options) && Object.keys(extra).length === 0);
    check(objectId === null || (Number.isInteger(objectId) && objectId > 0));
    const { maxIterations, warmStart, tolerance, precondition, armijoWindow, armijoBacktrace, ...unknown } = options;
    check(Object.keys(unknown).length === 0);
    check([verbose, warmStart, precondition].every(value => typeof value === "boolean"));
    const values = [objectId ?? 0, +verbose, +warmStart, tolerance, omega, sharpnessLambda,
        maxIterations, +precondition, armijoWindow, armijoBacktrace];
    return writeSettingsArchive(source, values, "bb_archive_write");
}

// Load a standalone ChSolverADMM JSON record named "solver". Pass options to
// solveAdmmContacts or solveAdmmBlocks. When warmStart is true, supply the
// previous warmVelocity and row lambdas from the separately stored descriptor.
export async function readAdmmArchive(source, text) {
    const [id, verbose, warmStart, tolerance, omega, sharpnessLambda, maxIterations, precondition,
        rho, rhoBilaterals, sigma, primalTolerance, dualTolerance, policy, each, threshold, maxFactor] =
        await readSettingsArchive(source, text, "admm_archive_read", 17);
    return {
        solverType: "ADMM", objectId: id || null, verbose: !!verbose, warmStart: !!warmStart,
        tolerance, omega, sharpnessLambda,
        options: {
            maxIterations, precondition: !!precondition, rho, rhoBilaterals, sigma, primalTolerance, dualTolerance,
            stepAdjustment: { policy: admmPolicies[policy], each, threshold, maxFactor },
        },
    };
}

// Write edited settings from readAdmmArchive. Set objectId to null for a
// by-value record. Chrono omits acceleration, solver history and warm state.
export async function writeAdmmArchive(source, settings) {
    check(isArchiveRecord(settings));
    const { solverType, objectId, verbose, warmStart, tolerance, omega, sharpnessLambda, options, ...extra } = settings;
    check(solverType === "ADMM" && isArchiveRecord(options) && Object.keys(extra).length === 0);
    check(objectId === null || (Number.isInteger(objectId) && objectId > 0));
    const { maxIterations, precondition, rho, rhoBilaterals, sigma, primalTolerance, dualTolerance,
        stepAdjustment, ...unknown } = options;
    check(isArchiveRecord(stepAdjustment) && Object.keys(unknown).length === 0);
    check([verbose, warmStart, precondition].every(value => typeof value === "boolean"));
    const { policy, each, threshold, maxFactor, ...other } = stepAdjustment;
    check(Object.keys(other).length === 0);
    const values = [objectId ?? 0, +verbose, +warmStart, tolerance, omega, sharpnessLambda, maxIterations,
        +precondition, rho, rhoBilaterals, sigma, primalTolerance, dualTolerance,
        admmPolicies.indexOf(policy), each, threshold, maxFactor];
    return writeSettingsArchive(source, values, "admm_archive_write");
}

// BASIC or NESTEROV ADMM for up to 256 rows. Unbounded
// bilateral rows precede one N,U,V triple per friction coefficient.
// Supply warmVelocity and the previous lambda on every row to restart.
// Set precondition to scale by the square root of the Schur diagonal,
// averaging each contact's diagonal entries before taking the square root.
// stepAdjustment selects a policy ("none", "balanced-unscaled",
// "balanced-fast" or "balanced-range") and optional each, threshold and
// maxFactor values. Use it in place of the adaptive boolean.
// recordViolation adds violationHistory and deltaLambdaHistory, each with
// maxIterations entries and zeros after the final completed iteration.
// rhoBilaterals stays fixed even when the contact penalty adapts. On
// exhaustion lambda can lie outside the cone. Nesterov residuals precede
// extrapolation of the final impulses and velocities.
export async function solveAdmmContacts(source, inverseMass, freeVelocity, rows, options = {}) {
    return solveAdmm(source, inverseMass, freeVelocity, rows, options, false);
}

// Each inverse mass block is a flat, row-major, symmetric positive definite
// matrix. Supply blocks in DOF order, for example one 6x6 per rigid body.
// The constraint layout and solve options are the same as solveAdmmContacts.
export async function solveAdmmBlocks(source, blocks, freeVelocity, rows, options = {}) {
    return solveAdmm(source, packAdmmBlocks(blocks, freeVelocity), freeVelocity, rows, options, true);
}

function packAdmmBlocks(blocks, freeVelocity) {
    check(Array.isArray(blocks) && blocks.length > 0 && blocks.length <= 100000);
    let n = 0, words = 0;
    for (const block of blocks) {
        const width = Math.sqrt(block?.length);
        check(Number.isInteger(width) && width >= 1 && width <= 256);
        n += width;
        words += 1 + width * width;
    }
    check(n <= 100000 && n === freeVelocity?.length && words <= 1000000);
    const packed = new Float64Array(words);
    let at = 0;
    for (const block of blocks) {
        packed[at++] = Math.sqrt(block.length);
        for (let i = 0; i < block.length; i++) {
            check(Number.isFinite(block[i]));
            packed[at++] = block[i];
        }
    }
    return packed;
}

async function solveAdmm(source, inverseMass, freeVelocity, rows, options, blocks, instance) {
    check(Object.prototype.toString.call(options) === "[object Object]");
    const { maxIterations = 50, primalTolerance = 1e-6, dualTolerance = 1e-6, rho = 0.1,
        sigma = 1e-6, rhoBilaterals = 1e-9, warmVelocity, adaptive = true, acceleration = "basic",
        precondition = false, stepAdjustment, recordViolation = false, friction = [], ...unknown } = options;
    check(typeof recordViolation === "boolean");
    check(Object.keys(unknown).length === 0 && typeof adaptive === "boolean" && typeof precondition === "boolean");
    check(acceleration === "basic" || acceleration === "nesterov");
    checkProjectedSettings(maxIterations, primalTolerance);
    check([dualTolerance, rho, sigma].every(v => Number.isFinite(v) && v >= 0) && rho > 0);
    check(rows?.length <= 256 && Number.isFinite(rhoBilaterals) && rhoBilaterals > 0);
    let policy, stepSettings;
    if (stepAdjustment !== undefined) {
        check(options.adaptive === undefined && Object.prototype.toString.call(stepAdjustment) === "[object Object]");
        const { policy: name = "balanced-fast", each = 5, threshold = 1.5, maxFactor = 50, ...other } = stepAdjustment;
        policy = admmPolicies.indexOf(name);
        check(policy >= 0 && Object.keys(other).length === 0);
        check(Number.isInteger(each) && each > 0 && each <= 0x7fffffff);
        check([threshold, maxFactor].every(value => Number.isFinite(value) && value >= 1));
        if (name === "balanced-range") check(primalTolerance > 0 && dualTolerance > 0);
        stepSettings = [each, threshold, maxFactor];
    }
    if (recordViolation && !stepSettings) {
        policy = adaptive ? 2 : 0;
        stepSettings = [5, 1.5, 50];
    }
    const { wasm, n, size, entries, contacts } =
        await projectedInput(source, inverseMass, freeVelocity, rows, friction, maxIterations, "admm", warmVelocity, blocks, instance);
    const args = [n, size, entries, contacts, maxIterations, primalTolerance, dualTolerance, rho, sigma, policy ?? adaptive];
    let solve = acceleration === "basic" ? wasm.solve_admm_contacts : wasm.solve_admm_nesterov;
    if (precondition || blocks || stepSettings) {
        solve = blocks ? wasm.solve_admm_packed : wasm.solve_admm_configured;
        args.push(rhoBilaterals, warmVelocity !== undefined, acceleration === "nesterov", precondition);
        if (blocks || stepSettings) args.push(blocks ? inverseMass.length : 0);
        if (stepSettings) {
            solve = recordViolation ? wasm.solve_admm_diagnostics : wasm.solve_admm_adjusted;
            args.push(...stepSettings);
            if (recordViolation) args.push(1);
        }
    } else if (warmVelocity !== undefined) {
        solve = acceleration === "basic" ? wasm.solve_admm_warm : wasm.solve_admm_nesterov_warm;
        args.push(rhoBilaterals, 1);
    } else if (rhoBilaterals !== 1e-9) {
        solve = acceleration === "basic" ? wasm.solve_admm_mixed : wasm.solve_admm_nesterov_mixed;
        args.push(rhoBilaterals);
    }
    check(typeof solve === "function");
    const count = solve(...args);
    if (count === -3) throw new RangeError("ADMM numerical overflow");
    const end = 4 + n + size;
    check(count === end + (recordViolation ? 2 * maxIterations : 0));
    const data = geometryResult(wasm, count);
    const result = {
        iterations: data[0], primal: data[1], dual: data[2], converged: Boolean(data[3]),
        velocity: data.subarray(4, 4 + n), lambda: data.subarray(4 + n, end),
    };
    if (recordViolation) {
        result.violationHistory = data.subarray(end, end + maxIterations);
        result.deltaLambdaHistory = data.subarray(end + maxIterations);
    }
    return result;
}

// A sequence owns the previous ADMM solution in one Wasm instance.
// Pass keys = { bilateral: [id, ...], contacts: [{ id, basis: [N,U,V] }, ...] }.
// IDs are stable unsigned 32-bit integers, unique within each category.
// Supply orthonormal world-space impulse directions on the same body even
// when N or either tangent changes. Use a fresh ID for a new witness.
// Reset before changing DOF order. Only successful calls advance the cache.
export async function createAdmmSequence(source) {
    const wasm = await instantiate(source);
    check(typeof wasm.admm_warm_prepare === "function" && typeof wasm.admm_warm_capture === "function");
    let busy = false;
    async function run(blocks, mass, free, rows, keys, options) {
        check(!busy);
        busy = true;
        try {
            check(Object.prototype.toString.call(keys) === "[object Object]");
            const { bilateral = [], contacts = [], ...unknown } = keys;
            check(Object.keys(unknown).length === 0 && Array.isArray(bilateral) && Array.isArray(contacts));
            check(Array.isArray(rows) && rows.length <= 256 && bilateral.length + 3 * contacts.length === rows.length);
            check(Object.prototype.toString.call(options) === "[object Object]" && options.warmVelocity === undefined);
            check((options.friction?.length ?? 0) === contacts.length);
            const n = diagonalSize(free, free);
            const words = bilateral.map(id => index(id, 2 ** 32));
            for (const key of contacts) {
                check(Object.prototype.toString.call(key) === "[object Object]");
                const { id, basis, ...extra } = key;
                check(Object.keys(extra).length === 0 && Array.isArray(basis) && basis.length === 3);
                words.push(index(id, 2 ** 32), ...vector(basis[0]), ...vector(basis[1]), ...vector(basis[2]));
            }
            const dimensions = [n, bilateral.length, contacts.length];
            const put = doubleWriter(wasm, words.length);
            for (const word of words) put(word);
            const count = wasm.admm_warm_prepare(...dimensions);
            check(count === 0 || count === n + rows.length);
            const previous = count ? geometryResult(wasm, count) : undefined;
            const seed = previous ? previous.subarray(n) : new Float64Array(rows.length);
            const seeded = rows.map((row, i) => {
                check(Object.prototype.toString.call(row) === "[object Object]");
                return { ...row, lambda: seed[i] };
            });
            const inverse = blocks ? packAdmmBlocks(mass, free) : mass;
            const settings = { ...options, warmVelocity: previous?.subarray(0, n) };
            const result = await solveAdmm(source, inverse, free, seeded, settings, blocks, wasm);
            const save = doubleWriter(wasm, words.length + n + rows.length);
            for (const word of words) save(word);
            for (const v of result.velocity) save(v);
            for (const value of result.lambda) save(value);
            check(wasm.admm_warm_capture(...dimensions) === 1);
            return { ...result, seed };
        } finally {
            busy = false;
        }
    }
    return {
        solveContacts: (mass, free, rows, keys, options = {}) => run(false, mass, free, rows, keys, options),
        solveBlocks: (mass, free, rows, keys, options = {}) => run(true, mass, free, rows, keys, options),
        reset() {
            check(!busy);
            wasm.admm_warm_reset();
        },
    };
}

// Evaluate a reduced floating-frame component. All matrices are flat and
// row-major. The model uses ChFfrfReducedModel's Kbar, Rbar, Gamma, M0, C, H.
// Boundary positions are arrays of xyz, rotations are optional wxyz arrays.
export async function createFfrf(source, { boundary, rotations = [], stiffness, damping, gamma, m0, c, h }) {
    const n = Math.sqrt(stiffness?.length);
    check(Number.isInteger(n) && n >= 6 && n <= 85);
    const d = n + 6, width = rotations?.length === 0 ? 3 : 6;
    check(Array.isArray(boundary) && boundary.length >= 1 && boundary.length * width <= n);
    const count = boundary.length;
    check(Array.isArray(rotations) && (width === 3 || rotations.length === count));
    const constants = [];
    function append(values, length) {
        check(values?.length === length);
        for (let i = 0; i < length; ++i) {
            const x = values[i];
            check(Number.isFinite(x));
            constants.push(x);
        }
    }
    for (const point of boundary) append(point, 3);
    for (const rotation of rotations) append(rotation, 4);
    append(stiffness, n * n);
    append(damping === undefined ? new Float64Array(n * n) : damping, n * n);
    append(gamma, 6 * n);
    append(m0, d * d);
    append(c, 3 * n * d);
    append(h, 9 * n * n);
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, constants);
    check(wasm.ffrf_validate(n, count, width));
    return {
        // Speed order is boundary nodes, frame, modal tail. Translations
        // use world axes and angular velocities use the respective local axes.
        evaluate({ rotation = [1, 0, 0, 0], gravity = [0, 0, 0], q, speed }) {
            check(rotation?.length === 4 && gravity?.length === 3 && q?.length === n && speed?.length === d);
            writeVectors(wasm, wasm.mesh_values, constants, rotation, gravity, q, speed);
            const size = wasm.ffrf_evaluate(n, count, width);
            check(size === n + 8 * d + 2 * d * d + 12);
            const data = geometryResult(wasm, size);
            let offset = 0;
            const read = length => data.subarray(offset, offset += length);
            return {
                elasticRate: read(n), convective: read(d), localMass: read(d * d), mass: read(d * d),
                force: read(d), constraint: read(6), constraintRate: read(6), jacobian: read(6 * d),
            };
        },
    };
}

// Fixed-step HHT for a serial chain. Gear i connects shaft i to shaft i+1.
// Each report separates physical tooth torques from the solver reactions.
export async function createShaftGearChain(source, options) {
    check(options && typeof options === "object");
    const { shafts, gears, alpha = -.2 } = options;
    check(Array.isArray(shafts) && shafts.length >= 2 && shafts.length <= 4096 &&
        Array.isArray(gears) && gears.length === shafts.length - 1 && Number.isFinite(alpha));
    const count = shafts.length;
    const input = gearShaftInput(shafts);
    for (const gear of gears) {
        check(gear && typeof gear === "object");
        const { ratio, stiffness, damping = 0, multiplier = 0 } = gear;
        input.push(ratio, stiffness, damping, multiplier);
    }
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, input);
    check(wasm.gear_chain_init && wasm.gear_chain_init(count, alpha));
    const state = () => {
        const values = geometryResult(wasm, wasm.gear_chain_state());
        return {
            shafts: Array.from({ length: count }, (_, i) => ({
                angle: values[3 * i], speed: values[3 * i + 1], acceleration: values[3 * i + 2],
            })),
            gears: Array.from({ length: count - 1 }, (_, i) => {
                const j = 3 * count + 10 * i;
                return { ...compliantGearFields(values.subarray(j, j + 7)),
                    reactions: [values[j + 7], values[j + 8]], multiplier: values[j + 9] };
            }),
        };
    };
    return {
        state,
        step(dt, torques) {
            check(Number.isFinite(dt) && (Array.isArray(torques) || ArrayBuffer.isView(torques)) &&
                torques.length === count);
            writeVectors(wasm, wasm.mesh_values, torques);
            check(wasm.gear_chain_step(dt));
            return state();
        },
    };
}

// Load the headless Chrono 11 MBS wrapper and its model/solver pair. Resolve
// exact filenames in memory. Each step consumes the configured fixed interval.
export async function parseMbsYaml(source, scene, catalog) {
    const bounded = text => typeof text === "string" && text.length <= 1024 * 1024;
    check(bounded(scene) && catalog && typeof catalog === "object" && !Array.isArray(catalog));
    const parts = Object.entries(catalog);
    check(parts.length === 2 && parts.every(([name, text]) => bounded(name) && bounded(text)));
    const wasm = await instantiate(source);
    check(typeof wasm.parse_mbs_yaml === "function");
    writePartCatalog(wasm, scene, Object.fromEntries(parts));
    const data = geometryResult(wasm, wasm.parse_mbs_yaml());
    const [n, m, length, timeStep, endTime, maxIterations] = data;
    check(data.length === 9 + 14 * n + 12 * (m + 1) + 11);
    const [name, ...names] = new TextDecoder().decode(
        new Uint8Array(wasm.memory.buffer, wasm.mesh_text() >>> 0, length)).split("\n");
    check(names.length === n + m + 2);
    let offset = 6;
    const read = () => data[offset++];
    const xyz = () => [read(), read(), read()];
    const gravity = xyz();
    const settings = { contactMethod: "SMC", integrator: "Euler_implicit_linearized",
        solver: "Barzilai_Borwein", maxIterations, omega: 1, sharpness: 1, timeStep, endTime };
    const bodies = Array.from({ length: n }, (_, i) => {
        const fixed = !!read(), mass = read(), inertia = xyz(), position = xyz();
        const radius = read(), dimensions = xyz(), friction = read(), restitution = read();
        const contact = friction < 0 ? null : { friction, restitution,
            ...(radius > 0 ? { radius } : { dimensions }) };
        return { name: names[i], fixed, mass, inertia, position, contact };
    });
    const kinds = ["prismatic", "spherical", "universal", "rotationSpeed"];
    const link = i => ({ name: names[n + i], kind: kinds[read()], first: read(), second: read(),
        location: xyz(), axis: xyz(), axis2: xyz() });
    const joints = Array.from({ length: m }, (_, i) => link(i));
    const motor = link(m);
    const spring = { name: names[n + m + 1], first: read(), second: read(),
        restLength: read(), stiffness: read(), damping: read(), localA: xyz(), localB: xyz() };
    function snapshot(size) {
        const a = geometryResult(wasm, size);
        check(a.length === 4 + 13 * n);
        const [time, motorSpeed, motorTorque, springLength] = a;
        const vec = (start, length = 3) => Array.from(a.subarray(start, start + length));
        const bodies = Array.from({ length: n }, (_, i) => {
            const index = 4 + 13 * i;
            return { position: vec(index), rotation: vec(index + 3, 4), velocity: vec(index + 7),
                angularVelocity: vec(index + 10) };
        });
        return { time, motorSpeed, motorTorque, springLength, bodies };
    }
    return { name, gravity, settings, bodies, joints, motor, spring,
        speed(time) {
            check(Number.isFinite(time));
            const result = wasm.mbs_yaml_speed(time);
            check(Number.isFinite(result));
            return result;
        },
        state: () => snapshot(wasm.mbs_yaml_state()),
        step: () => snapshot(wasm.mbs_yaml_step()),
    };
}

// Pure translation of two rounded triangles. Returns the first contact
// fraction in [0,1], or null on a miss. Does not advance a world.
export async function triangleSweep(source, first, second, travel, radii) {
    check(first?.length === 3 && second?.length === 3 && travel?.length === 2 && radii?.length === 2);
    const vectors = [...Array.from(first, vector), ...Array.from(second, vector), ...Array.from(travel, vector)];
    const [ra, rb] = Array.from(radii);
    check(Number.isFinite(ra) && Number.isFinite(rb));
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, ...vectors);
    const fraction = wasm.triangle_sweep(ra, rb);
    check(Number.isFinite(fraction));
    return fraction === -1 ? null : fraction;
}

function sweepPose({ position = [0, 0, 0], rotation = [1, 0, 0, 0] }) {
    return [vector(position), vehicleRotation(rotation)];
}

// First two-sided contact during a translation of indexed meshes. The
// optional initial position and wxyz rotation belong to each mesh.
// Travel is a pair of world displacements. This does not step a world.
export async function meshSweep(source, first, second, travel, radii) {
    const a = indexedMesh(first, 2 ** 16), b = indexedMesh(second, 2 ** 16);
    check(travel?.length === 2 && radii?.length === 2);
    const [ra, rb] = Array.from(radii);
    check(Number.isFinite(ra) && Number.isFinite(rb));
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, ...a.data, ...b.data,
        vector(travel[0]), vector(travel[1]), ...sweepPose(first), ...sweepPose(second));
    const size = wasm.mesh_sweep(a.nv, a.nt, b.nv, b.nt, ra, rb);
    if (size === 0) return null;
    check(size === 3);
    const [fraction, i, j] = geometryResult(wasm, size);
    return { fraction, faces: [i, j] };
}

// HHT gear graph with one symmetric direct-solver clutch. Gear endpoints and
// clutch endpoints are zero-based shaft IDs. Initial accelerations are zero.
export async function createShaftGearNetwork(source, options) {
    check(options && typeof options === "object");
    const { shafts, gears, clutch, alpha = -0.2 } = options;
    check(Array.isArray(shafts) && shafts.length >= 2 && shafts.length <= 256 &&
        Array.isArray(gears) && gears.length <= 4096 && Number.isFinite(alpha) &&
        Number.isFinite(clutch?.capacity));
    const n = shafts.length, m = gears.length;
    const a = index(clutch.a, n), b = index(clutch.b, n), capacity = clutch.capacity;
    const input = gearShaftInput(shafts);
    for (const gear of gears) {
        check(gear && typeof gear === "object");
        input.push(index(gear.a, n), index(gear.b, n), gear.ratio, gear.stiffness,
            gear.damping === undefined ? 0 : gear.damping);
    }
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, input);
    check(wasm.gear_network_init && wasm.gear_network_init(n, a, b, capacity, alpha));
    const state = () => {
        const v = geometryResult(wasm, wasm.gear_network_state());
        check(v.length === 9 + 3 * n + 9 * m);
        return {
            clutch: { slipping: v[0] === 1, angle: v[1], speed: v[2], reactions: [v[3], v[4]] },
            kinetic: v[5], appliedWork: v[6], dampingLoss: v[7], clutchWork: v[8],
            shafts: Array.from({ length: n }, (_, i) => ({
                angle: v[9 + 3*i], speed: v[10 + 3*i], acceleration: v[11 + 3*i],
            })),
            gears: Array.from({ length: m }, (_, i) => {
                const j = 9 + 3*n + 9*i;
                return { ...compliantGearFields(v.subarray(j, j+7)), reactions: [v[j+7], v[j+8]] };
            }),
        };
    };
    return {
        state,
        step(dt, torques, modulation = 1) {
            check(Number.isFinite(dt) && Number.isFinite(modulation) &&
                (Array.isArray(torques) || ArrayBuffer.isView(torques)) && torques.length === n);
            writeVectors(wasm, wasm.mesh_values, torques);
            check(wasm.gear_network_step(dt, modulation));
            return state();
        },
    };
}

// Each triangle has three local vertices and optional position and wxyz
// rotation. Spin vectors give total world-axis rotations in radians.
// A miss returns null. An unresolved interval rejects with a distinct code.
export async function rotatingTriangleSweep(source, first, second, travel, spin, radii, tolerance = 1e-9) {
    check(first?.vertices?.length === 3 && second?.vertices?.length === 3 &&
        travel?.length === 2 && spin?.length === 2 && radii?.length === 2 && Number.isFinite(tolerance));
    const [ra, rb] = Array.from(radii);
    check(Number.isFinite(ra) && Number.isFinite(rb));
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, ...Array.from(first.vertices, vector), ...Array.from(second.vertices, vector),
        vector(travel[0]), vector(travel[1]), vector(spin[0]), vector(spin[1]),
        ...sweepPose(first), ...sweepPose(second));
    const size = wasm.rotating_triangle_sweep(ra, rb, tolerance);
    if (size === 0) return null;
    const [lower, upper] = rotatingSweepResult(wasm, size, 2);
    return { lower, upper };
}

function advanceMeshGroup(wasm, advance, dt, maxContactStep, maxSteps, balance = false) {
    check(typeof advance === "function");
    const size = meshStepSize(advance, dt, maxContactStep, maxSteps);
    const data = geometryResult(wasm, size);
    const count = data[1], start = size - 6 * count;
    if (balance) {
        check(Number.isInteger(data[2]) && data[2] >= 2 && data[2] <= 16 && start === 3 + 6*data[2]);
    } else {
        check(start === 2 || start === 22 || start === 35);
    }
    const impulses = Array.from({ length: count }, (_, i) => {
        const k = start + 6*i;
        return { bodies: [data[k], data[k+1]], time: data[k+2],
            impulse: [data[k+3], data[k+4], data[k+5]] };
    });
    if (balance) {
        const bodyImpulses = Array.from({ length: data[2] }, (_, id) => {
            const k = 3 + 6*id;
            return { linear: Array.from(data.subarray(k, k+3)), angular: Array.from(data.subarray(k+3, k+6)) };
        });
        return { steps: data[0], impulses, bodyImpulses };
    }
    const first = start === 2 ? null : { bodies: [data[2], data[3]],
        ...meshImpactRecord(Array.from(data.subarray(4, start))) };
    return { steps: data[0], first, impulses };
}

function meshStepSize(advance, dt, maxContactStep, maxSteps) {
    check(Number.isFinite(dt) && Number.isFinite(maxContactStep)
        && Number.isInteger(maxSteps) && maxSteps >= 1 && maxSteps <= 4096);
    const size = advance(dt, maxContactStep, maxSteps);
    if (size <= -3) {
        const codes = ["MESH_STEP_BUDGET", "MESH_STEP_UNSUPPORTED",
            "MESH_STEP_TRAVEL", "MESH_STEP_DYNAMICS"];
        const error = new RangeError("Could not advance the swept meshes");
        error.code = codes[-size - 3];
        throw error;
    }
    checkSweepSize(size);
    return size;
}

function meshImpactRecord(data) {
    const xyz = i => data.slice(i, i + 3);
    const frames = [4, 11].map(i => ({ position: xyz(i), orientation: data.slice(i + 3, i + 7) }));
    const witness = data.length === 18 ? null : {
        pointA: xyz(18), pointB: xyz(21), normal: xyz(24), relativeVelocity: xyz(27), depth: data[30],
    };
    return { lower: data[0], upper: data[1], faces: data.slice(2, 4), frames, witness };
}

function checkSweepSize(size) {
    if (size === -2) {
        const error = new Error("Cannot resolve the first rotating surface contact");
        error.code = "SWEEP_NON_CONVERGENCE";
        throw error;
    }
    check(size > 0);
}

function rotatingSweepResult(wasm, size, expected) {
    checkSweepSize(size);
    check(size === expected);
    return geometryResult(wasm, size);
}

// Earliest contact bracket for indexed rigid meshes. The faces are
// confirmed at upper. Equal upper times select the lowest index pair.
export async function rotatingMeshSweep(source, first, second, travel, spin, radii, tolerance = 1e-9) {
    const a = indexedMesh(first, 2 ** 16), b = indexedMesh(second, 2 ** 16);
    check(travel?.length === 2 && spin?.length === 2 && radii?.length === 2 && Number.isFinite(tolerance));
    const [ra, rb] = Array.from(radii);
    check(Number.isFinite(ra) && Number.isFinite(rb));
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, ...a.data, ...b.data,
        vector(travel[0]), vector(travel[1]), vector(spin[0]), vector(spin[1]),
        ...sweepPose(first), ...sweepPose(second));
    const size = wasm.rotating_mesh_sweep(a.nv, a.nt, b.nv, b.nt, ra, rb, tolerance);
    if (size === 0) return null;
    const [lower, upper, i, j] = rotatingSweepResult(wasm, size, 4);
    return { lower, upper, faces: [i, j] };
}

// Connected-surface operations accept the same indexed geometry as rigid
// meshes. They return fresh geometry without changing any active colliders.
async function connectedInput(source, mesh) {
    const { nv, nt, data } = indexedMesh(mesh, 1 << 16);
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, ...data);
    return { wasm, nv, nt };
}

// Flat neighbor triples (edges AB, BC, CA) and wing quadruples
// (ordered vertex pair, first two incident faces). Missing face = -1.
export async function meshConnectivity(source, mesh, includeBoundary = true) {
    check(typeof includeBoundary === "boolean");
    const { wasm, nv, nt } = await connectedInput(source, mesh);
    const data = geometryResult(wasm, wasm.surface_connectivity(nv, nt, includeBoundary));
    const wingStart = 2 + 3*nt, normals = wingStart + 4*data[1];
    return { edgeManifold: Boolean(data[0]), neighbors: Int32Array.from(data.subarray(2, wingStart)),
        wings: Int32Array.from(data.subarray(wingStart, normals)),
        faceNormals: data.subarray(normals, normals + 3*nt), normals: data.subarray(normals + 3*nt) };
}

// Keep the first retained vertex strictly within tolerance. The remap
// gives one new ID per original vertex and is independent of face order.
export async function weldMesh(source, mesh, tolerance) {
    check(Number.isFinite(tolerance));
    const { wasm, nv, nt } = await connectedInput(source, mesh);
    const data = geometryResult(wasm, wasm.surface_weld(nv, nt, tolerance));
    return { ...surfaceData(data), remap: Uint32Array.from(data.subarray(data.length - nv)), merged: nv - data[0] };
}

// Small signed normal offsets. There is no trimming of self-intersections.
export async function offsetMesh(source, mesh, distance) {
    check(Number.isFinite(distance));
    const { wasm, nv, nt } = await connectedInput(source, mesh);
    return surfaceData(geometryResult(wasm, wasm.surface_offset(nv, nt, distance)));
}

// Unit-density signed integrals on closed surfaces. Chrono scales mass
// and inertia by scale^3 and scale^5 but reports the original center.
export async function meshMassProperties(source, mesh, bodyCoordinates = true, scale = 1) {
    check(typeof bodyCoordinates === "boolean" && Number.isFinite(scale) && scale > 0);
    const { wasm, nv, nt } = await connectedInput(source, mesh);
    const data = geometryResult(wasm, wasm.surface_mass_properties(nv, nt, bodyCoordinates, scale));
    const triple = i => Array.from(data.subarray(i, i+3));
    return { mass: data[0], center: triple(1), inertia: [triple(4), triple(7), triple(10)] };
}

// Matrix rows act on local vertices before adding the displacement.
// Geometry-only mesh edits preserve winding order, even for reflections.
export async function transformMesh(source, mesh, displacement, matrix) {
    const { nv, nt, data } = indexedMesh(mesh, 1 << 16);
    check(Array.isArray(matrix) && matrix.length === 3);
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, ...data, vector(displacement), ...matrix.map(vector));
    return surfaceData(geometryResult(wasm, wasm.surface_transform(nv, nt)));
}

export async function mergeMeshes(source, meshes) {
    check(Array.isArray(meshes) && meshes.length > 0 && meshes.length <= Math.floor(65536/3));
    let vertices = 0, faces = 0;
    const blocks = [];
    for (const mesh of meshes) {
        const { nv, nt, data } = indexedMesh(mesh, 1 << 16);
        vertices += nv;
        faces += nt;
        check(vertices <= 65536 && faces <= 65536);
        blocks.push([nv,nt], ...data);
    }
    const wasm = await instantiate(source);
    const packed = new Float64Array(2*meshes.length + 3*(vertices+faces));
    let offset = 0;
    for (const block of blocks) {
        for (let i=0; i<block.length; ++i) check(Number.isFinite(block[i]));
        packed.set(block, offset);
        offset += block.length;
    }
    writeVectors(wasm, wasm.mesh_values, packed);
    return surfaceData(geometryResult(wasm, wasm.surface_merge(meshes.length)));
}

// Input is an array of three-point triangles. No welding.
export async function meshFromTriangles(source, triangles) {
    check(Array.isArray(triangles) && triangles.length > 0 && triangles.length <= Math.floor(65536/3));
    const positions = [];
    for (const face of triangles) {
        check(Array.isArray(face) && face.length === 3);
        for (const p of face) positions.push(...vector(p));
    }
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, positions);
    return surfaceData(geometryResult(wasm, wasm.surface_triangles()));
}

// Expanded positions and face normals. Edges refer to original vertex IDs.
export async function meshFaces(source, mesh, canonical = false) {
    check(typeof canonical === "boolean");
    const { wasm, nv, nt } = await connectedInput(source, mesh);
    const data = geometryResult(wasm, wasm.surface_faces(nv, nt, canonical));
    const vectorAt = i => Array.from(data.subarray(i,i+3));
    return { bounds: { min: vectorAt(0), max: vectorAt(3) },
        positions: data.subarray(6,6+9*nt), normals: data.subarray(6+9*nt,6+18*nt),
        edges: Uint32Array.from(data.subarray(6+18*nt)) };
}

function meshChannels(nv, fields) {
    check(Array.isArray(fields) && fields.length <= 32);
    const channels = fields.map(field => {
        const kind = field?.kind;
        const type = ["scalar","vector","integer","flag"].indexOf(kind);
        const size = type === 1 ? 3 : 1;
        check(type >= 0 && field.data?.length === nv*size);
        const values = Array.from(field.data);
        if (type === 3) check(values.every(x => typeof x === "boolean"));
        return { kind, type, size, values };
    });
    const payload = channels.flatMap(({ type,values }) => [[type], type === 3 ? values.map(Number) : values]);
    return { payload, updated: (out, start, n) =>
        channels.map(({ kind, type, size, values }) => {
            for (let i=0; i<size*n; ++i) {
                const x = out[start++];
                values.push(type === 3 ? Boolean(x) : x);
            }
            return { kind, data: values };
        })
    };
}

// Split AB (0), BC (1) or CA (2) and any adjacent triangle. Optional
// fields are {kind,data} records. Vectors use flat XYZ triples.
export async function splitMeshEdge(source, mesh, face, edge, fields = []) {
    const { nv, nt, data } = indexedMesh(mesh, 1 << 16);
    index(face,nt);
    index(edge,3);
    const { payload, updated } = meshChannels(nv, fields);
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, ...data, ...payload);
    const out = geometryResult(wasm, wasm.surface_split(nv,nt,face,edge));
    const k = 5 + 6*out[0] + 3*out[1];
    const pair = i => [out[i],out[i+1]];
    return { mesh: surfaceData(out), vertex: nv, edge: pair(k), first: pair(k+2),
        second: out[k+4] === -1 ? null : pair(k+4), fields: updated(out,k+6,1) };
}

// One longest-edge propagation pass. metric optionally maps each edge
// vector to a new vector whose Euclidean length determines its cost.
export async function refineMeshEdges(source, mesh, marked, maxLength,
    { maxSplits = 65536, metric, fields = [] } = {}) {
    const { nv, nt, data } = indexedMesh(mesh, 65536);
    check((Array.isArray(marked) || ArrayBuffer.isView(marked)) && marked.length <= 4*65536);
    check(Number.isFinite(maxLength) && maxLength > 0);
    check(Number.isSafeInteger(maxSplits) && maxSplits >= 0 && maxSplits <= 65536);
    check(metric === undefined || (Array.isArray(metric) && metric.length === 3));
    const ids = Array.from(marked, i => index(i,nt));
    const { payload, updated } = meshChannels(nv,fields);
    const matrix = metric === undefined ? [] : metric.map(vector);
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, ...data,ids,...matrix,...payload);
    const out = geometryResult(wasm, wasm.surface_refine(nv,nt,ids.length,maxLength,maxSplits,metric !== undefined));
    const k = 5 + 6*out[0] + 3*out[1];
    const j = k + 1 + out[k], n = out[0] - nv;
    return { mesh: surfaceData(out), marked: Uint32Array.from(out.subarray(k+1,j)),
        splits: Uint32Array.from(out.subarray(j,j+2*n)), fields: updated(out,j+2*n,n) };
}

async function exportedSurface(source, mesh, binary) {
    const { wasm, nv, nt } = await connectedInput(source, mesh);
    const size = wasm.surface_export(nv,nt,binary);
    check(size > 0);
    return new Uint8Array(wasm.memory.buffer, wasm.surface_bytes() >>> 0, size).slice();
}

export async function writeObj(source, mesh) {
    return new TextDecoder().decode(await exportedSurface(source,mesh,false));
}

export function writeStl(source, mesh) {
    return exportedSurface(source,mesh,true);
}

// Immutable ChClassFactory subset used by the Chrono JSON readers. inspect()
// checks tags and shared IDs, leaving payload validation to each reader.
export async function createArchiveRegistry(source) {
    const wasm = await instantiate(source);
    check(typeof wasm.archive_classes === "function");
    const bytes = wasm.archive_classes();
    const catalog = JSON.parse(new TextDecoder().decode(
        new Uint8Array(wasm.memory.buffer, wasm.mesh_text() >>> 0, bytes)));
    const classes = Object.freeze(catalog.map(Object.freeze));
    // Each registry instance owns its upcast graph. Object identity stays
    // in the host, while Rust checks direct and transitive registrations.
    function casting(op, from, to) {
        if (op !== 0) {
            for (const tag of [from,to])
                check(typeof tag === "string" && /^[A-Za-z0-9_.:<>-]{1,128}$/.test(tag));
            writeText(wasm,from+"\0"+to);
        }
        const size = wasm.archive_cast(op);
        if (!size) return null;
        return new TextDecoder().decode(new Uint8Array(wasm.memory.buffer, wasm.mesh_text() >>> 0, size));
    }
    const casts = Object.freeze({
        register(from,to) { check(casting(1,from,to) !== null); },
        print() { return casting(0); },
        path(from,to) { return casting(2,from,to)?.split("\n") ?? null; },
        convert(from,to,object) {
            check(casting(2,from,to) !== null);
            return object;
        },
    });
    return Object.freeze({
        classes, casts,
        get(name, version = undefined) {
            check(typeof name === "string" && name.length > 0 && name.length <= 128);
            check(version === undefined || (Number.isInteger(version) && version >= 0 && version <= 0x7fffffff));
            writeText(wasm, name);
            return classes[wasm.archive_class_index(version ?? -1) - 1] ?? null;
        },
        inspect(text) {
            check(typeof text === "string" && text.length <= 4 * 1024 * 1024 && !/[\uD800-\uDFFF]/u.test(text));
            writeText(wasm, text);
            const data = geometryResult(wasm, wasm.archive_inspect());
            const uses = [];
            for (let i = 0; i < data.length; i += 3) {
                uses.push({class: classes[data[i]], definitions: data[i + 1], references: data[i + 2]});
            }
            return uses;
        },
    });
}

async function importConnected(source, asset, stl, loadNormals, loadUV, emitted = false) {
    check(typeof loadNormals === "boolean" && typeof loadUV === "boolean");
    const wasm = await instantiate(source);
    writeSurface(wasm, asset);
    const out = geometryResult(wasm, emitted ? wasm.surface_chrono_obj(loadNormals,loadUV) :
        wasm.surface_import(stl,loadNormals,loadUV));
    let start = 5 + 6*out[0] + 3*out[1];
    const nn = out[start++], nt = out[start++];
    const take = n => {
        const values = out.subarray(start,start+n);
        start += n;
        return values;
    };
    const result = {
        mesh: surfaceData(out),
        normals: take(3*nn), normalIndices: Int32Array.from(take(nn ? 3*out[1] : 0)),
        uv: take(2*nt), uvIndices: Int32Array.from(take(nt ? 3*out[1] : 0)),
    };
    if (emitted) {
        const ids = () => Uint32Array.from(take(out[start++]));
        result.sourceFaces = ids();
        result.degenerateFaces = ids();
        result.crossingLines = ids();
        result.incompleteLines = ids();
    }
    return result;
}

// Opt-in Chrono triangulation, including partially emitted polygons.
// Read the line diagnostics before using the returned surface for collision.
export function parseChronoObjSurface(source, asset, {loadNormals = true, loadUV = false} = {}) {
    return importConnected(source, asset, false, loadNormals, loadUV, true);
}

// Chrono's single-precision OBJ import. Attribute channels are indexed
// independently per face corner (-1 for absent). Use result.mesh for geometry.
export function parseConnectedObj(source, asset, {loadNormals = true, loadUV = false} = {}) {
    return importConnected(source,asset,false,loadNormals,loadUV);
}

// Exact-position STL welding. Facet normals are recomputed from winding.
export function parseConnectedStl(source, asset, {loadNormals = true} = {}) {
    return importConnected(source,asset,true,loadNormals,false);
}

// Each instance owns a separate interval accumulator. The optional clock
// returns a monotonic BigInt nanosecond reading. Await spin() in a loop
// to yield to the browser until the same native step deadline is reached.
export async function createTimer(source, { realtime = false,
    now = () => BigInt(Math.trunc(performance.now() * 1e6)),
    wait = seconds => new Promise(resolve => setTimeout(resolve, Math.min(2147483647, seconds * 1e3))),
} = {}) {
    check(typeof realtime === "boolean" && typeof now === "function" && typeof wait === "function");
    const wasm = await instantiate(source);
    function clock() {
        const ns = now();
        check(typeof ns === "bigint" && ns >= 0n && ns <= 18446744073709551615n);
        return ns;
    }
    let busy = false;
    if (realtime) wasm.timer_start(clock(), false);
    return {
        start(reset = false) {
            check(!busy && typeof reset === "boolean");
            wasm.timer_start(clock(), reset);
        },
        stop() {
            check(!busy && wasm.timer_stop(clock()));
        },
        reset() {
            check(!busy);
            wasm.timer_reset();
        },
        read() {
            const [seconds, milliseconds, microseconds] = geometryResult(wasm, wasm.timer_read(clock()));
            check(Number.isSafeInteger(microseconds));
            return { seconds, milliseconds, microseconds };
        },
        async spin(step) {
            check(!busy && Number.isFinite(step) && step >= 0);
            busy = true;
            try {
                for (;;) {
                    const remaining = wasm.timer_remaining(clock(), step);
                    check(Number.isFinite(remaining));
                    if (remaining === 0) break;
                    await wait(remaining);
                }
                wasm.timer_start(clock(), true);
            } finally {
                busy = false;
            }
        },
    };
}

// Each instance owns its prefixes. getDataFile is Chrono's literal concatenation.
// The readers use resource() and a caller-supplied readText(key), sync or async.
// A synchronous createDirectory(path) callback may provide recursive mkdir.
// Neither the wrapper nor Wasm opens local paths or initiates network requests.
export async function createDataPaths(source, {readText, createDirectory} = {}) {
    check(readText === undefined || typeof readText === "function");
    check(createDirectory === undefined || typeof createDirectory === "function");
    const wasm = await instantiate(source);
    check(typeof wasm.data_path_get === "function" && typeof wasm.data_path_set === "function");
    const encoder = new TextEncoder();
    function encode(text, max) {
        check(typeof text === "string" && text.length <= max && !/[\uD800-\uDFFF]/u.test(text));
        const bytes = encoder.encode(text);
        check(bytes.length <= max);
        return bytes;
    }
    function set(kind, text) {
        writeBytes(wasm, encode(text, 4096));
        check(wasm.data_path_set(kind));
    }
    function get(kind, name) {
        if (kind >= 3) writeBytes(wasm, encode(name, 4096));
        const n = wasm.data_path_get(kind);
        return n === 0 ? "" : pathString(wasm, n);
    }
    function createOutputDirectory(path) {
        encode(path, 4096);
        check(!path.includes("\0"));
        try {
            return createDirectory?.(path) === true;
        } catch {
            return false;
        }
    }
    function output(kind) {
        const path = get(kind);
        createOutputDirectory(path);
        return path;
    }
    async function read(name) {
        check(typeof readText === "function");
        const text = await readText(get(4, name));
        encode(text, 8 * 1024 * 1024);
        return text;
    }
    return {
        setDataPath(path) { set(0, path); },
        setOutputPath(path) { set(1, path); },
        setTestOutputPath(path) { set(2, path); },
        getDataPath() { return get(0); },
        getOutputPath() { return output(1); },
        getTestOutputPath() { return output(2); },
        getDataFile(name) { return get(3, name); },
        resource(name) { return get(4, name); },
        createOutputDirectory,
        readText: read,
        async loadPath(name, closed = false) {
            check(typeof closed === "boolean");
            return parsePath(source, await read(name), closed);
        },
        async loadObj(name) { return parseObj(source, await read(name)); },
    };
}

// Optional channels are flat numeric arrays on a ConnectedAsset. Each
// property is { name, kind, min, max, data } with flat values in element order.
const channelKinds = ["scalar","vector","quaternion","color"];
const channelWidths = [1,3,4,3];
function channelText(name) {
    check(typeof name === "string" && name.length <= 1024);
    const bytes = new TextEncoder().encode(name);
    check(bytes.length <= 1024 && new TextDecoder("utf-8",{ignoreBOM:true}).decode(bytes) === name);
    return bytes;
}

function connectedProperties(blocks, fields, size) {
    check(Array.isArray(fields) && fields.length <= 32);
    blocks.push([fields.length]);
    return Array.from(fields, field => {
        const { name = "", kind, min = 0, max = 1, data } = field;
        const id = channelKinds.indexOf(kind);
        check(id >= 0);
        const bytes = channelText(name);
        const width = channelWidths[id];
        check(data?.length === size*width);
        blocks.push([id,min,max,bytes.length],bytes,data);
        return {name,kind,min,max,width};
    });
}

function connectedBlocks(parts) {
    check(Array.isArray(parts) && parts.length > 0 && parts.length <= 256);
    const blocks = [];
    let first;
    const widths = { normals:3, normalIndices:3, uv:2, uvIndices:3,
        colors:3, colorIndices:3, materialIndices:1 };
    let vertices = 0, faces = 0;
    for (const part of parts) {
        const {nv,nt,data} = indexedMesh(part.mesh,65536);
        vertices += nv;
        faces += nt;
        check(vertices<=65536 && faces<=65536);
        blocks.push([nv,nt],...data);
        for (const [channel,width] of Object.entries(widths)) {
            const values = part[channel] ?? [];
            check((Array.isArray(values)||ArrayBuffer.isView(values)) &&
                values.length%width===0 && values.length<=65536*width);
            blocks.push([values.length/width],values);
        }
        const vertex = connectedProperties(blocks,part.vertexProperties ?? [],nv);
        const face = connectedProperties(blocks,part.faceProperties ?? [],nt);
        first ??= {vertex,face};
    }
    return { blocks, first };
}

async function connectedChannels(source, parts, transform, archive = false, edit) {
    const { blocks, first } = connectedBlocks(parts);
    const filename = parts.length === 1 ? (parts[0].filename ?? "") : "";
    if (transform) blocks.push(...transform);
    if (edit?.ids) blocks.push(...edit.matrix,edit.ids);
    if (archive) {
        const bytes = channelText(filename);
        blocks.push([bytes.length],bytes);
    }
    check(blocks.reduce((n,b)=>n+b.length,0) <= 1<<22);
    const wasm = await instantiate(source);
    writeVectors(wasm,wasm.mesh_values,...blocks);
    if (archive) {
        const n = wasm.surface_archive_write();
        check(n > 0);
        return new TextDecoder().decode(new Uint8Array(wasm.memory.buffer,wasm.surface_bytes() >>> 0,n));
    }
    if (edit?.wavefront) {
        const n = wasm.surface_wavefront(parts.length);
        check(n > 0);
        return new TextDecoder().decode(new Uint8Array(wasm.memory.buffer, wasm.surface_bytes() >>> 0, n));
    }
    if (edit?.repair) {
        const out = geometryResult(wasm,wasm.surface_repair(...edit.repair));
        let end = out.length-1;
        const merged = out[end];
        const pop = () => {
            const n = out[--end];
            end -= n;
            return Uint32Array.from(out.subarray(end,end+n));
        };
        const flipped = pop(), duplicates = pop(), collapsed = pop(), kept = pop(), remap = pop();
        return {asset:connectedResult(out.subarray(0,end),first,filename),
            merged, remap, kept, collapsed, duplicates, flipped};
    }
    if (edit) {
        const {refine, threshold, limit, matrix} = edit;
        const out = geometryResult(wasm,wasm.surface_subdivide(refine,threshold,limit,matrix.length>0));
        const end = out.length-2, mid = end-2*out[end+1], start = mid-out[end];
        return { asset:connectedResult(out.subarray(0,start),first,filename),
            marked:Uint32Array.from(out.subarray(start,mid)), splits:Uint32Array.from(out.subarray(mid,end)) };
    }
    return connectedResult(geometryResult(wasm,wasm.surface_channels(parts.length,!!transform)),first,filename);
}

function connectedResult(out, schema, filename) {
    const [vertices,faces] = out;
    let start = 5 + 6*out[0] + 3*out[1];
    const take = n => {
        const a = out.subarray(start,start+n);
        start += n;
        return a;
    };
    const [nn,ni,nu,ui,nc,ci,nm] = take(7);
    const asset = {
        mesh:surfaceData(out),
        normals:take(3*nn), normalIndices:Int32Array.from(take(3*ni)),
        uv:take(2*nu), uvIndices:Int32Array.from(take(3*ui)),
        colors:Float32Array.from(take(3*nc)), colorIndices:Int32Array.from(take(3*ci)),
        materialIndices:Int32Array.from(take(nm)), faceColors:Float32Array.from(take(9*faces)),
    };
    if (!schema) {
        const text = () => new TextDecoder("utf-8",{ignoreBOM:true}).decode(Uint8Array.from(take(out[start++])));
        const fields = () => Array.from({length:out[start++]},() => {
            const [id,min,max] = take(3);
            return {name:text(),kind:channelKinds[id],min,max,width:channelWidths[id]};
        });
        filename = text();
        schema = {vertex:fields(),face:fields()};
    }
    const properties = (fields,n) => fields.map(({width,...header}) =>
        ({...header,data:take(n*width)}));
    asset.filename = filename;
    asset.vertexProperties = properties(schema.vertex,vertices);
    asset.faceProperties = properties(schema.face,faces);
    check(start === out.length);
    return asset;
}

// Pass one part to validate and deep-copy its data. Material IDs share a
// namespace, and all parts must use the same ordered property descriptors.
export function mergeConnectedMeshes(source, parts) {
    return connectedChannels(source,parts);
}

// Authored normals follow Chrono's normalize(M*n) convention.
export async function transformConnectedMesh(source, asset, displacement, matrix) {
    check(Array.isArray(matrix) && matrix.length === 3);
    return connectedChannels(source,[asset],[vector(displacement),...matrix.map(vector)]);
}

// Bounds for flat XYZ points, including clouds without triangles.
export async function pointBounds(source, positions) {
    check((Array.isArray(positions)||ArrayBuffer.isView(positions)) &&
        positions.length > 0 && positions.length <= 3*65536 && positions.length%3 === 0);
    const wasm = await instantiate(source);
    writeVectors(wasm,wasm.mesh_values,positions);
    const data = geometryResult(wasm,wasm.surface_point_bounds());
    return {min:Array.from(data.slice(0,3)),max:Array.from(data.slice(3))};
}

// Standalone version-0 ChArchiveJSON mesh. Filenames are inert metadata.
export async function readMeshArchive(source, text) {
    check(typeof text === "string" && text.length > 0 && text.length <= 4*1024*1024);
    const wasm = await geometryInput(source,text);
    return connectedResult(geometryResult(wasm,wasm.surface_archive_read()));
}

export function writeMeshArchive(source, asset) {
    return connectedChannels(source,[asset],undefined,true);
}

// Raw Chrono OBJ buffers can include invalid faces. Use parseConnectedObj
// to get a validated surface. Face IDs start at zero, line numbers at one.
export async function inspectConnectedObj(source, asset, {loadNormals = true, loadUV = false} = {}) {
    check(typeof loadNormals === "boolean" && typeof loadUV === "boolean");
    const wasm = await instantiate(source);
    writeSurface(wasm, asset);
    const out = geometryResult(wasm, wasm.surface_obj_report(loadNormals, loadUV));
    const [nv,nf,nn,nt,nd,nc,ni] = out;
    let start = 7;
    function take(count) {
        const values = out.subarray(start, start + count);
        start += count;
        return values;
    }
    const ids = n => Int32Array.from(take(n));
    return {
        positions: take(3*nv), indices: ids(3*nf),
        normals: take(3*nn), normalIndices: ids(nn ? 3*nf : 0),
        uv: take(2*nt), uvIndices: ids(nt ? 3*nf : 0),
        degenerateFaces: ids(nd), crossingLines: ids(nc), incompleteLines: ids(ni),
    };
}

// Telemetry from demo_VEH_Controller_DLC. Supply the steering input used by
// the current step, plus forward speed and local lateral acceleration in SI.
export async function createLaneChangeMonitor(source, dt) {
    const wasm = await instantiate(source);
    check(Number.isFinite(dt) && wasm.lane_monitor_init?.(dt));
    return {
        reset() { check(wasm.lane_monitor_reset()); },
        advance(speed, lateral, steering) {
            check([speed, lateral, steering].every(Number.isFinite));
            const n = wasm.lane_monitor_advance(speed, lateral, steering);
            check(n === 4);
            const [meanSpeed, lateralAcceleration, steeringAngle, steeringRate] = geometryResult(wasm, n);
            return { meanSpeed, lateralAcceleration, steeringAngle, steeringRate };
        },
    };
}

// Full-order, planar Euler cantilever driven by a prescribed hub angle.
// Return every step including the initial state. Tip motion is hub-relative.
export async function simulateSlewingBeam(source, {
    length = 8, elements = 40, axialRigidity = 5.03e6, bendingRigidity = 566.6,
    massPerLength = 0.2019, inertiaPerLength = massPerLength / 500, damping = 0.005,
    hubInertia = 40 * 5 / 12, spinup = 15, speed = 1, dt = 0.01, steps = 2500,
} = {}) {
    check(Number.isInteger(elements) && elements >= 1 && elements <= 256 &&
        Number.isInteger(steps) && steps >= 0 && steps <= 65536 && elements * steps <= 1000000);
    const parameters = [length, axialRigidity, bendingRigidity, massPerLength, inertiaPerLength, damping,
        hubInertia, spinup, speed, dt];
    check(parameters.every(Number.isFinite));
    const wasm = await instantiate(source);
    const size = wasm.slewing_beam(elements, ...parameters, steps);
    check(size === 6 * (steps + 1));
    const data = geometryResult(wasm, size);
    const samples = [];
    for (let i = 0; i < size; i += 6) {
        samples.push({ time: data[i], hubAngle: data[i + 1], axial: data[i + 2], transverse: data[i + 3],
            rotation: data[i + 4], torque: data[i + 5] });
    }
    return samples;
}

// Chrono 11 YAML horizontal ANCF cables. Positions and slopes are initial.
// Rates describe the first implicit Euler step from rest, in world axes.
// Body IDs and firstNode are zero-based. Unconstrained components use null.
export async function parseCableYaml(source, scene, catalog) {
    return (await cableYaml(source, scene, catalog, false)).model;
}

async function cableYaml(source, scene, catalog, install, spatial = false) {
    const bounded = text => typeof text === "string" && text.length <= 1024 * 1024;
    check(bounded(scene) && catalog && typeof catalog === "object" && !Array.isArray(catalog));
    const parts = Object.entries(catalog);
    check(parts.length === 2 && parts.every(([name, text]) => bounded(name) && bounded(text)));
    const wasm = await instantiate(source);
    const decode = spatial ? wasm.spatial_cable_yaml_init : install ? wasm.cable_yaml_init : wasm.parse_cable_yaml;
    check(typeof decode === "function");
    writePartCatalog(wasm, scene, Object.fromEntries(parts));
    const data = geometryResult(wasm, decode());
    const [n, m, count, length, timeStep] = data;
    check(data.length === 6 + 8 * n + 5 * m + 7 * count + (spatial ? 2 + count : 0));
    const [name, ...names] = new TextDecoder().decode(
        new Uint8Array(wasm.memory.buffer, wasm.mesh_text() >>> 0, length)).split("\n");
    check(names.length === n + m);
    let offset = 5;
    const read = () => data[offset++];
    const xyz = () => [read(), read(), read()];
    const acceleration = spatial ? {gravity: xyz()} : {gravityZ: read()};
    const bodyId = index => index < 0 ? null : index;
    const bodies = Array.from({ length: n }, (_, i) => ({
        name: names[i], position: xyz(), fixed: !!read(), mass: read(),
        ...(spatial ? {inertia: xyz()} : {inertiaY: read(), velocityZ: read(), omegaY: read()}),
    }));
    const cables = Array.from({ length: m }, (_, i) => ({
        name: names[n + i], firstNode: read(), elements: read(),
        diameter: read(), young: read(), density: read(),
    }));
    const nodes = Array.from({ length: count }, () => ({
        position: xyz(), positionBody: bodyId(read()), slopeBody: bodyId(read()),
        ...(spatial ? {slope: xyz()} : {slope: [1, 0, 0], velocityZ: read(), slopeRateZ: read()}),
    }));
    return { wasm, model: { name, timeStep, ...acceleration, bodies, cables, nodes } };
}

// Start the YAML cables at rest. model describes the initial-response
// query above. state() and step() return the live positions and velocities.
export async function createCableYamlMotion(source, scene, catalog) {
    return cableMotion(source, scene, catalog, false);
}

// Three-dimensional ANCF dynamics. Support positions refer to their centers of
// mass. Angular velocities are world vectors and torques use the slope frame.
export async function createSpatialCableYamlMotion(source, scene, catalog) {
    return cableMotion(source, scene, catalog, true);
}

async function cableMotion(source, scene, catalog, spatial) {
    const {wasm, model} = await cableYaml(source, scene, catalog, true, spatial);
    const n = model.bodies.length, count = model.nodes.length;
    function state() {
        const data = geometryResult(wasm, spatial ? wasm.spatial_cable_yaml_state() : wasm.cable_yaml_state());
        check(data.length === 1 + 11*n + 22*count + (spatial ? 2*(n + count) : 0));
        let i = 1;
        const xyz = () => [data[i++], data[i++], data[i++]];
        const bodies = Array.from({length: n}, () => ({
            position: xyz(), rotation: [data[i++], ...xyz()], velocity: xyz(),
            ...(spatial ? {angularVelocity: xyz()} : {omegaY: data[i++]}),
        }));
        const nodes = Array.from({length: count}, () => ({
            position: xyz(), slope: xyz(), velocity: xyz(), slopeRate: xyz(),
            reaction: xyz(), slopeReaction: xyz(), localForce: xyz(),
            ...(spatial ? {localTorque: xyz()} : {torqueY: data[i++]}),
        }));
        return {time: data[0], bodies, nodes};
    }
    return {
        model, state,
        // One world force per node in model order, or no external loads.
        step(forces = []) {
            check(Array.isArray(forces) && (!forces.length || forces.length === count));
            const data = [];
            if (forces.length) {
                for (let i = 0; i < count; i++) data.push(...vector(forces[i]));
            }
            writeVectors(wasm, wasm.mesh_values, data);
            check(wasm.cable_yaml_step());
            return state();
        },
    };
}

// Two-body vertical projection of the RM3 wave converter. Pairs are ordered
// float then plate. Force on the top sphere is positive upward.
export async function createRm3Heave(source, options = {}) {
    const defaults = { amplitude: 1, period: 3, phase: 0, damping: 0 };
    check(options && typeof options === "object" && !Array.isArray(options) &&
        Object.keys(options).every(key => Object.hasOwn(defaults, key)));
    const { amplitude, period, phase, damping } = { ...defaults, ...options };
    check([amplitude, period, phase, damping].every(Number.isFinite));
    const wasm = await instantiate(source);
    check(wasm.rm3_init(amplitude, period, phase, damping));
    const pair = (d, i) => [d[i], d[i + 1]];
    const state = d => ({
        time: d[0], position: pair(d, 1), velocity: pair(d, 3), acceleration: pair(d, 5),
        bearingForce: d[7], stroke: d[8],
    });
    function query(action, dt = 0) {
        const n = wasm.rm3_query(action, dt);
        check(n === (action === 2 ? 27 : 9));
        return geometryResult(wasm, n);
    }
    return {
        state: () => state(query(0)),
        reset: () => state(query(1)),
        step(dt = 0.01) {
            check(Number.isFinite(dt));
            const d = query(2, dt);
            return {
                start: state(d), end: state(d.subarray(9)),
                hydrostatic: pair(d, 18), excitation: pair(d, 20),
                radiation: pair(d, 22), crossRadiation: pair(d, 24), ptoForce: d[26],
            };
        },
    };
}

// ChProfileManager-style inclusive times. The optional monotonic clock
// returns integer microseconds. Each instance has its own tree.
export async function createProfiler(source, now = () => Math.trunc(performance.now()*1000)) {
    check(typeof now === "function");
    const wasm = await instantiate(source);
    function clock() {
        const tick = now();
        check(Number.isSafeInteger(tick) && tick >= 0);
        return BigInt(tick);
    }
    const reset = () => check(wasm.profile_update(0,clock()));
    let version = 0;
    function cursor() {
        const created = version;
        let state = [0, 0, 0];
        const decode = new TextDecoder("utf-8", {ignoreBOM: true});
        function navigate(op, arg = 0) {
            check(created === version);
            const values = geometryResult(wasm, wasm.profile_cursor(...state, op, arg));
            state = Array.from(values.subarray(0, 3));
            let offset = 3;
            function entry(depth) {
                if (offset === values.length) return null;
                const calls = values[offset++], milliseconds = values[offset++], size = values[offset++];
                const name = decode.decode(Uint8Array.from(values.subarray(offset, offset + size)));
                offset += size;
                return {name, depth, calls, milliseconds};
            }
            return {parent: entry(state[1]), current: entry(state[1] + 1)};
        }
        return {
            state: () => navigate(0),
            first: () => navigate(1),
            next: () => navigate(2),
            enterChild(index) {
                check(Number.isInteger(index) && index >= 0 && index <= 0xffffffff);
                return navigate(3, index);
            },
            enterParent: () => navigate(4),
            dump(spacing = 0) {
                const time = clock();
                check(created === version && Number.isInteger(spacing) && spacing >= 0 && spacing <= 4096);
                const size = wasm.profile_dump(state[0], state[1], spacing, time);
                return size === 0 ? "" : pathString(wasm, size);
            },
        };
    }
    function start(name) {
        const time = clock();
        check(typeof name === "string" && name.length <= 4096);
        writeText(wasm, name);
        check(wasm.profile_update(1, time));
        version++;
    }
    function stop() { check(wasm.profile_update(2, clock())); }
    reset();
    return {
        reset, start, stop, cursor,
        dump: () => cursor().dump(),
        sample(name, run) {
            check(typeof run === "function");
            start(name);
            try { return run(); }
            finally { stop(); }
        },
        incrementFrame() { check(wasm.profile_update(3,0n)); },
        clearNodes() { check(wasm.profile_update(4,0n)); version++; },
        snapshot() {
            const result = geometryResult(wasm,wasm.profile_snapshot(clock()));
            const decode = new TextDecoder();
            const entries = [];
            for (let i = 2; i < result.length;) {
                const depth = result[i++], calls = result[i++], milliseconds = result[i++], length = result[i++];
                const name = decode.decode(Uint8Array.from(result.subarray(i,i+length)));
                entries.push({name,depth,calls,milliseconds});
                i += length;
            }
            return {elapsedMs:result[0],frames:result[1],entries};
        },
    };
}

function readTrackState(data, count) {
    check(data.length === 12 + count * 15);
    const [time, angle, speed, shaftSpeed, contacts, gearTorque] = data;
    const vec = (i, n = 3) => Array.from(data.subarray(i, i + n));
    const shoes = Array.from({ length: count }, (_, i) => {
        const j = 12 + i * 15;
        return { position: vec(j), velocity: vec(j + 3), contactForce: vec(j + 6),
            orientation: vec(j + 9, 4), speed: data[j + 13], tension: data[j + 14] };
    });
    return { time, angle, speed, shaftSpeed, contacts, gearTorque,
        gearForce: vec(6), chassisForce: vec(9), shoes };
}

function trackBeltLoads(wasm, count, dt, belt, sample) {
    check(belt && typeof belt === "object" && !Array.isArray(belt));
    const { span, height, velocity = [0, 0, 0], friction = .8, ...extra } = belt;
    check(!Object.keys(extra).length && span?.length === 2
        && [dt, span[0], span[1], height, friction].every(Number.isFinite));
    const [vx, vy, vz] = vector(velocity);
    check(vy === 0);
    const size = sample(dt, span[0], span[1], height, vx, vz, friction);
    check(size === 9 * count);
    const data = geometryResult(wasm, size);
    const vec = i => Array.from(data.subarray(i, i + 3));
    return Array.from({ length: count }, (_, i) => {
        const j = i * 9;
        return { point: vec(j), force: vec(j + 3), moment: vec(j + 6) };
    });
}

function trackLoadFields(loads, count) {
    check(Array.isArray(loads) && loads.length === count);
    const fields = [];
    for (const load of loads) {
        check(load && typeof load === "object" && !Array.isArray(load));
        const { point, force, moment = [0, 0, 0], ...extra } = load;
        check(!Object.keys(extra).length);
        fields.push(vector(point), vector(force), vector(moment));
    }
    return fields;
}

// One M113 chain on a fixed chassis, without road wheels or suspension.
// The default step is in free flight. stepLoaded also takes gravity and
// a world-space terrain load for every shoe in the current state.
// Angle and speed are about +Y. A positive shaft load acts about -Y.
export async function createM113Track(source, options = {}) {
    check(options && typeof options === "object" && !Array.isArray(options));
    const { side = "left", angle = 0, speed = 0, ...unknown } = options;
    check(!Object.keys(unknown).length && (side === "left" || side === "right")
        && Number.isFinite(angle) && Number.isFinite(speed));
    const wasm = await instantiate(source);
    const count = side === "left" ? 63 : 64;
    function reset() {
        check(wasm.track_drive_init?.(side === "left", angle, speed));
    }
    function state() {
        const data = geometryResult(wasm, wasm.track_drive_state());
        return readTrackState(data, count);
    }
    reset();
    return {
        state, reset,
        // Four samples per lower pad, using the specified incoming height.
        // Advance height between steps if the belt has vertical velocity.
        beltLoads(dt, belt) {
            return trackBeltLoads(wasm, count, dt, belt, wasm.track_belt_loads);
        },
        // External XZ loads at the shoe center plane, with extra Y moment.
        // shoe.contactForce still reports only the sprocket contribution.
        stepLoaded(dt, shaftLoad, gravity, loads) {
            const [gx, gy, gz] = vector(gravity);
            check(gy === 0 && Number.isFinite(dt) && dt > 0 && Number.isFinite(shaftLoad));
            writeVectors(wasm, wasm.mesh_values, ...trackLoadFields(loads, count));
            check(wasm.track_drive_step_loaded(dt, shaftLoad, gx, gz));
            return state();
        },
        step(dt, shaftLoad = 0) {
            check(Number.isFinite(dt) && dt > 0 && Number.isFinite(shaftLoad)
                && wasm.track_drive_step(dt, shaftLoad));
            return state();
        },
    };
}

// Two chains with coupled sprocket bearings on a translating and pitching
// chassis. All paired inputs are [left, right]. Specify wheels: [{}, {}]
// to add spinning road wheels and idlers on fixed mounts. For each side,
// armAngles gives the five front-to-rear arm angles in radians and
// idlerPosition the carrier displacement in metres along chassis +X.
// For moving arms and sliding idler carriers, use suspension: true
// instead of fixed mounts. The wheels start at nominal positions.
// Set bds: true to attach the M113 brake differential steering shafts
// at assembly. Advance that variant with stepBds exclusively. Set
// powertrain: true for BDS with the M113 445 N m simple engine and
// four-speed automatic map transmission. Advance it with stepPowered.
export async function createM113TrackPair(source, options = {}) {
    check(options && typeof options === "object" && !Array.isArray(options));
    const { angles = [0, 0], speeds = [0, 0], wheels, suspension = false,
        powertrain = false, bds = powertrain, ...extra } = options;
    const pair = v => {
        check(v?.length === 2 && Number.isFinite(v[0]) && Number.isFinite(v[1]));
        return [v[0], v[1]];
    };
    check(!Object.keys(extra).length);
    check(typeof powertrain === "boolean" && (!powertrain || bds));
    check(typeof bds === "boolean" && typeof suspension === "boolean" && (!suspension || wheels === undefined));
    const initial = [...pair(angles), ...pair(speeds)];
    const mounts = [];
    if (wheels !== undefined) {
        check(Array.isArray(wheels) && wheels.length === 2);
        for (const side of wheels) {
            check(side && typeof side === "object" && !Array.isArray(side));
            const { armAngles = [0, 0, 0, 0, 0], idlerPosition = 0, ...unknown } = side;
            check(!Object.keys(unknown).length && armAngles?.length === 5
                && Number.isFinite(idlerPosition));
            for (let j = 0; j < 5; ++j) {
                check(Number.isFinite(armAngles[j]));
                mounts.push(armAngles[j]);
            }
            mounts.push(idlerPosition);
        }
    }
    const wasm = await instantiate(source);
    function reset() {
        if (suspension) {
            check(wasm.track_pair_suspended_init?.(...initial));
        } else if (mounts.length) {
            writeVectors(wasm, wasm.mesh_values, mounts);
            check(wasm.track_pair_wheels_init?.(...initial));
        } else {
            check(wasm.track_pair_init?.(...initial));
        }
        if (powertrain) check(wasm.track_pair_add_powertrain?.());
        else if (bds) check(wasm.track_pair_add_bds?.());
    }
    function state() {
        const data = geometryResult(wasm, wasm.track_pair_state());
        const base = 8 + 2 * 18 + 127 * 15;
        const supported = suspension || mounts.length > 0;
        const carriers = base + (supported ? 12 * 22 : 0);
        const shafts = carriers + (suspension ? 12 * 20 : 0);
        check(data.length === shafts + (powertrain ? 24 : bds ? 17 : 0));
        const vectorAt = i => Array.from(data.subarray(i, i + 3));
        const chassis = {position: vectorAt(2), velocity: vectorAt(5), pitch: data[0], speed: data[1]};
        const track = (i, count) => ({
            gearPosition: vectorAt(i), gearVelocity: vectorAt(i + 3),
            ...readTrackState(data.subarray(i + 6, i + 18 + count * 15), count),
        });
        const left = track(8, 63);
        const right = track(8 + 18 + 63 * 15, 64);
        if (supported) {
            for (const [k, side] of [left, right].entries()) {
                side.wheels = Array.from({length: 6}, (_, j) => {
                    const i = base + (k * 6 + j) * 22;
                    return {mass: data[i], inertia: data[i+1], radius: data[i+2],
                        angle: data[i+3], speed: data[i+4], contacts: data[i+5],
                        contactTorque: data[i+6], mount: vectorAt(i+7), position: vectorAt(i+10),
                        velocity: vectorAt(i+13), contactForce: vectorAt(i+16), chassisForce: vectorAt(i+19)};
                });
                if (suspension) {
                    side.carriers = Array.from({length: 6}, (_, j) => {
                        const i = carriers + (k * 6 + j) * 20;
                        const axial = data[i+5] === 0 ? null :
                            {length: data[i+5], velocity: data[i+6], force: data[i+7]};
                        return {mass: data[i], inertia: data[i+1], angle: data[i+2], speed: data[i+3],
                            springTorque: data[i+4], axial, position: vectorAt(i+8), velocity: vectorAt(i+11),
                            chassisForce: vectorAt(i+14), wheelForce: vectorAt(i+17)};
                    });
                }
            }
        }
        const result = {time: left.time, chassis, left, right};
        if (bds) {
            const s = data.subarray(shafts);
            const clutch = i => ({modulation: s[i], slipping: !!s[i + 1], reaction: s[i + 2]});
            result.bds = {driveAngle: s[0], driveSpeed: s[1], boxAngle: s[2], boxSpeed: s[3],
                gearboxTorque: s[4], sprocketTorques: [s[5], s[6]],
                lock: clutch(7), brakes: [clutch(10), clutch(13)], disconnected: !!s[16],
                // The C++ getter keeps the final planetary reading after disconnect.
                transmittedTorques: s[16] ? [0, 0] : [s[5], s[6]]};
            if (powertrain) {
                result.powertrain = {gear: s[17], ratio: s[18], engineSpeed: s[19], engineTorque: s[20],
                    motorSpeed: s[21], shaftTorque: s[22], appliedTorque: s[23]};
            }
        }
        return result;
    }
    function prepare(dt, gravity, loads) {
        const [gx, gy, gz] = vector(gravity);
        check(gy === 0 && Number.isFinite(dt) && dt > 0);
        if (loads !== undefined) {
            check(Array.isArray(loads) && loads.length === 2);
            writeVectors(wasm, wasm.mesh_values, ...trackLoadFields(loads[0], 63),
                ...trackLoadFields(loads[1], 64));
        }
        return [gx, gz, loads !== undefined];
    }
    function advance(dt, shafts, gravity, loads) {
        check(wasm.track_pair_step(dt, ...pair(shafts), ...prepare(dt, gravity, loads)));
        return state();
    }
    reset();
    return {
        state, reset,
        beltLoads(dt, belts) {
            check(Array.isArray(belts) && belts.length === 2);
            return [0, 1].map(i => trackBeltLoads(wasm, 63 + i, dt, belts[i],
                (...args) => wasm.track_pair_belt_loads(i, ...args)));
        },
        step(dt, shafts = [0, 0], gravity = [0, 0, -9.81]) {
            return advance(dt, shafts, gravity);
        },
        stepLoaded(dt, shafts, gravity, loads) {
            check(loads !== undefined);
            return advance(dt, shafts, gravity, loads);
        },
        // Open the planetary permanently, leaving brakes and lock active.
        disconnectBds() {
            check(bds && wasm.track_pair_disconnect_bds());
        },
        // Chrono applies the previous transmission output (appliedTorque).
        // shaftTorque is the new output, available to the next step.
        stepPowered(dt, controls = {}, gravity = [0, 0, -9.81], loads) {
            check(powertrain && controls && typeof controls === "object" && !Array.isArray(controls));
            const {throttle = 0, steering = 0, braking = 0, lock = false, mode = "forward", ...unknown} = controls;
            const code = ["reverse", "neutral", "forward"].indexOf(mode) - 1;
            check(!Object.keys(unknown).length && typeof lock === "boolean" && code >= -1
                && [throttle, steering, braking].every(Number.isFinite));
            check(wasm.track_pair_step_powered(dt, throttle, steering, braking, lock, code, ...prepare(dt, gravity, loads)));
            return state();
        },
        // BDS uses an input torque in N m. Steering adds to the service
        // brake on the inside track. Lock modulates the differential clutch.
        stepBds(dt, controls = {}, gravity = [0, 0, -9.81], loads) {
            check(bds && !powertrain && controls && typeof controls === "object" && !Array.isArray(controls));
            const {torque = 0, steering = 0, braking = 0, lock = false, ...unknown} = controls;
            check(!Object.keys(unknown).length && typeof lock === "boolean"
                && [torque, steering, braking].every(Number.isFinite));
            check(wasm.track_pair_step_bds(dt, torque, steering, braking, lock, ...prepare(dt, gravity, loads)));
            return state();
        },
        // The M113 simple driveline splits torque (N m) with unit bias.
        // Positive steering reduces left drive. Gyration allows it to reverse.
        // The brakes apply opposing torques to each gear and the chassis.
        // Only the step result includes the drive data sampled before integration.
        stepDriven(dt, controls = {}, gravity = [0, 0, -9.81], loads) {
            check(controls && typeof controls === "object" && !Array.isArray(controls));
            const {torque = 0, steering = 0, braking = 0, gyration = false, ...unknown} = controls;
            check(!Object.keys(unknown).length && typeof gyration === "boolean"
                && [torque, steering, braking].every(Number.isFinite));
            const data = geometryResult(wasm, wasm.track_pair_driven(dt, torque, steering,
                braking, gyration, ...prepare(dt, gravity, loads)));
            check(data.length === 5);
            const drive = {speed: data[0], sprocketTorques: [data[1], data[2]],
                brakeTorques: [data[3], data[4]]};
            return {...state(), drive};
        },
    };
}

// Frictionless NSC spheres. Wasm runs contact partitions serially, with
// the same canonical impulse accumulation order as native worker threads.
export async function createMulticoreSpheres(source, {
    spheres, boxes = [], gravity = [0, 0, -9.81], envelope = .01,
    recoverySpeed = 10000, iterations = 64, partitions = 1,
} = {}) {
    check(Array.isArray(spheres) && spheres.length > 0 && spheres.length <= 4096);
    check(Array.isArray(boxes) && boxes.length <= 64);
    check(Number.isFinite(envelope) && envelope >= 0 && Number.isFinite(recoverySpeed));
    check(Number.isInteger(iterations) && iterations > 0 && iterations <= 1024);
    check(Number.isInteger(partitions) && partitions > 0 && partitions <= 8);
    const count = spheres.length;
    const data = new Float64Array(5 + count * 8 + boxes.length * 6);
    data.set([...vector(gravity), envelope, recoverySpeed]);
    for (let i = 0; i < count; ++i) {
        const { position, velocity = [0, 0, 0], radius, mass } = spheres[i];
        check([radius, mass].every(x => Number.isFinite(x) && x > 0));
        data.set([...vector(position), ...vector(velocity), radius, mass], 5 + i * 8);
    }
    for (let i = 0; i < boxes.length; ++i) {
        const { center, half } = boxes[i];
        const h = vector(half);
        check(h.every(x => x > 0));
        data.set([...vector(center), ...h], 5 + count * 8 + i * 6);
    }
    const wasm = await instantiate(source);
    const state = () => Array.from({ length: count }, (_, i) => {
        const k = 5 + i * 8;
        return { position: Array.from(data.subarray(k, k + 3)), velocity: Array.from(data.subarray(k + 3, k + 6)) };
    });
    return {
        state,
        step(dt) {
            check(Number.isFinite(dt) && dt > 0);
            writeVectors(wasm, wasm.mesh_values, data);
            const out = geometryResult(wasm, wasm.multicore_spheres_step(count, dt, iterations, partitions));
            const contacts = [];
            for (let k = 6 * count; k < out.length; k += 7) {
                const other = out[k + 1];
                contacts.push({
                    sphere: out[k], partner: other < 0 ? { box: -1 - other } : { sphere: other },
                    normal: Array.from(out.subarray(k + 2, k + 5)), gap: out[k + 5], impulse: out[k + 6],
                });
            }
            for (let i = 0; i < count; ++i) data.set(out.subarray(i * 6, i * 6 + 6), 5 + i * 8);
            return { spheres: state(), contacts };
        },
    };
}

function m113Components(wasm, options) {
    const record = x => Object.prototype.toString.call(x) === "[object Object]";
    check(record(options) && typeof wasm.track_m113_components === "function");
    const { chassis = {}, left, right, ...unknown } = options;
    const { p, q, rest } = poseFields(chassis);
    check(!Object.keys(unknown).length && !Object.keys(rest).length);
    function travel(side = {}) {
        check(record(side));
        const zero = [0, 0, 0, 0, 0];
        const { angles = zero, speeds = zero, idlerPosition = 0, idlerSpeed = 0, ...extra } = side;
        check(!Object.keys(extra).length);
        for (const v of [angles, speeds]) {
            check((Array.isArray(v) || ArrayBuffer.isView(v)) && v.length === 5);
        }
        return [angles, speeds, [idlerPosition, idlerSpeed]];
    }
    writeVectors(wasm, wasm.mesh_values, p, q, ...travel(left), ...travel(right));
    const data = geometryResult(wasm, wasm.track_m113_components());
    let i = 0;
    const read = () => data[i++];
    const xyz = () => [read(), read(), read()];
    const frame = () => ({ position: xyz(), rotation: [read(), read(), read(), read()] });
    const body = () => ({ ...frame(), mass: read(), inertia: xyz() });
    const axial = () => ({ length: read(), velocity: read(), force: read() });
    function properties() {
        const mass = read(), com = xyz(), [x, y, z] = xyz(), [xy, xz, yz] = xyz();
        return { mass, com, inertia: [[x, xy, xz], [xy, y, yz], [xz, yz, z]] };
    }
    function station() {
        const arm = body(), wheel = body(), armChassis = xyz(), armWheel = xyz();
        const shockC = xyz(), shockA = xyz(), angle = read(), speed = read(), springTorque = read();
        const shock = axial();
        return { arm, wheel, armChassis, armWheel, shockC, shockA, angle, speed,
            springTorque, shock: shock.length === 0 ? null : shock };
    }
    function side(count) {
        const sprocket = body();
        const idler = { carrier: body(), wheel: body(), carrierChassis: xyz(),
            tsdaChassis: xyz(), tsdaCarrier: xyz(), tensioner: axial() };
        const suspensions = Array.from({ length: 5 }, station);
        check(read() === count);
        const shoes = Array.from({ length: count }, body);
        return { sprocket, idler, suspensions, shoes, properties: properties() };
    }
    const model = { chassis: body(), driver: frame(), left: side(63), right: side(64), properties: properties() };
    check(i === data.length);
    return model;
}

// Local subscriptions with ROS 2 LaserScan CDR packets. The caller owns any
// external transport and supplies decoded driver fields before update().
export async function createRosVehicle(source, {
    frameId = "lidar", width, fov, far, sensorRate, publishRate = sensorRate, driverRate = 0,
} = {}) {
    check(typeof frameId === "string" && frameId.length <= 4096 && !/[\uD800-\uDFFF]/u.test(frameId));
    check(Number.isInteger(width) && width > 0 && width <= 65536);
    check([fov, far, sensorRate, publishRate, driverRate].every(Number.isFinite));
    const wasm = await instantiate(source);
    writeText(wasm, frameId);
    check(wasm.ros_vehicle_init(width, fov, far, sensorRate, publishRate, driverRate));
    function subscription(id) {
        check(Number.isInteger(id) && id > 0 && id <= 0xffffffff);
        return id;
    }
    return {
        subscribe() {
            const id = wasm.ros_vehicle_subscribe() >>> 0;
            check(id !== 0);
            return id;
        },
        unsubscribe(id) { check(wasm.ros_vehicle_unsubscribe(subscription(id))); },
        receive(id) {
            const n = wasm.ros_vehicle_receive(subscription(id));
            check(n >= 0);
            return n ? new Uint8Array(wasm.memory.buffer, wasm.mesh_text() >>> 0, n).slice() : null;
        },
        publishDriver({steering, throttle, braking}) {
            check([steering, throttle, braking].every(Number.isFinite));
            check(wasm.ros_vehicle_driver(steering, throttle, braking));
        },
        // Supply a single-return world.scan() frame, interleaved [range,
        // intensity, ...] samples, or null for warm-up. Take only row zero.
        update(time, dt, scan = null) {
            check(Number.isFinite(time) && Number.isFinite(dt));
            if (scan !== null) {
                let pairs = scan;
                if (scan.data !== undefined) {
                    check(scan.returnsPerBeam === 1 && scan.width === width);
                    check(Number.isInteger(scan.height) && scan.height > 0 && width * scan.height <= 2 ** 21 &&
                        scan.data?.length === 6 * width * scan.height);
                    pairs = new Float64Array(2 * width);
                    for (let i = 0; i < width; ++i) {
                        check(Number.isFinite(scan.data[6 * i]) && Number.isFinite(scan.data[6 * i + 1]));
                        pairs[2 * i] = scan.data[6 * i];
                        pairs[2 * i + 1] = scan.data[6 * i + 1];
                    }
                }
                check(pairs.length === width * 2);
                writeVectors(wasm, wasm.mesh_values, pairs);
            }
            const n = wasm.ros_vehicle_update(time, dt, scan === null ? 0 : width);
            check(n === 6);
            const [steering, throttle, brake, driverTicks, scanTicks, published] = geometryResult(wasm, n);
            return { inputs: {steering, throttle, brake}, driverTicks, scanTicks, published: !!published };
        },
        shutdown() { wasm.ros_vehicle_shutdown(); },
    };
}

// Chrono full-frame path driver. Use world.referenceFrame(chassis.body)
// before each mechanical step. Hold and ramp follow absolute simulation time.
export async function createClosedLoopDriver(source, path, options = {}) {
    check(options && typeof options === "object" && !Array.isArray(options) &&
        Object.keys(options).every(k => ["closed", "rear", "lookahead", "steeringGains",
            "speedGains", "targetSpeed", "hold", "ramp", "controller"].includes(k)));
    const { closed = false, rear = false, lookahead = 5, targetSpeed,
        steeringGains = [0.5, 0, 0], speedGains = [0.4, 0, 0], hold = 0, ramp = 0, controller } = options;
    check(typeof closed === "boolean" && typeof rear === "boolean");
    check([lookahead, targetSpeed, hold, ramp].every(Number.isFinite));
    const wasm = await geometryInput(source, controller?.json === undefined ? path : `${controller.json}\0${path}`);
    if (controller === undefined) {
        check(wasm.path_steering_init(closed, rear, lookahead, ...vector(steeringGains)));
    } else {
        // An XT, SR, Stanley or pure-pursuit controller replaces the PID steering.
        initPathController(wasm, path, { closed, rear, lookahead, ...controller });
    }
    check(wasm.closed_loop_init(targetSpeed, ...vector(speedGains), hold, ramp));
    function referencePose(frame) {
        check(frame && typeof frame === "object" && !("rotation" in frame && "orientation" in frame));
        const q = vehicleRotation(frame.orientation ?? frame.rotation);
        check(Math.abs(Math.hypot(...q) - 1) <= 1e-9);
        return [...vector(frame.position), ...q];
    }
    return {
        setTargetSpeed(speed) {
            check(Number.isFinite(speed) && wasm.closed_loop_target(speed));
        },
        reset(frame) {
            writeVectors(wasm, wasm.mesh_values, referencePose(frame));
            check(wasm.closed_loop_reset());
        },
        advance(frame, time, dt) {
            check(Number.isFinite(time) && Number.isFinite(dt));
            writeVectors(wasm, wasm.mesh_values, referencePose(frame), vector(frame.velocity));
            const n = wasm.closed_loop_advance(time, dt);
            check(n === 4 || n === 13);
            const d = Array.from(geometryResult(wasm, n));
            return {
                inputs: {steering: d[0], throttle: d[1], brake: d[2]}, forwardSpeed: d[3],
                tracking: n === 4 ? null : {
                    sentinel: d.slice(4, 7), target: d.slice(7, 10), error: d[10], raw: d[11], steering: d[12],
                },
            };
        },
    };
}

function drivingFrame(frame) {
    check(frame && typeof frame === "object" && !("rotation" in frame && "orientation" in frame));
    const q = vehicleRotation(frame.orientation ?? frame.rotation);
    check(Math.abs(Math.hypot(...q) - 1) <= 1e-9);
    return [...vector(frame.position), ...q];
}

function drivingResult(d) {
    return {
        inputs: { steering: d[0], throttle: d[1], brake: d[2] }, forwardSpeed: d[3],
        tracking: d.length === 4 ? null : {
            sentinel: d.slice(4, 7), target: d.slice(7, 10), error: d[10], raw: d[11], steering: d[12],
        },
    };
}

// ChAdaptiveSpeedController: PID on the speed that the distance to the vehicle ahead allows.
// `json` is the text of a speed-controller file; otherwise `gains` are [Kp, Ki, Kd].
// `advance` returns the unclamped output (-1 below the minimum distance) and the forward speed.
export async function createAdaptiveSpeedController(source, options = {}) {
    check(options && typeof options === "object" && !Array.isArray(options) &&
        Object.keys(options).every(k => ["gains", "json"].includes(k)));
    const { gains = [0, 0, 0], json } = options;
    check(json === undefined || (typeof json === "string" && json.length > 0 && !json.includes("\0")));
    const wasm = json === undefined ? await instantiate(source) : await geometryInput(source, json);
    check(wasm.adaptive_speed_init && wasm.adaptive_speed_init(...vector(gains), json !== undefined));
    return {
        reset(frame) {
            writeVectors(wasm, wasm.mesh_values, drivingFrame(frame), vector(frame.velocity));
            check(wasm.adaptive_speed_reset());
        },
        advance(frame, { targetSpeed, followingTime, minDistance, distance }, dt) {
            check([targetSpeed, followingTime, minDistance, distance, dt].every(Number.isFinite));
            writeVectors(wasm, wasm.mesh_values, drivingFrame(frame), vector(frame.velocity));
            const n = wasm.adaptive_speed_advance(targetSpeed, followingTime, minDistance, distance, dt);
            check(n === 2);
            const [output, speed] = geometryResult(wasm, n);
            return { output, speed };
        },
    };
}

// ChPathFollowerACCDriver: PID path steering plus cruise control that keeps a
// time gap. Distances are in metres, the time gap in seconds.
export async function createAccDriver(source, path, options = {}) {
    check(options && typeof options === "object" && !Array.isArray(options) &&
        Object.keys(options).every(k => ["closed", "rear", "lookahead", "steeringGains", "steeringJson", "speedGains",
            "targetSpeed", "followingTime", "minDistance", "distance"].includes(k)));
    const { closed = false, rear = false, lookahead = 5, steeringGains = [0.5, 0, 0], steeringJson, speedGains = [0.4, 0, 0],
        targetSpeed, followingTime, minDistance, distance } = options;
    check(typeof closed === "boolean" && typeof rear === "boolean");
    check([lookahead, targetSpeed, followingTime, minDistance, distance].every(Number.isFinite));
    check(steeringJson === undefined || (typeof steeringJson === "string" && steeringJson.length > 0 && !steeringJson.includes("\0")));
    // `steeringJson` is the text of a PID steering file: it replaces `steeringGains` and `lookahead`.
    const wasm = await geometryInput(source, steeringJson === undefined ? path : `${steeringJson}\0${path}`);
    check(steeringJson === undefined
        ? wasm.path_steering_init(closed, rear, lookahead, ...vector(steeringGains))
        : wasm.path_steering_init_json(closed, rear));
    check(wasm.acc_driver_init && wasm.acc_driver_init(targetSpeed, followingTime, minDistance, distance, ...vector(speedGains)));
    let current = { targetSpeed, followingTime, minDistance, distance };
    return {
        // A value that is left out keeps its current value.
        set({ targetSpeed: t = current.targetSpeed, followingTime: g = current.followingTime,
            minDistance: m = current.minDistance, distance: d = current.distance }) {
            check([t, g, m, d].every(Number.isFinite) && wasm.acc_driver_set(t, g, m, d));
            current = { targetSpeed: t, followingTime: g, minDistance: m, distance: d };
        },
        reset(frame) {
            writeVectors(wasm, wasm.mesh_values, drivingFrame(frame), vector(frame.velocity));
            check(wasm.acc_driver_reset());
        },
        advance(frame, time, dt) {
            check(Number.isFinite(time) && Number.isFinite(dt));
            writeVectors(wasm, wasm.mesh_values, drivingFrame(frame), vector(frame.velocity));
            return drivingResult(Array.from(geometryResult(wasm, wasm.acc_driver_advance(time, dt))));
        },
    };
}

// ChAIDriver: pedals follow a commanded longitudinal acceleration. The caller
// supplies the steering that CalculateSteering would return.
// `gains` are [Kp, Ki, Kd]. `{ json }` reads the text of an AIDriver file instead (gains,
// throttle threshold and steering map); `synchronize` then takes the steering from the map when
// its last argument is left out.
export async function createAiDriver(source, gains = [0, 0, 0]) {
    const json = gains?.json;
    check(json === undefined || (typeof json === "string" && json.length > 0 && !json.includes("\0")));
    const wasm = json === undefined ? await instantiate(source) : await geometryInput(source, json);
    if (json === undefined) {
        check(wasm.ai_driver_init && wasm.ai_driver_init(...vector(gains)));
    } else {
        check(wasm.ai_driver_init_json && wasm.ai_driver_init_json());
    }
    return {
        synchronize(time, longAcc, frontAngle, rearAngle, steering) {
            if (steering === undefined) {
                check(json !== undefined && [time, longAcc, frontAngle, rearAngle].every(Number.isFinite));
                check(wasm.ai_driver_synchronize_mapped(time, longAcc, frontAngle, rearAngle));
                return;
            }
            check([time, longAcc, frontAngle, rearAngle, steering].every(Number.isFinite));
            check(wasm.ai_driver_synchronize(time, longAcc, frontAngle, rearAngle, steering));
        },
        // Replace the speed PID gains [Kp, Ki, Kd] and the throttle threshold (SetThresholdThrottle).
        configure(newGains, threshold) {
            check(Number.isFinite(threshold) && wasm.ai_driver_configure(...vector(newGains), threshold));
        },
        reset() { check(wasm.ai_driver_reset()); },
        advance(frame, dt) {
            check(Number.isFinite(dt));
            writeVectors(wasm, wasm.mesh_values, drivingFrame(frame), vector(frame.velocity));
            const d = geometryResult(wasm, wasm.ai_driver_advance(dt));
            return { inputs: { steering: d[0], throttle: d[1], brake: d[2] }, targetSpeed: d[3] };
        },
    };
}

// ChHumanDriver. `json` is an optional HumanController.json text. The chassis
// frame has no velocity; pass the speed and the world acceleration instead.
export async function createHumanDriver(source, path, options = {}) {
    check(options && typeof options === "object" && !Array.isArray(options) &&
        Object.keys(options).every(k => ["closed", "json", "roadWidth", "maxWheelAngle", "axleSpace"].includes(k)));
    const { closed = false, json, roadWidth = 5, maxWheelAngle, axleSpace = 2.5 } = options;
    check(typeof closed === "boolean" && [roadWidth, maxWheelAngle, axleSpace].every(Number.isFinite));
    check(json === undefined || (typeof json === "string" && json.length > 0 && !json.includes("\0")));
    const wasm = await geometryInput(source, json === undefined ? path : `${json}\0${path}`);
    check(wasm.human_driver_init && wasm.human_driver_init(closed, json !== undefined, roadWidth, maxWheelAngle, axleSpace));
    const set = (which, a, b = 0, c = 0) => check([a, b, c].every(Number.isFinite) && wasm.human_driver_set(which, a, b, c));
    return {
        setPreviewTime: t => set(0, t),
        setLateralGains: (klat, kug) => set(1, klat, kug),
        setLongitudinalGains: (klong, kplus, kminus) => set(2, klong, kplus, kminus),
        setSpeedRange: (u0, umax) => set(3, u0, umax),
        advance(frame, speed, acceleration, dt) {
            check(Number.isFinite(speed) && Number.isFinite(dt));
            writeVectors(wasm, wasm.mesh_values, drivingFrame(frame));
            const d = Array.from(geometryResult(wasm, wasm.human_driver_advance(speed, ...vector(acceleration), dt)));
            return { inputs: { steering: d[0], throttle: d[1], brake: d[2] }, sentinel: d.slice(3, 6), target: d.slice(6, 9) };
        },
        statistics: () => Object.fromEntries(["distance", "averageSpeed", "maxSpeed", "minSpeed", "maxLateralAcceleration",
            "minLateralAcceleration"].map((name, i) => [name, wasm.human_driver_statistic(i)])),
    };
}

// Configure an initial motor system without constructing a simulation. The
// nested solver and optional sibling HHT use their standalone archive formats.
// C++ non-PSOR readers need the registered upcasts shown in archive-settings.sh.
export async function loadSystemSettingsArchive(source, text) {
    const bytes = systemArchiveBytes(text);
    const wasm = await instantiate(source);
    writeBytes(wasm, bytes);
    check(typeof wasm.system_settings_read === "function" && wasm.system_settings_read());
    const json = size => {
        check(size > 0);
        return new TextDecoder().decode(new Uint8Array(wasm.memory.buffer, wasm.mesh_text() >>> 0, size));
    };
    return {
        toJson: () => json(wasm.system_settings_write()),
        smc: () => smcResult(wasm, wasm.system_settings_smc()),
        setSmc(options) {
            check(wasm.system_settings_set_smc(...smcParameters(options)));
        },
        solverJson: () => json(wasm.system_settings_solver()),
        timestepperJson() {
            const n = wasm.system_settings_timestepper();
            return n ? json(n) : null;
        },
        setSolver(text) {
            writeBytes(wasm, systemArchiveBytes(text));
            check(wasm.system_settings_set_solver());
        },
        setTimestepper(text) {
            writeBytes(wasm, systemArchiveBytes(text));
            check(wasm.system_settings_set_timestepper());
        },
    };
}

// A library owns its constructor aliases and shared scalar function identities.
// Each JSON document has a "function" root. Explicit [externalID, existingName]
// bindings share objects between documents. Omitting bindings exports a copy.
export async function createFunctionLibrary(source) {
    const wasm = await instantiate(source);
    check(typeof wasm.function_library === "function");
    function name(value) {
        check(typeof value === "string" && /^[a-zA-Z0-9_.-]{1,128}$/.test(value));
        return value;
    }
    function bindings(entries) {
        check(Array.isArray(entries) && entries.length <= 4096);
        const fields = [];
        for (const entry of entries) {
            check(Array.isArray(entry) && entry.length === 2);
            const [id, target] = entry;
            check(Number.isInteger(id) && id > 0 && id <= 0xffffffff);
            fields.push(String(id), name(target));
        }
        return fields;
    }
    function run(fields, x, y) {
        check(Number.isFinite(x) && Number.isFinite(y));
        writeText(wasm, fields.join("\0"));
        const result = wasm.function_library(x, y);
        check(result > 0);
        return result;
    }
    function text(fields) {
        const size = run(fields, 0, 0);
        return new TextDecoder().decode(new Uint8Array(wasm.memory.buffer, wasm.mesh_text() >>> 0, size));
    }
    return {
        registerClass(alias, tag) { run(["register", name(alias), name(tag)], 0, 0); },
        unregisterClass(alias) {
            writeText(wasm, "unregister\0" + name(alias));
            return Boolean(wasm.function_library(0, 0));
        },
        create(key, tag) { return run(["create", name(key), name(tag)], 0, 0); },
        registeredClass(tag) { return text(["registered", name(tag)]); },
        cast(key, tag) { return run(["cast", name(key), name(tag)], 0, 0); },
        identity(key) { return run(["identity", name(key)], 0, 0); },
        className(key) { return text(["class", name(key)]); },
        alias(key, target, path = []) {
            check(Array.isArray(path) && path.length <= 32);
            let indices = "";
            for (const index of path) {
                check(index === 0 || index === 1);
                indices += index;
            }
            return run(["alias", name(key), name(target), indices], 0, 0);
        },
        compose(key, operation, first, second) {
            return run(["compose", name(key), name(operation), name(first), name(second)], 0, 0);
        },
        setConstant(key, value) { run(["constant", name(key)], value, 0); },
        setRamp(key, intercept, slope) { run(["ramp", name(key)], intercept, slope); },
        sample(key, time) {
            return Array.from(geometryResult(wasm, run(["sample", name(key)], time, 0)));
        },
        load(key, json, external = []) {
            check(typeof json === "string" && json.length > 0 && json.length <= 4 * 1024 * 1024);
            check(!/[\0\uD800-\uDFFF]/u.test(json));
            return run(["load", name(key), json, ...bindings(external)], 0, 0);
        },
        toJson(key, external = []) { return text(["save", name(key), ...bindings(external)]); },
    };
}

// ChVector3f, ChQuaternionf and row-major ChMatrix33f. Unit quaternion
// rotations are caller-supplied. Each result owns its single-precision data.
export async function createSingleMath(source) {
    const wasm = await instantiate(source);
    const call = (op, a, n, b = [], m = 0) => {
        check(a?.length === n && b?.length === m);
        writeVectors(wasm, wasm.mesh_values, a, b);
        const result = geometryResult(wasm, wasm.single_math(op));
        return op === 32 ? result.slice() : Float32Array.from(result);
    };
    function matrix6(op, data, b = [], rows = 6, cols = 6, row = 0, col = 0, columnMajor = false) {
        check([rows, cols, row, col].every(n => Number.isSafeInteger(n) && n >= 0));
        check(rows * cols <= 262144 && row + 6 <= rows && col + 6 <= cols &&
            typeof columnMajor === "boolean" && data?.length === rows * cols);
        check(b?.length === ([0,36,0,36,6][op]));
        writeVectors(wasm, wasm.mesh_values, data, b);
        return Float32Array.from(geometryResult(wasm,
            wasm.single_matrix6(op, rows, cols, row, col, columnMajor)));
    }
    const normalized = values => ({ok: Boolean(values[0]), value: values.slice(1)});
    return {
        readBlock6: (data, rows, cols, row, col, columnMajor = false) =>
            matrix6(0,data,[],rows,cols,row,col,columnMajor),
        writeBlock6: (data, rows, cols, row, col, block, columnMajor = false) =>
            matrix6(1,data,block,rows,cols,row,col,columnMajor),
        transpose6: a => matrix6(2,a),
        multiply6: (a,b) => matrix6(3,a,b),
        transform6: (a,v) => matrix6(4,a,v),
        vector: a => call(0,a,3),
        quaternion: q => call(1,q,4),
        add: (a,b) => call(2,a,3,b,3),
        subtract: (a,b) => call(3,a,3,b,3),
        cross: (a,b) => call(4,a,3,b,3),
        dot: (a,b) => call(5,a,3,b,3)[0],
        normalizeVector: a => normalized(call(6,a,3)),
        normalizeQuaternion: q => normalized(call(7,q,4)),
        multiply: (q,p) => call(8,q,4,p,4),
        rotate: (q,v) => call(9,q,4,v,3),
        rotateBack: (q,v) => call(10,q,4,v,3),
        matrix: q => call(11,q,4),
        transform: (matrix,v) => call(12,matrix,9,v,3),
        planar: a => call(13, a, 2),
        planarAdd: (a,b) => call(14, a, 2, b, 2),
        planarSubtract: (a,b) => call(15, a, 2, b, 2),
        planarMultiply: (a,b) => call(16, a, 2, b, 2),
        planarDot: (a,b) => call(17, a, 2, b, 2)[0],
        normalizePlanar: a => normalized(call(18, a, 2)),
        inverse: frame => call(19, frame, 7),
        compose: (a,b) => call(20, a, 7, b, 7),
        relative: (a,b) => call(21, a, 7, b, 7),
        transformPoint: (a,v) => call(22, a, 7, v, 3),
        inverseTransformPoint: (a,v) => call(23, a, 7, v, 3),
        transformDirection: (a,v) => call(24, a, 7, v, 3),
        inverseTransformDirection: (a,v) => call(25, a, 7, v, 3),
        transformWrench: (a,w) => call(26, a, 7, w, 6),
        inverseTransformWrench: (a,w) => call(27, a, 7, w, 6),
        integerMask: a => Array.from(a?.length === 2 ? call(30, a, 2) : call(31, a, 3), Boolean),
        scaleInteger: (v,s) => call(32, v, 3, [s], 1),
    };
}

// A uniform circular cable with consecutive ANCF elements, initially at rest.
// Slopes are world derivatives with respect to material distance. A fixed
// node holds both its position and its slope. All loads are in world axes.
export async function createAncfCable(source, options) {
    check(options && typeof options === "object");
    const {nodes, diameter, density, young, damping = 0, ...unknown} = options;
    check(Object.keys(unknown).length === 0);
    check(Array.isArray(nodes) && nodes.length >= 2 && nodes.length <= 512);
    const count = nodes.length;
    const input = [diameter, density, young, damping];
    for (let i = 0; i < count; ++i) {
        const node = nodes[i];
        check(node && typeof node === "object");
        const {position, slope, fixed = false, ...other} = node;
        check(Object.keys(other).length === 0 && typeof fixed === "boolean");
        input.push(...vector(position), ...vector(slope), +fixed);
    }
    const wasm = await instantiate(source);
    check(typeof wasm.ancf_cable_init === "function");
    writeVectors(wasm, wasm.mesh_values, input);
    check(wasm.ancf_cable_init());
    function state() {
        const data = geometryResult(wasm, wasm.ancf_cable_state());
        check(data.length === 1 + 18 * count);
        const xyz = start => Array.from(data.subarray(start, start + 3));
        return {
            time: data[0],
            nodes: Array.from({length: count}, (_, i) => {
                const k = 1 + i * 18;
                return {
                    position: xyz(k), slope: xyz(k + 3), velocity: xyz(k + 6),
                    slopeRate: xyz(k + 9), reaction: xyz(k + 12), slopeReaction: xyz(k + 15),
                };
            }),
        };
    }
    return {
        state,
        step(dt, gravity = [0, 0, -9.81], forces = []) {
            check(Number.isFinite(dt) && Array.isArray(forces));
            const n = forces.length;
            check(n === 0 || n === count);
            const data = vector(gravity);
            for (let i = 0; i < n; ++i) data.push(...vector(forces[i]));
            writeVectors(wasm, wasm.mesh_values, data);
            check(wasm.ancf_cable_step(dt));
            return state();
        },
    };
}

// Solid spheres with Coulomb sliding and prescribed or free box motion.
// Angular velocities are world vectors about the translating center.
// Set dynamicBox instead of boxes for one finite-mass box. The signed
// inertiaXY entries (XY, XZ, YZ) and diagonal inertia use local axes.
// The dynamic box is reported in boxes[0], including both velocities.
// For 1–64 free boxes with optional spheres, use dynamicBoxes instead.
// The step adds boxContacts with indices [a,b] and world witnesses in
// that order. The normal points from a to b. Both impulses act on b.
// Omit resistance to disable direct torques. With resistance enabled,
// Chrono's zero spinning coefficient leaves the twist impulse unclamped.
// Contacts use the incoming pose. Box orientation maps local axes to world.
export async function createMulticoreSliding(source, {
    spheres, boxes = [], dynamicBox, dynamicBoxes, gravity = [0, 0, -9.81], envelope = .01, recoverySpeed = 10000,
    friction = .4, tolerance = .001, normalIterations = 100, iterations = 100, partitions = 1, resistance,
} = {}) {
    const assembly = dynamicBoxes !== undefined;
    const dynamic = assembly || dynamicBox !== undefined;
    if (assembly && spheres === undefined) spheres = [];
    check(Array.isArray(spheres) && (assembly || spheres.length > 0) && spheres.length <= 4096);
    check(Array.isArray(boxes) && boxes.length <= 64);
    if (dynamic) {
        check(boxes.length === 0 && (!assembly || dynamicBox === undefined));
        boxes = assembly ? dynamicBoxes : [dynamicBox];
        check(Array.isArray(boxes) && boxes.length > 0 && boxes.length <= 64);
    }
    check(Number.isFinite(envelope) && envelope >= 0 && Number.isFinite(recoverySpeed));
    check(Number.isFinite(friction) && friction >= 0 && Number.isFinite(Math.fround(friction)));
    check(Number.isFinite(tolerance) && tolerance >= 0);
    check(Number.isInteger(normalIterations) && normalIterations >= 0 && normalIterations <= 1024);
    check(Number.isInteger(iterations) && iterations > 0 && iterations <= 1024);
    check(Number.isInteger(partitions) && partitions > 0 && partitions <= 8);
    const count = spheres.length, wallCount = boxes.length, spin = 7 + count * 11;
    const base = spin + 2 + 3 * wallCount;
    const data = new Float64Array(base + wallCount * (dynamic ? 20 : 13));
    data.set([...vector(gravity), envelope, recoverySpeed, friction, tolerance]);
    let spinIterations = 0;
    if (resistance !== undefined) {
        check(resistance !== null && typeof resistance === "object");
        const { rolling, spinning, iterations: passes = 100 } = resistance;
        check([rolling, spinning].every(x => Number.isFinite(x) && x >= 0 && Number.isFinite(Math.fround(x))));
        check(Number.isInteger(passes) && passes >= 1 && passes <= 1024);
        data.set([rolling, spinning], spin);
        spinIterations = passes;
    }
    for (let i = 0; i < count; ++i) {
        check(spheres[i] != null);
        const { position, velocity = [0, 0, 0], angularVelocity = [0, 0, 0], radius, mass } = spheres[i];
        check([radius, mass].every(x => Number.isFinite(x) && x > 0));
        data.set([...vector(position), ...vector(velocity), ...vector(angularVelocity), radius, mass], 7 + i * 11);
    }
    for (let i = 0; i < wallCount; ++i) {
        check(boxes[i] != null);
        if (dynamic) {
            const { mass, inertia, inertiaXY = [0, 0, 0] } = boxes[i];
            const diagonal = vector(inertia);
            check(Number.isFinite(mass) && mass > 0 && diagonal.every(x => x > 0));
            data.set([mass, ...diagonal, ...vector(inertiaXY)], base + 13 * wallCount + 7 * i);
        }
        const { center, half, orientation = [1, 0, 0, 0], velocity = [0, 0, 0], angularVelocity = [0, 0, 0] } = boxes[i];
        data.set(vector(angularVelocity), spin + 2 + i * 3);
        const h = vector(half), q = quaternionTuple(orientation, 4);
        check(h.every(x => x > 0) && q.every(Number.isFinite) && Math.hypot(...q) >= 2 ** -1022);
        data.set([...vector(center), ...h, ...q, ...vector(velocity)], base + i * 13);
    }
    const wasm = await instantiate(source);
    const xyz = (a, i) => Array.from(a.subarray(i, i + 3));
    const state = () => ({
        spheres: Array.from({ length: count }, (_, i) => {
            const k = 7 + i * 11;
            return { position: xyz(data, k), velocity: xyz(data, k + 3), angularVelocity: xyz(data, k + 6) };
        }),
        boxes: Array.from({ length: wallCount }, (_, i) => {
            const k = base + i * 13;
            const box = { center: xyz(data, k), orientation: Array.from(data.subarray(k + 6, k + 10)) };
            if (dynamic) {
                box.velocity = xyz(data, k + 10);
                box.angularVelocity = xyz(data, spin + 2 + 3 * i);
            }
            return box;
        }),
    });
    return {
        state,
        step(dt) {
            check(Number.isFinite(dt) && dt > 0);
            writeVectors(wasm, wasm.mesh_values, data);
            const advance = assembly ? wasm.multicore_assembly_step
                : dynamic ? wasm.multicore_dynamic_step : wasm.multicore_rotating_step;
            const out = geometryResult(wasm, advance(count, dt, normalIterations, iterations, spinIterations, partitions));
            const header = assembly ? 5 : 4;
            const start = header + count * 9;
            const stride = dynamic ? 13 : 7;
            const contacts = [], boxContacts = [];
            const firstBox = start + stride * wallCount;
            const firstContact = firstBox + (assembly ? 19 * out[4] : 0);
            for (let k = firstBox; k < firstContact; k += 19) {
                boxContacts.push({
                    boxes: [out[k], out[k + 1]], gap: out[k + 2], normalImpulse: out[k + 3],
                    points: [xyz(out, k + 4), xyz(out, k + 7)], normal: xyz(out, k + 10),
                    impulse: xyz(out, k + 13), angularImpulse: xyz(out, k + 16),
                });
            }
            for (let k = firstContact; k < out.length; k += 13) {
                const other = out[k + 1];
                contacts.push({
                    sphere: out[k], partner: other < 0 ? { box: -1 - other } : { sphere: other },
                    normal: xyz(out, k + 2), gap: out[k + 5], normalImpulse: out[k + 6], impulse: xyz(out, k + 7),
                    angularImpulse: xyz(out, k + 10),
                });
            }
            for (let i = 0; i < count; ++i)
                data.set(out.subarray(header + 9 * i, header + 9 * (i + 1)), 7 + 11 * i);
            for (let i = 0; i < wallCount; ++i) {
                const k = start + i * stride;
                data.set(out.subarray(k, k + 3), base + 13 * i);
                data.set(out.subarray(k + 3, k + 7), base + 13 * i + 6);
                if (dynamic) {
                    data.set(out.subarray(k + 7, k + 10), base + 10 + i * 13);
                    data.set(out.subarray(k + 10, k + 13), spin + 2 + i * 3);
                }
            }
            const result = { ...state(), contacts, iterations: [out[0], out[1]], residual: out[2], spinningIterations: out[3] };
            if (assembly) result.boxContacts = boxContacts;
            return result;
        },
    };
}

// Corotating straight Euler beam. Supply diameter or both widthY and widthZ.
// Positions, velocities and forces are in world coordinates. Spin and torque
// use each node's local material frame. Clamps are zero-based node indices.
export async function createEulerBeam(source, options) {
    return eulerBeam(source, options, false);
}

// Direct axial, torsion and bending rigidities plus mass properties.
// polarInertiaPerLength refers to the mass center. Offsets are [y,z]
// in beam axes and rotation is about the beam's X axis, in radians.
// Optional transverseInertiaPerLength [Jyy, Jzz, Jyz] selects the Rayleigh
// beam with physical COM moments and zero artificial transverse inertia.
export async function createGenericEulerBeam(source, options) {
    return eulerBeam(source, options, true);
}

function eulerProperties(input, generic) {
    const {alpha = 0, beta = .01, rotation = 0, centroid = [0, 0], shearCenter = [0, 0], ...section} = input;
    function yz(p) {
        check((Array.isArray(p) || ArrayBuffer.isView(p)) && p.length === 2);
        return [p[0], p[1]];
    }
    const offsets = [rotation, ...yz(centroid), ...yz(shearCenter)];
    const advanced = generic || offsets.some(x => x !== 0);
    let params;
    let inertia = [];
    if (generic) {
        const {ea, gj, eiy, eiz, massPerLength, polarInertiaPerLength, massCenter = [0, 0],
            transverseInertiaPerLength, ...other} = section;
        check(Object.keys(other).length === 0);
        if (transverseInertiaPerLength !== undefined) inertia = vector(transverseInertiaPerLength);
        params = [inertia.length ? 3 : 2, ea, gj, eiy, eiz, massPerLength, polarInertiaPerLength, ...yz(massCenter)];
    } else {
        const {diameter, widthY, widthZ, young, shear, density, ...other} = section;
        check(Object.keys(other).length === 0);
        const circle = diameter !== undefined;
        check(!circle || (widthY === undefined && widthZ === undefined));
        const shape = circle ? [0, diameter, 0] : [1, widthY, widthZ];
        params = [...shape, density, young, shear];
    }
    return {advanced, offsets, params: [...params, alpha, beta, ...inertia]};
}

// Build an assembly from independent nodal frames and indexed two-node
// members. All six degrees of freedom are shared at coincident node IDs.
// Each member supplies {nodes: [a, b], up, section}. Use ea, gj, eiy, eiz
// in section for a generic member or specify a homogeneous cross section.
// A hinge joins two nodes at the specified initial world position.
// Without a position the two node origins must coincide. The initial
// joint rotation is in world axes, with relative rotation free about Z.
export async function createEulerFrame(source, options) {
    check(options && typeof options === "object");
    const {nodes, members, fixed = [], hinges = [], ...other} = options;
    check(Object.keys(other).length === 0);
    check(Array.isArray(nodes) && nodes.length >= 2 && nodes.length <= 512);
    check(Array.isArray(members) && members.length > 0 && members.length <= 2048);
    check(Array.isArray(fixed) && fixed.length <= nodes.length);
    const data = [];
    for (const node of nodes) {
        check(node && typeof node === "object");
        const {position, rotation = [1, 0, 0, 0], ...unknown} = node;
        check(Object.keys(unknown).length === 0 && rotation?.length === 4);
        data.push(...vector(position), rotation[0], rotation[1], rotation[2], rotation[3]);
    }
    for (const member of members) {
        check(member && typeof member === "object");
        const {nodes: ids, up, section, ...unknown} = member;
        check(Object.keys(unknown).length === 0 && section && typeof section === "object");
        check((Array.isArray(ids) || ArrayBuffer.isView(ids)) && ids.length === 2);
        const {offsets, params} = eulerProperties(section, section.ea !== undefined);
        data.push(ids[0], ids[1], ...vector(up), ...offsets, ...params);
    }
    check(Array.isArray(hinges) && hinges.length < nodes.length);
    const offset = hinges.some(joint => joint?.position !== undefined);
    for (const joint of hinges) {
        check(joint && typeof joint === "object");
        const {nodes: ids, position, rotation = [1, 0, 0, 0], ...unknown} = joint;
        check(Object.keys(unknown).length === 0);
        check((Array.isArray(ids) || ArrayBuffer.isView(ids)) && ids.length === 2);
        check((Array.isArray(rotation) || ArrayBuffer.isView(rotation)) && rotation.length === 4);
        data.push(ids[0], ids[1], rotation[0], rotation[1], rotation[2], rotation[3]);
        if (offset) {
            if (position === undefined) data.push(0);
            else data.push(1, ...vector(position));
        }
    }
    const wasm = await instantiate(source);
    const init = offset ? wasm.euler_frame_init_offset :
        hinges.length ? wasm.euler_frame_init_hinged : wasm.euler_frame_init;
    check(typeof init === "function");
    writeVectors(wasm, wasm.mesh_values, data, fixed);
    check(init(nodes.length, members.length, hinges.length));
    return eulerMotion(wasm, nodes.length, members.length, hinges.length);
}

async function eulerBeam(source, options, generic) {
    check(options && typeof options === "object");
    const {start, end, up, elements, fixed = [], ...section} = options;
    check(Number.isInteger(elements) && elements > 0 && elements <= 511);
    const count = elements + 1;
    check(Array.isArray(fixed) && fixed.length <= count);
    const {advanced, offsets, params} = eulerProperties(section, generic);
    const wasm = await instantiate(source);
    const init = advanced ? wasm.euler_beam_offset_init : wasm.euler_beam_init;
    check(typeof init === "function");
    writeVectors(wasm, wasm.mesh_values, vector(start), vector(end), vector(up),
        [elements], advanced ? offsets : [], params, fixed);
    check(init());
    return eulerMotion(wasm, count, elements);
}

function eulerMotion(wasm, count, elements, hinges = 0) {
    const memberFlags = ["corotate", "geometricStiffness", "symmetricStiffness", "numericalTangent"];
    function state() {
        const data = geometryResult(wasm, wasm.euler_beam_state());
        check(data.length === 1 + 19 * count + 12 * elements);
        let i = 1;
        const xyz = () => [data[i++], data[i++], data[i++]];
        const load = () => ({force: xyz(), torque: xyz()});
        const nodes = Array.from({length: count}, () => ({
            position: xyz(), rotation: [data[i++], ...xyz()], velocity: xyz(),
            spin: xyz(), reaction: load(),
        }));
        const internalForces = Array.from({length: elements}, () => [load(), load()]);
        return {time: data[0], nodes, internalForces};
    }
    function location(element, eta) {
        check(Number.isInteger(element) && element >= 0 && element < elements);
        check(Number.isFinite(eta) && eta >= -1 && eta <= 1);
    }
    function wrench(load) {
        check(load && typeof load === "object" && !Array.isArray(load));
        const {force = [0, 0, 0], torque = [0, 0, 0], ...rest} = load;
        check(Object.keys(rest).length === 0);
        return [...vector(force), ...vector(torque)];
    }
    function project(element, eta, load, distributed) {
        location(element, eta);
        check(typeof wasm.euler_beam_load === "function");
        writeVectors(wasm, wasm.mesh_values, wrench(load));
        const data = geometryResult(wasm, wasm.euler_beam_load(element, eta, distributed));
        check(data.length === 12);
        return [0, 6].map(i => ({
            force: Array.from(data.subarray(i, i+3)), torque: Array.from(data.subarray(i+3, i+6)),
        }));
    }
    function advance(dt, supports, gravity, loads) {
        beamStepInput(wasm, count, dt, supports, gravity, loads, wrench);
        if (supports.length) {
            check(typeof wasm.euler_beam_step_supported === "function");
            check(wasm.euler_beam_step_supported(dt, supports.length));
        } else {
            check(wasm.euler_beam_step(dt));
        }
        return state();
    }
    return {
        state,
        // A relative to B, with the world reaction on B at the joint origin.
        hinge(index) {
            check(Number.isInteger(index) && index >= 0 && index < hinges);
            check(typeof wasm.euler_hinge === "function");
            const data = geometryResult(wasm, wasm.euler_hinge(index));
            check(data.length === 9);
            return {angle: data[0], speed: data[1], acceleration: data[2],
                force: Array.from(data.subarray(3, 6)), torque: Array.from(data.subarray(6, 9))};
        },
        // Replace the spring law without resetting the angle or stiff mode.
        // An empty object removes the torque.
        setHingeSpring(index, law) {
            check(Number.isInteger(index) && index >= 0 && index < hinges);
            check(law && typeof law === "object" && !Array.isArray(law) && !ArrayBuffer.isView(law));
            const {stiffness = 0, damping = 0, restAngle = 0, actuatorTorque = 0, ...other} = law;
            const values = [stiffness, damping, restAngle, actuatorTorque];
            check(Object.keys(other).length === 0 && values.every(Number.isFinite));
            check(typeof wasm.euler_set_hinge_spring === "function");
            check(wasm.euler_set_hinge_spring(index, ...values));
        },
        // RSDA angle and speed are B relative to A. Torque acts on B
        // along the reported world axis, separately from hinge reactions.
        hingeSpring(index) {
            check(Number.isInteger(index) && index >= 0 && index < hinges);
            check(typeof wasm.euler_hinge_spring === "function");
            const data = geometryResult(wasm, wasm.euler_hinge_spring(index));
            check(data.length === 11);
            const [stiffness, damping, restAngle, actuatorTorque, angle, deformation, speed, torque] = data;
            return {law: {stiffness, damping, restAngle, actuatorTorque},
                angle, deformation, speed, torque, axis: Array.from(data.subarray(8))};
        },
        setHingeSpringStiff(index, stiff) {
            check(Number.isInteger(index) && index >= 0 && index < hinges);
            check(typeof stiff === "boolean" && typeof wasm.euler_set_hinge_spring_stiff === "function");
            check(wasm.euler_set_hinge_spring_stiff(index, Number(stiff)));
        },
        hingeSpringStiff(index) {
            check(Number.isInteger(index) && index >= 0 && index < hinges);
            check(typeof wasm.euler_hinge_spring_stiff === "function");
            const flag = wasm.euler_hinge_spring_stiff(index);
            check(flag === 0 || flag === 1);
            return flag === 1;
        },
        // KRM signs. Local rotation and spin components in Axyz, Bxyz order.
        hingeSpringJacobians(index) {
            check(Number.isInteger(index) && index >= 0 && index < hinges);
            check(typeof wasm.euler_hinge_spring_jacobians === "function");
            const data = geometryResult(wasm, wasm.euler_hinge_spring_jacobians(index));
            check(data.length === 72);
            const block = k => Array.from({length: 6}, (_, i) =>
                Array.from(data.subarray(k + 6*i, k + 6*i + 6)));
            return {stiffness: block(0), damping: block(36)};
        },
        // Each result gives the current pivot position on that side and
        // the force and torque at the node origin, all in world axes.
        hingeEnds(index) {
            check(Number.isInteger(index) && index >= 0 && index < hinges);
            check(typeof wasm.euler_hinge_ends === "function");
            const data = geometryResult(wasm, wasm.euler_hinge_ends(index));
            check(data.length === 18);
            const xyz = i => Array.from(data.subarray(i, i + 3));
            return [0, 9].map(i => ({position: xyz(i), force: xyz(i+3), torque: xyz(i+6)}));
        },
        // Replace all controls on one element. {} restores defaults.
        // Numerical differentiation overrides both stiffness switches.
        setMemberOptions(element, options) {
            location(element, 0);
            check(typeof wasm.euler_set_member_options === "function");
            check(options && typeof options === "object" && !Array.isArray(options)
                && !ArrayBuffer.isView(options));
            let flags = 3;
            for (const [name, value] of Object.entries(options)) {
                const index = memberFlags.indexOf(name);
                check(index !== -1 && typeof value === "boolean");
                flags = value ? flags | (1 << index) : flags & ~(1 << index);
            }
            check(wasm.euler_set_member_options(element, flags));
        },
        memberOptions(element) {
            location(element, 0);
            check(typeof wasm.euler_member_options === "function");
            const flags = wasm.euler_member_options(element);
            check(Number.isInteger(flags) && flags >= 0 && flags <= 15);
            return Object.fromEntries(memberFlags.map((name, i) => [name, Boolean(flags & (1 << i))]));
        },
        // 12x12 M + dt R + dt² K, world translation then local rotation per end.
        memberTangent(element, dt) {
            location(element, 0);
            check(Number.isFinite(dt) && dt > 0 && typeof wasm.euler_member_tangent === "function");
            const data = geometryResult(wasm, wasm.euler_member_tangent(element, dt));
            check(data.length === 144);
            return Array.from({length: 12}, (_, i) => Array.from(data.subarray(12*i, 12*i+12)));
        },
        memberFrames(element) {
            location(element, 0);
            check(typeof wasm.euler_member_frames === "function");
            const data = geometryResult(wasm, wasm.euler_member_frames(element));
            check(data.length === 18);
            const q = i => Array.from(data.subarray(i, i + 4));
            return {nodes: [data[0], data[1]], ends: [q(2), q(6)], reference: q(10), current: q(14)};
        },
        // Pose is in world axes. Other fields use the corotating element axes.
        station(element, eta) {
            location(element, eta);
            check(typeof wasm.euler_beam_station === "function");
            const data = geometryResult(wasm, wasm.euler_beam_station(element, eta));
            check(data.length === 19);
            const xyz = i => Array.from(data.subarray(i, i+3));
            return {displacement: xyz(0), rotationVector: xyz(3), position: xyz(6),
                rotation: Array.from(data.subarray(9, 13)), force: xyz(13), torque: xyz(16)};
        },
        // Both loaders return the two equivalent nodal loads without stepping.
        // Chrono projects the components directly, without a frame rotation.
        pointLoad(element, eta, load) { return project(element, eta, load, 0); },
        distributedLoad(element, perUnitLength) { return project(element, 0, perUnitLength, 1); },
        step(dt, gravity = [0, 0, -9.81], loads = []) {
            return advance(dt, [], gravity, loads);
        },
        // One step of prescribed world velocity and local spin. A clamp
        // omitted from the command list stops at its current position.
        stepWithSupports(dt, supports, gravity = [0, 0, -9.81], loads = []) {
            return advance(dt, supports, gravity, loads);
        },
        supportPower(node) {
            check(Number.isInteger(node) && node >= 0 && node < count);
            check(typeof wasm.euler_support_power === "function");
            const power = wasm.euler_support_power(node);
            check(Number.isFinite(power));
            return power;
        },
    };
}

// Flat XYZ positions in the XY plane, up to 4096 points. No welding.
async function delaunayInput(source, positions) {
    check((Array.isArray(positions) || ArrayBuffer.isView(positions)) &&
        positions.length % 3 === 0 && positions.length <= 3 * 4096);
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, positions);
    return wasm;
}

// Ordered raw Chrono faces, including valid empty results.
export async function bowyerWatson(source, positions) {
    const wasm = await delaunayInput(source, positions);
    return Uint32Array.from(geometryResult(wasm, wasm.surface_bowyer_watson()).subarray(1));
}

// ConnectedAsset-compatible XY surface. The default preserves Chrono's
// absolute tolerances. completeHull verifies all points and the convex
// boundary, with normalized predicates and bounded supertriangle expansion.
export async function delaunay2D(source, positions, {completeHull = false} = {}) {
    check(typeof completeHull === "boolean");
    const wasm = await delaunayInput(source, positions);
    const data = geometryResult(wasm, wasm.surface_delaunay(completeHull));
    const mesh = surfaceData(data);
    return {
        mesh, normals: mesh.normals.slice(), normalIndices: Int32Array.from(data.subarray(-mesh.indices.length)),
        uv: new Float64Array(), uvIndices: new Int32Array(),
    };
}

function closestWitness(data, offset) {
    return { point: data.slice(offset, offset+3), distance: data[offset+3],
        weights: data.slice(offset+4, offset+7) };
}

// The signed height and unclamped coordinates refer to the infinite plane.
// The closest point and its three weights refer to the closed triangle.
export async function triangleQuery(source, vertices, point) {
    check(Array.isArray(vertices) && vertices.length === 3);
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, ...vertices.map(vector));
    const data = geometryResult(wasm, wasm.triangle_query(...vector(point)));
    return {
        bounds: { min: data.slice(0,3), max: data.slice(3,6) },
        barycenter: data.slice(6,9), area: data[9], degenerate: Boolean(data[10]),
        normal: data[11] ? data.slice(12,15) : null,
        plane: data[11] ? { height: data[15], uv: data.slice(16,18),
            inside: Boolean(data[18]), point: data.slice(19,22) } : null,
        closest: closestWitness(data, 22),
    };
}

// Mesh-local coordinates. Refit takes a flat XYZ array in the original order.
export async function createSurfaceIndex(source, mesh) {
    const { wasm, nv, nt } = await connectedInput(source, mesh);
    check(wasm.surface_index(nv, nt));
    return {
        closest(point) {
            const data = geometryResult(wasm, wasm.surface_nearest(...vector(point)));
            return { face: data[0], closest: closestWitness(data, 1) };
        },
        refit(positions) {
            check((Array.isArray(positions) || ArrayBuffer.isView(positions)) && positions.length === nv*3);
            writeVectors(wasm, wasm.mesh_values, positions);
            check(wasm.surface_refit());
        },
    };
}

// Keep channel seams, per-face material IDs and postprocessing samples.
// Child marks begin with the requested face, then its neighbor if present.
export function splitConnectedEdge(source, asset, face, edge) {
    return connectedChannels(source,[asset],undefined,false,
        {refine:false, threshold:0, limit:1, matrix:[], ids:[face,edge]});
}

// One pass. Feed the returned asset and marked IDs into subsequent passes.
export async function refineConnectedMesh(source, asset, marked, maxLength,
    { maxSplits = 65536, metric } = {}) {
    check((Array.isArray(marked) || ArrayBuffer.isView(marked)) && marked.length <= 4*65536);
    check(Number.isFinite(maxLength) && maxLength > 0);
    check(Number.isSafeInteger(maxSplits) && maxSplits >= 0 && maxSplits <= 65536);
    check(metric === undefined || (Array.isArray(metric) && metric.length === 3));
    const matrix = metric === undefined ? [] : metric.map(vector);
    return connectedChannels(source,[asset],undefined,false,
        {refine:true, threshold:maxLength, limit:maxSplits, matrix, ids:marked});
}

// Each returned face list refers to original face IDs. A positive tolerance
// welds to the first retained vertex strictly within range. Orient each
// closed component independently and anchor open components by first face.
export async function repairConnectedMesh(source, asset, tolerance,
    {dropCollapsed = false, dropDuplicates = false, orient = false} = {}) {
    check(Number.isFinite(tolerance) && tolerance >= 0);
    check([dropCollapsed,dropDuplicates,orient].every(v => typeof v === "boolean"));
    return connectedChannels(source,[asset],undefined,false,
        {repair:[tolerance,dropCollapsed,dropDuplicates,orient]});
}

// Preserve the original ChCollisionShapeConvexHull point lists and order.
export async function parseConvexHulls(source, text) {
    check(typeof text === "string" && text.length <= 4*1024*1024);
    const wasm = await geometryInput(source, text || "\n");
    const data = geometryResult(wasm, wasm.surface_read_hulls());
    let i = 1;
    return Array.from({length: data[0]}, () => {
        const n = data[i++];
        const bounds = {min:data.slice(i,i+3), max:data.slice(i+3,i+6)};
        i += 6;
        const positions = data.slice(i,i+3*n);
        i += 3*n;
        return {positions, bounds};
    });
}

// Flat XYZ point cloud. Output mesh stays in the original coordinate system.
// Queries refer to the immutable input snapshot, even if output arrays change.
export async function createConvexHull(source, positions, {density = 1} = {}) {
    check((Array.isArray(positions) || ArrayBuffer.isView(positions)) &&
        positions.length >= 12 && positions.length <= 3*4096 && positions.length % 3 === 0);
    check(Number.isFinite(density) && density > 0);
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, positions);
    const data = geometryResult(wasm, wasm.surface_hull(density));
    const i = 5 + 6*data[0] + 3*data[1];
    return {
        mesh: surfaceData(data),
        bounds: {min:data.slice(i,i+3), max:data.slice(i+3,i+6)},
        mass: data[i+6], center: data.slice(i+7,i+10),
        inertia: data.slice(i+10,i+19),
        sourceIds: Uint32Array.from(data.subarray(i+19)),
        support(direction) {
            const id = wasm.surface_hull_support(...vector(direction));
            check(id >= 0);
            return id;
        },
        contains(point, tolerance = 0) {
            check(Number.isFinite(tolerance) && tolerance >= 0);
            const result = wasm.surface_hull_contains(...vector(point), tolerance);
            check(result >= 0);
            return Boolean(result);
        },
    };
}

// Chrono's Bullet hull approximation. Flat or underspecified input may
// produce a finite box. Use createConvexHull for point containment.
export async function bulletConvexHull(source, positions, {density = 1} = {}) {
    check((Array.isArray(positions) || ArrayBuffer.isView(positions)) &&
        positions.length >= 3 && positions.length <= 3*4096 && positions.length % 3 === 0);
    check(Number.isFinite(density) && density > 0);
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, positions);
    const data = geometryResult(wasm, wasm.surface_bullet_hull(density));
    return {
        mesh: surfaceData(data), mass: data.at(-13),
        center: data.slice(-12,-9), inertia: data.slice(-9),
    };
}

// All directions are unit vectors. Segment distances are measured from
// the center. A miss returns null, a tangent hit has equal parameters.
export async function createBulletQueries(source) {
    const wasm = await instantiate(source);
    function query(op, ...inputs) {
        writeVectors(wasm, wasm.mesh_values, ...inputs);
        const count = wasm.bullet_query(op);
        check(count >= 0);
        return count ? geometryResult(wasm, count) : null;
    }
    return {
        pointBox(half, point) {
            const data = query(0, vector(half), vector(point));
            return {point:data.slice(0,3), mask:data[3], inside:Boolean(data[4]), face:data[5]};
        },
        projectLine(origin, direction, point) {
            const data = query(1, vector(origin), vector(direction), vector(point));
            return {point:data.slice(0,3), distance:data[3]};
        },
        linePlane(origin, direction, point, normal, tolerance = 1e-5) {
            const hit = query(2, vector(origin), vector(direction), vector(point), vector(normal), [tolerance]);
            return hit ? hit[0] : null;
        },
        segmentBox(half, center, direction, halfLength, tolerance = 1e-5) {
            return query(3, vector(half), vector(center), vector(direction), [halfLength,tolerance]);
        },
        segmentCylinder(center, direction, halfLength, cylinder, tolerance = 1e-5) {
            return query(4, vector(center), vector(direction), [halfLength], vector(cylinder.center),
                vector(cylinder.axis), [cylinder.halfHeight,cylinder.radius,tolerance]);
        },
    };
}

// Independent corners in flat triangle order. Each returned array is a copy.
// Like ChTriangleMeshSoup, OBJ appends and STL replaces all existing faces.
export async function createTriangleSoup(source, positions = []) {
    const valid = values => Array.isArray(values) || ArrayBuffer.isView(values);
    check(valid(positions) && positions.length % 9 === 0 && positions.length <= 9 * 65536);
    const initial = Array.from(positions);
    const wasm = await instantiate(source);
    if (initial.length) {
        writeVectors(wasm, wasm.mesh_values, initial);
        check(wasm.soup_replace());
    }
    function triangles() {
        const count = wasm.soup_count();
        return count ? geometryResult(wasm, wasm.soup_read(0, count)) : new Float64Array();
    }
    return {
        get count() { return wasm.soup_count(); },
        triangle(i) {
            check(Number.isInteger(i) && i >= 0 && i < wasm.soup_count());
            return geometryResult(wasm, wasm.soup_read(i, 1));
        },
        triangles,
        clone: () => createTriangleSoup(source, triangles()),
        clear: () => wasm.soup_clear(),
        addTriangle(points) {
            check(valid(points) && points.length === 9);
            writeVectors(wasm, wasm.mesh_values, points);
            check(wasm.soup_edit(0, true));
        },
        setTriangle(i, points) {
            check(Number.isInteger(i) && i >= 0 && i < wasm.soup_count());
            check(valid(points) && points.length === 9);
            writeVectors(wasm, wasm.mesh_values, points);
            check(wasm.soup_edit(i, false));
        },
        bounds() {
            const n = wasm.soup_bounds();
            if (!n) return null;
            const data = geometryResult(wasm, n);
            return { min: Array.from(data.slice(0, 3)), max: Array.from(data.slice(3)) };
        },
        loadObj(text) {
            check(typeof text === "string");
            writeSurface(wasm, text);
            check(wasm.soup_load(0));
        },
        loadStl(bytes) {
            writeSurface(wasm, bytes);
            check(wasm.soup_load(1));
        },
        transform(displacement, matrix) {
            check(valid(matrix) && matrix.length === 9);
            writeVectors(wasm, wasm.mesh_values, vector(displacement), matrix);
            check(wasm.soup_transform());
        },
        indexed: () => surfaceData(geometryResult(wasm, wasm.soup_indexed())),
        toArchive() {
            const n = wasm.soup_archive();
            check(n > 0);
            return new TextDecoder().decode(new Uint8Array(wasm.memory.buffer, wasm.surface_bytes() >>> 0, n));
        },
        loadArchive(text) {
            check(typeof text === "string" && text.length <= 4 * 1024 * 1024);
            writeSurface(wasm, text);
            check(wasm.soup_load(2));
        }
    };
}

// One OBJ object, separate vertex and normal offsets, six significant digits.
// Other asset channels remain in memory and are omitted from the OBJ.
export function writeConnectedObj(source, parts) {
    return connectedChannels(source, parts, undefined, false, {wavefront: true});
}

// Build zero-based position and normal buffers. Each build() validates an
// independent snapshot so callers can clear and reuse this instance.
export async function createConnectedMeshBuilder(source) {
    const wasm = await instantiate(source);
    function add(kind, ...data) {
        writeVectors(wasm, wasm.mesh_values, ...data);
        const id = wasm.builder_add(kind);
        check(id >= 0);
        return id;
    }
    return {
        clear: () => wasm.builder_clear(),
        counts() {
            const [vertices, normals, faces] = geometryResult(wasm, wasm.builder_counts());
            return {vertices, normals, faces};
        },
        addVertex: p => add(0, vector(p)),
        addNormal: normal => add(1, vector(normal)),
        addFace(vertices, normals) {
            return add(2, vector(vertices), normals === undefined ? [] : vector(normals));
        },
        addTriangle(points) {
            check((Array.isArray(points) || ArrayBuffer.isView(points)) && points.length === 9);
            return add(3, points);
        },
        build: () => connectedResult(geometryResult(wasm, wasm.builder_snapshot())),
    };
}

// Rounded solids use outer dimensions. Gyration is the XYZ diagonal of
// the centroidal inertia tensor per unit mass in the shape's local frame.
function roundedProperties(wasm, kind, uvw) {
    const data = geometryResult(wasm, wasm.rounded_properties(kind, ...vector(uvw)));
    const xyz = i => Array.from(data.slice(i, i + 3));
    const archive = new TextDecoder().decode(new Uint8Array(wasm.memory.buffer, wasm.surface_bytes() >>> 0, data[23]));
    return {
        ...(data[0] === 0 ? {type: "roundedBox", lengths: xyz(1), point: xyz(20)}
                         : {type: "roundedCylinder", radius: data[1], height: data[2]}),
        sphereRadius: data[4], effectiveRadius: data[5], volume: data[6],
        boundingRadius: data[7], gyration: xyz(8), bounds: {min: xyz(11), max: xyz(14)},
        center: xyz(17), archive,
    };
}

// Point follows ChRoundedBox::Evaluate on the enclosing box.
export async function roundedBoxProperties(source, lengths, sphereRadius, uvw = [0.5, 0.5, 0.5]) {
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, vector(lengths), [sphereRadius]);
    return roundedProperties(wasm, 0, uvw);
}

export async function roundedCylinderProperties(source, radius, height, sphereRadius) {
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, [radius, height, sphereRadius]);
    return roundedProperties(wasm, 1, [0, 0, 0]);
}

export async function readRoundedArchive(source, text, uvw = [0.5, 0.5, 0.5]) {
    check(typeof text === "string" && text.length <= 4096);
    return roundedProperties(await geometryInput(source, text), 2, uvw);
}

// Physical moments use the mass center. chronoGyration and chronoBarycenter
// expose the original getter conventions independently of those values.
function quadricProperties(wasm, kind, options) {
    check(Object.prototype.toString.call(options) === "[object Object]");
    const {segments = 0, bands = 0, ...other} = options;
    check(Object.keys(other).length === 0);
    check([segments, bands].every(n => Number.isInteger(n) && n >= 0 && n <= 65536));
    const data = geometryResult(wasm, wasm.quadric_properties(kind, segments, bands));
    const row = data.subarray(-25);
    const xyz = i => Array.from(row.slice(i, i + 3));
    const archive = new TextDecoder().decode(new Uint8Array(wasm.memory.buffer, wasm.surface_bytes() >>> 0, row[24]));
    return {
        ...(row[0] === 0 ? {type: "cone", radius: row[1], height: row[2]}
                        : {type: "ellipsoid", axes: xyz(1)}),
        gyration: xyz(4), chronoGyration: xyz(7), center: xyz(10), chronoBarycenter: xyz(13),
        bounds: {min: xyz(16), max: xyz(19)}, volume: row[22], boundingRadius: row[23],
        mesh: segments ? surfaceData(data.subarray(0,-25)) : null, archive,
    };
}

// Optional {segments} for the inscribed base polygon. Apex points along +Z.
export async function coneProperties(source, radius, height, options = {}) {
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, [radius, height]);
    return quadricProperties(wasm, 0, options);
}

// Axes are full lengths. Optional {segments,bands} for the latitude mesh.
export async function ellipsoidProperties(source, axes, options = {}) {
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, vector(axes));
    return quadricProperties(wasm, 1, options);
}

export async function readQuadricArchive(source, text, options = {}) {
    check(typeof text === "string" && text.length <= 4096);
    return quadricProperties(await geometryInput(source, text), 2, options);
}

// ChLinePoly uses equal durations per edge and clamps both open and closed
// queries to [0,1]. Mutations remain visible to the curve-distance methods.
function linePolyApi(wasm, count) {
    check(count > 0);
    function index(i) {
        check(Number.isInteger(i) && i >= 0 && i < count);
        return i;
    }
    return Object.assign(splineApi(wasm, undefined, false), {
        type: "LINE_POLY", degree: 1, count,
        isClosed: () => Boolean(wasm.line_poly_closed()),
        setClosed(closed) {
            check(typeof closed === "boolean");
            wasm.line_poly_close(closed);
        },
        point(i) { return Array.from(geometryResult(wasm, wasm.line_poly_point(index(i)))); },
        setPoint(i, point) { check(wasm.line_poly_set(index(i), ...vector(point))); },
        archive() {
            const n = wasm.line_poly_archive();
            check(n > 0);
            return new TextDecoder().decode(new Uint8Array(wasm.memory.buffer, wasm.surface_bytes() >>> 0, n));
        }
    });
}

export async function createLinePoly(source, {points, closed = false}) {
    check(typeof closed === "boolean" && Array.isArray(points) && points.length > 0 && points.length <= 65536);
    const xyz = new Float64Array(3 * points.length);
    for (let i = 0; i < points.length; ++i) xyz.set(vector(points[i]), 3 * i);
    const wasm = await instantiate(source);
    writeVectors(wasm, wasm.mesh_values, xyz);
    return linePolyApi(wasm, wasm.line_poly_new(false, closed));
}

export async function readLinePolyArchive(source, text) {
    check(typeof text === "string" && text.length <= 16 * 1024 * 1024);
    const wasm = await geometryInput(source, text);
    return linePolyApi(wasm, wasm.line_poly_new(true, false));
}

// One tapered Timoshenko FPM element, with local translations then
// rotations per end. Inputs use 6x6 symmetric positive definite matrices
// in rows. Mass is per length in centerline axes. Station strain and
// wrench are evaluated from the 12 local corotated displacement entries.
// A section mass can also be {massPerLength, moments:[Jyy,Jzz,Jyz],
// rotation, firstMoments:[Qy,Qz], center:[Y,Z]}. Optional rotation and offsets
// default to zero. lumpedMass uses that center (zero for matrix input) and
// section.artificialInertia (default .002). The returned mass includes L/2
// for lumping. geometricStiffness is per unit axial tension.
export async function createTaperedTimoshenko(source, definition) {
    const object = value => check(Object.prototype.toString.call(value) === "[object Object]");
    object(definition);
    const {length, sections, integrationPoints = 4, lumpedMass = false, ...unknown} = definition;
    check(!Object.keys(unknown).length && Number.isFinite(length) && length > 0);
    check(Number.isInteger(integrationPoints) && integrationPoints >= 1 && integrationPoints <= 10);
    check(Array.isArray(sections) && sections.length === 2);
    check(typeof lumpedMass === "boolean");
    const wasm = await instantiate(source);
    const initialize = lumpedMass ? wasm.tapered_fpm_lumped : wasm.tapered_fpm;
    check(typeof initialize === "function" && typeof wasm.tapered_station === "function");
    const rows = (data,offset,n,m=n) => Array.from({length:n},
        (_,i) => Array.from(data.subarray(offset+i*m,offset+(i+1)*m)));
    const input = [], lumping = [], massReferences = [];
    for (const section of sections) {
        object(section);
        const {stiffness, mass, rotation = 0, centroid = [0,0], shearCenter = [0,0],
            damping = {}, artificialInertia = .002, ...extra} = section;
        object(damping);
        const {coefficients = [.001,.001,.001,.001], alpha = 0, shearFactor = 1, ...rest} = damping;
        check(!Object.keys(extra).length && !Object.keys(rest).length);
        let law = mass, reference = null;
        if (!Array.isArray(mass)) {
            object(mass);
            const {massPerLength,moments,rotation = 0,firstMoments = [0,0],center = [0,0],...unknown} = mass;
            check(!Object.keys(unknown).length && typeof wasm.tapered_mass_reference === "function");
            const origin = cosseratValues(center,2);
            writeVectors(wasm,wasm.mesh_values,[massPerLength],cosseratValues(moments,3),[rotation],
                cosseratValues(firstMoments,2),origin);
            const result = geometryResult(wasm,wasm.tapered_mass_reference());
            check(result.length === 42);
            law = rows(result,0,6);
            reference = {massPerLength, moments:Array.from(result.subarray(36,39)), rotation:result[39],
                firstMoments:Array.from(result.subarray(40)), center:origin};
        }
        massReferences.push(reference);
        lumping.push(...(reference?.center ?? [0,0]),artificialInertia);
        if (!lumpedMass) check(section.artificialInertia === undefined);
        for (const matrix of [stiffness,law]) {
            check(Array.isArray(matrix) && matrix.length === 6);
            for (const row of matrix) input.push(...cosseratValues(row));
        }
        input.push(rotation, ...cosseratValues(centroid,2), ...cosseratValues(shearCenter,2),
            ...cosseratValues(coefficients,4),alpha,shearFactor);
    }
    writeVectors(wasm,wasm.mesh_values,input,lumpedMass ? lumping : []);
    const matrices = geometryResult(wasm,initialize(length,integrationPoints));
    check(matrices.length === 432);
    const extra = {};
    if (typeof wasm.tapered_averages === "function") {
        const data = geometryResult(wasm,wasm.tapered_averages());
        check(data.length === 180);
        extra.averageStiffness = rows(data,0,6);
        extra.geometricStiffness = rows(data,36,12);
    }
    return {
        length, integrationPoints, lumpedMass, massReferences, ...extra,
        stiffness:rows(matrices,0,12), damping:rows(matrices,144,12), mass:rows(matrices,288,12),
        // Reference poses and current moving frames in node order. Rates
        // are world vectors. End moments are local, forces are world vectors.
        response(reference,nodes,options={}) {
            object(options);
            const {offsets = [[1,0,0,0],[1,0,0,0]], corotate = true, ...unknown} = options;
            check(!Object.keys(unknown).length && typeof corotate === "boolean");
            check([reference,nodes,offsets].every(v => Array.isArray(v) && v.length === 2));
            check(typeof wasm.tapered_response === "function");
            const pose = value => {
                const {p,q,rest} = poseFields(value);
                check(!Object.keys(rest).length);
                return [p,q];
            };
            writeVectors(wasm,wasm.mesh_values,...pose(reference[0]),...pose(reference[1]),
                vehicleRotation(offsets[0]),vehicleRotation(offsets[1]),
                ...motionFields(nodes[0]),...motionFields(nodes[1]),lumping);
            const x = geometryResult(wasm,wasm.tapered_response(+lumpedMass,+corotate));
            check(x.length === 57);
            const field = (i,size=3) => Array.from(x.subarray(i,i+size));
            const load = i => ({force:field(i),torque:field(i+3)});
            return {referenceRotation:field(0,4),rotation:field(4,4),displacement:field(8,12),
                velocity:field(20,12),acceleration:field(32,12),internal:[load(44),load(50)],tension:x[56]};
        },
        station(eta, displacement = Array(12).fill(0)) {
            check(Number.isFinite(eta));
            writeVectors(wasm,wasm.mesh_values,cosseratValues(displacement,12));
            const data = geometryResult(wasm,wasm.tapered_station(eta));
            check(data.length === 270);
            return {
                stiffness:rows(data,0,6), damping:rows(data,36,6), mass:rows(data,72,6),
                shape:rows(data,108,6,12), strainShape:rows(data,180,6,12),
                displacement:Array.from(data.subarray(252,258)),
                strain:Array.from(data.subarray(258,264)),
                wrench:Array.from(data.subarray(264,270)),
            };
        },
    };
}

// A ChLineBezier is open even when its path has an explicit closing segment.
// Its knot bounds can exclude handles and intermediate points.
function lineBezierApi(wasm, mode, closed) {
    const info = geometryResult(wasm, wasm.line_bezier_new(mode, closed));
    return Object.assign(splineApi(wasm, undefined, false), {
        type: "LINE_BEZIER", count: info[0], isClosed: () => false,
        knotBounds: {min: Array.from(info.slice(1,4)), max: Array.from(info.slice(4,7))},
        archive() {
            const length = wasm.line_bezier_archive();
            check(length > 0);
            return new TextDecoder().decode(new Uint8Array(wasm.memory.buffer, wasm.surface_bytes() >>> 0, length));
        }
    });
}

// Each control row is [point,incoming,outgoing], as returned by path.knots().
export async function createLineBezier(source, {knots, closed = false}) {
    check(typeof closed === "boolean" && Array.isArray(knots) && knots.length <= 65536);
    const wasm = await instantiate(source);
    writeBezierKnots(wasm, knots);
    return lineBezierApi(wasm, 2, closed);
}

export async function parseLineBezier(source, text) {
    check(typeof text === "string" && text.length <= 4*1024*1024);
    return lineBezierApi(await geometryInput(source, text), 0, false);
}

export async function readLineBezierArchive(source, text) {
    check(typeof text === "string" && text.length <= 4*1024*1024);
    return lineBezierApi(await geometryInput(source, text), 1, false);
}

// ChGlyphs batches rendered to local Irrlicht vertex channels.
// Vector directions are used directly, as in ChIrrNodeShape::UpdateGlyphs.
export async function createGlyphs(source) {
    const wasm = await instantiate(source);
    return {
        irrlicht({ mode = "point", items, size = .002, vectorScale = .1, zbufferHide = true }) {
            const kind = ["point","vector","frame","tensor"].indexOf(mode);
            check(kind >= 0 && Array.isArray(items) && items.length * [24,3,9,9][kind] <= 65536);
            check(Number.isFinite(size) && size >= 0 && Number.isFinite(vectorScale) && typeof zbufferHide === "boolean");
            const input = [];
            for (const item of items) {
                input.push(...vector(item?.position));
                if (kind < 2) {
                    if (kind === 1) input.push(...vector(item.vector));
                    input.push(...vector(item.color ?? [1,0,0]));
                } else {
                    const rotation = item.rotation ?? [1,0,0,0];
                    check(rotation.length === 4);
                    const q = Array.from(rotation);
                    check(q.length === 4 && q.every(Number.isFinite));
                    input.push(...q);
                    if (kind === 3) input.push(...vector(item.eigenvalues));
                }
            }
            writeVectors(wasm, wasm.mesh_values, input);
            const data = geometryResult(wasm, wasm.glyphs_irrlicht(kind, size, vectorScale, zbufferHide));
            const n = data[0], wireframe = !!data[1];
            return {
                wireframe, lighting: !wireframe, backfaceCulling: !wireframe, zbufferHide: !!data[2],
                bounds: { min: Array.from(data.slice(3,6)), max: Array.from(data.slice(6,9)) },
                positions: Float32Array.from(data.subarray(9,9+3*n)),
                normals: Float32Array.from(data.subarray(9+3*n,9+6*n)),
                uv: Float32Array.from(data.subarray(9+6*n,9+8*n)),
                argb: Uint32Array.from(data.subarray(9+8*n,9+9*n)),
                indices: Uint32Array.from(data.subarray(9+9*n)),
            };
        },
    };
}

// Local ChVisualShapeTriangleMesh buffers. Fixed connectivity preserves the initial
// UVs, flags and bounds. Use currentBounds when culling after a partial update.
export async function createIrrlichtMesh(source) {
    const wasm = await instantiate(source);
    function render(asset, extra, fixed, wire, cull, edit) {
        const { blocks } = connectedBlocks([asset]);
        check(blocks.reduce((n,b)=>n+b.length,extra.length) <= 1<<22);
        writeVectors(wasm, wasm.mesh_values, ...blocks, extra);
        const out = geometryResult(wasm,wasm.surface_irrlicht(fixed,wire,cull,edit));
        let cursor = 1;
        const take = n => {
            const start = cursor;
            cursor += n;
            return out.subarray(start,cursor);
        };
        const bounds = () => ({min:Array.from(take(3)),max:Array.from(take(3))});
        return Array.from({length:out[0]}, () => {
            const [n,ni,f,w,c] = take(5);
            return {
                fixedConnectivity: !!f, wireframe: !!w, lighting: !w, backfaceCulling: !!c,
                bounds: bounds(), currentBounds: bounds(),
                positions: Float32Array.from(take(3*n)), normals: Float32Array.from(take(3*n)),
                uv: Float32Array.from(take(2*n)), argb: Uint32Array.from(take(n)),
                indices: Uint32Array.from(take(ni)),
            };
        });
    }
    return {
        load(asset,{fixedConnectivity=false,wireframe=false,backfaceCulling=false,materials=[]}={}) {
            check([fixedConnectivity,wireframe,backfaceCulling].every(x=>typeof x === "boolean"));
            check(Array.isArray(materials) && materials.length <= 256);
            const rgba = [];
            for (const m of materials) {
                check(m?.length === 4);
                for (let i=0; i<4; i++) rgba.push(m[i]);
            }
            return render(asset,rgba,fixedConnectivity,wireframe,backfaceCulling,false);
        },
        update(asset, modified) {
            check((Array.isArray(modified) || ArrayBuffer.isView(modified)) && modified.length <= 65536);
            return render(asset,modified,true,false,false,true);
        },
    };
}
