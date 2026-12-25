// Rigid loads and six-axis bushings share a 104-double scratch buffer.
// Build each record locally before passing it to Wasm. Query results are copies.
const zero = [0, 0, 0];
const identity = [1, 0, 0, 0];
const zero6 = [0, 0, 0, 0, 0, 0];

function check(condition, name) {
    if (!condition) throw new RangeError(`Invalid ${name}`);
}

function numbers(values, length, name) {
    check(values?.length === length && Array.from(values).every(Number.isFinite), name);
    return values;
}

function matrix(data, offset, values, name) {
    if (values?.length === 6) {
        numbers(values, 6, name);
        for (let i = 0; i < 6; i++) data[offset + 7 * i] = values[i];
    } else {
        data.set(numbers(values, 36, name), offset);
    }
}

export function modulationArgs(modulation) {
    if (typeof modulation === "number") return [0, modulation];
    switch (modulation?.type) {
        case "constant": return [0, modulation.value];
        case "ramp": return [1, modulation.intercept, modulation.slope];
        case "sine": return [2, modulation.amplitude, modulation.frequencyHz,
            modulation.phase ?? 0, modulation.shift ?? 0];
        case "sineStep": return [3, modulation.start, modulation.end, modulation.from, modulation.to];
        default: throw new RangeError("Unknown load modulation");
    }
}

// The first 17 values of the buffer for a load on a body; `id` maps a body to its index.
function bodyLoadRecord(id, body, {
    force, torque, local = false, point = zero, pointLocal = true,
    reaction, modulation = 1, compiledQuirks = false,
} = {}) {
    const isTorque = torque !== undefined;
    check(isTorque !== (force !== undefined), "load (provide exactly one force or torque)");
    check(typeof local === "boolean" && typeof pointLocal === "boolean", "load frame flags");
    check(reaction === undefined || isTorque, "reaction body for force");
    check(typeof compiledQuirks === "boolean" && (!compiledQuirks || reaction !== undefined),
        "compiled quirks (torque pairs only)");
    const args = modulationArgs(modulation);
    check(args.every(Number.isFinite), "load modulation");
    const data = new Float64Array(104);
    data[0] = id(body);
    data.set(numbers(isTorque ? torque : force, 3, "load vector"), 1);
    data[4] = Number(local);
    data[5] = Number(isTorque);
    data.set(numbers(point, 3, "application point"), 6);
    data[9] = Number(pointLocal);
    data[10] = reaction === undefined ? -1 : id(reaction);
    data.set(args, 11);
    data[16] = Number(compiledQuirks);
    return data;
}

// Add a load through the export `add`, which reads the record from the buffer.
// A torque with a reaction body is ChLoadBodyBodyTorque (body is C++ body B, reaction body A). compiledQuirks
// keeps the rotation of the body at this call and turns the torque with R_B(t) R_B0^T as the compiled class does.
export function addBodyLoad(wasm, id, add, body, options) {
    const data = bodyLoadRecord(id, body, options);
    new Float64Array(wasm.memory.buffer, wasm.load_buffer() >>> 0, 104).set(data);
    const handle = add();
    check(handle >= 0, "body load");
    return handle;
}

// `functionHandle` gives the handle of a law of world.functionLaws(), undefined for anything else.
export function loadApi(wasm, id, functionHandle) {
    function buffer() {
        const ptr = wasm.load_buffer() >>> 0;
        return new Float64Array(wasm.memory.buffer, ptr, 104);
    }

    function checkIndex(index, name) {
        check(Number.isInteger(index) && index >= 0 && index <= 0xffffffff, name);
    }

    function setLoad(index, kind, values, local, name) {
        checkIndex(index, "load index");
        check(typeof local === "boolean", "local flag");
        const data = new Float64Array(4);
        data.set(numbers(values, 3, name), 0);
        data[3] = Number(local);
        buffer().set(data);
        check(wasm.load_set(index, kind), name);
    }

    return {
        // See addBodyLoad.
        addLoad: (body, options) => addBodyLoad(wasm, id, wasm.load_add, body, options),

        addBushing(a, b, {
            position = zero, rotation = identity, stiffness = zero6, damping = zero6,
            neutralPosition = zero, neutralRotation = identity, preload = zero6, yieldForce, consistentDamping = false,
            compiledQuirks = false,
        } = {}) {
            check(typeof consistentDamping === "boolean", "consistent damping flag");
            check(typeof compiledQuirks === "boolean", "compiled quirks flag");
            const data = new Float64Array(104);
            data[0] = id(a);
            data[1] = id(b);
            data.set(numbers(position, 3, "bushing position"), 2);
            data.set(numbers(rotation, 4, "bushing rotation"), 5);
            matrix(data, 9, stiffness, "stiffness matrix");
            matrix(data, 45, damping, "damping matrix");
            data.set(numbers(neutralPosition, 3, "neutral position"), 81);
            data.set(numbers(neutralRotation, 4, "neutral rotation"), 84);
            data.set(numbers(preload, 6, "preload"), 88);
            if (yieldForce !== undefined) {
                data[94] = 1;
                data.set(numbers(yieldForce, 3, "yield force"), 95);
            }
            data[98] = Number(consistentDamping);
            // As compiled, Q and the stored wrench at the angular velocity of B (body z) plus 1e-8 rad/s.
            data[99] = Number(compiledQuirks);
            buffer().set(data);
            const handle = wasm.bushing_add();
            check(handle >= 0, "bushing");
            return handle;
        },

        // ChLoadCustomMultiple::ComputeJacobian of a bushing at the current state: q is the generalized force (per body, the
        // world force in N, then the torque in N·m in the body frame), stiffness K = -dQ/dx and damping R = -dQ/dv as
        // 12 rows of 12, by forward differences of 1e-8.
        bushingJacobians(index) {
            check(Number.isInteger(index) && index >= 0 && index <= 0xffffffff, "bushing index");
            const part = (kind, row) => {
                check(wasm.bushing_jacobian(index, kind, row), "bushing index or state");
                return Array.from(buffer().subarray(0, 12));
            };
            const rows = kind => Array.from({ length: 12 }, (_, row) => part(kind, row));
            return { q: part(0, 0), stiffness: rows(1), damping: rows(2) };
        },

        bushingState(index) {
            check(Number.isInteger(index) && index >= 0 && index <= 0xffffffff
                && wasm.bushing_query(index), "bushing index or state");
            const data = buffer();
            const read = (start, end) => Array.from(data.subarray(start, end));
            return {
                displacement: read(0, 6), rate: read(6, 12),
                wrench: read(12, 18), plastic: read(18, 21),
            };
        },

        // A registered ChLoadBodyForce (force, point) or ChLoadBodyTorque (torque): the base vector and its local flag,
        // and value, GetForce or GetTorque: the base times the modulation at the system time (1 on a fixed body).
        bodyLoad(index) {
            checkIndex(index, "load index");
            check(wasm.load_query(index), "load index");
            const d = Array.from(buffer().subarray(0, 12));
            const base = d.slice(1, 4), local = d[4] === 1, value = d.slice(5, 8);
            return d[0] === 1 ? { torque: base, local, value }
                : { force: base, local, value, point: d.slice(8, 11), pointLocal: d[11] === 1 };
        },

        // ChLoadBodyForce::SetForce, SetApplicationPoint and ChLoadBodyTorque::SetTorque on a registered load.
        setLoadForce(index, force, { local = false } = {}) { setLoad(index, 0, force, local, "load force"); },
        setLoadPoint(index, point, { local = true } = {}) { setLoad(index, 1, point, local, "application point"); },
        setLoadTorque(index, torque, { local = false } = {}) { setLoad(index, 2, torque, local, "load torque"); },

        // SetModulationFunction of ChLoadBodyForce, ChLoadBodyTorque and ChLoadBodyBodyTorque: a modulation as addLoad takes
        // it, or a law of world.functionLaws(), which the load reads at each step.
        setLoadModulation(index, modulation) {
            checkIndex(index, "load index");
            const handle = functionHandle(modulation);
            if (handle !== undefined) {
                check(wasm.load_set_function(index, handle), "load index or modulation law");
                return;
            }
            const data = new Float64Array(5);
            const args = modulationArgs(modulation);
            check(args.every(Number.isFinite), "load modulation");
            data.set(args);
            buffer().set(data);
            check(wasm.load_set_modulation(index), "load index or modulation");
        },

        // The parameters of a bushing (ChLoadBodyBody and its bushings): the application frames in the axes of A and
        // B, the bodies, the neutral frame, preload (force then torque), yield limit (undefined without plasticity),
        // plastic deformation, and the stiffness and damping matrices as 6 rows of 6.
        bushingParameters(index) {
            checkIndex(index, "bushing index");
            const part = p => {
                check(wasm.bushing_parameters(index, p), "bushing index");
                return Array.from(buffer().subarray(0, 36));
            };
            const d = part(0);
            const rows = m => Array.from({ length: 6 }, (_, i) => m.slice(6 * i, 6 * i + 6));
            const frame = at => ({ position: d.slice(at, at + 3), rotation: d.slice(at + 3, at + 7) });
            return {
                frameA: frame(0), frameB: frame(7), bodyA: d[14], bodyB: d[15], neutral: frame(16),
                preload: d.slice(23, 29), yieldForce: d[29] === 1 ? d.slice(30, 33) : undefined,
                plastic: d.slice(33, 36), stiffness: rows(part(1)), damping: rows(part(2)),
            };
        },

        // GetAbsoluteFrameA and GetAbsoluteFrameB: the attachment frames in world axes at the current state.
        bushingFrames(index) {
            checkIndex(index, "bushing index");
            check(wasm.bushing_frames(index), "bushing index or state");
            const d = Array.from(buffer().subarray(0, 14));
            return {
                a: { position: d.slice(0, 3), rotation: d.slice(3, 7) },
                b: { position: d.slice(7, 10), rotation: d.slice(10, 14) },
            };
        },

        // SetApplicationFrameA and SetApplicationFrameB: frames in the axes of bodies A and B, unit quaternions.
        setBushingFrames(index, { a, b }) {
            checkIndex(index, "bushing index");
            const data = new Float64Array(14);
            data.set(numbers(a?.position, 3, "frame A position"), 0);
            data.set(numbers(a?.rotation, 4, "frame A rotation"), 3);
            data.set(numbers(b?.position, 3, "frame B position"), 7);
            data.set(numbers(b?.rotation, 4, "frame B rotation"), 10);
            buffer().set(data);
            check(wasm.bushing_set_frames(index), "bushing index or frames");
        },

        // SetStiffness, SetDamping, SetRotationalStiffness, SetRotationalDamping, SetStiffnessMatrix, SetDampingMatrix,
        // NeutralDisplacement, SetNeutralForce, SetNeutralTorque and SetYield. A value left out keeps its setting, and
        // yieldForce: null removes the limit of a bushing that has not yielded. The plastic deformation stays.
        setBushingLaw(index, { stiffness, damping, neutralPosition, neutralRotation, preload, yieldForce } = {}) {
            const now = this.bushingParameters(index);
            const data = new Float64Array(89);
            matrix(data, 0, stiffness ?? now.stiffness.flat(), "stiffness matrix");
            matrix(data, 36, damping ?? now.damping.flat(), "damping matrix");
            data.set(numbers(neutralPosition ?? now.neutral.position, 3, "neutral position"), 72);
            data.set(numbers(neutralRotation ?? now.neutral.rotation, 4, "neutral rotation"), 75);
            data.set(numbers(preload ?? now.preload, 6, "preload"), 79);
            const limit = yieldForce === undefined ? now.yieldForce : yieldForce ?? undefined;
            if (limit !== undefined) {
                data[85] = 1;
                data.set(numbers(limit, 3, "yield force"), 86);
            }
            buffer().set(data);
            check(wasm.bushing_set_law(index), "bushing law");
        },
    };
}
