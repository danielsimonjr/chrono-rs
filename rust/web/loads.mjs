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

export function loadApi(wasm, id) {
    function buffer() {
        const ptr = wasm.load_buffer() >>> 0;
        return new Float64Array(wasm.memory.buffer, ptr, 104);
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
    };
}
