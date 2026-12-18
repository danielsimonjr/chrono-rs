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
    check(v?.length === 3 && Array.from(v).every(Number.isFinite));
    return Array.from(v);
};

function sample(fn, size, ...args) {
    check(args.every(Number.isFinite));
    const result = Array.from({ length: size }, (_, i) => fn(...args, i));
    check(result.every(Number.isFinite));
    return result;
}

export async function createSystem(source, gravity = [0, 0, 0]) {
    const wasm = await instantiate(source);
    let count = 0;
    const id = (i) => {
        check(Number.isInteger(i) && i >= 0 && i < count);
        return i;
    };
    const set = (i, kind, v) => check(wasm.set_vector(id(i), kind, ...vector(v)));
    const reset = (g = [0, 0, 0]) => {
        check(wasm.reset(...vector(g)));
        count = 0;
    };
    reset(gravity);
    return {
        reset,
        get time() { return wasm.time(); },
        addBody({ mass = 1, position = [0, 0, 0], fixed = false, radius = 0 } = {}) {
            check(Number.isFinite(mass) && Number.isFinite(radius) && typeof fixed === "boolean");
            const i = wasm.add_body(mass, ...vector(position), fixed, radius);
            check(i >= 0);
            count++;
            return i;
        },
        state(i) {
            id(i);
            const read = (start, n = 3) => Array.from({ length: n }, (_, j) => wasm.state(i, start + j));
            return { position: read(0), velocity: read(3), orientation: read(6, 4), angularVelocity: read(10) };
        },
        setVelocity: (i, v) => set(i, 0, v),
        setAngularVelocity: (i, v) => set(i, 1, v),
        applyForce: (i, v) => set(i, 2, v),
        applyTorque: (i, v) => set(i, 3, v),
        setInertia: (i, v) => set(i, 4, v),
        clearLoads: (i) => set(i, 5, [0, 0, 0]),
        addSpring(a, b, length, stiffness, damping) {
            check([length, stiffness, damping].every(Number.isFinite));
            check(wasm.spring(id(a), id(b), length, stiffness, damping));
        },
        addDistance(a, b, length, mode = "rod") {
            const kind = ["rod", "max", "min"].indexOf(mode);
            check(kind >= 0 && Number.isFinite(length));
            check(wasm.distance(id(a), id(b), length, kind));
        },
        addGuide(i, axis) { check(wasm.guide(id(i), ...vector(axis))); },
        step(dt) { check(Number.isFinite(dt) && wasm.step(dt)); },
        sine(x, amplitude, hz, phase = 0, shift = 0) {
            return sample(wasm.sine, 4, x, amplitude, hz, phase, shift);
        },
        toGps(position, reference) {
            return sample(wasm.coordinates, 3, 0, ...vector(position), ...vector(reference));
        },
        fromGps(gps, reference) {
            return sample(wasm.coordinates, 3, 1, ...vector(gps), ...vector(reference));
        },
        imu(i, acceleration, angularAcceleration, offset = [0, 0, 0]) {
            const v = sample(wasm.imu, 6, id(i), ...vector(offset), ...vector(acceleration), ...vector(angularAcceleration));
            return { accelerometer: v.slice(0, 3), gyroscope: v.slice(3) };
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

export async function createMesh(source, gravity = [0, 0, 0]) {
    const wasm = await instantiate(source);
    let nodes, bars;
    const index = (i, count) => {
        check(Number.isInteger(i) && i >= 0 && i < count);
        return i;
    };
    const reset = (g = [0, 0, 0]) => {
        check(wasm.mesh_reset(...vector(g)));
        nodes = bars = 0;
    };
    reset(gravity);
    return {
        reset,
        get time() { return wasm.mesh_time(); },
        addNode(position, fixed = false) {
            check(typeof fixed === "boolean");
            check(wasm.mesh_node(...vector(position), fixed) === nodes);
            return nodes++;
        },
        addBar(a, b, { area, density, young, damping = 0 }) {
            check([area, density, young, damping].every(Number.isFinite));
            check(wasm.mesh_bar(index(a, nodes), index(b, nodes), area, density, young, damping) === bars);
            return bars++;
        },
        setLoad(i, load) { check(wasm.mesh_load(index(i, nodes), ...vector(load))); },
        node(i) {
            index(i, nodes);
            const data = Array.from({length: 7}, (_, j) => wasm.mesh_read_node(i, j));
            check(data.every(Number.isFinite));
            return { position: data.slice(0, 3), velocity: data.slice(3, 6), mass: data[6] };
        },
        bar(i) {
            index(i, bars);
            const data = Array.from({length: 6}, (_, j) => wasm.mesh_read_bar(i, j));
            check(data.every(Number.isFinite));
            const [length, restLength, force, strain, stress, mass] = data;
            return { length, restLength, force, strain, stress, mass };
        },
        solveStatic() { check(wasm.mesh_static()); },
        step(dt, method = "explicit") {
            check(Number.isFinite(dt) && ["explicit", "implicit"].includes(method));
            check(wasm.mesh_step(dt, method === "implicit"));
        },
    };
}
