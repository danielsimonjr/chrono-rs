// Accept bytes from a browser fetch or node:fs, or a reusable WebAssembly.Module.
export async function createSystem(source, gravity = [0, 0, 0]) {
    const module = source instanceof WebAssembly.Module ? source : await WebAssembly.compile(source);
    const { exports: wasm } = await WebAssembly.instantiate(module);
    const check = (ok) => {
        if (!ok) throw new RangeError("Invalid Chrono input or failed simulation step");
    };
    const vector = (v) => {
        check(v?.length === 3 && Array.from(v).every(Number.isFinite));
        return v;
    };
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
            check([x, amplitude, hz, phase, shift].every(Number.isFinite));
            return [0, 1, 2, 3].map(order => wasm.sine(x, amplitude, hz, phase, shift, order));
        },
    };
}
