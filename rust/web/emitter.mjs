// Each emitter owns a Wasm instance. No mutable memory views escape step().
const zero = [0, 0, 0];
const identity = [1, 0, 0, 0];

function requireValue(ok, name) {
    if (!ok) throw new RangeError(`Invalid emitter ${name}`);
}

function vector(value, name, size = 3) {
    requireValue(value?.length === size, name);
    const result = Array.from(value);
    requireValue(result.length === size && result.every(Number.isFinite), name);
    return result;
}

function dimensions(value, size) {
    const lengths = vector(value, "size", size);
    requireValue(lengths.every(x => x > 0), "size");
    return lengths;
}

function rotation(value) {
    const q = vector(value, "rotation", 4);
    requireValue(Math.hypot(...q) > 0, "rotation");
    return q;
}

function code(options, value, name) {
    const index = options.indexOf(value);
    requireValue(index >= 0, name);
    return index;
}

function flag(value, name) {
    requireValue(typeof value === "boolean", name);
    return Number(value);
}

function configure({
    gravity = [0, 0, -9.81], position = zero, rotation: orientation = identity,
    source = { shape: "point" }, velocity = zero, angularVelocity = zero,
    uniformRotation = false, jitter = false, rateMode = "count", rate = 1,
    countLimit = -1, massLimit = -1, trigger,
    families = [{ shape: "sphere", radius: 0.01 }],
    ownerVelocity = zero, ownerAngularVelocity = zero,
}) {
    const data = new Float64Array(80);
    data.set(vector(gravity, "gravity"), 0);
    data.set(vector(position, "position"), 3);
    data.set(rotation(orientation), 6);
    data[10] = code(["point", "rectangle", "box", "disk"], source?.shape, "source shape");
    if (source.shape === "rectangle") data.set(dimensions(source.size, 2), 11);
    if (source.shape === "box") data.set(dimensions(source.size, 3), 11);
    if (source.shape === "disk") data.set(dimensions([source.radius], 1), 11);

    if (velocity?.speed === undefined) {
        data.set(vector(velocity, "velocity"), 15);
    } else {
        const [low, high] = vector(velocity.speed, "speed", 2);
        requireValue(low >= 0 && high >= low, "speed interval");
        data.set([low, high], 18);
        if (velocity.direction === undefined) {
            data[14] = 2;
        } else {
            const direction = vector(velocity.direction, "direction");
            requireValue(Math.hypot(...direction) > 0, "direction");
            data[14] = 1;
            data.set(direction, 15);
        }
    }
    data.set(vector(angularVelocity, "angular velocity"), 20);
    data[23] = flag(uniformRotation, "uniformRotation");
    data[24] = flag(jitter, "jitter");
    data[25] = code(["count", "mass"], rateMode, "rate mode");
    requireValue(Number.isFinite(rate) && rate >= 0, "rate");
    requireValue(Number.isSafeInteger(countLimit) && countLimit >= -1 && countLimit <= 0xffffffff, "count limit");
    requireValue(Number.isFinite(massLimit) && (massLimit === -1 || massLimit >= 0), "mass limit");
    data.set([rate, countLimit, massLimit], 26);
    if (trigger !== undefined) {
        data[29] = 1 + code(["rectangle", "insideBox", "outsideBox"], trigger?.shape, "trigger shape");
        data.set(vector(trigger.position ?? zero, "trigger position"), 30);
        data.set(rotation(trigger.rotation ?? identity), 33);
        data.set(dimensions(trigger.size, trigger.shape === "rectangle" ? 2 : 3), 37);
        data[40] = flag(trigger.remove ?? false, "trigger removal");
    }
    requireValue(Array.isArray(families) && families.length >= 1 && families.length <= 4, "families");
    data[41] = families.length;
    for (const [i, family] of families.entries()) {
        const shape = code(["sphere", "box", "capsule", "cylinder"], family?.shape, "family shape");
        const { density = 1000, weight = 1, scale = [1, 1] } = family;
        requireValue(Number.isFinite(density) && density > 0, "density");
        requireValue(Number.isFinite(weight) && weight >= 0, "weight");
        const [low, high] = dimensions(scale, 2);
        requireValue(high >= low, "scale interval");
        const size = shape === 1 ? dimensions(family.size, 3) : [...dimensions([family.radius], 1), 0, 0];
        if (shape === 2 || shape === 3) {
            requireValue(Number.isFinite(family.height) && (shape === 2 ? family.height >= 0 : family.height > 0),
                `${family.shape} height`);
            size[1] = family.height;
        }
        data.set([shape, ...size, density, weight, low, high], 42 + 8 * i);
    }
    data.set(vector(ownerVelocity, "owner velocity"), 74);
    data.set(vector(ownerAngularVelocity, "owner angular velocity"), 77);
    return data;
}

export async function createEmitter(source, config = {}) {
    // Family balancing uses a local ChRandom stream. It is independent
    // of count vs mass scheduling and of Chrono's inclusive step quota.
    // envelope and margin: the suggested collision envelope and safe margin of each particle in metres, the
    // ChSystemNSC defaults unless given.
    const { seed = 1, chronoFlow = false, familyMode = "independent", remover, trigger, collector,
        envelope = 0.03, margin = 0.01 } = config;
    const mode = code(["independent", "count", "mass"], familyMode, "family mode");
    flag(chronoFlow, "chronoFlow");
    requireValue(Number.isInteger(seed) && seed >= 0 && seed <= 0xffffffff, "seed");
    const data = configure(config);
    const result = await WebAssembly.instantiate(source);
    const wasm = (result.instance ?? result).exports;
    const buffer = wasm.emitter_buffer() >>> 0;
    new Float64Array(wasm.memory.buffer, buffer, data.length).set(data);
    const initialized = mode === 0
        ? (chronoFlow ? wasm.emitter_init_chrono : wasm.emitter_init)?.(seed)
        : wasm.emitter_init_families?.(seed, Number(chronoFlow), mode - 1);
    requireValue(initialized === 1, "configuration");
    requireValue(typeof envelope === "number" && typeof margin === "number" &&
        wasm.emitter_set_particle_collision?.(envelope, margin), "particle envelope and margin");
    // Optional demo_MBS_emit_processor order: remove by box, count cached
    // rectangle crossings, then integrate the survivors and pending births.
    if (remover !== undefined) {
        requireValue(trigger?.shape === "rectangle" && !trigger.remove &&
            remover && Object.keys(remover).every(k => ["shape", "position", "rotation", "size"].includes(k)),
            "processor");
        const outside = code(["insideBox", "outsideBox"], remover.shape, "remover shape");
        const margin = trigger.margin === undefined ? 0.1 * Math.min(data[37], data[38]) : trigger.margin;
        requireValue(Number.isFinite(margin) && margin > 0, "detector margin");
        const box = [...vector(remover.position ?? zero, "remover position"), ...rotation(remover.rotation ?? identity),
            ...dimensions(remover.size, 3)];
        new Float64Array(wasm.memory.buffer, buffer, box.length).set(box);
        requireValue(wasm.emitter_removed_mass && wasm.emitter_set_box_remover?.(outside, margin), "box remover");
    }
    if (collector !== undefined) {
        // The tray is a freely moving NSC body outside all particle counts.
        requireValue(collector && typeof collector === "object" && !Array.isArray(collector) &&
            !ArrayBuffer.isView(collector) && Object.keys(collector).every(k => [
                "mass", "size", "position", "rotation", "velocity", "angularVelocity", "margin",
                "friction", "restitution", "bounceThreshold", "maxRecoverySpeed", "recovery", "envelope",
            ].includes(k)), "collector");
        const { mass, size, position = zero, rotation: q = identity, velocity = zero,
            angularVelocity = zero, margin, friction = .5, restitution = 0,
            bounceThreshold = .1, maxRecoverySpeed = .6, recovery = 1, envelope = 0.03 } = collector;
        const values = [mass, ...dimensions(size, 3), ...vector(position, "collector position"),
            ...rotation(q), ...vector(velocity, "collector velocity"),
            ...vector(angularVelocity, "collector angular velocity"), margin ?? NaN, friction,
            restitution, bounceThreshold, maxRecoverySpeed, recovery, envelope];
        // An absent margin (NaN) keeps the safe margin of Body::cuboid.
        requireValue(values.every((v, i) => Number.isFinite(v) || (i === 17 && margin === undefined)) &&
            wasm.emitter_collector_data, "collector");
        new Float64Array(wasm.memory.buffer, buffer, values.length).set(values);
        requireValue(wasm.emitter_set_collector?.(), "collector");
    }
    return {
        // With an owner, config.position and config.rotation are local
        // outlet coordinates. The caller supplies the absolute state each step.
        step(dt, owner) {
            requireValue(Number.isFinite(dt) && dt > 0, "time step");
            let count;
            if (owner === undefined) {
                count = wasm.emitter_step(dt);
            } else {
                requireValue(wasm.emitter_step_moving && owner && typeof owner === "object" &&
                    !Array.isArray(owner) && !ArrayBuffer.isView(owner) &&
                    Object.keys(owner).every(key => ["position", "rotation", "velocity",
                        "angularVelocity", "inheritSpeed"].includes(key)), "owner");
                const { position = zero, rotation: q = identity, velocity = zero,
                    angularVelocity = zero, inheritSpeed = true } = owner;
                const state = [...vector(position, "owner position"), ...rotation(q),
                    ...vector(velocity, "owner velocity"), ...vector(angularVelocity, "owner angular velocity"),
                    flag(inheritSpeed, "inheritSpeed")];
                new Float64Array(wasm.memory.buffer, buffer, 14).set(state);
                count = wasm.emitter_step_moving(dt);
            }
            if (count < 0) throw new RangeError("Emitter step failed");
            const offset = wasm.emitter_data() >>> 0;
            if (!offset) throw new RangeError("Emitter snapshot allocation failed");
            const rows = new Float64Array(wasm.memory.buffer, offset, 5 + 18 * count);
            const [totalCount, totalMass, eventCount, eventMass, time] = rows;
            const read = (at, n = 3) => Array.from(rows.subarray(at, at + n));
            const particles = Array.from({ length: count }, (_, i) => {
                const k = 5 + 18 * i;
                const radius = rows[k + 14];
                const cylinder = radius < 0 && rows[k + 17] > 0;
                return {
                    mass: rows[k], position: read(k + 1), velocity: read(k + 4),
                    orientation: read(k + 7, 4), angularVelocity: read(k + 11),
                    ...(cylinder ? { shape: "cylinder", radius: -radius, height: rows[k + 17] }
                        : radius < 0 ? { shape: "capsule", radius: -radius, height: rows[k + 15] }
                        : radius > 0 ? { shape: "sphere", radius } : { shape: "box", size: read(k + 15) }),
                };
            });
            const result = { totalCount, totalMass, eventCount, eventMass, time, particles };
            if (remover !== undefined) {
                result.removedCount = totalCount - count;
                result.removedMass = wasm.emitter_removed_mass();
            }
            if (collector !== undefined) {
                const ptr = wasm.emitter_collector_data() >>> 0;
                if (!ptr) throw new RangeError("Collector snapshot allocation failed");
                const base = 19 + 4 * data[41];
                const state = new Float64Array(wasm.memory.buffer, ptr, base + count);
                const take = (at, n = 3) => Array.from(state.subarray(at, at + n));
                result.collector = {
                    position: take(0), velocity: take(3), angularVelocity: take(6),
                    force: take(9), torque: take(12), orientation: take(15, 4),
                };
                result.families = Array.from({length: data[41]}, (_, i) => {
                    const [totalCount, totalMass, activeCount, activeMass] = take(19 + 4 * i, 4);
                    return { totalCount, totalMass, activeCount, activeMass };
                });
                particles.forEach((p, i) => { p.family = state[base + i]; });
            }
            return result;
        },
    };
}
