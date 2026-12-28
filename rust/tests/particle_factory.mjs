// The creators, samplers, emitter and processors of particlefactory through
// Wasm, against src/tests/rust/particle-factory.sh.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createParticleFactory } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"
));
const table = (await readFile(new URL("particle-factory.csv", import.meta.url), "utf8"))
    .trim().split("\n").map(line => line.split(",").map(Number));
const rows = (section, k) => table.filter(r => r[0] === section && r[1] === k);
const next = (section, k) => table.find(r => r[0] === 6 && r[1] === section && r[2] === k)[3];
let largest = 0, compared = 0;
function close(actual, expected, what) {
    assert.equal(actual.length, expected.length, what);
    const scale = Math.max(...expected.map(Math.abs), 0) || 1;
    actual.forEach((a, i) => {
        const error = Math.abs(a - expected[i]) / scale;
        assert(error <= 1e-13, `${what}: ${a} for ${expected[i]}`);
        largest = Math.max(largest, error);
    });
}
const law = (a, b) => ({ uniform: [a, b] });

// Creators.
{
    const f = await createParticleFactory(module);
    let calls = 0;
    const spheres = f.spheres();
    spheres.setDiameterDistribution(law(0.1, 0.4));
    spheres.setDensityDistribution(law(500, 1500));
    spheres.registerAddBodyCallback((p, c) => {
        calls++;
        assert.equal(c, spheres);
        p.mass += p.position[0];
    });
    const boxes = f.boxes();
    boxes.setXsizeDistribution(law(-0.5, 0.5));
    boxes.setSizeRatioYZDistribution(law(0.3, 0.9));
    boxes.setSizeRatioZDistribution(law(0.2, 1.1));
    boxes.setDensityDistribution(law(-900, 900));
    const cylinders = f.cylinders();
    cylinders.setDiameterDistribution(law(0.1, 0.3));
    cylinders.setLengthFactorDistribution(law(0.5, 4));
    cylinders.setDensityDistribution(law(700, 800));
    const hulls = f.convexHulls();
    hulls.setNpoints(14);
    hulls.setChordDistribution(law(0.5, 2));
    hulls.setSizeRatioYZDistribution(law(0.5, 1));
    hulls.setSizeRatioZDistribution(law(0.4, 1));
    hulls.setDensityDistribution(law(100, 300));
    const shavings = f.shavings();
    shavings.setSpheresSpacingFactor(0.35);
    shavings.setDiameterDistribution(law(0.1, 0.2));
    shavings.setLengthRatioDistribution(law(2, 6));
    shavings.setTwistDistributionU(law(-3, 3));
    shavings.setTwistDistributionV(law(-5, 5));
    shavings.setDensityDistribution(law(1000, 2000));
    const ball = f.shavings();
    ball.setLengthRatioDistribution(law(-1, 1));
    const bare = f.spheres();
    bare.setAddCollisionShape(false);
    bare.setAddVisualizationAsset(false);
    const plain = f.boxes();
    plain.setAddCollisionShape(false);
    const all = [f.spheres(), spheres, f.boxes(), boxes, f.cylinders(), cylinders, f.convexHulls(), hulls,
        f.shavings(), shavings, ball, bare, plain];
    all.forEach((creator, k) => {
        f.setSeed(100 + k);
        for (const r of rows(1, k)) {
            const p = creator.generate({ position: [1, -2, 0.5], rotation: [0.8, 0, 0.6, 0] });
            const what = `creator ${k} sample ${r[2]}`;
            close(p.position, r.slice(3, 6), what);
            close(p.rotation, r.slice(6, 10), what);
            close([p.mass], r.slice(10, 11), what);
            close(p.inertia, r.slice(11, 17), what);
            const { type, radius, lengths, height, centers, vertices, faces } = p.solid;
            const shapes = centers?.length ?? 1;
            assert.deepEqual([p.collides ? shapes : 0, p.visible ? shapes : 0, calls], r.slice(17, 20), what);
            const solid = type === "convexHull" ? vertices.flat() : !p.visible ? [] : type === "sphere" ? [radius]
                : type === "box" ? lengths : type === "cylinder" ? [radius, height] : [radius, ...centers.flat()];
            close(solid, r.slice(20), what);
            // A closed triangle mesh.
            if (faces) assert.equal(faces.length, 2 * vertices.length - 4);
            compared++;
        }
        assert.equal(f.get(), next(1, k));
    });
}

// Mixtures.
{
    const f = await createParticleFactory(module, 7);
    let leaf = -1;
    const tag = (c, id) => { c.registerAddBodyCallback(() => { leaf = id; }); return c; };
    const a = tag(f.spheres(), 0), b = tag(f.boxes(), 1), c = tag(f.cylinders(), 2), d = tag(f.shavings(), 3);
    a.setDiameterDistribution(law(0.1, 0.3));
    b.setXsizeDistribution(law(0.1, 0.2));
    c.setDiameterDistribution(law(0.05, 0.1));
    const inner = f.families(), mix = f.families();
    inner.addFamily(c, 0.25);
    inner.addFamily(d, 0.75);
    inner.setup();
    const prepare = [
        () => { mix.addFamily(a, 3); mix.addFamily(b, 1); mix.addFamily(inner, 2); mix.setup(); },
        () => mix.setProbabilityMode("mass"),
        () => { mix.reset(); mix.addFamily(inner, 0.5); mix.addFamily(a, 0.5); },
        () => {
            mix.reset();
            mix.setProbabilityMode("particles");
            mix.addFamily(a, 1);
            mix.addFamily(b, 3);
            mix.setup({ compiled: true });
            mix.setup({ compiled: true });
        },
    ];
    prepare.forEach((action, k) => {
        action();
        for (const r of rows(2, k)) {
            const p = mix.generate();
            assert.equal(leaf, r[3], `mixture ${r}`);
            close([p.mass], r.slice(4, 5), `mixture ${k}`);
            assert.equal(mix.getProbabilityMode(), r[5] ? "mass" : "particles");
            close(mix.getObtainedPercentuals(), r.slice(6), `mixture ${k}`);
            compared++;
        }
        assert.equal(f.get(), next(2, k));
    });
    // A repeated setup keeps the shares by default.
    mix.reset();
    mix.addFamily(a, 1);
    mix.addFamily(b, 3);
    mix.setup();
    mix.setup();
    let spheres = 0;
    for (let i = 0; i < 400; i++) spheres += mix.generate().solid.type === "sphere";
    assert(Math.abs(spheres - 100) <= 1);
}

// Samplers. A surface and a volume of the caller have no Wasm form: cases 6
// and 7 of the table are replayed in Rust only.
{
    const f = await createParticleFactory(module);
    const e = f.emitter();
    const frame = { position: [5, 6, 7], rotation: [0.6, 0.8, 0, 0], compiled: true };
    const position = spec => () => { e.setParticlePositioner(spec); return e.samplePosition; };
    const velocity = spec => () => { e.setParticleVelocity(spec); return e.sampleVelocity; };
    const cases = [
        position(null), () => f.emitter().samplePosition,
        position({ rectangle: [0.5, 2], position: [1, 2, 3], rotation: [0.8, 0, 0.6, 0] }),
        position({ box: [0.1, 0.1, 0.1], compiled: true }), position({ ...frame, box: [1, 2, 4] }),
        position({ ...frame, segment: [[1, 0, 0], [3, 5, -1]] }), null, null, position(frame),
        () => f.emitter().sampleVelocity, velocity({ direction: [1, 0, 0] }),
        velocity({ direction: [1, -2, 2], modulus: law(1, 3) }), velocity({ direction: [0, 0, 0], modulus: -2.5 }),
        velocity({}), velocity({ modulus: law(1, 3) }), velocity({ modulus: 4 }),
        () => { e.setParticleAligner(false); return e.sampleAlignment; },
        () => { e.setParticleAligner(true); return e.sampleAlignment; },
    ];
    cases.forEach((make, k) => {
        if (!make) return;
        const sample = make();
        f.setSeed(300 + k);
        for (const r of rows(3, k)) {
            close(sample(), r.slice(3), `sampler ${k}`);
            compared++;
        }
        assert.equal(f.get(), next(3, k));
    });
    // The frame places the geometry unless compiled.
    e.setParticlePositioner({ segment: [[1, 0, 0], [1, 0, 0]], position: [0, 0, 5], rotation: [Math.SQRT1_2, 0, 0, Math.SQRT1_2] });
    close(e.samplePosition(), [0, 1, 5], "placed point");
}

// Emission.
for (let k = 0; k < 5; k++) {
    const f = await createParticleFactory(module, 400 + k);
    const e = f.emitter();
    let owner;
    // Callbacks of JavaScript run after the counters, so the doubled mass of
    // the reference comes from the density here.
    const spheres = f.spheres();
    spheres.setDensityDistribution(2000);
    e.setParticleCreator(spheres);
    if (k > 0) {
        spheres.setDiameterDistribution(law(0.05, 0.1));
        e.setParticleVelocity({ direction: [0, 0, -1], modulus: law(1, 2) });
        e.setParticleAngularVelocity({ modulus: law(0, 5) });
        e.setParticlePositioner({ box: [1, 2, 4], compiled: true });
        e.setParticlesPerSecond(250);
    }
    if (k > 1) owner = { position: [1, 2, 3], rotation: [0.8, 0, 0.6, 0], velocity: [3, -1, 0.5], angularVelocity: [0.5, 1, -2] };
    if (k === 2) { e.setFlowControlMode("mass"); e.setMassPerSecond(40); }
    if (k === 3) { e.setInheritSpeed(false); e.setUseParticleReservoir(true); e.setParticleReservoirAmount(5); }
    if (k === 4) { e.setJitterDeclustering(false); e.setUseMassReservoir(true); e.setMassReservoirAmount(0.9); }
    const seen = [];
    spheres.registerAddBodyCallback(() => seen.push("creator"));
    e.registerAddBodyCallback((p, c) => { assert.equal(c, spheres); seen.push("emitter"); });
    for (let step = 0; step < 4; step++) {
        if (k === 1 && step === 2) { e.setFlowControlMode("mass"); e.setMassPerSecond(75); }
        const { particles, complete } = e.emitParticles(0.01, owner);
        assert(complete);
        for (const r of rows(4, k).filter(r => r[2] === step)) {
            const what = `emitter ${k} step ${step} row ${r[3]}`;
            if (r[3] < 0) {
                assert.deepEqual([particles.length, e.getFlowControlMode(), e.getTotCreatedParticles(), e.particleReservoirAmount()],
                    [r[4], r[5] ? "mass" : "particles", r[6], r[8]], what);
                close([e.getTotCreatedMass()], [r[7]], what);
                close([e.massReservoirAmount()], [r[9]], what);
            } else {
                const p = particles[r[3]];
                close([p.mass], r.slice(4, 5), what);
                close(p.position, r.slice(5, 8), what);
                close(p.rotation, r.slice(8, 12), what);
                close(p.velocity, r.slice(12, 15), what);
                close(p.angularVelocity, r.slice(15, 18), what);
            }
            compared++;
        }
    }
    assert.equal(f.get(), next(4, k));
    const total = e.getTotCreatedParticles();
    assert.deepEqual(seen, Array.from({ length: 2 * total }, (_, i) => i % 2 ? "emitter" : "creator"));
}

// Processors.
{
    const f = await createParticleFactory(module);
    const start = [[0.3, 0.4, 0.55], [-0.6, 0.9, 0.35], [0.2, -0.7, 0.9], [1.2, 0, 0.3], [0.9, -0.95, 0.15]];
    const speed = [[0.1, -0.2, -0.3], [0.2, 0.1, -0.25], [-0.3, 0.2, -0.2], [-0.4, 0, -0.35], [0, 0.02, -0.1]];
    const frame = { position: [0.5, 0, 0.1], rotation: [0.96, 0.28, 0, 0] };
    for (let k = 0; k < 8; k++) {
        let p = f.processor();
        if (k >= 1 && k <= 4) p.setEventTrigger({ ...frame, rectangle: [2, 2.5], margin: 0.45 });
        if (k === 7) {
            p.setEventTrigger({ rectangle: [1, 1] });
            assert.equal(p.state().margin, 0.1);
        }
        const event = [null, "count", "massCount", null, "remove", null, null, "count"][k];
        if (event) p.setParticleEventProcessor(event);
        if (k === 3) p.setParticleEventProcessor("massDistribution", 2, 3);
        if (k === 5 || k === 6) {
            p = f.removerBox([1.5, 2, 9], frame, k === 6);
            assert.deepEqual(p.getBox(), [1.5, 2, 9]);
            p.setBoxLengths([1.5, 2, 0.5]);
        }
        let ids = [0, 1, 2, 3, 4];
        for (const r of rows(5, k)) {
            const bodies = ids.map(id => ({ id, mass: 1.5 + id, position: start[id].map((a, i) => k === 7
                ? a - (i === 2 ? 0.2 : 0) + speed[id][i] * (0.3 * r[2]) : a + speed[id][i] * r[2]) }));
            const result = p.processParticles(bodies);
            ids = result.ids;
            const s = p.state();
            assert.deepEqual([result.processed, ids.length, s.count, s.mass], r.slice(3, 7), `processor ${r}`);
            // The generator starts the C++ member at zero.
            close(s.lastIntersectionUV ?? [0, 0], r.slice(7, 9), `processor ${r}`);
            assert.deepEqual(k === 3 ? s.massDistribution.flat() : [0, 0, 0, 0, 0, 0], r.slice(9, 15), `processor ${r}`);
            compared++;
        }
    }
    const p = f.processor();
    p.setParticleEventProcessor("massDistribution");
    assert.deepEqual(p.state().massDistribution.map(row => row.length), Array(10).fill(10));
    p.setParticleEventProcessor("massDistribution", 100, 100);
    const state = p.state();
    assert.equal(state.massDistribution.length, 100);
    assert.equal(state.massDistribution[99].length, 100);
    for (const n of [101, 2 ** 32 + 1]) {
        assert.throws(() => p.setParticleEventProcessor("massDistribution", n, 1), RangeError);
        assert.throws(() => p.setParticleEventProcessor("massDistribution", 1, n), RangeError);
        assert.deepEqual(p.state(), state);
    }
}
assert.equal(compared, 281);

// Refused calls and limits.
{
    const f = await createParticleFactory(module, 3);
    const s = f.spheres();
    for (const bad of [NaN, { uniform: [2, 1] }, { zhang: [1, 2] }, { discrete: [] }, {}]) {
        assert.throws(() => s.setDiameterDistribution(bad));
    }
    s.setDiameterDistribution({ discrete: [[-1, 1]] });
    assert.throws(() => s.generate(), RangeError);
    const same = await createParticleFactory(module, 3);
    assert.equal(f.get(), same.get());
    assert.throws(() => f.convexHulls().setNpoints(1025), RangeError);
    assert.throws(() => f.shavings().setSpheresSpacingFactor(0), RangeError);
    assert.throws(() => f.families().generate(), RangeError);
    assert.throws(() => f.families().addFamily({ handle: 0 }, 1), RangeError);
    const ring = f.families();
    ring.addFamily(ring, 1);
    assert.throws(() => ring.generate(), RangeError);
    assert.throws(() => f.processor().setBoxLengths([1, 1, 1]), RangeError);
    // Long shavings end the step before the memory grows without limit.
    const long = f.shavings(), e = f.emitter();
    long.setLengthRatioDistribution(2000);
    e.setParticleCreator(long);
    e.setParticlesPerSecond(4000);
    const { particles, complete } = e.emitParticles(1);
    assert.equal(complete, false);
    assert.equal(particles.length, 50);
    assert.equal(particles[0].solid.centers.length, 3999);
    e.setParticleCreator(f.spheres());
    assert.equal(e.emitParticles(1).complete, true);
    e.setParticlesPerSecond(1e9);
    assert.equal(e.emitParticles(1).particles.length, 4096);
    const table = { continuum: Array.from({ length: 1000 }, (_, i) => [i + 1, 1]) };
    assert.throws(() => {
        for (;;) {
            const c = f.boxes();
            c.setXsizeDistribution(table);
            c.setDensityDistribution(table);
            c.setSizeRatioYZDistribution(table);
            c.setSizeRatioZDistribution(table);
        }
    }, RangeError);
    const big = f.processor();
    big.setEventTrigger({ rectangle: [2, 2], margin: 1 });
    const cloud = Array.from({ length: 100_000 }, (_, id) => ({ id, mass: 1, position: [0, 0, 0.5] }));
    assert.equal(big.processParticles(cloud).ids.length, 100_000);
    const state = big.state();
    assert.throws(() => big.processParticles([...cloud, cloud[0]]), RangeError);
    assert.deepEqual(big.state(), state);
    assert(f.memoryBytes() < 96 * 1024 * 1024, `${f.memoryBytes()}`);
}

// The same changing margins as in the C++ generator, at each strict boundary.
{
    const f = await createParticleFactory(module);
    for (const position of [[0.6, 0, 0.05], [0, -0.6, 0.05], [0, 0, 0.1]]) {
        for (const [margin, next, hits] of [[0.1, 1, 0], [1, 0.1, 1]]) {
            const p = f.processor();
            p.setEventTrigger({ rectangle: [1, 1], margin });
            assert.equal(p.processParticles([{ id: 4, position, mass: 1 }]).processed, 0);
            p.setMargin(next);
            assert.equal(p.processParticles([{ id: 4, position: [0, 0, -0.05], mass: 1 }]).processed, hits);
        }
    }
}

// Exercise the raw ABI independently. One control stream sees only successful calls.
{
    const { exports: w } = await WebAssembly.instantiate(module);
    const { exports: control } = await WebAssembly.instantiate(module);
    const put = values => {
        const offset = w.mesh_values(values.length) >>> 0;
        assert.ok(offset);
        new Float64Array(w.memory.buffer, offset, values.length).set(values);
    };
    const get = n => {
        assert.ok(n > 0);
        return Array.from(new Float64Array(w.memory.buffer, w.output_buffer() >>> 0, n));
    };
    const pose = [0, 0, 0, 1, 0, 0, 0];
    assert.equal(w.factory_seed(0xffffffff), 1);
    assert.equal(control.factory_seed(0xffffffff), 1);
    for (const seed of [-1, 2 ** 32, NaN]) assert.equal(w.factory_seed(seed), 0);
    assert.equal(w.factory_creator(6), -1);
    assert.equal(w.factory_creator(0), 0);
    assert.equal(w.factory_creator(3), 1);
    assert.equal(w.factory_creator(5), 2);
    for (let i = 3; i < 128; ++i) assert.equal(w.factory_creator(0), i);
    assert.equal(w.factory_creator(0), -1);
    for (let i = 0; i < 32; ++i) {
        assert.equal(w.factory_source(), i);
        assert.equal(w.factory_processor(), i);
    }
    assert.equal(w.factory_source(), -1);
    assert.equal(w.factory_processor(), -1);

    const table = Array.from({ length: 1000 }, (_, i) => [i + 1, 1]).flat();
    put(table);
    assert.equal(w.factory_law(5, 0, 0), 1);
    put([...table, 1001, 1]);
    assert.equal(w.factory_law(5, 0, 0), 0);
    put([1]);
    assert.equal(w.factory_law(6, 0, 0), 0);
    assert.equal(w.factory_law(0, 3, 0), 1);
    assert.equal(w.factory_law(0, NaN, 0), 0);
    assert.equal(w.factory_creator_law(128, 1), 0);
    assert.equal(w.factory_creator_law(0, 2), 0);
    assert.equal(w.factory_creator_law(0, 1), 1);
    assert.equal(w.factory_creator_set(1, 2, 1024), 1);
    assert.equal(w.factory_creator_set(1, 2, 1025), 0);
    assert.equal(w.factory_creator_add(2, 0, NaN), 0);
    for (let i = 0; i < 128; ++i) assert.equal(w.factory_creator_add(2, 0, 1), 1);
    const shares = get(w.factory_creator_shares(2));
    assert.equal(shares.length, 129);
    assert.equal(w.factory_creator_add(2, 0, 1), 0);
    assert.equal(w.factory_creator_shares(128), 0);
    assert.deepEqual(get(w.factory_creator_shares(2)), shares);
    put([...pose, 0]);
    assert.equal(w.factory_generate(0), 0);
    put(pose);
    assert.equal(w.factory_generate(128), 0);
    assert.equal(w.factory_draw(), control.factory_draw());
    assert.ok(w.factory_generate(0) > 0);

    assert.equal(w.factory_source_creator(0, 0), 1);
    assert.equal(w.factory_source_creator(0, 128), 0);
    assert.equal(w.factory_source_set(0, 0, 1e9), 1);
    assert.equal(w.factory_source_set(0, 0, NaN), 0);
    put([1, 2, ...pose]);
    assert.equal(w.factory_source_position(0, 1), 1);
    put([1, 2, ...pose, 0]);
    assert.equal(w.factory_source_position(0, 1), 0);
    put([1, 0, 0]);
    assert.equal(w.factory_source_velocity(0, 0, 1), 1);
    put([1, 0, 0, 0]);
    assert.equal(w.factory_source_velocity(0, 0, 1), 0);
    assert.deepEqual(get(w.factory_source_sample(0, 1)), [3, 0, 0]);
    const source = get(w.factory_source_state(0));
    assert.equal(w.factory_source_state(32), 0);
    assert.equal(w.factory_seed(7), 1);
    assert.equal(control.factory_seed(7), 1);
    assert.equal(w.factory_source_sample(0, 4), 0);
    const owner = [...pose, 0, 0, 0, 0, 0, 0];
    put([...owner, 0]);
    assert.equal(w.factory_source_emit(0, 1), 0);
    put(owner);
    assert.equal(w.factory_source_emit(0, NaN), 0);
    assert.deepEqual(get(w.factory_source_state(0)), source);
    assert.equal(w.factory_draw(), control.factory_draw());
    put(owner);
    const births = get(w.factory_source_emit(0, 1));
    assert.deepEqual(births.slice(0, 2), [0, 4096]);
    assert.equal(get(w.factory_source_state(0))[1], 4096);

    put([1, 1, 1, ...pose, 0]);
    assert.equal(w.factory_processor_trigger(0, 1), 1);
    assert.equal(w.factory_processor_event(0, 4, 100, 100), 1);
    const bins = get(w.factory_processor_state(0));
    assert.equal(bins.length, 10011);
    assert.equal(w.factory_processor_event(0, 4, 101, 1), 0);
    assert.equal(w.factory_processor_event(0, 4, 1, 101), 0);
    put([2, 2, 2, ...pose, 1, 0]);
    assert.equal(w.factory_processor_trigger(0, 1), 0);
    assert.deepEqual(get(w.factory_processor_state(0)), bins);
    assert.equal(w.factory_processor_event(0, 2, 1, 1), 1);
    const bodies = new Float64Array(100001 * 5);
    for (let i = 0; i < 100001; ++i) {
        bodies[5 * i] = i;
        bodies[5 * i + 4] = 1;
    }
    put(bodies.subarray(0, 500000));
    assert.equal(w.factory_processor_run(0), 100001);
    const counted = get(w.factory_processor_state(0));
    assert.equal(counted[7], 100000);
    put(bodies);
    assert.equal(w.factory_processor_run(0), 0);
    assert.equal(w.factory_processor_state(32), 0);
    assert.deepEqual(get(w.factory_processor_state(0)), counted);
}

// The wrapper rejects invalid inputs without advancing the same seed or consuming a handle.
{
    const f = await createParticleFactory(module, 0xffffffff);
    const control = await createParticleFactory(module, 0xffffffff);
    for (const n of [-1, 2 ** 32, NaN]) assert.throws(() => f.setSeed(n), RangeError);
    const sphere = f.spheres(), mix = f.families();
    const table = Array.from({ length: 1000 }, (_, i) => [i + 1, 1]);
    sphere.setDiameterDistribution({ continuum: table });
    assert.throws(() => sphere.setDiameterDistribution({ continuum: [...table, [1001, 1]] }), RangeError);
    for (let i = 0; i < 128; ++i) mix.addFamily(sphere, 1);
    assert.throws(() => mix.addFamily(sphere, 1), RangeError);
    assert.equal(mix.getObtainedPercentuals().length, 128);
    f.convexHulls().setNpoints(1024);
    for (let i = 3; i < 128; ++i) assert.equal(f.spheres().handle, i);
    assert.throws(() => f.spheres(), RangeError);
    const source = f.emitter();
    for (let i = 1; i < 32; ++i) f.emitter();
    for (let i = 0; i < 32; ++i) f.processor();
    assert.throws(() => f.emitter(), RangeError);
    assert.throws(() => f.processor(), RangeError);
    assert.throws(() => source.setParticlesPerSecond(NaN), RangeError);
    assert.throws(() => source.emitParticles(-1), RangeError);
    assert.equal(source.getTotCreatedParticles(), 0);
    assert.equal(f.get(), control.get());
}
console.log(`particle_factory: ${compared} rows, largest scaled error ${largest}`);
