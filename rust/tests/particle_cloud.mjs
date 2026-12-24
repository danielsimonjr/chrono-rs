// Replays rust/tests/particle-cloud.csv (src/tests/rust/particle-cloud.sh) through Wasm with the tolerance of
// particle_cloud.rs: ChParticleCloud of spheres in the SMC step, then the getters, ResizeNparticles and rejections.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("particle-cloud.csv", import.meta.url), "utf8");
const table = csv.trim().split("\n").map(line => line.split(",").map(Number));
const dt = 1e-3, steps = 300, radius = 0.1, tolerance = 1e-11;

async function world() {
    const w = await createSystem(module, [0, 0, -9.81]);
    w.setSmc({});
    w.setSmcForceLaw("hooke");
    w.setMeshContactMode("auto");
    const floor = w.addBody({ fixed: true, box: [4, 4, 1], position: [0, 0, -0.5] });
    w.setSmcMaterial(floor, { kn: 3e4, kt: 1.2e4, gn: 30, gt: 12 });
    w.setMaterial(floor, { friction: 0.5 });
    w.setCollisionEnvelope(floor, 0.01);
    w.setMeshBoxMargin(floor, 0);
    return w;
}

const cloud = (w, collide, extra = {}) => w.addParticleCloud({ radius, envelope: 0.01,
    smc: { kn: 1e4, kt: 8e3, gn: 10, gt: 8 }, friction: 0.4, mass: 0.2, inertiaXX: [2e-3, 2e-3, 2e-3], collide, ...extra });

function set(w, c, n, v, a) {
    const { body } = w.particleCloudState(c).particles[n];
    w.setVelocity(body, v);
    w.setAngularVelocity(body, a);
}

function compare(particles, rows, what) {
    assert.equal(particles.length, rows.length, what);
    let worst = 0;
    particles.forEach(({ position, rotation, velocity, angularVelocity }, k) => {
        const row = rows[k];
        const dot = rotation.reduce((sum, q, j) => sum + q * row[6 + j], 0);
        const q = dot < 0 ? rotation.map(x => -x) : rotation;
        [...position, ...q, ...velocity, ...angularVelocity].forEach((value, j) => {
            const error = Math.abs(value - row[3 + j]) / Math.max(1, Math.abs(row[3 + j]));
            assert.ok(error < tolerance, `${what}: ${value} against ${row[3 + j]}`);
            worst = Math.max(worst, error);
        });
    });
    return worst;
}

async function scene(id, rows) {
    const w = await world();
    const clouds = [];
    if (id === 0 || id === 3) {
        const c = cloud(w, true);
        if (id === 0) {
            for (const p of [[0, 0, 0.15], [1, 0, radius - 1e-3], [1.3, 0.001, radius - 1e-3]]) w.addParticle(c, { position: p });
        } else {
            w.addParticle(c, { position: [0.3, 0.2, 0.5], rotation: [Math.cos(0.2), Math.sin(0.2), 0, 0] });
            w.setVelocity(w.particleCloudState(c).particles[0].body, [1, 2, 3]);
            w.resizeParticleCloud(c, 3);
            compare(w.particleCloudState(c).particles, rows.filter(r => r[1] === -2), "resize");
            w.setParticlePositions(c, [[0, 0, 0.15], [1, 0, radius - 1e-3], [1.3, 0.001, radius - 1e-3]]);
        }
        set(w, c, 0, [0.2, 0, -0.5], [3, 1, 0]);
        set(w, c, 1, [1, 0, 0], [0, 0, 0]);
        set(w, c, 2, [-1, 0, 0], [0, 0, 0]);
        clouds.push(c);
    } else if (id === 1) {
        const c = cloud(w, true, { inertiaXX: [2e-3, 3e-3, 4e-3], inertiaXY: [4e-4, -2e-4, 3e-4], limitSpeed: true,
            maxLinVel: 1.5, maxAngVel: 6 });
        w.addParticle(c, { position: [0, 0, 3] });
        w.addParticle(c, { position: [1, 0, 3] });
        set(w, c, 0, [0.5, 0, 0], [4, -2, 6]);
        set(w, c, 1, [0, 0.3, 0], [-1, 5, 2]);
        w.configureParticleCloud(c, { userLoad: { particle: 0, force: [0.3, -0.2, 2.5], torque: [0.01, 0.02, -0.03] } });
        clouds.push(c);
    } else {
        const fixed = cloud(w, true, { fixed: true });
        w.addParticle(fixed, { position: [0, 0, radius + 0.05] });
        set(w, fixed, 0, [0.4, 0, 0], [0, 2, 0]);
        const loose = cloud(w, false);
        w.addParticle(loose, { position: [1, 0, radius + 1e-3] });
        clouds.push(fixed, loose);
    }
    return { w, clouds };
}

for (let id = 0; id < 4; ++id) {
    const rows = table.filter(r => r[0] === id);
    const { w, clouds } = await scene(id, rows);
    let worst = 0;
    for (let step = 0; step < steps; ++step) {
        if (id === 3 && step === 150) w.configureParticleCloud(clouds[0], { forceToRest: true });
        if (id === 3 && step === 200) w.configureParticleCloud(clouds[0], { mass: 0.3, inertiaXX: [3e-3, 3e-3, 3e-3] });
        w.step(dt);
        const particles = clouds.flatMap(c => w.particleCloudState(c).particles);
        worst = Math.max(worst, compare(particles, rows.filter(r => r[1] === step), `scene ${id} step ${step}`));
    }
    const info = rows.filter(r => r[1] === -1);
    clouds.forEach((c, k) => {
        const s = w.particleCloudState(c);
        assert.deepEqual([s.numParticles, s.numCoordsPosLevel, s.numCoordsVelLevel, +s.active, +s.collide, s.mass,
            ...s.inertiaXX, ...s.inertiaXY, s.maxLinVel, s.maxAngVel, s.sleepTime, s.sleepMinLinVel, s.sleepMinAngVel],
        info[k].slice(2), `scene ${id} getters`);
    });
    console.log(`scene ${id}: ${worst}`);
}

// Rejections leave the cloud and the bodies unchanged; parked bodies come back on growth; JavaScript callbacks.
{
    const w = await world();
    const c = cloud(w, true);
    w.addParticle(c, { position: [0, 0, 1] });
    w.addParticle(c, { position: [1, 0, 1] });
    const before = JSON.stringify(w.particleCloudState(c));
    assert.throws(() => w.addParticleCloud({ radius: -1 }));
    assert.throws(() => w.addParticleCloud({ radius, maxLinVel: 0.1 }));
    assert.throws(() => w.addParticleCloud({ radius, color: 1 }));
    assert.throws(() => w.addParticle(c, { position: [0, 0, NaN] }));
    assert.throws(() => w.addParticle(c, { rotation: [0, 0, 0, 0] }));
    assert.throws(() => w.addParticle(7));
    assert.throws(() => w.resizeParticleCloud(c, 2 ** 14 + 1));
    assert.throws(() => w.setParticlePositions(c, [[0, 1]]));
    assert.throws(() => w.configureParticleCloud(c, { mass: -1 }));
    assert.throws(() => w.configureParticleCloud(c, { inertiaXY: [1, 0, 0] }));
    assert.throws(() => w.configureParticleCloud(c, { maxLinVel: 0.1 }));
    assert.throws(() => w.configureParticleCloud(c, { fixed: 2 }));
    assert.throws(() => w.configureParticleCloud(c, { userLoad: { particle: 2 } }));
    assert.throws(() => w.configureParticleCloud(c, { unknown: 1 }));
    assert.equal(JSON.stringify(w.particleCloudState(c)), before);
    w.resizeParticleCloud(c, 1);
    w.resizeParticleCloud(c, 3);
    const s = w.particleCloudState(c);
    assert.deepEqual(s.particles.map(p => p.body), [1, 2, 3]);
    assert.deepEqual(s.particles.map(p => p.position), [[0, 0, 0], [0, 0, 0], [0, 0, 0]]);
    w.configureParticleCloud(c, { fixed: true, collide: false, limitSpeed: true, maxLinVel: 2, maxAngVel: 3,
        sleepTime: 1.5, sleepMinLinVel: 0.25, sleepMinAngVel: 0.5, clampSpeed: true });
    const t = w.particleCloudState(c);
    assert.deepEqual([t.active, t.collide, t.limitSpeed, t.maxLinVel, t.maxAngVel, t.sleepTime, t.sleepMinLinVel,
        t.sleepMinAngVel], [false, false, true, 2, 3, 1.5, 0.25, 0.5]);
    assert.deepEqual(w.particleCloudColors(c)[0], { color: [1, 1, 1], visible: true });
    const marked = w.particleCloudColors(c, n => [n / 2, 0, 0], n => n === 1);
    assert.deepEqual(marked.map(m => [m.color[0], m.visible]), [[0, false], [0.5, true], [1, false]]);
}
// The raw exports: the clouds of one instance hold at most 2^14 bodies, so one call and repeated calls stay below
// 96 MiB. A second cloud gets only the bodies that remain.
{
    const raw = (await WebAssembly.instantiate(module, {})).exports;
    const cloud = [0.1, 0.01, 1e4, 8e3, 10, 8, 0.4, 0, 65535, 0.2, 2e-3, 2e-3, 2e-3, 0, 0, 0, 0, 0, 0, 0.5, Math.fround(2 * Math.PI)];
    const write = data => {
        const offset = raw.mesh_values(data.length) >>> 0;
        new Float64Array(raw.memory.buffer, offset, data.length).set(data);
    };
    write(cloud);
    assert.equal(raw.particle_cloud_new(), 0);
    assert.equal(raw.particle_cloud_resize(0, 2 ** 14 + 1), -1);
    assert.equal(raw.particle_cloud_resize(0, 2 ** 14), 0);
    write(cloud);
    assert.equal(raw.particle_cloud_new(), 1);
    assert.equal(raw.particle_cloud_resize(1, 1), -1);
    write([0, 0, 1, 1, 0, 0, 0]);
    assert.equal(raw.particle_cloud_add(1), -1);
    assert.equal(raw.particle_cloud_resize(0, 2 ** 14 - 2), 0);
    assert.equal(raw.particle_cloud_resize(1, 3), -1);
    assert.equal(raw.particle_cloud_resize(1, 2), -1);
    const start = raw.memory.buffer.byteLength;
    for (let k = 0; k < 8; k++) {
        write(cloud);
        assert.equal(raw.particle_cloud_new(), 2 + k);
        assert.equal(raw.particle_cloud_resize(2 + k, 2 ** 14), -1);
    }
    assert.equal(raw.memory.buffer.byteLength, start);
    assert.ok(start <= 96 * 2 ** 20, `${start} bytes`);
}
console.log("particle_cloud: ok");
