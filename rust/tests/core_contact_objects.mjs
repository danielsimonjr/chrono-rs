// Replays the historical and corrected C++ columns of rust/tests/core-contact-objects.csv through
// createNscContact, createSmcContact and createContactContainer of a world and through its contact hooks, with the
// tolerances of core_contact_objects.rs. Then rejections, limits and memory.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const csv = await readFile(new URL("core-contact-objects.csv", import.meta.url), "utf8");
const rows = csv.trim().split("\n").map(line => line.split(",").map(Number));
const table = kind => rows.filter(r => r[0] === kind).map(r => r.slice(1));

class Reader {
    constructor(d) { this.d = d; this.k = 0; }
    take(n) { this.k += n; assert.ok(this.k <= this.d.length); return this.d.slice(this.k - n, this.k); }
    one() { return this.take(1)[0]; }
    rest() { return this.d.slice(this.k); }
    contact() {
        const [a, b] = this.take(2);
        const [pointA, pointB, normal] = [this.take(3), this.take(3), this.take(3)];
        const [depth, effectiveRadius] = this.take(2);
        return { a, b, pointA, pointB, normal, depth, effectiveRadius };
    }
    fields(names) { return Object.fromEntries(this.take(names.length).map((v, i) => [names[i], v])); }
}
const friction = ["staticFriction", "slidingFriction", "rollingFriction", "spinningFriction", "restitution"];
const surface = {
    nsc: [...friction, "cohesion", "dampingF", "compliance", "complianceT", "complianceRolling", "complianceSpinning"],
    smc: [...friction, "youngModulus", "poissonRatio", "adhesion", "adhesionMultDMT", "adhesionSPerko", "kn", "kt", "gn", "gt"],
};
const compositeNsc = surface.nsc;
const compositeSmc = ["E", "G", "mu", "muRoll", "muSpin", "cr", "adhesion", "adhesionMultDMT", "adhesionSPerko", "kn", "kt", "gn", "gt"];

const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const rotate = ([w, ...u], v) => {
    const t = cross(u, v).map(x => 2 * x), c = cross(u, t);
    return v.map((x, i) => x + w * t[i] + c[i]);
};
const turn = (angle, axis) => {
    const s = Math.sin(angle / 2) / Math.sqrt(axis.reduce((n, x) => n + x * x, 0));
    return [Math.cos(angle / 2), ...axis.map(x => x * s)];
};
const pattern = (n, scale) => Array.from({ length: n }, (_, i) => scale * (0.7 * (i + 1) - 2));

// The largest difference relative to max(scale, |expected|).
const error = (actual, expected, scale = 1) => {
    assert.equal(actual.length, expected.length);
    return actual.reduce((worst, a, i) => {
        const e = Math.abs(a - expected[i]) / Math.max(scale, Math.abs(expected[i]));
        return Number.isNaN(e) ? Infinity : Math.max(worst, e);
    }, 0);
};
const worst = {};
const check = (name, actual, expected, bound, scale) => {
    const e = error(actual, expected, scale);
    assert.ok(e <= bound, `${name}: ${e}`);
    worst[name] = Math.max(worst[name] ?? 0, e);
};

const bodies = [
    [[0.4, -1.1, 0.2], 0.7, [1, 2, -1], [0.3, 0, -0.1], [0, 0.2, 0.4], 5],
    [[-0.6, 0.9, 1.3], 2.1, [-2, 1, 3], [1.5, -0.7, 0.2], [0.8, -1.9, 2.6], 2.5],
    [[0.1, 0.2, -0.3], -1.3, [0, 1, 1], [-0.4, 0.6, 0.9], [-3.1, 0.5, 1.2], 0.75],
    [[2, -3, 4], 0.4, [1, 0, 0], [0, 0, 0], [0, 0, 0], 1],
    [[0, 0, 0], 0, [0, 0, 1], [0, 1, 0], [1, 0, 0], 3]];
async function build() {
    const world = await createSystem(module, [0, 0, 0]);
    for (const [k, [position, angle, axis, velocity, omega, mass]] of bodies.entries()) {
        const b = world.addBody({ mass, position, fixed: k === 0 });
        const q = turn(angle, axis);
        if (k === 2) world.setComToReference(b, { position: [0.2, -0.1, 0.35], orientation: turn(0.6, [1, -1, 2]) });
        world.setPosition(b, position);
        world.setOrientation(b, q);
        world.setVelocity(b, velocity);
        world.setAngularVelocity(b, rotate(q, omega));
        if (k === 3) world.setAsleep(b, true);
    }
    return world;
}
function coat(world, body, method, m) {
    world.setMaterial(body, { friction: m.staticFriction, restitution: m.restitution });
    if (method === "nsc") {
        world.setContactResistance(body, { rolling: m.rollingFriction, spinning: m.spinningFriction });
        world.setCohesionImpulse(body, m.cohesion);
        world.setContactCompliance(body, { normal: m.compliance, tangential: m.complianceT, rolling: m.complianceRolling,
            spinning: m.complianceSpinning, damping: m.dampingF });
    } else {
        world.setHertzMaterial(body, { young: m.youngModulus, poisson: m.poissonRatio });
        world.setSmcMaterial(body, { kn: m.kn, kt: m.kt, gn: m.gn, gt: m.gt, adhesion: m.adhesion, adhesionDmt: m.adhesionMultDMT });
    }
}
const geometry = s => [...s.plane.flat(), ...s.coords.position, ...s.coords.rotation];

// ChContactNSC and ChContactNSCrolling.
{
    const world = await build();
    let fresh, count = 0;
    for (const row of table(0)) {
        const d = new Reader(row);
        const contact = d.contact(), composite = d.fields(compositeNsc);
        const [stale, step, c, clamp, recoveryClamp, cached] = d.take(6);
        const cache = d.take(3), reactions = cached ? cache : undefined;
        const expected = d.rest(), n = expected[0];
        const options = { step, c, clamp: clamp === 1, recoveryClamp };
        const run = quirks => {
            const start = stale ? { ...Object.fromEntries(compositeNsc.map(k => [k, 0])), staticFriction: 0.3, slidingFriction: 0.3,
                rollingFriction: 0.02, spinningFriction: 0.01, dampingF: 0.01, compliance: 2e-4, complianceT: 3e-4,
                complianceRolling: 5e-4, complianceSpinning: 7e-4 } : composite;
            const o = world.createNscContact(contact, start, reactions);
            o.setCompiledQuirks(quirks);
            if (stale) {
                const m = o.state().rows.length;
                o.toDescriptor(pattern(m, 1), o.loadConstraintC(new Array(m).fill(0), options));
                o.reset(contact, composite, reactions);
            }
            let s = o.state();
            assert.equal(s.rows.length, n);
            assert.deepEqual(s.contact, contact);
            const out = [n, ...geometry(s), ...s.rows.flatMap(r => r.jacobian.flat()), ...o.contactForce(), ...o.contactTorque(),
                s.friction, s.rollingFriction, s.spinningFriction, ...s.rows.map(r => r.bias)];
            const qc = o.loadConstraintC(new Array(n + 2).fill(0.25), options, 1);
            assert.deepEqual([qc[0], qc[n + 1]], [0.25, 0.25]);
            out.push(...qc.slice(1, n + 1), ...o.state().rows.map(r => r.compliance));
            out.push(...o.loadResidualCqL(new Array(18).fill(0.5), pattern(n + 1, 3), 1.5, 1));
            o.scatterReactions(pattern(n + 1, 2), 1);
            out.push(...o.gatherReactions(new Array(n).fill(0)));
            assert.equal(o.state().reactionCache !== null, cached === 1);
            out.push(...o.state().reactionCache ?? [1.5, -0.25, 0.75]);
            o.biReset();
            o.biLoadC({ step, factor: c, recoveryClamp, clamp: clamp === 1 });
            out.push(...o.injectConstraints().map(r => r.bias));
            o.toDescriptor(pattern(n + 1, 5), qc.slice(0, n + 1), 1);
            o.fetchReact(2.5);
            assert.deepEqual(o.fromDescriptor(new Array(n).fill(0)), pattern(n + 1, 5).slice(1));
            out.push(...o.contactForce(), ...o.contactTorque());
            assert.equal(o.dispose(), true);
            return out;
        };
        if (stale) {
            check("nsc contact", run(true), expected, 5e-15);
            assert.ok(error(run(false), expected) > 1e-3);
            check("nsc contact", run(false), fresh, 5e-15);
        } else {
            check("nsc contact", run(false), expected, 5e-15);
            fresh = expected;
        }
        count++;
    }
    assert.equal(count, 78);
}

// The finite difference stays inside a shallow overlap. Sliding produces no spring.
{
    const world = await createSystem(module, [0, 0, 0]);
    for (let i = 0; i < 2; ++i) world.addBody({ mass: 1, position: [0, 0, 0] });
    world.setSmc({ model: "hooke", useMaterialProperties: false, adhesion: "constant", oneStep: false });
    world.setContactStiff(true);
    const pair = new Reader([5e5, 2e5, 0, 0, 0, 0.5, 0, 0, 0, 1000, 0, 0, 0]).fields(compositeSmc);
    const hit = { a: 0, b: 1, pointA: [1, 0, 0], pointB: [1 - 1e-6, 0, 0], normal: [1, 0, 0],
        depth: -1e-6, effectiveRadius: 0.5 };
    const o = world.createSmcContact(0.001, hit, pair);
    const k = o.jacobianK();
    for (const i of [0, 6]) {
        assert.ok(Math.abs(k[13 * i] - 1000) < 1e-5);
        assert.ok(Math.abs(k[12 * i + 6 - i] + 1000) < 1e-5);
        assert.ok(Math.abs(k[13 * (i + 1)]) < 1e-9);
        assert.ok(Math.abs(k[13 * (i + 2)]) < 1e-9);
    }
    o.dispose();
}

// ChContactSMC.
{
    const models = ["hooke", "hertz", "plainCoulomb", "flores"], laws = ["constant", "dmt", "perko"];
    let count = 0;
    for (const row of table(1)) {
        const d = new Reader(row);
        const contact = d.contact(), composite = d.fields(compositeSmc);
        const [model, props, adhesion, tangential, step] = d.take(5);
        const dx = d.take(12), dw = d.take(12);
        const world = await build();
        world.setSmc({ model: models[model], useMaterialProperties: props === 1, adhesion: laws[adhesion], oneStep: tangential === 1 });
        world.setContactStiff(true);
        assert.equal(world.isContactStiff(), true);
        const o = world.createSmcContact(step, contact, composite);
        const s = o.state();
        check("smc force", [s.penetration, ...s.force, ...s.torque, ...s.forceAbs, ...s.torqueAbs,
            ...o.loadResidualF(new Array(18).fill(0.5), 1.5)], d.take(31), 1e-12);
        assert.deepEqual([o.contactPenetration(), ...o.contactForce(), ...o.contactTorque(), ...o.contactForceAbs(),
            ...o.contactTorqueAbs()], [s.penetration, ...s.force, ...s.torque, ...s.forceAbs, ...s.torqueAbs]);
        const state = (body, i) => {
            const c = world.contactable(body);
            return [c.incrementState(c.stateBlockPos(), dx.slice(6 * i, 6 * i + 6)),
                c.stateBlockVel().map((w, k) => w + dw[6 * i + k])];
        };
        const [A, B] = [state(contact.a, 0), state(contact.b, 1)];
        const force = Math.sqrt(s.forceAbs.reduce((n, x) => n + x * x, 0));
        const scale = m => m.reduce((n, x) => Math.max(n, Math.abs(x)), force);
        const jacobian = (actual, expected) => check("smc jacobians", actual, expected, 1e-7, scale(expected));
        o.setCompiledQuirks(true);
        check("smc q", o.calculateQ(step, A, B), d.take(12), 1e-11);
        const compiled = o.calculateJacobians(step);
        o.setCompiledQuirks(false);
        check("smc q", o.calculateQ(step, A, B), d.take(12), 1e-11);
        jacobian(compiled.K, d.take(144));
        jacobian(compiled.R, d.take(144));
        jacobian(o.jacobianK(), d.take(144));
        jacobian(o.jacobianR(), d.take(144));
        assert.ok(o.jacobianKRM().every(x => x === 0));
        o.loadKrm({ K: 0.3, R: 0.7 });
        jacobian(compiled.K.map((k, i) => 0.3 * k + 0.7 * compiled.R[i]), d.take(144));
        const { K, R, KRM } = o.state().jacobians;
        assert.deepEqual(KRM, K.map((k, i) => k * 0.3 + R[i] * 0.7));
        assert.equal(d.rest().length, 0);
        // Before #479, a stiff contact had no Jacobian.
        o.setCompiledQuirks(true);
        o.reset(step, contact, composite);
        assert.deepEqual([+(o.state().jacobians === null)], table(5)[0]);
        assert.deepEqual([o.jacobianK(), o.jacobianR(), o.jacobianKRM()], [null, null, null]);
        count++;
    }
    assert.equal(count, 24);
}

const change = ({ a, b }, m) => {
    const has = i => a === i || b === i;
    if ("mu" in m) {
        if (has(1)) m.mu = Math.fround(m.mu * 1.25);
        if (has(4)) m.cr = 0.125;
        return undefined;
    }
    // A returned material works as well as a changed one.
    return { ...m, ...has(1) ? { staticFriction: Math.fround(m.staticFriction * 1.25) } : {},
        ...has(4) ? { rollingFriction: 0.0625, compliance: 1e-4 } : {} };
};
const reported = r => [r.a, r.b, ...r.pointA, ...r.pointB, ...r.plane.flat(), r.depth, r.effectiveRadius, ...r.force, ...r.torque,
    r.constraintOffset];

// The two containers.
for (const [code, method] of ["nsc", "smc"].entries()) {
    const world = await build();
    method === "nsc" ? world.setNsc() : world.setSmc();
    for (const row of table(2).filter(r => r[0] === code)) {
        const d = new Reader(row.slice(1));
        coat(world, d.one(), method, d.fields(surface[method]));
    }
    const container = world.createContactContainer();
    assert.equal(container.method, method);
    container.setCompiledQuirks(true);
    for (let pass = 0; pass < 3; pass++) {
        if (pass === 2) {
            assert.equal(world.getAddContactCallback(), null);
            world.registerAddContactCallback(change);
            assert.equal(world.getAddContactCallback(), change);
        }
        const ofPass = (kind, at) => table(kind).filter(r => r[0] === code && r[at] === pass);
        container.beginAddContact();
        assert.equal(container.numContacts(), 0);
        for (const row of ofPass(3, 15)) {
            const d = new Reader(row.slice(1));
            const contact = d.contact(), own = d.one() === 1;
            d.one();
            const materials = [d.fields(surface[method]), d.fields(surface[method])];
            const before = container.numContacts();
            const added = container.addContact(contact, own ? { materials } : {});
            assert.deepEqual([container.numContacts(), container.numConstraintsUnilateral()], d.rest());
            assert.equal(added, container.numContacts() > before);
        }
        container.endAddContact();
        const [row] = ofPass(6, 1), [step, c] = row.slice(2);
        let out;
        if (method === "nsc") {
            const n = container.numConstraintsUnilateral();
            const qc = container.loadConstraintC(new Array(n + 1).fill(0.25), { step, c, clamp: true, recoveryClamp: 0.2 }, 1);
            out = [...qc, ...container.loadResidualCqL(new Array(18).fill(0.5), pattern(n + 1, 0.3), 1.5, 1)];
            container.biReset();
            container.biLoadC({ step, factor: c, recoveryClamp: 0.2, clamp: true });
            out.push(...container.injectConstraints().flatMap(r => [r.bias, r.compliance]));
            container.toDescriptor(pattern(n + 1, 0.4), qc, 1);
            out.push(...container.fromDescriptor(new Array(n).fill(0)));
            container.fetchReact(2.5);
            out.push(...container.gatherReactions(new Array(n).fill(0)));
            container.scatterReactions(pattern(n + 1, 0.6), 1);
        } else {
            out = container.loadResidualF(new Array(18).fill(0.5), 1.5);
        }
        check("container", out, row.slice(4), 5e-14);
        for (const row of ofPass(4, 2)) {
            const stop = row[1], seen = [];
            const n = container.reportAllContacts(r => (seen.push(...reported(r)), seen.length / 26 !== stop));
            assert.equal(n, seen.length / 26);
            check("report", [n, ...seen], row.slice(3), 5e-14);
            container.setCompiledQuirks(false);
            let visited = 0;
            const all = container.numContacts();
            assert.equal(container.reportAllContacts(() => ++visited !== stop), stop === 0 ? all : Math.min(stop, all));
            container.setCompiledQuirks(true);
        }
        container.computeContactForces();
        const forces = bodies.flatMap((_, b) => [...container.contactableForce(b), ...container.contactableTorque(b)]);
        check("container forces", forces, ofPass(7, 1)[0].slice(2), 5e-14);
    }
    assert.ok(container.numContacts() > 3);
    assert.deepEqual(container.contact(0).force.length, 3);
    assert.throws(() => container.contact(container.numContacts()));
    if (method === "smc") {
        // One block for each stiff contact, and none in pre-#479 compatibility mode.
        world.registerAddContactCallback(null);
        world.setContactStiff(true);
        for (const quirks of [false, true]) {
            const stiff = world.createContactContainer();
            stiff.setCompiledQuirks(quirks);
            for (const row of table(3).filter(r => r[0] === 1 && r[15] === 0)) stiff.addContact(new Reader(row.slice(1)).contact());
            stiff.endAddContact();
            stiff.loadKrm({ K: 0.3, R: 0.7 });
            const blocks = stiff.injectKrm();
            assert.equal(blocks.length, quirks ? 0 : stiff.numContacts());
            for (const [i, { bodies, matrix }] of blocks.entries()) {
                const { contact, jacobians: { K, R } } = stiff.contact(i);
                assert.deepEqual(bodies, [contact.a, contact.b]);
                assert.deepEqual(matrix, K.map((k, j) => k * 0.3 + R[j] * 0.7));
            }
        }
    }
    container.removeAllContacts();
    assert.equal(container.numContacts(), 0);
    assert.equal(container.reportAllContacts(() => assert.fail("empty")), 0);
}

const floorContact = (world, k) => {
    const [x, y, z] = world.state(k).position, gap = z - 0.25;
    return gap > 0.01 ? null : { a: 0, b: k, pointA: [x, y, 0], pointB: [x, y, gap], normal: [0, 0, 1], depth: gap, effectiveRadius: 0.25 };
};
const named = (names, values) => Object.fromEntries(names.map((k, i) => [k, values[i]]));
async function balls(method, material, places) {
    const world = await createSystem(module, [0, 0, -9.81]);
    if (method === "smc") world.setSmc();
    for (const [x, z] of places) {
        const b = world.addBody({ mass: 1.5, position: [x, 0, z], fixed: x === 0, inertia: [0.04, 0.05, 0.06] });
        coat(world, b, method, material);
    }
    return world;
}

// A rebound supersedes compliant settling even if no reset occurred.
{
    const world = await createSystem(module, [0, 0, 0]);
    world.addBody({ mass: 1 });
    world.addBody({ mass: 1, position: [0, 0, 0.2499] });
    const material = named(compositeNsc, [0, 0, 0, 0, 1, 0, 0, 1e-4, 2e-4, 0, 0]);
    const contact = world.createNscContact(floorContact(world, 1), material);
    contact.loadConstraintC([0, 0, 0], { step: 0.01, c: 100, recoveryClamp: 0 });
    assert.ok(contact.state().rows.every(r => r.compliance > 0));
    world.setVelocity(1, [0, 0, -1]);
    contact.biLoadC({ step: 0.01, factor: 100, recoveryClamp: 0 });
    assert.deepEqual(contact.state().rows.map(r => r.compliance), [0, 0, 0]);
    contact.dispose();
}

// Steps with the callback and with contacts that have their own materials. A step through the filters is the same step.
{
    const own = [named(surface.nsc, [0.5, 0.5, 0.03, 0.02, 0.7, 0, 0.01, 0, 0, 1e-4, 2e-4]),
        named(surface.smc, [0.4, 0.3, 0, 0, 0.5, 1e6, 0.3, 0.5, 2, 1, 3e5, 1e5, 50, 30])];
    const body = [named(surface.nsc, [0.6, 0.6, 0, 0, 0, 0, 0, 0, 0, 0, 0]),
        named(surface.smc, [0.2, 0.2, 0, 0, 0.8, 4e5, 0.2, 0, 0, 0, 2e5, 2e5, 40, 20])];
    for (const [scene, method] of ["nsc", "smc"].entries()) for (const step of ["step", "stepFiltered", "registered"]) {
        const world = await balls(method, body[scene], [[0, 0], [1, 0.3], [2, 0.2499]]);
        for (const k of [1, 2]) {
            world.setVelocity(k, [0.5, 0.2 * k, k === 1 ? -1 : 0]);
            world.setAngularVelocity(k, [1, -2, 3]);
        }
        let seen = 0;
        world.registerAddContactCallback(({ b }, m) => {
            assert.equal(b, 2);
            seen++;
            Object.assign(m, method === "nsc" ? { staticFriction: 0.5, spinningFriction: 0.03125, rollingFriction: 0.0078125 }
                : { mu: 0.5, cr: 0.25 });
        });
        if (step === "registered") world.registerBroadphaseCallback(() => true);
        let steps = 0;
        for (const row of table(8).filter(r => r[0] === scene)) {
            for (const k of [1, 2]) {
                const contact = floorContact(world, k);
                if (contact) world.addContact(contact, k === 1 ? { materials: [own[scene], own[scene]] } : {});
            }
            step === "stepFiltered" ? world.stepFiltered(row[2], {}) : world.step(row[2]);
            const out = [1, 2].flatMap(k => {
                const s = world.state(k);
                return [...s.position, ...s.orientation, ...s.velocity, ...s.angularVelocity];
            });
            const contacts = [];
            const n = world.reportAllContacts(r => { contacts.push(...reported(r)); });
            check(`${method} step`, [...out, n, ...contacts], row.slice(3), 5e-13);
            steps++;
        }
        assert.equal(steps, 80);
        assert.ok(seen > 10);
    }
}

// Stiff contacts use K and R in the linearized implicit step.
{
    let count = 0;
    for (const row of table(9)) {
        const d = new Reader(row);
        const material = d.fields(surface.smc), step = d.one(), velocity = d.take(3), omega = d.take(3);
        const run = async (stiff, inertContactStiffness = false) => {
            const world = await balls("smc", material, [[0, 0], [3, 0.2475], [6, 0.2475]]);
            world.setContactStiff(stiff);
            world.setCompiledQuirks({ inertContactStiffness });
            for (const k of [1, 2]) {
                world.setVelocity(k, velocity.map(v => v * k));
                world.setAngularVelocity(k, omega);
                world.addContact(floorContact(world, k), { materials: [material, material] });
            }
            world.step(step);
            return [1, 2].flatMap(k => {
                const s = world.state(k), [w, ...u] = s.orientation;
                return [...s.velocity, ...rotate([w, ...u.map(x => -x)], s.angularVelocity)];
            });
        };
        check("stiff step", await run(true), d.rest(), 4e-11);
        const plain = await run(false);
        assert.ok(error(plain, d.rest()) > 1e-4);
        assert.deepEqual(await run(true, true), plain);
        count++;
    }
    assert.equal(count, 12);
}
console.log(worst);

// Rejections leave the objects and the world as they were.
{
    const world = await build();
    const d = new Reader(table(0)[0]);
    const contact = d.contact(), composite = { ...d.fields(compositeNsc), rollingFriction: 0.1 };
    const o = world.createNscContact(contact, composite, [1, 2, 3]);
    const text = JSON.stringify(o.state());
    const state = JSON.stringify(bodies.map((_, i) => world.state(i)));
    for (const bad of [{ ...contact, b: 9 }, { ...contact, b: contact.a }, { ...contact, normal: [0, 0, 1.1] },
        { ...contact, depth: NaN }, { ...contact, effectiveRadius: -1 }, { ...contact, pointA: [0, 1] }])
        assert.throws(() => o.reset(bad, composite));
    assert.throws(() => o.reset(contact, { ...composite, compliance: 1e300 }));
    assert.throws(() => o.reset(contact, { ...composite, other: 1 }));
    assert.throws(() => o.reset(contact, { staticFriction: 1 }));
    assert.throws(() => o.reset(contact, composite, [1e300, 0, 0]));
    for (const f of [-1, NaN, Infinity]) {
        assert.throws(() => o.setFriction(f));
        assert.throws(() => o.setRollingFriction(f));
        assert.throws(() => o.setSpinningFriction(f));
    }
    const six = new Array(6).fill(0);
    assert.throws(() => o.loadConstraintC(six, { step: 0, c: 100, recoveryClamp: 0.1 }));
    assert.throws(() => o.loadConstraintC(six, { step: 0.01, c: 100, recoveryClamp: -1 }));
    assert.throws(() => o.loadConstraintC(six, { step: 0.01, c: 100, recoveryClamp: 0.1 }, 1));
    assert.throws(() => o.biLoadC({ step: 0, factor: 1, recoveryClamp: 0.1 }));
    assert.throws(() => o.scatterReactions(six, 1));
    assert.throws(() => o.scatterReactions(six, -1));
    assert.throws(() => o.gatherReactions(new Array(5).fill(0)));
    assert.throws(() => o.setMultipliers([1, 2]));
    assert.throws(() => o.loadResidualCqL(new Array(5).fill(0), six, 1));
    assert.throws(() => o.toDescriptor(six, [0]));
    assert.throws(() => o.setCompiledQuirks(1));
    assert.equal(JSON.stringify(o.state()), text);
    o.setMultipliers([1, 2, 3, 4, 5, 6]);
    o.fetchReact(2);
    assert.deepEqual(o.contactTorque(), [8, 10, 12]);
    o.setFriction(0.25);
    o.setRollingFriction(0.5);
    o.setSpinningFriction(0.75);
    const { friction, rollingFriction, spinningFriction } = o.state();
    assert.deepEqual([friction, rollingFriction, spinningFriction], [0.25, 0.5, 0.75]);
    assert.equal(o.dispose(), true);
    assert.equal(o.dispose(), false);
    assert.throws(() => o.state());

    // Penalty contacts need setSmc, overlap and a positive step.
    const pair = named(compositeSmc, [5e5, 2e5, 0.4, 0, 0, 0.5, 0, 0, 0, 3e5, 1e5, 50, 30]);
    assert.throws(() => world.createSmcContact(0.01, contact, pair));
    world.setSmc();
    const s = world.createSmcContact(0.01, contact, pair), before = JSON.stringify(s.state());
    assert.equal(s.state().jacobians, null);
    assert.throws(() => s.reset(0.01, { ...contact, depth: 0 }, pair));
    assert.throws(() => s.reset(0, contact, pair));
    assert.throws(() => s.calculateQ(0.01, [six, six], [six, six]));
    assert.throws(() => s.loadResidualF([0, 0, 0, 0, 0], 1));
    const apart = { depth: 0, normal: [0, 0, 1], velocityA: [1, 0, 0], velocityB: [0, 0, 0] };
    assert.deepEqual(s.calculateForceTorque(0.01, apart), { force: [0, 0, 0], torque: [0, 0, 0] });
    assert.throws(() => s.calculateForceTorque(0.01, { ...apart, depth: Infinity }));
    assert.equal(JSON.stringify(s.state()), before);
    world.setSpringDamper();
    assert.throws(() => world.createContactContainer());
    assert.equal(JSON.stringify(bodies.map((_, i) => world.state(i))), state);
}

// A refused composite or a callback that throws fails the step, and the next step does not see its composites.
{
    const material = named(surface.nsc, [0.6, 0.6, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
    const world = await balls("nsc", material, [[0, 0], [1, 0.2499]]);
    const contact = floorContact(world, 1);
    assert.throws(() => world.addContact({ ...contact, b: 9 }));
    assert.throws(() => world.addContact(contact, { materials: [material] }));
    assert.throws(() => world.addContact(contact, { materials: [material, { ...material, staticFriction: -1 }] }));
    world.addContact(contact);
    assert.equal(world.contactCandidates().length, 1);
    assert.equal(world.contactCandidates()[0].composite.staticFriction, Math.fround(0.6));
    const before = JSON.stringify(world.state(1));
    for (const bad of [() => ({ staticFriction: 1 }), (_, m) => { m.cohesion = -1; }, () => { throw new Error("callback"); }]) {
        world.registerAddContactCallback(bad);
        assert.throws(() => world.step(1e-3));
        assert.equal(JSON.stringify(world.state(1)), before);
    }
    assert.throws(() => world.registerAddContactCallback(1));
    world.registerAddContactCallback(null);
    world.step(1e-3);
    assert.equal(world.contactCandidates().length, 0);
    assert.equal(world.reportAllContacts(r => (assert.equal(r.constraintOffset, 5), false), { firstRow: 5 }), 1);
    assert.throws(() => world.reportAllContacts(() => true, { firstRow: -1 }));
    assert.throws(() => world.setContactStiff(1));
}

// Limits: 256 objects, 4096 contacts of one container and 8192 of all, and the memory with all of them.
{
    const { exports: e } = await WebAssembly.instantiate(module);
    e.reset(0, 0, 0);
    e.set_smc(2, 1, 1, 0, 1e-4, 1, 0);
    assert.equal(e.system_contact_method(), 1);
    e.contact_set_stiff(1);
    const [a, b] = [e.add_body(1, 0, 0, 0, 0, 0), e.add_body(1, 0, 0, 1, 0, 0)];
    const send = values => {
        // The allocation can move the memory, so it comes before the buffer is read.
        const offset = e.mesh_values(values.length) >>> 0;
        new Float64Array(e.memory.buffer, offset, values.length).set(values);
    };
    const hit = [a, b, -0.01, 0.25, 0, 0, 1, 0, 0, 0.5, 0, 0, 0.49];
    const lists = [0, 1, 2].map(() => (send([]), e.contact_object_new(2)));
    assert.deepEqual(lists, [0, 1, 2]);
    const add = list => (send([0.01, ...hit]), e.contact_object(list, 43, 0));
    for (const list of [0, 1]) {
        for (let k = 0; k < 4096; k++) assert.equal(add(list), 1);
        assert.equal(add(list), -1);
        assert.equal(e.contact_object(list, 0, 0), 2);
        assert.equal(new Float64Array(e.memory.buffer, e.output_buffer() >>> 0, 2)[0], 4096);
    }
    assert.equal(add(2), -1);
    send([1, 1]);
    assert.equal(e.contact_object(0, 14, 0), 0);
    assert.equal(e.contact_object(0, 48, 0), 4096 * 146);
    assert.equal(e.contact_object(0, 44, 0), 4096 * 29);
    const largest = e.memory.buffer.byteLength;
    assert.ok(largest < 96 << 20, `${largest}`);
    console.log(`memory ${largest}`);
    send([]);
    for (let k = 3; k < 256; k++) assert.equal(e.contact_object_new(2), k);
    assert.equal(e.contact_object_new(2), -1);
    assert.equal(e.contact_object_free(7), 1);
    assert.equal(e.contact_object_free(7), 0);
    assert.equal(e.contact_object_free(256), 0);
    assert.equal(e.contact_object(7, 0, 0), -1);
    assert.equal(e.contact_object_new(2), 7);
    // Vectors of 2^20 numbers and one more.
    send(new Float64Array(1 << 20));
    assert.equal(e.contact_object(2, 13, 0), (1 << 20) - 1);
    send(new Float64Array((1 << 20) + 1));
    assert.equal(e.contact_object(2, 13, 0), -1);
    for (const call of [[0, 99, 0], [0, 2, 2], [0, 20, 0], [0, 30, 0], [256, 0, 0], [0, 46, 5]])
        assert.equal(e.contact_object(...call), -1);
    assert.equal(e.contact_set_stiff(2), 0);
    assert.equal(e.contact_is_stiff(), 1);
    // The fourteen bits of CompiledQuirks, and one more.
    assert.equal(e.system_set_compiled_quirks(16383), 1);
    assert.equal(e.system_set_compiled_quirks(16384), 0);
}
console.log("core_contact_objects.mjs: ok");

// Same two contacts and external law as utest_CH_smc_report.cpp (#906).
{
    const world = await createSystem(module);
    world.setSmc();
    const a = world.addBody({ mass: 1, position: [0, 0, 0] });
    const b = world.addBody({ mass: 1, position: [0, 1.99, 0] });
    world.setAngularVelocity(b, [-2, 0, 3]);
    const list = world.createContactContainer();
    const hit = (pointA, normal) => ({ a, b, pointA, normal, depth: -0.01, effectiveRadius: 0.5,
        pointB: pointA.map((x, i) => x - 0.01 * normal[i]) });
    const centered = hit([0, 1, 0], [0, 1, 0]), oblique = hit([0.5, 1, 0], [0.6, 0.8, 0]);
    const force = [0, 8, 0], couple = [2, 0, -3];
    const close = (actual, expected) => {
        assert.equal(actual.length, expected.length);
        actual.forEach((x, i) => assert.ok(Math.abs(x - expected[i]) < 1e-12, `${x} vs ${expected[i]}`));
    };
    const fill = (...hits) => {
        list.beginAddContact();
        for (const h of hits) assert.equal(list.addContact(h), true);
        list.endAddContact();
    };
    for (const h of [centered, oblique]) {
        fill(h);
        list.setSmcWrench(0, force, couple);
        assert.throws(() => list.setSmcWrench(1, force, couple), RangeError);
        assert.throws(() => list.setSmcWrench(0, [0, 0, 0], [NaN, 0, 1]), RangeError);
        assert.equal(list.reportAllContacts(r => {
            assert.deepEqual([r.a, r.b, r.constraintOffset], [a, b, -1]);
            const global = v => v.map((_, k) => r.plane.reduce((x, axis, i) => x + axis[k] * v[i], 0));
            close(global(r.force), force);
            close(global(r.torque), couple);
        }), 1);
        close(list.loadResidualF(new Array(12).fill(0), 1),
            [0, -8, 0, -2, 0, 3 - 8 * h.pointA[0], 0, 8, 0, 2, 0, -3 + 8 * h.pointB[0]]);
        list.setCompiledQuirks(true);
        list.reportAllContacts(r => close(r.torque, [0, 0, 0]));
        list.setCompiledQuirks(false);
    }
    fill(centered, oblique);
    assert.equal(list.reportAllContacts(() => false), 1);
    const points = [];
    list.reportAllContacts(r => { points.push(r.pointA); close(r.torque, [0, 0, 0]); });
    assert.deepEqual(points, [centered.pointA, oblique.pointA]);
    world.setContactStiff(true);
    fill(centered);
    assert.throws(() => list.setSmcWrench(0, force, couple), RangeError);
    list.dispose();
}
