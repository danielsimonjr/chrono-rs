// Replay fea-ffrf-contact.{csv,txt} (the contact node clouds, the bounding box and the internal state of ChFfrfBody.h)
// through WebAssembly; see fea_ffrf_contact.rs for the tolerances.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createFfrfBody } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const CONTACT_TOLERANCE = 1e-12, STATE_TOLERANCE = 5e-12, DT = 1e-3;
const fixture = name => readFile(new URL(name, import.meta.url), "utf8");
const rows = new Map();
for (const line of (await fixture("fea-ffrf-contact.csv")).trim().split("\n")) {
    const [m, law, code, ...v] = line.split(",").map(Number);
    const key = `${m},${law},${code}`;
    if (!rows.has(key)) rows.set(key, []);
    rows.get(key).push(v);
}
const documents = [await fixture("fea-ffrf-body-xyz.json"), await fixture("fea-ffrf-body-rot.json")];
const largest = v => Math.max(1e-300, ...v.map(Math.abs));
function compare(label, actual, expected, tolerance, scale) {
    assert.equal(actual.length, expected.length, label);
    const worst = Math.max(0, ...actual.map((a, i) => Math.abs(a - expected[i]))) / scale;
    assert.ok(worst <= tolerance, `${label}: ${worst}`);
    return worst;
}
const material = v => ({ friction: v[0], restitution: v[1], young: v[2], poisson: v[3], kn: v[4], gn: v[5], kt: v[6], gt: v[7] });
const frame = v => ({ position: v.slice(0, 3), rotation: v.slice(3, 7) });
const settings = law => ({ envelope: 0.02, margin: 0.005, materialProperties: law === 0, law: ["default", "hooke", "hertz"][law] });
const create = m => createFfrfBody(module, { text: documents[m], gravity: [0.3, -0.2, -9.81] });
const aabb = body => { const b = body.totalAABB(); return [...b.min, ...b.max]; };
// The state of a record: time, positions, velocities, reactions, then the free box.
const split = (body, row) => {
    const np = body.numPositions, nv = body.numVelocities;
    return { time: row[1], x: row.slice(2, 2 + np), v: row.slice(2 + np, 2 + np + nv), reactions: row.slice(2 + np + nv, 8 + np + nv),
        box: row.slice(8 + np + nv) };
};

// Contacts (geometry, forces), states, bounding boxes, collision models.
const worst = [0, 0, 0, 0, 0];
let total = 0;
for (const m of [0, 1]) {
    for (const law of [0, 1, 2]) {
        const get = code => rows.get(`${m},${law},${code}`);
        const body = await create(m), scene = get(0)[0], boxes = get(7)[0];
        const check = k => {
            const e = boxes.slice(6 * k, 6 * k + 6);
            worst[3] = Math.max(worst[3], compare("box", aabb(body), e, 1e-14, largest(e)));
        };
        check(0);
        // The settings may follow the first surface.
        assert.equal(body.addContactNodeCloud(material(scene.slice(30)), 0.04), 0);
        body.setContact(settings(law));
        check(1);
        assert.equal(body.addContactNodeCloud(material(scene.slice(38)), 0.06, [0]), 1);
        check(2);
        for (const b of [0, 1]) {
            const v = scene.slice(11 * b);
            assert.equal(body.addContactBox({ frame: frame(v.slice(4)), lengths: v.slice(0, 3), mass: v[3], material: material(scene.slice(22)) }), b);
        }
        const states = get(1).map(r => split(body, r)), reports = get(3), totals = get(2);
        const nv = body.numVelocities;
        body.scatter({ ...states[0], a: new Array(nv).fill(0) });
        const forceScale = Math.max(...reports.map(r => largest(r.slice(15, 18))));
        const speed = Math.max(...states.map(s => largest(s.v)));
        const reaction = Math.max(forceScale, ...states.map(s => largest(s.reactions)));
        for (let k = 1; k < states.length; k++) {
            const free = states[k - 1].box;
            body.moveContactBox(1, { frame: frame(free), velocity: free.slice(7, 10), angularVelocity: free.slice(10) });
            const contacts = body.computeContacts(DT).sort((a, b) => a.box - b.box || a.surface - b.surface || a.node - b.node);
            const expected = reports.filter(r => r[0] === k);
            assert.equal(contacts.length, expected.length, `${m} ${law} step ${k}`);
            const sum = new Array(6).fill(0);
            contacts.forEach((c, i) => {
                const e = expected[i], label = `${m} ${law} step ${k} contact ${i}`;
                assert.deepEqual([c.surface, c.node, c.box], e.slice(1, 4), label);
                worst[0] = Math.max(worst[0], compare(label, [...c.pointSurface, ...c.pointBox, ...c.normal, c.distance, c.radius], e.slice(4, 15),
                    CONTACT_TOLERANCE, 1));
                worst[1] = Math.max(worst[1], compare(label, c.force, e.slice(15, 18), CONTACT_TOLERANCE, forceScale));
                c.force.forEach((f, j) => { sum[3 * c.box + j] += f; });
                total++;
            });
            compare(`${m} ${law} step ${k} sum`, sum, totals[k - 1].slice(2, 8), CONTACT_TOLERANCE, forceScale);
            body.step(DT, { recoverySpeed: 0.6 });
            const state = body.state(), after = states[k], label = `${m} ${law} state ${k}`;
            assert.ok(Math.abs(state.time - after.time) < 1e-14);
            for (const e of [compare(label, state.x, after.x, STATE_TOLERANCE, 1), compare(label, state.v, after.v, STATE_TOLERANCE, speed),
                compare(label, state.reactions, after.reactions, STATE_TOLERANCE, reaction)]) worst[2] = Math.max(worst[2], e);
            const frames = get(4).find(r => r[0] === k);
            if (frames) {
                const points = [0, 1].flatMap(i => body.contactSurface(i).points).flatMap(p => [...p.position, ...p.rotation]);
                worst[4] = Math.max(worst[4], compare("frames", [...aabb(body), ...points], frames.slice(1), STATE_TOLERANCE, 1));
            }
        }

        // SaveInternalState and LoadInternalState at the state of step 40.
        const expected = get(5)[0], a = get(8)[0], at = { ...states[40], a };
        assert.equal(body.supportsCheckpoint(), true);
        body.scatter(at);
        compare("saved", body.saveInternalState(), expected, 1e-14, largest(expected));
        body.scatter({ ...at, a: new Array(nv).fill(0) });
        body.loadInternalState(expected);
        if (m === 1) {
            const loaded = body.state(), rates = get(6)[0];
            const count = body.boundaryNodes().length;
            const actual = Array.from({ length: count }, (_, i) => [...loaded.v.slice(6 * i + 3, 6 * i + 6), ...loaded.a.slice(6 * i + 3, 6 * i + 6)]).flat();
            compare("rates", actual, rates, 1e-14, largest(rates));
        }
        const kept = body.state();
        const bad = [expected.slice(0, -1), [...expected, 0], [expected[0] + 1, ...expected.slice(1)], [expected[0], 1, ...expected.slice(2)]];
        if (m === 1) bad.push(expected.map((x, i) => i === 7 ? NaN : x));
        for (const entries of bad) assert.throws(() => body.loadInternalState(entries));
        assert.deepEqual(body.state(), kept);
    }
}
assert.equal(total, [...rows].filter(([k]) => k.endsWith(",3")).reduce((n, [, r]) => n + r.length, 0));

const messages = (await fixture("fea-ffrf-contact.txt")).trim().split("\n").map(l => l.split("\t"));
const inputs = { zero: [0, []], nan: [NaN, []], range: [0.01, [100]], repeated: [0.01, [1, 0, 1]] };
for (const m of [0, 1]) {
    const body = await create(m), soft = {};
    const own = messages.filter(([label]) => label.startsWith(`${m} `));
    assert.equal(own.length, 4);
    for (const [label, message] of own) {
        const [radius, nodes] = inputs[label.slice(2)];
        // The boundary refuses a list longer than the nodes before the body does.
        const expected = nodes.length > body.boundaryNodes().length ? /invalid size/ : { message };
        assert.throws(() => body.addContactNodeCloud(soft, radius, nodes), expected);
    }
    assert.throws(() => body.contactSurface(0));
    for (const radius of [-1, Infinity, 1e300, 1e-60]) assert.throws(() => body.addContactNodeCloud(soft, radius));
    const place = { position: [0, 0, 0], rotation: [1, 0, 0, 0] }, lengths = [1, 1, 1], wrong = { young: -1 };
    assert.throws(() => body.addContactNodeCloud(wrong, 0.1));
    for (const box of [{ frame: { position: [NaN, 0, 0] }, lengths, material: soft }, { frame: place, lengths: [0, 0, 0], material: soft },
        { frame: place, lengths, mass: 0, material: soft }, { frame: place, lengths, material: wrong }]) assert.throws(() => body.addContactBox(box));
    assert.throws(() => body.moveContactBox(0, { frame: place }));
    assert.equal(body.addContactBox({ frame: place, lengths, material: soft }), 0);
    assert.throws(() => body.moveContactBox(0, { frame: place, velocity: [Infinity, 0, 0] }));
    body.moveContactBox(0, { frame: { position: body.boundaryNodes()[0].position } });
    body.addContactNodeCloud(soft, 0.1);
    for (const dt of [0, -1e-3, NaN]) assert.throws(() => body.computeContacts(dt));
    assert.throws(() => body.setContact({ envelope: -1 }));
    assert.throws(() => body.setContact({ law: "coulomb" }));
    assert.ok(body.computeContacts(DT).length > 0);
    const loaded = body.loadResidualF();
    body.clearContactSurfaces();
    assert.deepEqual(body.contacts(), []);
    assert.notDeepEqual(body.loadResidualF(), loaded);
    assert.deepEqual(body.computeContacts(DT), []);
}
console.log(`fea_ffrf_contact: ${total} contacts, errors ${worst.map(e => e.toExponential(1)).join(" ")} (geometry, force, state, box, frames)`);
