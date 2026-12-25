// The items of a system as one list, its hooks and its update flag against a compiled ChSystem: rust/tests/system-items.csv.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, createSystemOf } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const text = await readFile(new URL("system-items.csv", import.meta.url), "utf8");
const rows = text.trim().split("\n").map(line => line.split(",").map(Number));
assert.equal(rows.length, 17);
assert.ok(rows.every(r => r.length === 46));

// The bound for the time, the states of the external item and the height of the body: one rounding. Measured: 0.
const tolerance = 2.3e-16, dt = 1 / 1024;
const ball = (z, options = {}) => ({ mass: 1000 * 4 / 3 * Math.PI * 0.125, radius: 0.5, position: [0, 0, z], ...options });
const ode = c => ({ type: "linear", a: [[-1, 0], [0, -1]], b: [0, 0], c: [c, -c], omega: 2, initial: [1, c] });
const extra = { a: 0, b: 1, depth: 0.01, normal: [0, 0, 1], pointA: [0, 0, 0], pointB: [0, 0, 0.01] };
const same = (a, b) => a.kind === b.kind && a.index === b.index;

const w = await createSystem(module, [0, 0, -10]);
let ends = 0, links = [], row = 0, worst = 0, samples = 0;
w.setEndOfStepCallback(world => {
    assert.equal(world, w);
    ends++;
});
const step = n => { for (let i = 0; i < n; i++) w.step(dt); };
// Only bodies 0 and 1 and shaft 0 occur here.
const alive = (count, exists) => Array.from({ length: count }, (_, i) => i).filter(exists);
const bodies = () => alive(2, i => { try { w.state(i); return true; } catch { return false; } });
function check(name = () => {}) {
    const before = bodies().length, updated = w.isUpdated();
    w.flushBatch();
    name();
    const b = bodies(), s = w.shaftIds(), l = w.links(), o = w.otherItems();
    const got = [before, b.length, s.length, l.length, w.numLinksActive(), o.length, o.length, +updated, w.computeCollisions(), ends];
    const lists = [b.map(index => ({ kind: "body", index })), Array.from(s, index => ({ kind: "shaft", index })), l, o];
    const place = item => {
        if (item === null) return -1;
        const kind = lists.findIndex(list => list.some(i => same(i, item)));
        assert.ok(kind >= 0);
        return 100 * kind + lists[kind].findIndex(i => same(i, item));
    };
    for (const name of "abcdefg") got.push(place(w.search(name)), place(w.searchLink(name)), place(w.searchOtherItem(name)));
    for (let i = 0; i < 4; i++) got.push(l[i] ? links.findIndex(k => same(k, l[i])) : -1);
    const dump = w.showHierarchy(1);
    for (const word of ["    BODY: ", "      MARKER: ", "      FORCE: ", "    SHAFT: ", "    LINK: ", "    PHYSICS ITEM: "]) {
        got.push(dump.split("\n" + word).length - 1);
    }
    // The compiled ChLinkLock adds a marker to each of its bodies (event 3), which stay when it is removed; a joint of this
    // system holds its own frames.
    const want = rows[row].slice(), ownMarkers = row < 3 ? 0 : row < 16 ? 2 : 1;
    want[38] -= ownMarkers;
    assert.deepEqual(got, want.slice(2, 43), `event ${row}`);
    const state = o.length ? w.externalState(o.at(-1).index).states : [0, 0];
    const reals = [w.time, ...state, b.length > 1 ? w.state(1).position[2] : 0];
    [want[1], ...want.slice(43)].forEach((x, i) => {
        const error = Math.abs(reals[i] - x) / Math.max(1, Math.abs(x));
        assert.ok(error <= tolerance, `event ${row}: ${reals[i]} vs ${x}`);
        worst = Math.max(worst, error);
    });
    samples += 45;
    row++;
}

check();
assert.deepEqual(w.add("body", ball(0, { fixed: true })), { kind: "body", index: 0 });
w.setItemName({ kind: "body", index: 0 }, "a");
w.addBatch("body", ball(3));
assert.equal(w.batchLength(), 1);
check(() => w.setItemName({ kind: "body", index: 1 }, "b"));
w.addBatch("shaft", { inertia: 1 });
assert.deepEqual(w.flushBatch(), [{ kind: "shaft", index: 0 }]);
w.setItemName({ kind: "shaft", index: 0 }, "c");
check();
links = [w.add("link", "addSpring", 0, 1, 3, 50, 0), w.add("link", "addPrismatic", 1, 0, [0, 0, 0], [0, 0, 1]),
    w.add("link", "addTorsion", 0, 1, [0, 0, 1], 1, 0)];
assert.deepEqual(links, [{ kind: "spring", index: 0 }, { kind: "joint", index: 0 }, { kind: "torsion", index: 0 }]);
assert.equal(w.itemName(links[0]), null);
["d", "e", "e"].forEach((name, i) => {
    w.setItemName(links[i], name);
    assert.equal(w.itemName(links[i]), name);
});
check();
step(1);
check();
const first = w.add("ode", ode(0.5)), second = { kind: "external", index: 1 };
w.setItemName(first, "b");
check();
w.addBatch("ode", ode(0.25));
w.addMarker(1);
w.addForce(1);
step(16);
assert.equal(w.batchLength(), 0);
w.setItemName(second, "f");
check();
w.forceUpdate();
check();
const handle = w.registerCustomCollisionCallback(() => [extra]);
step(1);
check();
w.unregisterCustomCollisionCallback(handle);
assert.throws(() => w.unregisterCustomCollisionCallback(handle), RangeError);
step(1);
check();
w.removeItem(first);
assert.throws(() => w.removeItem(first), RangeError);
assert.throws(() => w.externalState(0), RangeError);
check();
step(8);
check();
w.removeItem(links[1]);
check();
{
    const { x, v } = w.stateGather();
    // The states of the free body come first.
    assert.equal(x[2], w.state(1).position[2]);
    x[2] = 0.96875;
    w.stateScatter(x, v, w.time);
    assert.equal(w.state(1).position[2], 0.96875);
}
check();
w.update(2.5);
check();
assert.equal(w.removeAllOtherItems(), 1);
w.removeItem({ kind: "shaft", index: 0 });
check();
w.removeAllLinks();
w.removeItem({ kind: "body", index: 1 });
check();
assert.equal(row, rows.length);

// Refused calls.
for (const kind of ["body", "shaft", "joint", "spring", "torsion", "mesh", "external"]) {
    const item = { kind, index: 9 };
    assert.throws(() => w.removeItem(item), RangeError);
    assert.throws(() => w.setItemName(item, "x"), RangeError);
    assert.equal(w.itemName(item), null);
}
assert.throws(() => w.removeItem({ kind: "wheel", index: 0 }), RangeError);
assert.throws(() => w.addBatch("wheel"), RangeError);
assert.throws(() => w.update(NaN), RangeError);
assert.throws(() => w.showHierarchy(65), RangeError);
assert.throws(() => w.setEndOfStepCallback(1), RangeError);
assert.throws(() => w.registerCustomCollisionCallback(null), RangeError);

// A refused item of the batch fails the step and stays; flushBatch() takes it out and leaves the ones after it.
{
    const s = await createSystem(module);
    s.addBatch("body", ball(0));
    s.addBatch("ode", { type: "linear" });
    s.addBatch("body", ball(3));
    assert.throws(() => s.step(dt), RangeError);
    assert.deepEqual([s.batchLength(), s.time, s.search("nothing")], [2, 0, null]);
    assert.throws(() => s.flushBatch(), RangeError);
    assert.deepEqual(s.flushBatch(), [{ kind: "body", index: 1 }]);
    // A penetrating contact of the callback pushes the bodies apart; a refused one fails the step.
    let contact = { ...extra, depth: -0.01 };
    s.registerCustomCollisionCallback(() => [contact]);
    assert.equal(s.computeCollisions(), 1);
    s.step(dt);
    assert.ok(s.state(1).velocity[2] > 0);
    contact = { ...extra, b: 7 };
    assert.throws(() => s.step(dt), RangeError);
    assert.throws(() => s.computeCollisions(), RangeError);
    assert.equal(s.time, dt);
}
// A step inside the callback of the end of a step does not call it again, and the callback can take itself out.
{
    const s = await createSystem(module);
    let calls = 0;
    s.setEndOfStepCallback(world => {
        calls++;
        if (calls < 9) world.step(dt);
        if (calls === 2) world.setEndOfStepCallback(null);
    });
    s.step(dt);
    assert.deepEqual([calls, s.time], [1, 2 * dt]);
    s.step(dt);
    s.step(dt);
    assert.deepEqual([calls, s.time], [2, 5 * dt]);
    // One that fails stays.
    s.setEndOfStepCallback(() => { calls++; throw new Error("stop"); });
    for (let i = 0; i < 2; i++) assert.throws(() => s.step(dt), /stop/);
    assert.equal(calls, 4);
    // reset() inside the callback forgets it.
    s.setEndOfStepCallback(world => { calls++; world.reset(); });
    s.step(dt);
    s.step(dt);
    assert.deepEqual([calls, s.time], [5, dt]);
}
// The contacts of a custom collision callback join those of addContact, which keep their own materials, and the callback of
// registerAddContactCallback sees them: the same step as with addContact alone, bit for bit.
{
    const contact = x => ({ ...extra, depth: -0.01, pointA: [x, 0, 0.5], pointB: [x, 0, 0.49], effectiveRadius: 0 });
    const material = { staticFriction: 0.05, slidingFriction: 0.05 }, own = { materials: [material, material] };
    const world = async () => {
        const s = await createSystemOf(module, "nsc");
        s.addBody(ball(0));
        s.addBody(ball(3));
        s.setVelocity(1, [2, 0, -1]);
        const seen = [];
        s.registerAddContactCallback((c, m) => {
            seen.push(c.pointA[0]);
            Object.assign(m, { staticFriction: 0.125, slidingFriction: 0.125 });
        });
        return { s, seen };
    };
    const state = s => [0, 1].map(k => s.state(k));
    const added = await world();
    added.s.addContact(contact(0), own);
    added.s.addContact(contact(0.25));
    const candidates = added.s.contactCandidates();
    assert.equal(candidates.length, 1);
    added.s.step(dt);
    for (const filtered of [false, true]) {
        const called = await world();
        called.s.addContact(contact(0), own);
        called.s.registerCustomCollisionCallback(() => [contact(0.25)]);
        assert.deepEqual(called.s.contactCandidates(), candidates);
        assert.equal(called.s.computeCollisions(), 2);
        const refused = called.s.registerCustomCollisionCallback(() => [{ ...extra, b: 7 }]);
        assert.throws(() => called.s.step(dt), RangeError);
        called.s.unregisterCustomCollisionCallback(refused);
        filtered ? called.s.stepFiltered(dt, {}) : called.s.step(dt);
        assert.deepEqual(state(called.s), state(added.s));
        assert.deepEqual(called.seen, [0.25]);
        // Neither contact stays for the next step.
        called.s.unregisterCustomCollisionCallback(0);
        assert.equal(called.s.computeCollisions(), 0);
    }
    const plain = await world();
    plain.s.registerAddContactCallback(null);
    for (const x of [0, 0.25]) plain.s.addContact(contact(x));
    plain.s.step(dt);
    assert.notDeepEqual(state(plain.s), state(added.s));
}
console.log(`system items: ${samples} samples, largest error ${worst.toExponential(1)}`);
