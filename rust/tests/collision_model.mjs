// Replay tests/collision-model.csv (ChCollisionModel, src/tests/rust/collision-model.sh) through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createCollisionModels } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
// As the native replay; the quaternions come from Math.sin and Math.cos.
const TOL = 1e-15;
const rows = (await readFile(new URL("collision-model.csv", import.meta.url), "utf8")).trim().split("\n")
    .map(l => l.split(",").map(Number));
assert.equal(rows.length, 11);
const models = await createCollisionModels(module);
const rot = (axis, angle) => [Math.cos(angle / 2), ...axis.map(a => a * Math.sin(angle / 2))];
const row = (step, m) => {
    const s = m.state();
    const out = [step, s.numShapes, s.family, s.familyGroup, s.familyMask, Number(m.collidesWith(3)), Number(m.collidesWith(5)),
        s.envelope, s.safeMargin, ...s.localBoundingBox.min, ...s.localBoundingBox.max, ...s.boundingBox.min, ...s.boundingBox.max];
    const last = s.numShapes ? m.shapeInstance(s.numShapes - 1) : null;
    if (last) {
        const types = ["sphere", "ellipsoid", "box", "roundedBox", "cylinder", "roundedCylinder", "capsule"];
        out.push(...last.frame.position, ...last.frame.rotation, types.indexOf(last.shape.type), last.shape.radius ?? 0, last.shape.height ?? 0);
    } else {
        out.push(0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
    }
    let same = 0;
    for (let k = 0; k < s.numShapes; k++) same += Number(replaced && m.shapeInstance(k).shape.contactMethod === "nsc");
    out.push(same);
    return out;
};
let replaced = false;
const m = models.create();
const actual = [row(0, m)];
m.addShape({type: "sphere", material: "nsc", radius: 0.3}, {position: [1, 2, 3], rotation: rot([1, 0, 0], 0.3)});
actual.push(row(1, m));
m.addShape({type: "box", material: "nsc", lengths: [1, 2, 3]}, {position: [-1, 0, 0.5], rotation: rot([0, 0, 1], 0.7)});
actual.push(row(2, m));
m.addCylinder("nsc", 0.2, [0, 0, 0], [1, 1, 1]);
actual.push(row(3, m));
const other = models.create();
other.addShape({type: "capsule", material: "nsc", radius: 0.25, height: 1.5}, {position: [0, 1, 0], rotation: rot([1, 0, 0], 0.5)});
m.addShapes(other, {position: [2, 0, 0], rotation: rot([0, 1, 0], 0.4)});
actual.push(row(4, m));
m.setFamily(3); m.disallowCollisionsWith(5);
actual.push(row(5, m));
m.allowCollisionsWith(5); m.setFamilyGroup(16); m.setFamilyMask(0x00ff);
actual.push(row(6, m));
m.setEnvelope(0.02); m.setSafeMargin(0.004);
actual.push(row(7, m));
m.setContactable(7);
const copy = m.copy();
assert.equal(copy.state().contactable, null);
assert.equal(m.state().contactable, 7);
actual.push(row(8, copy));
m.setAllShapesMaterial("nsc");
replaced = true;
actual.push(row(9, m));
m.clear();
actual.push(row(10, m));
let worst = 0;
actual.forEach((got, i) => {
    assert.equal(got.length, rows[i].length);
    got.forEach((a, k) => {
        const err = a === rows[i][k] ? 0 : Math.abs(a - rows[i][k]);
        worst = Math.max(worst, err);
        assert.ok(err <= TOL, `step ${i} column ${k}: ${a} != ${rows[i][k]}`);
    });
});

// Rejections leave the model unchanged.
const far = models.create();
far.addShape({type: "sphere", radius: 1}, {position: [1e308, 0, 0]});
const saved = m.state();
for (const bad of [() => m.setFamily(15), () => m.setFamily(-1), () => m.allowCollisionsWith(99), () => m.collidesWith(15),
    () => m.setFamilyGroup(3), () => m.setFamilyMask(-1), () => m.setEnvelope(-1), () => m.setSafeMargin(NaN),
    () => m.addShape({type: "sphere", radius: -1}),
    () => m.addShape({type: "sphere", radius: 1}, {rotation: [2, 0, 0, 0]}),
    // Numbers that an i32 parameter would round or wrap.
    () => m.setFamily(0.5), () => m.setFamily(NaN), () => m.setFamily(2 ** 32 + 3), () => m.allowCollisionsWith(2 ** 32 + 5),
    () => m.disallowCollisionsWith(1.5), () => m.collidesWith(2 ** 32), () => m.setFamilyGroup(2 ** 32 + 1),
    () => m.setFamilyMask(2 ** 32 + 255),
    // Finite frames whose product overflows.
    () => m.addShapes(far, {position: [1e308, 0, 0]})]) {
    assert.throws(bad, RangeError);
}
assert.deepEqual(m.state(), saved);
assert.equal(m.shapeInstance(0), null);
assert.equal(m.shapeInstance(2 ** 32), null);
console.log(`collision-model: ${rows.length} steps, largest error ${worst}`);

// The suggested envelope and margin of new models.
{
    const rows = (await readFile(new URL("collision-model-defaults.csv", import.meta.url), "utf8")).trim().split("\n")
        .map(l => l.split(",").map(Number));
    const models = await createCollisionModels(module);
    const row = () => {
        const {envelope, margin} = models.defaults(), s = models.create().state();
        return [envelope, margin, s.envelope, s.safeMargin];
    };
    const old = models.create();
    assert.deepEqual(row(), rows[0]);
    models.setDefaults({envelope: 0.02, margin: 0.004});
    assert.deepEqual(row(), rows[1]);
    for (const bad of [{envelope: -1}, {margin: NaN}, {envelope: 0.5, margin: 1e39}, {system: "bullet"}, {other: 1}])
        assert.throws(() => models.setDefaults(bad), RangeError);
    assert.deepEqual(row(), rows[1]);
    assert.equal(old.state().envelope, rows[0][2]);
    models.setDefaults({system: "smc"});
    assert.deepEqual(row(), rows[2]);
    models.setDefaults({system: "nsc"});
    assert.deepEqual(row(), rows[3]);
}
