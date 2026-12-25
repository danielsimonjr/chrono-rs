// The rows of common/installed.rs through WebAssembly: a suspension class of chrono_models installed from its
// description, against the rows that `installed` in src/tests/rust/models-suspension.h writes for the class itself.
import assert from "node:assert/strict";
import { createShaftCoupledSystem } from "../../web/chrono.mjs";

const LOCATION = [1.3, 0, 0.05];
const SAMPLES = [[-0.05, -0.5], [0, 0], [0.05, 0.7], [0.15, 1.5], [-0.2, -2], [0.3, 3], [0.6, 0.2]];
const qmul = (a, b) => [
    a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3], a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1], a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]];
const qaxis = (axis, angle) => [Math.cos(angle / 2), ...axis.map(v => v * Math.sin(angle / 2))];
const turned = (q, v) => qmul(qmul(q, [0, ...v]), [q[0], -q[1], -q[2], -q[3]]).slice(1);
const position = [0.7, -0.4, 0.3];
const rotation = qmul(qmul(qaxis([0, 0, 1], 0.4), qaxis([0, 1, 0], -0.05)), qaxis([1, 0, 0], 0.05));

export async function stand(module, json) {
    const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
    const chassis = system.world.addBody({ mass: 2000, position, fixed: true });
    system.world.setOrientation(chassis, rotation);
    return { system, world: system.world, suspension: system.addSuspension(chassis, json, LOCATION, [4, -6]) };
}

export const rowsOf = (text, variant) => text.trim().split("\n").map(line => line.split(","))
    .filter(r => Number(r[0]) === variant)
    .map(r => (r[1] === "G" ? { kind: "G", name: r[2], values: r.slice(3).map(Number) } : { kind: r[1], values: r.slice(2).map(Number) }));

// The rows of the port: all kinds but the rods, whose number is compared.
export function dump({ system, world, suspension }, expected) {
    const { handle } = suspension;
    const frame = { position, rotation };
    const { mass } = system.suspensionInertia(handle, frame, LOCATION, { compiledQuirks: true });
    const inertia = suspension.shafts.map(id => system.train.shaftMotion(id).inertia);
    const rows = [{ kind: "T", values: [Number(suspension.steerable), Number(suspension.independent), suspension.track, mass, ...inertia] }];
    const shapes = system.suspensionShapes(handle, frame, LOCATION, { compiledQuirks: true });
    const bodies = expected.filter(r => r.kind === "B").length;
    for (let id = 1; id <= bodies; id++) {
        const s = world.state(id), { inertia: j } = world.inertiaTensors(id);
        const axes = [[1, 0, 0], [0, 1, 0], [0, 0, 1]].map(v => turned(s.orientation, v));
        const at = (r, c) => axes.reduce((sum, u, m) => sum + axes.reduce((t, w, n) => t + u[r] * j[m][n] * w[c], 0), 0);
        const speed = [...s.velocity], w = [...s.angularVelocity];
        world.setVelocity(id, [1, 0, 0]);
        const kg = world.linearMomentum(id)[0];
        world.setVelocity(id, speed);
        rows.push({ kind: "B", values: [kg, ...s.position, at(0, 0), at(1, 1), at(2, 2), at(0, 1), at(0, 2), at(1, 2), ...speed, ...w] });
    }
    assert.throws(() => world.state(bodies + 1), RangeError);
    for (const c of shapes.cylinders) {
        const { position: p, orientation: q } = world.state(c.body);
        rows.push({ kind: "C", values: [...p, ...c.ends.flatMap(v => turned(q, v).map((x, k) => x + p[k])), c.radius] });
    }
    const count = kind => expected.filter(r => r.kind === kind).length;
    for (let id = 0; id < count("L"); id++) {
        const { points, restLength } = world.springGeometry(id);
        rows.push({ kind: "L", values: [...points.flat(), restLength, world.springState(id).force] });
    }
    assert.equal(shapes.links.filter(l => l.type === "distance").length, count("D"));
    for (const { name } of expected.filter(r => r.kind === "G")) {
        const element = name.match(/^(get.*)Force/)?.[1];
        const rest = expected.find(r => r.name === `${element}RestLength`)?.values[0] ?? 0;
        const value = system.suspensionGetter(handle, name, element ? SAMPLES.map(([dx, v]) => [rest + dx, v]) : []);
        rows.push({ kind: "G", name, values: [value].flat() });
    }
    return rows;
}

// Largest difference relative to max(1, |value|); every row but the rods has one partner, the nearest of its kind.
export function compare(ours, expected, tolerance, context) {
    // A closed air spring gives NaN in C++ (a power of a negative height) and an infinite force in the port.
    // The last value of a spring row is its force, which cancels at the free length: its unit is 1 kN there.
    const unit = (kind, i, n) => (kind === "L" && i === n - 1 ? 1e3 : 1);
    const gap = (kind, a, b) => (a.length === b.length
        ? Math.max(...a.map((x, i) => (Number.isNaN(b[i]) && x === Infinity ? 0 : Math.abs(x - b[i]) / Math.max(unit(kind, i, b.length), Math.abs(b[i]))))) : Infinity);
    const left = [...ours];
    let worst = 0;
    for (const row of expected.filter(r => r.kind !== "D")) {
        const errors = left.map(({ kind, name, values: v }) => {
            if (kind !== row.kind || name !== row.name) return Infinity;
            const same = gap(kind, v, row.values);
            return kind === "C" ? Math.min(same, gap(kind, [...v.slice(0, 3), ...v.slice(6, 9), ...v.slice(3, 6), v[9]], row.values)) : same;
        });
        const error = Math.min(...errors);
        assert.ok(error <= tolerance, `${context}: ${row.kind} ${row.name ?? ""} ${row.values} is off by ${error}`);
        worst = Math.max(worst, error);
        left.splice(errors.indexOf(error), 1);
    }
    assert.equal(left.length, 0, context);
    return worst;
}
