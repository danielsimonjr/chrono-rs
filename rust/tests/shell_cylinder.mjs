// Motion and contact impulses of cylinders and a capsule on a swept BST shell.
import assert from "node:assert/strict";
import { filteredGroup, near, pairedPanel, replay, rollback, sweep } from "./common/shell_primitive.mjs";

function cylinderAt(orientation, coreSupport = 1, spin = 0) {
    return {
        create(world, x, margin, y) {
            const z = (0.125 - margin) * coreSupport + margin;
            const id = world.addBody({ mass: 1, cylinder: [0.125, 0.25], position: [x, y, z] });
            world.setMeshCylinderMargin(id, margin);
            world.setOrientation(id, orientation);
            if (spin) world.setAngularVelocity(id, [0, spin, 0]);
            return id;
        },
        contacts: (group, ...args) => group.cylinderContacts(...args),
    };
}

// Axis (4/5, 0, 3/5). Both core dimensions shrink by the rim radius.
const cylinder = cylinderAt([2, 0, 1, 0].map(v => v / Math.sqrt(5)), 7 / 5);
const hit = await replay(cylinder, new URL("./shell-cylinder.csv", import.meta.url), 154, 162);
// Bullet's witness lies on a chord across the rounded lower rim.
const [x, y, z] = hit.pointB;
const radial = Math.hypot(0.6 * x - 0.8 * (z - 11 / 64), y) - 15 / 128;
const axial = -(0.8 * x + 0.6 * (z - 11 / 64)) - 15 / 128;
assert.ok(radial > 0 && axial > 0 && Math.hypot(radial, axial) < 1 / 128);
assert.ok(hit.normal[2] > 0.999 && hit.force[2] > 4);

const sharp = await filteredGroup(cylinder);
near(sharp.pointB, [4 - 1 / 40, 0, 0], 1e-10);
assert.ok(Math.abs(sharp.depth + sweep) < 1e-10);
await rollback(cylinder);

// The final eight witnesses carry no load. Check each witness relative
// to the moving cylinder axis before applying the contact impulse.
for (const [name, angle, spin, total] of [
    ["cap", 0, 0, 168],
    ["side", Math.PI / 2, 0, 168],
    ["tip", 0, 1, 162],
]) {
    const orientation = [Math.cos(angle / 2), 0, Math.sin(angle / 2), 0];
    const file = new URL(`./shell-cylinder-${name}.csv`, import.meta.url);
    await replay(cylinderAt(orientation, 1, spin), file, total - 8, total, {
        gapTolerance: 6e-9,
        tolerance: name === "tip" ? 2e-13 : 1e-13,
        inspect(step, arm, [w, x, y, z]) {
            const axis = [2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)];
            const axial = arm.reduce((sum, v, i) => sum + v * axis[i], 0);
            const radial = Math.hypot(...arm.map((v, i) => v - axial * axis[i]));
            if (name === "tip") {
                // The initially upright cylinder tips onto its rounded rim,
                // returns to the cap and briefly revisits the rim after unloading.
                const onRim = (step >= 4 && step < 134) || (step >= 156 && step < 160);
                assert.equal(radial > 15 / 128, onRim, `rim at step ${step}`);
                assert.ok(axial < -15 / 128);
                const localX = (1 - 2 * (y * y + z * z)) * arm[0] +
                    2 * (x * y + w * z) * arm[1] + 2 * (x * z - w * y) * arm[2];
                assert.equal(localX < 0, step >= 145, `cap side at step ${step}`);
            } else if (name === "cap") {
                assert.ok(Math.abs(axial + 0.125) < 1e-7 && radial < 15 / 128);
                if (step === 8 || step === 11) assert.ok(radial < 0.03);
                if (step === 9 || step === 10) assert.ok(radial > 0.1);
            } else {
                assert.ok(radial > 15 / 128 && radial <= 0.125 + 1e-7);
                if (step === 12 || step === 14) assert.ok(axial < -15 / 128);
                if (step === 13) assert.ok(axial > 0 && axial < 15 / 128);
                if (step === 167) assert.ok(axial > 15 / 128);
            }
        },
    });
}

// The two faces unload on consecutive steps. Keep their force arms separate.
const horizontal = cylinderAt([Math.cos(Math.PI / 4), 0, Math.sin(Math.PI / 4), 0]);
await replay(horizontal, new URL("./shell-cylinder-pair.csv", import.meta.url), [[109, 108]], 233, {
    gapTolerance: 2 ** -27, pairedPanel,
});

// Opposite velocities reverse which face unloads first on the second body.
await replay(horizontal, new URL("./shell-cylinder-two.csv", import.meta.url), [[106, 105], [105, 106]], 454, {
    gapTolerance: 2 ** -27, pairedPanel,
    tolerance: 1e-13,
    bodies: [-0.25, 0.25].map(x => ({ x, y: x, speed: [-x, 0, -0.125] })),
});

// The cylinders strike one another while both are still loading the panel.
// Their rigid-only reactions continue after the shell witnesses separate.
await replay(horizontal, new URL("./shell-cylinder-impact.csv", import.meta.url), [[106, 105], [105, 106]], 454, {
    gapTolerance: 2 ** -27, pairedPanel, rigidHits: 268, tolerance: 1e-11,
    bodies: [-1, 1].map(s => ({ x: s * 17 / 128, y: s * 14 / 128, speed: [-s * 0.25, 0, -0.125] })),
});

// The upright capsule starts over face 1, close enough to also load the
// diagonal edge of face 0. Both contacts persist for eight unloaded steps.
const capsule = {
    create(world, x) {
        world.setMeshContactMode("scalar");
        return world.addBody({ mass: 1, capsule: [0.125, 0.25], position: [x, 0, 0.25] });
    },
    contacts: (group, ...args) => group.capsuleContacts(...args),
};
const edge = await replay(capsule, new URL("./shell-capsule-seam.csv", import.meta.url), [[108, 108]], 232, {
    pairedPanel, bodies: [{ x: -1 / 64 }], gapTolerance: 6e-9, tolerance: 1e-12,
});
assert.equal(edge.face, 0);
const distance = Math.hypot(1 / 128, 1 / 128, 1 / 8);
near(edge.normal, [-1 / 128, 1 / 128, 1 / 8].map(v => v / distance), 1e-7);
assert.ok(Math.abs(edge.depth - (distance - 1 / 8 - sweep)) < 1e-8);
