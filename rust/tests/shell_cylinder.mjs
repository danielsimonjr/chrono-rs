// Motion and contact impulses of a cylinder on a swept BST shell.
import assert from "node:assert/strict";
import { filteredGroup, near, replay, rollback, sweep } from "./common/shell_primitive.mjs";

function cylinderAt(orientation, coreSupport = 1) {
    return {
        create(world, x, margin) {
            const z = (0.125 - margin) * coreSupport + margin;
            const id = world.addBody({ mass: 1, cylinder: [0.125, 0.25], position: [x, 0, z] });
            world.setMeshCylinderMargin(id, margin);
            world.setOrientation(id, orientation);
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

// In both alignments the final eight witnesses carry no load. Check
// where the scalar solver puts each witness relative to the moving axis.
for (const [name, angle] of [["cap", 0], ["side", Math.PI / 2]]) {
    const orientation = [Math.cos(angle / 2), 0, Math.sin(angle / 2), 0];
    await replay(cylinderAt(orientation), new URL(`./shell-cylinder-${name}.csv`, import.meta.url), 160, 168, {
        gapTolerance: 6e-9,
        tolerance: 1e-13,
        inspect(step, arm, [w, x, y, z]) {
            const axis = [2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)];
            const axial = arm.reduce((sum, v, i) => sum + v * axis[i], 0);
            const radial = Math.hypot(...arm.map((v, i) => v - axial * axis[i]));
            if (name === "cap") {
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
