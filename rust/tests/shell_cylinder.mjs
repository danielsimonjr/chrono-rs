// Motion and contact impulses of a tilted cylinder on a swept BST shell.
import assert from "node:assert/strict";
import { filteredGroup, near, replay, rollback, sweep } from "./common/shell_primitive.mjs";

const cylinder = {
    create(world, x, margin) {
        // Axis (4/5, 0, 3/5). Both core dimensions shrink by the rim radius.
        const z = (0.125 - margin) * (7 / 5) + margin;
        const id = world.addBody({ mass: 1, cylinder: [0.125, 0.25], position: [x, 0, z] });
        world.setMeshCylinderMargin(id, margin);
        world.setOrientation(id, [2, 0, 1, 0].map(v => v / Math.sqrt(5)));
        return id;
    },
    contacts: (group, ...args) => group.cylinderContacts(...args),
};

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
