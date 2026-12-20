// Motion and contact impulses of a tilted, rounded box on a swept BST shell.
import assert from "node:assert/strict";
import { filteredGroup, near, replay, rollback, sweep } from "./common/shell_primitive.mjs";

const box = {
    create(world, x, margin) {
        // The tilted core corner has a vertical support of 5/3 of its half length.
        const z = (0.125 - margin) * (5 / 3) + margin;
        const id = world.addBody({ mass: 1, box: [0.25, 0.25, 0.25], position: [x, 0, z] });
        world.setMeshBoxMargin(id, margin);
        world.setOrientation(id, [2, 1, 1, 0].map(v => v / Math.sqrt(6)));
        return id;
    },
    contacts: (group, ...args) => group.boxContacts(...args),
};

const hit = await replay(box, new URL("./shell-box.csv", import.meta.url), 145, 153);
near(hit.normal, [0, 0, 1]);
assert.equal(hit.depth, -sweep);
near(hit.pointA, [-5 / 128, 5 / 128, sweep], 2e-8);
near(hit.pointB, [-5 / 128, 5 / 128, 0], 2e-8);
near(hit.force, [-1.125, 0, 4.125]);

const sharp = await filteredGroup(box);
near(sharp.pointB, [4 - 1 / 24, 1 / 24, 0]);
assert.ok(Math.abs(sharp.depth + sweep) < 1e-12);
await rollback(box);
