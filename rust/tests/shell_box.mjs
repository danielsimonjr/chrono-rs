// Motion and contact impulses of a rounded box on a swept BST shell.
import assert from "node:assert/strict";
import { filteredGroup, near, pairedPanel, replay, rollback, sweep } from "./common/shell_primitive.mjs";

function addBox(world, x, z, margin, y = 0) {
    const id = world.addBody({ mass: 1, box: [0.25, 0.25, 0.25], position: [x, y, z] });
    world.setMeshBoxMargin(id, margin);
    return id;
}

const box = {
    create(world, x, margin) {
        // The tilted core corner has a vertical support of 5/3 of its half length.
        const id = addBox(world, x, (0.125 - margin) * (5 / 3) + margin, margin);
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

// Classify the rounded witness relative to the core in the incoming box frame.
function feature([a, b, c], [w, x, y, z]) {
    const local = [
        (1 - 2 * (y * y + z * z)) * a + 2 * (x * y + w * z) * b + 2 * (x * z - w * y) * c,
        2 * (x * y - w * z) * a + (1 - 2 * (x * x + z * z)) * b + 2 * (y * z + w * x) * c,
        2 * (x * z + w * y) * a + 2 * (y * z - w * x) * b + (1 - 2 * (x * x + y * y)) * c,
    ];
    return local.map(v => Math.abs(v) < 15 / 128 - 1e-7 ? "0" : v > 0 ? "+" : "-").join("");
}

const flat = {
    create: (world, x, margin, y) => addBox(world, x, 0.125, margin, y),
    contacts: box.contacts,
};

// A shallow rocking motion moves the flat box's witnesses from its bottom
// face to successive corners and eventually to diagonally opposite corners.
const features = [];
await replay(flat, new URL("./shell-box-flat-seam.csv", import.meta.url), [[109, 109]], 234, {
    pairedPanel, gapTolerance: 6e-9, tolerance: 1e-13,
    inspect(step, arm, rotation) {
        (features[step] ??= []).push(feature(arm, rotation));
    },
});
assert.deepEqual(features[0], ["00-", "00-"]);
assert.deepEqual(features[17], ["+--", "00-"]);
assert.deepEqual(features[21], ["---", "00-"]);
assert.deepEqual(features[44], ["+--", "-+-"]);

// The tilted box keeps one edge and one corner until the first face clears.
const tiltedFeatures = [];
await replay(box, new URL("./shell-box-tilted-seam.csv", import.meta.url), [[95, 100]], 211, {
    pairedPanel, bodies: [{ x: 9 / 128 }], tolerance: 2e-12,
    inspect(step, arm, rotation) {
        (tiltedFeatures[step] ??= []).push(feature(arm, rotation));
    },
});
for (let step = 0; step < 108; step++) {
    assert.deepEqual(tiltedFeatures[step], step < 103 ? ["+-0", "+--"] : ["+--"]);
}

// A four-point box manifold develops while all four shell contacts are
// loaded. It persists after the boxes leave the panel.
await replay(flat, new URL("./shell-box-impact.csv", import.meta.url), [[106, 105], [106, 106]], 455, {
    pairedPanel, rigidHits: 350, gapTolerance: 2 ** -27, tolerance: 1e-11,
    bodies: [-1, 1].map(s => ({ x: s * 17 / 128, y: s * 14 / 128, speed: [-s * 0.25, 0, -0.125] })),
});
