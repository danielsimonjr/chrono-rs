import { createMesh } from "../../web/chrono.mjs";

export async function setup(source, tied) {
    const mesh = await createMesh(source);
    const points = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]];
    const ids = points.map((p, i) => mesh.addNode(p, i < 3));
    mesh.addTetra(ids, { density: 16, young: 400, poisson: 0.25 });
    mesh.setPositions([[1, [0.8, 0.6, 0]], [2, [-0.6, 0.8, 0]], [3, [0.035, -0.025, 0.95]]]);
    if (tied) {
        mesh.addNode(points[3], false, 2);
        mesh.setPosition(4, [-0.01, 0.01, 1.02]);
    }
    return mesh;
}
