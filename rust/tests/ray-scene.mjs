// The world of the ray sensor tests, in Node.js and in a browser: every shape,
// a mesh, a mounted and a free sensor. The caller supplies the wrapper.
export async function rayWorld(createSystem, source) {
    const world = await createSystem(source);
    world.reset([0, 0, 0]);
    const vertices = [], triangles = [];
    const n = 24;
    for (let i = 0; i <= n; ++i) {
        for (let j = 0; j <= n; ++j) {
            const [x, y] = [8 * i / n - 4, 8 * j / n - 4];
            vertices.push([x, y, 0.3 * Math.sin(2 * x) * Math.cos(1.5 * y)]);
            if (i < n && j < n) {
                const k = i * (n + 1) + j;
                triangles.push([k, k + n + 1, k + 1], [k + 1, k + n + 1, k + n + 2]);
            }
        }
    }
    const tilt = [Math.cos(0.3), Math.sin(0.3), 0, 0];
    const bodies = [
        { mesh: { vertices, triangles }, position: [6, 0, -1.5] },
        { radius: 0.7, position: [5, -2, 0.2] },
        { box: [0.5, 0.4, 0.9], position: [5, 0, 0], rotation: tilt },
        { cylinder: [0.4, 0.8], position: [4.5, 1.5, 0], rotation: tilt },
        { capsule: [0.3, 0.6], position: [7, 1, 0.6], rotation: tilt },
        { radius: 0.2, position: [0, 0, 0] },
    ];
    for (const { rotation = [1, 0, 0, 0], ...body } of bodies) {
        const id = world.addBody(body);
        world.setOrientation(id, rotation);
        world.setCollisionFilter(id, 0, 0);
    }
    // World velocities.
    world.setVelocity(2, [0, 3, 0]);
    world.setVelocity(3, [1, -2, 0.5]);
    world.setVelocity(5, [2, 0, 0.4]);
    return world;
}

export const materials = [
    { lidarIntensity: 0.5, label: [1, 1] }, { lidarIntensity: 0.8, label: [2, 7] }, {},
    { lidarIntensity: 0.3, radarBackscatter: 2 }, {}, {},
];

// Every lidar option once: a free and a mounted sensor, one and many samples.
const grid = { width: 90, height: 24, fov: 1.4, minElevation: -0.5, maxElevation: 0.3, near: 0.1, far: 12 };
export const lidars = [
    grid,
    { ...grid, mount: 5, position: [0.05, 0, 0.1], rotation: [0.995, 0, 0.0998, 0], near: 4.4 },
    ...["mean", "first", "last", "strongest", "dual"].map(mode => ({
        ...grid, width: 30, height: 8, beam: { sampleRadius: 3, horizontal: 0.02, vertical: 0.03, mode },
    })),
];

export const radars = [
    { width: 60, height: 20, fov: 1.4, verticalFov: 0.8, near: 0.1, far: 12, velocity: [3, -1, 0.5] },
    { width: 30, height: 10, fov: 0.9, verticalFov: 0.8, near: 0.1, far: 12, mount: 5, position: [0.05, 0, 0.1] },
];
const view = { width: 64, height: 40, fov: 1.3, near: 0.1, maxDepth: 11 };
export const cameras = [
    view, { ...view, mount: 5, lens: "fov" }, { ...view, lens: "radial", radial: [0.08, -0.02, 0.004] },
];
