// A thin, simply supported square panel under its own weight.
import { createShell } from "./chrono.mjs";

export async function panel(source, n = 16) {
    const shell = await createShell(source, [0, 0, -9.81]);
    const material = { density: 1000, thickness: 0.005, young: 1e6, poisson: 0.3 };
    const vertices = [], indices = [];
    for (let row = 0; row <= n; row++) {
        for (let column = 0; column <= n; column++) {
            const p = [2 * column / n - 1, 2 * row / n - 1, 0];
            shell.addNode(p, !row || !column || row === n || column === n);
            vertices.push(p);
        }
    }
    for (let row = 0; row < n; row++) {
        for (let column = 0; column < n; column++) {
            const a = row * (n + 1) + column, b = a + n + 1;
            for (const t of [[a, a + 1, b], [b, a + 1, b + 1]]) {
                shell.addTriangle(t, material);
                indices.push(...t);
            }
        }
    }
    return { shell, vertices, indices };
}
