// Axial harmonic compression of Chrono's TetGen beam. Write the in-phase
// displacement and the norm of the complex displacement to a legacy VTK grid.
import { readFile } from "node:fs/promises";
import { parseMesh } from "./chrono.mjs";

const file = name => new URL(name, import.meta.url);
const source = await WebAssembly.compile(await readFile(process.argv[2] ?? file("chrono_rs.wasm")));
const grid = await parseMesh(source, "tetgen", await readFile(process.argv[3] ?? file("beam.node"), "utf8"),
    await readFile(process.argv[4] ?? file("beam.ele"), "utf8"));
const end = grid.boundary().filter(face => face.every(i => grid.points[i][1] === 1));
const fixed = grid.points.flatMap((point, i) => point[1] === 0 ? [i] : []);
const young = 1e6, density = 1000, pressure = 1000;
const loads = grid.pressureLoad(end, pressure);
const problem = { young, poisson: 0, density, fixed, loads };

// At zero frequency and zero Poisson ratio the exact strain is uniform.
const stat = grid.solveHarmonic({ ...problem, frequency: 0 });
let staticError = 0;
for (const [i, [x, y, z]] of stat.real.entries()) {
    const expected = -pressure * grid.points[i][1] / young;
    staticError = Math.max(staticError, Math.hypot(x, y - expected, z, ...stat.imaginary[i]));
}
if (!(end.length === 6 && staticError < 1e-10)) throw new Error("Unexpected static beam compression");

const frequency = 4, alpha = 1.5, beta = 0.001, omega = 2 * Math.PI * frequency;
const { real, imaginary } = grid.solveHarmonic({ ...problem, frequency, alpha, beta });
const amplitude = real.map((v, i) => Math.hypot(...v, ...imaginary[i]));
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const work = field => loads.reduce((sum, f, i) => sum + dot(f, field[i]), 0);
// For a real cosine drive and exp(i omega t), velocity in phase with the
// drive is -omega Im(u). The mean power must be positive with damping.
const meanPower = -0.5 * omega * work(imaginary);

// Integrate u^H M u directly over the mesh. A linear tetrahedron's mass
// matrix has entries m/20 off diagonal and m/10 on the diagonal per axis.
let massTerm = 0;
for (const ids of grid.tetrahedra) {
    const [origin, ...points] = ids.map(i => grid.points[i]);
    const [a, b, c] = points.map(p => p.map((x, j) => x - origin[j]));
    const volume = Math.abs(dot(a, [
        b[1] * c[2] - b[2] * c[1], b[2] * c[0] - b[0] * c[2], b[0] * c[1] - b[1] * c[0],
    ])) / 6;
    for (const i of ids) {
        for (const j of ids) {
            const weight = density * volume * (i === j ? 0.1 : 0.05);
            massTerm += weight * (dot(real[i], real[j]) + dot(imaginary[i], imaginary[j]));
        }
    }
}
// The real part of dynamic equilibrium gives u^H K u. Compare input
// power with dissipation in the Rayleigh damping matrix alpha M + beta K.
const stiffnessTerm = work(real) + omega ** 2 * massTerm;
const dissipated = 0.5 * omega ** 2 * (alpha * massTerm + beta * stiffnessTerm);
const powerError = Math.abs(meanPower - dissipated) / dissipated;
const amplification = work(real) / work(stat.real);
console.error(JSON.stringify({ frequency, staticError, amplification, meanPower, dissipated, powerError }));
if (!(meanPower > 0 && powerError < 1e-8 && amplification > 1 && amplification < 2
    && fixed.every(i => amplitude[i] === 0))) {
    throw new Error("Unexpected dynamic compression, support motion or power balance");
}
process.stdout.write(grid.vtk({ displacement: real, scalar: { name: "amplitude_m", values: amplitude } }));
