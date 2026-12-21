// Cross-check the matrix, angular-rate, stress and principal-axis APIs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import {
    createBasis, createQuaternionRates, createMbdMatrices, createTensorTools, symmetricEigen,
} from "../web/chrono.mjs";

const source = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const basis = await createBasis(source, { axis: "x", direction: [1, -2, 3] });
const mat = await createMbdMatrices(source);
const rates = await createQuaternionRates(source);
const tensor = await createTensorTools(source);
const q = basis.quaternion;
const rotation = mat.transpose(basis.axes);
const velocity = [2, -0.5, 1];
const state = rates.fromLocal(q, velocity, [-1, 0.25, 2]);
function near(a, b) {
    assert.equal(a.length, b.length);
    a.forEach((v, i) => assert.ok(Math.abs(v - b[i]) < 1e-12, v + " vs " + b[i]));
}
near(mat.multiply(mat.gl(q), state.dt), velocity);
near(mat.multiply(mat.gw(q), state.dt), basis.transform(velocity));
near(mat.multiply(rotation, velocity), state.parent.velocity);
near(mat.multiply(mat.gw(q), state.dt2), state.parent.acceleration);
const stress = [1, 2, 4, 0.5, 0.75, -0.125];
const strain = [0.25, -0.5, 0.125, 0.5, -0.125, 0.25];
const rotated = tensor.rotate(stress, rotation);
const a = tensor.analyze(stress);
const b = tensor.analyze(rotated);
near(a.principal, b.principal);
near([tensor.work(stress, strain)], [tensor.work(rotated, tensor.rotate(strain, rotation, true))]);
const { values, vectors } = await symmetricEigen(source, b.matrix);
near(values, a.principal);
near(mat.multiply(mat.transpose(vectors), mat.multiply(b.matrix, vectors)).flat(),
    [values[0], 0, 0, 0, values[1], 0, 0, 0, values[2]]);
