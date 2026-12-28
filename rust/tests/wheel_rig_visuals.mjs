// The installed assemblies and C++ body-local geometry of wheel_rig_visuals.rs.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createWheelRigModel, createWheelTestRig } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const text = path => readFile(new URL(path, import.meta.url), "utf8");
const data = path => text(`../../data/vehicle/hmmwv/${path}`);
const rows = (await text("wheel-rig-visuals.csv")).trim().split("\n").map(row => row.split(",").map(Number));
const wheel = await data("wheel/HMMWV_Wheel.json");
const tires = ["TMeasyTire", "RigidMeshTire_Coarse", "TMeasyTire", "TMsimpleTire"];
const suspensions = [null, null, "DoubleWishboneFront", "ThreeLinkIRS"];
const meshes = ["hmmwv/hmmwv_tire_left.obj", "hmmwv/hmmwv_tire_coarse.obj"];

const preview = await createWheelTestRig(module, { compiledQuirks: true });
for (const [k, tireName] of tires.entries()) {
    const tire = await data(`tire/HMMWV_${tireName}.json`);
    const suspension = suspensions[k] ? await data(`suspension/HMMWV_${suspensions[k]}.json`) : undefined;
    const mesh = k === 1 ? await data("hmmwv_tire_coarse.obj") : undefined;
    for (const [mode, visualization] of ["none", "primitives", "mesh", "collision"].entries()) {
        const rig = await createWheelRigModel(module, { wheel, tire, suspension, mesh }, {
            compiledQuirks: true, normalLoad: k < 2 ? 3500 : 9000, mode: "SUSPEND", visualization,
            terrain: "RIGID", patch: { length: 6, width: 4 },
        });
        preview.setVisualizationType(visualization);
        const layout = ["wheel", "wheel", "steerable", "suspension"][k];
        assert.deepEqual(rig.visualization(), preview.visualization(layout));
        const expected = rows.filter(r => r[0] === k && r[1] === mode);
        assert.equal(expected.shift()[2], 0);
        const { bodies, links } = rig.assemblyVisuals();
        assert.equal(expected.length, bodies.length + links.length);
        const take = actual => {
            const i = expected.findIndex(r => actual.every((x, j) => Math.abs(r[2 + j] - x) <= 1e-10));
            assert.ok(i >= 0, `case ${k} mode ${mode} missing ${actual}`);
            expected.splice(i, 1);
        };
        for (const s of bodies) {
            assert.ok(["tire", "suspension"].includes(s.part));
            assert.ok(Number.isInteger(s.body) && s.body >= 0);
            const [w, x, y, z] = s.rotation;
            const axis = [2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)];
            const role = Number(s.part === "tire");
            if (s.type === "cylinder") take([1, role, ...s.position, ...axis, s.radius, s.height, 0]);
            else {
                assert.equal(s.type, "mesh");
                assert.ok(meshes.includes(s.file));
                take([2, role, ...s.position, ...axis, 0, 0, meshes.indexOf(s.file) + 1]);
            }
        }
        for (const { part, id, type, coil } of links) {
            assert.equal(part, "suspension");
            assert.ok(Number.isInteger(id) && id >= 0);
            assert.ok(["tsda", "distance"].includes(type));
            take([coil ? 3 : 4, type === "distance" ? 2 : 0, 0, 0, 0, 0, 0, 0,
                coil?.radius ?? 0, coil?.resolution ?? 0, coil?.turns ?? 0]);
        }
        assert.equal(expected.length, 0);
    }
}
console.log(`wheel_rig_visuals: ${rows.length} C++ rows`);
