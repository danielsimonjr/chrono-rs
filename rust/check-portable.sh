#!/bin/sh
# Run from the source root on Linux with Rust, wasm32-unknown-unknown, readelf and Node.js.
set -eu
unset CDPATH
tmp=$(mktemp -d "${TMPDIR:-/tmp}/chrono-rs.XXXXXXXX")
tmp=$(cd "$tmp" && pwd -P)
trap 'rm -rf -- "${tmp:?}"' EXIT
trap 'exit 1' HUP INT TERM

# lib.rs embeds the README, build.rs compiles palette tables and hmmwv.rs
# embeds component JSON. vehicle_models.rs embeds its tables and nine tire
# files. No C++ tree, CMake files or integration tests.
cp --parents Cargo.toml Cargo.lock rust/Cargo.toml rust/README.md rust/build.rs \
    data/colormaps/*-table-float-0512.csv data/vehicle/hmmwv/*/*.json \
    data/vehicle/*/tire/*_Pac02Tire.tir data/vehicle/feda/tires/*.tir \
    rust/web/chrono.mjs rust/web/loads.mjs rust/web/image.mjs \
    rust/web/periodic.mjs rust/examples/periodic.rs "$tmp"
find rust/src -type f \( -name '*.rs' -o -name '*.tsv' \) -exec cp --parents -t "$tmp" {} +

# Resolve the active toolchain before isolating Cargo's cache and config.
if command -v rustup >/dev/null 2>&1; then
    cargo=$(rustup which cargo)
    PATH=${cargo%/*}:$PATH
fi
cd "$tmp"
export TMPDIR="$tmp" CARGO_HOME="$tmp/cargo" CARGO_TARGET_DIR="$tmp/target"
export CARGO_INCREMENTAL=0 CARGO_PROFILE_DEV_DEBUG=${CARGO_PROFILE_DEV_DEBUG:-0}
unset CARGO_BUILD_TARGET RUSTC_WRAPPER RUSTC_WORKSPACE_WRAPPER
# Keep the host C linker available for Rust's native library and build script.
mkdir bin
for tool in c++ g++ clang++ nvcc cmake; do
    ln -s /bin/false "bin/$tool"
done
export PATH="$tmp/bin:$PATH" CXX=/bin/false CUDACXX=/bin/false NVCC=/bin/false CMAKE=/bin/false

cargo metadata --locked --offline --format-version 1 > metadata.json
cargo build --locked --offline --lib
cargo build --locked --offline --lib --target wasm32-unknown-unknown
node rust/web/periodic.mjs target/wasm32-unknown-unknown/debug/chrono_rs.wasm > periodic.csv
cargo run --locked --offline --example periodic -- periodic.csv
readelf -d target/debug/libchrono_rs.so > dynamic.txt
if grep -E 'NEEDED.*(libstdc\+\+|libc\+\+|libcuda|libnvrtc|libcublas)' dynamic.txt; then
    echo "Unexpected C++ or CUDA runtime dependency" >&2
    exit 1
fi

node --input-type=module <<'JS'
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createDem, createFluid, createImageFilters, createSystem, parseObj, parseUrdf } from "./rust/web/chrono.mjs";

const { packages } = JSON.parse(readFileSync("metadata.json", "utf8"));
assert.deepEqual(packages.map(p => p.name), ["chrono_rs"]);
assert.deepEqual(packages[0].dependencies, []);
const wasm = await WebAssembly.compile(readFileSync("target/wasm32-unknown-unknown/debug/chrono_rs.wasm"));
assert.deepEqual(WebAssembly.Module.imports(wasm), []);

// A one-step force and constant gravity, with exact binary fractions.
const world = await createSystem(wasm, [0, 0, -8]); world.setSpringDamper(); world.setJointSolver("psor");
const body = world.addBody({ mass: 2, radius: 0.125, position: [0, 0, 1] });
world.applyForce(body, [4, 0, 0]);
world.step(0.125);
world.step(0.125);
assert.equal(world.time, 0.25);
assert.deepEqual(world.state(body).velocity, [0.25, 0, -2]);
assert.deepEqual(world.state(body).position, [0.0625, 0, 0.625]);

// Aim a single pixel along +X at the sphere after it has fallen.
const rgba = world.colorCamera({
    width: 1, height: 1, position: [-1, 0, 0.625], direction: [-1, 0, 0], colors: [[120, 60, 30]],
});
assert.deepEqual([...rgba], [120, 60, 30, 255]);
const filters = await createImageFilters(wasm);
assert.deepEqual([...filters.grayscale(rgba)], [70]);
// The bottom of the sphere is now at 0.5 m. One 0.25 m grid node
// with 0.125 m penetration and a linear soil law supports exactly 8 N.
world.setScm({
    origin: [0.0625, 0, 0.625], columns: 1, rows: 1, spacing: 0.25,
    bodies: [body], soil: { kPhi: 1024, n: 1 },
});
world.step(0.001);
assert.equal(world.scmLoad(body).force[2], 8);
assert.equal(world.scmNode(0, 0).level, 0.5);

const shellWorld = await createSystem(wasm, [0, 0, 0]); shellWorld.setSpringDamper(); shellWorld.setJointSolver("psor");
// One merged patch under the sphere: the analytic contact path, not the per-triangle Bullet default.
shellWorld.setMeshContactMode("auto");
const floorMesh = shellWorld.addBody({
    fixed: true,
    mesh: {
        vertices: [[-1, -1, 0], [1, -1, 0], [1, 1, 0], [-1, 1, 0]],
        triangles: [[0, 1, 2], [0, 2, 3]],
    },
});
const testBall = shellWorld.addBody({ mass: 2, radius: 0.5, position: [0, 0, 0.375] });
const meshHits = shellWorld.contacts();
shellWorld.step(0.001);
const meshReaction = shellWorld.contactLoad(testBall).force[2];
assert.equal(meshHits.length, 1);
assert.equal(meshHits[0].a, floorMesh);
assert.ok(Math.abs(meshHits[0].depth + 0.125) < 1e-14);
assert.ok(Math.abs(meshReaction - 1250) < 1e-10);

const rollers = await createSystem(wasm, [0, 0, 0]); rollers.setSpringDamper(); rollers.setJointSolver("psor");
rollers.setMeshContactMode("auto");
rollers.addBody({
    fixed: true,
    mesh: {
        vertices: [[-1, -1, 0], [1, -1, 0], [1, 1, 0], [-1, 1, 0]],
        triangles: [[0, 1, 2], [0, 2, 3]],
    },
});
const wheelId = rollers.addBody({ cylinder: [0.25, 0.75], position: [-0.3125, 0, 0.1875] });
const pillId = rollers.addBody({ capsule: [0.25, 0.75], position: [0.3125, 0, 0.1875] });
for (const id of [wheelId, pillId]) {
    rollers.setOrientation(id, [Math.SQRT1_2, Math.SQRT1_2, 0, 0]);
}
const supports = rollers.contacts();
rollers.step(0.001);
const loads = [wheelId, pillId].map(id => rollers.contactLoad(id));
assert.equal(supports.length, 4);
for (const { force, torque } of loads) {
    assert.ok(Math.hypot(force[0], force[1], force[2] - 1250) < 1e-10);
    assert.ok(Math.hypot(...torque) < 1e-10);
}

const plate = "v -1 -1 0\nv 1 -1 0\nv 1 1 0\nv -1 1 0\nf 1 2 3 4";
const press = await parseUrdf(wasm, `<robot name="press">
  <link name="rail"/>
  <link name="pad"><collision><geometry><mesh filename="pad.obj"/></geometry></collision></link>
  <link name="ball"><collision><geometry><sphere radius="0.5"/></geometry></collision></link>
  <joint name="bottom" type="prismatic">
    <parent link="rail"/><child link="pad"/><axis xyz="0 0 1"/>
    <limit lower="-1" upper="1"/>
  </joint>
  <joint name="top" type="prismatic">
    <parent link="rail"/><child link="ball"/><axis xyz="0 0 1"/>
    <origin xyz="0 0 0.375"/><limit lower="-1" upper="1"/>
  </joint>
</robot>`, new Map([["pad.obj", plate]]));
const pressPairs = press.selfPairs({ meshes: true });
const jawLoad = press.forward().selfLoads({
    selfContact: { pairs: pressPairs, stiffness: 1000 },
});
assert.deepEqual(press.selfPairs(), []);
assert.deepEqual(pressPairs, [["pad", "ball"]]);
assert.equal(jawLoad.contacts, 1);
assert.ok(Math.abs(jawLoad.effort.get("bottom") + 125) < 1e-10);
assert.ok(Math.abs(jawLoad.effort.get("top") - 125) < 1e-10);

const rutWorld = await createSystem(wasm); rutWorld.setSpringDamper(); rutWorld.setJointSolver("psor");
const tool = rutWorld.addBody({ fixed: true, position: [0, 0, 0.125], box: [0.125, 0.125, 0.5] });
rutWorld.setScm({
    origin: [-0.25, -0.25, 0], columns: 3, rows: 3, spacing: 0.25,
    soil: { kPhi: 1024, n: 1, elastic: 4096 }, bodies: [tool],
    bulldozing: { flowFactor: 2, iterations: 0, propagations: 0 },
});
rutWorld.step(1 / 64);
const berm = rutWorld.scmSoilMovement(2, 1);
const erosion = rutWorld.scmBulldozing();
assert.equal(erosion.erosionNodes, 4);
assert.equal(berm.referenceLevel, 3 / 64);
assert.equal(berm.remainder, 0);
assert.equal(rutWorld.scmLoad(tool).force[2], 8);

const bed = await createSystem(wasm, [0, -9.81, 0]); bed.setSpringDamper(); bed.setJointSolver("psor");
const stamp = bed.addBody({ mass: 1, position: [0.0625, 0.325, 0.3], box: [0.2, 0.5, 0.2] });
const q = Math.SQRT1_2;
bed.setScm({
    referenceFrame: { position: [0, 0.2, 0.3], rotation: [q, -q, 0, 0] },
    origin: [-0.25, -0.25, 0], columns: 3, rows: 3, spacing: 0.25,
    soil: { kPhi: 1024, n: 1, elastic: 4096 }, bodies: [stamp],
});
bed.step(0.001);
const soilPoint = bed.scmWorldSurface(1, 1);
const soilWrench = bed.scmLoad(stamp);
assert.ok(Math.abs(soilPoint.position[1] - 0.075) < 1e-12);
assert.ok(Math.abs(soilWrench.force[1] - 8) < 1e-10);
assert.ok(Math.abs(soilWrench.torque[2] + 0.5) < 1e-10);

const dirt = await createSystem(wasm); dirt.setSpringDamper(); dirt.setJointSolver("psor");
const soilPlate = dirt.addBody({ fixed: true, box: [0.375, 0.375, 0.125] });
dirt.setScm({
    origin: [-0.125, -0.125, 0], columns: 3, rows: 3, spacing: 0.125,
    bodies: [soilPlate],
    soilMap: {
        soils: [{ kPhi: 4096, n: 1 }, { kPhi: 1024, n: 1 }],
        indices: [0, 0, 0, 0, 0, 0, 1, 1, 1],
    },
});
dirt.step(0.001);
const soilLoad = dirt.scmLoad(soilPlate);
const softSoil = dirt.scmSoil(1, 2);
const soilPatches = dirt.scmStats().patches;
assert.deepEqual(soilLoad.force, [0, 0, 27]);
assert.deepEqual(soilLoad.torque, [-1.125, 0, 0]);
assert.equal(softSoil.kPhi, 1024);
assert.equal(soilPatches, 1);

const track = await parseObj(wasm, `
v 0 0 0
v 1 0 0.25
v 1 1 0.25
v 0 1 0
f 1 2 3 4`);
const field = await createSystem(wasm); field.setSpringDamper(); field.setJointSolver("psor");
const shoe = field.addBody({ fixed: true, position: [0, 0, 0.125], box: [0.125, 0.125, 0.125] });
field.setScm({
    spacing: 0.25, terrainMesh: track,
    soil: { kPhi: 1088, n: 1 }, bodies: [shoe],
});
const layout = field.scmGrid();
field.step(0.001);
const footprint = field.scmSample(0, 0);
const shoeForce = field.scmLoad(shoe).force;
assert.deepEqual(layout, { origin: [-0.25, -0.25, 0], columns: 3, rows: 3, spacing: 0.25 });
assert.equal(footprint.initialLevel, 0.125);
assert.equal(footprint.level, 0.0625);
assert.ok(Math.hypot(shoeForce[0] + 1, shoeForce[1], shoeForce[2] - 4) < 1e-12);

const slope = await createSystem(wasm); slope.setSpringDamper(); slope.setJointSolver("psor");
const pad = slope.addBody({ fixed: true, position: [0, 0, 0.5], box: [0.125, 0.125, 0.125] });
slope.setScm({
    origin: [-0.25, -0.25, 0.5], columns: 3, rows: 3, spacing: 0.25,
    heightMap: { width: 2, height: 2, pixels: [255, 255, 0, 0], min: -0.0625, max: 0.0625 },
    soil: { kPhi: 1088, n: 1 }, bodies: [pad],
});
slope.step(0.001);
const ground = slope.scmSample(0, 0);
const padForce = slope.scmLoad(pad).force;
assert.equal(ground.initialLevel, 0.5);
assert.equal(ground.level, 0.4375);
assert.deepEqual(slope.scmSurface(1, 1), ground);
assert.ok(Math.hypot(padForce[0], padForce[1] + 1, padForce[2] - 4) < 1e-12);

// These particle options work on the CPU without a WebGPU adapter.
const fluid = await createFluid(wasm, {
    h: 0.1, mass: 1, restDensity: 1000, soundSpeed: 20, viscosity: 0,
    deltaSph: 0.1, xsph: 0.5,
});
fluid.addParticle([0, 0, 0], [0, 1, 0], 1010);
fluid.addParticle([0.1, 0, 0], [0, -1, 0], 990);
fluid.step(0.0001, "euler");
const p = fluid.particle(0);
assert.ok(p.density < 1010 && p.position[1] < 0.0001 && p.velocity[1] === 1);
const stream = await createFluid(wasm, {
    h: 0.125, mass: 2, restDensity: 1024, soundSpeed: 8,
    artificialViscosity: 0.1,
    periodic: { min: [0, -1, -1], max: [1, 1, 1], axes: [true, false, false] },
});
stream.addParticle([0.0625, 0, 0], [-1, 0, 0]);
stream.addParticle([-0.0625, 0, 0], [1, 0, 0]);
const wrappedX = stream.particle(1).position[0];
const limits = stream.timeStepLimits();
const used = stream.stepAdaptive(0.002, "euler");
const after = stream.particle(0);
assert.equal(wrappedX, 0.9375);
assert.equal(used, 0.002);
assert.ok(Math.abs(limits.recommended - 0.0037574404761904763) < 1e-15);
assert.ok(Math.abs(after.velocity[0] + 0.9939489605794765) < 1e-12);
const flow = await createFluid(wasm, {
    h: 1, mass: 2, restDensity: 2, soundSpeed: 3, viscosity: 1,
    consistency: { spacing: 1 },
});
for (const z of [-1, 0, 1]) {
    for (const y of [-1, 0, 1]) {
        for (const x of [-1, 0, 1]) {
            flow.addParticle([x, y, z], [x, x * x, 0]);
        }
    }
}
const centerRate = flow.fluidDiagnostics({ spacing: 1 })[13];
assert.equal(centerRate.fluidNeighbors, 26);
assert.ok(Math.abs(centerRate.densityRate + 2) < 1e-7);
assert.ok(Math.abs(centerRate.acceleration[1] - 1) < 1e-7);
const sampleFluid = await createFluid(wasm, {
    h: 1, mass: 2, restDensity: 2, soundSpeed: 3, viscosity: 0,
    densityReinit: { interval: 2 },
});
sampleFluid.addParticle([0, 0, 0], [0, 0, 0], 2);
sampleFluid.addParticle([1, 0, 0], [0, 0, 0], 2.1);
const [probeDensity] = sampleFluid.fluidDiagnostics({ spacing: 1 });
const ids = sampleFluid.findParticlesInBox({ size: [1, 1, 1] });
const updates = sampleFluid.reinitializeDensity();
const refreshed = sampleFluid.particle(0).density;
assert.deepEqual(ids, [0]);
assert.equal(probeDensity.fluidNeighbors, 1);
assert.equal(updates, 2);
assert.equal(refreshed, probeDensity.shepardDensity);
assert.ok(Math.abs(refreshed - 2.1) < 3e-6);
const pair = await createFluid(wasm, {
    h: 1, mass: 1, restDensity: 1, soundSpeed: 3, viscosity: 0,
    shifting: { method: "ppst", spacing: 1 },
});
pair.addParticle([0, 0, 0], [0, 1, 0]);
pair.addParticle([1, 0, 0], [0, 1, 0]);
const stepSize = pair.stepAdaptive(0.01, "symplectic");
const gap = pair.particle(1).position[0] - pair.particle(0).position[0];
const velocityX = pair.particle(0).velocity[0];
assert.equal(stepSize, 0.01);
assert.ok(Math.abs(gap - 1.0009999998428984) < 1e-13);
assert.equal(velocityX, 0);
const diff = await createFluid(wasm, {
    h: 1, mass: 1, restDensity: 1, soundSpeed: 3, viscosity: 0,
    shifting: { method: "diffusion", spacing: 1, lower: 0, upper: 0.1 },
});
diff.addParticle([0, 0, 0], [0, 1, 0]);
diff.addParticle([1, 0, 0], [0, 1, 0]);
diff.step(0.01, "symplectic");
assert.ok(Math.abs(diff.particle(0).position[0] + 0.002375939119334757) < 1e-14);
const grains = await createDem(wasm, {
    radius: 1, mass: 2, gravity: [0, 3, -4], stiffness: 100, damping: 0,
    min: [-5, -5, -5], max: [5, 5, 5], cohesionRatio: 2, adhesionRatio: 3,
    particles: [-4.25, -0.875, 0.875].map(x => ({ position: [x, 0, 0] })),
});
await grains.step(0.001);
assert.equal(grains.wallForces()[0], 17.5);
assert.ok(Math.abs(grains.particle(1).velocity[0] - 0.00375) < 1e-14);
grains.dispose();
const lift = await createDem(wasm, {
    radius: 1, mass: 2, stiffness: 200, damping: 4, gravity: [0, 0, 0],
    min: [-5, -5, -5], max: [5, 5, 5], integrator: "chung",
    planes: [{ position: [0, 0, 0], normal: [0, 0, 1], velocity: [0, 0, 0.5] }],
    particles: [{ position: [0, 0, 0.75], fixed: true }],
});
await lift.step(0.01);
assert.equal(lift.integrator, "chung");
assert.equal(lift.isFixed(0), true);
assert.equal(lift.plane(0).force[2], -27);
assert.equal(lift.plane(0).position[2], 0.005);
lift.dispose();
const chamber = await createDem(wasm, {
    radius: 1, mass: 2, stiffness: 200, damping: 4, gravity: [0, 0, 0],
    min: [-10, -10, -10], max: [10, 10, 10],
    friction: { mode: "multi", coefficient: 1, stiffness: 200, damping: 0 },
    cylinders: [{ center: [0, 0, 0], radius: 4, spin: 2 }],
    cones: [{ tip: [0, 0, 0], slope: 0.75, hmin: 1, hmax: 5 }],
    particles: [{ position: [3.25, 0, 3.375] }],
});
await chamber.step(0.01);
assert.deepEqual(chamber.cylinder(0).force, [25, -8, 0]);
assert.deepEqual(chamber.cone(0).force, [15, 0, -20]);
chamber.dispose();
const impact = await createDem(wasm, {
    radius: 1, mass: 2, stiffness: 200, damping: 0, gravity: [0, 0, 0],
    min: [-10, -10, -10], max: [10, 10, 10],
    spheres: [{ center: [0, 0, 0], radius: 3, mass: 6 }],
    particles: [{ position: [3.5, 0, 0] }],
});
await impact.step(0.01);
const speed = impact.particle(0).velocity[0];
const first = impact.sphere(0);
await impact.step(0.01);
const next = impact.sphere(0);
impact.dispose();
assert.equal(speed, 0.25);
assert.equal(first.force[0], -50);
assert.equal(first.velocity[0], 0);
assert.ok(Math.abs(next.velocity[0] + 1 / 12) < 1e-12);
assert.ok(Math.abs(next.center[0] + 1 / 1200) < 1e-12);
const belt = await createDem(wasm, {
    radius: 1, mass: 2, stiffness: 200, damping: 4, gravity: [0, 0, 0],
    min: [-10, -10, -10], max: [10, 10, 10],
    meshes: [{ positions: [0, 0, 0, 4, 0, 0, 0, 4, 0], indices: [0, 1, 2], mass: 6 }],
    particles: [{ position: [1, 1, 0.75], fixed: true }],
});
await belt.step(0.01);
const resting = belt.mesh(0);
belt.setMeshMotion(0, {
    position: [0.25, 0, 0], rotation: [1, 0, 0, 0],
    velocity: [0, 0, 1], angularVelocity: [0, 0, 0],
});
await belt.step(0.01);
const lifting = belt.mesh(0);
belt.dispose();
assert.deepEqual(resting.force, [0, 0, -25]);
assert.deepEqual(resting.torque, [-25, 25, 0]);
assert.deepEqual(lifting.force, [0, 0, -28]);
assert.deepEqual(lifting.torque, [-28, 21, 0]);
console.log("Offline native and Wasm builds passed, with no Cargo dependencies or Wasm imports.");
JS
