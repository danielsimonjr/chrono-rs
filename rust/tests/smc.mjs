// Smooth contact settings, material composition and replay through Wasm.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem, createShaftCoupledSystem } from "../web/chrono.mjs";

const bytes = await readFile(process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm");
const module = await WebAssembly.compile(bytes);
const dt = 1 / 1024;
const near = (a, b) => assert.ok(Math.abs(a - b) < 1e-9, a + " != " + b);
const defaults = { model: "hertz", useMaterialProperties: true, oneStep: true, adhesion: "constant",
    slipThreshold: 1e-4, impactVelocity: 1, effectiveRadius: null };
const material = { kn: 2e5, kt: 2e5, gn: 40, gt: 20, adhesion: 0, adhesionDmt: 0 };
const lower = { kn: 6144, kt: 1920, gn: 4, gt: 2, adhesion: 0.5, adhesionDmt: 1.5 };
const upper = { kn: 10240, kt: 2176, gn: 12, gt: 6, adhesion: 0.75, adhesionDmt: 1 };

{
    const world = await createSystem(module);
    world.setSpringDamper();
    // This test checks the analytic contact path, not the Bullet default.
    world.setMeshContactMode("auto");
    const id = world.addBody({ radius: 0.5 });
    assert.equal(world.smc(), null);
    assert.deepEqual(world.smcMaterial(id), material);
    const legacy = world.checkpoint();
    world.setHertz(true);
    assert.deepEqual(world.smc(), defaults);
    const hertz = world.checkpoint();
    world.setSmc({ model: "hooke", adhesion: "dmt", effectiveRadius: 0.5 });
    assert.equal(world.hertz(), false);
    world.setSmc();
    assert.deepEqual(world.checkpoint(), hertz);
    world.setSmc({ oneStep: false });
    assert.equal(world.hertz(), true);
    world.setHertz(true);
    assert.deepEqual(world.checkpoint(), hertz);
    world.setSmc(null);
    assert.deepEqual(world.checkpoint(), legacy);
    world.setNsc();
    const hard = world.checkpoint();
    // SMC replaces NSC contacts, and NSC replaces SMC again.
    world.setSmc({ model: "plainCoulomb" });
    assert.equal(world.smc().model, "plainCoulomb");
    world.setNsc();
    assert.equal(world.smc(), null);
    assert.deepEqual(world.checkpoint(), hard);
    world.setNsc(null);

    // Partial setters start with defaults. Getters are independent copies.
    world.setSmcMaterial(id, lower);
    world.setSmcMaterial(id, { kt: 0 });
    world.smcMaterial(id).kn = 123;
    assert.deepEqual(world.smcMaterial(id), { ...material, kt: 0 });
    const copy = await createSystem(module);
    copy.setSpringDamper();
    copy.setMeshContactMode("auto");
    copy.restore(world.checkpoint());
    assert.equal(copy.smc(), null);
    assert.deepEqual(copy.smcMaterial(id), world.smcMaterial(id));
    copy.setSmcMaterial(id, {});
    assert.deepEqual(copy.checkpoint(), legacy);
    world.setSmc({ model: "hooke" });
    world.smc().model = "plainCoulomb";
    assert.deepEqual(world.smc(), { ...defaults, model: "hooke" });
    const active = world.checkpoint();
    // NSC makes the system a ChSystemNSC and replaces SMC; SMC replaces it again.
    world.setNsc();
    assert.equal(world.smc(), null);
    world.setSmc({ model: "hooke" });
    assert.deepEqual(world.checkpoint(), active);
    for (const bad of [0, false, "hertz", [], { model: null }, { model: "Hooke" }, { adhesion: "Perko" },
        { useMaterialProperties: 1 }, { oneStep: null }, { oneStep: 0 }, { kn: 1 }]) {
        assert.throws(() => world.setSmc(bad), RangeError);
    }
    for (const key of ["slipThreshold", "impactVelocity", "effectiveRadius"]) {
        for (const value of [0, -1, NaN, Infinity, "1", false]) {
            assert.throws(() => world.setSmc({ [key]: value }), RangeError);
        }
    }
    for (const bad of [null, 1, false, [], { young: 1 }, { adhesionDMT: 1 }]) {
        assert.throws(() => world.setSmcMaterial(id, bad), RangeError);
    }
    for (const key of Object.keys(material)) {
        for (const value of [null, -1, NaN, Infinity, Number.MAX_VALUE, "1", false]) {
            assert.throws(() => world.setSmcMaterial(id, { [key]: value }), RangeError);
        }
    }
    for (const bad of [-1, 1, 0.5, 2 ** 32, "0"]) {
        assert.throws(() => world.smcMaterial(bad), RangeError);
        assert.throws(() => world.setSmcMaterial(bad, lower), RangeError);
    }
    assert.deepEqual(world.checkpoint(), active);
    world.setHertz(false);
    assert.equal(world.smc(), null);
}

// Invalid raw ABI flags and coefficients must leave the last valid values intact.
{
    const { exports: wasm } = await WebAssembly.instantiate(module);
    const id = wasm.add_body(1, 0, 0, 0, false, 0.5);
    const values = n => [...new Float64Array(wasm.memory.buffer, wasm.output_buffer() >>> 0, n)];
    const previous = [3, 1, 0, 1, 0.25, 2, 0.125];
    assert.equal(wasm.set_smc(...previous), 1);
    assert.deepEqual(values(wasm.smc()), previous);
    const args = [4, 1, 0, 2, 0.25, 2, 0.125];
    assert.equal(wasm.set_smc(...args), 1);
    for (const [i, bad] of [5, 2, 2, 3, 0, Infinity, -1].entries()) {
        const invalid = [...args];
        invalid[i] = bad;
        assert.equal(wasm.set_smc(...invalid), 0);
    }
    assert.deepEqual(values(wasm.smc()), args);
    assert.equal(wasm.set_smc_material(id, ...Object.values(lower)), 1);
    assert.equal(wasm.set_smc_material(id, 1, 2, 3, 4, 5, -1), 0);
    assert.equal(wasm.set_smc_material(id + 1, ...Object.values(upper)), 0);
    assert.equal(wasm.smc_material(id + 1), 0);
    assert.deepEqual(values(wasm.smc_material(id)), Object.values(lower));
}

function pair(world) {
    const a = world.addBody({ mass: 2, fixed: true, radius: 0.5 });
    const b = world.addBody({ mass: 6, radius: 0.5, position: [0, 0, 63 / 64] });
    world.setSmcMaterial(a, lower);
    world.setSmcMaterial(b, upper);
    world.setMaterial(b, { friction: 0.25 });
    world.setVelocity(b, [0.125, 0, -0.25]);
    return b;
}

// Chrono's Flores and Perko selections use the Hooke and constant adhesion
// branches respectively. Preserve the chosen names through checkpoints.
for (const useMaterialProperties of [false, true]) {
    for (const model of ["hooke", "hertz", "plainCoulomb", "flores"]) {
        for (const adhesion of ["constant", "dmt", "perko"]) {
            const world = await createSystem(module);
            world.setSpringDamper();
            world.setMeshContactMode("auto");
            const b = pair(world);
            const settings = { ...defaults, model, adhesion, useMaterialProperties, effectiveRadius: 9 / 16 };
            world.setSmc(settings);
            assert.deepEqual(world.smc(), settings);
            assert.equal(world.hertz(), model === "hertz");
            const saved = world.checkpoint();
            const replay = await createSystem(module);
            replay.setSpringDamper();
            replay.setMeshContactMode("auto");
            replay.restore(saved);
            assert.deepEqual(replay.smc(), settings);
            assert.deepEqual(replay.checkpoint(), saved);
            world.setSmc({ ...settings,
                model: model === "flores" ? "hooke" : model,
                adhesion: adhesion === "perko" ? "constant" : adhesion });
            world.step(dt);
            replay.step(dt);
            assert.deepEqual(replay.contactLoad(b), world.contactLoad(b));
            assert.deepEqual(replay.state(b), world.state(b));
        }
    }
}

// Average coefficients 8192, 2048, 8 and 4. For Hooke with reduced mass
// 1.5 kg this gives 128 + 3 N normal and 0.25 + 0.75 N tangential.
// DMT uses the lesser multiplier (1) times the square root of the radius.
const scale = (9 / 16) * Math.sqrt(1 / 64);
const coulomb = (128 + 8 * 0.25) * Math.sqrt(1 / 64);
for (const [options, normal, tangent] of [
    [{ model: "hooke", slipThreshold: 0.125 }, 130.5, 1],
    [{ model: "flores", adhesion: "perko", effectiveRadius: 9 / 16 }, 130.5, 1],
    [{ model: "hooke", oneStep: false }, 130.5, 0.75],
    [{ model: "hooke", slipThreshold: 0.126 }, 130.5, 0],
    [{ model: "hertz", adhesion: "dmt", effectiveRadius: 9 / 16 }, 131 * scale - 0.75, scale],
    // PlainCoulomb uses the unscaled normal damping and pre-adhesion load for friction.
    [{ model: "plainCoulomb" }, coulomb - 0.5, 0.25 * Math.tanh(5 * 0.125) * coulomb],
]) {
    const sim = await createShaftCoupledSystem(module);
    sim.world.setMeshContactMode("auto");
    const { world } = sim;
    sim.train.addShaft({ inertia: 1 });
    const b = pair(world);
    const settings = { ...defaults, useMaterialProperties: false, impactVelocity: 2, ...options };
    world.setSmc(settings);
    assert.equal(world.hertz(), settings.model === "hertz");
    // A force-law override leaves geometric witnesses unchanged.
    assert.equal(world.contacts()[0].effectiveRadius, 0.25);
    sim.step(dt);
    const load = world.contactLoad(b);
    near(load.force[0], -tangent);
    near(load.force[2], normal);
    near(load.torque[1], 0.5 * tangent);
    const copy = await createShaftCoupledSystem(module);
    copy.world.setMeshContactMode("auto");
    copy.restore(sim.checkpoint());
    assert.deepEqual(copy.world.smc(), settings);
    assert.deepEqual(copy.world.smcMaterial(0), lower);
    assert.deepEqual(copy.world.smcMaterial(b), upper);
    for (let i = 0; i < 5; ++i) {
        sim.step(dt);
        copy.step(dt);
        assert.deepEqual(copy.world.contactLoad(b), world.contactLoad(b));
        assert.deepEqual(copy.checkpoint(), sim.checkpoint());
    }
}

// When separation cancels repulsion, attraction remains until the gap opens.
{
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setMeshContactMode("auto");
    const b = pair(world);
    world.setSmc({ model: "hooke", useMaterialProperties: false });
    world.setVelocity(b, [0.125, 0, 20]);
    world.step(dt);
    near(world.contactLoad(b).force[2], -0.5);
    near(world.contactLoad(b).force[0], 0);
    assert.deepEqual(world.contacts(), []);
    world.step(dt);
    near(world.contactLoad(b).force[2], 0);
}

// Elastic materials give E_eff = 65536 Pa with zero normal damping.
// Impact velocity sets the material-based Hooke stiffness only.
const base = (16 / 15) * 0.5 * 65536;
for (const [model, normal] of [
    ["hooke", base * (1.5 * 2 ** 2 / base) ** 0.2 / 64],
    ["plainCoulomb", 4 / 3 * 65536 * Math.sqrt(1 / 64) / 64],
]) {
    const world = await createSystem(module);
    world.setSpringDamper();
    world.setMeshContactMode("auto");
    const b = pair(world);
    for (const id of [0, b]) {
        world.setMaterial(id, { restitution: 1 });
        world.setHertzMaterial(id, { young: 131072, poisson: 0 });
    }
    world.setSmc({ model, impactVelocity: 2, slipThreshold: 1 });
    world.step(dt);
    near(world.contactLoad(b).force[2], normal - 0.5);
    near(world.contactLoad(b).force[0], 0);
}
