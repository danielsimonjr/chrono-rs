// Bushing compiledQuirks through Wasm, as a_damper_turns_a_body_at_rest_by_the_offset in loads_update_state.rs: a
// damper about z between a fixed body and a body at rest turns the body in one step by -dt c 1e-8 / (I + dt c), within
// 1e-12 relative; without the option it stays at rest.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createSystem } from "../web/chrono.mjs";

const module = await WebAssembly.compile(await readFile(
    process.argv[2] ?? "target/wasm32-unknown-unknown/release/chrono_rs.wasm"));
const [c, inertia, dt] = [40, 0.25, 1e-3];
const expected = -dt * c * 1e-8 / (inertia + dt * c);
for (const compiledQuirks of [false, true]) {
    const world = await createSystem(module, [0, 0, 0]);
    const base = world.addBody({ fixed: true });
    const wheel = world.addBody({ position: [1, 0, 0], inertia: [1, 1, inertia] });
    const damping = Array.from({ length: 36 }, () => 0);
    damping[35] = c;
    world.addBushing(base, wheel, { position: [1, 0, 0], damping, compiledQuirks });
    world.step(dt);
    const spin = world.state(wheel).angularVelocity;
    if (compiledQuirks) {
        assert.ok(Math.abs(spin[2] - expected) <= 1e-12 * Math.abs(expected), `${spin[2]} vs ${expected}`);
        assert.deepEqual(spin.slice(0, 2), [0, 0]);
    } else {
        assert.deepEqual([...spin], [0, 0, 0]);
    }
}
const world = await createSystem(module, [0, 0, 0]);
const a = world.addBody(), b = world.addBody({ position: [1, 0, 0] });
assert.throws(() => world.addBushing(a, b, { compiledQuirks: 1 }));
console.log(`loads-update-state: one step of a damper at rest, ${expected.toExponential(3)} rad/s with the compiled quirks`);
