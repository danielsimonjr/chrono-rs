// A 150 mm square stamp squeezes soil into a berm. Compare the default
// erosion angle (40°) with 3°, chosen to make spreading visible on this grid.
import { createSystem } from "./chrono.mjs";

function check(ok, message) {
    if (!ok) throw new Error(message);
}

async function scene(source, bulldozing) {
    const world = await createSystem(source, [0, 0, -9.81]);
    const stamp = world.addBody({ mass: 18, box: [0.15, 0.15, 0.1], position: [0, 0, 0.049] });
    const soil = { kPhi: 1.2e6, kC: 0, n: 1.1, cohesion: 0, frictionDegrees: 30,
        janosi: 0.01, elastic: 5e7, damping: 5e4 };
    world.setScm({ origin: [-0.3, -0.3, 0], columns: 13, rows: 13, spacing: 0.05,
        soil, bodies: [stamp], bulldozing });
    return world;
}

// All initial levels are zero. Include material still waiting to be placed.
function volume(world) {
    let sum = 0;
    for (let row = 0; row < 13; ++row) {
        for (let col = 0; col < 13; ++col) {
            const { referenceLevel, remainder } = world.scmSoilMovement(col, row);
            sum += referenceLevel + remainder;
        }
    }
    return sum * 0.05 ** 2 * 1e6; // cm³
}

// In a browser, pass a fetched ArrayBuffer or a WebAssembly.Module.
export async function runSideRuts(source) {
    const standard = await scene(source, {});
    const shallow = await scene(source, { erosionAngleDegrees: 3 });
    const rows = ["time_s,stamp_z_m,fz_N,center_level_m,plastic_m,default_x10cm_m," +
        "shallow_x10cm_m,shallow_x15cm_m,shallow_x20cm_m,slope_deg,berm_cm3,expected_cm3,erosion_nodes"];
    let replay, checkpoint;
    for (let step = 0; step <= 400; ++step) {
        if (step) {
            standard.step(0.001);
            shallow.step(0.001);
        }
        if (replay) replay.step(0.001);
        if (step === 200) {
            checkpoint = shallow.checkpoint();
            replay = await createSystem(source);
            replay.restore(checkpoint);
            check(replay.scmBulldozing().erosionAngleDegrees === 3, "Lost erosion settings");
        }
        if (step % 10) continue;
        if (replay) {
            const a = shallow.checkpoint(), b = replay.checkpoint();
            check(a.length === b.length && a.every((v, j) => v === b[j]), "Side rut replay diverged");
        }
        const { level, plasticSinkage } = shallow.scmNode(6, 6);
        const { erosionNodes } = shallow.scmBulldozing();
        const z = shallow.state(0).position[2], force = shallow.scmLoad(0).force[2];
        // Nine equally loaded cells compress monotonically. The default
        // flow factor adds 20% to the volume lost through plastic sinkage.
        const expected = 1.2 * 9 * 0.05 ** 2 * plasticSinkage * 1e6;
        const berm = volume(shallow);
        check(Math.abs(berm - expected) < 1e-7 && Math.abs(volume(standard) - expected) < 1e-7,
            "Displaced volume changed during erosion");
        check(Math.abs(z - standard.state(0).position[2]) < 1e-12, "Stamp motion changed");

        // At 40° the twelve boundary nodes retain equal shares. At 3° the
        // berm spreads outward along the centerline toward the next cells.
        const peak = standard.scmNode(8, 6).level;
        const [a, b, c] = [8, 9, 10].map(col => shallow.scmNode(col, 6).level);
        const slope = Math.atan((a - b) / 0.05) * 180 / Math.PI;
        check(Math.abs(peak * 12 * 0.05 ** 2 * 1e6 - expected) < 1e-7, "Unexpected default berm");
        rows.push([shallow.time, z, force, level, plasticSinkage, peak, a, b, c, slope, berm,
            expected, erosionNodes].map(v => v.toFixed(10)).join(","));
        if (step === 400) {
            check(peak > a && a > b && b > c && c > 0 && Math.abs(slope - 3) < 0.01,
                "Expected a wider berm at the shallow erosion angle");
        }
    }
    return { csv: rows.join("\n") + "\n", checkpoint };
}

if (globalThis.process?.versions?.node && process.argv[1]) {
    const { pathToFileURL } = await import("node:url");
    if (import.meta.url === pathToFileURL(process.argv[1]).href) {
        const { readFile, writeFile } = await import("node:fs/promises");
        const source = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
        const { csv, checkpoint } = await runSideRuts(source);
        if (process.argv[3]) await writeFile(process.argv[3], checkpoint, { flag: "wx" });
        process.stdout.write(csv);
    }
}
