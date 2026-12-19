// A square stamp settles into soil in a Y-up world. Terrain local +Z maps
// to world +Y, and each successive grid row runs toward world -Z.
import { createSystem } from "./chrono.mjs";

function check(ok, message) {
    if (!ok) throw new Error(message);
}

function near(a, b) {
    check(Math.abs(a - b) < 1e-8, `Expected ${b}, got ${a}`);
}

// Browsers can pass a fetched ArrayBuffer or a WebAssembly.Module.
export async function runYUp(source) {
    const world = await createSystem(source, [0, -9.81, 0]);
    const stamp = world.addBody({ mass: 18, box: [0.15, 0.1, 0.15], position: [0, 0.249, 0.3] });
    // Same placement as demo_VEH_SCMTerrain_FEATire.cpp, rotated -90° about X.
    const q = Math.SQRT1_2;
    const referenceFrame = { position: [0, 0.2, 0.3], rotation: [q, -q, 0, 0] };
    const soil = { kPhi: 1.2e6, kC: 0, n: 1.1, cohesion: 0, frictionDegrees: 30,
        janosi: 0.01, elastic: 5e7, damping: 5e4 };
    world.setScm({ referenceFrame, origin: [-0.1, -0.1, 0], columns: 5, rows: 5,
        spacing: 0.05, soil, bodies: [stamp] });

    const rows = ["time_s,stamp_y_m,vy_m_s,fy_N,active_nodes,local_level_m,world_y_m,plastic_m,pressure_Pa"];
    let replay, checkpoint;
    for (let i = 0; i <= 400; ++i) {
        if (i) {
            // Nine nodes, each representing 0.05² m². The stamp descends
            // monotonically, so the Bekker yield law applies on every step.
            const { position, velocity } = world.state(stamp);
            const pressure = soil.kPhi * (0.25 - position[1]) ** soil.n - soil.damping * velocity[1];
            world.step(0.001);
            near(world.scmLoad(stamp).force[1], 0.0225 * pressure);
        }
        if (replay) replay.step(0.001);
        if (i === 200) {
            checkpoint = world.checkpoint();
            replay = await createSystem(source);
            replay.restore(checkpoint);
            const frame = replay.scmReferenceFrame();
            frame.position.forEach((v, j) => near(v, referenceFrame.position[j]));
            frame.rotation.forEach((v, j) => near(v, referenceFrame.rotation[j]));
        }
        if (i % 10) continue;
        if (replay) {
            const a = world.checkpoint(), b = replay.checkpoint();
            check(a.length === b.length && a.every((v, j) => v === b[j]), "Y-up replay diverged");
        }
        const { position: [, y], velocity: [, vy] } = world.state(stamp);
        const { force: [fx, fy, fz] } = world.scmLoad(stamp);
        const node = world.scmNode(3, 3), surface = world.scmWorldSurface(3, 3);
        const { active } = world.scmStats();
        near(surface.initialPosition[1], 0.2);
        near(surface.position[0], 0.05);
        near(surface.position[1], 0.2 + node.level);
        near(surface.position[2], 0.25);
        near(surface.normal[1], 1);
        near(world.scmSurface(3, 3).normal[2], 1);
        near(Math.hypot(fx, fz), 0);
        near(fy, node.pressure * 0.0225);
        check(active === (i ? 9 : 0), "Unexpected stamp footprint");
        rows.push([world.time, y, vy, fy, active, node.level, surface.position[1],
            node.plasticSinkage, node.pressure].map(v => v.toFixed(10)).join(","));
        if (i === 400) {
            check(Math.abs(fy - 18 * 9.81) < 0.01 && Math.abs(vy) < 1e-5 &&
                node.plasticSinkage > 0.01, "Stamp failed to settle");
        }
    }
    return { csv: rows.join("\n") + "\n", checkpoint };
}

if (globalThis.process?.versions?.node && process.argv[1]) {
    const { pathToFileURL } = await import("node:url");
    if (import.meta.url === pathToFileURL(process.argv[1]).href) {
        const { readFile, writeFile } = await import("node:fs/promises");
        const source = await readFile(process.argv[2] ?? new URL("chrono_rs.wasm", import.meta.url));
        const { csv, checkpoint } = await runYUp(source);
        if (process.argv[3]) await writeFile(process.argv[3], checkpoint, { flag: "wx" });
        process.stdout.write(csv);
    }
}
