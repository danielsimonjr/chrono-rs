// Run with node, Playwright and Chromium against the packaged distribution.
const { chromium } = require("playwright");
const assert = require("node:assert/strict");
const path = require("node:path");
const fs = require("node:fs");
(async () => {
    const browser = await chromium.launch({
        executablePath: process.env.CHROMIUM_PATH,
        args: ["--enable-unsafe-swiftshader", ...(process.env.CHROMIUM_FLAGS ?? "").split(" ").filter(Boolean)],
    });
    try {
        const page = await browser.newPage({viewport: {width: 1150, height: 830}});
        const errors = [];
        page.on("pageerror", error => errors.push(error.message));
        await page.route("http://viewer.test/**", route => {
            const file = path.basename(new URL(route.request().url()).pathname) || "index.html";
            const mime = { ".mjs": "text/javascript", ".wasm": "application/wasm", ".html": "text/html" };
            const local = path.join(process.argv[2] || "dist", file);
            return fs.existsSync(local) ? route.fulfill({path: local, contentType: mime[path.extname(file)]}) : route.abort();
        });
        await page.goto("http://viewer.test/");
        await page.waitForFunction(() => document.querySelector("#time").value !== "—" || document.querySelector("#error").textContent);
        assert.equal(await page.locator("#error").textContent(), "");
        const time = page.locator("#time");
        assert.equal(await time.textContent(), "0.220 s");
        const canvas = page.locator("canvas");
        const before = await canvas.screenshot();
        if (process.env.SCREENSHOT) await page.screenshot({path: process.env.SCREENSHOT});
        await page.getByText("Step 1 ms").click();
        assert.equal(await time.textContent(), "0.221 s");
        await page.locator("#palette").selectOption("Inferno");
        assert.ok(!before.equals(await canvas.screenshot()));
        await canvas.press("ArrowLeft");
        // The panels show the statistics and change the scene.
        assert.match(await page.locator("#backend").textContent(), /WebG(PU|L 2)$/);
        assert.equal(await page.getByLabel("Simulation").isVisible(), false);
        await canvas.press("m");
        await page.getByText("Model time").waitFor();
        const shown = await canvas.screenshot();
        await page.getByText("Components").click();
        await page.getByLabel("FEA meshes").uncheck();
        await page.waitForTimeout(200);
        assert.ok(!shown.equals(await canvas.screenshot()));
        await page.getByLabel("FEA meshes").check();
        await canvas.press("m");
        await page.getByText("Play").click();
        await page.waitForFunction(() => parseFloat(document.querySelector("#time").value) > 0.23);
        await page.getByText("Pause").click();
        await page.getByText("Reset").click();
        await time.filter({hasText: /^0\.000 s$/}).waitFor();
        await page.setViewportSize({width: 375, height: 760});
        assert.equal(await page.evaluate(() => document.documentElement.scrollWidth), 375);
        await page.getByText("Step 1 ms").click();
        assert.equal(await time.textContent(), "0.001 s");
        // Load both driveline families in the same world. The second vehicle
        // must use its own chassis and axle handles after the first is installed.
        const response = await page.evaluate(async () => {
            const { createShaftCoupledSystem } = await import("./chrono.mjs");
            const source = await WebAssembly.compileStreaming(fetch("./chrono_rs.wasm"));
            const system = await createShaftCoupledSystem(source);
            system.world.setJointSolver("bb");
            const read = async file => (await fetch("./" + file)).text();
            const catalog = async (path, prefix, parts) => Object.fromEntries(
                await Promise.all(parts.map(async part => {
                    const file = prefix + part + ".json";
                    return [path + "/" + file, await read(file)];
                })));
            const polaris = system.addSimpleVehicle(await read("Polaris.json"),
                await catalog("Polaris", "Polaris_", ["Front_DoubleWishbone", "Rear_TrailingArm",
                    "Chassis", "BrakeShafts", "Antirollbar", "Wheel", "PitmanArm", "DrivelineSimple"]));
            const acv = system.addWheeledVehicle(await read("ACV_Vehicle.json"),
                await catalog("articulated_chassis", "ACV_", ["FrontChassis", "RearChassis",
                    "Connector", "RigidSuspension", "Wheel", "BrakeSimple", "Driveline2WD"]),
                { position: [0, 5, 0] });
            // The command turns faster than the bounded correction of the connector, so the joint lags its target.
            const { steeringLaw } = await import("./steering-law.mjs");
            const law = steeringLaw(-Math.PI / 6, 0.0001, { rate: false });
            for (let i = 1; i <= 50; i++) {
                const input = 0.01 * (i / 50) ** 3;
                system.applySimpleTorque(polaris.line, 180);
                system.world.setSteering(acv.steering.actuator, input);
                system.step(0.0001);
                law.step(input);
            }
            return {
                spin: polaris.wheels.map(id => system.world.wheelState(id).omega),
                yaw: system.world.steeringState(acv.steering.actuator).displacement,
                expected: law.angle,
                rearY: system.world.state(acv.rearChassis.body).position[1],
            };
        });
        assert.ok(response.spin.every(rate => rate > 1));
        assert.ok(response.expected < 0 && Math.abs(response.yaw - response.expected) < 1e-9);
        assert.ok(Math.abs(response.rearY - 5) < 0.01);
        // Load the packaged robot through browser fetch and exercise both solvers.
        const error = await page.evaluate(async () => {
            const { parseUrdf, parseCollada, createHydraulic, createShaftCoupledSystem } = await import("./chrono.mjs");
            const source = await WebAssembly.compileStreaming(fetch("./chrono_rs.wasm"));
            {
                const { createImageFilters, createSystem } = await import("./chrono.mjs");
                const scene = await createSystem(source);
                scene.addBody({ position: [2, 0, 0], cylinder: [0.5, 1] });
                const frame = scene.colorCamera({ width: 3, colors: [[240, 120, 30]], direction: [-1, 0, 0] });
                const image = await createImageFilters(source);
                const gray = image.grayscale(frame);
                const restored = image.tensorRgba(image.rgbaTensor(frame, "chw"), "chw");
                if (gray[0] !== 0 || gray[1] !== 130 || gray[2] !== 0 || !frame.every((v, i) => restored[i] === v)) {
                    throw Error("unexpected camera or tensor data");
                }
            }
            // Exercise the packaged JSON descriptions with a four-wheel driveline.
            const vehicle = await createShaftCoupledSystem(source);
            // The ratios below need a converged solve, not the fixed sweeps of the default ChSolverPSOR.
            vehicle.world.setJointSolver("psor");
            const chassis = vehicle.world.addBody({ fixed: true });
            const wheels = Array.from({ length: 4 }, () => vehicle.train.addShaft({ inertia: 2 }));
            const line = vehicle.addHmmwv4WD(chassis, wheels);
            const engine = await (await fetch("./HMMWV_EngineShafts.json")).text();
            const gearbox = await (await fetch("./HMMWV_AutomaticTransmissionShafts.json")).text();
            const power = vehicle.addShaftPowertrain(chassis, line.drive, engine, gearbox);
            const pad = await (await fetch("./HMMWV_BrakeSimple_Front.json")).text();
            const brakes = wheels.map(shaft => {
                const wheel = vehicle.world.addBody({ mass: 1 });
                const hub = vehicle.world.addRevolute(chassis, wheel, [0, 0, 0], [0, 1, 0]);
                vehicle.coupleRotation(shaft, wheel, [0, -1, 0]);
                return vehicle.world.addSimpleBrake(hub, pad, true);
            });
            vehicle.controlShaftPowertrain(power, 0.7, "auto");
            for (let i = 0; i < 100; i++) vehicle.step(0.002);
            const drive = vehicle.train.state(line.drive).speed;
            if (!(drive > 0 && wheels.every(id => Math.abs(vehicle.train.state(id).speed + 0.2 * drive) < 1e-7))) {
                throw Error("unexpected wheel speeds");
            }
            for (const brake of brakes) vehicle.world.setBraking(brake, 1);
            for (let i = 0; i < 5; i++) vehicle.step(0.002);
            if (!wheels.every(id => Math.abs(vehicle.train.state(id).speed) < 1e-7) ||
                !brakes.every(id => vehicle.world.driveReaction(id) < 0)) {
                throw Error("unexpected locked hub response");
            }
            // Raising the road compresses the 470 mm tire by 20 mm.
            const testRig = await createShaftCoupledSystem(source);
            const bench = testRig.world;
            const support = bench.addBody({ fixed: true, position: [0, 0, 0.5] });
            const suspension = await (await fetch("./RigidPinnedAxle.json")).text();
            const axle = testRig.addRigidAxle(support, suspension);
            const [spindle] = axle.spindles;
            const rim = await (await fetch("./HMMWV_Wheel.json")).text();
            const tire = await (await fetch("./HMMWV_FialaTire.json")).text();
            const wheel = bench.addWheel(spindle, rim, tire);
            if (bench.wheelState(wheel).force[2] !== 0) throw Error("unexpected airborne tire load");
            bench.addWheelPatch([0, axle.track / 2, 0.05], 1, 1, 0.8);
            const loaded = bench.wheelState(wheel);
            if (!(Math.abs(loaded.depth - 0.02) < 1e-10 && Math.abs(loaded.force[2] - 3477) < 1e-6)) {
                throw Error("unexpected HMMWV tire compression or vertical force");
            }
            testRig.step(0.0005);
            if (!(bench.state(axle.tube).angularVelocity[0] > 0)) throw Error("axle did not roll");
            // Rear-mounted tie rods turn both front wheels left as the rack moves right.
            const steering = await (await fetch("./HMMWV_RackPinion.json")).text();
            const front = await (await fetch("./HMMWV_DoubleWishboneReducedFront.json")).text();
            const rig = await createShaftCoupledSystem(source);
            rig.world.setJointSolver("bb");
            const frame = rig.world.addBody({ fixed: true, mass: 1200 });
            const rack = rig.world.addSteering(frame, steering, [-0.25, 0, 0.054]);
            const pair = rig.addReducedAxle(frame, front, [0, 0, 0], [0, 0], rack.link);
            for (let i = 1; i <= 40; i++) {
                rig.world.setSteering(rack.actuator, i * 0.0005);
                rig.step(0.0001);
            }
            const travel = rig.world.steeringState(rack.actuator).displacement;
            const expected = -0.02 * 0.1 * 50 * Math.PI / 180;
            if (!(Math.abs(travel - expected) < 1e-7)) throw Error(`unexpected HMMWV rack travel ${travel}`);
            const headings = pair.spindles.map(id => rig.world.directionToWorld(id, [0, 1, 0])[0]);
            if (headings.length !== 2 || !headings.every(x => x < -0.001)) {
                throw Error(`unexpected HMMWV front spindle directions ${headings}`);
            }
            const full = await (await fetch("./HMMWV_DoubleWishboneFront.json")).text();
            const suspensionRig = await createShaftCoupledSystem(source, [0, 0, -9.81]);
            suspensionRig.world.setJointSolver("bb");
            const stand = suspensionRig.world.addBody({ fixed: true });
            const arms = suspensionRig.addDoubleWishbone(stand, full);
            const spring = suspensionRig.world.springState(arms.springs[0]);
            suspensionRig.step(0.00025);
            if (!(Math.abs(spring.force - 45122.586) < 0.001)
                || !(suspensionRig.world.springState(arms.shocks[0]).velocity > 0)) {
                throw Error("unexpected full wishbone spring or shock response");
            }
            const bushingFile = await (await fetch("./HMMWV_DoubleWishboneFront_bushings.json")).text();
            const compliant = suspensionRig.addDoubleWishbone(stand, bushingFile, [-3, 0, 0]);
            for (let step = 0; step < 5; step++) suspensionRig.step(0.00001);
            const pivot = suspensionRig.world.bushingState(compliant.bushings[0][0]);
            if (!(Math.hypot(...pivot.wrench) > 0) || compliant.links.length !== 2) {
                throw Error("expected bushing load and two tie rod bodies");
            }
            const road = await createShaftCoupledSystem(source, [0, 0, -9.81]);
            road.world.setJointSolver("bb");
            const truck = road.addHmmwvReduced({ speed: 4.5 });
            road.controlShaftPowertrain(truck.power, 1, "auto");
            for (let i = 0; i < 20; i++) road.step(0.00025);
            if (!(road.world.state(truck.chassis).position[0] > 0.075)
                || !truck.wheels.every(id => road.world.wheelState(id).force[2] > 0)) {
                throw Error("reduced HMMWV failed to advance on four loaded tires");
            }
            const cylinder = await createHydraulic(source);
            const motion = cylinder.step(cylinder.initial(), 0.6, 0.0001, { mass: 150 });
            if (!(motion.spool > 0 && motion.speed < 0)) throw Error("invalid hydraulic step");
            const tip = await (await fetch("./l_finger_tip.dae")).arrayBuffer();
            const mesh = await parseCollada(source, tip);
            if (mesh.indices.length !== 3000 || mesh.positions.length !== 1506) throw Error("invalid DAE mesh");
            const sled = await (await fetch("./robosim_sled_coll.stl")).arrayBuffer();
            const assets = new Map([["./stl/robosim_sled_coll.stl", sled]]);
            const robot = await parseUrdf(source, await (await fetch("./rs.urdf")).text(), assets);
            const colliders = Array.from(robot.links.values()).flatMap(link => link.collisions);
            if (!colliders.some(c => c.kind === "mesh" && c.vertexCount === 621)) throw Error("missing sled");
            const state = robot.forward(new Map([["limb1_joint1", 0.2]]));
            const velocity = new Map([["limb1_joint1", 0.4]]);
            const acceleration = new Map([["limb1_joint1", 1.2]]);
            const effort = state.inverseDynamics({ velocity, acceleration });
            const recovered = state.accelerations({ velocity, effort });
            const selfContact = { pairs: robot.selfPairs(), stiffness: 100 };
            const folded = robot.forward(new Map([["limb1_joint2", -1]]));
            const collision = folded.selfLoads({ selfContact });
            // At -1 rad, link 7 intersects one cylinder on link 6. The wheel
            // on link 8 overlaps all three cylinders on the opposing link.
            // Reference depths minimize the projected overlap of each pair
            // over unit directions using the URDF radii and axial lengths.
            for (const [link, count, depth] of [["limb1_link7", 1, 0.021093742],
                                                ["limb1_link8", 3, 0.080602908]]) {
                const pair = folded.selfLoads({ selfContact: { ...selfContact, pairs: [[link, "limb2_link6"]] } });
                if (pair.contacts !== count || !(Math.abs(pair.maxDepth - depth) < 1e-6)) {
                    throw Error(`${link} has ${pair.contacts} contacts at depth ${pair.maxDepth}`);
                }
            }
            if (collision.contacts !== 4 || !(Math.abs(collision.maxDepth - 0.080602908) < 1e-6)) {
                throw Error(`unexpected folded limb contact count ${collision.contacts} or depth ${collision.maxDepth}`);
            }
            if (robot.forward().selfLoads({ selfContact }).contacts) throw Error("unexpected rest contact");
            const fall = state.stepFloating(0.01);
            if (!(Math.abs(fall.linear[2] + 0.0981) < 1e-10)) throw Error("invalid free fall");
            const low = robot.forward(new Map(), { position: [0, 0, 1.21] });
            const ground = { stiffness: 30000 };
            const reaction = low.groundLoads({ ground });
            const lift = low.stepFloating(0.001, { ground, gravity: [0, 0, 0] });
            if (!(reaction.contacts > 0 && reaction.force[2] > 0 && lift.linear[2] > 0)) {
                throw Error("invalid ground reaction");
            }
            const next = state.step(0.001, { velocity, effort });
            const energy = robot.forward(next.position).energy({ velocity: next.velocity });
            if (!(energy.kinetic > 0 && Number.isFinite(energy.potential))) throw Error("invalid robot energy");
            return Math.max(...Array.from(recovered, ([name, value]) =>
                Math.abs(value - (acceleration.get(name) ?? 0))));
        });
        assert.ok(error < 1e-9, `robot acceleration error ${error}`);
        assert.deepEqual(errors, []);
        console.log("Viewer passed on desktop and mobile layouts");
    } finally {
        await browser.close();
    }
})();
