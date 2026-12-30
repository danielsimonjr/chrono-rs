//! Steering subsystems replayed against the chrono_vehicle classes that steering-assembly.sh builds (ChRackPinion,
//! ChPitmanArm and ChRotaryArm read with ReadSteeringJSON, and HMMWV_PitmanArmShafts). Each case mounts one steering on a
//! fixed, tilted chassis at a rotated steering frame and compares the assembled bodies and joints, then 160 steps of 1 ms with a steering input that
//! ramps, holds, reaches full lock and returns, under a force at a point of the steering link. Row layout: see
//! src/tests/rust/steering-assembly.sh.
#[path = "common/assembly.rs"]
mod assembly;
use assembly::{joints, pose, rotation_error, rows, Worst};
use chrono_rs::{
    chrono_io::{
        output::{OutputFormat, OutputMode},
        output_database::OutputDatabase,
    },
    coupled::Couplings,
    hmmwv::pitman_arm_shafts,
    joints::{Joint, Solver},
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    shaft::checkpoint::Train,
    steering::{
        set_rack_speed_limit, set_steering, steering_state, PitmanColumn, PitmanSpec, RackSpec,
        RotarySpec,
    },
};

// Tolerances, declared before the comparison. Assembly values are closed form from the same hardpoints.
const ASSEMBLY: f64 = 1e-12;
// Under load Chrono solves the linearized implicit Euler system directly and Rust projects the velocity constraints with
// Barzilai-Borwein to 1e-10. Both solve the same rows, so position (m, rad) and velocity (m/s, rad/s) agree to that limit.
// The arms turn at up to 34 rad/s and their pivot gap reaches 3.9e-5 m. Position rows in world axes, in place of the axes
// of the arm, miss the term omega x gap: 1.04e-6 m and 1.56e-3 m/s for the MAN 5t arm at steps 90 and 121.
const POSITION: f64 = 1e-11;
const VELOCITY: f64 = 1e-9;
const DT: f64 = 1e-3;
const LOADS: [f64; 4] = [0., 400., -250., 600.];
const MOUNT: Vec3 = Vec3::new(0.9, 0.1, -0.05);
const MOUNT_ANGLE: f64 = 0.2;

const RACK: [&str; 7] = [
    "generic/steering/RackPinion.json",
    "hmmwv/steering/HMMWV_RackPinion.json",
    "citybus/steering/CityBus_RackPinion.json",
    "sedan/steering/Sedan_RackPinion.json",
    "audi/json/audi_RackPinion.json",
    "gator/json/Gator_RackPinion.json",
    "VW_microbus/json/van_RackPinion.json",
];
const PITMAN: [&str; 5] = [
    "generic/steering/PitmanArm.json",
    "hmmwv/steering/HMMWV_PitmanArm.json",
    "Nissan_Patrol/json/suv_PitmanArm.json",
    "Polaris/Polaris_PitmanArm.json",
    "fmi/wheeled_vehicle/PitmanArm.json",
];
const ROTARY: [&str; 8] = [
    "MAN/steering/MAN_10t_RotaryArm2.json",
    "MAN/steering/MAN_5t_RotaryArm.json",
    "citybus/steering/CityBus_RotaryArm.json",
    "duro/steering/duro_steering.json",
    "gclass/steering/G500_RotaryArm.json",
    "mtv/steering/FMTV_RotaryArm.json",
    "uaz/steering/UAZ469_RotaryArm.json",
    "uaz/steering/UAZBUS_RotaryArm.json",
];

/// steering-assembly.sh runs ChSystem::Update between Synchronize and DoStepDynamics, so its angle motors load the
/// residual of the new setpoint: switch off the residual of the last Update, which is the default of the drive.
fn update_after_command(world: &mut System, actuator: usize) {
    let Some(Joint::Drive(drive)) = world.joints.get_mut(actuator) else {
        panic!("the actuator is a drive")
    };
    assert!(drive.set_stale_residual(false));
}

fn data(path: &str) -> String {
    let file = format!("{}/../data/vehicle/{path}", env!("CARGO_MANIFEST_DIR"));
    std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{file}: {e}"))
}

fn mount_frame() -> Frame {
    Frame::new(MOUNT, Quat::from_axis_angle(Vec3::Z, MOUNT_ANGLE))
}

/// The steering bodies, the actuator and the rotation that takes the frame of each Rust body to the frame of the Chrono body.
struct Stand {
    world: System,
    actuator: usize,
    bodies: Vec<usize>,
    offsets: Vec<Quat>,
    line: Option<Line>,
}

/// The shafts of a steering column. The actuator of the stand is unused with a column.
struct Line {
    train: Train,
    couplings: Couplings,
    column: PitmanColumn,
}

fn stand(family: &str, text: &str) -> Option<Stand> {
    let (position, orientation) = pose();
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    world.joint_solver = Solver::BarzilaiBorwein;
    let mut chassis = Body::new(2000., position).unwrap();
    chassis.orientation = orientation;
    chassis.fixed = true;
    let chassis = world.add_body(chassis);
    let frame = mount_frame();
    let mut line = None;
    let (bodies, actuator) = match family {
        "shafts" | "shafts-stale" | "shafts-legacy" | "shafts-legacy-stale" => {
            let (arm, column) = pitman_arm_shafts(text == "rigid")?;
            let (mut train, mut couplings) = (Train::default(), Couplings::default());
            let systems = (&mut world, &mut train, &mut couplings);
            // ChShaftsMotorPosition::IntLoadConstraint_C evaluates its residual afresh, with or without ChSystem::Update.
            let column = column.install(&arm, systems, chassis, frame)?;
            line = Some(Line {
                train,
                couplings,
                column,
            });
            (vec![column.link, column.arm], usize::MAX)
        }
        "rack" | "rack-stale" => {
            let rack = RackSpec::from_json(text)?.install(&mut world, chassis, frame)?;
            // Chrono clamps the correction of a constraint error at 0.6 m/s.
            assert!(set_rack_speed_limit(&mut world, rack.actuator, Some(0.6)));
            if family == "rack-stale" {
                // Without ChSystem::Update before the step the actuator loads the residual of the last Update.
                let Some(Joint::Drive(drive)) = world.joints.get_mut(rack.actuator) else {
                    panic!("the actuator is a drive")
                };
                assert!(!drive.stale_residual() && drive.set_stale_residual(true));
            }
            (vec![rack.link], rack.actuator)
        }
        "pitman" => {
            let pitman = PitmanSpec::from_json(text)?.install(&mut world, chassis, frame)?;
            update_after_command(&mut world, pitman.actuator);
            (vec![pitman.link, pitman.arm], pitman.actuator)
        }
        "rotary" => {
            let arm = RotarySpec::from_json(text)?.install(&mut world, chassis, frame)?;
            assert_eq!(arm.hinge + 1, arm.actuator);
            update_after_command(&mut world, arm.actuator);
            (vec![arm.link], arm.actuator)
        }
        _ => panic!("family {family}"),
    };
    // Every steering body starts with the orientation of the steering frame in Chrono.
    let chrono = orientation * frame.rotation;
    let offsets: Vec<Quat> = bodies
        .iter()
        .map(|&id| world.bodies()[id].orientation.conjugate() * chrono)
        .collect();
    if family.starts_with("shafts-legacy") {
        // Before #648 C++ passed a world-space axis into a local constraint.
        let l = line.as_mut()?;
        let axis = offsets[1].rotate(chrono.rotate(Vec3::Z));
        let id = l.column.coupling;
        assert!(l.couplings.set_shaft_direction(id, axis, &world, &l.train));
    }
    Some(Stand {
        world,
        actuator,
        bodies,
        offsets,
        line,
    })
}

impl Stand {
    fn steer(&mut self, input: f64) -> bool {
        match &mut self.line {
            Some(l) => l.column.set_steering(&mut l.train, input),
            None => set_steering(&mut self.world, self.actuator, input),
        }
    }

    fn step(&mut self) -> Result<(), String> {
        match &mut self.line {
            Some(l) => l
                .couplings
                .step(&mut self.world, &mut l.train, DT)
                .map_err(|e| format!("{e:?}")),
            None => self.world.step(DT).map_err(|e| format!("{e:?}")),
        }
    }

    fn chrono_orientation(&self, k: usize) -> Quat {
        self.world.bodies()[self.bodies[k]].orientation * self.offsets[k]
    }

    /// Inertia tensor in the frame of the Chrono body: xx, yy, zz, xy, xz, yz.
    fn chrono_inertia(&self, k: usize) -> [f64; 6] {
        let body = &self.world.bodies()[self.bodies[k]];
        let basis = [Vec3::X, Vec3::Y, Vec3::Z].map(|e| self.offsets[k].rotate(e));
        let product = |i: usize, j: usize| {
            let (a, b) = (basis[i], basis[j]);
            body.inertia.x * a.x * b.x + body.inertia.y * a.y * b.y + body.inertia.z * a.z * b.z
        };
        [
            product(0, 0),
            product(1, 1),
            product(2, 2),
            product(0, 1),
            product(0, 2),
            product(1, 2),
        ]
    }
}

fn compare_assembly(rows: &[Vec<f64>], stand: &Stand, worst: &mut Worst, family: &str, file: &str) {
    let summary = rows.iter().find(|r| r[1] == 0.).unwrap();
    let world = &stand.world;
    // The fixed chassis is body 0.
    assert_eq!(
        summary[2] as usize,
        world.bodies().len() - 1,
        "{file}: bodies"
    );
    let mass: f64 = world.bodies()[1..].iter().map(Body::mass).sum();
    worst.check("total mass", (mass - summary[5]).abs() / mass, 1e-12);
    for (k, row) in rows.iter().filter(|r| r[1] == 1.).enumerate() {
        let body = &world.bodies()[stand.bodies[k]];
        let p = Vec3::new(row[3], row[4], row[5]);
        worst.check("body position", (body.position - p).norm(), ASSEMBLY);
        let q = Quat::new(row[6], row[7], row[8], row[9]);
        worst.check(
            "body rotation",
            rotation_error(stand.chrono_orientation(k), q),
            ASSEMBLY,
        );
        let inertia = stand.chrono_inertia(k);
        for (i, value) in inertia.iter().enumerate() {
            worst.check(
                "body inertia",
                (value - row[10 + i]).abs() / inertia[0].max(inertia[1]).max(inertia[2]),
                1e-12,
            );
        }
        worst.check("body mass", (body.mass() - row[2]).abs() / row[2], 1e-12);
    }
    // Joints match by code and nearest anchor. Chrono builds the Pitman and rotary hinges as rotation motors (13) and
    // the rack guide as a prismatic joint; the linear actuator (14) is the drive, not a separate joint.
    let mut ours = joints(world);
    let theirs: Vec<&Vec<f64>> = rows.iter().filter(|r| r[1] == 2. && r[2] != 14.).collect();
    assert_eq!(ours.len(), theirs.len(), "{file}: joints {ours:?}");
    for row in theirs {
        let code = if row[2] == 13. { 0 } else { row[2] as u8 };
        let p = Vec3::new(row[3], row[4], row[5]);
        let z = Vec3::new(row[6], row[7], row[8]);
        let (k, distance) = ours
            .iter()
            .enumerate()
            .filter(|(_, j)| j.0 == code)
            .map(|(k, j)| (k, anchor_error(j, code, p) + axis_error(j, z)))
            .min_by(|a, b| a.1.partial_cmp(&b.1).unwrap())
            .unwrap_or_else(|| panic!("{file}: no joint of code {code}"));
        let joint = ours.swap_remove(k);
        if !worst.strict {
            eprintln!("{family} {file}: joint {code} error {distance:e}");
        }
        worst.check("joint anchor", anchor_error(&joint, code, p), ASSEMBLY);
        worst.check("joint axis", axis_error(&joint, z), 1e-12);
    }
}

/// Distance from the Chrono frame position to the anchor of a joint. Chrono reports the frame on the second body of
/// a revolute-spherical joint, which is the ball: the second end of the Rust summary.
fn anchor_error(joint: &assembly::Summary, code: u8, p: Vec3) -> f64 {
    match (code, joint.3) {
        (12, Some((ball, _))) => (ball - p).norm(),
        _ => (joint.1 - p).norm(),
    }
}

fn axis_error(joint: &assembly::Summary, z: Vec3) -> f64 {
    joint
        .2
        .map_or(0., |axis| 1. - axis.normalized().dot(z).abs())
}

/// Steering input of step n (1 to 160): the ramp, hold, full lock and return of the generator.
fn input_at(phase: usize, k: usize) -> f64 {
    let f = k as f64 / 40.0;
    match phase {
        0 => 0.5 * f,
        1 => 0.5,
        2 => 0.5 - 1.5 * f,
        _ => -1.0 + f,
    }
}

fn compare_sample(row: &[f64], stand: &Stand, worst: &mut Worst, loaded: bool) {
    let (tolerance, velocity) = if loaded {
        (POSITION, VELOCITY)
    } else {
        (ASSEMBLY, ASSEMBLY)
    };
    for k in 0..stand.bodies.len() {
        let b = &row[6 + 13 * k..19 + 13 * k];
        let body = &stand.world.bodies()[stand.bodies[k]];
        let p = Vec3::new(b[0], b[1], b[2]);
        worst.check("body position", (body.position - p).norm(), tolerance);
        let q = Quat::new(b[3], b[4], b[5], b[6]);
        worst.check(
            "body rotation",
            rotation_error(stand.chrono_orientation(k), q),
            tolerance,
        );
        let v = Vec3::new(b[7], b[8], b[9]);
        let w = Vec3::new(b[10], b[11], b[12]);
        if !worst.strict {
            eprintln!(
                "    {} body {k}: position {:e} rotation {:e} velocity {:e} angular {:e} omega {:.10} vs {:.10}",
                worst.context,
                (body.position - p).norm(),
                rotation_error(stand.chrono_orientation(k), q),
                (body.velocity - v).norm(),
                (body.angular_velocity - w).norm(),
                body.angular_velocity.norm(),
                w.norm()
            );
        }
        worst.check("body velocity", (body.velocity - v).norm(), velocity);
        worst.check(
            "body angular velocity",
            (body.angular_velocity - w).norm(),
            velocity,
        );
    }
    if let Some(l) = &stand.line {
        // The setpoint and its rate, the angles and the speeds of the four shafts, and the violations of the shaft links.
        let motor = l.train.driven_motor_state(l.column.motor).unwrap();
        worst.check("shaft command", (motor.command[0] - row[33]).abs(), 1e-14);
        for (k, id) in l.column.shafts.into_iter().enumerate() {
            let shaft = l.train.shafts[id];
            let (angle, speed) = (row[35 + k], row[39 + k]);
            worst.check("shaft angle", (shaft.angle - angle).abs(), tolerance);
            worst.check("shaft speed", (shaft.speed - speed).abs(), velocity);
        }
        let violation = motor.violation.unwrap();
        worst.check(
            "shaft motor violation",
            (violation - row[44]).abs(),
            tolerance,
        );
    }
}

// The guide precedes the ChLinkLockLinActuator in assembly order. Read both
// marker frames, including the zero components and the signed residual.
fn compare_rack(row: &[f64], sample: &[f64], stand: &Stand, worst: &mut Worst) {
    assert_eq!(row.len(), 15);
    assert_eq!(row[..2], [sample[0], sample[2]]);
    let frame = stand.world.output_components().unwrap();
    // The snapshot below is compared at full precision with C++.
    // Check that the public writer forwards it at this frame and system time.
    let mut actual = OutputDatabase::new(OutputFormat::Ascii, OutputMode::Frames, false).unwrap();
    let mut expected = actual.clone();
    stand
        .world
        .write_output(row[1] as i32, &mut actual)
        .unwrap();
    expected
        .write(row[1] as i32, stand.world.time(), &[&frame], &[])
        .unwrap();
    assert_eq!(actual.finish().unwrap(), expected.finish().unwrap());
    assert!(frame.lin_motors.is_empty() && frame.rot_motors.is_empty());
    assert_eq!(frame.joints.len(), 2);
    let rack = &frame.joints[1];
    assert_eq!(rack.violations.len(), 1);
    for (k, actual) in [rack.force1, rack.force2, rack.torque1, rack.torque2]
        .into_iter()
        .enumerate()
    {
        let j = 2 + 3 * k;
        let error = (actual - Vec3::new(row[j], row[j + 1], row[j + 2])).norm();
        if k < 2 {
            worst.check("rack reaction force", error, 2e-6);
        } else {
            worst.check("rack reaction torque", error, 1e-10);
        }
    }
    worst.check(
        "rack signed violation",
        (rack.violations[0] - row[14]).abs(),
        1e-12,
    );
}

fn compare_samples(
    rows: &[Vec<f64>],
    stand: &mut Stand,
    worst: &mut Worst,
    family: &str,
    file: &str,
) {
    let output = match family {
        "rack" => Some(include_str!("steering-rack-output.csv")),
        "rack-stale" => Some(include_str!("steering-rack-stale-output.csv")),
        _ => None,
    };
    let mut samples = rows.iter().filter(|r| r[1] == 5.);
    let first = samples.next().unwrap();
    worst.context = format!("{file} step 0");
    compare_sample(first, stand, worst, false);
    let mut records = output.map(|csv| {
        let table = assembly::rows(csv);
        assert_eq!(table.len(), RACK.len() * 13);
        table.into_iter().filter(|r| r[0] == first[0])
    });
    if let Some(rows) = &mut records {
        compare_rack(&rows.next().unwrap(), first, stand, worst);
    }
    let (position, orientation) = pose();
    let _ = position;
    // The load of steering-assembly.sh is a ChLoadBodyForce, whose ChLoad::Update computes the generalized load: without
    // ChSystem::Update before the step (the families *-stale) the step applies the load of the last Update, the one of
    // the previous step, at the current pose.
    let mut previous = 0.;
    for (phase, load) in LOADS.into_iter().enumerate() {
        for k in 1..=40 {
            let applied = if family.ends_with("-stale") {
                previous
            } else {
                load
            };
            previous = load;
            let input = input_at(phase, k);
            assert!(stand.steer(input));
            let link = stand.bodies[0];
            let local = Vec3::new(0.05, 0.1, 0.02);
            let point =
                stand.world.bodies()[link].position + stand.chrono_orientation(0).rotate(local);
            let force = orientation.rotate(Vec3::new(0.2 * applied, applied, 0.4 * applied));
            stand
                .world
                .body_mut(link)
                .unwrap()
                .apply_force_at(force, point);
            stand
                .step()
                .unwrap_or_else(|e| panic!("{file} load {load} step {k}: {e}"));
            if family == "rack-stale" {
                stand.world = System::from_checkpoint(&stand.world.checkpoint().unwrap()).unwrap();
            }
            if [1, 10, 40].contains(&k) {
                let row = samples.next().unwrap();
                assert_eq!(row[4], input, "{file}: input of step {}", row[2]);
                assert_eq!(row[5], load);
                worst.context = format!("{file} step {} load {load}", row[2]);
                compare_sample(row, stand, worst, true);
                if let Some(rows) = &mut records {
                    compare_rack(&rows.next().unwrap(), row, stand, worst);
                }
            }
        }
    }
    assert!(samples.next().is_none());
    if let Some(mut rows) = records {
        assert!(rows.next().is_none());
    }
}

fn replay(family: &str, csv: &str, files: &[&str]) {
    let table = rows(csv);
    if matches!(family, "shafts" | "shafts-stale") {
        for row in table.iter().filter(|r| r[1] == 5.) {
            // Fixed chassis: shaft A must track the local Z spin of the arm.
            assert!((row[42] - row.last().unwrap()).abs() < 1e-9);
        }
    }
    let mut worst = Worst::default();
    assert_eq!(table.last().unwrap()[0] as usize + 1, files.len());
    for (index, file) in files.iter().enumerate() {
        let rows: Vec<Vec<f64>> = table
            .iter()
            .filter(|r| r[0] as usize == index)
            .cloned()
            .collect();
        let text = if family.starts_with("shafts") {
            (*file).to_string()
        } else {
            data(file)
        };
        let mut stand = stand(family, &text).unwrap_or_else(|| panic!("{file}: not read"));
        worst.context = (*file).to_string();
        compare_assembly(&rows, &stand, &mut worst, family, file);
        compare_samples(&rows, &mut stand, &mut worst, family, file);
        // The steering state reads the motion of the actuator that the table implies.
        if stand.line.is_none() {
            let state = steering_state(&stand.world, stand.actuator).unwrap();
            assert!((state.input - input_at(3, 40)).abs() < 1e-15);
        }
    }
    eprintln!("{family}: {} rows", table.len());
    worst.print(family);
}

#[test]
fn rack_pinion_matches_chrono_vehicle() {
    replay("rack", include_str!("steering-rack.csv"), &RACK);
}

/// steering-assembly.sh without ChSystem::Update between Synchronize and DoStepDynamics (family rack-stale): the
/// ChLinkLockLinActuator of ChRackPinion corrects toward the input of the last step, with `Drive::set_stale_residual`.
/// With the residual of the new input the rack of the generic file is 5.5e-4 m off at step 10.
#[test]
fn rack_pinion_without_update_matches_chrono_vehicle() {
    replay("rack-stale", include_str!("steering-rack-stale.csv"), &RACK);
}

#[test]
fn pitman_arm_matches_chrono_vehicle() {
    replay("pitman", include_str!("steering-pitman.csv"), &PITMAN);
}

#[test]
fn rotary_arm_matches_chrono_vehicle() {
    replay("rotary", include_str!("steering-rotary.csv"), &ROTARY);
}

#[test]
fn steering_column_matches_chrono_vehicle() {
    let table = include_str!("steering-shafts.csv");
    replay("shafts", table, &["rigid", "compliant"]);
}

/// steering-assembly.sh without ChSystem::Update between Synchronize and DoStepDynamics (family shafts-stale), as a
/// ChWheeledVehicle steps. ChShaftsMotorPosition evaluates its residual afresh (ChShaftsMotorPosition.cpp:79), so the
/// motor of ChPitmanArmShafts needs no residual of the last Update; the ChLoadBodyForce on the link applies the load of
/// the previous step, which the compliant column feels (1.7e-4 m against the family shafts) and the rigid one does not.
#[test]
fn steering_column_without_update_matches_chrono_vehicle() {
    let table = include_str!("steering-shafts-stale.csv");
    replay("shafts-stale", table, &["rigid", "compliant"]);
}

#[test]
fn wrong_templates_bad_mounts_and_bad_commands_are_rejected_without_a_change() {
    let (rack, pitman, rotary) = (data(RACK[0]), data(PITMAN[0]), data(ROTARY[0]));
    for (family, text) in [
        ("rack", &pitman),
        ("rack", &rotary),
        ("pitman", &rack),
        ("pitman", &rotary),
        ("rotary", &rack),
        ("rotary", &pitman),
    ] {
        assert!(stand(family, text).is_none(), "{family}");
    }
    let mut s = stand("pitman", &pitman).unwrap();
    let before = s.world.checkpoint().unwrap();
    for input in [1.0000001, -1.1, f64::NAN, f64::INFINITY] {
        assert!(!set_steering(&mut s.world, s.actuator, input));
    }
    let nan_mount = Frame::new(Vec3::new(f64::NAN, 0., 0.), Quat::IDENTITY);
    let null_mount = Frame {
        position: Vec3::ZERO,
        rotation: Quat::new(0., 0., 0., 0.),
    };
    for frame in [nan_mount, null_mount] {
        assert!(RackSpec::from_json(&rack)
            .unwrap()
            .install(&mut s.world, 0, frame)
            .is_none());
        assert!(PitmanSpec::from_json(&pitman)
            .unwrap()
            .install(&mut s.world, 0, frame)
            .is_none());
        assert!(RotarySpec::from_json(&rotary)
            .unwrap()
            .install(&mut s.world, 0, frame)
            .is_none());
    }
    // A chassis that does not exist.
    assert!(RackSpec::from_json(&rack)
        .unwrap()
        .install(&mut s.world, 99, mount_frame())
        .is_none());
    assert_eq!(before, s.world.checkpoint().unwrap());
    // A steering input outside the range leaves the commanded state alone.
    assert_eq!(steering_state(&s.world, s.actuator).unwrap().input, 0.);
}

#[test]
fn steering_column_before_648() {
    let files = &["rigid", "compliant"];
    replay(
        "shafts-legacy",
        include_str!("steering-shafts-legacy.csv"),
        files,
    );
    replay(
        "shafts-legacy-stale",
        include_str!("steering-shafts-legacy-stale.csv"),
        files,
    );
}
