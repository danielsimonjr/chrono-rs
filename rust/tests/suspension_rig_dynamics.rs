//! ChSuspensionTestRigPushrod solved in physics::System: the HMMWV front double wishbone with its Pitman arm on a fixed
//! chassis, a linear position motor from the chassis to each spindle, the data driver of
//! `suspension_rig_dynamics.dat` and the input stage of `wheeled::SuspensionTestRig`. 200 steps of 1 ms are compared with
//! the compiled rig of src/tests/rust/suspension-rig-dynamics.sh (row layout there).
use chrono_rs::{
    coupled::Couplings,
    drive::Drive,
    joints::{Joint, Solver},
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    shaft::{checkpoint::Train, MotorFunction},
    steering::{set_steering, PitmanSpec},
    wheel::{TMeasyModel, WheelSpec},
    wheeled::{
        Axle, SuspensionRigAxle, SuspensionRigDataDriver, SuspensionRigKind, SuspensionSpec,
        SuspensionTestRig,
    },
};

// Tolerances, declared before the comparison. Chrono solves the linearized implicit Euler system with a direct solver and
// the port projects the velocity constraints with Barzilai-Borwein; the bounds are those of axle_replay.rs for the same
// suspension family (1e-6 m, 1e-3 m/s, 0.1 N). The actuator force balances the spring, shock, inertia and tire loads
// of about 3e5 N, each solved to the accuracy of the spring and shock forces; 2 N is 7e-6 of that load. The spin of the
// wheel about its axle has the bound of the spindle axis.
const POSITION: f64 = 1e-6;
const VELOCITY: f64 = 1e-3;
const FORCE: f64 = 0.1;
const ACTUATOR: f64 = 2.;
const SPIN: f64 = POSITION;
const MASS: f64 = 1e-12;
const DT: f64 = 1e-3;
const LIMIT: f64 = 0.15;

fn data(path: &str) -> String {
    let file = format!("{}/../data/vehicle/{path}", env!("CARGO_MANIFEST_DIR"));
    std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{file}: {e}"))
}

fn rows() -> Vec<Vec<f64>> {
    include_str!("suspension-rig-dynamics.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

struct Rig {
    world: System,
    train: Train,
    links: Couplings,
    axle: Axle,
    steering: usize,
    motors: [usize; 2],
    reference: Vec<Body>,
    rest: [Vec3; 2],
}

fn rig() -> Rig {
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    world.joint_solver = Solver::BarzilaiBorwein;
    let mut chassis = Body::new(2000., Vec3::ZERO).unwrap();
    chassis.fixed = true;
    let chassis = world.add_body(chassis);
    let mut train = Train::default();
    let mut links = Couplings::default();
    // HMMWV_Vehicle.json: steering location and orientation, front suspension location.
    let mount = Frame::new(
        Vec3::new(1.24498, 0., 0.101322),
        Quat::new(0.98699637, 0., 0.16074256, 0.).normalized(),
    );
    let pitman = PitmanSpec::from_json(&data("hmmwv/steering/HMMWV_PitmanArm.json"))
        .unwrap()
        .install(&mut world, chassis, mount)
        .unwrap();
    let axle = SuspensionSpec::from_json(&data("hmmwv/suspension/HMMWV_DoubleWishboneFront.json"))
        .unwrap()
        .install(
            &mut world,
            &mut train,
            &mut links,
            chassis,
            Vec3::new(1.688965, 0., 0.),
            [0.; 2],
            Some(pitman.link),
        )
        .unwrap();
    // The wheel and the TMeasy tire add their mass and inertia to the spindle (ChWheel, ChTire::Initialize).
    let rim = WheelSpec::from_json(&data("hmmwv/wheel/HMMWV_Wheel.json")).unwrap();
    // The tire file has comment lines, which rapidjson accepts and the JSON reader does not.
    let text = data("hmmwv/tire/HMMWV_TMeasyTire.json");
    let text: String = text
        .lines()
        .filter(|l| !l.trim_start().starts_with("//"))
        .collect::<Vec<_>>()
        .join("\n");
    let tire = TMeasyModel::from_json(&text).unwrap();
    for s in axle.spindles() {
        let wheel = world.add_wheel(s, rim, 0., None).unwrap();
        world.fit_tmeasy(wheel, tire.clone()).unwrap();
        // ChSuspensionTestRigPushrod has no terrain under the tires (CalcTerrainHeight is -1000). The replay of the
        // compiled rig applies the tire load of the table instead (see `replay`).
        assert!(world.set_wheel_road(wheel, Vec3::new(0., 0., -1000.), Vec3::Z, 0.8));
    }
    let rest = axle.spindles().map(|s| world.bodies()[s].position);
    let mut motors = [0; 2];
    for (side, s) in axle.spindles().into_iter().enumerate() {
        // ChLinkMotorLinearPosition with the FREE guide, spindle first, chassis second, frame at the spindle.
        let law = MotorFunction::Constant(0.);
        let drive =
            Drive::linear_position(chassis, s, rest[side], Vec3::Z, law, 0.6, world.bodies())
                .unwrap();
        world.joints.push(Joint::Drive(drive));
        motors[side] = world.joints.len() - 1;
    }
    let reference = world.bodies().to_vec();
    Rig {
        world,
        train,
        links,
        axle,
        steering: pitman.actuator,
        motors,
        reference,
        rest,
    }
}

struct Worst(Vec<(&'static str, f64, f64)>);

impl Worst {
    fn check(&mut self, what: &'static str, error: f64, tolerance: f64) {
        match self.0.iter_mut().find(|w| w.0 == what) {
            Some(w) => w.1 = w.1.max(error),
            None => self.0.push((what, error, tolerance)),
        }
    }
}

/// Replay case `case` of the table with the driver `table` and return the largest error of each quantity.
fn replay(case: f64, table: &str, ground: bool) -> Worst {
    let rows: Vec<Vec<f64>> = rows()
        .into_iter()
        .filter(|r| r[1] == case)
        .map(|mut r| {
            r.remove(1);
            r
        })
        .collect();
    let mut rig = rig();
    let [left, right] = rig.axle.spindles();
    let header = &rows[0];
    assert_eq!(header[0], 0.);
    let spindle = &rig.world.bodies()[left];
    assert!(
        (spindle.mass() - header[1]).abs() <= MASS * header[1],
        "{} {}",
        spindle.mass(),
        header[1]
    );
    for (k, v) in [spindle.inertia.x, spindle.inertia.y, spindle.inertia.z]
        .into_iter()
        .enumerate()
    {
        assert!(
            (v - header[2 + k]).abs() <= MASS * header[2 + k],
            "inertia {k}: {v} {}",
            header[2 + k]
        );
    }
    let items = header[5] as usize;
    for (side, s) in [left, right].into_iter().enumerate() {
        let p = rig.world.bodies()[s].position;
        let at = 6 + 7 * side;
        assert!(
            (p - Vec3::new(header[at], header[at + 1], header[at + 2])).norm() < 1e-12,
            "{p:?}"
        );
    }
    let axle = SuspensionRigAxle {
        spindle: rig.rest,
        tire_radius: 0.4699,
    };
    let mut stage =
        SuspensionTestRig::new(SuspensionRigKind::Pushrod, &[axle], LIMIT, -1.).unwrap();
    stage.compiled_quirks = true;
    let mut driver = SuspensionRigDataDriver::from_text(table, 1, stage.delay()).unwrap();
    let Axle::Double(double) = &rig.axle else {
        panic!("not a double wishbone")
    };
    let elements = [double.springs, double.shocks];
    let mut worst = Worst(Vec::new());
    // The motor value of the last step on each side (see below).
    let mut held = [0.; 2];
    for row in &rows[1..] {
        let time = rig.world.time();
        assert!((time - row[2]).abs() < 1e-12);
        let inputs = driver.inputs().clone();
        let z = [left, right].map(|s| rig.world.bodies()[s].position.z);
        let step = stage.advance(time, &inputs, &[z]).unwrap();
        driver.synchronize(time).unwrap();
        worst.check("steering", (step.steering - row[3]).abs(), 1e-14);
        assert!(set_steering(&mut rig.world, rig.steering, step.steering));
        for side in 0..2 {
            // UpdateActuators: the motor holds minus the setpoint, and the spindle moves by the motor value along +Z.
            // The linearized implicit Euler stepper of Chrono loads the position residual that the last Update of the
            // previous step computed, before the new setpoint, and the rate of the new setpoint: the law holds the value
            // of the last step with the rate of this one.
            let value = stage.actuator_motion(step.setpoint[0][side]);
            let rate = stage.actuator_motion(step.setpoint_speed[0][side]);
            let law = MotorFunction::Ramp {
                intercept: held[side] - rate * time,
                slope: rate,
            };
            held[side] = value;
            let s = [left, right][side];
            let drive =
                Drive::linear_position(0, s, rig.rest[side], Vec3::Z, law, 0.6, &rig.reference)
                    .unwrap();
            rig.world.joints[rig.motors[side]] = Joint::Drive(drive);
        }
        let width = 20 + items;
        if ground {
            // The tire load of the compiled rig on each spindle: a world force at the spindle origin and a torque in
            // spindle axes, both from the tire accumulator of the step.
            for (side, s) in [left, right].into_iter().enumerate() {
                let r = &row[4 + width * side..4 + width * (side + 1)];
                let at = 14 + items;
                let force = Vec3::new(r[at], r[at + 1], r[at + 2]);
                let torque = Vec3::new(r[at + 3], r[at + 4], r[at + 5]);
                let body = rig.world.body_mut(s).unwrap();
                let torque = body.orientation.rotate(torque);
                body.apply_force(force);
                body.apply_torque(torque);
            }
        }
        rig.links.step(&mut rig.world, &mut rig.train, DT).unwrap();
        let after = rig.world.time();
        for (side, s) in [left, right].into_iter().enumerate() {
            let r = &row[4 + width * side..4 + width * (side + 1)];
            let body = &rig.world.bodies()[s];
            worst.check("setpoint", (step.setpoint[0][side] - r[0]).abs(), 1e-14);
            let force = rig.world.drive_reaction(rig.motors[side]).unwrap();
            // GetActuatorForce holds the tire load, so without it only the first step, before the tires touch the
            // plane z = 0, agrees.
            if ground || row[1] == 0. {
                worst.check("actuator force", (force - r[1]).abs(), ACTUATOR);
            }
            let p = Vec3::new(r[2], r[3], r[4]);
            worst.check("spindle position", (body.position - p).norm(), POSITION);
            let q = Quat::new(r[5], r[6], r[7], r[8]);
            let axis = body.orientation.rotate(Vec3::Y) - q.rotate(Vec3::Y);
            worst.check("spindle axis", axis.norm(), POSITION);
            // The spin of the free wheel about its axle, which the tire load drives.
            if ground {
                let dq = body.orientation.conjugate() * q;
                worst.check("spin about the axle", 2. * dq.y.abs(), SPIN);
            }
            let v = Vec3::new(r[9], r[10], r[11]);
            worst.check("spindle velocity", (body.velocity - v).norm(), VELOCITY);
            let travel = stage.wheel_travel(0, side, after, body.position.z).unwrap();
            worst.check("wheel travel", (travel - r[12]).abs(), POSITION);
            let camber = body.orientation.rotate(Vec3::Y).z;
            worst.check("camber sine", (camber - r[13]).abs(), POSITION);
            for (k, ids) in elements.iter().enumerate() {
                let state = rig.world.spring_state(ids[side]).unwrap();
                worst.check(
                    "spring and shock force",
                    (state.force.abs() - r[14 + k].abs()).abs(),
                    FORCE,
                );
            }
        }
    }
    for (what, error, tolerance) in &worst.0 {
        eprintln!("case {case}, {what}: largest error {error:e} (tolerance {tolerance:e})");
    }
    worst
}

/// The compiled rig, without steering: the tire load of the table on each spindle (see suspension-rig-dynamics.sh:
/// TestRigTerrain does not override ChTerrain::GetPoint, so the tires touch the plane z = 0), and every column matches:
/// GetActuatorForce, which holds that load, the spindle pose and velocity, the spin of the wheel, the wheel travel, the
/// camber and the spring and shock forces.
#[test]
fn pushrod_rig_moves_the_hmmwv_front_suspension_as_the_compiled_rig() {
    let worst = replay(0., include_str!("suspension_rig_dynamics_fixed.dat"), true);
    assert_eq!(worst.0.len(), 10);
    for (what, error, tolerance) in &worst.0 {
        assert!(error <= tolerance, "{what}: {error:e} > {tolerance:e}");
    }
}

/// The compiled rig with steering: the Pitman arm motor corrects toward the setpoint of the previous step (the residual
/// of the last Update), as the actuators do, and every column matches.
#[test]
fn pushrod_rig_with_steering_matches_the_compiled_rig() {
    let worst = replay(1., include_str!("suspension_rig_dynamics.dat"), true);
    assert_eq!(worst.0.len(), 10);
    for (what, error, tolerance) in &worst.0 {
        assert!(error <= tolerance, "{what}: {error:e} > {tolerance:e}");
    }
}

/// The documented rig has no terrain under the tires: the motion is the same, as the actuators prescribe the vertical
/// motion, and GetActuatorForce agrees at the first step only, before the compiled tires touch the plane z = 0.
#[test]
fn pushrod_rig_without_ground_keeps_the_motion() {
    let worst = replay(0., include_str!("suspension_rig_dynamics_fixed.dat"), false);
    assert_eq!(worst.0.len(), 9);
    for (what, error, tolerance) in &worst.0 {
        assert!(error <= tolerance, "{what}: {error:e} > {tolerance:e}");
    }
}
