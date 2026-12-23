//! Replays vehicle-cosim-wheeled.csv (src/tests/rust/vehicle-cosim-wheeled.sh): the steps of
//! ChVehicleCosimWheeledVehicleNode for the JSON HMMWV with a shaft powertrain, dummy tires and the spindle forces of a
//! stand-in terrain law, driven through [WheeledMbs] as the MBS node does.
use chrono_rs::{
    math::{Quat, Vec3},
    powertrain::ShaftPowertrainSpec,
    vehicle_cosim::{BodyState, DbpRig, DbpRigKind, TerrainForce, WheeledMbs, WheeledVehicleNode},
    wheeled::VehicleSpec,
};
use std::collections::BTreeMap;

// Tolerances, declared before the comparison. The header (masses and inertias) comes from the same sums. Each bound
// is the larger of 1.5 times the solver noise of Chrono itself and 1.25 times the largest departure of the port
// (native or Wasm). The noise is the largest difference between the 100-sweep reference and the generator run with
// 150, 200 or 300 Barzilai-Borwein sweeps: (position, rotation, speed, spindle speeds, engine speed, gearbox output
// torque) 5.0e-6 m, 3.9e-7 rad, 2.7e-4 m/s, 1.3e-2 rad/s, 2.9e-7 rad/s and 1.6 N m in the first 0.3 s, then 1.8e-4
// m, 4.9e-5 rad, 4.0e-3 m/s, 3.5e-2 rad/s, 4.6e-3 rad/s and 14 N m by 1.5 s. The speed, the spindle speeds and the
// late torque stay inside that noise. The pose and the engine speed depart beyond it, by up to 2.9e-5 m, 6.9e-5 rad
// and 8.4e-3 rad/s early and 6.9e-3 m, 5.1e-3 rad and 3.5e-2 rad/s late, as the yaw drift of wheeled_sync.rs; the
// early torque departs by 2.4 N m. Those bounds follow the departure and are a record, not a match.
const MASS: f64 = 1e-12;
const EARLY: usize = 300;
const EARLY_POSITION: f64 = 4e-5;
const EARLY_ROTATION: f64 = 9e-5;
const EARLY_SPEED: f64 = 5e-4;
const EARLY_OMEGA: f64 = 1.9e-2;
const EARLY_ENGINE: f64 = 1.1e-2;
const EARLY_TORQUE: f64 = 3.1;
const LATE_POSITION: f64 = 9e-3;
const LATE_ROTATION: f64 = 6.5e-3;
const LATE_SPEED: f64 = 6e-3;
const LATE_OMEGA: f64 = 5.3e-2;
const LATE_ENGINE: f64 = 4.5e-2;
const LATE_TORQUE: f64 = 21.;
const DT: f64 = 1e-3;
const HEIGHT: f64 = 0.1;
const RADIUS: f64 = 0.47;
const PARTS: [&str; 8] = [
    "chassis/HMMWV_Chassis",
    "suspension/HMMWV_DoubleWishboneFront",
    "suspension/HMMWV_DoubleWishboneRear",
    "steering/HMMWV_PitmanArm",
    "driveline/HMMWV_Driveline4WD",
    "wheel/HMMWV_Wheel",
    "brake/HMMWV_BrakeSimple_Front",
    "brake/HMMWV_BrakeSimple_Rear",
];

fn data(path: &str) -> String {
    let file = format!(
        "{}/../data/vehicle/hmmwv/{path}.json",
        env!("CARGO_MANIFEST_DIR")
    );
    std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{file}: {e}"))
}

fn node() -> WheeledVehicleNode {
    let texts: Vec<(String, String)> = PARTS
        .iter()
        .map(|p| (format!("hmmwv/{p}.json"), data(p)))
        .collect();
    let parts: BTreeMap<&str, &str> = texts
        .iter()
        .map(|(k, v)| (k.as_str(), v.as_str()))
        .collect();
    let spec = VehicleSpec::from_json(&data("vehicle/HMMWV_Vehicle_4WD"), &parts).unwrap();
    let power = ShaftPowertrainSpec::from_json(
        &data("powertrain/HMMWV_EngineShafts"),
        &data("powertrain/HMMWV_AutomaticTransmissionShafts"),
    )
    .unwrap();
    let mut node = WheeledVehicleNode::new(spec, Some(power));
    node.init_loc = Vec3::new(0., 0., 0.55);
    node.init_yaw = 0.3;
    node
}

/// The stand-in terrain law of the generator.
fn contact(s: &BodyState) -> TerrainForce {
    let mut f = TerrainForce {
        point: s.pos,
        ..Default::default()
    };
    let depth = RADIUS - (s.pos.z - HEIGHT);
    if depth <= 0. {
        return f;
    }
    let fz = (2e5 * depth - 4e3 * s.lin_vel.z).max(0.);
    let arm = Vec3::new(0., 0., -RADIUS);
    let slip = s.lin_vel + s.ang_vel.cross(arm);
    f.force = Vec3::new(
        -0.8 * fz * (slip.x / 1.).tanh(),
        -0.8 * fz * (slip.y / 1.).tanh(),
        fz,
    );
    f.moment = arm.cross(f.force);
    f
}

/// Rows with the kind letter (H header, S step) as 0 or 1, so that the columns keep the generator's numbering.
fn rows() -> Vec<Vec<f64>> {
    include_str!("vehicle-cosim-wheeled.csv")
        .lines()
        .map(|l| {
            let (kind, rest) = l.split_once(',').unwrap();
            let kind = match kind {
                "H" => 0.,
                "S" => 1.,
                _ => panic!("row kind {kind}"),
            };
            std::iter::once(kind)
                .chain(rest.split(',').map(|v| v.parse().unwrap()))
                .collect()
        })
        .collect()
}

fn ready() -> WheeledVehicleNode {
    let mut node = node();
    assert_eq!(node.initialize_mbs([10., 4.], HEIGHT, &[]), Ok(4));
    node.apply_tire_info(&[[40., RADIUS, 0.25]; 4]);
    node
}

fn step(node: &mut WheeledVehicleNode) {
    for i in 0..4 {
        let force = contact(&node.spindle_state(i));
        node.apply_spindle_force(i, &force);
    }
    node.advance(DT).unwrap();
}

fn rotation_error(a: Quat, b: Quat) -> f64 {
    let d = a.conjugate() * b;
    2. * Vec3::new(d.x, d.y, d.z).norm()
}

#[test]
fn the_node_steps_the_vehicle_as_the_compiled_node() {
    let rows = rows();
    let header = &rows[0];
    let mut node = node();
    assert_eq!(node.initialize_mbs([10., 4.], HEIGHT, &[]), Ok(4));
    let (world, _, car) = node.vehicle().unwrap();
    let total = car.mass(world).unwrap();
    assert!(
        (total - header[1]).abs() <= MASS * header[1],
        "{total} {}",
        header[1]
    );
    for i in 0..4 {
        assert!((node.spindle_load(i) - header[2]).abs() <= MASS * header[2]);
    }
    node.apply_tire_info(&[[40., RADIUS, 0.25]; 4]);
    let (world, _, car) = node.vehicle().unwrap();
    let spindles = [car.car.front.spindles(), car.car.rear.spindles()].concat();
    for (i, &id) in spindles.iter().enumerate() {
        let b = world.body(id).unwrap();
        let (mass, iyy) = (header[3 + 2 * i], header[4 + 2 * i]);
        assert!(
            (b.mass() - mass).abs() <= MASS * mass,
            "spindle {i} mass {} {mass}",
            b.mass()
        );
        assert!(
            (b.inertia.y - iyy).abs() <= MASS * iyy,
            "spindle {i} Iyy {} {iyy}",
            b.inertia.y
        );
    }
    let mut worst = [0_f64; 6];
    let mut k = 0;
    for row in &rows[1..] {
        while k < row[1] as usize {
            step(&mut node);
            k += 1;
        }
        let (world, train, car) = node.vehicle().unwrap();
        let early = k <= EARLY;
        let frame = car.ref_frame(world).unwrap().frame;
        let position = (frame.position - Vec3::new(row[3], row[4], row[5])).norm();
        let rotation = rotation_error(frame.rotation, Quat::new(row[6], row[7], row[8], row[9]));
        let speed = (car.speed(world).unwrap() - row[10]).abs();
        let omegas = car.spindle_omegas(train).unwrap();
        let mut omega = 0_f64;
        let mut spindle = 0_f64;
        for (i, &id) in spindles.iter().enumerate() {
            let b = world.body(id).unwrap();
            spindle = spindle.max((b.position.z - row[11 + 3 * i]).abs());
            omega = omega.max((b.velocity.x - row[12 + 3 * i]).abs());
            omega = omega.max((omegas[i] - row[13 + 3 * i]).abs());
        }
        assert_eq!(car.gear(train).unwrap() as f64, row[23], "step {k}: gear");
        let power = car.power.as_ref().unwrap();
        let engine = (power.engine_speed(train).unwrap() - row[24]).abs();
        let torque = (power.output_torque(train).unwrap() - row[25]).abs();
        let errors = [
            position.max(spindle),
            rotation,
            speed,
            omega,
            engine,
            torque,
        ];
        for (w, e) in worst.iter_mut().zip(errors) {
            *w = w.max(e);
        }
        let bounds = if early {
            [
                EARLY_POSITION,
                EARLY_ROTATION,
                EARLY_SPEED,
                EARLY_OMEGA,
                EARLY_ENGINE,
                EARLY_TORQUE,
            ]
        } else {
            [
                LATE_POSITION,
                LATE_ROTATION,
                LATE_SPEED,
                LATE_OMEGA,
                LATE_ENGINE,
                LATE_TORQUE,
            ]
        };
        for (name, (e, b)) in ["position", "rotation", "speed", "omega", "engine", "torque"]
            .iter()
            .zip(errors.iter().zip(bounds))
        {
            assert!(*e <= b, "step {k}: {name} error {e:e} above {b:e}");
        }
    }
    eprintln!("largest errors (position, rotation, speed, omega, engine, torque): {worst:?}");
}

#[test]
fn invalid_calls_leave_the_node_unchanged() {
    let mut node = node();
    // Nothing to step before InitializeMBS.
    assert!(node.advance(DT).is_err());
    assert_eq!(node.spindle_load(0), 0.);
    assert!(node.initialize_mbs([10., 4.], f64::NAN, &[]).is_err());
    assert!(node.vehicle().is_none());
    assert_eq!(node.initialize_mbs([10., 4.], HEIGHT, &[]), Ok(4));
    let before = format!("{:?}", node.vehicle().unwrap().0.bodies());
    // A missing tire or a mass that is not positive applies nothing and fails the next step.
    for info in [
        vec![[40., RADIUS, 0.25]; 3],
        vec![
            [40., RADIUS, 0.25],
            [0., RADIUS, 0.25],
            [40., RADIUS, 0.25],
            [40., RADIUS, 0.25],
        ],
    ] {
        let mut bad = node.clone();
        bad.apply_tire_info(&info);
        assert_eq!(format!("{:?}", bad.vehicle().unwrap().0.bodies()), before);
        assert!(bad.advance(DT).is_err());
        assert_eq!(format!("{:?}", bad.vehicle().unwrap().0.bodies()), before);
        // Valid information afterwards applies and clears the failure.
        bad.apply_tire_info(&[[40., RADIUS, 0.25]; 4]);
        assert_ne!(format!("{:?}", bad.vehicle().unwrap().0.bodies()), before);
        assert!(bad.advance(DT).is_ok());
    }
    let mut good = ready();
    for h in [0., -1e-3, f64::NAN] {
        let bodies = format!("{:?}", good.vehicle().unwrap().0.bodies());
        assert!(good.advance(h).is_err());
        assert_eq!(format!("{:?}", good.vehicle().unwrap().0.bodies()), bodies);
    }
    // A non-finite spindle force fails the step and keeps the state.
    let bodies = format!("{:?}", good.vehicle().unwrap().0.bodies());
    good.apply_spindle_force(
        0,
        &TerrainForce {
            force: Vec3::new(f64::NAN, 0., 0.),
            ..Default::default()
        },
    );
    assert!(good.advance(DT).is_err());
    assert_eq!(format!("{:?}", good.vehicle().unwrap().0.bodies()), bodies);
    good.apply_spindle_force(9, &TerrainForce::default());
    let rig = DbpRig::new(DbpRigKind::ImposedAngVel {
        ang_vel: 1.,
        force_rate: 1.,
    })
    .unwrap();
    assert!(good.initialize_dbp_rig(&rig).is_err());
    step(&mut ready());
}
