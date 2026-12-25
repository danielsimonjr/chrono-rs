//! [TrackedDrive] against the wrappers m113::M113 and marder::Marder stepped by ChTrackedVehicle::Synchronize and
//! Advance (src/tests/rust/tracked-sync.sh): 60 steps of 0.5 ms in a row from Initialize, without contacts, with the
//! direct solver on both sides.
use chrono_rs::{
    brake::set_brake_tie,
    coupled::Couplings,
    driveline::track::DoublePinTopology,
    math::{Frame, Quat, Vec3},
    physics::System,
    powertrain::DriveMode,
    shaft::checkpoint::{save_train, Train},
    vehicle_core::DriverCommands,
    vehicle_cosim::TerrainForce,
    vehicle_models::{
        tracked_model::{DrivelineTypeTv, TrackShoeType, TrackedModel},
        tracked_sync::{InstalledTrackBrake, TrackedDrive},
        wrapper::{EngineKind, TransmissionKind},
    },
};

const DT: f64 = 5e-4;
const STEPS: usize = 60;

fn rows() -> Vec<Vec<f64>> {
    include_str!("tracked-sync.csv")
        .lines()
        .map(|l| l.split(',').map(|s| s.parse().unwrap()).collect())
        .collect()
}

struct Run {
    world: System,
    train: Train,
    links: Couplings,
    car: TrackedDrive,
}

fn model(case: usize) -> TrackedModel {
    let mut m = TrackedModel::new(if case == 2 { "Marder" } else { "M113" }).unwrap();
    m.set_compiled_quirks(true);
    m.create_track(case < 2);
    match case {
        0 => {
            assert!(m.set_init_fwd_vel(5.));
            assert!(m.set_aerodynamic_drag(0.6, 6., 1.25));
        }
        1 => {
            assert!(m.set_track_shoe_type(TrackShoeType::DoublePin));
            assert!(m.set_double_pin_track_shoe_type(DoublePinTopology::OneConnector));
            m.set_chassis_fixed(true);
        }
        2 => assert!(m.set_init_position(Frame::new(
            Vec3::new(1., -2., 1.5),
            Quat::from_axis_angle(Vec3::Z, 0.4),
        ))),
        3 => {
            assert!(m.set_gyration_mode(true));
            m.set_engine_type(EngineKind::Simple);
        }
        _ => {}
    }
    if matches!(case, 1 | 4 | 5) {
        assert!(m.set_driveline_type(DrivelineTypeTv::Bds));
    }
    if matches!(case, 1 | 5) {
        m.set_engine_type(EngineKind::SimpleMap);
        m.set_transmission_type(TransmissionKind::AutomaticSimpleMap);
    }
    m
}

fn build(m: &TrackedModel, directions: [Vec3; 2]) -> Run {
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    let (mut train, mut links) = (Train::default(), Couplings::default());
    let mut car =
        TrackedDrive::install_along(m, &mut world, &mut train, &mut links, directions).unwrap();
    assert!(car.set_direct_solver(&mut world, &mut train));
    assert!(car.set_lag(&mut world, true));
    Run {
        world,
        train,
        links,
        car,
    }
}

fn start(case: usize) -> Run {
    let motor = if case == 5 { Vec3::Y } else { Vec3::X };
    build(&model(case), [motor, Vec3::Y])
}

fn driver(n: usize) -> DriverCommands {
    let k = n / 15;
    let mut d = DriverCommands::default();
    assert!(d.set_throttle([0.8, 0.5, 0.1, 1.][k]));
    assert!(d.set_steering([0.3, -0.6, 0.5, -0.2][k]));
    assert!(d.set_braking([0., 0.2, 0.9, 0.][k]));
    d
}

impl Run {
    fn forces(&self, n: usize) -> [Vec<TerrainForce>; 2] {
        [0, 1].map(|side| {
            let s = [1., -1.][side];
            let shoes = &self.car.installed.tracks[side].shoes;
            shoes
                .iter()
                .enumerate()
                .map(|(i, &b)| TerrainForce {
                    point: self.world.body(b).unwrap().position + Vec3::new(0.01, 0.02 * s, -0.03),
                    force: Vec3::new(40. * (i % 3) as f64, 25. * s, (10 * (i % 7) + 2 * n) as f64),
                    moment: Vec3::new(0.5 * (i % 5) as f64, -0.25 * n as f64, s),
                })
                .collect()
        })
    }

    fn step(&mut self, case: usize, n: usize) {
        let (car, world, train) = (&mut self.car, &mut self.world, &mut self.train);
        match (case, n) {
            (1, 20) | (4, 40) => assert!(car.lock_differential(train, true)),
            (1 | 2, 45) => car.disconnect_driveline(train).unwrap(),
            (3, 30) => car.set_drive_mode(train, DriveMode::Reverse).unwrap(),
            _ => {}
        }
        if case == 0 && !(25..35).contains(&n) {
            let forces = self.forces(n);
            let (car, world, train) = (&mut self.car, &mut self.world, &mut self.train);
            car.synchronize_with_forces(world, train, &driver(n), &forces)
                .unwrap();
        } else {
            car.synchronize(world, train, &driver(n)).unwrap();
        }
        self.car
            .advance(&mut self.world, &mut self.train, &mut self.links, DT)
            .unwrap();
    }

    /// A simple brake turns its torque against the sign of the hub spin. Where the compiled spin is rounding noise about
    /// zero, take that sign from the table. The table has the spin of the chassis relative to the gear.
    fn ties(&mut self, spins: [f64; 2]) {
        for (brake, spin) in self.car.brakes.clone().iter().zip(spins) {
            if let (InstalledTrackBrake::Simple { joint, .. }, true) =
                (brake, spin != 0. && spin.abs() < 1e-9)
            {
                assert!(set_brake_tie(&mut self.world, *joint, Some(-spin)));
            }
        }
    }

    fn summary(&self) -> Vec<f64> {
        let c = &self.car;
        let (w, t) = (&self.world, &self.train);
        let p = c.installed.chassis.reference_frame(w).unwrap().position;
        let q = c.powertrain_queries(t, &self.links).unwrap();
        let mut v = vec![p.x, p.y, p.z];
        v.extend(c.axles.map(|a| t.shafts[a].speed));
        v.extend(c.sprocket_torques(t).unwrap());
        v.extend(c.sprocket_speeds(t).unwrap());
        v.extend(c.brake_torques(w, t).unwrap());
        v.extend([0, 1].map(|s| c.brake_speed(w, s).unwrap_or(-1.)));
        v.extend([
            c.driveshaft_speed(t).unwrap(),
            c.powertrain_torque(t).unwrap(),
            q.motor_speed,
            q.motorshaft_torque,
            q.motorshaft_speed,
            q.gear as f64,
        ]);
        v
    }
}

/// The largest errors of a case: the summary relative to max(1, |value|); the body position (m), rotation (vector part of the
/// quaternion between the two), velocity (m/s) and angular velocity (rad/s); the centre of mass (m) and the inertia
/// relative to the mass and the largest entry.
type Errors = [f64; 6];

fn replay(case: usize) -> Errors {
    let rows = rows();
    let rows: Vec<_> = rows.iter().filter(|r| r[1] == case as f64).collect();
    let mut run = start(case);
    let mut worst = [0f64; 6];
    let mut seen = [0; 3];
    let mut before = [0.; 2];
    for n in 0..=STEPS {
        if n > 0 {
            run.ties(before);
            run.step(case, n - 1);
        }
        for r in rows.iter().filter(|r| r[2] == n as f64) {
            seen[r[0] as usize] += 1;
            let mut errors = [0f64; 6];
            match r[0] as usize {
                0 => {
                    let summary = run.summary();
                    assert_eq!(r.len(), 5 + summary.len());
                    before = [r[r.len() - 2], r[r.len() - 1]];
                    for (a, b) in summary.iter().zip(&r[3..]) {
                        errors[0] = errors[0].max((a - b).abs() / b.abs().max(1.));
                    }
                }
                1 => {
                    let b = run.world.body(r[3] as usize).unwrap();
                    assert!((b.mass() - r[4]).abs() <= 1e-12 * r[4], "body {}", r[3]);
                    let v = |i: usize| Vec3::new(r[i], r[i + 1], r[i + 2]);
                    let q = Quat::new(r[8], r[9], r[10], r[11]);
                    errors[1] = (b.position - v(5)).norm();
                    errors[2] = (b.orientation.conjugate() * q).vector().norm();
                    errors[3] = (b.velocity - v(12)).norm();
                    errors[4] = (b.angular_velocity - v(15)).norm();
                }
                _ => {
                    let own = run.car.inertia(&run.world).unwrap();
                    assert!((own.mass - r[3]).abs() <= 1e-12 * r[3]);
                    let com = own.com.position - Vec3::new(r[4], r[5], r[6]);
                    let q = Quat::new(r[7], r[8], r[9], r[10]);
                    let turn = (own.com.rotation.conjugate() * q).vector().norm();
                    let largest = r[11..].iter().fold(0f64, |m, x| m.max(x.abs()));
                    errors[5] = com.norm().max(turn);
                    for (a, b) in own.inertia.iter().flatten().zip(&r[11..]) {
                        errors[5] = errors[5].max((a - b).abs() / largest);
                    }
                }
            }
            for (w, e) in worst.iter_mut().zip(errors) {
                *w = w.max(e);
            }
        }
    }
    assert_eq!(seen[0], STEPS + 1);
    assert_eq!(seen[1], 4 * run.world.bodies().len());
    assert_eq!(seen[2], 3);
    eprintln!("case {case}: {worst:?}");
    worst
}

fn within(case: usize, limits: Errors) {
    let errors = replay(case);
    for (i, (e, limit)) in errors.iter().zip(limits).enumerate() {
        assert!(*e <= limit, "case {case} error {i}: {e:e} above {limit:e}");
    }
}

#[test]
fn m113_on_its_tracks_with_shoe_forces_and_drag() {
    // Largest error 9.5e-9.
    within(0, [5e-8; 6]);
}

#[test]
fn m113_double_pin_with_bds_driveline_and_map_powertrain() {
    // Largest error 1.9e-10.
    within(1, [1.5e-9; 6]);
}

#[test]
fn marder_with_shaft_brakes_and_disconnected_driveline() {
    // Largest error 1.0e-11.
    within(2, [1e-10; 6]);
}

#[test]
fn m113_gyration_with_simple_engine_in_reverse() {
    // Largest error 4.3e-12.
    within(3, [5e-11; 6]);
}

#[test]
fn m113_bds_with_shaft_powertrain_and_locked_differential() {
    // Largest error 7.3e-12.
    within(4, [5e-11; 6]);
}

#[test]
fn m113_bds_with_a_transverse_engine() {
    // Largest error 6.8e-12.
    within(5, [5e-11; 6]);
}

/// ChTrackBrake.h:43: a braking input of 1 is the maximum torque. The compiled BDS driveline adds the steering to it and
/// ChTrackBrakeSimple.cpp:72 does not limit the sum.
#[test]
fn a_simple_brake_stays_within_its_maximum_torque() {
    let mut driver = DriverCommands::default();
    assert!(driver.set_steering(0.6) && driver.set_braking(0.9));
    for (quirks, left) in [(false, 1.), (true, 1.5)] {
        let mut m = model(4);
        m.set_compiled_quirks(quirks);
        let mut run = build(&m, [Vec3::X, Vec3::Y]);
        run.car
            .synchronize(&mut run.world, &mut run.train, &driver)
            .unwrap();
        let [l, r] = run.car.brake_torques(&run.world, &run.train).unwrap();
        // M113_BrakeSimple.cpp: 10,000 N·m.
        assert!((l - left * 10_000.).abs() < 1e-9, "{quirks} {l}");
        assert!((r - 0.9 * 10_000.).abs() < 1e-9, "{quirks} {r}");
    }
}

/// ChTrackDrivelineBDS.cpp:149 disables the differential, whose last reaction GetSprocketTorque keeps returning.
#[test]
fn a_disconnected_driveline_transmits_no_torque() {
    for quirks in [false, true] {
        let mut m = model(4);
        m.set_compiled_quirks(quirks);
        let mut run = build(&m, [Vec3::X, Vec3::Y]);
        for n in 0..5 {
            run.step(4, n);
        }
        let torques = run.car.sprocket_torques(&run.train).unwrap();
        assert!(torques[0].abs() > 1.);
        assert!(!run.car.is_driveline_disconnected());
        run.car.disconnect_driveline(&mut run.train).unwrap();
        assert!(run.car.is_driveline_disconnected());
        run.step(4, 5);
        let after = run.car.sprocket_torques(&run.train).unwrap();
        assert_eq!(after, if quirks { torques } else { [0.; 2] });
    }
}

/// The documented inertia is that of the bodies: the parallel-axis theorem about the centre of mass, in axes that do not
/// depend on the heading of the vehicle.
#[test]
fn the_inertia_properties_do_not_depend_on_the_heading() {
    let at = |yaw: f64, quirks: bool| {
        let mut m = TrackedModel::new("Marder").unwrap();
        m.set_compiled_quirks(quirks);
        m.create_track(false);
        assert!(m.set_init_position(Frame::new(
            Vec3::new(3., 2., 1.),
            Quat::from_axis_angle(Vec3::Z, yaw)
        )));
        let run = build(&m, [Vec3::X, Vec3::Y]);
        let own = run.car.inertia(&run.world).unwrap();
        let mass: f64 = run
            .world
            .bodies()
            .iter()
            .filter(|b| !b.fixed)
            .map(|b| b.mass())
            .sum();
        (own, mass)
    };
    let ((a, mass), (b, _)) = (at(0., false), at(1.1, false));
    assert!((a.mass - mass).abs() < 1e-9 * mass, "{} {mass}", a.mass);
    assert!((a.com.position - b.com.position).norm() < 1e-12);
    assert!(
        (a.com.rotation.conjugate() * b.com.rotation)
            .vector()
            .norm()
            < 1e-12
    );
    for (x, y) in a.inertia.iter().flatten().zip(b.inertia.iter().flatten()) {
        assert!((x - y).abs() < 1e-9 * a.inertia[2][2], "{x} {y}");
    }
    // Positive principal moments that meet the triangle inequality; the compiled ones do not.
    let d = |j: [[f64; 3]; 3]| [j[0][0], j[1][1], j[2][2]];
    assert!(d(a.inertia).iter().all(|x| *x > 0.));
    let (c, _) = at(0., true);
    assert!(d(c.inertia).iter().any(|x| *x < 0.), "{:?}", c.inertia);
}

#[test]
fn refused_calls_change_nothing() {
    let m = model(4);
    let mut run = build(&m, [Vec3::X, Vec3::Y]);
    let (world, train) = (
        run.world.checkpoint().unwrap(),
        save_train(&run.train).unwrap(),
    );
    let driver = driver(0);
    for directions in [
        [Vec3::ZERO, Vec3::Y],
        [Vec3::X, Vec3::new(0., 2., 0.)],
        [Vec3::new(f64::NAN, 0., 0.), Vec3::Y],
    ] {
        for m in [m, model(3)] {
            assert!(TrackedDrive::install_along(
                &m,
                &mut run.world,
                &mut run.train,
                &mut run.links,
                directions
            )
            .is_err());
        }
    }
    // One shoe force for a vehicle without shoes.
    let force = TerrainForce {
        point: Vec3::ZERO,
        force: Vec3::Z,
        moment: Vec3::ZERO,
    };
    let forces = [vec![force], vec![]];
    let car = &mut run.car;
    assert!(car
        .synchronize_with_forces(&mut run.world, &mut run.train, &driver, &forces)
        .is_none());
    // Systems that the vehicle is not in.
    let mut empty = System::new(Vec3::ZERO);
    assert!(car
        .synchronize(&mut empty, &mut Train::default(), &driver)
        .is_none());
    for dt in [0., -1., f64::NAN] {
        assert!(car
            .advance(&mut run.world, &mut run.train, &mut run.links, dt)
            .is_err());
    }
    assert_eq!(car.brake_speed(&run.world, 2), None);
    assert_eq!(run.world.checkpoint().unwrap(), world);
    assert_eq!(save_train(&run.train).unwrap(), train);
    // A simple driveline has no locking clutch.
    let mut simple = build(&model(3), [Vec3::X, Vec3::Y]);
    assert!(!simple.car.lock_differential(&mut simple.train, true));
    // An engine of shafts needs a transmission of shafts.
    let mut mixed = model(3);
    mixed.set_engine_type(EngineKind::Shafts);
    mixed.set_transmission_type(TransmissionKind::AutomaticSimpleMap);
    let before = simple.world.checkpoint().unwrap();
    assert!(TrackedDrive::install(
        &mixed,
        &mut simple.world,
        &mut simple.train,
        &mut simple.links
    )
    .is_err());
    assert_eq!(simple.world.checkpoint().unwrap(), before);
}
