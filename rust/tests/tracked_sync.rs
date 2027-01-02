//! [TrackedDrive] against the wrappers m113::M113 and marder::Marder stepped by ChTrackedVehicle::Synchronize and
//! Advance (src/tests/rust/tracked-sync.sh): 60 steps of 0.5 ms in a row from Initialize, without contacts, with the
//! direct solver on both sides.
use chrono_rs::{
    brake::set_brake_tie,
    coupled::Couplings,
    driveline::track::{
        BushingData, DoublePinTopology, PinLink, RateLaw, Shock, SuspensionForce, TrackAssembly,
        TrackedVehicleDescription,
    },
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    powertrain::DriveMode,
    shaft::checkpoint::{save_train, Train},
    vehicle_core::DriverCommands,
    vehicle_cosim::TerrainForce,
    vehicle_models::{
        tracked::arm_bushing_data,
        tracked_model::{DrivelineTypeTv, TrackShoeType, TrackedModel},
        tracked_sync::{InstalledTrackBrake, InstalledTrackLine, TrackedDrive},
        wrapper::{EngineKind, TransmissionKind},
    },
};

const DT: f64 = 5e-4;
const STEPS: usize = 60;

fn steps(case: usize) -> usize {
    if case < 7 {
        STEPS
    } else {
        20
    }
}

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
    m.create_track(matches!(case, 0 | 1 | 7..));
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
        6 => assert!(m.set_suspension_bushings(true)),
        7.. => {
            assert!(m.set_track_stiffness(true) && m.set_track_bushings(case == 9));
            if case > 7 {
                assert!(m.set_track_shoe_type(TrackShoeType::DoublePin));
            }
            assert!(m.set_double_pin_track_shoe_type(if case == 9 {
                DoublePinTopology::TwoConnectors
            } else {
                DoublePinTopology::OneConnector
            }));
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
            (7.., 3) => assert!(car.enable_track_bending_stiffness(world, 0, false)),
            (7.., 10) => {
                assert!(
                    [0, 1].map(|s| car.enable_track_bending_stiffness(world, s, true)) == [true; 2]
                )
            }
            _ => {}
        }
        if (case == 0 && !(25..35).contains(&n)) || case >= 7 {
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
/// relative to the mass and the largest entry; the suspension forces relative to max(1, |value|).
type Errors = [f64; 7];

fn replay(case: usize) -> Errors {
    let rows = rows();
    let rows: Vec<_> = rows
        .iter()
        .filter(|r| r[0] < 4. && r[1] == case as f64)
        .collect();
    let mut run = start(case);
    let mut worst = [0f64; 7];
    let mut seen = [0; 4];
    let mut before = [0.; 2];
    for n in 0..=steps(case) {
        if n > 0 {
            run.ties(before);
            run.step(case, n - 1);
        }
        for r in rows.iter().filter(|r| r[2] == n as f64) {
            seen[r[0] as usize] += 1;
            let mut errors = [0f64; 7];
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
                3 => {
                    let forces = run.car.suspension_forces(&run.world).unwrap();
                    let own = numbers(&forces[r[3] as usize][r[4] as usize]);
                    errors[6] = relative(&own, &r[5..]);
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
    let records = steps(case) / 20;
    let all = if case < 7 { records + 1 } else { records };
    assert_eq!(seen[0], steps(case) + 1);
    assert_eq!(seen[1], all * run.world.bodies().len());
    assert_eq!(seen[2], records);
    let arms = run.car.installed.tracks.iter().map(|t| t.arms.len());
    assert_eq!(seen[3], records * arms.sum::<usize>());
    eprintln!("case {case}: {worst:?}");
    worst
}

fn numbers(f: &SuspensionForce) -> [f64; 6] {
    [
        f.spring_torque,
        f.spring_displacement,
        f.spring_velocity,
        f.shock,
        f.shock_displacement,
        f.shock_velocity,
    ]
}

fn relative(own: &[f64], expected: &[f64]) -> f64 {
    assert_eq!(own.len(), expected.len());
    let errors = own.iter().zip(expected);
    errors.fold(0., |m, (a, b)| m.max((a - b).abs() / b.abs().max(1.)))
}

fn within(case: usize, limits: Errors) {
    let errors = replay(case);
    for (i, (e, limit)) in errors.iter().zip(limits).enumerate() {
        assert!(*e <= limit, "case {case} error {i}: {e:e} above {limit:e}");
    }
}

#[test]
fn m113_on_its_tracks_with_shoe_forces_and_drag() {
    // The compiled vehicle moved by 1e-15 m along x differs by 1.6e-14 m, 1.2e-11 m/s and 4.1e-11 rad/s.
    within(0, [1e-9; 7]);
}

#[test]
fn m113_double_pin_with_bds_driveline_and_map_powertrain() {
    // Largest error 1.9e-10.
    within(1, [1.5e-9; 7]);
}

#[test]
fn marder_with_shaft_brakes_and_disconnected_driveline() {
    // Largest error 1.0e-11.
    within(2, [1e-10; 7]);
}

#[test]
fn m113_gyration_with_simple_engine_in_reverse() {
    // Largest error 4.3e-12.
    within(3, [5e-11; 7]);
}

#[test]
fn m113_bds_with_shaft_powertrain_and_locked_differential() {
    // Largest error 7.3e-12.
    within(4, [5e-11; 7]);
}

#[test]
fn m113_bds_with_a_transverse_engine() {
    // Largest error 6.8e-12.
    within(5, [5e-11; 7]);
}

#[test]
fn m113_with_bushings_at_the_suspension_arms() {
    // The compiled bushings take their Jacobians from forward differences of 1e-8 (ChLoad.cpp:449), which magnify rounding: the
    // compiled vehicle moved by 0.37 m along x and 0.53 m along z gives velocities that differ by 2.0e-7 m/s and
    // 6.0e-7 rad/s. Largest error 8.3e-7, in the angular velocity.
    within(6, [4e-6, 1e-8, 2e-8, 2e-6, 4e-6, 2e-10, 4e-6]);
}

#[test]
fn m113_single_pin_with_switched_track_bending_stiffness() {
    // Largest error 3.5e-11.
    within(7, [3e-10; 7]);
}

#[test]
fn m113_double_pin_with_one_connector_and_switched_bending_stiffness() {
    // Largest error 9.9e-11.
    within(8, [5e-10; 7]);
}

#[test]
fn m113_double_pin_with_two_connectors_and_switched_bending_stiffness() {
    // Track bushings, as in m113_with_bushings_at_the_suspension_arms: the moved compiled vehicle differs by 3.8e-7 m/s and
    // 2.5e-6 rad/s. Largest error 1.8e-6, in the angular velocity.
    within(9, [1e-10, 1e-9, 5e-9, 2e-6, 1e-5, 4e-14, 1e-11]);
}

fn data(file: &str) -> Option<String> {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../data/vehicle/");
    std::fs::read_to_string(format!("{root}{file}")).ok()
}

/// ReportSuspensionForce of the JSON suspension, whose spring and damper are two elements: the compiled angle and rate are
/// the sum of the two, twice those that ChTrackSuspension.h:51 documents.
#[test]
fn a_suspension_reports_the_angle_of_its_spring() {
    let text = data("M113/vehicle/M113_Vehicle_SinglePin.json").unwrap();
    let parts = TrackedVehicleDescription::from_json(&text)
        .unwrap()
        .load(data)
        .unwrap();
    let mut world = System::new(Vec3::ZERO);
    let mut chassis = Body::new(1., Vec3::ZERO).unwrap();
    chassis.fixed = true;
    let chassis = world.add_body(chassis);
    // The chassis body of the table is at the centre of mass; the forces depend on relative positions only.
    let tracks = [0, 1].map(|side| {
        let y = [1., -1.][side];
        TrackAssembly::install(
            &mut world,
            &parts.tracks[side],
            chassis,
            y * Vec3::Y,
            false,
            side,
        )
        .unwrap()
    });
    let rows = rows();
    let mut worst = 0f64;
    for r in rows.iter().filter(|r| r[0] == 4.) {
        let (side, i) = (r[3] as usize, r[4] as usize);
        let arm = world.body_mut(tracks[side].arms[i]).unwrap();
        arm.orientation = Quat::from_axis_angle(Vec3::Y, r[5]) * arm.orientation;
        arm.angular_velocity = r[6] * Vec3::Y;
        let own = tracks[side].suspension_force(&world, i, true).unwrap();
        worst = worst.max(relative(&numbers(&own), &r[7..]));
        let own = tracks[side].suspension_force(&world, i, false).unwrap();
        let mut documented = r[7..].to_vec();
        documented[1] /= 2.;
        documented[2] /= 2.;
        worst = worst.max(relative(&numbers(&own), &documented));
        assert!((own.spring_displacement - r[5]).abs() < 1e-12);
        assert!((own.spring_velocity - r[6]).abs() < 1e-12);
    }
    eprintln!("suspension forces: {worst:e}");
    assert!(worst < 1e-12, "{worst:e}");
    assert_eq!(rows.iter().filter(|r| r[0] == 4.).count(), 10);
    assert_eq!(tracks[0].suspension_force(&world, 5, false), None);
    assert_eq!(
        tracks[0].suspension_force(&System::new(Vec3::ZERO), 0, false),
        None
    );
}

/// ChTrackAssemblySegmented.h:42: `true` activates the bending springs. The compiled shoes do the opposite.
#[test]
fn bending_stiffness_is_on_when_it_is_enabled() {
    for quirks in [false, true] {
        let mut m = model(7);
        m.set_compiled_quirks(quirks);
        let run = build(&m, [Vec3::X, Vec3::Y]);
        let (car, mut world) = (&run.car, run.world.clone());
        let [left, right] = &car.installed.tracks;
        assert_eq!(left.bending.len(), left.shoes.len());
        let first = left.bending[0];
        let arm = world.torsion(first).unwrap().bodies()[1];
        world.body_mut(arm).unwrap().orientation =
            Quat::from_axis_angle(Vec3::Y, 0.1) * world.body(arm).unwrap().orientation;
        let torque = |w: &System| w.torsion(first).unwrap().state(w.bodies()).unwrap()[0];
        let on = torque(&world);
        assert!(on.abs() > 1.);
        assert!(car.enable_track_bending_stiffness(&mut world, 0, false));
        assert_eq!(torque(&world) != 0., quirks);
        assert!(car.enable_track_bending_stiffness(&mut world, 1, quirks));
        let far = world
            .torsion(right.bending[0])
            .unwrap()
            .state(world.bodies());
        assert!(far.unwrap()[0].is_finite());
        assert!(car.enable_track_bending_stiffness(&mut world, 0, true));
        assert_eq!(torque(&world), if quirks { 0. } else { on });
        assert!(!car.enable_track_bending_stiffness(&mut world, 2, true));
        assert!(!car.enable_track_bending_stiffness(&mut System::new(Vec3::ZERO), 0, true));
    }
    // A track without bending springs has nothing to switch.
    let mut run = start(0);
    let count = run.world.torsion_count();
    assert!(run
        .car
        .enable_track_bending_stiffness(&mut run.world, 0, false));
    assert!(run.car.installed.tracks[0].bending.is_empty());
    assert_eq!(run.world.torsion_count(), count);
}

/// The bushings of the arms on the chassis: those of a rotational suspension as those of a translational one, no joint in
/// their place, and a weld where the arm is locked.
#[test]
fn an_arm_turns_on_its_bushing() {
    let mut m = TrackedModel::new("Marder").unwrap();
    m.create_track(false);
    let mut parts = m.vehicle_parts().unwrap().tracks[0].clone();
    let data = arm_bushing_data("M113_Suspension_Left", true)
        .unwrap()
        .unwrap();
    for s in &mut parts.suspensions {
        s.suspension.shock = Shock::Rotational(RateLaw::Linear(500.));
        s.suspension.spring_damper = None;
        s.suspension.arm_bushing = Some(data);
    }
    parts.description.suspensions[1].lock_arm = true;
    let mut world = System::new(Vec3::ZERO);
    let chassis = world.add_body(Body::new(1e4, Vec3::ZERO).unwrap());
    let joints = world.joints.len();
    let track = TrackAssembly::install(&mut world, &parts, chassis, Vec3::ZERO, false, 0).unwrap();
    let n = parts.suspensions.len();
    // The gear, the idler carrier and wheel, the rollers, the road wheels and the welded arm.
    assert_eq!(world.joints.len() - joints, 3 + parts.rollers.len() + n + 1);
    for (i, link) in track.arm_joints.iter().enumerate() {
        match *link {
            PinLink::Joint(_) => assert_eq!(i, 1),
            PinLink::Bushing(id) => {
                let b = world.bushing(id).unwrap();
                assert_eq!((b.a, b.b), (chassis, track.arms[i]));
                // ChJoint::CreateBushing: K_lin and K_rot, free about the axis z.
                let k: Vec<_> = (0..6).map(|j| b.stiffness[j][j]).collect();
                assert_eq!(k, [3.5e7, 3.5e7, 3.5e7, 300., 300., 0.]);
                let axis = b.local_a.rotation.rotate(Vec3::Z);
                assert!((axis - Vec3::Y).norm() < 1e-12, "{axis:?}");
            }
        }
    }
    let mut bad = parts.clone();
    bad.suspensions[0].suspension.arm_bushing = Some(BushingData {
        linear: [-1., 0.],
        ..data
    });
    let mut world = System::new(Vec3::ZERO);
    let chassis = world.add_body(Body::new(1e4, Vec3::ZERO).unwrap());
    assert!(TrackAssembly::install(&mut world, &bad, chassis, Vec3::ZERO, false, 0).is_none());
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

/// Before #989, GetSprocketTorque of a disconnected ChTrackDrivelineBDS kept returning the last reaction of the
/// differential. The C++ now returns zero; compiled_quirks keeps the old torques.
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

/// ChTrackDrivelineBDS::Disconnect removes the load of the driveshaft at once and Synchronize applies none after it.
#[test]
fn a_disconnected_driveshaft_takes_no_torque() {
    let mut m = model(4);
    m.set_compiled_quirks(false);
    let mut run = build(&m, [Vec3::X, Vec3::Y]);
    for n in 0..5 {
        run.step(4, n);
    }
    let InstalledTrackLine::Bds(line) = &run.car.line else {
        panic!("BDS driveline");
    };
    let drive = line.drive;
    assert!(run.car.powertrain_torque(&run.train).unwrap().abs() > 1.);
    assert!(run.train.shafts[drive].torque.abs() > 1.);
    run.car.disconnect_driveline(&mut run.train).unwrap();
    assert_eq!(run.train.shafts[drive].torque, 0.);
    for n in 5..10 {
        run.step(4, n);
        assert!(run.car.powertrain_torque(&run.train).unwrap().abs() > 1.);
        assert_eq!(run.train.shafts[drive].torque, 0.);
    }
}

/// ChTrackDrivelineBDS::Disconnect disables the locking clutch. A later LockDifferential sets the modulation of the
/// disabled clutch, so the axles stay apart. compiled_quirks keeps the clutch engaged.
#[test]
fn a_disconnected_driveline_does_not_lock() {
    for quirks in [false, true] {
        // The axle speeds some steps after a disconnect that leaves them apart.
        let speeds = |before: bool, after: bool| {
            let mut m = model(4);
            m.set_compiled_quirks(quirks);
            let mut run = build(&m, [Vec3::X, Vec3::Y]);
            assert!(run.car.lock_differential(&mut run.train, before));
            for n in 0..5 {
                run.step(0xff, n);
            }
            run.car.disconnect_driveline(&mut run.train).unwrap();
            assert!(run.car.lock_differential(&mut run.train, after));
            let [left, right] = run.car.axles;
            run.train.shafts[left].speed = 10.;
            run.train.shafts[right].speed = 0.;
            for n in 5..15 {
                run.car
                    .synchronize(&mut run.world, &mut run.train, &driver(n))
                    .unwrap();
                run.car
                    .advance(&mut run.world, &mut run.train, &mut run.links, DT)
                    .unwrap();
            }
            run.car.axles.map(|a| run.train.shafts[a].speed)
        };
        let gap = |[l, r]: [f64; 2]| (l - r).abs();
        let (open, asked) = (speeds(false, false), speeds(false, true));
        let (engaged, released) = (speeds(true, true), speeds(true, false));
        if quirks {
            assert!(gap(asked) < gap(open) - 1e-3, "{asked:?} {open:?}");
            assert_ne!(engaged, released);
        } else {
            assert_eq!(asked, open);
            assert_eq!(engaged, released);
        }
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
        for m in [m.clone(), model(3)] {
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
    // Invalid shaft directions are rejected before adding the mixed assembly.
    let mut mixed = model(3);
    mixed.set_engine_type(EngineKind::Shafts);
    mixed.set_transmission_type(TransmissionKind::AutomaticSimpleMap);
    let before = simple.world.checkpoint().unwrap();
    assert!(TrackedDrive::install_along(
        &mixed,
        &mut simple.world,
        &mut simple.train,
        &mut simple.links,
        [Vec3::ZERO, Vec3::Y]
    )
    .is_err());
    assert_eq!(simple.world.checkpoint().unwrap(), before);
}

#[test]
fn mixed_powertrains_select_gears_and_report_their_component_outputs() {
    for (engine, transmission) in [
        (EngineKind::Shafts, TransmissionKind::AutomaticSimpleMap),
        (EngineKind::SimpleMap, TransmissionKind::AutomaticShafts),
    ] {
        let mut m = model(3);
        m.set_engine_type(engine);
        m.set_transmission_type(transmission);
        let mut run = build(&m, [Vec3::X, Vec3::Y]);
        for (i, (mode, gear)) in [
            (DriveMode::Forward, 1),
            (DriveMode::Neutral, 0),
            (DriveMode::Reverse, -1),
        ]
        .into_iter()
        .enumerate()
        {
            run.car.set_drive_mode(&mut run.train, mode).unwrap();
            run.step(3, i);
            let q = run.car.powertrain_queries(&run.train, &run.links).unwrap();
            assert_eq!(q.gear, gear);
            assert_eq!(
                q.driveshaft_torque,
                run.car.powertrain_torque(&run.train).unwrap()
            );
            assert!(q.motor_speed.is_finite() && q.motorshaft_torque.is_finite());
            if engine == EngineKind::Shafts {
                assert_eq!(q.transmission_reaction_torque, 0.);
                assert_eq!(q.converter, Default::default());
            } else {
                assert_eq!(q.engine_reaction_torque, 0.);
                assert!(q.converter.output_speed.is_finite());
            }
        }
    }
}
