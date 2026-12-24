//! SetInitWheelAngVel on the JSON Sedan: WheeledVehicle::install_spinning with `compiled_quirks` against the compiled
//! vehicle (src/tests/rust/wheeled-wheel-spin.sh, wheeled-wheel-spin.csv), installed at (0, 0, 1) with the wheel
//! angular velocities (10, 12, 8, 9) rad/s and the chassis at rest (case 0) or at 3 m/s (case 1), then stepped in the
//! air for ten steps of 1 ms.
//!
//! The state after the install is the closed-form state of Initialize: positions, rotations, velocities, angular
//! velocities and shaft speeds compare to 1e-12 (absolute, declared before the comparison). The first step starts from
//! that state and is the step in which the driveline at rest takes up the speeds of the rear axle shafts and the
//! suspension at rest the chassis speed; the steps after it continue from the Rust state. Both sides converge
//! ChSolverBB (3000 iterations); the bound of the stepped rows is the measured departure, declared below per case and
//! column group.
use chrono_rs::{
    coupled::Couplings,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::{BbContactSettings, System},
    shaft::checkpoint::Train,
    terrain::Terrain,
    vehicle_core::DriverCommands,
    wheel::TMeasyTire,
    wheeled::{VehicleSpec, WheeledVehicle},
};
use std::collections::BTreeMap;

const OMEGA: [f64; 4] = [10., 12., 8., 9.];
/// Bound of the state after the install.
const START: f64 = 1e-12;
/// Bounds of the stepped rows of each case: positions and rotations, velocities, angular velocities, shaft angles,
/// shaft speeds. Both sides run ChSolverBB to 3000 iterations; measured departures: case 0 at most 1.0e-9, 1.1e-8,
/// 1.2e-6, 6.5e-12, 1.2e-9; case 1 at most 3.5e-9, 8.0e-8, 6.9e-6, 9.5e-11, 1.6e-8. With the default 150 iterations
/// on both sides the first two steps depart by up to 2.2e-3 rad/s (case 0) and 0.41 rad/s (case 1).
const STEPPED: [[f64; 5]; 2] = [
    [2e-9, 3e-8, 3e-6, 2e-11, 3e-9],
    [7e-9, 2e-7, 1.5e-5, 2e-10, 4e-8],
];

fn data(path: &str) -> String {
    let file = format!(
        "{}/../data/vehicle/sedan/{path}.json",
        env!("CARGO_MANIFEST_DIR")
    );
    std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{file}: {e}"))
}

const PARTS: [&str; 6] = [
    "chassis/Sedan_Chassis",
    "suspension/Sedan_DoubleWishbone",
    "steering/Sedan_RackPinion",
    "wheel/Sedan_Wheel",
    "brake/Sedan_BrakeSimple",
    "driveline/Sedan_Driveline2WD",
];

fn spec() -> VehicleSpec {
    let texts: Vec<(String, String)> = PARTS
        .iter()
        .map(|p| (format!("sedan/{p}.json"), data(p)))
        .collect();
    let parts: BTreeMap<&str, &str> = texts
        .iter()
        .map(|(k, v)| (k.as_str(), v.as_str()))
        .collect();
    VehicleSpec::from_json(&data("vehicle/Sedan_Vehicle"), &parts).unwrap()
}

struct Scene {
    world: System,
    train: Train,
    links: Couplings,
    car: WheeledVehicle,
}

/// The vehicle of the generator: NSC with ChSolverBB (3000 iterations), the recovery clamp of 0.6 m/s, TMeasy tires
/// over a flat road of friction 0.9f.
fn scene(speed: f64, omega: [f64; 4], compiled_quirks: bool) -> Scene {
    let mut world = System::new(-9.81 * Vec3::Z);
    world.joint_solver = Solver::ChronoBb;
    assert!(world.set_bb_contact_settings(BbContactSettings {
        max_iterations: 3000,
        ..Default::default()
    }));
    assert!(world.set_max_penetration_recovery_speed(Some(0.6)));
    *world.wheel_terrain_mut() = Terrain::flat(0., f64::from(0.9_f32)).unwrap();
    let mut train = Train::default();
    let mut links = Couplings::default();
    let car = WheeledVehicle::install_spinning(
        &spec(),
        None,
        (&mut world, &mut train, &mut links),
        Frame::new(Vec3::new(0., 0., 1.), Quat::IDENTITY),
        speed,
        omega,
        compiled_quirks,
    )
    .unwrap();
    let tire = TMeasyTire::from_json(&data("tire/Sedan_TMeasyTire")).unwrap();
    for &wheel in &car.car.wheels {
        world.fit_tmeasy(wheel, tire).unwrap();
        assert!(world.set_tire_force_lag(wheel, true));
    }
    Scene {
        world,
        train,
        links,
        car,
    }
}

fn table() -> Vec<Vec<f64>> {
    include_str!("wheeled-wheel-spin.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

/// Per body of the compiled system: its mass and fixed flag; per shaft its inertia.
struct Layout {
    bodies: Vec<(f64, bool)>,
    shafts: Vec<f64>,
}

fn layout(r: &[f64]) -> Layout {
    assert_eq!(r[0], 0.);
    let n = r[1] as usize;
    let bodies = (0..n).map(|i| (r[2 + 2 * i], r[3 + 2 * i] == 1.)).collect();
    let m = r[2 + 2 * n] as usize;
    let shafts = r[3 + 2 * n..3 + 2 * n + m].to_vec();
    assert_eq!(r.len(), 3 + 2 * n + m);
    Layout { bodies, shafts }
}

/// The state of a system in the generator's column order: per body 13 values, then per shaft angle and speed.
fn state(s: &Scene, bodies: &[usize]) -> Vec<f64> {
    let mut v = Vec::new();
    for &i in bodies {
        let b = &s.world.bodies()[i];
        let q = b.orientation;
        v.extend([b.position.x, b.position.y, b.position.z]);
        v.extend([q.w, q.x, q.y, q.z]);
        v.extend([b.velocity.x, b.velocity.y, b.velocity.z]);
        let w = b.angular_velocity;
        v.extend([w.x, w.y, w.z]);
    }
    for shaft in &s.train.shafts {
        v.extend([shaft.angle, shaft.speed]);
    }
    v
}

/// The Rust body of each compiled body, matched by mass and position after the install; the compiled terrain body
/// (fixed, the last one) has no Rust body.
fn match_bodies(s: &Scene, layout: &Layout, start: &[f64]) -> Vec<usize> {
    let mut taken = vec![false; s.world.bodies().len()];
    let mut map = Vec::new();
    for (i, &(mass, fixed)) in layout.bodies.iter().enumerate() {
        if fixed {
            assert_eq!(i + 1, layout.bodies.len());
            continue;
        }
        let p = Vec3::new(start[13 * i], start[13 * i + 1], start[13 * i + 2]);
        let found = (0..taken.len())
            .filter(|&j| !taken[j] && s.world.bodies()[j].mass() == mass)
            .min_by(|&a, &b| {
                let d = |j: usize| (s.world.bodies()[j].position - p).norm();
                d(a).total_cmp(&d(b))
            })
            .unwrap();
        taken[found] = true;
        map.push(found);
    }
    assert!(
        taken.iter().all(|&t| t),
        "a Rust body without a compiled body"
    );
    map
}

/// Compare both cases with the compiled rows; returns the largest stepped error of each case and column group.
fn compare() -> [[f64; 5]; 2] {
    let rows = table();
    let layout = layout(&rows[0]);
    let fixed = 13 * (layout.bodies.len() - 1);
    let group = |column: usize| -> usize {
        if column >= fixed {
            3 + (column - fixed) % 2
        } else {
            match column % 13 {
                0..=6 => 0,
                7..=9 => 1,
                _ => 2,
            }
        }
    };
    let mut worst = [[0f64; 5]; 2];
    for case in 0..2 {
        let case_rows: Vec<&Vec<f64>> = rows[1..].iter().filter(|r| r[1] == case as f64).collect();
        assert_eq!(case_rows.len(), 11);
        let mut s = scene(3. * case as f64, OMEGA, true);
        let shafts: Vec<f64> = s.train.shafts.iter().map(|x| x.inertia).collect();
        assert_eq!(shafts, layout.shafts);
        let bodies = match_bodies(&s, &layout, &case_rows[0][4..]);
        for (k, r) in case_rows.into_iter().enumerate() {
            assert_eq!(r[2], k as f64);
            let mut expected = r[4..4 + fixed].to_vec();
            expected.extend_from_slice(&r[4 + fixed + 13..]);
            let actual = state(&s, &bodies);
            assert_eq!(actual.len(), expected.len());
            for (c, (a, e)) in actual.iter().zip(&expected).enumerate() {
                let error = (a - e).abs();
                let bound = if k == 0 {
                    START
                } else {
                    STEPPED[case][group(c)]
                };
                if k > 0 {
                    worst[case][group(c)] = worst[case][group(c)].max(error);
                }
                assert!(
                    error <= bound,
                    "case {case} step {k} column {c}: {a} against {e} (error {error:e})"
                );
            }
            s.car
                .synchronize(&mut s.world, &mut s.train, &DriverCommands::default())
                .unwrap();
            s.car
                .advance(&mut s.world, &mut s.train, &mut s.links, 1e-3)
                .unwrap();
        }
    }
    worst
}

#[test]
fn the_spinning_install_matches_the_compiled_vehicle() {
    let worst = compare();
    println!("wheeled wheel spin: largest stepped errors {worst:?}");
}

#[test]
fn without_the_quirks_the_vehicle_starts_consistent_with_its_joints() {
    let s = scene(3., OMEGA, false);
    let quirks = scene(3., OMEGA, true);
    let chassis = s.car.car.chassis.body;
    for (i, b) in s.world.bodies().iter().enumerate() {
        // No body rotates with the chassis at the install, so each takes the chassis velocity.
        assert_eq!(b.velocity, Vec3::new(3., 0., 0.), "body {i}");
        let q = &quirks.world.bodies()[i];
        assert_eq!(q.position, b.position);
        assert_eq!(q.angular_velocity, b.angular_velocity);
        let expected = if i == chassis { b.velocity } else { Vec3::ZERO };
        assert_eq!(q.velocity, expected, "body {i}");
    }
    let axles: Vec<usize> = [&s.car.car.front, &s.car.car.rear]
        .into_iter()
        .flat_map(|a| a.shafts())
        .collect();
    let speeds = |t: &Train| -> Vec<f64> { axles.iter().map(|&i| t.shafts[i].speed).collect() };
    assert_eq!(speeds(&s.train), OMEGA.map(|w| -w));
    for (i, (a, b)) in s.train.shafts.iter().zip(&quirks.train.shafts).enumerate() {
        if axles.contains(&i) {
            assert_eq!(a.speed, b.speed);
        } else {
            // The driveline shafts take the speeds that the rear axle shafts impose; the quirks leave them at rest.
            assert!(a.speed != 0., "shaft {i}");
            assert_eq!(b.speed, 0., "shaft {i}");
        }
    }
    // A consistent start keeps the wheel spin through the first step, where the C++ state loses most of it.
    let mut next = [s, quirks];
    for n in &mut next {
        n.car
            .synchronize(&mut n.world, &mut n.train, &DriverCommands::default())
            .unwrap();
        n.car
            .advance(&mut n.world, &mut n.train, &mut n.links, 1e-3)
            .unwrap();
    }
    let [s, quirks] = next;
    for (a, w) in speeds(&s.train).into_iter().zip(OMEGA) {
        assert!((a + w).abs() < 0.05, "{a} against {}", -w);
    }
    assert!(speeds(&quirks.train)[2] > -1.3);
}

#[test]
fn invalid_spin_leaves_the_systems_unchanged() {
    let s = scene(0., OMEGA, true);
    for (omega, quirks) in [
        ([f64::NAN, 0., 0., 0.], true),
        ([0., 0., f64::INFINITY, 0.], false),
    ] {
        let (mut world, mut train, mut links) = (s.world.clone(), s.train.clone(), s.links.clone());
        let installed = WheeledVehicle::install_spinning(
            &spec(),
            None,
            (&mut world, &mut train, &mut links),
            Frame::new(Vec3::new(5., 0., 1.), Quat::IDENTITY),
            0.,
            omega,
            quirks,
        );
        assert!(installed.is_none());
        assert_eq!(world.bodies().len(), s.world.bodies().len());
        assert_eq!(train.shafts.len(), s.train.shafts.len());
        let unchanged = world
            .bodies()
            .iter()
            .zip(s.world.bodies())
            .all(|(a, b)| a.position == b.position && a.velocity == b.velocity);
        assert!(unchanged);
    }
    // Zero spin without the quirks is the plain install.
    let mut a = (
        System::new(-9.81 * Vec3::Z),
        Train::default(),
        Couplings::default(),
    );
    let mut b = (
        System::new(-9.81 * Vec3::Z),
        Train::default(),
        Couplings::default(),
    );
    let frame = Frame::new(Vec3::new(0., 0., 1.), Quat::IDENTITY);
    let x =
        WheeledVehicle::install(&spec(), None, (&mut a.0, &mut a.1, &mut a.2), frame, 2.).unwrap();
    let y = WheeledVehicle::install_spinning(
        &spec(),
        None,
        (&mut b.0, &mut b.1, &mut b.2),
        frame,
        2.,
        [0.; 4],
        false,
    )
    .unwrap();
    assert_eq!(x.car, y.car);
    let shafts = |t: &Train| -> Vec<(f64, f64, f64)> {
        t.shafts
            .iter()
            .map(|x| (x.inertia, x.angle, x.speed))
            .collect()
    };
    assert_eq!(shafts(&a.1), shafts(&b.1));
    let bodies = |w: &System| -> Vec<(Vec3, Vec3, Vec3)> {
        w.bodies()
            .iter()
            .map(|x| (x.position, x.velocity, x.angular_velocity))
            .collect()
    };
    assert_eq!(bodies(&a.0), bodies(&b.0));
}
