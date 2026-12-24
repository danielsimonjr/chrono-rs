//! ChWheeledVehicle::EnableBrakeLocking with ChBrakeSimple on the JSON Sedan: WheeledVehicle::enable_brake_locking_with
//! (compiled quirks) against the compiled vehicle (src/tests/rust/wheeled-brake-lock.sh, wheeled-brake-lock.csv). The
//! Sedan starts at rest in the air with the wheel angular velocities (10, 12, 8, 9) rad/s (install_spinning with the
//! compiled quirks); braking 0.5, then 1 from step 3 (the hubs lock), locking disabled at step 8 (the hubs stay
//! locked, also with braking 0.5 from step 11) and enabled at step 14 (the hubs release), 20 steps of 1 ms.
//!
//! The state after the install compares to 1e-12; the steps continue from the Rust state with ChSolverBB converged
//! (3000 iterations) on both sides, within the measured departure declared below per column group. The brake torques
//! are compared exactly.
use chrono_rs::{
    brake::{brake_speed, brake_state},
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
/// Steps that enable (true) or disable (false) brake locking before their Synchronize.
const LOCKING: [(usize, bool); 3] = [(0, true), (8, false), (14, true)];
/// Bounds of the stepped rows: positions and rotations, velocities, angular velocities, shaft angles, shaft speeds,
/// brake speeds. Both sides run ChSolverBB to 3000 iterations; measured departures: 9.9e-8, 4.5e-7, 9.8e-7, 1.6e-10,
/// 4.7e-8 and in the brake speeds 9.8e-7, apart from the angular velocities after the step in which the hubs lock.
const STEPPED: [f64; 6] = [2e-7, 1e-6, 2e-6, 4e-10, 1e-7, 2e-6];
/// Bound of the angular velocities and the brake speeds after the locking step (row 4), the one step in which the
/// locked hubs take up the spin: measured 2.0e-4, falling to 1.8e-7 in the next row. This is not the solver floor:
/// the compiled rows do not change with 30000 iterations and the Rust rows do not change with 4096. The departure is
/// in the X and Z angular velocities of the two front spindles (1.2e-4 of 1.68e-2 and 2.0e-4 of 1.46e-2 rad/s, about
/// one percent), the rear spindles depart by up to 8e-6. Its cause is not isolated; the lock state and the brake
/// torques match on every row.
const LOCK_STEP: f64 = 4e-4;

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
    include_str!("wheeled-brake-lock.csv")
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

/// The state, the brake torques, the brake speeds and the lock flags before a Synchronize.
type Row = (Vec<f64>, Vec<f64>, Vec<f64>, Vec<bool>);

fn braking(k: usize) -> f64 {
    if (3..11).contains(&k) {
        1.
    } else {
        0.5
    }
}

/// Step the vehicle through the schedule of the generator; returns per step the state, the brake torques, the brake
/// speeds and the lock flags before its Synchronize.
fn run(compiled_quirks: bool, bodies: Option<&[usize]>) -> Vec<Row> {
    let mut s = scene(0., OMEGA, true);
    let identity: Vec<usize> = (0..s.world.bodies().len()).collect();
    let bodies = bodies.unwrap_or(&identity);
    let brakes = s.car.car.brakes;
    let mut out = Vec::new();
    for k in 0..=20 {
        if let Some(&(_, lock)) = LOCKING.iter().find(|(at, _)| *at == k) {
            if compiled_quirks {
                s.car
                    .enable_brake_locking_with(&mut s.world, lock, true)
                    .unwrap();
            } else {
                s.car.enable_brake_locking(&mut s.world, lock).unwrap();
            }
        }
        let states = brakes.map(|id| brake_state(&s.world, id).unwrap());
        out.push((
            state(&s, bodies),
            states.iter().map(|b| b.capacity).collect(),
            brakes
                .iter()
                .map(|&id| brake_speed(&s.world, id).unwrap())
                .collect(),
            states.iter().map(|b| b.locked).collect(),
        ));
        let mut driver = DriverCommands::default();
        assert!(driver.set_braking(braking(k)));
        s.car
            .synchronize(&mut s.world, &mut s.train, &driver)
            .unwrap();
        s.car
            .advance(&mut s.world, &mut s.train, &mut s.links, 1e-3)
            .unwrap();
    }
    out
}

#[test]
fn the_locked_hubs_match_the_compiled_vehicle() {
    let rows = table();
    let layout = layout(&rows[0]);
    let s = scene(0., OMEGA, true);
    let shafts: Vec<f64> = s.train.shafts.iter().map(|x| x.inertia).collect();
    assert_eq!(shafts, layout.shafts);
    let bodies = match_bodies(&s, &layout, &rows[1][12..]);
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
    let mut worst = [0f64; 6];
    let run = run(true, Some(&bodies));
    assert_eq!(rows.len(), 22);
    for (k, (r, (actual, torques, speeds, locked))) in rows[1..].iter().zip(&run).enumerate() {
        assert_eq!(r[1], k as f64);
        assert_eq!(r[3], braking(k));
        let mut expected = r[12..12 + fixed].to_vec();
        expected.extend_from_slice(&r[12 + fixed + 13..]);
        assert_eq!(actual.len(), expected.len());
        for (c, (a, e)) in actual.iter().zip(&expected).enumerate() {
            let error = (a - e).abs();
            let bound = match (k, group(c)) {
                (0, _) => START,
                (4, 2) => LOCK_STEP,
                (_, g) => STEPPED[g],
            };
            if k > 0 {
                worst[group(c)] = worst[group(c)].max(error);
            }
            assert!(
                error <= bound,
                "step {k} column {c}: {a} against {e} (error {error:e})"
            );
        }
        // GetBrakeSpeed reads the relative angular velocity of the last update of ChLinkLockBrake: zero
        // before the first step, when the spindles already spin.
        for i in 0..4 {
            assert_eq!(torques[i], r[4 + 2 * i], "step {k} brake {i} torque");
            let error = (speeds[i] - r[5 + 2 * i]).abs();
            if k == 0 {
                assert_eq!(r[5 + 2 * i], 0.);
                continue;
            }
            worst[5] = worst[5].max(error);
            assert!(
                error <= if k == 4 { LOCK_STEP } else { STEPPED[5] },
                "step {k} brake {i} speed: {} against {}",
                speeds[i],
                r[5 + 2 * i]
            );
        }
        // Locked from the braking of step 3 until locking is enabled again at step 14.
        assert_eq!(locked, &vec![(4..14).contains(&k); 4], "step {k}");
    }
    println!("wheeled brake lock: largest stepped errors {worst:?}");
}

#[test]
fn without_the_quirks_disabling_the_locking_releases_the_hubs() {
    for (k, (_, _, _, locked)) in run(false, None).iter().enumerate() {
        assert_eq!(locked, &vec![(4..8).contains(&k); 4], "step {k}");
    }
}
