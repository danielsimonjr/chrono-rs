//! Suspension assemblies replayed against the chrono_vehicle classes that axle-assembly.sh loads with ReadSuspensionJSON.
//! Each case mounts one data file on a fixed, tilted chassis and compares the assembled bodies, joints and spring-dampers,
//! then four load phases at the wheel centers. Row layout: see src/tests/rust/axle-assembly.sh.
use chrono_rs::{
    coupled::Couplings,
    joints::{Joint, Rotation, Solver},
    math::{Quat, Vec3},
    physics::{Body, System},
    shaft::checkpoint::Train,
    wheeled::{Axle, SuspensionSpec},
};

// Tolerances, declared before the comparison. Assembly values are closed form from the same hardpoints.
const ASSEMBLY: f64 = 1e-9;
// The load phases integrate 160 steps of 1 ms. Chrono uses a direct solver on the linearized implicit Euler system and Rust
// projects the velocity constraints with Barzilai-Borwein, so the bounds follow the largest differences measured over the
// data files (3e-7 m, 1e-4 m/s and 1.5e-2 N, all for the bushed leaf spring axle) and are not closed-form limits.
const POSITION: f64 = 1e-6;
const VELOCITY: f64 = 1e-3;
const FORCE: f64 = 0.1;
const DT: f64 = 1e-3;
const LOADS: [f64; 4] = [0., 2000., -1000., 3500.];

fn data(path: &str) -> String {
    let file = format!("{}/../data/vehicle/{path}", env!("CARGO_MANIFEST_DIR"));
    std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{file}: {e}"))
}

fn pose() -> (Vec3, Quat) {
    (
        Vec3::new(0.7, -0.4, 0.3),
        Quat::from_axis_angle(Vec3::Z, 0.4)
            * Quat::from_axis_angle(Vec3::Y, -0.05)
            * Quat::from_axis_angle(Vec3::X, 0.05),
    )
}

fn rotation_error(a: Quat, b: Quat) -> f64 {
    2. * (a * b.conjugate()).vector().norm()
}

fn world_point(body: &Body, local: Vec3) -> Vec3 {
    body.position + body.orientation.rotate(local)
}

/// Joint code, anchor, optional axis, second anchor and length of a distance rod.
type Summary = (u8, Vec3, Option<Vec3>, Option<(Vec3, f64)>);

fn joints(world: &System) -> Vec<Summary> {
    let bodies = world.bodies();
    let mut out = Vec::new();
    for joint in &world.joints {
        let entry = match *joint {
            Joint::Anchored {
                a,
                local_a,
                rotation,
                ..
            } => {
                let body = &bodies[a];
                let dir = |v: Vec3| body.orientation.rotate(v);
                let (code, axis) = match rotation {
                    Rotation::Free => (1, None),
                    Rotation::Hinge { axis_a, .. } => (0, Some(dir(axis_a))),
                    Rotation::LockRevolute { marker_a, .. } => {
                        (0, Some(dir(marker_a.rotate(Vec3::Z))))
                    }
                    Rotation::Universal { .. } => (2, None),
                    Rotation::Locked(_) => (7, None),
                };
                (code, world_point(body, local_a), axis, None)
            }
            Joint::Distance { a, b, length, .. } => (
                3,
                bodies[a].position,
                None,
                Some((bodies[b].position, length)),
            ),
            Joint::DistanceAt {
                a,
                b,
                local_a,
                local_b,
                length,
                ..
            } => (
                3,
                world_point(&bodies[a], local_a),
                None,
                Some((world_point(&bodies[b], local_b), length)),
            ),
            Joint::Prismatic {
                a, local_a, axis_a, ..
            }
            | Joint::LimitedPrismatic {
                a, local_a, axis_a, ..
            } => (
                5,
                world_point(&bodies[a], local_a),
                Some(bodies[a].orientation.rotate(axis_a)),
                None,
            ),
            Joint::Slide {
                a,
                local_a,
                axis_a,
                axis_b,
                plane,
                ..
            } => (
                match (plane, axis_b.is_some()) {
                    (true, true) => 6,
                    (false, true) => 4,
                    (true, false) => 10,
                    (false, false) => 11,
                },
                world_point(&bodies[a], local_a),
                Some(bodies[a].orientation.rotate(axis_a)),
                None,
            ),
            Joint::RevolutePrismatic {
                a,
                local_a,
                hinge_a,
                ..
            } => (
                8,
                world_point(&bodies[a], local_a),
                Some(bodies[a].orientation.rotate(hinge_a)),
                None,
            ),
            Joint::RevoluteSpherical { a, local_a, .. } => {
                (12, world_point(&bodies[a], local_a), None, None)
            }
            _ => continue,
        };
        out.push(entry);
    }
    out
}

fn rows(csv: &str) -> Vec<Vec<f64>> {
    csv.lines()
        .map(|line| line.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

/// Largest error per compared quantity. AXLE_REPLAY_REPORT=1 records instead of asserting.
struct Worst {
    entries: Vec<(&'static str, f64, f64, String)>,
    context: String,
    strict: bool,
}

impl Default for Worst {
    fn default() -> Self {
        Self {
            entries: Vec::new(),
            context: String::new(),
            strict: std::env::var_os("AXLE_REPLAY_REPORT").is_none(),
        }
    }
}

impl Worst {
    fn check(&mut self, name: &'static str, error: f64, tolerance: f64) {
        assert!(
            !self.strict || error <= tolerance,
            "{}: {name}: error {error:e} above {tolerance:e}",
            self.context
        );
        if !self.strict && matches!(name, "spindle position" | "spring force") {
            eprintln!("    {} {name} {error:e}", self.context);
        }
        let context = &self.context;
        match self.entries.iter_mut().find(|e| e.0 == name) {
            Some(e) if error > e.1 => (e.1, e.3) = (error, context.clone()),
            Some(_) => {}
            None => self.entries.push((name, error, tolerance, context.clone())),
        }
    }
}

struct Stand {
    world: System,
    train: Train,
    links: Couplings,
    axle: Axle,
}

fn stand(file: &str, spin: [f64; 2]) -> Option<Stand> {
    let spec = SuspensionSpec::from_json(&data(file)).unwrap_or_else(|| panic!("{file}: not read"));
    let (position, orientation) = pose();
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    world.joint_solver = Solver::BarzilaiBorwein;
    let mut chassis = Body::new(2000., position).unwrap();
    chassis.orientation = orientation;
    chassis.fixed = true;
    let chassis = world.add_body(chassis);
    let mut train = Train::default();
    let mut links = Couplings::default();
    let axle = spec.install(
        &mut world,
        &mut train,
        &mut links,
        chassis,
        Vec3::new(1.3, 0., 0.05),
        spin,
        None,
    )?;
    Some(Stand {
        world,
        train,
        links,
        axle,
    })
}

/// Left and right spindle values, in the layout of a sample row after the load.
fn sample(stand: &Stand) -> Vec<f64> {
    let (position, orientation) = pose();
    let mut values = Vec::new();
    let (mut lateral, mut toe, mut camber) = ([0.; 2], [0.; 2], [0.; 2]);
    for (side, id) in stand.axle.spindles().into_iter().enumerate() {
        let b = stand.world.body(id).unwrap();
        values.extend([b.position.x, b.position.y, b.position.z]);
        values.extend([
            b.orientation.w,
            b.orientation.x,
            b.orientation.y,
            b.orientation.z,
        ]);
        values.extend([b.velocity.x, b.velocity.y, b.velocity.z]);
        let w = b.angular_velocity;
        values.extend([w.x, w.y, w.z]);
        let axis = orientation
            .conjugate()
            .rotate(b.orientation.rotate(Vec3::Y));
        toe[side] = (-axis.x).atan2(axis.y);
        camber[side] = axis.z.asin();
        lateral[side] = orientation.conjugate().rotate(b.position - position).y;
    }
    values.extend([
        lateral[0] - lateral[1],
        toe[0],
        camber[0],
        toe[1],
        camber[1],
    ]);
    values
}

fn springs(world: &System) -> Vec<[f64; 3]> {
    let mut list: Vec<[f64; 3]> = (0..world.spring_count())
        .map(|i| {
            let s = world.spring_state(i).unwrap();
            [s.length, s.velocity, s.force]
        })
        .collect();
    sort_springs(&mut list);
    list
}

// Spring and damper elements are matched by length, then force, in both tables.
fn sort_springs(list: &mut [[f64; 3]]) {
    list.sort_by(|a, b| {
        ((a[0] * 1e5).round(), a[2])
            .partial_cmp(&((b[0] * 1e5).round(), b[2]))
            .unwrap()
    });
}

fn compare_assembly(
    rows: &[Vec<f64>],
    stand: &Stand,
    worst: &mut Worst,
    file: &str,
    rotation: f64,
) {
    let summary = rows.iter().find(|r| r[1] == 0.).unwrap();
    let world = &stand.world;
    // The fixed chassis is body 0.
    assert_eq!(
        summary[2] as usize,
        world.bodies().len() - 1,
        "{file}: bodies"
    );
    assert_eq!(summary[4] as usize, world.spring_count(), "{file}: TSDA");
    assert_eq!(summary[5] as usize, world.torsion_count(), "{file}: RSDA");
    let mass: f64 = world.bodies()[1..].iter().map(Body::mass).sum();
    worst.check("mass", (mass - summary[6]).abs() / mass, 1e-12);
    for (side, id) in stand.axle.shafts().into_iter().enumerate() {
        let inertia = stand.train.shafts[id].inertia;
        worst.check("axle inertia", (inertia - summary[8 + side]).abs(), 1e-14);
    }

    // Bodies match by mass and nearest center of mass.
    let mut free: Vec<usize> = (1..world.bodies().len()).collect();
    for row in rows.iter().filter(|r| r[1] == 1.) {
        let p = Vec3::new(row[3], row[4], row[5]);
        let q = Quat::new(row[6], row[7], row[8], row[9]).normalized();
        let (slot, distance) = free
            .iter()
            .enumerate()
            .filter(|(_, &i)| (world.bodies()[i].mass() - row[2]).abs() <= 1e-12 * row[2])
            .map(|(k, &i)| (k, (world.bodies()[i].position - p).norm()))
            .min_by(|a, b| a.1.partial_cmp(&b.1).unwrap())
            .unwrap_or_else(|| panic!("{file}: no body of mass {}", row[2]));
        let body = &world.bodies()[free.swap_remove(slot)];
        worst.check("body position", distance, ASSEMBLY);
        worst.check(
            "body rotation",
            rotation_error(body.orientation, q),
            rotation,
        );
        if row[13..16].iter().all(|v| v.abs() < 1e-12) {
            let local = [body.inertia.x, body.inertia.y, body.inertia.z];
            for (a, b) in local.into_iter().zip(&row[10..13]) {
                worst.check("body inertia", (a - b).abs() / b.abs(), 1e-9);
            }
        }
    }

    // Spring-dampers match by unordered end points and rest length. Linear coefficients are compared when Chrono has them.
    let mut free: Vec<usize> = (0..world.spring_count()).collect();
    for row in rows.iter().filter(|r| r[1] == 3.) {
        let ends = [
            Vec3::new(row[2], row[3], row[4]),
            Vec3::new(row[5], row[6], row[7]),
        ];
        let (slot, distance) = free
            .iter()
            .enumerate()
            .map(|(k, &i)| {
                let s = world.spring(i).unwrap();
                let a = world_point(&world.bodies()[s.a], s.local_a);
                let b = world_point(&world.bodies()[s.b], s.local_b);
                let straight = (a - ends[0]).norm().max((b - ends[1]).norm());
                let swapped = (a - ends[1]).norm().max((b - ends[0]).norm());
                (k, straight.min(swapped) + (s.rest_length - row[8]).abs())
            })
            .min_by(|a, b| a.1.partial_cmp(&b.1).unwrap())
            .unwrap_or_else(|| panic!("{file}: no spring"));
        let spring = world.spring(free.swap_remove(slot)).unwrap();
        worst.check("spring anchors and rest length", distance, ASSEMBLY);
        if row[9] != 0. || row[10] != 0. {
            worst.check(
                "spring coefficient",
                (spring.stiffness - row[9]).abs(),
                1e-9,
            );
            worst.check(
                "damping coefficient",
                (spring.damping - row[10]).abs(),
                1e-9,
            );
        }
    }

    // Joints match by code and nearest anchor.
    let mut ours = joints(world);
    let theirs: Vec<&Vec<f64>> = rows.iter().filter(|r| r[1] == 2.).collect();
    for code in [0u8, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12] {
        let a = ours.iter().filter(|j| j.0 == code).count();
        let b = theirs.iter().filter(|r| r[2] as u8 == code).count();
        assert_eq!(a, b, "{file}: joints of code {code}");
    }
    for row in theirs {
        let code = row[2] as u8;
        let p = Vec3::new(row[3], row[4], row[5]);
        let (k, distance) = ours
            .iter()
            .enumerate()
            .filter(|(_, j)| j.0 == code)
            .map(|(k, j)| {
                let mut d = (j.1 - p).norm();
                if code == 3 {
                    let end = Vec3::new(row[9], row[10], row[11]);
                    let (q, _) = j.3.unwrap();
                    // A rod is unordered.
                    d = d
                        .max((q - end).norm())
                        .min((j.1 - end).norm().max((q - p).norm()));
                }
                // Hinges at one point are told apart by their axes.
                if let (Some(axis), 0) = (j.2, code) {
                    let z = Vec3::new(row[6], row[7], row[8]);
                    d += 1. - axis.normalized().dot(z).abs();
                }
                (k, d)
            })
            .min_by(|a, b| a.1.partial_cmp(&b.1).unwrap())
            .unwrap();
        let joint = ours.swap_remove(k);
        worst.check("joint anchor", distance, ASSEMBLY);
        if code == 3 {
            worst.check("rod length", (joint.3.unwrap().1 - row[12]).abs(), ASSEMBLY);
        } else if let (Some(axis), true) = (joint.2, code == 0) {
            let z = Vec3::new(row[6], row[7], row[8]);
            worst.check("hinge axis", 1. - axis.normalized().dot(z).abs(), 1e-12);
        }
    }
}

fn compare_samples(rows: &[Vec<f64>], stand: &mut Stand, worst: &mut Worst, file: &str) {
    let mut samples = rows.iter().filter(|r| r[1] == 5.);
    let check = |stand: &Stand, row: &Vec<f64>, worst: &mut Worst, tolerance: f64| {
        let ours = sample(stand);
        // 5 header values, then two spindles of 13 values, then five angles.
        for side in 0..2 {
            let (a, b) = (
                &ours[13 * side..13 * side + 13],
                &row[5 + 13 * side..18 + 13 * side],
            );
            let p = Vec3::new(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
            worst.check("spindle position", p.norm(), tolerance);
            let q = |v: &[f64]| Quat::new(v[3], v[4], v[5], v[6]);
            worst.check("spindle rotation", rotation_error(q(a), q(b)), tolerance);
            for k in 7..13 {
                worst.check(
                    "spindle velocity",
                    (a[k] - b[k]).abs(),
                    VELOCITY.max(tolerance),
                );
            }
        }
        for k in 0..5 {
            worst.check(
                "track, toe, camber",
                (ours[26 + k] - row[31 + k]).abs(),
                tolerance,
            );
        }
        let count = row[36] as usize;
        let mut expected: Vec<[f64; 3]> = (0..count)
            .map(|i| [row[37 + 3 * i], row[38 + 3 * i], row[39 + 3 * i]])
            .collect();
        sort_springs(&mut expected);
        let actual = springs(&stand.world);
        assert_eq!(actual.len(), count, "{file}: spring count");
        for (a, b) in actual.iter().zip(&expected) {
            worst.check("spring length", (a[0] - b[0]).abs(), tolerance);
            worst.check(
                "spring velocity",
                (a[1] - b[1]).abs(),
                VELOCITY.max(tolerance),
            );
            worst.check("spring force", (a[2] - b[2]).abs(), FORCE);
        }
    };
    let first = samples.next().unwrap();
    assert_eq!(first[2], 0.);
    worst.context = format!("{file} step 0");
    check(stand, first, worst, ASSEMBLY);
    let spindles = stand.axle.spindles();
    for load in LOADS {
        for k in 1..=40 {
            for id in spindles {
                stand
                    .world
                    .body_mut(id)
                    .unwrap()
                    .apply_force(Vec3::new(0., 0., load));
            }
            stand
                .links
                .step(&mut stand.world, &mut stand.train, DT)
                .unwrap_or_else(|e| panic!("{file} load {load} step {k}: {e:?}"));
            if [1, 10, 40].contains(&k) {
                let row = samples.next().unwrap();
                assert_eq!(row[4], load);
                worst.context = format!("{file} step {} load {load}", row[2]);
                check(stand, row, worst, POSITION);
            }
        }
    }
    assert!(samples.next().is_none());
}

fn replay(family: &str, csv: &str, files: &[&str]) {
    replay_with(family, csv, files, ASSEMBLY);
}

/// `rotation` bounds the body orientation difference at assembly.
fn replay_with(family: &str, csv: &str, files: &[&str], rotation: f64) {
    let table = rows(csv);
    let mut worst = Worst::default();
    for (case, file) in files.iter().enumerate() {
        let rows: Vec<Vec<f64>> = table
            .iter()
            .filter(|r| r[0] as usize == case)
            .cloned()
            .collect();
        assert!(!rows.is_empty(), "{file}: no reference rows");
        let mut stand = stand(file, [4., -6.]).unwrap_or_else(|| panic!("{file}: not installed"));
        worst.context = file.to_string();
        compare_assembly(&rows, &stand, &mut worst, file, rotation);
        compare_samples(&rows, &mut stand, &mut worst, file);
    }
    assert_eq!(table.last().unwrap()[0] as usize + 1, files.len());
    eprintln!("{family}: {} rows", table.len());
    for (name, error, tolerance, context) in worst.entries {
        eprintln!("  {name}: largest error {error:e} (tolerance {tolerance:e}) at {context}");
    }
}

const RIGID: [&str; 4] = [
    "generic/suspension/RigidSuspension.json",
    "generic/suspension/RigidPinnedAxle.json",
    "articulated_chassis/ACV_RigidSuspension.json",
    "gator/json/Gator_RigidSuspensionRear.json",
];

#[test]
fn rigid_suspensions_match_chrono_vehicle() {
    replay("rigid", include_str!("axle-rigid.csv"), &RIGID);
}

const LEAF: [&str; 8] = [
    "citybus/suspension/CityBus_LeafspringAxle.json",
    "uaz/suspension/UAZBUS_RearLeafspringAxle.json",
    "ultra_tow/UT_LeafspringAxle.json",
    "utv_trailer/UTV_LeafspringAxle.json",
    "citybus/suspension/CityBus_ToeLeafspringAxle.json",
    "mtv/suspension/FMTV_ToeBarLeafSpringAxle.json",
    "uaz/suspension/UAZ469_FrontLeafspringAxle.json",
    "uaz/suspension/UAZBUS_FrontLeafspringAxle.json",
];

#[test]
fn leaf_suspensions_match_chrono_vehicle() {
    replay("leaf", include_str!("axle-leaf.csv"), &LEAF);
}

const SAE: [&str; 2] = [
    "uaz/suspension/UAZBUS_RearSAELeafspringAxle.json",
    "uaz/suspension/UAZBUS_FrontSAELeafspringAxle.json",
];

#[test]
fn sae_suspensions_match_chrono_vehicle() {
    replay("sae", include_str!("axle-sae.csv"), &SAE);
}

const GUIDED: [&str; 8] = [
    "generic/suspension/DeDionAxle.json",
    "generic/suspension/ToeBarDeDionAxle.json",
    "duro/suspension/duro_dedion_axle.json",
    "duro/suspension/duro_toebar_dedion.json",
    "uaz/suspension/UAZBUS_RearPushPipeAxle.json",
    "uaz/suspension/UAZBUS_FrontPushPipeAxle.json",
    "gclass/suspension/G500_RearAxle.json",
    "gclass/suspension/G500_FrontAxle.json",
];

#[test]
fn guided_suspensions_match_chrono_vehicle() {
    replay("guided", include_str!("axle-guided.csv"), &GUIDED);
}

const TRUCK: [&str; 7] = [
    "MAN/suspension/MAN_5t_RearSolidThreeLinkAxle.json",
    "MAN/suspension/MAN_7t_RearSolidThreeLinkAxle.json",
    "truck/json/truck_RearSolidThreeLinkAxle.json",
    "MAN/suspension/MAN_10t_Front1SolidThreeLinkAxle.json",
    "MAN/suspension/MAN_10t_Front2SolidThreeLinkAxle.json",
    "MAN/suspension/MAN_5t_FrontSolidThreeLinkAxle.json",
    "truck/json/truck_FrontSolidThreeLinkAxle.json",
];

#[test]
fn truck_suspensions_match_chrono_vehicle() {
    replay("truck", include_str!("axle-truck.csv"), &TRUCK);
}

const SOLID: [&str; 1] = ["generic/suspension/SolidAxle.json"];

#[test]
fn solid_suspensions_match_chrono_vehicle() {
    replay("solid", include_str!("axle-solid.csv"), &SOLID);
}

const GENERIC: [&str; 1] = ["generic/suspension/HendricksonPRIMAXX.json"];

#[test]
fn generic_suspensions_match_chrono_vehicle() {
    replay("generic", include_str!("axle-generic.csv"), &GENERIC);
}

const DOUBLE: [&str; 7] = [
    "generic/suspension/DoubleWishbone.json",
    "generic/suspension/DoubleWishboneCurve.json",
    "hmmwv/suspension/HMMWV_DoubleWishboneFront.json",
    "hmmwv/suspension/HMMWV_DoubleWishboneFront_mapShock.json",
    "hmmwv/suspension/HMMWV_DoubleWishboneRear.json",
    "hmmwv/suspension/HMMWV_DoubleWishboneReducedFront.json",
    "hmmwv/suspension/HMMWV_DoubleWishboneReducedRear.json",
];

#[test]
fn double_suspensions_match_chrono_vehicle() {
    replay("double", include_str!("axle-double.csv"), &DOUBLE);
}

const STRUT: [&str; 1] = ["generic/suspension/MacPhersonStrut.json"];

#[test]
fn strut_suspensions_match_chrono_vehicle() {
    replay("strut", include_str!("axle-strut.csv"), &STRUT);
}

#[test]
fn installation_rejects_invalid_input_and_leaves_the_system_unchanged() {
    let spec = SuspensionSpec::from_json(&data(RIGID[0])).unwrap();
    let (mut world, mut train, mut links) = (
        System::new(Vec3::ZERO),
        Train::default(),
        Couplings::default(),
    );
    let mut chassis = Body::new(100., Vec3::ZERO).unwrap();
    chassis.fixed = true;
    world.add_body(chassis);
    let mut attempt = |chassis, location, spin, steering| {
        let before = (world.bodies().len(), world.joints.len(), train.shafts.len());
        let axle = spec.install(
            &mut world, &mut train, &mut links, chassis, location, spin, steering,
        );
        assert!(axle.is_none());
        assert_eq!(
            before,
            (world.bodies().len(), world.joints.len(), train.shafts.len())
        );
    };
    attempt(1, Vec3::ZERO, [0.; 2], None);
    attempt(0, Vec3::new(f64::NAN, 0., 0.), [0.; 2], None);
    attempt(0, Vec3::ZERO, [f64::INFINITY, 0.], None);
    // A rigid suspension has no steering connection.
    attempt(0, Vec3::ZERO, [0.; 2], Some(0));
    assert!(spec
        .install(
            &mut world,
            &mut train,
            &mut links,
            0,
            Vec3::ZERO,
            [0.; 2],
            None
        )
        .is_some());
    assert!(SuspensionSpec::from_json("{}").is_none());
}

const UNSOLVED: [&str; 2] = [
    "hmmwv/suspension/HMMWV_DoubleWishboneFront_bushings.json",
    "VW_microbus/json/van_SemiTrailingArm.json",
];

/// Chrono completes all 160 steps of these two data files. The Rust joint projection reports a constraint failure within
/// 40 steps under gravity alone, so only the assembly is compared. The assertion turns the gap into a failure once fixed.
#[test]
fn rust_joint_projection_fails_on_two_files_that_chrono_solves() {
    let table = rows(include_str!("axle-unsolved.csv"));
    let mut worst = Worst::default();
    for (case, file) in UNSOLVED.iter().enumerate() {
        let rows: Vec<Vec<f64>> = table
            .iter()
            .filter(|r| r[0] as usize == case)
            .cloned()
            .collect();
        assert_eq!(rows.iter().filter(|r| r[1] == 5.).count(), 13, "{file}");
        let mut stand = stand(file, [4., -6.]).unwrap();
        worst.context = file.to_string();
        compare_assembly(&rows, &stand, &mut worst, file, ASSEMBLY);
        let failed = (1..=40).find_map(|k| {
            stand
                .links
                .step(&mut stand.world, &mut stand.train, DT)
                .err()
                .map(|_| k)
        });
        assert!(
            failed.is_some(),
            "{file}: the Rust solver now completes 40 steps"
        );
    }
}
